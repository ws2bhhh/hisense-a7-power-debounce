/*
 * power_debounce - evdev-level power-key debouncer for Android (Magisk module daemon).
 *
 * Problem: a failing/flappy power button emits several DOWN/UP pairs within
 * tens of milliseconds. Every extra power event reaches the framework, and
 * the rapid key flurries make Keyguard/SystemUI churn (fd and memory leaks)
 * until SystemUI crashes.
 *
 * Fix: take an exclusive grab (EVIOCGRAB) on every input device that
 * advertises KEY_POWER so the framework no longer sees the raw flappy
 * events. Filter the bounce here and re-inject one clean keypress through
 * a uinput virtual device.
 *
 * Filtering model:
 *   - The first DOWN is injected immediately (press time is preserved, so
 *     long-press detection still works).
 *   - UP is held back for `debounce_ms`; if another DOWN arrives inside the
 *     window it is treated as the same physical press (bounce) and the key
 *     stays logically down. When the window passes with no new DOWN, UP is
 *     injected.
 *   - `merge_ms`: after an accepted DOWN, any further DOWN (late bounce, or
 *     a duplicate press reported by a second device that also emits
 *     KEY_POWER) is swallowed entirely together with its UP. Every swallowed
 *     DOWN restarts the window, so a sustained burst stays merged until the
 *     button is quiet for merge_ms. Set merge_ms=0 to disable.
 *   - Auto-repeat (value 2) is forwarded while the key is logically down.
 *   - Everything that is not KEY_POWER on a grabbed device (volume keys,
 *     MSC_SCAN, ...) is forwarded untouched.
 *
 * NOTE: raw events are parsed with a fixed-layout struct instead of
 * `struct input_event`, because 32-bit bionic (API >= 28) has a 64-bit
 * time_t which changes struct input_event's size and breaks evdev reads.
 * `long` is pointer-width on both 32- and 64-bit, matching the kernel ABI.
 */

#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/inotify.h>
#include <sys/ioctl.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>
#include <linux/input.h>
#include <linux/uinput.h>

#define VERSION        "1.0.4"
#define SELF_NAME      "power-debounce"
#define MAX_POWER_DEVS 8
#define READ_BATCH     64

static const char *UINPUT_PATHS[] = { "/dev/uinput", "/dev/input/uinput" };
#define NUM_UINPUT_PATHS (sizeof(UINPUT_PATHS) / sizeof(UINPUT_PATHS[0]))

/* kernel evdev ABI layout (long is 4 bytes on arm32, 8 on arm64) */
struct raw_input_event {
    long           tv_sec;
    long           tv_usec;
    unsigned short type;
    unsigned short code;
    int            value;
};

/* evdev ABI: struct timeval (2 x long) + u16 + u16 + s32, no padding.
 * 24 bytes on arm64, 16 bytes on arm32. */
_Static_assert(sizeof(struct raw_input_event) == 2 * sizeof(long) + 8,
               "raw_input_event does not match the kernel evdev ABI");

struct pdev {
    int       fd;
    char      path[96];
    char      name[128];
    int       pressed;         /* physical key currently down (incl. bounce) */
    int       owns;            /* this device's press is the injected one */
    int       release_pending; /* UP seen, waiting debounce_ms before injecting UP */
    long long release_at;      /* monotonic ms deadline to inject UP */
};

static struct pdev devs[MAX_POWER_DEVS];
static int ndevs;
static int ufd = -1;
static int ino_fd = -1;
static volatile sig_atomic_t quitting;
static long long last_down_ms = -3600000LL;

static const char *config_path;
static int debounce_ms = 120;
static int merge_ms = 500;
static int verbose = 1;

/* union of KEY caps of all grabbed devices, for the uinput device */
static unsigned char cap_key[(KEY_MAX + 7) / 8];

static long long now_ms(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void plog(const char *fmt, ...)
{
    va_list ap;
    long long t = now_ms();

    fprintf(stderr, "[%lld.%03lld] ", t / 1000, t % 1000);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
    fflush(stderr);
}

#define logv(...) do { if (verbose) plog(__VA_ARGS__); } while (0)

static void load_config(void)
{
    FILE *f;
    char line[256];

    if (!config_path || !(f = fopen(config_path, "r")))
        return;
    while (fgets(line, sizeof(line), f)) {
        char *p = line;
        int v;

        while (*p == ' ' || *p == '\t')
            p++;
        if (*p == '#' || *p == '\n' || *p == '\0')
            continue;
        if (sscanf(p, "debounce_ms=%d", &v) == 1 && v >= 0 && v <= 5000)
            debounce_ms = v;
        else if (sscanf(p, "merge_ms=%d", &v) == 1 && v >= 0 && v <= 5000)
            merge_ms = v;
        else if (sscanf(p, "verbose=%d", &v) == 1)
            verbose = !!v;
    }
    fclose(f);
}

static void on_term(int sig)
{
    (void)sig;
    quitting = 1;
}

/* ---------------- uinput ---------------- */

static int inject_events(const struct raw_input_event *ev, size_t n)
{
    ssize_t r;

    if (ufd < 0)
        return -1;
    r = write(ufd, ev, n * sizeof(*ev));
    if (r != (ssize_t)(n * sizeof(*ev))) {
        plog("uinput write: %s", strerror(errno));
        if (errno == ENODEV) {
            close(ufd);
            ufd = -1;
        }
        return -1;
    }
    return 0;
}

static int inject_key(int value)
{
    struct raw_input_event ev[2];
    struct timeval tv;

    gettimeofday(&tv, NULL);
    memset(ev, 0, sizeof(ev));
    ev[0].tv_sec  = tv.tv_sec;
    ev[0].tv_usec = tv.tv_usec;
    ev[0].type  = EV_KEY;
    ev[0].code  = KEY_POWER;
    ev[0].value = value;
    ev[1].tv_sec  = tv.tv_sec;
    ev[1].tv_usec = tv.tv_usec;
    ev[1].type  = EV_SYN;
    ev[1].code  = SYN_REPORT;
    ev[1].value = 0;
    return inject_events(ev, 2);
}

static int create_uinput(void)
{
    struct uinput_setup us;
    struct uinput_user_dev legacy;
    int fd = -1;
    size_t i;
    int c;

    for (i = 0; i < NUM_UINPUT_PATHS && fd < 0; i++) {
        fd = open(UINPUT_PATHS[i], O_RDWR | O_CLOEXEC);
        if (fd < 0)
            plog("open %s: %s", UINPUT_PATHS[i], strerror(errno));
    }
    if (fd < 0)
        return -1;

    /* mirror the capability of the grabbed source devices */
    ioctl(fd, UI_SET_EVBIT, EV_SYN);
    ioctl(fd, UI_SET_EVBIT, EV_KEY);
    ioctl(fd, UI_SET_EVBIT, EV_MSC);
    ioctl(fd, UI_SET_EVBIT, EV_SW);
    ioctl(fd, UI_SET_EVBIT, EV_LED);
    ioctl(fd, UI_SET_EVBIT, EV_SND);
    ioctl(fd, UI_SET_EVBIT, EV_REP);
    for (c = 0; c <= MSC_MAX; c++) ioctl(fd, UI_SET_MSCBIT, c);
    for (c = 0; c <= SW_MAX; c++)  ioctl(fd, UI_SET_SWBIT, c);
    for (c = 0; c <= LED_MAX; c++) ioctl(fd, UI_SET_LEDBIT, c);
    for (c = 0; c <= SND_MAX; c++) ioctl(fd, UI_SET_SNDBIT, c);
    ioctl(fd, UI_SET_EVBIT, EV_REL);
    for (c = 0; c <= REL_MAX; c++) ioctl(fd, UI_SET_RELBIT, c);
    for (c = 0; c <= KEY_MAX; c++)
        if (cap_key[c >> 3] & (1u << (c & 7)))
            ioctl(fd, UI_SET_KEYBIT, c);

    memset(&us, 0, sizeof(us));
    snprintf(us.name, sizeof(us.name), "%s", SELF_NAME);
    us.id.bustype = BUS_VIRTUAL;
    us.id.vendor  = 0x0000;
    us.id.product = 0x0001;
    us.id.version = 1;
    us.ff_effects_max = 0;
    ioctl(fd, UI_SET_PHYS, SELF_NAME "/input0");

    if (ioctl(fd, UI_DEV_SETUP, &us) < 0) {
        /* older kernels: legacy setup by writing struct uinput_user_dev */
        if (errno != ENOTTY && errno != EINVAL && errno != EPERM) {
            plog("UI_DEV_SETUP: %s", strerror(errno));
            close(fd);
            return -1;
        }
        memset(&legacy, 0, sizeof(legacy));
        snprintf(legacy.name, sizeof(legacy.name), "%s", SELF_NAME);
        legacy.id = us.id;
        legacy.ff_effects_max = 0;
        if (write(fd, &legacy, sizeof(legacy)) < 0) {
            plog("legacy uinput setup: %s", strerror(errno));
            close(fd);
            return -1;
        }
    }
    if (ioctl(fd, UI_DEV_CREATE, 0) < 0) {
        plog("UI_DEV_CREATE: %s", strerror(errno));
        close(fd);
        return -1;
    }
    plog("uinput device '%s' created", SELF_NAME);
    return fd;
}

/* ---------------- real device discovery ---------------- */

static int is_power_device(int fd, char *name, size_t namesz)
{
    unsigned char evbits[(EV_MAX + 7) / 8];
    unsigned char keybits[(KEY_MAX + 7) / 8];
    int c;

    name[0] = '\0';
    ioctl(fd, EVIOCGNAME(namesz - 1), name);
    name[namesz - 1] = '\0';

    memset(evbits, 0, sizeof(evbits));
    if (ioctl(fd, EVIOCGBIT(0, sizeof(evbits)), evbits) < 0)
        return 0;
    if (!(evbits[EV_KEY >> 3] & (1u << (EV_KEY & 7))))
        return 0;

    memset(keybits, 0, sizeof(keybits));
    if (ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(keybits)), keybits) < 0)
        return 0;
    if (!(keybits[KEY_POWER >> 3] & (1u << (KEY_POWER & 7))))
        return 0;

    for (c = 0; c <= KEY_MAX; c++)
        if (keybits[c >> 3] & (1u << (c & 7)))
            cap_key[c >> 3] |= (1u << (c & 7)); /* union of source key caps */
    return 1;
}

static void drop_device(int idx)
{
    struct pdev *pd = &devs[idx];

    plog("dropping %s (%s)", pd->path, pd->name);
    if (pd->owns && (pd->pressed || pd->release_pending))
        inject_key(0); /* never leave the injected key stuck down */
    ioctl(pd->fd, EVIOCGRAB, 0);
    close(pd->fd);
    memmove(&devs[idx], &devs[idx + 1],
            (size_t)(ndevs - idx - 1) * sizeof(*devs));
    ndevs--;
}

static void scan_devices(void)
{
    DIR *d;
    struct dirent *de;

    d = opendir("/dev/input");
    if (!d) {
        plog("opendir /dev/input: %s", strerror(errno));
        return;
    }
    while (ndevs < MAX_POWER_DEVS && (de = readdir(d))) {
        char path[96];
        char name[128];
        int fd, i, dup;

        if (strncmp(de->d_name, "event", 5) != 0)
            continue;
        snprintf(path, sizeof(path), "/dev/input/%s", de->d_name);

        dup = 0;
        for (i = 0; i < ndevs; i++)
            if (strcmp(devs[i].path, path) == 0)
                dup = 1;
        if (dup)
            continue;

        fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0)
            continue;
        if (!is_power_device(fd, name, sizeof(name))) {
            close(fd);
            continue;
        }
        if (strcmp(name, SELF_NAME) == 0) { /* our own virtual device */
            close(fd);
            continue;
        }
        if (ioctl(fd, EVIOCGRAB, 1) < 0) {
            plog("%s (%s): EVIOCGRAB failed: %s (held by another process?)",
                 path, name, strerror(errno));
            close(fd);
            continue;
        }

        {
            struct pdev *pd = &devs[ndevs++];

            memset(pd, 0, sizeof(*pd));
            pd->fd = fd;
            snprintf(pd->path, sizeof(pd->path), "%s", path);
            snprintf(pd->name, sizeof(pd->name), "%s", name);
            plog("grabbed %s (%s)", pd->path, pd->name);
        }
    }
    closedir(d);
}

/* ---------------- debounce core ---------------- */

static void handle_event(struct pdev *pd, const struct raw_input_event *ev)
{
    long long t;

    if (ev->type == EV_KEY && ev->code == KEY_POWER) {
        t = now_ms();
        switch (ev->value) {
        case 1: /* DOWN */
            if (pd->release_pending) {
                /* bounce while the release timer is armed: same press */
                pd->release_pending = 0;
                pd->pressed = 1;
                last_down_ms = t; /* keep the merge window sliding */
                logv("%s: bounce down, release cancelled", pd->path);
            } else if (pd->pressed) {
                logv("%s: extra down swallowed", pd->path);
            } else if (merge_ms > 0 && t - last_down_ms <= merge_ms) {
                /* duplicate press (late bounce or second reporting
                 * device) inside the merge window: swallow completely */
                pd->pressed = 1;
                pd->owns = 0;
                last_down_ms = t; /* keep the merge window sliding */
                logv("%s: down inside merge window, swallowed", pd->path);
            } else if (inject_key(1) == 0) {
                /* only track the press if injection succeeded, so the
                 * state machine can't get stuck before uinput is up */
                pd->pressed = 1;
                pd->owns = 1;
                last_down_ms = t;
                plog("%s: power down injected", pd->path);
            } else {
                logv("%s: down dropped (uinput not ready)", pd->path);
            }
            break;
        case 0: /* UP */
            if (pd->owns && pd->pressed) {
                pd->pressed = 0;
                pd->release_pending = 1;
                pd->release_at = t + debounce_ms;
                logv("%s: up seen, hold release %dms", pd->path, debounce_ms);
            } else {
                pd->pressed = 0;
                logv("%s: up swallowed", pd->path);
            }
            break;
        case 2: /* auto-repeat */
            if (pd->owns && pd->pressed)
                inject_key(2);
            break;
        default:
            break;
        }
        return;
    }

    /* any other event on the device: forward untouched */
    inject_events(ev, 1);
}

static void check_releases(void)
{
    long long t = now_ms();
    int i;

    for (i = 0; i < ndevs; i++) {
        struct pdev *pd = &devs[i];

        if (pd->release_pending && t >= pd->release_at) {
            inject_key(0);
            pd->release_pending = 0;
            pd->owns = 0;
            plog("%s: power up injected (press released)", pd->path);
        }
    }
}

static void process_device(int idx)
{
    struct pdev *pd = &devs[idx];
    struct raw_input_event ev[READ_BATCH];

    for (;;) {
        ssize_t r = read(pd->fd, ev, sizeof(ev));
        size_t n, i;

        if (r < 0) {
            if (errno == EAGAIN || errno == EINTR)
                return;
            plog("read %s: %s", pd->path, strerror(errno));
            drop_device(idx);
            return;
        }
        if (r == 0) {
            drop_device(idx);
            return;
        }
        n = (size_t)r / sizeof(ev[0]);
        for (i = 0; i < n; i++)
            handle_event(pd, &ev[i]);
        /* keep looping until EAGAIN */
    }
}

static int find_dev(int fd)
{
    int i;

    for (i = 0; i < ndevs; i++)
        if (devs[i].fd == fd)
            return i;
    return -1;
}

static int drain_inotify(void)
{
    char buf[4096] __attribute__((aligned(__alignof__(struct inotify_event))));
    int got = 0;

    for (;;) {
        ssize_t r = read(ino_fd, buf, sizeof(buf));

        if (r <= 0)
            break;
        got = 1;
    }
    return got;
}

static int poll_timeout(void)
{
    long long best = -1, floor_ms, d;
    int i;

    for (i = 0; i < ndevs; i++)
        if (devs[i].release_pending &&
            (best < 0 || devs[i].release_at < best))
            best = devs[i].release_at;
    floor_ms = (ufd < 0 || ndevs == 0) ? 1000 : 5000;
    if (best < 0)
        return (int)floor_ms;
    d = best - now_ms();
    if (d < 0)
        d = 0;
    return (int)(d < floor_ms ? d : floor_ms);
}

static void cleanup(void)
{
    if (ufd >= 0) {
        ioctl(ufd, UI_DEV_DESTROY, 0);
        close(ufd);
        ufd = -1;
    }
    while (ndevs > 0)
        drop_device(0);
    if (ino_fd >= 0)
        close(ino_fd);
    plog("clean exit");
}

int main(int argc, char **argv)
{
    struct pollfd pfds[MAX_POWER_DEVS + 1];

    config_path = (argc > 1) ? argv[1] : NULL;
    load_config();
    plog("power_debounce v%s starting (debounce=%dms merge=%dms)",
         VERSION, debounce_ms, merge_ms);

    signal(SIGTERM, on_term);
    signal(SIGINT, on_term);
    signal(SIGPIPE, SIG_IGN);

    ino_fd = inotify_init1(IN_NONBLOCK | IN_CLOEXEC);
    if (ino_fd < 0) {
        plog("inotify_init: %s (will rescan periodically)", strerror(errno));
    } else if (inotify_add_watch(ino_fd, "/dev/input",
                                 IN_CREATE | IN_MOVED_TO | IN_DELETE) < 0) {
        plog("inotify_add_watch /dev/input: %s", strerror(errno));
        close(ino_fd);
        ino_fd = -1;
    }

    while (!quitting) {
        int npfd = 0, i, r, rescan = 0;

        for (i = 0; i < ndevs; i++) {
            pfds[npfd].fd = devs[i].fd;
            pfds[npfd].events = POLLIN;
            pfds[npfd].revents = 0;
            npfd++;
        }
        if (ino_fd >= 0) {
            pfds[npfd].fd = ino_fd;
            pfds[npfd].events = POLLIN;
            pfds[npfd].revents = 0;
            npfd++;
        }

        r = poll(pfds, (nfds_t)npfd, poll_timeout());
        if (quitting)
            break;
        if (r < 0 && errno != EINTR) {
            plog("poll: %s", strerror(errno));
            break;
        }

        for (i = 0; i < npfd; i++) {
            short re = pfds[i].revents;
            int idx;

            if (!re)
                continue;
            if (ino_fd >= 0 && pfds[i].fd == ino_fd) {
                if (re & POLLIN)
                    rescan = drain_inotify();
                continue;
            }
            idx = find_dev(pfds[i].fd);
            if (idx < 0)
                continue;
            if (re & POLLIN)
                process_device(idx);
            else if (re & (POLLERR | POLLHUP | POLLNVAL))
                drop_device(idx);
        }

        check_releases();

        if (ufd < 0 && ndevs > 0) {
            ufd = create_uinput();
            if (ufd < 0)
                plog("uinput unavailable, retrying in 1s...");
        }
        if (rescan || ndevs == 0)
            scan_devices();
    }

    cleanup();
    return 0;
}
