/*
 * bounce_inject - test harness for power_debounce.
 * Creates a uinput device named "bounce-test" that advertises KEY_POWER and
 * emits flappy press patterns, so the daemon's debouncing can be verified
 * without pressing the real (broken) button. The daemon will grab this
 * device via inotify rescan, just like a real power-key device.
 *
 * Patterns:
 *   1. bounce flurry: down/up x3 within ~90ms        -> expect ONE press
 *   2. single clean press (50ms hold)                -> expect ONE press
 *   3. long press, 800ms hold                        -> expect ONE press
 *
 * Expected total injected into the framework: exactly 3 downs, 3 ups.
 */

#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <linux/uinput.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

/* same fixed-layout struct as the daemon */
struct raw_input_event {
    long           tv_sec;
    long           tv_usec;
    unsigned short type;
    unsigned short code;
    int            value;
};

static int fd;

static void die(const char *m) { perror(m); exit(1); }

static void emit(int type, int code, int value)
{
    struct raw_input_event ev;
    struct timespec ts;

    clock_gettime(CLOCK_REALTIME, &ts);
    ev.tv_sec = ts.tv_sec;
    ev.tv_usec = ts.tv_nsec / 1000;
    ev.type = type;
    ev.code = code;
    ev.value = value;
    if (write(fd, &ev, sizeof(ev)) != sizeof(ev))
        die("write");
}

static void key(int v)
{
    emit(EV_KEY, KEY_POWER, v);
    emit(EV_SYN, SYN_REPORT, 0);
}

static void ms(int n)
{
    struct timespec ts;

    ts.tv_sec = n / 1000;
    ts.tv_nsec = (n % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}

int main(void)
{
    struct uinput_setup us;
    int i;

    fd = open("/dev/uinput", O_WRONLY | O_CLOEXEC);
    if (fd < 0)
        fd = open("/dev/input/uinput", O_WRONLY | O_CLOEXEC);
    if (fd < 0)
        die("open uinput");
    ioctl(fd, UI_SET_EVBIT, EV_KEY);
    ioctl(fd, UI_SET_EVBIT, EV_SYN);
    ioctl(fd, UI_SET_KEYBIT, KEY_POWER);
    ioctl(fd, UI_SET_KEYBIT, KEY_VOLUMEUP);
    ioctl(fd, UI_SET_KEYBIT, KEY_VOLUMEDOWN);

    memset(&us, 0, sizeof(us));
    snprintf(us.name, sizeof(us.name), "bounce-test");
    us.id.bustype = BUS_VIRTUAL;
    us.id.vendor = 0x1234;
    us.id.product = 0x5678;
    us.id.version = 1;
    if (ioctl(fd, UI_DEV_SETUP, &us) < 0)
        die("UI_DEV_SETUP");
    if (ioctl(fd, UI_DEV_CREATE, 0) < 0)
        die("UI_DEV_CREATE");

    /* give the daemon's inotify rescan time to grab us */
    printf("device created, waiting for daemon grab...\n");
    fflush(stdout);
    ms(1500);

    printf("pattern 1: bounce flurry (~90ms, expect 1 press)\n");
    fflush(stdout);
    key(1); ms(10); key(0); ms(20); key(1); ms(20); key(0); ms(20); key(1); ms(20); key(0);

    ms(1000);
    printf("pattern 2: single clean press (expect 1 press)\n");
    fflush(stdout);
    key(1); ms(50); key(0);

    ms(1500);
    printf("pattern 3: long press 800ms (expect 1 press, ~920ms hold)\n");
    fflush(stdout);
    key(1); ms(800); key(0);

    ms(800);
    printf("pattern 4: non-power key passthrough (volume up/down, expect forwarded as-is)\n");
    fflush(stdout);
    emit(EV_KEY, KEY_VOLUMEUP, 1); emit(EV_SYN, SYN_REPORT, 0); ms(40);
    emit(EV_KEY, KEY_VOLUMEUP, 0); emit(EV_SYN, SYN_REPORT, 0); ms(200);
    emit(EV_KEY, KEY_VOLUMEDOWN, 1); emit(EV_SYN, SYN_REPORT, 0); ms(40);
    emit(EV_KEY, KEY_VOLUMEDOWN, 0); emit(EV_SYN, SYN_REPORT, 0); ms(200);

    ms(1000);
    printf("pattern 5: burst of 4 clicks 280ms apart (expect 1 press)\n");
    fflush(stdout);
    for (i = 0; i < 4; i++) {
        key(1); ms(60); key(0); ms(220);
    }
    ms(500);

    ioctl(fd, UI_DEV_DESTROY, 0);
    close(fd);
    printf("done\n");
    return 0;
}
