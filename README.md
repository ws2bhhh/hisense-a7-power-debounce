# Hisense A7 Power-Debounce

A power button debouncer Magisk module for the Hisense A7(CC), intended as a possible fix for random System UI crashes.

## FAQ

**Q: How can I confirm whether this module may work on my device?**

**A:** Follow these steps:

1. Run this command as root:

   ```bash
   watch -n 1 'cat /proc/sys/fs/file-nr'
   ```

2. Try pressing the power button as quickly as possible. You may notice the number on the screen increasing.

3. Stop and check whether the number decreases. If it does not, this module may help.

**Q: How do I disable logging?**

**A:** Add `log=0` to the config file.
