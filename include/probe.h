/*
 * Output probe (opt-in): watches what the PS5 sends back to the virtual
 * DualSense (rumble, haptics, light bar), without touching any game.
 *
 * Turned on by creating /data/anycontroller.probe before sending the
 * payload, or built always on with `make probe` (anycontroller-probe.elf). It only logs to klog:
 *   - /dev entries that appear when a virtual pad is registered (is an
 *     audio or other device created for it?)
 *   - anything readable on the /dev/hid descriptor the pads were made on
 */

#ifndef PROBE_H
#define PROBE_H

#include <stdbool.h>

bool probe_enabled(void);
void probe_snapshot_dev(void);       /* call before vpad_create */
void probe_diff_dev(int slot);       /* call after vpad_create */
void probe_poll_hid(int hid_fd);     /* call once per frame */

#endif /* PROBE_H */
