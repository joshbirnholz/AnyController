/*
 * AnyController — main entry point.
 *
 * Uses the /dev/hid virtual pad API to register external controllers
 * as DualSense devices at the PS5 system level.
 */

#include "../include/anycontroller.h"
#include "../include/controller.h"
#include "../include/vpad.h"
#include "../include/transport/usb.h"
#include "../include/probe.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <unistd.h>
#include <signal.h>
#include <time.h>
#include <errno.h>
#include <sys/types.h>
#include <sys/sysctl.h>
#include <sys/user.h>

#include <ps5/klog.h>

#define PID_FILE        "/data/anycontroller.pid"
#define SCAN_EVERY_N    3   /* frames between USB rescans (~25ms) */

typedef struct {
    char useless1[45];
    char message[3075];
} notify_request_t;

int sceKernelSendNotificationRequest(int, notify_request_t *, size_t, int);

static void notify(const char *fmt, ...)
{
    notify_request_t req;
    va_list args;

    memset(&req, 0, sizeof(req));
    va_start(args, fmt);
    vsnprintf(req.message, sizeof(req.message), fmt, args);
    va_end(args);

    sceKernelSendNotificationRequest(0, &req, sizeof(req), 0);
    klog_printf("[AnyController] %s\n", req.message);
}

static Controller controllers[MAX_CONTROLLERS];
static Vpad      *vpads[MAX_CONTROLLERS];

static volatile bool running = true;

static void signal_handler(int sig)
{
    (void)sig;
    running = false;
}

static uint64_t get_time_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000;
}

static bool is_payload_process(pid_t pid)
{
    int mib[4] = {CTL_KERN, KERN_PROC, KERN_PROC_PID, pid};
    struct kinfo_proc kp;
    size_t len = sizeof(kp);
    memset(&kp, 0, sizeof(kp));
    /* The PS5 kinfo_proc is larger than the SDK's, so sysctl reports ENOMEM
     * but still fills the leading fields; check those instead of the result. */
    sysctl(mib, 4, &kp, &len, NULL, 0);
    return kp.ki_pid == pid && strcmp(kp.ki_comm, "payload.elf") == 0;
}

/* Stop a previously deployed instance so two copies don't fight over the
 * same USB device, then record our own pid. */
static void take_over_previous_instance(void)
{
    FILE *f = fopen(PID_FILE, "r");
    if (f) {
        int old = 0;
        if (fscanf(f, "%d", &old) == 1 && old > 0 && old != getpid() &&
            is_payload_process(old)) {
            klog_printf("[AnyController] stopping previous instance pid=%d\n", old);
            kill(old, SIGTERM);
            for (int i = 0; i < 50 && kill(old, 0) == 0; i++)
                usleep(20000);
        }
        fclose(f);
    }
    f = fopen(PID_FILE, "w");
    if (f) {
        fprintf(f, "%d\n", getpid());
        fclose(f);
    }
}

#define RETRY_BACKOFF_US  2000000ULL
#define RESUME_GRACE_US   3000000ULL
#define KEEPALIVE_US      1000000ULL
#define STATS_WINDOW_US   5000000ULL
#define STALL_US          500000ULL

typedef struct {
    uint64_t last_report_us;
    uint64_t last_keepalive_us;
    uint64_t window_start_us;
    uint64_t grace_deadline_us;   /* nonzero: USB gone, vpad kept until then */
    unsigned reports;
    unsigned total_reports;
    unsigned submits_failed;
    bool     stalled;
    uint32_t buttons;
    uint8_t  motors[2];          /* last rumble sent */
    uint64_t last_rumble_us;
    uint8_t  last_out[2 + 3 + 24 + 4 + 2 + 24 + 4];   /* for logging output changes */
    unsigned out_logs;
} SlotStats;

static SlotStats stats[MAX_CONTROLLERS];
static uint64_t  next_attach_us;
static bool      vpad_failure_notified;

static uint64_t get_time_us(void);

static void release_usb(int i)
{
    Controller *ctrl = &controllers[i];
    if (ctrl->driver && ctrl->driver->cleanup)
        ctrl->driver->cleanup(ctrl);
    usb_close_device(ctrl->fd);
    const ControllerDriver *drv = ctrl->driver;
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->driver = drv;   /* remembered so a resume only matches the same type */
    ctrl->fd = -1;
    ctrl->state = CTRL_STATE_DISCONNECTED;
}

static void drop_slot(int i, const char *why)
{
    klog_printf("[AnyController] slot %d: %s\n", i, why);
    if (vpads[i]) {
        vpad_destroy(vpads[i]);
        vpads[i] = NULL;
    }
    release_usb(i);
    controllers[i].driver = NULL;
    memset(&stats[i], 0, sizeof(stats[i]));
}

static void submit_neutral(int i)
{
    NormalizedInput idle;
    memset(&idle, 0, sizeof(idle));
    idle.left_stick_x = idle.left_stick_y = 128;
    idle.right_stick_x = idle.right_stick_y = 128;
    vpad_submit_input(vpads[i], &idle);
}

/* USB vanished: keep the virtual DualSense registered for a moment so a
 * short controller re-enumeration doesn't look like an unplug to the PS5. */
static void begin_grace(int i, uint64_t now)
{
    klog_printf("[AnyController] slot %d: USB lost, holding DualSense for %llu ms\n",
                i, (unsigned long long)(RESUME_GRACE_US / 1000));
    release_usb(i);
    submit_neutral(i);
    stats[i].grace_deadline_us = now + RESUME_GRACE_US;
    stats[i].window_start_us = 0;
}

static void expire_grace(uint64_t now)
{
    for (int i = 0; i < MAX_CONTROLLERS; i++) {
        if (stats[i].grace_deadline_us && now >= stats[i].grace_deadline_us) {
            const char *name = controllers[i].driver ? controllers[i].driver->name : "Controller";
            notify("%s disconnected", name);
            drop_slot(i, "did not come back");
        }
    }
}

static int pick_slot(const ControllerDriver *drv)
{
    for (int i = 0; i < MAX_CONTROLLERS; i++)
        if (stats[i].grace_deadline_us && controllers[i].driver == drv)
            return i;
    for (int i = 0; i < MAX_CONTROLLERS; i++)
        if (controllers[i].state != CTRL_STATE_CONNECTED &&
            !stats[i].grace_deadline_us && !vpads[i])
            return i;
    return -1;
}

static void attach_new_controllers(void)
{
    if (get_time_us() < next_attach_us)
        return;

    for (;;) {
        Controller found;
        memset(&found, 0, sizeof(found));
        found.fd = -1;
        if (usb_open_next_controller(&found) != 0)
            return;

        int i = pick_slot(found.driver);
        if (i < 0) {
            klog_printf("[AnyController] no free slot for %s\n", found.driver->name);
            usb_close_device(found.fd);
            next_attach_us = get_time_us() + RETRY_BACKOFF_US;
            return;
        }

        Controller *ctrl = &controllers[i];
        bool resuming = stats[i].grace_deadline_us != 0;
        *ctrl = found;
        ctrl->slot = i;

        if (ctrl->driver->init(ctrl) != 0) {
            release_usb(i);
            if (!resuming)
                ctrl->driver = NULL;
            return;
        }
        if (ctrl->driver->setup && ctrl->driver->setup(ctrl) != 0) {
            klog_printf("[AnyController] slot %d: setup failed, will retry\n", i);
            release_usb(i);
            if (!resuming)
                ctrl->driver = NULL;
            next_attach_us = get_time_us() + RETRY_BACKOFF_US;
            return;
        }

        if (resuming) {
            stats[i].grace_deadline_us = 0;
            ctrl->state = CTRL_STATE_CONNECTED;
            klog_printf("[AnyController] slot %d: %s resumed on vpad handle=%d\n",
                        i, ctrl->driver->name, vpads[i]->handle);
            continue;
        }

        probe_snapshot_dev();
        vpads[i] = vpad_create(VPAD_DEFAULT_USER);
        if (vpads[i])
            probe_diff_dev(i);
        if (!vpads[i]) {
            klog_printf("[AnyController] vpad_create failed errno=%d\n", errno);
            drop_slot(i, "no virtual pad");
            next_attach_us = get_time_us() + RETRY_BACKOFF_US;
            if (!vpad_failure_notified) {
                vpad_failure_notified = true;
                notify("AnyController: could not create virtual DualSense");
            }
            return;
        }

        ctrl->state = CTRL_STATE_CONNECTED;
        klog_printf("[AnyController] slot %d: %s -> vpad handle=%d\n",
                    i, ctrl->driver->name, vpads[i]->handle);
        notify("%s connected as DualSense", ctrl->driver->name);
    }
}

/* Periodic neutral output report, like SDL/hid-nintendo keep sending. */
static void send_keepalive(Controller *ctrl)
{
    uint8_t out[64];
    if (!ctrl->driver->build_output)
        return;
    int len = ctrl->driver->build_output(ctrl, 0, 0, 0, 0, 0, out, sizeof(out));
    if (len > 0)
        usb_write_report(ctrl->fd, out, len);
}

#define RUMBLE_RESEND_US  12000ULL   /* SDL resends Switch 2 rumble every 12 ms */
#define MAX_OUTPUT_LOGS   100

/* Forward the game's rumble motors to the controller, and log any change of
 * what the system asks of the pad (motors, light bar, trigger effects). */
static void update_output(int i, uint64_t now)
{
    Controller *ctrl = &controllers[i];
    SlotStats *st = &stats[i];
    VpadOutput out;

    if (vpad_read_output(vpads[i], &out) != 0) {
        if (st->out_logs++ == 0)
            klog_printf("[AnyController] slot %d: output read failed errno=%d\n", i, errno);
        return;
    }

    uint8_t snap[sizeof(st->last_out)];
    memcpy(snap, out.motors, 2);
    memcpy(snap + 2, out.color, 3);
    memcpy(snap + 5, out.triggers, 24);
    memcpy(snap + 29, &out.flag_a, 4);
    memcpy(snap + 33, out.flags, 2);
    memcpy(snap + 35, out.values, 24);
    memcpy(snap + 59, &out.flag_b, 4);
    if (memcmp(snap, st->last_out, sizeof(snap)) != 0) {
        memcpy(st->last_out, snap, sizeof(snap));
        if (st->out_logs++ < MAX_OUTPUT_LOGS) {
            char trig[3 * 24 + 1] = {0};
            for (int k = 0; k < 24; k++)
                snprintf(trig + 3 * k, 4, "%02x ", out.triggers[k]);
            klog_printf("[AnyController] slot %d: output motors %u/%u color %02x%02x%02x "
                        "flags %08x %02x%02x %08x values %x %x %x %x %x %x triggers %s\n", i,
                        out.motors[0], out.motors[1], out.color[0], out.color[1], out.color[2],
                        out.flag_a, out.flags[0], out.flags[1], out.flag_b,
                        out.values[0], out.values[1], out.values[2], out.values[3],
                        out.values[4], out.values[5], trig);
        }
    }

    if (!ctrl->driver->forwards_rumble || !ctrl->driver->build_output)
        return;

    bool changed = out.motors[0] != st->motors[0] || out.motors[1] != st->motors[1];
    bool active  = out.motors[0] || out.motors[1];
    if (!changed && !(active && now - st->last_rumble_us >= RUMBLE_RESEND_US))
        return;

    uint8_t buf[64];
    int len = ctrl->driver->build_output(ctrl, out.motors[0], out.motors[1],
                                         out.color[0], out.color[1], out.color[2],
                                         buf, sizeof(buf));
    if (len > 0)
        usb_write_report(ctrl->fd, buf, len);
    st->motors[0] = out.motors[0];
    st->motors[1] = out.motors[1];
    st->last_rumble_us = now;
}

static void poll_slot(int i, uint64_t now)
{
    Controller *ctrl = &controllers[i];
    SlotStats *st = &stats[i];
    uint8_t buf[64];
    NormalizedInput input;
    bool have_input = false;

    if (st->window_start_us == 0) {
        st->window_start_us = now;
        st->last_report_us = now;
        st->last_keepalive_us = now;
    }

    /* Drain everything queued; the controller can report faster than we poll. */
    for (;;) {
        int n = usb_read_report(ctrl->fd, buf, sizeof(buf));
        if (n < 0) {
            klog_printf("[AnyController] slot %d: read failed errno=%d, %llu ms since last report\n",
                        i, errno, (unsigned long long)((now - st->last_report_us) / 1000));
            begin_grace(i, now);
            return;
        }
        if (n == 0)
            break;
        st->reports++;
        st->last_report_us = now;
        if (st->total_reports++ < 2) {
            char hex[3 * 24 + 1] = {0};
            for (int k = 0; k < n && k < 24; k++)
                snprintf(hex + 3 * k, 4, "%02x ", buf[k]);
            klog_printf("[AnyController] slot %d: raw report (%d bytes): %s\n", i, n, hex);
        }
        if (st->stalled) {
            st->stalled = false;
            klog_printf("[AnyController] slot %d: reports resumed\n", i);
        }
        if (ctrl->driver->parse_input(ctrl, buf, n, &input) == 0)
            have_input = true;
    }

    if (!st->stalled && now - st->last_report_us > STALL_US) {
        st->stalled = true;
        klog_printf("[AnyController] slot %d: no reports for %llu ms\n",
                    i, (unsigned long long)((now - st->last_report_us) / 1000));
    }

    if (have_input) {
        /* Log every change of the button word sent to the PS5, so a wrong
         * mapping can be told apart from a wrong bit. */
        uint32_t word = vpad_button_word(&input);
        if (word != st->buttons) {
            char names[160];
            st->buttons = word;
            vpad_describe_buttons(word, names, sizeof(names));
            klog_printf("[AnyController] slot %d: buttons 0x%08x %s\n", i, word, names);
        }
        input.timestamp_us = now;
        if (vpad_submit_input(vpads[i], &input) != 0 && st->submits_failed++ == 0)
            klog_printf("[AnyController] slot %d: input submit failed errno=%d\n", i, errno);
    }

    update_output(i, now);

    if (now - st->last_keepalive_us >= KEEPALIVE_US) {
        st->last_keepalive_us = now;
        if (!ctrl->driver->forwards_rumble)
            send_keepalive(ctrl);
    }

    if (now - st->window_start_us >= STATS_WINDOW_US) {
        klog_printf("[AnyController] slot %d: %u reports/5s, %u submit failures\n",
                    i, st->reports, st->submits_failed);
        st->window_start_us = now;
        st->reports = 0;
        st->submits_failed = 0;
    }
}

int main(void)
{
    signal(SIGINT,  signal_handler);
    signal(SIGTERM, signal_handler);

    klog_printf("[AnyController] === Starting v%d.%d.%d (pid %d) ===\n",
                ANYCONTROLLER_VERSION_MAJOR, ANYCONTROLLER_VERSION_MINOR,
                ANYCONTROLLER_VERSION_PATCH, getpid());

    take_over_previous_instance();
    controller_drivers_init();

    if (vpad_init() != 0) {
        klog_printf("[AnyController] /dev/hid open failed errno=%d\n", errno);
        notify("AnyController: /dev/hid failed!");
        return 1;
    }

    usb_init();
    memset(controllers, 0, sizeof(controllers));
    for (int i = 0; i < MAX_CONTROLLERS; i++)
        controllers[i].fd = -1;

    notify("AnyController v%d.%d.%d running - plug in a controller",
           ANYCONTROLLER_VERSION_MAJOR, ANYCONTROLLER_VERSION_MINOR,
           ANYCONTROLLER_VERSION_PATCH);

    unsigned frame = 0;
    while (running) {
        uint64_t frame_start = get_time_us();

        if (frame++ % SCAN_EVERY_N == 0)
            attach_new_controllers();

        for (int i = 0; i < MAX_CONTROLLERS; i++)
            if (controllers[i].state == CTRL_STATE_CONNECTED)
                poll_slot(i, frame_start);
        expire_grace(frame_start);
        probe_poll_hid(vpad_hid_fd());

        uint64_t elapsed = get_time_us() - frame_start;
        if (elapsed < POLL_INTERVAL_US)
            usleep(POLL_INTERVAL_US - elapsed);
    }

    klog_printf("[AnyController] shutting down\n");
    for (int i = 0; i < MAX_CONTROLLERS; i++)
        if (controllers[i].state == CTRL_STATE_CONNECTED || vpads[i])
            drop_slot(i, "shutdown");
    vpad_shutdown();
    usb_shutdown();
    notify("AnyController stopped");
    return 0;
}
