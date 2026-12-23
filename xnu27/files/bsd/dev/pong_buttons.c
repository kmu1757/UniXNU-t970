/* Pong SM8250/PM8150 & SM8475 PMIC keys. Read-only peripheral access via SPMI observer.
 * Adapted from redwood_buttons.c (APSL 2.0) and NothingOSS/Linux spmi-pmic-arb.c layouts.
 * Read-only polling only: no PMIC configuration/reset/supply writes, no PDC/IRQ writes,
 * and no display/GPU dependency. Safe against reboot combo interference. */
#include <pexpert/arm64/board_config.h>
#if defined(PONG)
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <pexpert/device_tree.h>
#include <pexpert/pexpert.h>
#include <sys/pong_input.h>
#include <sys/reboot.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern kern_return_t thread_terminate(thread_t);
extern void pong_ramoops_diagnostic_write(const char *, int);

static vm_offset_t core, cnfg, observer;
static uint64_t chnls_pa;                 /* the arbiter's write channels ("chnls"); only known for the SM8250 */
static volatile uint32_t pon_pause;            /* the polling loop waits: another reader has the PON channel */
static volatile uint32_t power_down_started;   /* the polling loop stops: the PON channel is the power-down's */
static bool v7;
static uint32_t channels;
static uint32_t buttons_mask;

struct peripheral { uint16_t ppid, channel; bool found; };
static struct peripheral pon = {.ppid = 0x008}, pin = {.ppid = 0x4c2}, rtc = {.ppid = 0x060};

struct key { bool usable, live, last, down; uint32_t code; };
static struct key keys[3] = {
    {.code = PONG_BUTTON_POWER},
    {.code = PONG_BUTTON_VOLUME_UP},
    {.code = PONG_BUTTON_VOLUME_DOWN}
};

static uint32_t log_count[3];
static bool buttons_init_started;
static uint32_t buttons_delay_seconds = 15;

static void pmsg_log(const char *fmt, ...)
{
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
        pong_ramoops_diagnostic_write(buf, n);
        __asm__ volatile("dsb sy" ::: "memory");
    }
}

static uint32_t rd(vm_offset_t a) { return *(volatile uint32_t *)a; }
static void wr(vm_offset_t a, uint32_t v) { *(volatile uint32_t *)a = v; __asm__ volatile("dsb sy" ::: "memory"); }

static bool property(DTEntry e, const char *name, void *out, unsigned size)
{
    void *p = NULL;
    unsigned n = 0;
    if (SecureDTGetProperty(e, name, &p, &n) != kSuccess || n != size) return false;
    memcpy(out, p, size);
    return true;
}

static bool configuration(void)
{
    DTEntry e;
    uint64_t c = 0, n = 0, o = 0;
    uint32_t ee = ~0u, a = 0, b = 0;
    char compat[32] = {0};

    if (SecureDTLookupEntry(NULL, "/arm-io/pong-buttons", &e) != kSuccess) {
        pmsg_log("[PONG_KEYS] fail: SecureDTLookupEntry(/arm-io/pong-buttons)\n");
        return false;
    }
    /* property() wants the exact size, and "compatible" is as long as its string (17 bytes for
     * "qcom,pm8150-keys"): asking for 31 never matched, compat stayed empty and the T970 took the
     * SM8475 addresses below, where every arbiter register reads 0. */
    const void *compat_value = NULL;
    unsigned compat_size = 0;
    if (SecureDTGetProperty(e, "compatible", &compat_value, &compat_size) == kSuccess && compat_value) {
        memcpy(compat, compat_value, compat_size < sizeof(compat) - 1 ? compat_size : sizeof(compat) - 1);
    }
    (void)property(e, "core-base", &c, 8);
    (void)property(e, "cnfg-base", &n, 8);
    (void)property(e, "observer-base", &o, 8);
    (void)property(e, "ee", &ee, 4);
    (void)property(e, "pon-ppid", &a, 4);
    (void)property(e, "volume-up-ppid", &b, 4);

    /* Check platform compatible & bases.
     * SM8250 (gts7xlwifi / T970): core 0xc440000, cnfg 0xc40a000, obsrvr 0xe600000,
     * PON PPID 0x008 (PM8150 SID 0, periph 0x08), GPIO PPID 0x4c2 (PM8150L SID 4, periph 0xc2). */
    if (strcmp(compat, "qcom,pm8150-keys") == 0 ||
        (c == 0x0c440000ULL && o == 0x0e600000ULL)) {
        c = 0x0c440000ULL;
        n = 0x0c40a000ULL;
        o = 0x0e600000ULL;
        chnls_pa = 0x0c600000ULL;          /* gts7xlwifi.dts qcom,spmi@c440000 reg-names "chnls" */
        a = 0x008;
        b = 0x4c2;
    } else if (c == 0x0c400000ULL && n == 0x0c42d000ULL && o == 0x0c440000ULL) {
        /* SM8475 fallback */
        a = 0x013;
        b = 0x18d;
    } else {
        pmsg_log("[PONG_KEYS] fail: incompatible DT config compat=%s core=0x%llx\n",
                 compat, (unsigned long long)c);
        return false;
    }

    pon.ppid = (uint16_t)a;
    pin.ppid = (uint16_t)b;
    pmsg_log("[PONG_KEYS] config: compat=%s core=0x%llx cnfg=0x%llx obs=0x%llx pon=0x%x pin=0x%x\n", compat,
             (unsigned long long)c, (unsigned long long)n, (unsigned long long)o, a, b);

    core = ml_io_map(c, 0x4000);
    cnfg = ml_io_map(n, 0x4000);
    observer = ml_io_map(o, 0x80000);
    if (!core || !cnfg || !observer) {
        pmsg_log("[PONG_KEYS] fail: ml_io_map core=%p cnfg=%p obs=%p\n",
                 (void *)core, (void *)cnfg, (void *)observer);
        return false;
    }
    return true;
}

static void find_channel(struct peripheral *p)
{
    for (uint32_t i = 0; i < channels; i++) {
        uint32_t map = rd(core + (v7 ? 0x2000 : 0x900) + 4 * i);
        if (!map || ((map >> 8) & 0xfff) != p->ppid) continue;
        unsigned owner = rd(cnfg + (v7 ? 0 : 0x700) + 4 * i) & 7;
        if (!p->found || owner == 0) {
            p->found = true;
            p->channel = (uint16_t)i;
        }
    }
}

static bool read_registers(const struct peripheral *p, uint8_t reg, uint8_t *out, unsigned count)
{
    if (!p->found || !count || count > 8 || !observer) return false;
    vm_offset_t ch = observer + (v7 ? 0x20UL : 0x80UL) * p->channel;
    uint64_t limit = 0;
    clock_interval_to_deadline(2000, NSEC_PER_USEC, &limit);
    /* Extended-read-long observer command; this never writes a PMIC register. */
    wr(ch, (1u << 27) | ((uint32_t)reg << 4) | (count - 1));
    uint32_t status;
    do {
        status = rd(ch + 8);
    } while (!(status & 1) && mach_absolute_time() < limit);
    if ((status & 0xf) != 1) return false;
    uint32_t data[2] = {rd(ch + 0x18), count > 4 ? rd(ch + 0x1c) : 0};
    for (unsigned i = 0; i < count; i++) out[i] = (uint8_t)(data[i / 4] >> (8 * (i % 4)));
    return true;
}

/*
 * The calendar from the PM8150 RTC (z90). The RTC (SID 0 peripheral 0x60, RDATA0..3 at 0x48, seconds, little endian,
 * as Linux rtc-pm8xxx reads it; no code taken) keeps counting while the tablet is off, but Qualcomm's Android leaves it
 * unwritten and keeps wall time as RTC + an offset of its own. Boot argument pong_rtc_offset=<seconds> is that offset,
 * read under MinsOS as `date +%s` minus /sys/class/rtc/rtc0/since_epoch (11-15: 1794751827 - 179434276). Read only.
 */
static void rtc_set_calendar(void)
{
    uint64_t offset = 0;
    uint8_t a[4] = {0}, b0 = 0;
    uint32_t secs;

    if (!PE_parse_boot_argn("pong_rtc_offset", &offset, sizeof(offset)) || !offset) return;
    find_channel(&rtc);
    if (!read_registers(&rtc, 0x48, a, 4) || !read_registers(&rtc, 0x48, &b0, 1)) {
        pmsg_log("[PONG_RTC] fail: read found=%d\n", rtc.found);
        return;
    }
    if (b0 < a[0] && !read_registers(&rtc, 0x48, a, 4)) return;   /* byte 0 wrapped between the reads */
    secs = (uint32_t)a[0] | ((uint32_t)a[1] << 8) | ((uint32_t)a[2] << 16) | ((uint32_t)a[3] << 24);
    if (!secs) return;
    clock_set_calendar_microtime((clock_sec_t)(offset + secs), 0);
    pmsg_log("[PONG_RTC] rtc=%u offset=%llu calendar=%llu\n", secs, offset, offset + secs);
}

static void look(struct key *k, bool down, unsigned key_idx)
{
    bool steady = k->last == down;
    k->last = down;
    if (!k->usable || !steady) return;
    if (!k->live) { if (!down) k->live = true; return; }
    if (k->down == down) return;
    k->down = down;
    pong_touch_post(down ? PONG_BUTTON_DOWN : PONG_BUTTON_UP, k->code, 0, 0);
    printf("Pong keys: %u %s\n", k->code, down ? "down" : "up");
    if (log_count[key_idx] < 5) {
        log_count[key_idx]++;
        const char *name = (key_idx == 0) ? "POWER" : (key_idx == 1 ? "VOL_UP" : "VOL_DOWN");
        pmsg_log("[PONG_KEYS] event: %s %s (count=%u)\n", name, down ? "down" : "up", log_count[key_idx]);
    }
}

/*
 * Book cover hall sensor (pong_buttons bit 2, value 4): TLMM GPIO 157 (west tile), active low (closed = 0), configured
 * as the stock pinctrl hall_default does (gpio, input, bias-disable, 2 mA) -- the one register write in this file.
 * Closing the cover presses the power key once if the display is on; opening it presses it once if the display is off.
 * "On" is the window server's last display power request (z104) when it has made one, else what this code did last.
 * The first steady reading is only learnt (a pin that never changes never presses anything).
 */
#define COVER_GPIO_PHYS (0x0f100000UL + 157 * 0x1000UL)
extern int pong_panel_power_last(void);         /* bsd/dev/pong_backlight_t970.c: -1 none yet, 0 off, 1 on */
static vm_offset_t cover_va;
static int cover_seen = -1, cover_state = -1;
static unsigned cover_count;
static bool cover_locked, cover_release;
static uint32_t pong_cover_edges, pong_cover_presses;  /* (for a debugger; pmsg shows each edge) */

static void cover_poll(void)
{
    if (cover_release) {
        pong_touch_post(PONG_BUTTON_UP, PONG_BUTTON_POWER, 0, 0);
        cover_release = false;
        return;
    }
    if (!cover_va) {
        cover_va = ml_io_map(COVER_GPIO_PHYS, 0x1000);
        if (!cover_va) return;
        wr(cover_va, 0);                        /* CFG: function gpio, input, no pull, 2 mA */
    }
    int v = (int)(rd(cover_va + 4) & 1);        /* IN_OUT bit 0: 1 open, 0 closed */
    if (v != cover_seen) {
        cover_seen = v;
        cover_count = 0;
        return;
    }
    if (++cover_count < 3 || v == cover_state) return;      /* three equal reads, about 100 ms */
    int was = cover_state;
    cover_state = v;
    if (was < 0) return;
    pong_cover_edges++;
    int last = pong_panel_power_last();
    bool on = last >= 0 ? last != 0 : !cover_locked;
    bool press = v == 0 ? on : !on;
    if (press) {
        cover_locked = v == 0;
        pong_touch_post(PONG_BUTTON_DOWN, PONG_BUTTON_POWER, 0, 0);
        cover_release = true;
        pong_cover_presses++;
    }
    pmsg_log("[PONG_COVER] %s press=%u panel=%d\n", v ? "open" : "closed", press, last);
}

static void keys_thread(__unused void *arg, __unused wait_result_t wait_res)
{
    delay_for_interval(buttons_delay_seconds, NSEC_PER_SEC);
    pmsg_log("[PONG_KEYS] init: thread delay=%u s mask=0x%x\n", buttons_delay_seconds, buttons_mask);
    uint64_t start_time = mach_absolute_time();
    bool summary_logged = false;
    unsigned failures = 0;
    /* Create the userland node before read-only PMIC verification. */
    if (!pong_buttons_device_ready()) {
        pmsg_log("[PONG_KEYS] fail: devfs /dev/pong-buttons ready failed\n");
        goto out;
    }
    if (!configuration()) {
        printf("Pong keys: missing/incompatible DT; SKIP\n");
        goto out;
    }
    uint32_t version = rd(core);
    if (version < 0x50000000 || version >= 0x80000000) {
        pmsg_log("[PONG_KEYS] fail: unsupported arbiter version 0x%08x\n", version);
        pmsg_log("[PONG_KEYS] regs: feat=%08x map0=%08x own0=%08x\n", rd(core + 4), rd(core + 0x900), rd(cnfg + 0x700));
        printf("Pong keys: unsupported arbiter version %x; SKIP\n", version);
        goto out;
    }
    v7 = version >= 0x70000000;
    channels = rd(core + 4) & 0x7ff;
    if (!channels || channels > (v7 ? 1024u : 512u)) {
        pmsg_log("[PONG_KEYS] fail: invalid channel count %u\n", channels);
        printf("Pong keys: invalid channel count %u; SKIP\n", channels);
        goto out;
    }

    bool enable_volume = (buttons_mask & 1) != 0;
    bool enable_power = (buttons_mask & 2) != 0;

    find_channel(&pon);
    if (enable_volume) find_channel(&pin);
    rtc_set_calendar();

    uint8_t id[2] = {0, 0}, state = 0, c[8];

    /* Verify PON peripheral (id[0] == 1, id[1] in 1..9) */
    if (read_registers(&pon, 4, id, 2) && id[0] == 1 && id[1] >= 1 && id[1] <= 9 &&
        read_registers(&pon, 0x10, &state, 1)) {
        bool gen3 = (id[1] == 9);
        uint8_t pwr_mask = gen3 ? 0x80 : 0x01;
        uint8_t voldn_mask = gen3 ? 0x40 : 0x02;
        if (enable_power) {
            keys[0].usable = true;
            keys[0].last = (state & pwr_mask) != 0;
        }
        if (enable_volume) {
            keys[2].usable = true;
            keys[2].last = (state & voldn_mask) != 0;
        }
    } else {
        pmsg_log("[PONG_KEYS] fail: PON verify failed id[0]=0x%02x id[1]=0x%02x found=%d\n",
                 id[0], id[1], pon.found);
    }

    /* Verify Volume Up GPIO pin peripheral (id[0] == 0x10, id[1] in 1..0x15) */
    if (enable_volume && pin.found) {
        uint8_t pin_id[2] = {0, 0};
        if (read_registers(&pin, 4, pin_id, 2) && pin_id[0] == 0x10 &&
            pin_id[1] >= 1 && pin_id[1] <= 0x15 &&
            read_registers(&pin, 0x40, c, 8) && (c[0] & 3) == 0 && (c[2] & 7) < 4 && (c[6] & 0x80) &&
            read_registers(&pin, 0x10, &state, 1)) {
            keys[1].usable = true;
            keys[1].last = (state & 1) == 0;
        } else {
            pmsg_log("[PONG_KEYS] fail: PIN verify failed id[0]=0x%02x id[1]=0x%02x c[0]=0x%02x c[6]=0x%02x\n",
                     pin_id[0], pin_id[1], c[0], c[6]);
        }
    }

    if (!(keys[0].usable || keys[1].usable || keys[2].usable)) {
        pmsg_log("[PONG_KEYS] fail: no usable keys (mask=0x%x)\n", buttons_mask);
        printf("Pong keys: no verified input peripheral; SKIP\n");
        goto out;
    }


    for (unsigned i = 0; i < 3; i++) keys[i].live = keys[i].usable && !keys[i].last;

    pmsg_log("[PONG_KEYS] ready: arbiter v%u ch=%u PON_ch=%u PIN_ch=%u pwr=%u up=%u dn=%u mask=0x%x\n",
             v7 ? 7 : 5, channels, pon.channel, pin.channel,
             keys[0].usable, keys[1].usable, keys[2].usable, buttons_mask);
    printf("Pong keys: arbiter v%u channels=%u PON=%u GPIO=%u; power=%u up=%u down=%u mask=0x%x\n",
           v7 ? 7 : 5, channels, pon.channel, pin.channel,
           keys[0].usable, keys[1].usable, keys[2].usable, buttons_mask);

    bool gen3 = (id[1] == 9);
    uint8_t pwr_mask = gen3 ? 0x80 : 0x01;
    uint8_t voldn_mask = gen3 ? 0x40 : 0x02;

    for (;;) {
        bool good = true;

        if (power_down_started) break;
        if (pon_pause) {                 /* `ponstat` reads the same observer channel */
            delay_for_interval(10, NSEC_PER_MSEC);
            continue;
        }

        if (keys[0].usable || keys[2].usable) {
            if (read_registers(&pon, 0x10, &state, 1)) {
                if (keys[0].usable) look(&keys[0], (state & pwr_mask) != 0, 0);
                if (keys[2].usable) look(&keys[2], (state & voldn_mask) != 0, 2);
            } else {
                good = false;
            }
        }

        if (keys[1].usable) {
            if (read_registers(&pin, 0x10, &state, 1)) {
                look(&keys[1], (state & 1) == 0, 1);
            } else {
                good = false;
            }
        }

        if (buttons_mask & 4) cover_poll();

        failures = good ? 0 : failures + 1;
        if (!summary_logged) {
            uint64_t elapsed_ns = 0;
            absolutetime_to_nanoseconds(mach_absolute_time() - start_time, &elapsed_ns);
            if (elapsed_ns >= 60ULL * NSEC_PER_SEC) {
                pmsg_log("[PONG_KEYS] state: pwr=%u/%u up=%u/%u dn=%u/%u fail=%u\n",
                         keys[0].usable, keys[0].down, keys[1].usable, keys[1].down,
                         keys[2].usable, keys[2].down, failures);
                summary_logged = true;
            }
        }
        if (failures >= 8) {
            for (unsigned i = 0; i < 3; i++) {
                if (keys[i].down) pong_touch_post(PONG_BUTTON_UP, keys[i].code, 0, 0);
            }
            pmsg_log("[PONG_KEYS] fail: repeated observer read failures; stopping\n");
            printf("Pong keys: repeated observer read failure; stop optional polling\n");
            break;
        }

        /* Check if any key is currently transitioning (settling debounce) */
        bool settling = false;
        for (unsigned i = 0; i < 3; i++) {
            if (keys[i].usable && keys[i].live && keys[i].last != keys[i].down) settling = true;
        }

        /* Polling interval: 16ms during settling, 32ms steady (>= 16ms rule) */
        uint64_t deadline = 0;
        clock_interval_to_deadline(settling ? 16 : 32, NSEC_PER_MSEC, &deadline);
        assert_wait_deadline((event_t)keys, THREAD_UNINT, deadline);
        thread_block(THREAD_CONTINUE_NULL);
    }

out:
    if (!summary_logged) {
        uint64_t elapsed_ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time() - start_time, &elapsed_ns);
        if (elapsed_ns < 60ULL * NSEC_PER_SEC) {
            delay_for_interval((uint32_t)((60ULL * NSEC_PER_SEC - elapsed_ns) / NSEC_PER_SEC), NSEC_PER_SEC);
        }
        pmsg_log("[PONG_KEYS] state: pwr=%u/%u up=%u/%u dn=%u/%u fail=%u\n",
                 keys[0].usable, keys[0].down, keys[1].usable, keys[1].down,
                 keys[2].usable, keys[2].down, failures);
    }
    thread_terminate(current_thread());
}

/* ---- power off and restart through the PMIC ----------------------------------------------------------------
 * Nothing answers PEHaltRestart on this board (panic "Halt/Restart Timed Out" 30 s later) and PSCI SYSTEM_RESET
 * returns without a reset (both measured 11-10), so "power off" in iPadOS left the tablet running. The stock
 * kernel's way: gts7xlwifi.dts restart@c264000 "qcom,pshold" and qcom,power-on@800 with "qcom,system-reset" on the
 * PM8150 (SID 0). The PON peripheral says what PS_HOLD going low means; then PS_HOLD is dropped.
 * Values as Linux drivers/input/misc/pm8941-pwrkey.c (no code taken): PS_HOLD_RST_CTL 0x5a type [3:0], 4 = shutdown;
 * PS_HOLD_RST_CTL2 0x5b bit 7 = enable, cleared while the type changes. SPMI write as spmi-pmic-arb.c for arbiter
 * v5: the peripheral's channel at chnls + 0x10000 * apid, WDATA0 +0x10, CMD +0 (extended write long = opcode 0),
 * STATUS +8; only for a channel this execution environment (0) owns.
 * A restart leaves the type as the boot loader set it: dropping PS_HOLD alone restarted the tablet on 11-10.
 * With a charger or USB host attached the PMIC powers the board up again right after a shutdown.
 */
void pong_power_down(int howto);
void pong_shutdown_failsafe(int howto);

static bool write_register(const struct peripheral *p, uint8_t reg, uint8_t value)
{
    static vm_offset_t ch;

    if (!p->found || v7 || !chnls_pa || !cnfg) return false;
    if ((rd(cnfg + 0x700 + 4 * p->channel) & 7) != 0) return false;
    if (!ch) ch = ml_io_map(chnls_pa + 0x10000ULL * p->channel, 0x1000);
    if (!ch) return false;
    uint64_t limit = 0;
    clock_interval_to_deadline(2000, NSEC_PER_USEC, &limit);
    wr(ch + 0x10, value);
    wr(ch, (uint32_t)reg << 4);
    uint32_t status;
    do {
        status = rd(ch + 8);
    } while (!(status & 1) && mach_absolute_time() < limit);
    return (status & 0xf) == 1;
}

/* The boot loader's restart reason: PM8150 PON_SOFT_RB_SPARE (0x8f), bits 7:1 on this PON generation, values as
 * Linux drivers/power/reset/qcom-pon.c with "qcom,pm8998-pon" and pm8150.dtsi (mode-recovery = 1, mode-bootloader = 2;
 * no code taken). The stock kernel sets it next to the IMEM word; the IMEM word alone came back as a normal boot
 * (11-10). The key polling stops for good: the caller restarts the board next. */
/* The line of the USB `ponstat`: PON reasons 0x08..0x0f, PS_HOLD reset control 0x5a/0x5b, the spare 0x8f and the
 * on/off/fault reasons 0xc0..0xc7 of the PM8150 (generation 2). Reads only; the key polling waits meanwhile. */
int pong_pon_dump(char *out, size_t cap);
int pong_pon_dump(char *out, size_t cap)
{
    uint8_t r[8] = {0}, c[8] = {0}, ctl[2] = {0}, spare = 0;
    bool ok;

    if (!out || cap < 96) return -1;
    __atomic_store_n(&pon_pause, 1, __ATOMIC_RELEASE);
    delay_for_interval(80, NSEC_PER_MSEC);          /* the polling loop's last read is over */
    ok = read_registers(&pon, 0x08, r, 8) && read_registers(&pon, 0x5a, ctl, 2) &&
        read_registers(&pon, 0x8f, &spare, 1) && read_registers(&pon, 0xc0, c, 8);
    __atomic_store_n(&pon_pause, 0, __ATOMIC_RELEASE);
    snprintf(out, cap, "ponstat: ok=%d pon=%d r08 %02x %02x %02x %02x %02x %02x %02x %02x pshold %02x/%02x spare %02x "
        "c0 %02x %02x %02x %02x %02x %02x %02x %02x\n", ok, pon.found, r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7],
        ctl[0], ctl[1], spare, c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]);
    return ok ? 0 : -1;
}

/* What the last pong_pmic_restart_reason() did, for the reply of the USB command that asked for it:
 * bits 7:0 spare before, 15:8 spare after, 16 ok, 17 PS_HOLD made a warm reset, 31:24 PS_HOLD type after. */
extern uint32_t pong_pmic_restart_result;
uint32_t pong_pmic_restart_result;

/* PS_HOLD going low becomes a warm reset (type 1): the restart reason and the IMEM word survive it whatever the
 * boot loader left in the register. Same register pair and order as the power-off above. */
static bool pshold_warm(uint8_t *after)
{
    uint8_t ctl = 0, ctl2 = 0;

    if (!read_registers(&pon, 0x5a, &ctl, 1) || !read_registers(&pon, 0x5b, &ctl2, 1) ||
        !write_register(&pon, 0x5b, (uint8_t)(ctl2 & 0x7f))) return false;
    delay_for_interval(1, NSEC_PER_MSEC);
    return write_register(&pon, 0x5a, (uint8_t)((ctl & 0xf0) | 1)) && write_register(&pon, 0x5b, (uint8_t)(ctl2 | 0x80)) &&
           read_registers(&pon, 0x5a, after, 1) && (*after & 0x0f) == 1;
}

bool pong_pmic_restart_reason(unsigned reason);
bool pong_pmic_restart_reason(unsigned reason)
{
    uint8_t was = 0, now = 0, type = 0;
    const bool warm = (reason & 0x100) != 0;   /* bit 8: also make PS_HOLD a warm reset */

    reason &= 0xff;

    if (reason > 0x7f) return false;
    __atomic_store_n(&power_down_started, 1, __ATOMIC_RELEASE);
    delay_for_interval(80, NSEC_PER_MSEC);          /* the polling loop's last read is over */
    const uint8_t want = (uint8_t)((reason << 1) & 0xfe);
    bool ok = read_registers(&pon, 0x8f, &was, 1) && write_register(&pon, 0x8f, (uint8_t)((was & 1) | want)) &&
        read_registers(&pon, 0x8f, &now, 1) && (now & 0xfe) == want;

    const bool warmed = warm && ok && pshold_warm(&type);

    pong_pmic_restart_result = was | (uint32_t)now << 8 | (ok ? 1u << 16 : 0) | (warmed ? 1u << 17 : 0) | (uint32_t)type << 24;
    pmsg_log("[PONG_PWR] restart reason %u: spare %02x>%02x ok=%d warm=%d type %02x\n", reason, was, now, ok, warmed, type);
    return ok;
}

/* howto: reboot(2) flags. Returns only when the board stayed up. */
void pong_power_down(int howto)
{
    static vm_offset_t pshold;
    bool halt = (howto & RB_HALT) != 0;

    if (__atomic_exchange_n(&power_down_started, 1, __ATOMIC_ACQUIRE)) return;
    delay_for_interval(80, NSEC_PER_MSEC);          /* the polling loop's last read is over */
    if (halt) {
        uint8_t ctl = 0, ctl2 = 0, after = 0, after2 = 0;
        bool ok = read_registers(&pon, 0x5a, &ctl, 1) && read_registers(&pon, 0x5b, &ctl2, 1) &&
            write_register(&pon, 0x5b, (uint8_t)(ctl2 & 0x7f));

        if (ok) {
            delay_for_interval(1, NSEC_PER_MSEC);   /* a few sleep clock cycles between the enable bit's writes */
            ok = write_register(&pon, 0x5a, (uint8_t)((ctl & 0xf0) | 4)) &&
                write_register(&pon, 0x5b, (uint8_t)(ctl2 | 0x80)) &&
                read_registers(&pon, 0x5a, &after, 1) && read_registers(&pon, 0x5b, &after2, 1) &&
                (after & 0x0f) == 4 && (after2 & 0x80);
        }
        pmsg_log("[PONG_PWR] off: pon=%d ctl %02x>%02x ctl2 %02x>%02x ok=%d\n", pon.found, ctl, after, ctl2, after2, ok);
        if (!ok) {
            /* PS_HOLD would restart the board instead: leave it, the caller goes on as before */
            __atomic_store_n(&power_down_started, 0, __ATOMIC_RELEASE);
            return;
        }
    }
    if (!pshold) pshold = ml_io_map(0x0c264000UL, 0x1000);
    if (!pshold) {
        pmsg_log("[PONG_PWR] no PS_HOLD mapping\n");
        return;
    }
    pmsg_log("[PONG_PWR] dropping PS_HOLD (%s)\n", halt ? "off" : "restart");
    wr(pshold, 0);
    delay_for_interval(1000, NSEC_PER_MSEC);
    pmsg_log("[PONG_PWR] PS_HOLD dropped, still running\n");
}

/* pong_panic_restart=1: a panic restarts the board instead of waiting for a hand on the keys. The mapping is made at
 * boot, a panic cannot make one. Without the argument this returns and the panic screen stays, as before. */
static vm_offset_t panic_pshold;
void pong_panic_restart(void);
void pong_panic_restart(void)
{
    if (!panic_pshold) return;
    pmsg_log("[PONG_PWR] panic: dropping PS_HOLD\n");
    wr(panic_pshold, 0);
}

static void shutdown_failsafe_fire(thread_call_param_t howto, __unused thread_call_param_t p1)
{
    pmsg_log("[PONG_PWR] shutdown stalled after the data volume was unmounted\n");
    pong_power_down((int)(uintptr_t)howto);
}

/* reboot_kernel() calls this once the writable volumes are unmounted: if the rest of the shutdown (the sealed system
 * volume's unmount took minutes on the same tablet, UniXNU-gts7xlwifi t970-shutdown-failsafe.patch) is not over in
 * pong_shutdown_wait seconds (default 10, 0 = off), the board is powered down or restarted from here. */
void pong_shutdown_failsafe(int howto)
{
    static thread_call_t call;
    uint32_t seconds = 10;
    uint64_t deadline = 0;

    (void)PE_parse_boot_argn("pong_shutdown_wait", &seconds, sizeof(seconds));
    if (!seconds || (howto & RB_PANIC) || call) return;
    call = thread_call_allocate(shutdown_failsafe_fire, (thread_call_param_t)(uintptr_t)(unsigned)howto);
    if (!call) return;
    clock_interval_to_deadline(seconds, NSEC_PER_SEC, &deadline);
    thread_call_enter_delayed(call, deadline);
    pmsg_log("[PONG_PWR] shutdown failsafe armed, %u s\n", seconds);
}

void pong_buttons_init(void)
{
    thread_t th = THREAD_NULL;
    bool parsed = PE_parse_boot_argn("pong_buttons", &buttons_mask, sizeof(buttons_mask));
    (void)PE_parse_boot_argn("pong_buttons_delay", &buttons_delay_seconds, sizeof(buttons_delay_seconds));
    if (buttons_delay_seconds > 30) buttons_delay_seconds = 30;
    uint32_t panic_restart = 0;
    if (PE_parse_boot_argn("pong_panic_restart", &panic_restart, sizeof(panic_restart)) && panic_restart == 1) {
        panic_pshold = ml_io_map(0x0c264000UL, 0x1000);
    }
    if (!parsed || (buttons_mask & 3) == 0) return;
    if (buttons_init_started) return;
    buttons_init_started = true;
    if (kernel_thread_start(keys_thread, NULL, &th) == KERN_SUCCESS) thread_deallocate(th);
    else pmsg_log("[PONG_KEYS] fail: kernel_thread_start\n");
}
#endif
