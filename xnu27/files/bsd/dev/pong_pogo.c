/* Pong Pogo Keyboard & Touchpad Driver for SM-T970 (SM8250 / Kona).
 * Book Cover Keyboard (EF-DT970): an STM32 MCU at I2C 0x2a, bit-banged on the qup9 pins in GPIO mode:
 *   TLMM South: GPIO 43 CONN detect (in, high = attached), GPIO 70 VDD_EN (3.3 V LDO), GPIO 125 SDA, GPIO 126 SCL
 *   TLMM North: GPIO 31 INT (in, active low, pull-up)
 * Protocol and power handling follow JeyKul's gts7xl-mainline samsung-stm32-pogo.c (0001, 0004, 0030, 0046).
 *
 * Start: boot argument pong_pogo=1, or USB `pogo on` (z102). USB `pogo` shows the line levels, handshake replies,
 * frame counters and the last keys (row/column/usage); `pogo off` cuts the cover's power and stops reading.
 * Key, pointer and attach events go to /dev/pong-touch through pong_touch_post() (userland/touch.c turns them into
 * HID services; a dylib without that bridge drops types above PONG_TOUCH_UP).
 */

#include <pexpert/arm64/board_config.h>
#if defined(PONG)
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/pong_input.h>
#include <kern/sched_prim.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
extern void thread_deallocate(thread_t thread);
extern void pong_ramoops_diagnostic_write(const char *buf, int len);

#define TLMM_SOUTH_PHYS         0x0f500000UL
#define TLMM_NORTH_PHYS         0x0f900000UL

/* One 4 KiB window per pin (CFG at +0, IO at +4), not the 1 MiB tiles: ml_io_map space has run out before. */
enum { P_CONN, P_VDD, P_SDA, P_SCL, P_INT, P_COUNT };
static const struct {
	vm_offset_t tile;
	unsigned pin;
} pogo_pins[P_COUNT] = {
	{ TLMM_SOUTH_PHYS, 43 }, { TLMM_SOUTH_PHYS, 70 }, { TLMM_SOUTH_PHYS, 125 }, { TLMM_SOUTH_PHYS, 126 },
	{ TLMM_NORTH_PHYS, 31 },
};
static vm_offset_t pin_va[P_COUNT];
#define GPIO_CFG(p)             (pin_va[p])
#define GPIO_IO(p)              (pin_va[p] + 4)
#define CFG_OE                  (1u << 9)
#define IO_OUT                  (1u << 1)

#define POGO_I2C_ADDR           0x2a
#define POGO_HDR_SIZE           3

#define POGO_ID_MCU             1
#define POGO_ID_TOUCHPAD        2
#define POGO_ID_KEYPAD          3
#define POGO_ID_HALL            4

#define POGO_CMD_GET_MODE       0x01
#define POGO_CMD_GET_FW_VERSION 0x02
#define POGO_CMD_ABORT          0x17

#define POGO_MODE_APP           1
#define POGO_MODE_EXCEPTION     3

#define POGO_TP_MAX_X           2560
#define POGO_TP_MAX_Y           1600
#define POGO_TP_ICON_EVENT      0x8000
#define POGO_TP_ICON_DOWN       0x0001
#define POGO_TP_FINGER_EXIST    0x01

#define POGO_REPOWER_MS         250     /* the connect line stable this long before the cover is powered again (0030) */
#define POGO_DETACH_MS          2000    /* and low this long before userland hears of a detach (0048 tablet switch) */

static uint32_t pogo_i2c_delay_us = 4; /* ~100 kHz */
static volatile int pogo_run;           /* 1 = read the cover; 0 = power it off and idle */
/* Diagnostics (USB only, z145): half85all saw the connect line (GPIO 43) at 0 with the cover on and off. `pogo vdd 1`
 * holds the cover's 3.3 V on whatever the line says (does the line need it?); `pogo pull N` sets GPIO 43's bias
 * (0 none as stock, 1 down, 3 up: is the line driven or floating?). Both reset to stock by `pogo vdd 0` / `pogo pull 0`. */
static volatile int pogo_vdd_force;
/* Options, off by default (boot argument pong_pogo_opt=<bits>, USB `pogo opt N`), not tried on the device yet (z112):
 *   1  two fingers on the trackpad scroll (PONG_POINTER_SCROLL, raw deltas; scale and direction are userland's)
 *   2  a trackpad click pulses the vibration motor for pong_pogo_buzz ms (default 20; the cover clicks physically too) */
#define POGO_OPT_SCROLL         1u
#define POGO_OPT_CLICK_BUZZ     2u
static volatile uint32_t pogo_opt;
static uint32_t pogo_buzz_ms = 20;
extern int pong_haptic_pulse(uint32_t ms);
static int pogo_thread_started;

/* What USB `pogo` reports; written by the pogo thread only. */
static struct {
	uint32_t attach, detach, cuts, handshakes, hs_fail, frames[5], empty, hdr_err, pay_err, nak, bus_low;
	uint8_t mcu_ver[4], mode, tc_ver[6], tc_res[4];
	bool powered, announced;
	uint8_t last_id, last_len, last[16];
	struct {
		uint8_t row, col, down;
		uint16_t mapped;
	} keys[8];
	uint32_t key_count;
	uint32_t tp_fingers, scrolls;
	uint32_t conn_edges;            /* changes of the connect line seen by the loop */
	int buzz_rc;
} st;

static inline uint32_t
rd(vm_offset_t address)
{
	return *(volatile uint32_t *)address;
}

static inline void
wr(vm_offset_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
	__asm__ volatile("dsb sy" ::: "memory");
}

static void
sleep_us(uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

static void
sleep_ms(uint32_t ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	assert_wait_deadline((event_t)&pin_va, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static uint64_t
now_ms(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_MSEC;
}

static void
pmsg_log(const char *fmt, ...)
{
	char buf[128];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (n > 0) {
		if (n >= (int)sizeof(buf)) {
			n = (int)sizeof(buf) - 1;
		}
		pong_ramoops_diagnostic_write(buf, n);
	}
}

static inline int
pin_get(int p)
{
	return rd(GPIO_IO(p)) & 1;
}

/* Open drain: release (OE off, the pull-up lifts it) or drive the output latch's 0. */
static inline void
od_set(int p, int hi)
{
	if (hi) {
		wr(GPIO_CFG(p), rd(GPIO_CFG(p)) & ~CFG_OE);
	} else {
		wr(GPIO_IO(p), rd(GPIO_IO(p)) & ~IO_OUT);
		wr(GPIO_CFG(p), rd(GPIO_CFG(p)) | CFG_OE);
	}
}

static inline void
scl_set(int hi)
{
	od_set(P_SCL, hi);
	if (hi) {
		/* Bounded clock stretching wait (max 40 us) */
		for (int i = 0; i < 20 && !pin_get(P_SCL); i++) {
			sleep_us(2);
		}
	}
}

static inline void
sda_set(int hi)
{
	od_set(P_SDA, hi);
}

static inline void
pwr_set(int on)
{
	wr(GPIO_IO(P_VDD), on ? (rd(GPIO_IO(P_VDD)) | IO_OUT) : (rd(GPIO_IO(P_VDD)) & ~IO_OUT));
}

static inline void
i2c_delay(void)
{
	sleep_us(pogo_i2c_delay_us);
}

static void
i2c_start(void)
{
	sda_set(1);
	scl_set(1);
	i2c_delay();
	sda_set(0);
	i2c_delay();
	scl_set(0);
	i2c_delay();
}

static void
i2c_stop(void)
{
	sda_set(0);
	i2c_delay();
	scl_set(1);
	i2c_delay();
	sda_set(1);
	i2c_delay();
}

static int
i2c_write_byte(uint8_t byte)
{
	for (int i = 7; i >= 0; i--) {
		sda_set((byte >> i) & 1);
		i2c_delay();
		scl_set(1);
		i2c_delay();
		scl_set(0);
		i2c_delay();
	}
	/* Read ACK from slave */
	sda_set(1);
	i2c_delay();
	scl_set(1);
	i2c_delay();
	int ack = pin_get(P_SDA) == 0 ? 0 : -1;
	scl_set(0);
	i2c_delay();
	return ack;
}

static uint8_t
i2c_read_byte(int send_ack)
{
	uint8_t byte = 0;
	sda_set(1);
	for (int i = 7; i >= 0; i--) {
		i2c_delay();
		scl_set(1);
		i2c_delay();
		if (pin_get(P_SDA)) {
			byte |= (1u << i);
		}
		scl_set(0);
		i2c_delay();
	}
	/* Send ACK (0) or NAK (1) */
	sda_set(send_ack ? 0 : 1);
	i2c_delay();
	scl_set(1);
	i2c_delay();
	scl_set(0);
	i2c_delay();
	sda_set(1);
	return byte;
}

static int
pogo_xfer(const uint8_t *tx, int txlen, uint8_t *rx, int rxlen)
{
	if (!pin_get(P_SCL) || !pin_get(P_SDA)) {
		st.bus_low++;
		return -1;
	}

	if (tx && txlen > 0) {
		i2c_start();
		if (i2c_write_byte((POGO_I2C_ADDR << 1) | 0) != 0) {
			i2c_stop();
			st.nak++;
			return -2;
		}
		for (int i = 0; i < txlen; i++) {
			if (i2c_write_byte(tx[i]) != 0) {
				i2c_stop();
				st.nak++;
				return -3;
			}
		}
		i2c_stop();
	}

	if (rx && rxlen > 0) {
		i2c_start();
		if (i2c_write_byte((POGO_I2C_ADDR << 1) | 1) != 0) {
			i2c_stop();
			st.nak++;
			return -4;
		}
		for (int i = 0; i < rxlen; i++) {
			rx[i] = i2c_read_byte(i < rxlen - 1);
		}
		i2c_stop();
	}

	return 0;
}

static int
pogo_reg_read(uint8_t id, uint8_t reg, uint8_t *val, uint32_t len)
{
	uint8_t req[3] = { 4, 0, id };
	if (pogo_xfer(req, 3, NULL, 0) != 0) return -1;
	if (pogo_xfer(&reg, 1, NULL, 0) != 0) return -2;
	uint8_t hdr[3] = { 0 };
	if (pogo_xfer(NULL, 0, hdr, 3) != 0) return -3;
	uint32_t size = hdr[0] | (hdr[1] << 8);
	if (size <= 3 || size - 3 > len) return -4;
	if (pogo_xfer(NULL, 0, val, size - 3) != 0) return -5;
	return (int)(size - 3);
}

static int
pogo_reg_write(uint8_t id, uint8_t reg)
{
	uint8_t req[3] = { 4, 0, id };
	if (pogo_xfer(req, 3, NULL, 0) != 0) return -1;
	if (pogo_xfer(&reg, 1, NULL, 0) != 0) return -2;
	return 0;
}

/* (row, column) -> HID page << 8 | usage, from the DT linux,keymap (stock pogo_kpd keymap1 = JeyKul 0001).
 * Samsung-only codes without a HID meaning (FN 464, TOUCHPAD_ON/OFF 531/532, 0x2bd/0x2c1/0x2c2/0x2c6) send nothing;
 * USB `pogo` shows their row/column so they can be named on the device. */
static const uint16_t pogo_keymap[8][24] = {
	{ 0x0000, 0x0000, 0x0000, 0x0000, 0x071d, 0x0764, 0x0000, 0x0719, 0x0710, 0x0751, 0x0000, 0x072c, 0x0752, 0x0000, 0x0000, 0x0000, 0x0729, 0x0cea, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000 }, /* row 0 */
	{ 0x0000, 0x0000, 0x0000, 0x07e3, 0x0704, 0x071b, 0x0707, 0x0705, 0x0000, 0x0736, 0x0737, 0x0738, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0ce9, 0x0000, 0x0000, 0x0000, 0x0000, 0x074a, 0x0000 }, /* row 1 */
	{ 0x0000, 0x0000, 0x0790, 0x0000, 0x0714, 0x0000, 0x0706, 0x0709, 0x070d, 0x070e, 0x070f, 0x0733, 0x0000, 0x0728, 0x0000, 0x0000, 0x0c40, 0x0cb6, 0x0000, 0x0000, 0x0000, 0x0000, 0x074b, 0x0000 }, /* row 2 */
	{ 0x0000, 0x0000, 0x07e2, 0x0000, 0x072b, 0x071a, 0x0708, 0x070a, 0x070b, 0x070c, 0x0734, 0x0713, 0x0000, 0x0000, 0x0000, 0x0000, 0x0c40, 0x0ccd, 0x0000, 0x0000, 0x0000, 0x0000, 0x074e, 0x0000 }, /* row 3 */
	{ 0x0739, 0x07e6, 0x0000, 0x0000, 0x071e, 0x071f, 0x0720, 0x0715, 0x0718, 0x0725, 0x0712, 0x0727, 0x0000, 0x0000, 0x0000, 0x0731, 0x0c70, 0x0cb5, 0x0000, 0x0000, 0x0000, 0x0000, 0x074d, 0x0000 }, /* row 4 */
	{ 0x0000, 0x07e0, 0x0000, 0x074f, 0x0735, 0x073d, 0x0740, 0x0717, 0x071c, 0x0743, 0x072f, 0x072a, 0x0000, 0x072d, 0x0000, 0x0730, 0x0c6f, 0x0ccf, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000 }, /* row 5 */
	{ 0x07e5, 0x0750, 0x0000, 0x0000, 0x073a, 0x073c, 0x073f, 0x0721, 0x0724, 0x0742, 0x0726, 0x0745, 0x0711, 0x0000, 0x0000, 0x0000, 0x07e3, 0x074c, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000 }, /* row 6 */
	{ 0x07e1, 0x0000, 0x0000, 0x0716, 0x0729, 0x073b, 0x073e, 0x0722, 0x0723, 0x0741, 0x072e, 0x0744, 0x0000, 0x0746, 0x074c, 0x0000, 0x0ce2, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000 }, /* row 7 */
};

static uint32_t pogo_held_keys[6] = { 0 }; /* 192 bits */

static void
pogo_release_all_keys(void)
{
	for (unsigned r = 0; r < 8; r++) {
		for (unsigned c = 0; c < 24; c++) {
			unsigned bit = r * 24 + c;
			if (pogo_held_keys[bit / 32] & (1u << (bit % 32))) {
				uint16_t mapped = pogo_keymap[r][c];
				uint32_t page = mapped >> 8;
				uint32_t usage = mapped & 0xff;
				if (page != 0 && usage != 0) {
					pong_touch_post(PONG_KEY_UP, page, usage, 0);
				}
				pogo_held_keys[bit / 32] &= ~(1u << (bit % 32));
			}
		}
	}
}

static uint32_t tp_prev_x = 0;
static uint32_t tp_prev_y = 0;
static bool tp_prev_down = false;
static bool tp_prev_btn = false;
static bool tp_prev_scroll = false;
static uint32_t tp_prev_slot = 3;     /* the finger slot the pointer follows; a new slot restarts the deltas */

static void
pogo_release_trackpad(void)
{
	if (tp_prev_btn) {
		pong_touch_post(PONG_POINTER_BUTTON, 0, 0, 0);
		tp_prev_btn = false;
	}
	tp_prev_down = false;
	tp_prev_scroll = false;
}

static void
pogo_process_keypad(const uint8_t *data, uint32_t len)
{
	unsigned num_events = len / 2;
	for (unsigned i = 0; i < num_events; i++) {
		uint16_t ev = data[i * 2] | (data[i * 2 + 1] << 8);
		bool down = (ev & 1) != 0;
		uint32_t col = (ev >> 1) & 0x1f;
		uint32_t row = (ev >> 6) & 0x7;
		if (col >= 24) {
			continue;
		}
		uint16_t mapped = pogo_keymap[row][col];
		unsigned slot = st.key_count++ % 8;
		st.keys[slot].row = (uint8_t)row;
		st.keys[slot].col = (uint8_t)col;
		st.keys[slot].down = down;
		st.keys[slot].mapped = mapped;
		uint32_t page = mapped >> 8;
		uint32_t usage = mapped & 0xff;
		if (page != 0 && usage != 0) {
			unsigned bit = row * 24 + col;
			if (down) {
				pogo_held_keys[bit / 32] |= (1u << (bit % 32));
			} else {
				pogo_held_keys[bit / 32] &= ~(1u << (bit % 32));
			}
			pong_touch_post(down ? PONG_KEY_DOWN : PONG_KEY_UP, page, usage, 0);
		}
	}
}

static void
pogo_process_touchpad(const uint8_t *data, uint32_t len)
{
	if (len != 22) return;
	uint16_t status = data[0] | (data[1] << 8);
	bool btn_left = ((status & POGO_TP_ICON_EVENT) != 0) && ((data[3] & POGO_TP_ICON_DOWN) != 0);

	/* Raw x/y already match the pointer directions on this cover (0046). */
	uint32_t fx[3], fy[3], slot0 = 3, fingers = 0;
	for (unsigned i = 0; i < 3; i++) {
		const uint8_t *f = data + 4 + i * 6;
		uint32_t x = f[0] | (f[1] << 8), y = f[2] | (f[3] << 8);
		if ((f[5] & POGO_TP_FINGER_EXIST) && x < POGO_TP_MAX_X && y < POGO_TP_MAX_Y) {
			if (!fingers) {
				slot0 = i;
			}
			fx[fingers] = x;
			fy[fingers] = y;
			fingers++;
		}
	}
	st.tp_fingers = fingers;

	/* Two fingers (option 1) scroll by their midpoint's movement; otherwise the first finger moves the pointer.
	 * A change between the two modes restarts the deltas, so the pointer does not jump. */
	bool scroll = (pogo_opt & POGO_OPT_SCROLL) && fingers == 2;
	if (fingers && (scroll ? tp_prev_scroll : tp_prev_down && slot0 == tp_prev_slot)) {
		uint32_t px = scroll ? (fx[0] + fx[1]) / 2 : fx[0], py = scroll ? (fy[0] + fy[1]) / 2 : fy[0];
		int32_t dx = (int32_t)px - (int32_t)tp_prev_x, dy = (int32_t)py - (int32_t)tp_prev_y;
		if (dx != 0 || dy != 0) {
			if (scroll) {
				pong_touch_post(PONG_POINTER_SCROLL, 0, (uint32_t)dx, (uint32_t)dy);
				st.scrolls++;
			} else {
				pong_touch_post(PONG_POINTER_MOVE, btn_left ? 1 : 0, (uint32_t)dx, (uint32_t)dy);
			}
		}
	}
	if (fingers) {
		tp_prev_x = scroll ? (fx[0] + fx[1]) / 2 : fx[0];
		tp_prev_y = scroll ? (fy[0] + fy[1]) / 2 : fy[0];
	}
	tp_prev_scroll = scroll;
	tp_prev_down = fingers && !scroll;
	tp_prev_slot = slot0;

	if (btn_left != tp_prev_btn) {
		pong_touch_post(PONG_POINTER_BUTTON, 0, btn_left ? 1 : 0, 0);
		tp_prev_btn = btn_left;
		if (btn_left && (pogo_opt & POGO_OPT_CLICK_BUZZ)) {
			st.buzz_rc = pong_haptic_pulse(pogo_buzz_ms);
		}
	}
}

/* The MCU expects these queries after it announces itself with an empty frame (0030 pogo_check_ic_work). */
static void
pogo_handshake(void)
{
	static const struct {
		uint8_t id, reg, len;
		uint8_t *out;
	} steps[] = {
		{ POGO_ID_MCU, POGO_CMD_GET_FW_VERSION, 4, st.mcu_ver },
		{ POGO_ID_MCU, POGO_CMD_GET_MODE, 1, &st.mode },
		{ POGO_ID_MCU, 0x03, 4, NULL },                 /* crc */
		{ POGO_ID_TOUCHPAD, 0x18, 6, st.tc_ver },
		{ POGO_ID_TOUCHPAD, 0x19, 2, NULL },            /* touchpad crc */
		{ POGO_ID_TOUCHPAD, 0x1a, 4, st.tc_res },
	};
	uint8_t val[8];
	st.handshakes++;
	for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
		memset(val, 0, sizeof(val));
		int ret = pogo_reg_read(steps[i].id, steps[i].reg, val, steps[i].len);
		if (ret < 0) {
			st.hs_fail++;
			pmsg_log("[PONG_POGO] hs %u/%02x err=%d\n", steps[i].id, steps[i].reg, ret);
		} else if (steps[i].out) {
			memcpy(steps[i].out, val, steps[i].len);
		}
		if (steps[i].reg == POGO_CMD_GET_MODE && steps[i].id == POGO_ID_MCU) {
			if (ret >= 0 && val[0] != POGO_MODE_APP && val[0] != POGO_MODE_EXCEPTION) {
				pmsg_log("[PONG_POGO] hs: mode %u != 1/3, sending ABORT\n", val[0]);
				pogo_reg_write(POGO_ID_MCU, POGO_CMD_ABORT);
			}
			sleep_ms(200);
		}
	}
	pmsg_log("[PONG_POGO] hs: mcu %02x.%02x.%02x.%02x mode %u fail %u\n", st.mcu_ver[0], st.mcu_ver[1],
	    st.mcu_ver[2], st.mcu_ver[3], st.mode, st.hs_fail);
}

/* One frame while INT is low. Returns false when the bus or the MCU did not answer (the caller backs off). */
static bool
pogo_read_frame(void)
{
	uint8_t req[3] = { 3, 0, POGO_ID_MCU };
	if (pogo_xfer(req, 3, NULL, 0) != 0) {
		st.hdr_err++;
		return false;
	}
	uint8_t hdr[3] = { 0 };
	if (pogo_xfer(NULL, 0, hdr, 3) != 0) {
		st.hdr_err++;
		return false;
	}
	uint32_t size = hdr[0] | (hdr[1] << 8);
	uint8_t id = hdr[2];
	if (size <= POGO_HDR_SIZE) {
		st.empty++;
		pogo_handshake();
		return true;
	}
	uint32_t payload_len = size - POGO_HDR_SIZE;
	if (payload_len > 64) {
		payload_len = 64;
	}
	uint8_t data[64];
	if (pogo_xfer(NULL, 0, data, payload_len) != 0) {
		st.pay_err++;
		return false;
	}
	st.frames[id < 5 ? id : 0]++;
	st.last_id = id;
	st.last_len = (uint8_t)payload_len;
	memcpy(st.last, data, payload_len < sizeof(st.last) ? payload_len : sizeof(st.last));
	/* Noise from the connector settling */
	if (payload_len >= 3 && data[0] == 0x03 && data[1] == 0x00 && data[2] == 0x05) {
		return true;
	}
	if (id == POGO_ID_KEYPAD) {
		pogo_process_keypad(data, payload_len);
	} else if (id == POGO_ID_TOUCHPAD) {
		pogo_process_touchpad(data, payload_len);
	} else if (id == POGO_ID_HALL) {
		pogo_release_all_keys();
		pogo_release_trackpad();
	}
	return true;
}

static void
pogo_power(bool on)
{
	if (on == st.powered) {
		return;
	}
	if (on) {
		pwr_set(1);
		sleep_ms(50);
		/* Free a slave left mid-byte, then a stop */
		for (int p = 0; p < 9; p++) {
			scl_set(0); sleep_us(5);
			scl_set(1); sleep_us(5);
		}
		i2c_stop();
		st.attach++;
	} else {
		pwr_set(0);
		pogo_release_all_keys();
		pogo_release_trackpad();
		st.cuts++;
	}
	st.powered = on;
	pmsg_log("[PONG_POGO] power %d (attach %u cuts %u)\n", on, st.attach, st.cuts);
}

static void
pogo_announce(bool attached)
{
	if (attached == st.announced) {
		return;
	}
	st.announced = attached;
	if (!attached) {
		st.detach++;
	}
	pong_touch_post(PONG_CONN_CHANGE, 0, attached ? 1 : 0, 0);
}

static void
pogo_thread(__unused void *param, __unused wait_result_t wr_res)
{
	for (int p = 0; p < P_COUNT; p++) {
		pin_va[p] = ml_io_map(pogo_pins[p].tile + 0x1000UL * pogo_pins[p].pin, 0x1000);
		if (!pin_va[p]) {
			pmsg_log("[PONG_POGO] map pin %u FAIL\n", pogo_pins[p].pin);
			return;
		}
	}

	/* VDD_EN: output, low. CONN: input, no pull. INT, SDA, SCL: input, pull-up, GPIO function. */
	wr(GPIO_IO(P_VDD), rd(GPIO_IO(P_VDD)) & ~IO_OUT);
	wr(GPIO_CFG(P_VDD), (rd(GPIO_CFG(P_VDD)) & ~0x3ffu) | CFG_OE);
	wr(GPIO_CFG(P_CONN), rd(GPIO_CFG(P_CONN)) & ~0x3ffu);
	wr(GPIO_CFG(P_INT), (rd(GPIO_CFG(P_INT)) & ~0x3ffu) | 3u);
	wr(GPIO_CFG(P_SDA), (rd(GPIO_CFG(P_SDA)) & ~0x3ffu) | 3u);
	wr(GPIO_CFG(P_SCL), (rd(GPIO_CFG(P_SCL)) & ~0x3ffu) | 3u);
	scl_set(1);
	sda_set(1);

	pmsg_log("[PONG_POGO] pins ready (CONN=%d INT=%d SCL=%d SDA=%d)\n",
	    pin_get(P_CONN), pin_get(P_INT), pin_get(P_SCL), pin_get(P_SDA));

	int conn_last = -1;
	uint64_t conn_since = 0;

	for (;;) {
		if (!pogo_run) {
			pogo_power(false);
			pogo_announce(false);
			sleep_ms(250);
			continue;
		}
		if (pogo_vdd_force) {
			pwr_set(1);
		}
		int conn = pin_get(P_CONN);
		uint64_t now = now_ms();
		if (conn != conn_last) {
			if (conn_last >= 0) {
				st.conn_edges++;
				pmsg_log("[PONG_POGO] conn %d -> %d (edge %u)\n", conn_last, conn, st.conn_edges);
			}
			conn_last = conn;
			conn_since = now;
		}
		if (!conn) {
			/* As stock (0030): cut the power at once; trackpad use dips the line about once a second. */
			pogo_power(false);
			if (now - conn_since >= POGO_DETACH_MS) {
				pogo_announce(false);
			}
			sleep_ms(50);
			continue;
		}
		if (!st.powered) {
			if (now - conn_since < POGO_REPOWER_MS) {
				sleep_ms(50);
				continue;
			}
			pogo_power(true);
			pogo_announce(true);
			continue;
		}
		/* dark idle (z134): 50 ms, still fast enough for a key press to wake the screen */
		if (pin_get(P_INT) == 0) {
			if (!pogo_read_frame()) {
				sleep_ms(pong_dark_idle() ? 50 : 8);
			}
		} else {
			sleep_ms(pong_dark_idle() ? 50 : 8);
		}
	}
}

static void
pogo_start(void)
{
	pogo_run = 1;
	if (__atomic_exchange_n(&pogo_thread_started, 1, __ATOMIC_ACQ_REL)) {
		return;
	}
	thread_t th = THREAD_NULL;
	if (kernel_thread_start(pogo_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	} else {
		pogo_thread_started = 0;
	}
}

void
pong_pogo_init(void)
{
	int en = 0;
	uint32_t v;
	if (PE_parse_boot_argn("pong_pogo_opt", &v, sizeof(v))) {
		pogo_opt = v;
	}
	if (PE_parse_boot_argn("pong_pogo_buzz", &v, sizeof(v)) && v >= 10 && v <= 1000) {
		pogo_buzz_ms = v;
	}
	if (PE_parse_boot_argn("pong_pogo", &en, sizeof(en)) && en > 0) {
		printf("Pong Pogo: driver enabled via pong_pogo=%d\n", en);
		pogo_start();
	}
}

/* USB `pogo` (status), `pogo on` (start or resume), `pogo off` (power the cover off, stop reading),
 * `pogo opt N` (option bits, see pogo_opt), `pogo buzz N` (click pulse ms, 10..1000). */
int
pong_pogo_usb(char *reply, size_t cap, const char *args)
{
	size_t n = 0;
#define OUT(...) do { if (n < cap) { int w_ = snprintf(reply + n, cap - n, __VA_ARGS__); if (w_ > 0) n += (size_t)w_; } } while (0)
	while (args && *args == ' ') {
		args++;
	}
	if (args && strcmp(args, "on") == 0) {
		pogo_start();
	} else if (args && strcmp(args, "off") == 0) {
		pogo_run = 0;
	} else if (args && strncmp(args, "opt ", 4) == 0) {
		pogo_opt = (uint32_t)strtoul(args + 4, NULL, 0);
	} else if (args && strncmp(args, "buzz ", 5) == 0) {
		uint32_t ms = (uint32_t)strtoul(args + 5, NULL, 0);
		if (ms >= 10 && ms <= 1000) {
			pogo_buzz_ms = ms;
		}
	} else if (args && strncmp(args, "vdd ", 4) == 0) {
		pogo_vdd_force = args[4] == '1';
		if (!pogo_vdd_force && pin_va[P_VDD] && !st.powered) {
			pwr_set(0);
		}
	} else if (args && strncmp(args, "pull ", 5) == 0) {
		uint32_t bias = (uint32_t)strtoul(args + 5, NULL, 0) & 3u;
		if (pin_va[P_CONN]) {
			wr(GPIO_CFG(P_CONN), (rd(GPIO_CFG(P_CONN)) & ~3u) | bias);
		}
	} else if (args && *args) {
		OUT("pogo: usage: pogo [on|off|opt N|buzz MS|vdd 0|1|pull 0|1|3]\n");
		return -1;
	}
	if (!pogo_thread_started || !pin_va[P_INT]) {
		OUT("pogo: not started (pogo on, or boot argument pong_pogo=1)\n");
		return 0;
	}
	OUT("pogo: run=%d conn=%d int=%d scl=%d sda=%d pwr=%d attached=%d attach=%u cuts=%u detach=%u\n", pogo_run,
	    pin_get(P_CONN), pin_get(P_INT), pin_get(P_SCL), pin_get(P_SDA), st.powered, st.announced, st.attach, st.cuts,
	    st.detach);
	OUT("hs=%u fail=%u mcu=%02x.%02x.%02x.%02x mode=%u tc=%02x%02x%02x%02x%02x%02x res=%02x%02x%02x%02x\n",
	    st.handshakes, st.hs_fail, st.mcu_ver[0], st.mcu_ver[1], st.mcu_ver[2], st.mcu_ver[3], st.mode, st.tc_ver[0],
	    st.tc_ver[1], st.tc_ver[2], st.tc_ver[3], st.tc_ver[4], st.tc_ver[5], st.tc_res[0], st.tc_res[1], st.tc_res[2],
	    st.tc_res[3]);
	OUT("frames mcu=%u tp=%u key=%u hall=%u other=%u empty=%u err hdr=%u pay=%u nak=%u buslow=%u\n", st.frames[1],
	    st.frames[2], st.frames[3], st.frames[4], st.frames[0], st.empty, st.hdr_err, st.pay_err, st.nak, st.bus_low);
	if (st.last_len) {
		OUT("last id=%u len=%u:", st.last_id, st.last_len);
		for (unsigned i = 0; i < st.last_len && i < sizeof(st.last); i++) {
			OUT(" %02x", st.last[i]);
		}
		OUT("\n");
	}
	OUT("opt=%u buzz=%ums rc=%d fingers=%u scrolls=%u\n", pogo_opt, pogo_buzz_ms, st.buzz_rc, st.tp_fingers, st.scrolls);
	/* raw TLMM words: cfg [1:0] pull (0 none 1 down 3 up) [5:2] function [8:6] drive [9] output enable; io bit 0 in, bit 1 out */
	OUT("regs conn43 %03x/%x vdd70 %03x/%x sda125 %03x/%x scl126 %03x/%x int31 %03x/%x edges=%u vddforce=%d\n",
	    rd(GPIO_CFG(P_CONN)) & 0x3ffu, rd(GPIO_IO(P_CONN)) & 3u, rd(GPIO_CFG(P_VDD)) & 0x3ffu, rd(GPIO_IO(P_VDD)) & 3u,
	    rd(GPIO_CFG(P_SDA)) & 0x3ffu, rd(GPIO_IO(P_SDA)) & 3u, rd(GPIO_CFG(P_SCL)) & 0x3ffu, rd(GPIO_IO(P_SCL)) & 3u,
	    rd(GPIO_CFG(P_INT)) & 0x3ffu, rd(GPIO_IO(P_INT)) & 3u, st.conn_edges, pogo_vdd_force);
	OUT("keys=%u", st.key_count);
	uint32_t shown = st.key_count < 8 ? st.key_count : 8;
	for (uint32_t i = st.key_count - shown; i < st.key_count; i++) {
		unsigned s = i % 8;
		OUT(" r%uc%u%c=%03x", st.keys[s].row, st.keys[s].col, st.keys[s].down ? 'd' : 'u', st.keys[s].mapped);
	}
	OUT("\n");
#undef OUT
	return 0;
}
#endif /* PONG */
