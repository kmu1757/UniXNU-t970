/*
 * SM-T970 sensor DSP (SLPI): stage 1 of auto-brightness / auto-rotation (iOSPort work/sensors_scope/SCOPE.md).
 * The light (VEML3328), motion (LSM6DSO) and compass (AK09918) chips hang off the SLPI sensor hub, not an APPS I2C bus,
 * so the first step is to boot the SLPI and see which QRTR services it announces.
 *
 *   slpi        survey, reads only: SMEM items APPS<->SLPI, the SLPI's SMP2P state, PAS 12 support, whether the carveout
 *               is XNU RAM, the firmware file and its program headers
 *   slpi boot   once per boot: a kernel thread loads SL_FW through PAS 12 (init_image, mem_setup, segments,
 *               auth_and_reset), waits for SMP2P ready, opens GLINK edge "dsps" channel IPCRTR, says QRTR HELLO and
 *               records the NEW_SERVER packets (service 400 = the sensor client service)
 *   slpi stat   the thread's progress and the services seen
 *
 * Polled, no interrupt: nothing here attaches IPCC SPI 229; the thread looks at SMP2P and the GLINK FIFO every 20 ms and
 * rings the SLPI / AOP through the IPCC SEND register.
 *
 * Port of rui12366B/UniXNU-gts7xlwifi 88b34f9 package/T970Sensors.cpp levels 1-3 (BSD-2-Clause-Patent); the protocol
 * code is that repository's QcomSmem/QcomSmp2p/QcomGlink/QcomQmp/QcomMdt/QcomRpmh/T970Ssc, copied unchanged into
 * bsd/dev/qcom/. Addresses from the live T970 device tree (qcom,ssc@5c00000: pas-id 12, smem-id 424, pil_slpi_region
 * 0x89200000 + 0x1500000 no-map, sensor_vdd = pm8150a_l8 1.8 V). Not tested on the device when written (z97).
 *
 * z99: the pieces the audio DSP boot (pong_adsp.c) needs too are exported as pong_q6_*: one mapping of the shared blocks, one
 * AOSS QMP link, counted lcx/lmx votes and the PAS load; segments are copied through 256 KiB windows (the ADSP carveout is 44 MiB).
 * ponytail: the two boot sequences (SMP2P, QMP, votes, PAS, ready, GLINK) are still written out twice; one descriptor-driven
 * sequence once both have booted on the device.
 */

#include <pexpert/arm64/board_config.h>
#if defined(PONG)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/OSAtomic.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <IOKit/IOLib.h>
#include "qcom/QcomGlink.h"
#include "qcom/QcomMdt.h"
#include "qcom/QcomQmp.h"
#include "qcom/QcomRpmh.h"
#include "qcom/QcomScm.h"
#include "qcom/QcomSmem.h"
#include "qcom/QcomSmp2p.h"
#include "qcom/T970Ssc.h"

extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern void ml_io_unmap(vm_offset_t addr, vm_size_t sz);
extern void *IOMallocContiguous(vm_size_t size, vm_size_t alignment, IOPhysicalAddress *physicalAddress);
extern void IOFreeContiguous(void *address, vm_size_t size);
extern bool pmap_pong_pa_valid(uint64_t pa);
extern void delay_for_interval(uint32_t interval, uint32_t scale_factor);
extern uint64_t mach_absolute_time(void);
extern void pong_ramoops_diagnostic_write(const char *buf, int len);

int pong_slpi_usb(char *reply, size_t cap, const char *args);
/* The sensor client on top of QRTR (pong_ssc.c, z117): it sends through pong_slpi_send, all on this file's thread. */
int pong_slpi_send(const void *packet, size_t length);
void pong_ssc_data(const T970QrtrPacket *p);
void pong_ssc_server(uint32_t type, uint32_t service, uint32_t node, uint32_t port);
void pong_ssc_poll(void);
void pong_ssc_enable(void);
size_t pong_ssc_stat(char *out, size_t cap);
/* FastRPC to the sensors PD (pong_fastrpc.c, z128): its channel on this file's GLINK, polled on this file's thread. */
bool pong_fastrpc_wanted(void);
void pong_fastrpc_want(void);
void pong_fastrpc_channel(QcomGlink *g);
void pong_fastrpc_poll(void);
int pong_fastrpc_usb(char *reply, size_t cap, const char *args);
/* Shared with the audio DSP (pong_adsp.c): the same SMEM, mutex, IPCC, AOSS and RSC, one QMP link, counted lcx/lmx votes. */
QcomSmem *pong_q6_smem(void);
int pong_q6_alloc(QcomSmemPartition *part, uint16_t id, uint32_t size);
void pong_q6_ring(uint32_t client, uint32_t signal);
int64_t pong_q6_scm(uint32_t cmd, uint64_t arginfo, uint64_t a, uint64_t b, uint64_t c, uint64_t *r1);
int pong_q6_qmp(const char *text);
int pong_q6_cxmx(bool on);
unsigned pong_q6_ram_pages(uint64_t base, uint64_t size);
int pong_q6_fw_check(const char *path, QcomMdtImage *img, uint64_t *size);
int pong_q6_pas_boot(uint32_t pas, uint64_t base, uint64_t span, const char *path, QcomMdtImage *img, uint32_t *kib, int *step);

#define SL_WIMG_IO      0x7u            /* osfmk/arm/memory_types.h VM_WIMG_IO */
#define SL_WIMG_WCOMB   0x6u            /* VM_WIMG_WCOMB */
#define SL_SMEM_PHYS    0x80900000UL
#define SL_SMEM_SIZE    0x200000u
#define SL_MUTEX_PHYS   (0x01f40000UL + 3UL * 0x1000UL)   /* TCSR hardware mutex 3: SMEM allocations */
#define SL_IPCC_PHYS    0x00408000UL
#define SL_AOSS_PHYS    0x0c300000UL                      /* AOSS QMP message RAM */
#define SL_CMDDB_PHYS   0x80860000UL
#define SL_CMDDB_SIZE   0x20000u
#define SL_RSC_PHYS     0x18220000UL                      /* APPS RSC DRV2, as pong_wifi_link.c */
#define SL_REGION       0x89200000ULL
#define SL_REGION_SIZE  0x1500000ULL
#define SL_PAS          12u
#define SL_PID          3u                                /* SMEM host / SMP2P remote pid of the SLPI */
#define SL_ITEM_IN      481u
#define SL_ITEM_OUT     430u
#define SL_ITEM_CRASH   424u
#define SL_ITEM_GDESC   478u
#define SL_ITEM_GTX     479u
#define SL_ITEM_GRX     480u
#define SL_FIFO         0x4000u
#define SL_CLIENT       4u                                /* IPCC client SLPI */
#define SL_FATAL        (1u << 0)
#define SL_READY        (1u << 1)
#define SL_HANDOVER     (1u << 2)
#define SL_FW           "/private/var/mobile/Library/Pong/slpi.mbn"   /* slpi.mdt + .bNN joined (squash-mdt.py) */
#define SL_INTENT       0x4400u
#define SL_INTENTS      6u
#define SL_TXQ          8u
#define SL_TXB          512u
#define SL_SRV          24u

enum { SL_MAPPED = 1, SL_FIRMWARE, SL_SMP2P, SL_LOADSTATE, SL_RAILS, SL_LOADED, SL_STARTED, SL_ITSREADY, SL_GLINK,
       SL_CHANNEL, SL_HELLO, SL_SERVERS };

static struct {
	volatile int stage;              /* highest stage reached, or -(stage that failed) */
	volatile int err;
	volatile uint32_t slave, kib, ready_ms, rails, srv_count, qrtr_rx, node;
	volatile int qmp;
	uint32_t srv[SL_SRV][4];         /* service, instance, node, port */
	char note[96];
} sl;

static vm_offset_t sl_smem, sl_mutex, sl_ipcc, sl_aoss, sl_rsc;
static QcomSmem sl_sm;
static QcomSmemPartition sl_part;
static QcomSmp2p sl_p2p;
static QcomQmp sl_q;
static QcomGlink sl_g;
static QcomGlinkChannel *sl_router;
static QcomMdtImage sl_img;
static uint8_t sl_tx[SL_TXQ][SL_TXB];
static uint32_t sl_txlen[SL_TXQ], sl_txhead, sl_txcount;
static bool sl_glink_on, sl_handed, sl_hello_sent, sl_hello_answered;
static volatile int sl_started;

static uint32_t sl_rd(vm_offset_t b, uint32_t o) { return *(volatile uint32_t *)(b + o); }
static void
sl_wr(vm_offset_t b, uint32_t o, uint32_t v)
{
	*(volatile uint32_t *)(b + o) = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}
static void sl_fail(int stage, int err) { sl.err = err; sl.stage = -stage; }
static void sl_stage(int s) { if (sl.stage >= 0 && s > sl.stage) { sl.stage = s; } }
static void
sl_log(const char *text)
{
	char line[128];
	int n = snprintf(line, sizeof(line), "[PONG_SLPI] %s\n", text);

	pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
}
static void sl_ms(uint32_t ms) { delay_for_interval(ms, 1000000u); }
static void sl_ring(uint32_t client, uint32_t signal) { sl_wr(sl_ipcc, QCOM_IPCC_SEND, qcom_ipcc_id(client, signal)); }
static void sl_kick_aop(void *c) { (void)c; sl_ring(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP); }
static void sl_kick_glink(void *c) { (void)c; sl_ring(SL_CLIENT, QCOM_IPCC_SIGNAL_GLINK_QMP); }

static bool
sl_map(void)
{
	if (sl_smem) {
		return true;
	}
	sl_mutex = ml_io_map_unmappable(SL_MUTEX_PHYS, 0x1000, SL_WIMG_IO);
	sl_ipcc = ml_io_map_unmappable(SL_IPCC_PHYS, 0x1000, SL_WIMG_IO);
	sl_aoss = ml_io_map_unmappable(SL_AOSS_PHYS, 0x1000, SL_WIMG_IO);
	sl_rsc = ml_io_map_unmappable(SL_RSC_PHYS, 0x2000, SL_WIMG_IO);
	if (!sl_mutex || !sl_ipcc || !sl_aoss || !sl_rsc) {
		return false;
	}
	sl_sm.base = (volatile uint8_t *)ml_io_map_unmappable(SL_SMEM_PHYS, SL_SMEM_SIZE, SL_WIMG_IO);
	sl_sm.size = SL_SMEM_SIZE;
	sl_smem = (vm_offset_t)sl_sm.base;
	return sl_smem != 0;
}

/* ---- SMEM ---- */
static volatile uint8_t *
sl_item(uint16_t id, uint32_t *size)
{
	uint32_t at = 0, bytes = 0;

	if (qcom_smem_find(&sl_sm, &sl_part, id, &at, &bytes)) {
		return NULL;
	}
	if (size) {
		*size = bytes;
	}
	return sl_sm.base + at;
}
/* An SMEM item in the partition with one DSP, under TCSR mutex 3 (shared with pong_adsp.c). */
int
pong_q6_alloc(QcomSmemPartition *part, uint16_t id, uint32_t size)
{
	unsigned i;
	int rc;

	if (!sl_map()) {
		return -12;
	}
	for (i = 0; i < 1000; i++) {
		sl_wr(sl_mutex, 0, 1);
		if (sl_rd(sl_mutex, 0) == 1) {
			break;
		}
		IODelay(10);
	}
	if (i == 1000) {
		return -16;
	}
	rc = qcom_smem_alloc(&sl_sm, part, id, size);
	sl_wr(sl_mutex, 0, 0);
	return rc == QcomSmemExists ? 0 : rc;
}
static int sl_alloc(uint16_t id, uint32_t size) { return pong_q6_alloc(&sl_part, id, size); }
static void
sl_crash(void)
{
	QcomSmemPartition global;
	uint32_t at = 0, size = 0;
	size_t n = 0;

	if (qcom_smem_partition(&sl_sm, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
	    qcom_smem_find(&sl_sm, &global, SL_ITEM_CRASH, &at, &size) || !size) {
		return;
	}
	strlcpy(sl.note, "crash: ", sizeof(sl.note));
	for (n = 7; n < sizeof(sl.note) - 1 && n - 7 < size; n++) {
		const char c = (char)sl_sm.base[at + n - 7];

		if (!c) {
			break;
		}
		sl.note[n] = c >= 32 && c < 127 ? c : '.';
	}
	sl.note[n] = '\0';
	if (n > 7) {
		sl_log(sl.note);
	}
}

/* ---- secure monitor: PIL service, resumed on INTERRUPTED, retried on busy (T970Sensors.cpp scm; interrupts stay on) ---- */
static int64_t
sl_scm_svc(uint32_t svc, uint32_t cmd, uint64_t arginfo, uint64_t a, uint64_t b, uint64_t c, uint64_t *r1)
{
	int64_t out = -1000;

	*r1 = 0;
	for (unsigned busy = 0; busy < 20; busy++) {
		uint64_t first = qcom_scm_fn(svc, cmd), session = 0;
		unsigned resumes = 0;

		for (;;) {
			register uint64_t x0 __asm__("x0") = first, x1 __asm__("x1") = arginfo, x2 __asm__("x2") = a;
			register uint64_t x3 __asm__("x3") = b, x4 __asm__("x4") = c, x5 __asm__("x5") = 0, x6 __asm__("x6") = session;
			register uint64_t x7 __asm__("x7") = 0;

			__asm__ volatile ("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
			    :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
			out = (int64_t)x0;
			*r1 = x1;
			if (out != QCOM_SCM_INTERRUPTED || ++resumes > 100000) {
				break;
			}
			first = QCOM_SCM_INTERRUPTED;
			session = x6;
		}
		if (out != QCOM_SCM_V2_EBUSY) {
			break;
		}
		sl_ms(30);
	}
	return out;
}
static int64_t
sl_scm(uint32_t cmd, uint64_t arginfo, uint64_t a, uint64_t b, uint64_t c, uint64_t *r1)
{
	return sl_scm_svc(QCOM_SCM_SVC_PIL, cmd, arginfo, a, b, c, r1);
}
/* qcom_scm's __qcom_scm_is_call_available: the INFO service (6) asked about a SiP call (svc, cmd); 1 = implemented, 0 = not,
 * negative = the INFO call itself failed (z121: tells "PAS_IS_SUPPORTED says no" from "that query is not served here"). */
static int64_t
sl_scm_avail(uint32_t svc, uint32_t cmd)
{
	uint64_t r1 = 0;
	const int64_t r = sl_scm_svc(0x06u, 0x01u, qcom_scm_args(1, 0, 0, 0), 0x02000000u | (svc & 0xffu) << 8 | (cmd & 0xffu), 0, 0, &r1);

	return r ? (r < 0 ? r : -r) : (int64_t)r1;
}
/* Interrupts stay on, as sl_scm (the GPU's gz_scm masks them; a large image's auth takes long). */
int64_t
pong_q6_scm(uint32_t cmd, uint64_t arginfo, uint64_t a, uint64_t b, uint64_t c, uint64_t *r1)
{
	return sl_scm(cmd, arginfo, a, b, c, r1);
}
QcomSmem *pong_q6_smem(void) { return sl_map() ? &sl_sm : NULL; }
void pong_q6_ring(uint32_t client, uint32_t signal) { if (sl_map()) { sl_ring(client, signal); } }

/* sl_q6_lock: the shared QMP link and the vote count; sl_rsc_lock: every RSC write of the DSP boots (the SLPI's and the ADSP's
 * threads can vote at the same time). Touch, goodix and Wi-Fi still write the RSC without it. */
static LCK_GRP_DECLARE(sl_lock_group, "pong-q6");
static LCK_MTX_DECLARE(sl_q6_lock, &sl_lock_group);
static LCK_MTX_DECLARE(sl_rsc_lock, &sl_lock_group);

/* One AOSS QMP link for every DSP (a second qcom_qmp_init would restart the handshake under the first): opened on first use, then
 * text sent and answered. Returns the link state, QcomQmpOpen when the AOP took the message. */
int
pong_q6_qmp(const char *text)
{
	int state;

	if (!sl_map()) {
		return QcomQmpBadDescriptor;
	}
	lck_mtx_lock(&sl_q6_lock);
	if (sl_q.state != QcomQmpOpen) {
		qcom_qmp_init(&sl_q, (volatile uint32_t *)sl_aoss, 0x400, sl_kick_aop, NULL);
		for (unsigned i = 0; i < 200 && qcom_qmp_step(&sl_q) > 0 && sl_q.state != QcomQmpOpen; i++) {
			sl_ms(20);
		}
	}
	if (sl_q.state == QcomQmpOpen) {
		(void)qcom_qmp_send(&sl_q, text);
		for (unsigned i = 0; i < 50 && qcom_qmp_step(&sl_q) != QcomQmpOpen; i++) {
			sl_ms(20);
		}
	}
	state = sl_q.state;
	if (state != QcomQmpOpen) {
		qcom_qmp_abandon(&sl_q);
	}
	lck_mtx_unlock(&sl_q6_lock);
	return state;
}

/* ---- RPMh (one ACTIVE write on DRV2 TCS 0/1, as pong_wifi_link.c wl_rpmh) ----
 * ponytail: sl_rsc_lock covers the SLPI and ADSP boots only; touch, goodix and Wi-Fi are other DRV2 writers without it, fine
 * while the boots are typed by hand long after those voted, one board-wide lock before anything here runs at boot. */
#define SL_TCS(n, r)    (0xd00u + 0x2a0u * (n) + (r))
static int
sl_rpmh_once(uint32_t address, uint32_t value)
{
	uint32_t ctl = 0, status;
	unsigned t, i;

	for (t = 0; t < 2; t++) {
		ctl = sl_rd(sl_rsc, SL_TCS(t, 0x14));
		if ((sl_rd(sl_rsc, SL_TCS(t, 0x18)) & 1u) && !(ctl & (1u << 24)) && sl_rd(sl_rsc, SL_TCS(t, 0x1c)) == 0) {
			break;
		}
	}
	if (t == 2) {
		return 2;
	}
	ctl &= ~((1u << 16) | (1u << 24));
	sl_wr(sl_rsc, SL_TCS(t, 0x14), ctl);
	sl_wr(sl_rsc, 0xd08, 1u << t);
	sl_wr(sl_rsc, SL_TCS(t, 0x30), 8u | 1u << 8 | 1u << 16);
	sl_wr(sl_rsc, SL_TCS(t, 0x34), address);
	sl_wr(sl_rsc, SL_TCS(t, 0x38), value);
	sl_wr(sl_rsc, SL_TCS(t, 0x10), 1);
	sl_wr(sl_rsc, SL_TCS(t, 0x1c), 1);
	sl_wr(sl_rsc, SL_TCS(t, 0x14), ctl | 1u << 16);
	sl_wr(sl_rsc, SL_TCS(t, 0x14), ctl | 1u << 16 | 1u << 24);
	for (i = 0; i < 1000; i++) {
		if ((sl_rd(sl_rsc, 0xd04) & (1u << t)) && (sl_rd(sl_rsc, SL_TCS(t, 0x18)) & 1u)) {
			break;
		}
		IODelay(50);
	}
	if (i == 1000) {
		return 3;
	}
	status = sl_rd(sl_rsc, SL_TCS(t, 0x3c));
	sl_wr(sl_rsc, SL_TCS(t, 0x14), ctl | 1u << 16);
	sl_wr(sl_rsc, SL_TCS(t, 0x14), ctl);
	sl_wr(sl_rsc, SL_TCS(t, 0x1c), 0);
	sl_wr(sl_rsc, 0xd08, 1u << t);
	return (status & (1u << 8 | 1u << 16)) == (1u << 8 | 1u << 16) ? 0 : 5;
}
static int
sl_rpmh(uint32_t address, uint32_t value)
{
	int rc;

	lck_mtx_lock(&sl_rsc_lock);
	rc = sl_rpmh_once(address, value);
	lck_mtx_unlock(&sl_rsc_lock);
	return rc;
}

static QcomRpmhResource sl_lcx, sl_lmx, sl_l8, sl_l5, sl_mmcx;
/* Proxy votes: lcx/lmx at their top level while the SLPI boots (qcom_q6v5_pas proxy_pd), 0 after its handover; the sensor
 * supply pm8150a_l8 at 1.8 V, HPM, on (the DT's active-reg sensor_vdd: the hub's chips need it, the boot does not). */
static int
sl_cmd_db(void)
{
	if (!sl_lcx.address) {
		uint8_t *db = kalloc_data(SL_CMDDB_SIZE, Z_WAITOK);
		vm_offset_t va = ml_io_map_unmappable(SL_CMDDB_PHYS, SL_CMDDB_SIZE, SL_WIMG_IO);

		if (db && va) {
			for (uint32_t i = 0; i < SL_CMDDB_SIZE; i += 4) {
				const uint32_t w = sl_rd(va, i);

				memcpy(db + i, &w, 4);
			}
			if (qcom_cmd_db_find(db, SL_CMDDB_SIZE, "lcx.lvl", &sl_lcx) ||
			    qcom_cmd_db_find(db, SL_CMDDB_SIZE, "lmx.lvl", &sl_lmx)) {
				sl_lcx.address = 0;
			}
			(void)qcom_cmd_db_find(db, SL_CMDDB_SIZE, "ldoc8", &sl_l8);
			(void)qcom_cmd_db_find(db, SL_CMDDB_SIZE, "ldoc5", &sl_l5);     /* the microphone bias (t970_rpmh_write) */
			(void)qcom_cmd_db_find(db, SL_CMDDB_SIZE, "mmcx.lvl", &sl_mmcx); /* camcc's rail (pong_rpmh_mmcx_max) */
		}
		if (va) {
			ml_io_unmap(va, SL_CMDDB_SIZE);
		}
		if (db) {
			kfree_data(db, SL_CMDDB_SIZE);
		}
		if (!sl_lcx.address) {
			return 1;
		}
	}
	return 0;
}
/* rui's t970_rpmh_write (T970Rpmh.inc) for iokit/Kernel/T970Audio.cpp: one ACTIVE write at word offset `word` (0 level or
 * millivolts, 4 enable, 8 mode) of a resource this file looked up in the command DB: "ldoc5" (the microphone bias), "ldoc8",
 * "lcx.lvl", "lmx.lvl". 0, 1 no command DB, 2 a name not looked up here, 3.. RSC error. */
int t970_rpmh_write(const char *name, uint32_t word, uint32_t value);
int
t970_rpmh_write(const char *name, uint32_t word, uint32_t value)
{
	const QcomRpmhResource *r = NULL;

	if (!name || !sl_map() || sl_cmd_db()) {
		return 1;
	}
	r = !strcmp(name, "ldoc5") ? &sl_l5 : !strcmp(name, "ldoc8") ? &sl_l8 : !strcmp(name, "lcx.lvl") ? &sl_lcx :
	    !strcmp(name, "lmx.lvl") ? &sl_lmx : NULL;
	if (!r || !r->address || word > 8 || (word & 3)) {
		return 2;
	}
	return sl_rpmh(r->address + word, value);
}

/* pong_camera.c `cam ... mmcx`: MMCX (the camera and display rail) to its top level. Only ever raised: votes from this APPS
 * DRV replace each other, so any lower value could undercut the level the display runs on. 0, 1 no command DB, 2 no mmcx.lvl,
 * 3 no level table, 10 + RSC error. */
int pong_rpmh_mmcx_max(void);
int
pong_rpmh_mmcx_max(void)
{
	uint32_t i = 0;
	int rc;

	if (!sl_map() || sl_cmd_db()) {
		return 1;
	}
	if (!sl_mmcx.address) {
		return 2;
	}
	if (qcom_rpmh_level_index(&sl_mmcx, 0xffffffffu, &i)) {
		return 3;
	}
	rc = sl_rpmh(sl_mmcx.address, i);
	return rc ? 10 + rc : 0;
}

/* The lcx/lmx proxy votes of every DSP boot, counted: raised by the first boot, dropped when the last one hands over or gives up
 * (so the SLPI's handover cannot drop the levels under an ADSP still booting). 0, 1 no command DB, 2 no level, 10 + RSC error. */
int
pong_q6_cxmx(bool on)
{
	static int users;
	uint32_t il = 0, im = 0;
	int rc = 0;

	if (!sl_map() || sl_cmd_db()) {
		return 1;
	}
	lck_mtx_lock(&sl_q6_lock);
	if (on ? users == 0 : users == 1) {
		if (qcom_rpmh_level_index(&sl_lcx, on ? 0xffffffffu : 0, &il) ||
		    qcom_rpmh_level_index(&sl_lmx, on ? 0xffffffffu : 0, &im)) {
			rc = 2;
		} else {
			rc = sl_rpmh(sl_lcx.address, il);
			if (!rc) {
				rc = sl_rpmh(sl_lmx.address, im);
			}
			rc = rc ? 10 + rc : 0;
		}
	}
	if (!rc && (on || users > 0)) {
		users += on ? 1 : -1;
	}
	lck_mtx_unlock(&sl_q6_lock);
	return rc;
}
static int
sl_vote(bool on)
{
	int rc = pong_q6_cxmx(on);

	if (!rc && on && sl_l8.address) {
		rc = sl_rpmh(sl_l8.address, 1800);
		if (!rc) {
			rc = sl_rpmh(sl_l8.address + 8, 7);
		}
		if (!rc) {
			rc = sl_rpmh(sl_l8.address + 4, 1);
		}
		if (rc) {
			(void)pong_q6_cxmx(false);     /* the caller does not unvote a failed vote */
			rc += 10;                      /* 10 + RSC error, as z97 */
		}
	}
	return rc;
}

/* ---- the firmware file ---- */
struct sl_file { vnode_t vp; vfs_context_t ctx; uint64_t size; };
static int
sl_read(void *context, uint64_t off, void *to, size_t len)
{
	struct sl_file *f = context;
	int resid = 0, e;

	if (len > 0x7fffffffu || off > f->size || len > f->size - off) {
		return -1;
	}
	e = vn_rdwr(UIO_READ, f->vp, (caddr_t)to, (int)len, (off_t)off, UIO_SYSSPACE, IO_NODELOCKED | IO_UNIT,
	    vfs_context_ucred(f->ctx), &resid, current_proc());
	return e || resid ? -1 : 0;
}
static int
sl_open(struct sl_file *f, const char *path, QcomMdtImage *img)
{
	struct vnode_attr va;
	int e;

	f->vp = NULLVP;
	f->size = 0;
	f->ctx = vfs_context_create(NULL);
	e = vnode_open(path, FREAD | O_NOFOLLOW, 0, VNODE_LOOKUP_NOFOLLOW, &f->vp, f->ctx);
	if (e) {
		f->vp = NULLVP;
		return e;
	}
	VATTR_INIT(&va);
	VATTR_WANTED(&va, va_data_size);
	e = vnode_getattr(f->vp, &va, f->ctx);
	if (!e && !VATTR_IS_SUPPORTED(&va, va_data_size)) {
		e = EIO;
	}
	f->size = e ? 0 : va.va_data_size;
	return e ? e : qcom_mdt_parse(img, f->size, sl_read, f) ? 1000 : 0;
}
static void
sl_close(struct sl_file *f)
{
	if (f->vp != NULLVP) {
		(void)vnode_close(f->vp, FREAD, f->ctx);
	}
	if (f->ctx) {
		vfs_context_rele(f->ctx);
	}
	f->vp = NULLVP;
	f->ctx = NULL;
}
/* Pages of the carveout XNU manages as RAM: must be 0 before anything is written there. */
unsigned
pong_q6_ram_pages(uint64_t base, uint64_t size)
{
	unsigned n = 0;

	for (uint64_t pa = base; pa < base + size; pa += 0x1000) {
		n += pmap_pong_pa_valid(pa) ? 1u : 0u;
	}
	return n;
}
static unsigned sl_region_ram(void) { return pong_q6_ram_pages(SL_REGION, SL_REGION_SIZE); }

/* Opens and parses a joined .mbn, then closes it: 0 or the open / parse error. */
int
pong_q6_fw_check(const char *path, QcomMdtImage *img, uint64_t *size)
{
	struct sl_file f;
	const int e = sl_open(&f, path, img);

	*size = f.size;
	sl_close(&f);
	return e;
}

/* Copies len bytes from src (or zeroes, src NULL) to the carveout at physical pa, 256 KiB at a time through a window mapped for
 * that piece only: the ADSP's 44 MiB carveout is too much for one I/O mapping. */
static int
sl_carve(uint64_t pa, const uint8_t *src, uint64_t len)
{
	while (len) {
		const uint64_t n = len < 256u * 1024u ? len : 256u * 1024u, page = pa & ~0xfffull, lead = pa - page;
		const vm_size_t span = (vm_size_t)((lead + n + 0xfffu) & ~0xfffull);
		const vm_offset_t va = ml_io_map_unmappable((vm_offset_t)page, span, SL_WIMG_WCOMB);

		if (!va) {
			return -12;
		}
		if (src) {
			memcpy((void *)(va + lead), src, (size_t)n);
			src += n;
		} else {
			bzero((void *)(va + lead), (size_t)n);
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		ml_io_unmap(va, span);
		pa += n;
		len -= n;
	}
	return 0;
}

/* The PAS boot of one DSP (qcom_q6v5_pas load + start): the joined firmware, the carveout check (must not be XNU RAM), metadata in
 * contiguous memory and init_image, mem_setup when relocatable, every loadable segment, auth_and_reset. 0, or the error with
 * *step = 1 (firmware / carveout), 2 (load) or 3 (start); a failure after init_image shuts the PAS down again. */
int
pong_q6_pas_boot(uint32_t pas, uint64_t base, uint64_t span, const char *path, QcomMdtImage *img, uint32_t *kib, int *step)
{
	struct sl_file f;
	IOPhysicalAddress meta_pa = 0;
	uint8_t *meta = NULL, *bounce = NULL;
	vm_size_t meta_cap = 0;
	uint64_t r1 = 0;
	int64_t r;
	int rc;

	*step = 1;
	if ((rc = sl_open(&f, path, img))) {
		goto out;
	}
	*kib = (uint32_t)(f.size >> 10);
	if (pong_q6_ram_pages(base, span)) {
		rc = -1;
		goto out;
	}

	/* metadata (ELF headers + hash segment) in physically contiguous memory, written back, then init_image */
	*step = 2;
	meta_cap = (vm_size_t)((qcom_mdt_metadata_size(img) + 0xfffu) & ~0xfffull);
	meta = meta_cap ? IOMallocContiguous(meta_cap, 0x1000, &meta_pa) : NULL;
	if (!meta || !meta_pa || qcom_mdt_metadata(img, sl_read, &f, meta, meta_cap)) {
		rc = -12;
		goto out;
	}
	for (uintptr_t p = (uintptr_t)meta; p < (uintptr_t)meta + meta_cap; p += 64) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	r = sl_scm(QCOM_SCM_PAS_INIT_IMAGE, qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0), pas, meta_pa, 0, &r1);
	if (r || r1) {
		rc = -1000 - (int)r1;
		goto out;
	}
	if (img->relocatable) {
		r = sl_scm(QCOM_SCM_PAS_MEM_SETUP, qcom_scm_args(3, 0, 0, 0), pas, base, qcom_mdt_span(img), &r1);
		if (r || r1) {
			rc = -2000 - (int)r1;
			goto shutdown;
		}
	}
	bounce = kalloc_data(256u * 1024u, Z_WAITOK);
	rc = bounce ? 0 : -12;
	for (unsigned i = 0; !rc && i < img->count; i++) {
		const QcomMdtSegment *s = &img->segment[i];
		uint64_t at = 0;

		if (!s->load) {
			continue;
		}
		if (qcom_mdt_place(img, i, base, span, &at)) {
			rc = -7;
			break;
		}
		for (uint64_t done = 0; !rc && done < s->file_size;) {
			const size_t n = s->file_size - done < 256u * 1024u ? (size_t)(s->file_size - done) : 256u * 1024u;

			rc = sl_read(&f, s->file_offset + done, bounce, n) ? -5 : sl_carve(base + at + done, bounce, n);
			done += n;
		}
		if (!rc && s->memory_size > s->file_size) {
			rc = sl_carve(base + at + s->file_size, NULL, s->memory_size - s->file_size);
		}
	}
	if (bounce) {
		kfree_data(bounce, 256u * 1024u);
	}
	if (rc) {
		goto shutdown;
	}

	*step = 3;
	r = sl_scm(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), pas, 0, 0, &r1);
	if (r || r1) {
		rc = -3000 - (int)r1;
		goto shutdown;
	}
	goto out;

shutdown:
	(void)sl_scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), pas, 0, 0, &r1);
out:
	if (meta) {
		IOFreeContiguous(meta, meta_cap);
	}
	sl_close(&f);
	return rc;
}

/* ---- QRTR on the IPCRTR channel ---- */
static void
sl_queue(const uint8_t *p, size_t n)
{
	if (sl_txcount == SL_TXQ || n > SL_TXB) {
		return;
	}
	const uint32_t at = (sl_txhead + sl_txcount) % SL_TXQ;

	memcpy(sl_tx[at], p, n);
	sl_txlen[at] = (uint32_t)n;
	sl_txcount++;
}
/* For pong_ssc.c (this file's thread only): 0 queued, -1 queue full or too long. */
int
pong_slpi_send(const void *packet, size_t length)
{
	if (sl_txcount == SL_TXQ || length > SL_TXB) {
		return -1;
	}
	sl_queue(packet, length);
	return 0;
}
static void
sl_pump(void)
{
	while (sl_txcount && sl_router && sl_router->up) {
		if (qcom_glink_send(&sl_g, sl_router, sl_tx[sl_txhead], sl_txlen[sl_txhead]) != QcomGlinkOk) {
			break;
		}
		sl_txhead = (sl_txhead + 1) % SL_TXQ;
		sl_txcount--;
	}
}
static void
sl_hello(uint32_t node)
{
	uint8_t p[64];
	const size_t n = t970_qrtr_ctrl(p, sizeof(p), T970_QRTR_HELLO, T970_QRTR_NODE_APPS, node, 0, 0, 0, 0);

	if (n) {
		sl_queue(p, n);
	}
}
static void
sl_router_state(void *c, QcomGlinkChannel *ch, int up)
{
	(void)c;
	(void)ch;
	sl_log(up ? "IPCRTR up" : "IPCRTR down");
	if (up && !sl_hello_sent) {
		sl_hello_sent = true;
		sl_hello(T970_QRTR_NODE_BCAST);
	}
}
static void
sl_router_rx(void *c, QcomGlinkChannel *ch, const uint8_t *data, uint32_t length)
{
	T970QrtrPacket p;
	T970QrtrCtrl k;

	(void)c;
	(void)ch;
	if (t970_qrtr_parse(data, length, &p)) {
		return;
	}
	sl.qrtr_rx++;
	if (p.type == T970_QRTR_DATA) {
		if (p.dst_port != T970_QRTR_PORT_CTRL) {
			pong_ssc_data(&p);      /* the sensor client's ports (pong_ssc.c) */
		}
		return;
	}
	if (t970_qrtr_parse_ctrl(&p, &k)) {
		return;
	}
	pong_ssc_server(p.type, k.a, k.c, k.d);
	if (p.type == T970_QRTR_BYE || p.type == T970_QRTR_DEL_SERVER) {
		char line[64];      /* z140: the remote leaving (a PD restart or a crash) goes to pmsg */

		snprintf(line, sizeof(line), "qrtr %s node %u svc %u", p.type == T970_QRTR_BYE ? "bye" : "del", p.src_node, k.a);
		sl_log(line);
	}
	if (p.type == T970_QRTR_HELLO) {
		sl.node = p.src_node;
		if (!sl_hello_answered) {
			sl_hello_answered = true;
			sl_hello(p.src_node);
		}
		sl_stage(SL_HELLO);
	} else if (p.type == T970_QRTR_NEW_SERVER) {
		char line[80];

		if (sl.srv_count < SL_SRV) {
			sl.srv[sl.srv_count][0] = k.a;
			sl.srv[sl.srv_count][1] = k.b;
			sl.srv[sl.srv_count][2] = k.c;
			sl.srv[sl.srv_count][3] = k.d;
		}
		sl.srv_count++;
		sl_stage(SL_SERVERS);
		snprintf(line, sizeof(line), "server %u inst %#x at %u:%u", k.a, k.b, k.c, k.d);
		sl_log(line);
	}
}

/* ---- the poll ---- */
static void
sl_service(void)
{
	uint32_t value = 0, changed = 0;

	if (sl_p2p.out) {
		if (!sl_p2p.in) {
			sl_p2p.in = (volatile uint32_t *)(volatile void *)sl_item(SL_ITEM_IN, NULL);
		}
		if (sl_p2p.in) {
			if (qcom_smp2p_service(&sl_p2p, "slave-kernel", &value, &changed)) {
				sl_ring(SL_CLIENT, QCOM_IPCC_SIGNAL_SMP2P);
			}
			sl.slave = value;
			if (changed) {
				/* z140: every change of the SLPI's state bits goes to pmsg with the uptime, so a tablet that drops off USB
				 * after `slpi boot` (11-16, half83n, 2-3 min later) leaves in pstore whether the SLPI died first */
				char line[64];
				uint64_t ns = 0;

				absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
				snprintf(line, sizeof(line), "slave %x -> %x at %llu s", value ^ changed, value, (unsigned long long)(ns / 1000000000u));
				sl_log(line);
			}
			if (changed & value & SL_FATAL) {
				sl_crash();
			}
			if ((value & SL_HANDOVER) && !sl_handed) {
				sl_handed = true;
				(void)sl_vote(false);
			}
		}
	}
	if (sl_glink_on) {
		if (!sl_g.rx.data) {
			uint32_t size = 0;
			volatile uint8_t *rx = sl_item(SL_ITEM_GRX, &size);

			if (rx) {
				qcom_glink_set_rx(&sl_g, rx, size);
			}
		}
		(void)qcom_glink_poll(&sl_g);
		pong_ssc_poll();
		pong_fastrpc_poll();
		sl_pump();
		if (sl_g.version_agreed) {
			sl_stage(SL_GLINK);
		}
		if (sl_router && sl_router->up) {
			sl_stage(SL_CHANNEL);
		}
	}
}

/* ---- the bring-up (T970Sensors.cpp start(), startGlink()) ---- */
static bool
sl_boot(void)
{
	uint64_t r1 = 0, ns = 0, began;
	uint32_t kib = 0;
	int rc, step = 0;

	if ((rc = sl_alloc(SL_ITEM_OUT, QCOM_SMP2P_ITEM_BYTES)) || !sl_item(SL_ITEM_OUT, NULL)) {
		sl_fail(SL_SMP2P, rc ? rc : -2);
		return false;
	}
	qcom_smp2p_init_out(&sl_p2p, (volatile uint32_t *)(volatile void *)sl_item(SL_ITEM_OUT, NULL), 0, SL_PID);
	qcom_smp2p_add_entry(&sl_p2p, "master-kernel");
	sl_ring(SL_CLIENT, QCOM_IPCC_SIGNAL_SMP2P);
	sl_stage(SL_SMP2P);

	sl.qmp = pong_q6_qmp("{class: image, res: load_state, name: slpi, val: on}");
	if (sl.qmp != QcomQmpOpen) {
		sl_fail(SL_LOADSTATE, sl.qmp);
		return false;
	}
	sl_stage(SL_LOADSTATE);

	if ((rc = sl_vote(true))) {
		sl.rails = (uint32_t)rc;
		sl_fail(SL_RAILS, rc);
		return false;
	}
	sl_stage(SL_RAILS);

	/* firmware, carveout check (-1: XNU RAM, needs a reservation first, SCOPE.md 1b), load, auth_and_reset */
	rc = pong_q6_pas_boot(SL_PAS, SL_REGION, SL_REGION_SIZE, SL_FW, &sl_img, &kib, &step);
	sl.kib = kib;
	if (rc) {
		sl_fail(step == 1 ? SL_FIRMWARE : step == 2 ? SL_LOADED : SL_STARTED, rc);
		(void)sl_vote(false);
		return false;
	}
	began = mach_absolute_time();
	sl_stage(SL_STARTED);
	sl_log("started");
	for (unsigned i = 0; i < 250 && !(sl.slave & (SL_READY | SL_FATAL)); i++) {
		sl_service();
		sl_ms(20);
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
	sl.ready_ms = (uint32_t)(ns / 1000000u);
	if (!(sl.slave & SL_READY) || (sl.slave & SL_FATAL)) {
		sl_crash();
		sl_fail(SL_ITSREADY, sl.slave & SL_FATAL ? -5 : -60);
		(void)sl_scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), SL_PAS, 0, 0, &r1);
		if (!sl_handed) {
			(void)sl_vote(false);
		}
		return false;
	}
	sl_stage(SL_ITSREADY);
	sl_log("ready");

	/* GLINK: descriptor and our FIFO in SMEM, IPCRTR registered before the first poll */
	{
		static uint8_t *storage;
		static const QcomGlinkClient client = { sl_router_state, sl_router_rx };
		uint32_t size = 0;
		volatile uint32_t *d;
		volatile uint8_t *txf;

		rc = sl_alloc(SL_ITEM_GDESC, 32);
		if (!rc) {
			rc = sl_alloc(SL_ITEM_GTX, SL_FIFO);
		}
		d = (volatile uint32_t *)(volatile void *)sl_item(SL_ITEM_GDESC, NULL);
		txf = sl_item(SL_ITEM_GTX, &size);
		storage = kalloc_data(SL_INTENT * SL_INTENTS, Z_WAITOK);
		if (rc || !d || !txf || !storage) {
			sl_fail(SL_GLINK, rc ? rc : -2);
			return false;
		}
		const QcomGlinkFifo tx = { &d[1], &d[0], txf, size }, rx = { &d[3], &d[2], NULL, 0 };

		qcom_glink_init(&sl_g, tx, rx, sl_kick_glink, NULL);
		sl_glink_on = true;
		sl_router = qcom_glink_channel(&sl_g, "IPCRTR", SL_INTENT, SL_INTENTS, storage, &client, NULL, 0);
		if (!sl_router) {
			sl_fail(SL_GLINK, -4);
			return false;
		}
		if (pong_fastrpc_wanted()) {
			pong_fastrpc_channel(&sl_g);   /* the SLPI opens fastrpcglink-apps-dsp while it boots (pong_fastrpc.c) */
		}
	}
	return true;
}

static void
sl_thread(void *arg, wait_result_t wr)
{
	(void)arg;
	(void)wr;
	if (sl_boot()) {
		/* ponytail: 20 ms poll without the IPCC interrupt; attach SPI 229 when samples need lower latency or power */
		for (;;) {
			sl_service();
			sl_ms(20);
		}
	}
	sl_log("boot stopped");
}

/* ---- USB ---- */
#define SL_ADD(...) do { \
	if (k < cap - 1) { \
		int a_ = snprintf(reply + k, cap - k, __VA_ARGS__); \
		if (a_ > 0) { k += (size_t)a_; } \
	} \
	if (k > cap - 1) { k = cap - 1; } \
} while (0)

int
pong_slpi_usb(char *reply, size_t cap, const char *args)
{
	size_t k = 0;

	if (!reply || cap < 64) {
		return -1;
	}
	reply[0] = '\0';
	while (args && *args == ' ') {
		args++;
	}
	if (!sl_map()) {
		snprintf(reply, cap, "slpi: map failed\n");
		return -1;
	}
	if (args && strncmp(args, "rpc", 3) == 0 && (args[3] == '\0' || args[3] == ' ')) {
		args += 3;
		while (*args == ' ') {
			args++;
		}
		return pong_fastrpc_usb(reply, cap, args);    /* FastRPC to the sensors PD (pong_fastrpc.c) */
	}
	if (args && strcmp(args, "boot rpc") == 0) {
		pong_fastrpc_want();
		args = "boot";
	}
	if (args && strcmp(args, "boot") == 0) {
		thread_t th;

		if (!OSCompareAndSwap(0, 1, (volatile UInt32 *)&sl_started)) {
			snprintf(reply, cap, "slpi: boot already started (slpi stat)\n");
			return -1;
		}
		if (qcom_smem_partition(&sl_sm, QCOM_SMEM_HOST_APPS, SL_PID, &sl_part)) {
			sl_fail(SL_MAPPED, -2);
			snprintf(reply, cap, "slpi: no SMEM partition with host %u\n", SL_PID);
			return -1;
		}
		sl_stage(SL_MAPPED);
		if (kernel_thread_start((thread_continue_t)sl_thread, NULL, &th) != KERN_SUCCESS) {
			sl_fail(SL_MAPPED, -7);
			snprintf(reply, cap, "slpi: no thread\n");
			return -1;
		}
		thread_deallocate(th);
		snprintf(reply, cap, "slpi: boot started from %s (slpi stat)\n", SL_FW);
		return 0;
	}
	if (args && strcmp(args, "stat") == 0) {
		SL_ADD("slpi: stage=%d err=%d slave=%#x kib=%u ready_ms=%u qmp=%d rails=%u glink=%u/%u ver=%u bad=%u unk=%u[%s]"
		    " qrtr=%u node=%u servers=%u", sl.stage, sl.err, sl.slave, sl.kib, sl.ready_ms, sl.qmp, sl.rails,
		    sl_g.rx_messages, sl_g.tx_messages, sl_g.version_agreed, sl_g.broken, sl_g.unknown_opens, sl_g.unknown_names,
		    sl.qrtr_rx, sl.node, sl.srv_count);
		for (uint32_t i = 0; i < sl.srv_count && i < SL_SRV; i++) {
			SL_ADD(" %u:%u@%u:%u", sl.srv[i][0], sl.srv[i][1], sl.srv[i][2], sl.srv[i][3]);
		}
		SL_ADD(" note=%s", sl.note[0] ? sl.note : "-");
		k += pong_ssc_stat(reply + k, cap - k);
		SL_ADD("\n");
		return 0;
	}
	if (args && strcmp(args, "ssc") == 0) {
		/* the sensor client (pong_ssc.c): SUID lookups, ambient_light and accel streams once service 400 is there */
		pong_ssc_enable();
		snprintf(reply, cap, "slpi: sensor client on (slpi stat)\n");
		return 0;
	}

	/* survey: reads, and the PAS "is supported" query */
	{
		QcomSmemPartition part, global;
		uint32_t items = 0, slave = 0xffffffffu;
		uint64_t r1 = 0;
		int64_t pas;
		struct sl_file f;
		int fe;

		if (!qcom_smem_partition(&sl_sm, QCOM_SMEM_HOST_APPS, SL_PID, &part)) {
			const uint16_t ids[5] = { SL_ITEM_IN, SL_ITEM_OUT, SL_ITEM_GDESC, SL_ITEM_GTX, SL_ITEM_GRX };
			uint32_t at = 0, size = 0;

			items |= 1u << 8;
			for (unsigned i = 0; i < 5; i++) {
				if (!qcom_smem_find(&sl_sm, &part, ids[i], &at, &size)) {
					items |= 1u << i;
					if (i == 0) {
						QcomSmp2p view = { 0 };

						view.in = (volatile uint32_t *)(volatile void *)(sl_sm.base + at);
						view.remote_pid = SL_PID;
						if (!qcom_smp2p_check_in(view.in, 0, SL_PID)) {
							const int e = qcom_smp2p_find_in(&view, "slave-kernel");

							if (e >= 0) {
								slave = qcom_smp2p_in_value(&view, e);
							}
						}
					}
				}
			}
		}
		if (!qcom_smem_partition(&sl_sm, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global)) {
			items |= 1u << 9;
		}
		pas = sl_scm(QCOM_SCM_PAS_IS_SUPPORTED, qcom_scm_args(1, 0, 0, 0), SL_PAS, 0, 0, &r1);
		fe = sl_started ? -1 : sl_open(&f, SL_FW, &sl_img);
		SL_ADD("slpi: survey items=%#x slave=%#x pas12=%lld/%llu region_ram_pages=%u fw=%s e=%d size=%llu", items, slave,
		    (long long)pas, (unsigned long long)r1, sl_region_ram(), SL_FW, fe, (unsigned long long)(fe == -1 ? 0 : f.size));
		if (fe == 0) {
			SL_ADD(" elf64=%u segs=%u span=%#llx reloc=%u", sl_img.elf64, sl_img.count,
			    (unsigned long long)qcom_mdt_span(&sl_img), sl_img.relocatable);
		}
		if (fe != -1) {
			sl_close(&f);
		}
		/* z121: pas12 read 0/0 on the device (11-16). Controls: PAS 13 (the GPU zap, authenticated on this tablet 11-15) and
		 * PAS 1 (the ADSP) through the same query, and whether TrustZone serves the query and the boot calls at all. */
		{
			uint64_t s1 = 0, s13 = 0;
			const int64_t p1 = sl_scm(QCOM_SCM_PAS_IS_SUPPORTED, qcom_scm_args(1, 0, 0, 0), 1, 0, 0, &s1);
			const int64_t p13 = sl_scm(QCOM_SCM_PAS_IS_SUPPORTED, qcom_scm_args(1, 0, 0, 0), 13, 0, 0, &s13);

			SL_ADD(" pas1=%lld/%llu pas13=%lld/%llu avail=sup:%lld init:%lld auth:%lld", (long long)p1, (unsigned long long)s1,
			    (long long)p13, (unsigned long long)s13, (long long)sl_scm_avail(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_IS_SUPPORTED),
			    (long long)sl_scm_avail(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_INIT_IMAGE),
			    (long long)sl_scm_avail(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET));
		}
		SL_ADD(" stage=%d next=%s\n", sl.stage, sl_started ? "slpi stat" : "slpi boot");
	}
	return 0;
}
#endif /* PONG */
