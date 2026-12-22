/*
 * SM-T970 audio DSP (ADSP), first step toward sound: `adspup` (mode 0) is a read-only survey of what the
 * boot loader left in the memory the application processor shares with the DSPs. Nothing is written.
 *
 *   SMEM          0x80900000 + 0x200000 (gts7xlwifi.dts smem_region@80900000): the table of contents in its last
 *                 4 KiB, the partition this processor (host 0) shares with the ADSP (host 2), and that partition's
 *                 uncached items (SMP2P in 443 / out 429, GLINK 478 / 479 / 480)
 *   AOSS QMP      0x0c300000 (qmp-aop): the descriptor words (magic, version, link and channel state of both sides)
 *   TCSR mutex 3  0x01f40000 + 3 * 0x1000: the hardware mutex SMEM allocations take (0 = free)
 *
 * Layouts and addresses from UniXNU-gts7xlwifi (https://github.com/rui12366B/UniXNU-gts7xlwifi, c2aa790,
 * BSD-2-Clause-Patent): package/QcomSmem.c (table of contents, partition header, uncached entries),
 * package/QcomQmp.c:4-18 (descriptor words), package/T970Adsp.cpp:54-58 (addresses, hosts, item numbers).
 *
 * SMEM is 2 MiB and the kernel's I/O map is small (67 windows of 64 KiB ran it out of space on 11-11), so it is
 * read through at most eight 16 KiB windows made on demand; a walk that needs more stops with `win`.
 */

#include <pexpert/arm64/board_config.h>
#if defined(PONG)
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/OSAtomic.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include "qcom/QcomGlink.h"
#include "qcom/QcomMdt.h"
#include "qcom/QcomQmp.h"
#include "qcom/QcomScm.h"
#include "qcom/QcomSmem.h"
#include "qcom/QcomSmp2p.h"
#include "qcom/ShengAdsp.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void pong_ramoops_diagnostic_write(const char *buf, int len);

int pong_adsp_usb(char *reply, size_t reply_cap, int mode);

#define ADSP_SMEM_PHYS      0x80900000UL
#define ADSP_SMEM_SIZE      0x200000u
#define ADSP_WIN            0x4000u
#define ADSP_WINS           8u
#define ADSP_QMP_PHYS       0x0c300000UL
#define ADSP_MUTEX3_PHYS    (0x01f40000UL + 3UL * 0x1000UL)
#define SMEM_TOC_MAGIC      0x434f5424u   /* "$TOC" */
#define SMEM_PART_MAGIC     0x54525024u   /* "$PRT" */
#define SMEM_TOC_HEADER     32u
#define SMEM_TOC_ENTRY      48u
#define SMEM_PART_HEADER    32u
#define SMEM_ENTRY          16u
#define SMEM_CANARY         0xa5a5u
#define SMEM_HOST_APPS      0u
#define SMEM_HOST_ADSP      2u
#define QMP_MAGIC           0x4d41494cu

static struct { uint32_t off; vm_offset_t va; } g_adsp_win[ADSP_WINS];
static vm_offset_t g_adsp_qmp, g_adsp_mutex;

/* One aligned word of SMEM. 0 = read; -1 = no window left or the mapping failed. */
static int
adsp_smem_rd(uint32_t off, uint32_t *value)
{
	const uint32_t base = off & ~(ADSP_WIN - 1u);
	unsigned i;

	if (off > ADSP_SMEM_SIZE - 4u || (off & 3u)) {
		return -1;
	}
	for (i = 0; i < ADSP_WINS && g_adsp_win[i].va; i++) {
		if (g_adsp_win[i].off == base) {
			break;
		}
	}
	if (i == ADSP_WINS) {
		return -1;
	}
	if (!g_adsp_win[i].va) {
		g_adsp_win[i].va = ml_io_map(ADSP_SMEM_PHYS + base, ADSP_WIN);
		if (!g_adsp_win[i].va) {
			return -1;
		}
		g_adsp_win[i].off = base;
	}
	*value = *(volatile uint32_t *)(g_adsp_win[i].va + (off - base));
	return 0;
}

/* Append to line[]: never writes outside it, k stays below sizeof(line). */
#define ADSP_ADD(...) do { \
	if (k < (int)sizeof(line) - 1) { \
		int a_ = snprintf(line + k, sizeof(line) - (size_t)k, __VA_ARGS__); \
		if (a_ > 0) { k += a_; } \
	} \
	if (k > (int)sizeof(line) - 1) { k = (int)sizeof(line) - 1; } \
} while (0)

int
pong_adsp_usb(char *reply, size_t reply_cap, int mode)
{
	char line[896];
	int k = 0;
	const uint32_t toc = ADSP_SMEM_SIZE - 0x1000u;
	uint32_t magic = 0, version = 0, count = 0, part = 0, part_size = 0;
	bool global = false;

	if (!reply || reply_cap == 0) {
		return -1;
	}
	if (mode != 0) {
		snprintf(reply, reply_cap, "adspup: mode %d unsupported\n", mode);
		return -1;
	}
	pong_ramoops_diagnostic_write("[PONG_ADSP] survey\n", 19);

	/* the table of contents: magic, version, entry count, then 48-byte entries (QcomSmem.c:24-45) */
	if (adsp_smem_rd(toc, &magic) || adsp_smem_rd(toc + 4, &version) || adsp_smem_rd(toc + 8, &count)) {
		ADSP_ADD("adspup: smem[map-failed]");
	} else if (magic != SMEM_TOC_MAGIC || version != 1 || count > (0x1000u - SMEM_TOC_HEADER) / SMEM_TOC_ENTRY) {
		ADSP_ADD("adspup: smem[bad-toc magic=%#x ver=%u count=%u]", magic, version, count);
	} else {
		ADSP_ADD("adspup: smem[toc ver=%u parts=%u", version, count);
		for (uint32_t i = 0; i < count; i++) {
			const uint32_t e = toc + SMEM_TOC_HEADER + i * SMEM_TOC_ENTRY;
			uint32_t offset = 0, size = 0, hosts = 0;

			if (adsp_smem_rd(e, &offset) || adsp_smem_rd(e + 4, &size) || adsp_smem_rd(e + 12, &hosts)) {
				break;
			}
			if (!offset || !size) {
				continue;
			}
			ADSP_ADD(" %x:%x@%x+%x", hosts & 0xffffu, hosts >> 16, offset, size);
			if (hosts == 0xfffefffeu) {
				global = true;
			}
			if (hosts == (SMEM_HOST_APPS | SMEM_HOST_ADSP << 16) || hosts == (SMEM_HOST_ADSP | SMEM_HOST_APPS << 16)) {
				part = offset;
				part_size = size;
			}
		}
		ADSP_ADD(" global=%u]", global ? 1u : 0u);
	}

	/* this processor's partition with the ADSP: header, then the uncached items (QcomSmem.c:34-66) */
	if (!part) {
		ADSP_ADD(" part[none]");
	} else if ((part & 7u) || part > toc || part_size > toc - part || part_size < SMEM_PART_HEADER + 2u * SMEM_ENTRY) {
		ADSP_ADD(" part[bad off=%#x size=%#x]", part, part_size);
	} else {
		uint32_t pm = 0, ph = 0, ps = 0, fu = 0, fc = 0, at = SMEM_PART_HEADER, items = 0, seen = 0;
		const char *end = "ok";

		if (adsp_smem_rd(part, &pm) || adsp_smem_rd(part + 4, &ph) || adsp_smem_rd(part + 8, &ps) ||
		    adsp_smem_rd(part + 12, &fu) || adsp_smem_rd(part + 16, &fc)) {
			ADSP_ADD(" part[win]");
		} else if (pm != SMEM_PART_MAGIC || ps != part_size || fu < SMEM_PART_HEADER || fu > fc || fc > part_size) {
			ADSP_ADD(" part[bad magic=%#x size=%#x free=%#x/%#x]", pm, ps, fu, fc);
		} else {
			ADSP_ADD(" part[size=%#x free=%#x/%#x items", ps, fu, fc);
			while (at < fu) {
				uint32_t w0 = 0, size = 0, pads = 0, id;

				if (fu - at < SMEM_ENTRY) {
					end = "corrupt";
					break;
				}
				if (adsp_smem_rd(part + at, &w0) || adsp_smem_rd(part + at + 4, &size) ||
				    adsp_smem_rd(part + at + 8, &pads)) {
					end = "win";
					break;
				}
				if ((w0 & 0xffffu) != SMEM_CANARY || size > fu - at - SMEM_ENTRY ||
				    (pads >> 16) > fu - at - SMEM_ENTRY - size) {
					end = "corrupt";
					break;
				}
				id = w0 >> 16;
				if (items < 10) {
					ADSP_ADD(" %u:%x", id, size);
				}
				items++;
				seen |= id == 443 ? 1u : id == 429 ? 2u : id == 478 ? 4u : id == 479 ? 8u : id == 480 ? 16u : 0u;
				at += SMEM_ENTRY + (pads >> 16) + size;
			}
			ADSP_ADD(" n=%u seen=%#x end=%s]", items, seen, end);
		}
	}

	/* AOSS QMP descriptor (QcomQmp.c:4-18), dwords 0, 1, 3..6 (the AOP's side), 9..14 (ours) */
	if (!g_adsp_qmp) {
		g_adsp_qmp = ml_io_map(ADSP_QMP_PHYS, 0x1000);
	}
	if (!g_adsp_qmp) {
		ADSP_ADD(" qmp[map-failed]");
	} else {
		const volatile uint32_t *q = (const volatile uint32_t *)g_adsp_qmp;

		ADSP_ADD(" qmp[magic=%#x(%s) ver=%u aop=%x/%x/%x/%x apps=%x/%x/%x/%x box=%#x+%#x]", q[0],
		    q[0] == QMP_MAGIC ? "ok" : "bad", q[1], q[3], q[4], q[5], q[6], q[9], q[10], q[11], q[12], q[14], q[13]);
	}

	if (!g_adsp_mutex) {
		g_adsp_mutex = ml_io_map(ADSP_MUTEX3_PHYS, 0x1000);
	}
	if (!g_adsp_mutex) {
		ADSP_ADD(" mutex3[map-failed]");
	} else {
		ADSP_ADD(" mutex3=%#x", *(const volatile uint32_t *)g_adsp_mutex);
	}
	ADSP_ADD(" next=adsp\n");
	pong_ramoops_diagnostic_write(line, k);
	strlcpy(reply, line, reply_cap);
	return 0;
}

/*
 * ---- stage 1 of sound (iOSPort work/sound_scope/PLAN.md): `adsp` check, `adsp boot` (once per boot), `adsp stat` ----
 * The audio DSP boots as the SLPI does (pong_slpi.c, whose shared pong_q6_* pieces it uses): our SMP2P item 429, AOP
 * load_state adsp, lcx/lmx votes, PAS 1 load of adsp.mbn (adsp.mdt + .bNN joined by squash-mdt.py) into pil_adsp_region,
 * auth_and_reset, the DSP's "ready" on SMP2P 443, then GLINK on the lpass edge (IPCC client 3) with "apr_audio_svc" registered:
 * the DSP opens it and we answer. Stage 1 ends with that channel up; the APR packets (AVCS/AFE/ADM/ASM) are stage 2.
 * Facts from rui12366B/UniXNU-gts7xlwifi package/T970Adsp.cpp (BSD-2-Clause-Patent) and the live T970 device tree
 * (qcom,lpass@17300000: pas-id 1, smem-id 423, pil_adsp_region reg 0x8a700000 + 0x2c00000 no-map). Polled every 20 ms like the
 * SLPI: nothing attaches IPCC SPI 229. Not tested on the device when written (z99).
 */
QcomSmem *pong_q6_smem(void);
int pong_q6_alloc(QcomSmemPartition *part, uint16_t id, uint32_t size);
void pong_q6_ring(uint32_t client, uint32_t signal);
int64_t pong_q6_scm(uint32_t cmd, uint64_t arginfo, uint64_t a, uint64_t b, uint64_t c, uint64_t *r1);
int pong_q6_qmp(const char *text);
int pong_q6_cxmx(bool on);
unsigned pong_q6_ram_pages(uint64_t base, uint64_t size);
int pong_q6_fw_check(const char *path, QcomMdtImage *img, uint64_t *size);
int pong_q6_pas_boot(uint32_t pas, uint64_t base, uint64_t span, const char *path, QcomMdtImage *img, uint32_t *kib, int *step);
extern void delay_for_interval(uint32_t interval, uint32_t scale_factor);
extern uint64_t mach_absolute_time(void);

int pong_adsp_boot_usb(char *reply, size_t cap, const char *args);

#define AD_REGION       0x8a700000ULL
#define AD_REGION_SIZE  0x2c00000ULL
#define AD_PAS          1u
#define AD_ITEM_IN      443u
#define AD_ITEM_OUT     429u
#define AD_ITEM_CRASH   423u
#define AD_ITEM_GDESC   478u
#define AD_ITEM_GTX     479u
#define AD_ITEM_GRX     480u
#define AD_FIFO         0x4000u
#define AD_FATAL        (1u << 0)
#define AD_READY        (1u << 1)
#define AD_HANDOVER     (1u << 2)
#define AD_FW           "/private/var/mobile/Library/Pong/adsp.mbn"
#define AD_INTENT       1024u           /* T970Audio.cpp: 1 KiB receive intents, 12 of them, for apr_audio_svc */
#define AD_INTENTS      12u

enum { AD_MAPPED = 1, AD_SMP2P, AD_LOADSTATE, AD_RAILS, AD_FIRMWARE, AD_LOADED, AD_STARTED, AD_ITSREADY, AD_GLINK, AD_APR };

static struct {
	volatile int stage;              /* highest stage reached, or -(stage that failed) */
	volatile int err, qmp;
	volatile uint32_t slave, kib, ready_ms, apr_rx, apr_op;
	char note[96];
} ad;
static QcomSmem *ad_sm;
static QcomSmemPartition ad_part;
static QcomSmp2p ad_p2p;
static QcomGlink ad_g;
static QcomMdtImage ad_img;
static bool ad_glink_on, ad_handed;
static volatile UInt32 ad_started;

static void ad_fail(int stage, int err) { ad.err = err; ad.stage = -stage; }
static void ad_stage(int s) { if (ad.stage >= 0 && s > ad.stage) { ad.stage = s; } }
static void ad_ms(uint32_t ms) { delay_for_interval(ms, 1000000u); }
static void ad_kick(void *c) { (void)c; pong_q6_ring(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP); }
static void
ad_log(const char *text)
{
	char out[128];
	int n = snprintf(out, sizeof(out), "[PONG_ADSP] %s\n", text);

	pong_ramoops_diagnostic_write(out, n < (int)sizeof(out) ? n : (int)sizeof(out) - 1);
}
static volatile uint8_t *
ad_item(uint16_t id, uint32_t *size)
{
	uint32_t at = 0, bytes = 0;

	if (qcom_smem_find(ad_sm, &ad_part, id, &at, &bytes)) {
		return NULL;
	}
	if (size) {
		*size = bytes;
	}
	return ad_sm->base + at;
}
/* The DSP's own failure text (global SMEM item 423) into the note. */
static void
ad_crash(void)
{
	QcomSmemPartition global;
	uint32_t at = 0, size = 0;
	size_t n;

	if (qcom_smem_partition(ad_sm, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
	    qcom_smem_find(ad_sm, &global, AD_ITEM_CRASH, &at, &size) || !size) {
		return;
	}
	strlcpy(ad.note, "crash: ", sizeof(ad.note));
	for (n = 7; n < sizeof(ad.note) - 1 && n - 7 < size; n++) {
		const char c = (char)ad_sm->base[at + n - 7];

		if (!c) {
			break;
		}
		ad.note[n] = c >= 32 && c < 127 ? c : '.';
	}
	ad.note[n] = '\0';
	if (n > 7) {
		ad_log(ad.note);
	}
}

/*
 * ---- DSP channel clients (ShengAdsp.h, as rui's T970Adsp.cpp): T970Audio.cpp registers "apr_audio_svc" here ----
 * A client registers a channel by name at any time; the ADSP thread opens it on the GLINK link before its next poll (the DSP's OPEN
 * for a name nobody registered is dropped, so audio registers before the boot), runs the client's callbacks, and sends the queued
 * messages. `adsp boot` registers "apr_audio_svc" itself when nobody did, so stage 1 can see the channel come up.
 */
#define AD_CLIENTS      4u
#define AD_QUEUE        8u

struct ShengAdspChannel {
	char name[QCOM_GLINK_NAME];
	uint32_t intent_size, intent_count;
	int initiator;
	ShengAdspClient client;
	void *context;
	QcomGlinkChannel *glink;
	bool tried;                         /* the ADSP thread has registered it on the link (glink NULL: no slot or memory) */
	uint8_t msg[AD_QUEUE][SHENG_ADSP_MAX_MESSAGE];
	uint32_t len[AD_QUEUE], head, count;
};
static struct ShengAdspChannel ad_ch[AD_CLIENTS];
static uint32_t ad_nch;
static LCK_GRP_DECLARE(ad_lock_group, "pong-adsp");
static LCK_MTX_DECLARE(ad_lock, &ad_lock_group);

static bool ad_is_apr(const ShengAdspChannel *ch) { return strcmp(ch->name, "apr_audio_svc") == 0; }
static void
ad_ch_state(void *c, QcomGlinkChannel *g, int up)
{
	ShengAdspChannel *ch = c;
	char line[64];

	(void)g;
	snprintf(line, sizeof(line), "%s %s", ch->name, up ? "up" : "down");
	ad_log(line);
	if (up && ad_is_apr(ch)) {
		ad_stage(AD_APR);
	}
	if (ch->client.state) {
		ch->client.state(ch->context, up);
	}
}
static void
ad_ch_rx(void *c, QcomGlinkChannel *g, const uint8_t *data, uint32_t length)
{
	ShengAdspChannel *ch = c;
	uint32_t op = 0;

	(void)g;
	if (ad_is_apr(ch)) {
		ad.apr_rx++;
		if (length >= 20) {         /* the APR opcode, header bytes 16..19 */
			memcpy(&op, data + 16, 4);
			ad.apr_op = op;
		}
	}
	if (ch->client.receive) {
		ch->client.receive(ch->context, data, length);
	}
}
static const QcomGlinkClient ad_glink_client = { ad_ch_state, ad_ch_rx };

ShengAdspChannel *
sheng_adsp_channel(const char *name, uint32_t intent_size, uint32_t intent_count, int initiator, const ShengAdspClient *client,
    void *context)
{
	ShengAdspChannel *ch = NULL;

	if (!name || !intent_size || !intent_count || strlen(name) >= QCOM_GLINK_NAME) {
		return NULL;
	}
	lck_mtx_lock(&ad_lock);
	if (ad_nch < AD_CLIENTS) {
		ch = &ad_ch[ad_nch];
		strlcpy(ch->name, name, sizeof(ch->name));
		ch->intent_size = intent_size;
		ch->intent_count = intent_count;
		ch->initiator = initiator;
		if (client) {
			ch->client = *client;
		}
		ch->context = context;
		__asm__ volatile ("dmb ish" ::: "memory");
		ad_nch++;                       /* published last: the ADSP thread reads ad_nch without the lock */
	}
	lck_mtx_unlock(&ad_lock);
	return ch;
}
int
sheng_adsp_send(ShengAdspChannel *ch, const void *data, uint32_t length)
{
	int rc = -1;

	if (!ch || !data || !length) {
		return -2;
	}
	lck_mtx_lock(&ad_lock);
	if (length <= SHENG_ADSP_MAX_MESSAGE && ch->count < AD_QUEUE) {
		const uint32_t at = (ch->head + ch->count) % AD_QUEUE;

		memcpy(ch->msg[at], data, length);
		ch->len[at] = length;
		ch->count++;
		rc = 0;
	}
	lck_mtx_unlock(&ad_lock);
	return rc;
}
static ShengAdspChannel *
ad_find(const char *name)
{
	for (uint32_t i = 0; i < ad_nch; i++) {
		if (strcmp(ad_ch[i].name, name) == 0) {
			return &ad_ch[i];
		}
	}
	return NULL;
}
/* ADSP thread: open the channels registered since the last poll, then send what is queued on the open ones. */
static void
ad_channels(bool open)
{
	const uint32_t n = ad_nch;

	for (uint32_t i = 0; i < n; i++) {
		ShengAdspChannel *ch = &ad_ch[i];

		if (open && !ch->tried) {
			uint8_t *storage = kalloc_data(ch->intent_size * ch->intent_count, Z_WAITOK);

			ch->tried = true;
			ch->glink = storage ? qcom_glink_channel(&ad_g, ch->name, ch->intent_size, ch->intent_count, storage,
			    &ad_glink_client, ch, ch->initiator) : NULL;
			if (!ch->glink) {
				ad_log("channel slot or memory missing");
				if (storage) {
					kfree_data(storage, ch->intent_size * ch->intent_count);
				}
			}
		}
		if (!open) {
			while (ch->glink && ch->glink->up && ch->count) {
				if (qcom_glink_send(&ad_g, ch->glink, ch->msg[ch->head], ch->len[ch->head]) != QcomGlinkOk) {
					break;
				}
				lck_mtx_lock(&ad_lock);
				ch->head = (ch->head + 1) % AD_QUEUE;
				ch->count--;
				lck_mtx_unlock(&ad_lock);
			}
		}
	}
}

static void
ad_service(void)
{
	uint32_t value = 0, changed = 0;

	if (ad_p2p.out) {
		if (!ad_p2p.in) {
			ad_p2p.in = (volatile uint32_t *)(volatile void *)ad_item(AD_ITEM_IN, NULL);
		}
		if (ad_p2p.in) {
			if (qcom_smp2p_service(&ad_p2p, "slave-kernel", &value, &changed)) {
				pong_q6_ring(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P);
			}
			ad.slave = value;
			if (changed & value & AD_FATAL) {
				ad_crash();
			}
			if ((value & AD_HANDOVER) && !ad_handed) {
				ad_handed = true;
				(void)pong_q6_cxmx(false);
			}
		}
	}
	if (ad_glink_on) {
		if (!ad_g.rx.data) {
			uint32_t size = 0;
			volatile uint8_t *rx = ad_item(AD_ITEM_GRX, &size);

			if (rx) {
				qcom_glink_set_rx(&ad_g, rx, size);
			}
		}
		ad_channels(true);
		(void)qcom_glink_poll(&ad_g);
		ad_channels(false);
		if (ad_g.version_agreed) {
			ad_stage(AD_GLINK);
		}
	}
}

static bool
ad_boot(void)
{
	uint64_t r1 = 0, ns = 0, began;
	uint32_t kib = 0;
	int rc, step = 0;

	if ((rc = pong_q6_alloc(&ad_part, AD_ITEM_OUT, QCOM_SMP2P_ITEM_BYTES)) || !ad_item(AD_ITEM_OUT, NULL)) {
		ad_fail(AD_SMP2P, rc ? rc : -2);
		return false;
	}
	qcom_smp2p_init_out(&ad_p2p, (volatile uint32_t *)(volatile void *)ad_item(AD_ITEM_OUT, NULL), 0, SMEM_HOST_ADSP);
	qcom_smp2p_add_entry(&ad_p2p, "master-kernel");
	pong_q6_ring(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P);
	ad_stage(AD_SMP2P);

	ad.qmp = pong_q6_qmp("{class: image, res: load_state, name: adsp, val: on}");
	if (ad.qmp != QcomQmpOpen) {
		ad_fail(AD_LOADSTATE, ad.qmp);
		return false;
	}
	ad_stage(AD_LOADSTATE);

	if ((rc = pong_q6_cxmx(true))) {
		ad_fail(AD_RAILS, rc);
		return false;
	}
	ad_stage(AD_RAILS);

	rc = pong_q6_pas_boot(AD_PAS, AD_REGION, AD_REGION_SIZE, AD_FW, &ad_img, &kib, &step);
	ad.kib = kib;
	if (rc) {
		ad_fail(step == 1 ? AD_FIRMWARE : step == 2 ? AD_LOADED : AD_STARTED, rc);
		(void)pong_q6_cxmx(false);
		return false;
	}
	began = mach_absolute_time();
	ad_stage(AD_STARTED);
	ad_log("started");
	for (unsigned i = 0; i < 250 && !(ad.slave & (AD_READY | AD_FATAL)); i++) {
		ad_service();
		ad_ms(20);
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
	ad.ready_ms = (uint32_t)(ns / 1000000u);
	if (!(ad.slave & AD_READY) || (ad.slave & AD_FATAL)) {
		ad_crash();
		ad_fail(AD_ITSREADY, ad.slave & AD_FATAL ? -5 : -60);
		(void)pong_q6_scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), AD_PAS, 0, 0, &r1);
		if (!ad_handed) {
			(void)pong_q6_cxmx(false);
		}
		return false;
	}
	ad_stage(AD_ITSREADY);
	ad_log("ready");

	/* GLINK: descriptor and our FIFO in SMEM; the registered channels are opened by ad_service before its first poll */
	{
		uint32_t size = 0;
		volatile uint32_t *d;
		volatile uint8_t *txf;

		rc = pong_q6_alloc(&ad_part, AD_ITEM_GDESC, 32);
		if (!rc) {
			rc = pong_q6_alloc(&ad_part, AD_ITEM_GTX, AD_FIFO);
		}
		d = (volatile uint32_t *)(volatile void *)ad_item(AD_ITEM_GDESC, NULL);
		txf = ad_item(AD_ITEM_GTX, &size);
		if (rc || !d || !txf) {
			ad_fail(AD_GLINK, rc ? rc : -2);
			return false;
		}
		const QcomGlinkFifo tx = { &d[1], &d[0], txf, size }, rx = { &d[3], &d[2], NULL, 0 };

		qcom_glink_init(&ad_g, tx, rx, ad_kick, NULL);
		ad_glink_on = true;
	}
	return true;
}

static void
ad_thread(void *arg, wait_result_t wr)
{
	(void)arg;
	(void)wr;
	if (ad_boot()) {
		/* ponytail: 20 ms poll without the IPCC interrupt, as the SLPI; attach SPI 229 when playback needs the latency */
		for (;;) {
			ad_service();
			ad_ms(20);
		}
	}
	ad_log("boot stopped");
}

/* Once per boot, from `adsp boot` or the boot argument: the SMEM partition with the ADSP, stage-1 channel, then the thread's work.
 * 0, or a reply text for the failure. */
static const char *
ad_begin(void)
{
	if (!OSCompareAndSwap(0, 1, &ad_started)) {
		return "adsp: boot already started (adsp stat)\n";
	}
	if (!ad_sm && !(ad_sm = pong_q6_smem())) {
		ad_fail(AD_MAPPED, -12);
		return "adsp: map failed\n";
	}
	if (qcom_smem_partition(ad_sm, QCOM_SMEM_HOST_APPS, SMEM_HOST_ADSP, &ad_part)) {
		ad_fail(AD_MAPPED, -2);
		return "adsp: no SMEM partition with the ADSP\n";
	}
	if (!ad_find("apr_audio_svc")) {        /* no audio driver registered it: stage 1 still watches it come up */
		(void)sheng_adsp_channel("apr_audio_svc", AD_INTENT, AD_INTENTS, 0, NULL, NULL);
	}
	ad_stage(AD_MAPPED);
	return NULL;
}

/* Boot argument pong_adsp_auto=1 (or t970-audio with a run bit): the boot without USB, once the firmware is readable on the Data
 * volume (20 s, then every 2 s for 5 minutes). */
static void
ad_auto_thread(void *arg, wait_result_t wr)
{
	uint64_t size = 0;
	unsigned i;

	ad_ms(20000);
	for (i = 0; i < 150 && pong_q6_fw_check(AD_FW, &ad_img, &size); i++) {
		ad_ms(2000);
	}
	if (i == 150) {
		ad_fail(AD_FIRMWARE, 2);
		ad_log("auto: no firmware");
		return;
	}
	if (ad_begin()) {
		return;
	}
	ad_thread(arg, wr);
}

void pong_adsp_init(void);
extern void t970_audio_start(void);
/* From pong_usb_ctl_init (bsd_init): nothing unless asked. t970-audio (iokit/Kernel/T970Audio.cpp, rui's bits) registers its channel
 * now, before the ADSP boots, and implies the automatic ADSP boot; pong_adsp_auto=1 boots the ADSP alone. */
void
pong_adsp_init(void)
{
	uint32_t audio = 0, autoboot = 0, audio2 = 0;
	thread_t th;

	(void)PE_parse_boot_argn("t970-audio", &audio, sizeof(audio));
	(void)PE_parse_boot_argn("pong_adsp_auto", &autoboot, sizeof(autoboot));
	/* pong_audio2=1: a silent native output device (IOAudio2Device) whose clock runs, for media playback without speakers;
	 * 2: the same device on the speakers (needs t970-audio device mode). iokit/Kernel/T970IOAudio2.cpp */
	if (PE_parse_boot_argn("pong_audio2", &audio2, sizeof(audio2)) && (audio2 == 1 || audio2 == 2)) {
		extern void t970_audio2_start(unsigned mode);

		t970_audio2_start(audio2);
	}
	if (audio) {
		t970_audio_start();             /* checks its own run bits */
	}
	if ((autoboot || (audio & 1953u)) && kernel_thread_start((thread_continue_t)ad_auto_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}

#define AD_ADD(...) do { \
	if (k < cap - 1) { \
		int a_ = snprintf(reply + k, cap - k, __VA_ARGS__); \
		if (a_ > 0) { k += (size_t)a_; } \
	} \
	if (k > cap - 1) { k = cap - 1; } \
} while (0)

int
pong_adsp_boot_usb(char *reply, size_t cap, const char *args)
{
	size_t k = 0;

	if (!reply || cap < 64) {
		return -1;
	}
	reply[0] = '\0';
	while (args && *args == ' ') {
		args++;
	}
	if (!ad_sm && !(ad_sm = pong_q6_smem())) {
		snprintf(reply, cap, "adsp: map failed\n");
		return -1;
	}
	if (args && strcmp(args, "boot") == 0) {
		thread_t th;
		const char *no = ad_begin();

		if (no) {
			strlcpy(reply, no, cap);
			return -1;
		}
		if (kernel_thread_start((thread_continue_t)ad_thread, NULL, &th) != KERN_SUCCESS) {
			ad_fail(AD_MAPPED, -7);
			snprintf(reply, cap, "adsp: no thread\n");
			return -1;
		}
		thread_deallocate(th);
		snprintf(reply, cap, "adsp: boot started from %s (adsp stat)\n", AD_FW);
		return 0;
	}
	if (args && strcmp(args, "stat") == 0) {
		const ShengAdspChannel *apr = ad_find("apr_audio_svc");

		AD_ADD("adsp: stage=%d err=%d slave=%#x kib=%u ready_ms=%u qmp=%d glink=%u/%u ver=%u bad=%u unk=%u[%s]"
		    " apr=%u rx=%u op=%#x clients=%u note=%s\n", ad.stage, ad.err, ad.slave, ad.kib, ad.ready_ms, ad.qmp, ad_g.rx_messages,
		    ad_g.tx_messages, ad_g.version_agreed, ad_g.broken, ad_g.unknown_opens, ad_g.unknown_names,
		    apr && apr->glink && apr->glink->up ? 1u : 0u, ad.apr_rx, ad.apr_op, ad_nch, ad.note[0] ? ad.note : "-");
		return 0;
	}
	if (args && strcmp(args, "audio") == 0) {
		/* iokit/Kernel/T970Audio.cpp's diagnostics (rui's arrays; their meaning is in that file's comments) */
		extern volatile int32_t t970_audio_stats[16], t970_audio_cmd[16], t970_audio_service[8];
		extern volatile uint32_t t970_audio_dma[8], t970_audio_amp[4][4], t970_audio_i2c[3], t970_audio_halt;

		AD_ADD("adsp audio: stage=%d err=%d answers=%d sent=%d op=%#x core=%d fwk=%#x copp=%d periods=%d/%d/%d cmd",
		    t970_audio_stats[0], t970_audio_stats[1], t970_audio_stats[2], t970_audio_stats[3], (unsigned)t970_audio_stats[4],
		    t970_audio_stats[5], (unsigned)t970_audio_stats[6], t970_audio_stats[10], t970_audio_stats[12], t970_audio_stats[13],
		    t970_audio_stats[14]);
		for (unsigned i = 0; i < 16; i++) {
			AD_ADD("%c%d", i ? ',' : '=', t970_audio_cmd[i]);
		}
		{
			/* device mode (bit 32), T970Audio.cpp t970_audio_stream / t970_audio_bytes: runs started/stopped/failed, periods to the
			 * DSP sent/returned/returned with an error, peak per TDM slot (FL FR RL RR) of what went into the DSP buffers, the last
			 * failed start (stage << 16 | error); the tone's periods= above stay 0 in device mode */
			extern volatile uint32_t t970_audio_stream[16], t970_audio_bytes[12];

			/* slotpk is the largest since boot; runpk the largest of the current (or last) run, reset at each start: compare it
			 * between two runs of one sound at two volume settings to see whether iOS scales the samples (software volume) */
			AD_ADD(" dev=%u/%u/%u sent=%u/%u/%u slotpk=%u,%u,%u,%u runpk=%u late=%u lead=%u fail=%#x", t970_audio_stream[0],
			    t970_audio_stream[1], t970_audio_stream[2], t970_audio_stream[3], t970_audio_stream[4], t970_audio_stream[5],
			    t970_audio_bytes[0], t970_audio_bytes[1], t970_audio_bytes[2], t970_audio_bytes[3], t970_audio_stream[13],
			    t970_audio_stream[6], t970_audio_stream[10], t970_audio_stream[11]);
		}
		AD_ADD(" dma=%#x/%#x amp", t970_audio_dma[0], t970_audio_dma[6]);
		for (unsigned i = 0; i < 4; i++) {
			AD_ADD("%c%#x:%#x", i ? ',' : '=', t970_audio_amp[i][0], t970_audio_amp[i][1]);
		}
		AD_ADD(" i2c=%u/%u/%u svc=%d/%d halt=%#x", t970_audio_i2c[0], t970_audio_i2c[1], t970_audio_i2c[2],
		    t970_audio_service[0], t970_audio_service[1], t970_audio_halt);
		{
			/* capture (T970Audio.cpp t970_audio_mic): stage, error, frames, peak, the ldoc5 vote; plug-in reads, silent reads */
			extern volatile int32_t t970_audio_mic[20], t970_audio_micp[4];

			AD_ADD(" mic=%d/%d frames=%d peak=%d bias=%d reads=%d/%d", t970_audio_mic[0], t970_audio_mic[1], t970_audio_mic[7],
			    t970_audio_mic[8], t970_audio_mic[16], t970_audio_micp[0], t970_audio_micp[1]);
		}
		{
			/* IOAudio2Device (T970IOAudio2.cpp): mode, published, clients, StartIO ok/refused, frames passed, resyncs,
			 * dropped, StopIO, volume step << 8 | mute */
			extern volatile uint32_t t970_audio2[20];

			AD_ADD(" io2=%u/%#x clients=%u start=%u/%u frames=%u resync=%u drop=%u stop=%u vol=%#x", t970_audio2[0], t970_audio2[1],
			    t970_audio2[2], t970_audio2[3], t970_audio2[4], t970_audio2[5], t970_audio2[6], t970_audio2[7], t970_audio2[8],
			    t970_audio2[9]);
			/* the input stream (pong_audio2_in=1): on, frames copied, peak, resyncs; memory types asked and not served, last one */
			AD_ADD(" in=%u/%u/%u/%u mem=%u/%#x", t970_audio2[15], t970_audio2[10], t970_audio2[11], t970_audio2[14], t970_audio2[12],
			    t970_audio2[13]);
			/* the engine's own positions (input read / output committed; input moving = an app reads the microphone) and its
			 * control calls (count, last: ID << 16 | value; ID 1 volume step, 2 mute) */
			AD_ADD(" hal=%u/%u ctl=%u/%#x\n", t970_audio2[16], t970_audio2[17], t970_audio2[18], t970_audio2[19]);
		}
		return 0;
	}
	if (args && *args) {
		snprintf(reply, cap, "adsp: usage adsp | adsp boot | adsp stat | adsp audio\n");
		return -1;
	}

	/* check before `adsp boot`: reads, and the PAS "is supported" query */
	{
		QcomSmemPartition part;
		uint32_t slave = 0xffffffffu, at = 0, size = 0;
		uint64_t r1 = 0, fsize = 0;
		int64_t pas;
		int fe = -1;

		if (!qcom_smem_partition(ad_sm, QCOM_SMEM_HOST_APPS, SMEM_HOST_ADSP, &part) &&
		    !qcom_smem_find(ad_sm, &part, AD_ITEM_IN, &at, &size)) {
			QcomSmp2p view = { 0 };

			view.in = (volatile uint32_t *)(volatile void *)(ad_sm->base + at);
			view.remote_pid = SMEM_HOST_ADSP;
			if (!qcom_smp2p_check_in(view.in, 0, SMEM_HOST_ADSP)) {
				const int e = qcom_smp2p_find_in(&view, "slave-kernel");

				if (e >= 0) {
					slave = qcom_smp2p_in_value(&view, e);
				}
			}
		}
		pas = pong_q6_scm(QCOM_SCM_PAS_IS_SUPPORTED, qcom_scm_args(1, 0, 0, 0), AD_PAS, 0, 0, &r1);
		if (!ad_started) {
			fe = pong_q6_fw_check(AD_FW, &ad_img, &fsize);
		}
		AD_ADD("adsp: check slave=%#x pas1=%lld/%llu", slave, (long long)pas, (unsigned long long)r1);
		/* the same query for PAS 12 (SLPI) and 13 (GPU zap, which authenticates on this board): if 13 answers 0/0 too, the
		 * query says nothing here and pas1=0/0 is no reason to hold `adsp boot` back (11-16 half79n: pas1=0/0) */
		for (unsigned id = 12; id <= 13; id++) {
			const int64_t p = pong_q6_scm(QCOM_SCM_PAS_IS_SUPPORTED, qcom_scm_args(1, 0, 0, 0), id, 0, 0, &r1);

			AD_ADD(" pas%u=%lld/%llu", id, (long long)p, (unsigned long long)r1);
		}
		/* the DMA buffer of t970-audio (pil_cvp_region, first 512 KiB) must not be XNU RAM either */
		AD_ADD(" region_ram_pages=%u cvp_ram_pages=%u fw=%s e=%d size=%llu", pong_q6_ram_pages(AD_REGION, AD_REGION_SIZE),
		    pong_q6_ram_pages(0x8de00000ULL, 0x80000ULL), AD_FW, fe, (unsigned long long)fsize);
		if (fe == 0) {
			AD_ADD(" elf64=%u segs=%u span=%#llx/%#llx reloc=%u", ad_img.elf64, ad_img.count,
			    (unsigned long long)qcom_mdt_span(&ad_img), (unsigned long long)AD_REGION_SIZE, ad_img.relocatable);
		}
		AD_ADD(" stage=%d next=%s\n", ad.stage, ad_started ? "adsp stat" : "adsp boot");
	}
	return 0;
}
#endif /* PONG */
