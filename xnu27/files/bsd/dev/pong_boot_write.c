/*
 * SM-T970: write a new boot image to the Android 'boot' partition from iOS, so a test round needs no TWRP.
 *
 * USB commands (pong_usb_ctl.c hands them here):
 *   bootput <size> 0x<crc32>   receive <size> bytes (a multiple of 4096, at most the partition) into a zeroed buffer
 *                              the size of the partition; CRC32 (zlib) checked as the bytes arrive; "ANDROID!" magic
 *   bootput commit <sha256>    SHA-256 of the whole partition content (image + zero padding to 71,303,168 bytes) must
 *                              match; the battery must be at 30 % or more; then a kernel thread writes it
 *   bootput free               drop the buffer
 *   bootloc                    read-only: find the partition and hash its content (status shows the SHA-256)
 *   bootwrite status           state, progress, chunks skipped / written, the reason of a failure
 * Differential upload (z142; only the chunks that differ cross the cable):
 *   bootput base               a kernel thread reads the partition into the buffer and takes each 128 KiB chunk's CRC32;
 *                              'bootwrite status' says "loaded ... why base read in N ms" when it is done
 *   bootcrc <first>            CRC32 of chunks first.. (up to 32 per line, 544 chunks) of that base
 *   bootpatch <off> <len> 0x<crc32>  receive len bytes into the loaded buffer at off (both multiples of 4096); a CRC
 *                              mismatch or timeout drops the buffer. Then 'bootput commit <sha256>' as above.
 * The partition is found and bounded by the UFS driver (pong_ufs_boot_*, patch_native_ufs_t970.py step 7): GPT name
 * "boot", Android boot type GUID, exactly 4 KiB blocks 104723..122130 as TWRP measured, no overlap. Each 128 KiB
 * chunk is read first and skipped when equal, else written (FUA) and read back; block 0 (the header) is zeroed before
 * the first differing chunk and written last, so an interrupted write leaves a partition the boot loader rejects
 * instead of half an image. Then SYNCHRONIZE CACHE and a full read-back hash. A USB reboot is refused while chunks are
 * being written ("reboot force" overrides). A failure that poisons the UFS controller ends the write: TWRP then.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/thread.h>
#include <libkern/crc.h>
#include <libkern/crypto/sha2.h>
#include <mach/mach_time.h>

extern int pong_ufs_boot_locate(uint64_t *first, uint64_t *last, char *why, size_t why_cap) __attribute__((weak_import));
extern int pong_ufs_boot_io(int write, uint32_t rel, uint32_t blocks, void *buf) __attribute__((weak_import));
extern int pong_ufs_boot_sync(void) __attribute__((weak_import));
extern int pong_battery_last_permille;      /* IOPMPowerSource.cpp: state of charge in permille, -1 until read */

int pong_boot_usb(char *reply, size_t cap, const char *cmd);
int pong_boot_rx_active(void);
int pong_boot_feed(const uint8_t *data, unsigned len, char *reply, size_t cap);
int pong_boot_check_timeout(char *reply, size_t cap);
int pong_boot_busy(void);

#define BOOT_PART_BYTES 71303168u           /* 17408 blocks of 4 KiB: TWRP's sda22 */
#define BOOT_BLOCKS     17408u
#define CHUNK_BLOCKS    32u                 /* 128 KiB, the UFS driver's largest command */
#define CHUNK_BYTES     (CHUNK_BLOCKS * 4096u)
#define RX_TIMEOUT_MS   10000u

#define BOOT_CHUNKS     (BOOT_BLOCKS / CHUNK_BLOCKS)   /* 544 */
#define CRCS_PER_LINE   32u

enum { BW_IDLE, BW_RECV, BW_LOADED, BW_HASH, BW_LOCATE, BW_WRITE, BW_VERIFY, BW_DONE, BW_FAIL, BW_READ, BW_BASE };
static const char *const bw_names[] = { "idle", "recv", "loaded", "hash", "locate", "write", "verify", "done", "fail", "read",
	                                "base" };
enum { BW_MODE_WRITE, BW_MODE_LOC, BW_MODE_BASE };

static struct {
	uint8_t *buf;                       /* BOOT_PART_BYTES, zero beyond the image */
	uint32_t off, len, got, crc_want, crc_run;  /* off: where the bytes being received go (bootpatch), else 0 */
	uint64_t deadline;
	volatile uint32_t state;
	volatile uint32_t done;             /* blocks handled in the current phase */
	uint32_t skipped, written, retries;
	int mode;                           /* BW_MODE_*: what the thread does */
	int patch;                          /* the bytes being received are a bootpatch */
	uint32_t crcs[BOOT_CHUNKS];         /* the chunk CRCs of the last base read */
	int crcs_valid;
	uint8_t sha_want[32], sha_part[32];
	int sha_part_valid;
	uint64_t first, last;
	char why[96];
} bw;

static uint64_t
bw_ms(void)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000u;
}

static void
bw_set(uint32_t state)
{
	__atomic_store_n(&bw.state, state, __ATOMIC_RELEASE);
}

static uint32_t
bw_get(void)
{
	return __atomic_load_n(&bw.state, __ATOMIC_ACQUIRE);
}

int
pong_boot_busy(void)
{
	uint32_t s = bw_get();

	return s == BW_HASH || s == BW_LOCATE || s == BW_WRITE;
}

int
pong_boot_rx_active(void)
{
	return bw_get() == BW_RECV;
}

static void
bw_fail(const char *fmt, int a, uint32_t b)
{
	(void)snprintf(bw.why, sizeof(bw.why), fmt, a, b);
	bw_set(BW_FAIL);
}

static int
hexval(char c)
{
	return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

static void
hex32(char *out, const uint8_t *d)
{
	static const char x[] = "0123456789abcdef";

	for (int i = 0; i < 32; i++) {
		out[2 * i] = x[d[i] >> 4];
		out[2 * i + 1] = x[d[i] & 15];
	}
	out[64] = '\0';
}

static uint32_t
parse_u32(const char **pp)
{
	const char *p = *pp;
	uint32_t v = 0;
	int base = 10;

	while (*p == ' ') {
		p++;
	}
	if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
		base = 16;
		p += 2;
	}
	for (;;) {
		int d = hexval(*p);

		if (d < 0 || d >= base) {
			break;
		}
		v = v * (uint32_t)base + (uint32_t)d;
		p++;
	}
	*pp = p;
	return v;
}

/* One chunk through the driver, retrying a failure that left the controller usable; EIO means it is not. */
static int
bw_io(int write, uint32_t rel, uint32_t blocks, void *buf)
{
	int rc = EAGAIN;

	for (int attempt = 0; attempt < 4 && rc == EAGAIN; attempt++) {
		if (attempt) {
			bw.retries++;
			delay_for_interval(50, 1000000u);
		}
		rc = pong_ufs_boot_io(write, rel, blocks, buf);
	}
	return rc;
}

/* SHA-256 of the partition as it is on the disk, into bw.sha_part */
static int
bw_hash_partition(uint8_t *scratch)
{
	SHA256_CTX ctx;

	SHA256_Init(&ctx);
	for (uint32_t rel = 0; rel < BOOT_BLOCKS; rel += CHUNK_BLOCKS) {
		uint32_t n = BOOT_BLOCKS - rel < CHUNK_BLOCKS ? BOOT_BLOCKS - rel : CHUNK_BLOCKS;
		int rc = bw_io(0, rel, n, scratch);

		if (rc) {
			bw_fail("read failed (%d) at block %u", rc, rel);
			return -1;
		}
		SHA256_Update(&ctx, scratch, (size_t)n * 4096u);
		bw.done = rel + n;
	}
	SHA256_Final(bw.sha_part, &ctx);
	bw.sha_part_valid = 1;
	return 0;
}

/* Write chunk [rel, rel+n) unless the disk already holds it; zero the header block first if needed. */
static int
bw_chunk(uint32_t rel, uint32_t n, uint8_t *scratch, int *header_zeroed)
{
	const uint8_t *want = bw.buf + (size_t)rel * 4096u;
	int rc = bw_io(0, rel, n, scratch);

	if (rc) {
		bw_fail("read failed (%d) at block %u", rc, rel);
		return -1;
	}
	if (memcmp(scratch, want, (size_t)n * 4096u) == 0) {
		bw.skipped++;
		return 0;
	}
	if (!*header_zeroed && rel != 0) {
		/* from here on the partition is mixed: make it unbootable until the header goes in last */
		bzero(scratch, 4096u);
		rc = bw_io(1, 0, 1, scratch);
		if (rc) {
			bw_fail("header zeroing failed (%d) %u", rc, 0);
			return -1;
		}
		*header_zeroed = 1;
	}
	rc = bw_io(1, rel, n, (void *)(uintptr_t)want);
	if (rc == 0) {
		rc = bw_io(0, rel, n, scratch);
	}
	if (rc) {
		bw_fail(rc == EIO ? "UFS controller lost (%d) at block %u: restore boot from TWRP" : "write failed (%d) at block %u",
		    rc, rel);
		return -1;
	}
	if (memcmp(scratch, want, (size_t)n * 4096u) != 0) {
		bw_fail("read-back differs (%d) at block %u", 0, rel);
		return -1;
	}
	bw.written++;
	return 0;
}

static void
bw_idle_forever(void)
{
	for (;;) {
		delay_for_interval(60000, 1000000u);
	}
}

static void
bw_thread(__unused void *arg, __unused wait_result_t wr)
{
	uint8_t *scratch = kalloc_data(CHUNK_BYTES, Z_WAITOK | Z_NOPAGEWAIT);
	uint64_t t0 = bw_ms();
	int header_zeroed = 0;

	if (!scratch) {
		bw_fail("no memory for the chunk buffer (%d) %u", 0, 0);
		bw_idle_forever();
	}
	if (bw.mode == BW_MODE_WRITE) {
		SHA256_CTX ctx;
		uint8_t sha[32];

		bw_set(BW_HASH);
		SHA256_Init(&ctx);
		SHA256_Update(&ctx, bw.buf, BOOT_PART_BYTES);
		SHA256_Final(sha, &ctx);
		if (memcmp(sha, bw.sha_want, 32) != 0) {
			bw_fail("SHA-256 of the received image differs (%d) %u", 0, 0);
			goto out;
		}
	}
	bw_set(BW_LOCATE);
	bw.first = bw.last = 0;
	if (pong_ufs_boot_locate(&bw.first, &bw.last, bw.why, sizeof(bw.why)) != 0 || bw.last - bw.first + 1 != BOOT_BLOCKS) {
		bw_set(BW_FAIL);    /* bw.why holds the driver's reason */
		goto out;
	}
	if (bw.mode == BW_MODE_BASE) {
		/* the partition into the upload buffer, with each chunk's CRC: bootpatch then replaces only what differs */
		bw_set(BW_BASE);
		bw.done = 0;
		for (uint32_t c = 0; c < BOOT_CHUNKS; c++) {
			uint8_t *at = bw.buf + (size_t)c * CHUNK_BYTES;
			int rc = bw_io(0, c * CHUNK_BLOCKS, CHUNK_BLOCKS, at);

			if (rc) {
				bw_fail("read failed (%d) at block %u", rc, c * CHUNK_BLOCKS);
				goto out;
			}
			bw.crcs[c] = crc32(0, at, CHUNK_BYTES);
			bw.done = (c + 1) * CHUNK_BLOCKS;
		}
		bw.crcs_valid = 1;
		(void)snprintf(bw.why, sizeof(bw.why), "base read in %llu ms", (unsigned long long)(bw_ms() - t0));
		bw_set(BW_LOADED);
		goto out;
	}
	if (bw.mode == BW_MODE_LOC) {
		bw_set(BW_READ);
		bw.done = 0;
		if (bw_hash_partition(scratch) == 0) {
			(void)snprintf(bw.why, sizeof(bw.why), "read in %llu ms", (unsigned long long)(bw_ms() - t0));
			bw_set(BW_DONE);
		}
		goto out;
	}
	bw_set(BW_WRITE);
	bw.done = 0;
	bw.skipped = bw.written = bw.retries = 0;
	for (uint32_t rel = CHUNK_BLOCKS; rel < BOOT_BLOCKS; rel += CHUNK_BLOCKS) {
		uint32_t n = BOOT_BLOCKS - rel < CHUNK_BLOCKS ? BOOT_BLOCKS - rel : CHUNK_BLOCKS;

		if (bw_chunk(rel, n, scratch, &header_zeroed)) {
			goto out;
		}
		bw.done = rel + n;
	}
	if (bw_chunk(0, CHUNK_BLOCKS, scratch, &header_zeroed)) {      /* the header last */
		goto out;
	}
	if (bw.written && pong_ufs_boot_sync() != 0) {
		bw_fail("SYNCHRONIZE CACHE failed (%d) %u", 0, 0);
		goto out;
	}
	bw_set(BW_VERIFY);
	bw.done = 0;
	if (bw_hash_partition(scratch) != 0) {
		goto out;
	}
	if (memcmp(bw.sha_part, bw.sha_want, 32) != 0) {
		bw_fail("the partition's SHA-256 differs after writing (%d) %u", 0, 0);
		goto out;
	}
	(void)snprintf(bw.why, sizeof(bw.why), "%u chunks written, %u equal, %u retries, %llu ms", bw.written, bw.skipped,
	    bw.retries, (unsigned long long)(bw_ms() - t0));
	bw_set(BW_DONE);
out:
	kfree_data(scratch, CHUNK_BYTES);
	bw_idle_forever();
}

static int
bw_start(int mode, char *reply, size_t cap)
{
	thread_t th = THREAD_NULL;
	uint32_t before = bw_get();

	if (!pong_ufs_boot_locate || !pong_ufs_boot_io || !pong_ufs_boot_sync) {
		strlcpy(reply, "bootwrite: this kernel's UFS driver has no boot partition access\n", cap);
		return -1;
	}
	bw.mode = mode;
	bw.crcs_valid = 0;
	bw.why[0] = '\0';
	bw.sha_part_valid = 0;
	bw_set(mode == BW_MODE_WRITE ? BW_HASH : BW_LOCATE);
	if (kernel_thread_start(bw_thread, NULL, &th) != KERN_SUCCESS) {
		bw_set(before);
		strlcpy(reply, "bootwrite: no thread\n", cap);
		return -1;
	}
	thread_deallocate(th);
	strlcpy(reply, mode == BW_MODE_LOC ? "bootloc: started\n" : mode == BW_MODE_BASE ? "bootput: base reading\n" :
	    "bootput: committing\n", cap);
	return 0;
}

/* The upload buffer, allocated once and kept; zeroed here when asked. */
static int
bw_buf(int zero, char *reply, size_t cap)
{
	if (!bw.buf) {
		bw.buf = kalloc_data(BOOT_PART_BYTES, Z_WAITOK | Z_NOPAGEWAIT | Z_ZERO);
		if (!bw.buf) {
			strlcpy(reply, "bootput: no-mem\n", cap);
			return -1;
		}
	} else if (zero) {
		bzero(bw.buf, BOOT_PART_BYTES);
	}
	return 0;
}

static void
bw_recv(uint32_t off, uint32_t len, uint32_t crc, int patch)
{
	bw.off = off;
	bw.len = len;
	bw.got = 0;
	bw.crc_want = crc;
	bw.crc_run = 0;
	bw.patch = patch;
	bw.crcs_valid = 0;
	bw.deadline = bw_ms() + RX_TIMEOUT_MS;
	bw_set(BW_RECV);
}

int
pong_boot_feed(const uint8_t *data, unsigned len, char *reply, size_t cap)
{
	uint32_t room = bw.len - bw.got;

	if (bw_get() != BW_RECV) {
		return 0;
	}
	if (len > room) {
		len = room;
	}
	memcpy(bw.buf + bw.off + bw.got, data, len);
	bw.crc_run = crc32(bw.crc_run, data, len);
	bw.got += len;
	bw.deadline = bw_ms() + RX_TIMEOUT_MS;
	if (bw.got < bw.len) {
		return 0;
	}
	if (bw.crc_run != bw.crc_want) {
		/* a bootpatch leaves the buffer mixed: it is dropped either way (state idle; bootput / base start over) */
		bzero(bw.buf + bw.off, bw.len);
		bw_set(BW_IDLE);
		(void)snprintf(reply, cap, "%s: crc-mismatch got %08x want %08x\n", bw.patch ? "bootpatch" : "bootput",
		    bw.crc_run, bw.crc_want);
	} else if (bw.patch) {
		bw_set(BW_LOADED);
		(void)snprintf(reply, cap, "bootpatch: ok %u %u %08x\n", bw.off, bw.len, bw.crc_run);
	} else if (memcmp(bw.buf, "ANDROID!", 8) != 0) {
		bzero(bw.buf, bw.len);
		bw_set(BW_IDLE);
		strlcpy(reply, "bootput: not an Android boot image\n", cap);
	} else {
		bw_set(BW_LOADED);
		(void)snprintf(reply, cap, "bootput: ok %u %08x\n", bw.len, bw.crc_run);
	}
	return 1;
}

int
pong_boot_check_timeout(char *reply, size_t cap)
{
	if (bw_get() != BW_RECV || bw_ms() < bw.deadline) {
		return 0;
	}
	bzero(bw.buf + bw.off, bw.got);
	bw_set(BW_IDLE);
	(void)snprintf(reply, cap, "%s: timeout got %u\n", bw.patch ? "bootpatch" : "bootput", bw.got);
	return 1;
}

/* cmd: the whole command line ("bootput ...", "bootloc", "bootwrite status") */
int
pong_boot_usb(char *reply, size_t cap, const char *cmd)
{
	uint32_t s = bw_get();

	if (!reply || cap < 160 || !cmd) {
		return -1;
	}
	if (strcmp(cmd, "bootwrite status") == 0) {
		char sha[65];
		uint32_t total = s == BW_RECV ? bw.len : BOOT_BLOCKS;
		uint32_t done = s == BW_RECV ? bw.got : bw.done;

		hex32(sha, bw.sha_part);
		(void)snprintf(reply, cap, "bootwrite: %s %u/%u written %u equal %u retries %u lba %llu..%llu part %s why %s\n",
		    bw_names[s < sizeof(bw_names) / sizeof(bw_names[0]) ? s : 0], done, total, bw.written, bw.skipped, bw.retries,
		    (unsigned long long)bw.first, (unsigned long long)bw.last, bw.sha_part_valid ? sha : "-", bw.why[0] ? bw.why : "-");
		return 0;
	}
	if (pong_boot_busy() || s == BW_VERIFY || s == BW_READ || s == BW_LOCATE || s == BW_BASE) {
		strlcpy(reply, "bootwrite: busy\n", cap);
		return -1;
	}
	if (strncmp(cmd, "bootcrc", 7) == 0 && (cmd[7] == '\0' || cmd[7] == ' ')) {
		const char *p = cmd + 7;
		uint32_t first = parse_u32(&p);
		size_t at;

		if (s != BW_LOADED || !bw.crcs_valid) {
			strlcpy(reply, "bootcrc: no base ('bootput base' first)\n", cap);
			return -1;
		}
		if (first >= BOOT_CHUNKS) {
			strlcpy(reply, "bootcrc: first chunk out of range\n", cap);
			return -1;
		}
		at = (size_t)snprintf(reply, cap, "bootcrc: %u", first);
		for (uint32_t c = first; c < BOOT_CHUNKS && c < first + CRCS_PER_LINE && at + 11 < cap; c++) {
			at += (size_t)snprintf(reply + at, cap - at, " %08x", bw.crcs[c]);
		}
		strlcpy(reply + at, "\n", cap - at);
		return 0;
	}
	if (strncmp(cmd, "bootpatch ", 10) == 0) {
		const char *p = cmd + 10;
		uint32_t off = parse_u32(&p);
		uint32_t len = parse_u32(&p);
		uint32_t crc = parse_u32(&p);

		if (s != BW_LOADED || !bw.buf) {
			strlcpy(reply, "bootpatch: nothing loaded ('bootput base' first)\n", cap);
			return -1;
		}
		if (!len || ((off | len) & 4095u) || off > BOOT_PART_BYTES || len > BOOT_PART_BYTES - off) {
			strlcpy(reply, "bootpatch: offset and length must be multiples of 4096 inside 71303168\n", cap);
			return -1;
		}
		bw_recv(off, len, crc, 1);
		(void)snprintf(reply, cap, "bootpatch: ready %u %u\n", off, len);
		return 0;
	}
	if (strcmp(cmd, "bootput base") == 0) {
		if (s == BW_RECV) {
			strlcpy(reply, "bootput: an upload is in progress\n", cap);
			return -1;
		}
		if (bw_buf(0, reply, cap)) {
			return -1;
		}
		return bw_start(BW_MODE_BASE, reply, cap);
	}
	if (strcmp(cmd, "bootloc") == 0) {
		if (s == BW_RECV) {
			strlcpy(reply, "bootloc: an upload is in progress\n", cap);
			return -1;
		}
		return bw_start(BW_MODE_LOC, reply, cap);
	}
	if (strcmp(cmd, "bootput free") == 0) {
		if (bw.buf) {
			kfree_data(bw.buf, BOOT_PART_BYTES);
			bw.buf = NULL;
		}
		bw.len = bw.got = 0;
		bw_set(BW_IDLE);
		strlcpy(reply, "bootput: freed\n", cap);
		return 0;
	}
	if (strncmp(cmd, "bootput commit ", 15) == 0) {
		const char *h = cmd + 15;

		if (s != BW_LOADED) {
			strlcpy(reply, "bootput: nothing loaded\n", cap);
			return -1;
		}
		for (int i = 0; i < 32; i++) {
			int hi = hexval(h[2 * i]), lo = hi < 0 ? -1 : hexval(h[2 * i + 1]);

			if (hi < 0 || lo < 0) {
				strlcpy(reply, "bootput: commit needs the 64-digit SHA-256\n", cap);
				return -1;
			}
			bw.sha_want[i] = (uint8_t)(hi << 4 | lo);
		}
		if (memcmp(bw.buf, "ANDROID!", 8) != 0) {      /* after bootpatch: the header must still be a boot image */
			strlcpy(reply, "bootput: not an Android boot image\n", cap);
			return -1;
		}
		if (pong_battery_last_permille < 300) {
			(void)snprintf(reply, cap, "bootput: battery %d permille (unknown or below 30 %%): not writing\n",
			    pong_battery_last_permille);
			return -1;
		}
		return bw_start(BW_MODE_WRITE, reply, cap);
	}
	if (strncmp(cmd, "bootput ", 8) == 0) {
		const char *p = cmd + 8;
		uint32_t size = parse_u32(&p);
		uint32_t crc = parse_u32(&p);

		if (s == BW_RECV) {
			strlcpy(reply, "bootput: an upload is in progress\n", cap);
			return -1;
		}
		if (size < 4096u || size > BOOT_PART_BYTES || (size & 4095u)) {
			strlcpy(reply, "bootput: size must be a multiple of 4096 up to 71303168\n", cap);
			return -1;
		}
		if (bw_buf(1, reply, cap)) {
			return -1;
		}
		bw_recv(0, size, crc, 0);
		(void)snprintf(reply, cap, "bootput: ready %u\n", size);
		return 0;
	}
	strlcpy(reply, "bootput: unknown subcommand\n", cap);
	return -1;
}
