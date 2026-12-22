/*
 * Pong development AppleKeyStore compatibility service, adapted from the
 * supplied MiniAppleKeyStore from the earlier port.
 *
 * Default (boot argument pong_keybag_passcode absent or 0): a volatile software
 * keybag with no passcode and no hardware-backed secrets, exactly as before. It
 * implements the earlier port's development keybag protocol, including
 * reversible software wrapping ("HKwr"), so MobileKeyBag and keychain clients
 * run without a SEP. That wrapping is not encryption.
 *
 * Passcode keybag (z133, pong_keybag_passcode=1 with pong_software_keybag=1;
 * design work/passcode_scope/PLAN.md):
 *  - /private/var/pong/keybag (Data volume, root 0600) holds three random class
 *    keys: A (classes 1 2 7 10 13, usable while unlocked), C (3 8 11, after the
 *    first unlock since boot) and D (everything else, always). The file has two
 *    checksummed slots written alternately, so a torn write keeps the previous one.
 *  - With a passcode, keys A and C are stored XORed with HMAC(KEK, ...) where
 *    KEK = PBKDF2-HMAC-SHA256(passcode, salt, 100000), plus a KEK verifier. On lock
 *    key A is wiped from memory; after a reboot A and C stay absent until the first
 *    unlock. There is no hardware key: whoever copies the file can try passcodes
 *    offline at the KDF's cost, so short passcodes give little offline protection.
 *  - New wraps are "P" blobs, same size as before (8 + key): 'P', class, 6-byte
 *    HMAC tag over the key (synthetic IV), key XOR an HMAC-SHA256 key stream.
 *    Old "HKwr" blobs still unwrap (migration), gated by the same lock rules.
 *  - Wrong passcodes count; from the 6th the next try waits 60 s, then 300, 900,
 *    3600 (no wipe, no permanent block). The count and wait survive reboots.
 *  - Rollback: remove the boot argument. Locks, passcode checks and new "P" wraps
 *    stop; "P" blobs of class D, and of every class if the passcode was removed
 *    first, still unwrap from the file. USB `keybag reset` removes the passcode
 *    while unlocked; `keybag reset erase` also replaces keys that are not in memory.
 *  - USB `keybag` shows the state and the last calls (selector, process, result).
 */
#include <pexpert/arm64/board_config.h>
#if defined(PONG) && (DEVELOPMENT || DEBUG) && !SECURE_KERNEL
#include <IOKit/IOLib.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <libkern/crypto/sha2.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/systm.h>

#include "MiniDrivers.h"

extern "C" void read_random(void *buffer, unsigned int bytes);
extern "C" int pong_kfile_rw(const char *path, void *buf, int len, long long off, int write);   /* bsd/dev/pong_wifi_tools.c */
extern "C" int pong_kernel_mkdir(const char *path, int mode);                                   /* bsd/vfs/vfs_syscalls.c */

static uint64_t
kbMicros(void)
{
	uint64_t abs, ns;
	clock_get_uptime(&abs);
	absolutetime_to_nanoseconds(abs, &ns);
	return ns / 1000;
}

static uint64_t
kbNow(void)
{
	clock_sec_t s;
	clock_usec_t u;
	clock_get_calendar_microtime(&s, &u);
	return (uint64_t)s;
}

/* ==== keybag core begin (work/passcode_scope/kb_selftest.sh also builds this part in user space) ==== */
#define KB_PATH   "/private/var/pong/keybag"
#define KB_DIR    "/private/var/pong"
#define KB_DATA   "/private/var/mobile"   /* exists once the Data volume is mounted */
#define KB_MAGIC  0x31424b50u             /* "PKB1" */
#define KB_ITERS  100000u
#define KB_PC_MAX 128
#define KB_PASS   ((IOReturn)1)           /* not handled here: the volatile keybag answers */

enum { KB_A, KB_C, KB_D, KB_TIERS };
enum { KB_UNKNOWN, KB_LOADED, KB_BROKEN };

struct kb_rec {
	uint32_t magic, version;
	uint64_t gen;
	uint32_t has, iters, failed, pad;
	uint64_t backoff_until, changed_at;
	uint8_t salt[16], verifier[32], keys[KB_TIERS][32], sum[32];
};

static struct {
	int on, state, slot, locked, once, lastErr;
	uint32_t kdfMs;
	uint64_t lastTry;
	struct kb_rec rec;
	uint8_t key[KB_TIERS][32];
	bool have[KB_TIERS];
} kb;

/* Match the upstream development format; the fixed pattern is not a secret. */
static const uint8_t kWrapMark[4] = { 'H', 'K', 'w', 'r' };

static void
wrapMix(uint8_t *bytes, size_t length)
{
	for (size_t i = 0; i < length; i++) {
		bytes[i] ^= (uint8_t)(0x5a + 37 * i);
	}
}

static int
kbTier(uint32_t cls)
{
	switch (cls & 0x1f) {
	case 1: case 2: case 7: case 10: case 13: return KB_A;
	case 3: case 8: case 11: return KB_C;
	default: return KB_D;
	}
}

struct kb_hmac { SHA256_CTX in, out; };

static void
kbHmacInit(struct kb_hmac *h, const uint8_t *key, size_t klen)
{
	uint8_t pad[64], k[32];
	if (klen > 64) {
		SHA256_CTX c;
		SHA256_Init(&c);
		SHA256_Update(&c, key, klen);
		SHA256_Final(k, &c);
		key = k;
		klen = 32;
	}
	for (size_t i = 0; i < 64; i++) pad[i] = (uint8_t)((i < klen ? key[i] : 0) ^ 0x36);
	SHA256_Init(&h->in);
	SHA256_Update(&h->in, pad, 64);
	for (size_t i = 0; i < 64; i++) pad[i] ^= 0x36 ^ 0x5c;
	SHA256_Init(&h->out);
	SHA256_Update(&h->out, pad, 64);
	bzero(pad, sizeof(pad));
	bzero(k, sizeof(k));
}

static void
kbHmacRun(const struct kb_hmac *h, const void *a, size_t al, const void *b, size_t bl, uint8_t out[32])
{
	SHA256_CTX c = h->in;
	if (al) SHA256_Update(&c, a, al);
	if (bl) SHA256_Update(&c, b, bl);
	SHA256_Final(out, &c);
	c = h->out;
	SHA256_Update(&c, out, 32);
	SHA256_Final(out, &c);
	bzero(&c, sizeof(c));
}

/* PBKDF2-HMAC-SHA256, one block. One trailing NUL is ignored so a C-string and a counted passcode match. */
static void
kbKdf(const uint8_t *pc, size_t len, const uint8_t salt[16], uint32_t iters, uint8_t out[32])
{
	static const uint8_t one[4] = { 0, 0, 0, 1 };
	struct kb_hmac h;
	uint8_t u[32];
	uint64_t t0 = kbMicros();

	if (len && pc[len - 1] == 0) len--;
	kbHmacInit(&h, pc, len);
	kbHmacRun(&h, salt, 16, one, 4, u);
	memcpy(out, u, 32);
	for (uint32_t i = 1; i < iters; i++) {
		kbHmacRun(&h, u, 32, NULL, 0, u);
		for (int j = 0; j < 32; j++) out[j] ^= u[j];
	}
	kb.kdfMs = (uint32_t)((kbMicros() - t0) / 1000);
	bzero(&h, sizeof(h));
	bzero(u, sizeof(u));
}

static void
kbLabel(const uint8_t kek[32], const char *label, uint8_t idx, uint8_t out[32])
{
	struct kb_hmac h;
	kbHmacInit(&h, kek, 32);
	kbHmacRun(&h, label, 4, &idx, 1, out);
	bzero(&h, sizeof(h));
}

static bool
kbSame(const uint8_t *a, const uint8_t *b, size_t n)
{
	uint8_t d = 0;
	for (size_t i = 0; i < n; i++) d |= a[i] ^ b[i];
	return d == 0;
}

/* kb.key[] (A and C must be present) -> kb.rec.keys/verifier; kek NULL stores them in the clear (no passcode). */
static void
kbSeal(const uint8_t *kek)
{
	uint8_t pad[32];
	memcpy(kb.rec.keys, kb.key, sizeof(kb.rec.keys));
	bzero(kb.rec.verifier, sizeof(kb.rec.verifier));
	if (kek) {
		kbLabel(kek, "PKBv", 0, kb.rec.verifier);
		for (int t = KB_A; t < KB_D; t++) {
			kbLabel(kek, "PKBk", (uint8_t)t, pad);
			for (int j = 0; j < 32; j++) kb.rec.keys[t][j] ^= pad[j];
		}
	}
	bzero(pad, sizeof(pad));
}

static bool
kbMatch(const uint8_t *pc, size_t len, uint8_t kek[32])
{
	uint8_t v[32];
	kbKdf(pc, len, kb.rec.salt, kb.rec.iters, kek);
	kbLabel(kek, "PKBv", 0, v);
	bool ok = kbSame(v, kb.rec.verifier, 32);
	bzero(v, sizeof(v));
	if (!ok) bzero(kek, 32);
	return ok;
}

static void
kbOpenKeys(const uint8_t kek[32])
{
	uint8_t pad[32];
	for (int t = KB_A; t < KB_D; t++) {
		kbLabel(kek, "PKBk", (uint8_t)t, pad);
		for (int j = 0; j < 32; j++) kb.key[t][j] = kb.rec.keys[t][j] ^ pad[j];
		kb.have[t] = true;
	}
	bzero(pad, sizeof(pad));
}

static void
kbSum(const struct kb_rec *r, uint8_t out[32])
{
	SHA256_CTX c;
	SHA256_Init(&c);
	SHA256_Update(&c, r, __builtin_offsetof(struct kb_rec, sum));
	SHA256_Final(out, &c);
}

static bool
kbValid(const struct kb_rec *r)
{
	uint8_t s[32];
	kbSum(r, s);
	return r->magic == KB_MAGIC && r->version == 1 && r->has <= 1 && r->iters >= 1000 && r->iters <= 10000000 &&
	       kbSame(s, r->sum, 32);
}

/* Writes kb.rec (generation + 1) to the other slot; kb.rec/kb.slot change only when the write succeeded. */
static int
kbSave(void)
{
	struct kb_rec r = kb.rec;
	int slot = kb.slot ^ 1, e;

	r.magic = KB_MAGIC;
	r.version = 1;
	r.gen++;
	kbSum(&r, r.sum);
	e = pong_kfile_rw(KB_PATH, &r, (int)sizeof(r), (long long)slot * (long long)sizeof(r), 1);
	if (e == ENOENT && pong_kernel_mkdir(KB_DIR, 0700) == 0) {
		e = pong_kfile_rw(KB_PATH, &r, (int)sizeof(r), (long long)slot * (long long)sizeof(r), 1);
	}
	kb.lastErr = e;
	if (e == 0) {
		kb.rec = r;
		kb.slot = slot;
	}
	bzero(&r, sizeof(r));
	return e;
}

/* State after loading or creating kb.rec: no passcode = all keys, passcode = only D until the first unlock. */
static void
kbLoaded(void)
{
	bzero(kb.key, sizeof(kb.key));
	memcpy(kb.key[KB_D], kb.rec.keys[KB_D], 32);
	kb.have[KB_D] = true;
	if (!kb.rec.has) {
		memcpy(kb.key, kb.rec.keys, sizeof(kb.key));
		kb.have[KB_A] = kb.have[KB_C] = true;
		kb.locked = 0;
		kb.once = 1;
	} else {
		kb.have[KB_A] = kb.have[KB_C] = false;
		kb.locked = 1;
		kb.once = 0;
	}
}

static void
kbFresh(void)
{
	bzero(&kb.rec, sizeof(kb.rec));
	kb.rec.iters = KB_ITERS;
	read_random(kb.rec.keys, sizeof(kb.rec.keys));
	kb.slot = 1;   /* the first save goes to slot 0 */
}

/* Called with the lock held before every passcode-mode answer. create: make a new keybag when there is none. */
static void
kbLoad(int create)
{
	struct kb_rec s[2];
	int e[2];
	bool ok[2];
	uint64_t now = kbMicros();

	if (kb.state != KB_UNKNOWN || (kb.lastTry && now - kb.lastTry < 1000000)) return;
	kb.lastTry = now;
	for (int i = 0; i < 2; i++) {
		e[i] = pong_kfile_rw(KB_PATH, &s[i], (int)sizeof(s[i]), (long long)i * (long long)sizeof(s[i]), 0);
		ok[i] = e[i] == 0 && kbValid(&s[i]);
	}
	if (ok[0] || ok[1]) {
		int i = ok[0] && ok[1] ? (s[1].gen > s[0].gen) : ok[1];
		kb.rec = s[i];
		kb.slot = i;
		kb.state = KB_LOADED;
		kbLoaded();
		IOLog("MiniAppleKeyStore: keybag loaded (slot %d gen %llu, passcode %s)\n", i,
		    (unsigned long long)kb.rec.gen, kb.rec.has ? "set" : "none");
	} else if (e[0] == ENOENT) {
		if (create && pong_kfile_rw(KB_DATA, NULL, 0, 0, 0) == 0) {
			kbFresh();
			if (kbSave() == 0) {
				kb.state = KB_LOADED;
				kbLoaded();
				IOLog("MiniAppleKeyStore: new keybag created\n");
			} else {
				bzero(&kb.rec, sizeof(kb.rec));
			}
		}
	} else if (e[0] == 0) {
		kb.state = KB_BROKEN;
		IOLog("MiniAppleKeyStore: keybag file damaged; volatile answers until `keybag reset erase`\n");
	}
	bzero(s, sizeof(s));
}

static uint32_t
kbDelay(uint32_t failed)
{
	return failed < 6 ? 0 : failed == 6 ? 60 : failed == 7 ? 300 : failed == 8 ? 900 : 3600;
}

/* Seconds until the next try is allowed (a clock that went back cannot make it longer than an hour). */
static uint64_t
kbWait(void)
{
	uint64_t now = kbNow();
	if (kb.rec.backoff_until <= now) return 0;
	if (kb.rec.backoff_until - now > 3600) kb.rec.backoff_until = now + 3600;
	return kb.rec.backoff_until - now;
}

static void
kbFail(void)
{
	uint32_t d;
	kb.rec.failed++;
	d = kbDelay(kb.rec.failed);
	kb.rec.backoff_until = d ? kbNow() + d : 0;
	(void)kbSave();
}

static void
kbGood(const uint8_t kek[32])
{
	kbOpenKeys(kek);
	if (kb.rec.failed || kb.rec.backoff_until) {
		kb.rec.failed = 0;
		kb.rec.backoff_until = 0;
		(void)kbSave();
	}
}

static IOReturn
kbCheck(const uint8_t *pc, size_t len)
{
	uint8_t kek[32];
	if (!kb.rec.has) return kIOReturnSuccess;
	if (kbWait()) return kIOReturnNotPermitted;
	if (!kbMatch(pc, len, kek)) {
		kbFail();
		return kIOReturnNotPermitted;
	}
	kbGood(kek);
	bzero(kek, sizeof(kek));
	return kIOReturnSuccess;
}

static IOReturn
kbUnlock(const uint8_t *pc, size_t len)
{
	IOReturn r = kbCheck(pc, len);
	if (r == kIOReturnSuccess) {
		kb.locked = 0;
		kb.once = 1;
	}
	return r;
}

static void
kbLock(void)
{
	if (!kb.rec.has) return;
	kb.locked = 1;
	bzero(kb.key[KB_A], 32);
	kb.have[KB_A] = false;
}

/* aks_change_secret: nl == 0 removes the passcode. The file is written before anything changes in memory. */
static IOReturn
kbChange(const uint8_t *old, size_t ol, const uint8_t *nw, size_t nl)
{
	struct kb_rec prev;
	uint8_t kek[32];
	IOReturn r = kbCheck(old, ol);

	if (r != kIOReturnSuccess) return r;
	if (!kb.have[KB_A] || !kb.have[KB_C]) return kIOReturnNotPermitted;
	prev = kb.rec;
	if (nl == 0) {
		kb.rec.has = 0;
		bzero(kb.rec.salt, sizeof(kb.rec.salt));
		kbSeal(NULL);
	} else {
		read_random(kb.rec.salt, sizeof(kb.rec.salt));
		kb.rec.iters = KB_ITERS;
		kbKdf(nw, nl, kb.rec.salt, kb.rec.iters, kek);
		kb.rec.has = 1;
		kbSeal(kek);
		bzero(kek, sizeof(kek));
	}
	kb.rec.failed = 0;
	kb.rec.backoff_until = 0;
	kb.rec.changed_at = kbNow();
	if (kbSave() != 0) {
		kb.rec = prev;
		bzero(&prev, sizeof(prev));
		return kIOReturnIOError;
	}
	bzero(&prev, sizeof(prev));
	kb.locked = 0;
	kb.once = 1;
	return kIOReturnSuccess;
}

/* aks_verify_password: try the OCTET/UTF8/context strings of the DER request (format unconfirmed, PLAN.md D2). */
static IOReturn
kbVerifyDer(const uint8_t *der, size_t len)
{
	uint8_t kek[32];
	size_t i = 0;
	int tries = 0;

	if (!kb.rec.has) return kIOReturnSuccess;
	if (kbWait()) return kIOReturnNotPermitted;
	while (i + 2 <= len) {
		uint8_t tag = der[i++];
		size_t l = der[i++];
		if (l & 0x80) {
			size_t n = l & 0x7f;
			if (n == 0 || n > 2 || i + n > len) break;
			for (l = 0; n; n--) l = (l << 8) | der[i++];
		}
		if (tag & 0x20) continue;          /* constructed: walk into it */
		if (l > len - i) break;
		if ((tag == 0x04 || tag == 0x0c || (tag & 0xc0) == 0x80) && l && l <= KB_PC_MAX && tries < 4) {
			tries++;
			if (kbMatch(der + i, l, kek)) {
				bool wasA = kb.have[KB_A], wasC = kb.have[KB_C];
				kbGood(kek);
				if (!wasA) { bzero(kb.key[KB_A], 32); kb.have[KB_A] = false; }   /* checking does not unlock */
				if (!wasC) { bzero(kb.key[KB_C], 32); kb.have[KB_C] = false; }
				bzero(kek, sizeof(kek));
				return kIOReturnSuccess;
			}
		}
		i += l;
	}
	kbFail();
	return kIOReturnNotPermitted;
}

/* out must hold 8 + len. */
static IOReturn
kbWrap(uint32_t cls, const uint8_t *in, size_t len, uint8_t *out)
{
	int t = kbTier(cls);
	struct kb_hmac h;
	uint8_t tag[32], blk[32], hdr[6] = { 'P', 'K', 'w', 't', (uint8_t)cls, (uint8_t)len };

	if (!kb.have[t]) return kIOReturnNotPermitted;
	kbHmacInit(&h, kb.key[t], 32);
	kbHmacRun(&h, hdr, sizeof(hdr), in, len, tag);
	out[0] = 'P';
	out[1] = (uint8_t)cls;
	memcpy(out + 2, tag, 6);
	for (size_t i = 0; i < len; i++) {
		if (i % 32 == 0) {
			uint8_t ctr[9];
			memcpy(ctr, out, 8);
			ctr[8] = (uint8_t)(i / 32);
			kbHmacRun(&h, "PKwe", 4, ctr, 9, blk);
		}
		out[8 + i] = in[i] ^ blk[i % 32];
	}
	bzero(&h, sizeof(h));
	bzero(blk, sizeof(blk));
	return kIOReturnSuccess;
}

/* blob = 'P' wrap of 8 + len bytes; out gets len bytes. */
static IOReturn
kbUnwrap(const uint8_t *blob, size_t len, uint8_t *out)
{
	uint8_t cls = blob[1];
	int t = kbTier(cls);
	struct kb_hmac h;
	uint8_t tag[32], blk[32], hdr[6] = { 'P', 'K', 'w', 't', cls, (uint8_t)len };
	bool ok;

	if (!kb.have[t]) return kIOReturnNotPermitted;
	kbHmacInit(&h, kb.key[t], 32);
	for (size_t i = 0; i < len; i++) {
		if (i % 32 == 0) {
			uint8_t ctr[9];
			memcpy(ctr, blob, 8);
			ctr[8] = (uint8_t)(i / 32);
			kbHmacRun(&h, "PKwe", 4, ctr, 9, blk);
		}
		out[i] = blob[8 + i] ^ blk[i % 32];
	}
	kbHmacRun(&h, hdr, sizeof(hdr), out, len, tag);
	ok = kbSame(tag, blob + 2, 6);
	bzero(&h, sizeof(h));
	bzero(blk, sizeof(blk));
	if (!ok) {
		bzero(out, len);
		return kIOReturnBadArgument;
	}
	return kIOReturnSuccess;
}

/* USB `keybag reset [erase]`: 0 done, -1 keys not in memory (needs erase), -2 Data volume absent, -3 write failed. */
static int
kbReset(int erase)
{
	struct kb_rec prev;

	if (kb.state != KB_LOADED) {
		if (!erase) return -1;
		if (pong_kfile_rw(KB_DATA, NULL, 0, 0, 0) != 0) return -2;
		kbFresh();
		if (kbSave() != 0) return -3;
		kb.state = KB_LOADED;
		kbLoaded();
		return 0;
	}
	if (!kb.have[KB_A] || !kb.have[KB_C]) {
		if (!erase) return -1;
		for (int t = KB_A; t < KB_D; t++) {
			if (!kb.have[t]) {
				read_random(kb.key[t], 32);
				kb.have[t] = true;
			}
		}
	}
	prev = kb.rec;
	kb.rec.has = 0;
	kb.rec.failed = 0;
	kb.rec.backoff_until = 0;
	kb.rec.changed_at = kbNow();
	bzero(kb.rec.salt, sizeof(kb.rec.salt));
	kbSeal(NULL);
	if (kbSave() != 0) {
		kb.rec = prev;
		bzero(&prev, sizeof(prev));
		return -3;
	}
	bzero(&prev, sizeof(prev));
	kb.locked = 0;
	kb.once = 1;
	return 0;
}
static size_t
derPut(uint8_t *buf, size_t length, const char *key, uint64_t value)
{
	size_t keyLength = strlen(key), n = 1;
	while (n < 8 && value >= (1ULL << (8 * n - 1))) n++;
	buf[length++] = 0x30;
	buf[length++] = (uint8_t)(keyLength + 4 + n);
	buf[length++] = 0x0c;
	buf[length++] = (uint8_t)keyLength;
	memcpy(buf + length, key, keyLength);
	length += keyLength;
	buf[length++] = 0x02;
	buf[length++] = (uint8_t)n;
	while (n--) buf[length++] = (uint8_t)(value >> (8 * n));
	return length;
}

/* Entries were written from offset 3; close the SET with a minimal DER length. */
static size_t
derSet(uint8_t *buf, size_t length)
{
	size_t content = length - 3;
	buf[0] = 0x31;
	if (content < 0x80) {
		buf[1] = (uint8_t)content;
		memmove(buf + 2, buf + 3, content);
		return content + 2;
	}
	buf[1] = 0x81;
	buf[2] = (uint8_t)content;
	return length;
}

static size_t
deviceState(uint8_t *buf, uint64_t ss, uint64_t sls, uint64_t sb, uint64_t sfa)
{
	size_t length = 3;
	length = derPut(buf, length, "sb", sb);
	length = derPut(buf, length, "sr", 0);
	length = derPut(buf, length, "ss", ss);
	length = derPut(buf, length, "sas", 0);
	length = derPut(buf, length, "sfa", sfa);
	length = derPut(buf, length, "sgs", 0);
	length = derPut(buf, length, "sls", sls);
	length = derPut(buf, length, "sgpe", 0);
	length = derPut(buf, length, "srcd", 0);
	return derSet(buf, length);
}

static size_t
configuration(uint8_t *buf)
{
	size_t length = 3;
	length = derPut(buf, length, "bd", 0);
	length = derPut(buf, length, "gp", 0);
	length = derPut(buf, length, "mua", 10);
	return derSet(buf, length);
}

/* ==== keybag core end ==== */

enum {
	kAKSOpenCheck           = 0x00,
	kAKSGetLockState        = 0x07,
	kAKSLockDevice          = 0x08,
	kAKSUnlockDevice        = 0x09,
	kAKSWrapKey             = 0x0a,
	kAKSUnwrapKey           = 0x0b,
	kAKSUnlockBag           = 0x0c,
	kAKSLockBag             = 0x0d,
	kAKSGetSystem           = 0x0e,
	kAKSChangeSecret        = 0x0f,
	kAKSGetDeviceState      = 0x11,
	kAKSGetBagUUID          = 0x17,
	kAKSAssertHold          = 0x1a,
	kAKSAssertDrop          = 0x1b,
	kAKSGetConfiguration    = 0x1f,
	kAKSLockDeviceNow       = 0x20,
	kAKSGetExtendedState    = 0x23,
	kAKSGeneration          = 0x28,
	kAKSVerifyPassword      = 0x2a,
	kAKSAssertPromote       = 0x64,
	kAKSAssertConsume       = 0x65,
	kAKSNotifyStateSet      = 0x66,
	kAKSNotifyStateIsSet    = 0x67,
	kAKSChangeSecretEpilog  = 0x69,
	kAKSPrewarm             = 0x73,
};

#define kAKSStateFlags        0x6 /* no passcode, unlocked since boot */
#define kAKSLockStateDisabled 3

static uint64_t gAKSLogged[4];
static bool gAKSNotifyState;
static IOLock *gKBLock;
static struct { uint8_t sel; int32_t ret; char who[12]; } gKBRing[8];
static unsigned gKBRingN;

class AppleKeyStore : public IOService
{
	OSDeclareDefaultStructors(AppleKeyStore);
public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AppleKeyStore, IOService);

bool
AppleKeyStore::start(IOService *provider)
{
	if (!IOService::start(provider)) return false;
	if (!setProperty(kIOUserClientClassKey, "AppleKeyStoreUserClient") ||
	    !setProperty("PongVolatileSoftwareKeybag", kb.on ? kOSBooleanFalse : kOSBooleanTrue)) {
		IOLog("MiniAppleKeyStore: incomplete software keybag properties; service not published\n");
		IOService::stop(provider);
		return false;
	}
	setName("AppleKeyStore");
	registerService();
	IOLog("MiniAppleKeyStore: %s software keybag published; software wrap/unwrap enabled\n",
	    kb.on ? "passcode" : "no-passcode");
	return true;
}

class AppleKeyStoreUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(AppleKeyStoreUserClient);
	static IOReturn answer(IOExternalMethodArguments *, const uint8_t *, size_t);
	static IOReturn passcodeMethod(uint32_t, IOExternalMethodArguments *);
public:
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	IOReturn registerNotificationPort(mach_port_t, UInt32, io_user_reference_t) APPLE_KEXT_OVERRIDE;
	IOReturn externalMethod(uint32_t, IOExternalMethodArguments *,
	    IOExternalMethodDispatch *, OSObject *, void *) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AppleKeyStoreUserClient, IOUserClient);

IOReturn
AppleKeyStoreUserClient::clientClose(void)
{
	if (!isInactive()) terminate();
	return kIOReturnSuccess;
}

IOReturn
AppleKeyStoreUserClient::registerNotificationPort(mach_port_t port,
    __unused UInt32 type, __unused io_user_reference_t refCon)
{
	/* No hardware-backed keys/bags are ever queued for backup; lock-state notices are not sent (PLAN.md D3). */
	releaseNotificationPort(port);
	return kIOReturnSuccess;
}

IOReturn
AppleKeyStoreUserClient::answer(IOExternalMethodArguments *args,
    const uint8_t *bytes, size_t length)
{
	if (args->structureOutputDescriptor) {
		IOMemoryDescriptor *out = args->structureOutputDescriptor;
		if (out->getLength() < length) return kIOReturnNoSpace;
		IOReturn ret = out->prepare();
		if (ret == kIOReturnSuccess) {
			if (out->writeBytes(0, bytes, length) != length) ret = kIOReturnVMError;
			IOReturn completed = out->complete();
			if (ret == kIOReturnSuccess) ret = completed;
			if (ret == kIOReturnSuccess) args->structureOutputDescriptorSize = (uint32_t)length;
		}
		return ret;
	}
	if (!args->structureOutput || args->structureOutputSize < length)
		return kIOReturnNoSpace;
	memcpy(args->structureOutput, bytes, length);
	args->structureOutputSize = (uint32_t)length;
	return kIOReturnSuccess;
}

static IOReturn
kbCopyin(uint64_t addr, uint64_t len, uint8_t *buf, size_t cap, size_t *outLen)
{
	if (len > cap) return kIOReturnBadArgument;
	if (len && (!addr || copyin((user_addr_t)addr, buf, (size_t)len) != 0)) return kIOReturnBadArgument;
	*outLen = (size_t)len;
	return kIOReturnSuccess;
}

/* Called with gKBLock held. KB_PASS: let the volatile keybag below answer. */
IOReturn
AppleKeyStoreUserClient::passcodeMethod(uint32_t selector, IOExternalMethodArguments *args)
{
	static uint8_t req[1024], neu[KB_PC_MAX];
	uint64_t *out = args->scalarOutput;
	const uint64_t *in = args->scalarInput;
	size_t ol = 0, nl = 0;
	uint8_t der[192];
	IOReturn r;

	if (selector == kAKSUnwrapKey) {
		const uint8_t *blob = (const uint8_t *)args->structureInput;
		size_t length = args->structureInputSize;
		uint8_t key[64];
		if (!blob || length <= 8 || length > 8 + sizeof(key)) return KB_PASS;
		if (blob[0] == 'P') {
			kbLoad(kb.on);
			if (kb.state != KB_LOADED) return kIOReturnNotReady;
			r = kbUnwrap(blob, length - 8, key);
			if (r == kIOReturnSuccess) r = answer(args, key, length - 8);
			bzero(key, sizeof(key));
			return r;
		}
		if (kb.on && kb.state == KB_LOADED && memcmp(blob, kWrapMark, sizeof(kWrapMark)) == 0 &&
		    !kb.have[kbTier(blob[4])])
			return kIOReturnNotPermitted;   /* old blobs follow the same lock rules */
		return KB_PASS;
	}
	if (!kb.on) return KB_PASS;
	kbLoad(1);
	if (kb.state != KB_LOADED) {
		return selector == kAKSChangeSecret || selector == kAKSVerifyPassword ? kIOReturnNotReady : KB_PASS;
	}
	switch (selector) {
	case kAKSGetLockState:
		if (args->scalarOutputCount < 1) return kIOReturnBadArgument;
		out[0] = (uint64_t)((kb.rec.has && kb.locked ? 1 : 0) | (kb.rec.has ? 0 : 2) | (kb.once ? 4 : 0));
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;
	case kAKSGetDeviceState:
	case kAKSGetExtendedState: {
		uint64_t ss = (kb.rec.has && kb.locked ? 1 : 0) | (kb.rec.has ? 0 : 2) | (kb.once ? 4 : 0);
		uint64_t sls = !kb.rec.has ? kAKSLockStateDisabled : kb.locked ? 1 : 0;
		return answer(args, der, deviceState(der, ss, sls, kbWait(), kb.rec.failed));
	}
	case kAKSLockDevice:
	case kAKSLockDeviceNow:
	case kAKSLockBag:
		kbLock();
		return kIOReturnSuccess;
	case kAKSUnlockDevice:
	case kAKSUnlockBag:
		if (args->scalarInputCount >= 3) {
			r = kbCopyin(in[1], in[2], req, KB_PC_MAX, &ol);
		} else if (args->structureInput && args->structureInputSize <= KB_PC_MAX) {
			ol = args->structureInputSize;
			memcpy(req, args->structureInput, ol);
			r = kIOReturnSuccess;
		} else {
			r = kIOReturnBadArgument;
		}
		if (r == kIOReturnSuccess) r = kbUnlock(req, ol);
		bzero(req, sizeof(req));
		return r;
	case kAKSChangeSecret:
		if (args->scalarInputCount < 7) return kIOReturnBadArgument;
		r = kbCopyin(in[3], in[4], req, KB_PC_MAX, &ol);
		if (r == kIOReturnSuccess) r = kbCopyin(in[5], in[6], neu, KB_PC_MAX, &nl);
		if (r == kIOReturnSuccess) r = kbChange(req, ol, neu, nl);
		bzero(req, sizeof(req));
		bzero(neu, sizeof(neu));
		if (r == kIOReturnSuccess && args->scalarOutputCount >= 1) {
			out[0] = 0;
			args->scalarOutputCount = 1;
		}
		return r;
	case kAKSVerifyPassword:
		if (args->scalarInputCount < 4) return kIOReturnBadArgument;
		r = kbCopyin(in[2], in[3], req, sizeof(req), &ol);
		if (r == kIOReturnSuccess) r = kbVerifyDer(req, ol);
		bzero(req, sizeof(req));
		return r;
	case kAKSChangeSecretEpilog:
		return kIOReturnSuccess;
	case kAKSWrapKey: {
		uint8_t wrapped[8 + 64];
		size_t length = args->structureInputSize;
		if (!args->structureInput || length == 0 || length > 64 || args->scalarInputCount < 2)
			return kIOReturnBadArgument;
		r = kbWrap((uint32_t)in[1], (const uint8_t *)args->structureInput, length, wrapped);
		if (r == kIOReturnSuccess) r = answer(args, wrapped, 8 + length);
		bzero(wrapped, sizeof(wrapped));
		if (r == kIOReturnSuccess && args->scalarOutputCount >= 1) {
			out[0] = in[1];
			args->scalarOutputCount = 1;
		}
		return r;
	}
	default:
		return KB_PASS;
	}
}

IOReturn
AppleKeyStoreUserClient::externalMethod(uint32_t selector,
    IOExternalMethodArguments *args, __unused IOExternalMethodDispatch *dispatch,
    __unused OSObject *target, __unused void *reference)
{
	static const uint8_t bagUUID[16] = {
		'P','o','n','g','V','o','l','a','t','i','l','e',0,0,0,1
	};
	uint8_t der[128];
	uint64_t *out = args->scalarOutput;

	if (gKBLock && (kb.on || selector == kAKSUnwrapKey)) {
		IOLockLock(gKBLock);
		IOReturn ret = passcodeMethod(selector, args);
		if (kb.on && selector != kAKSGetLockState && selector != kAKSGetDeviceState &&
		    selector != kAKSGetExtendedState && selector != kAKSWrapKey && selector != kAKSUnwrapKey &&
		    selector != kAKSGetConfiguration && selector != kAKSGetBagUUID && selector != kAKSGeneration &&
		    selector != kAKSGetSystem && selector != kAKSOpenCheck && selector != kAKSAssertHold &&
		    selector != kAKSAssertDrop && selector != kAKSAssertPromote && selector != kAKSAssertConsume) {
			unsigned slot = gKBRingN++ % 8;
			gKBRing[slot].sel = (uint8_t)selector;
			gKBRing[slot].ret = ret == KB_PASS ? 0 : ret;
			proc_selfname(gKBRing[slot].who, sizeof(gKBRing[slot].who));
		}
		IOLockUnlock(gKBLock);
		if (ret != KB_PASS) return ret;
	}
	switch (selector) {
	case kAKSOpenCheck:
	case kAKSLockDevice:
	case kAKSLockDeviceNow:
	case kAKSUnlockDevice:
	case kAKSUnlockBag:
	case kAKSAssertHold:
	case kAKSAssertDrop:
	case kAKSAssertPromote:
	case kAKSAssertConsume:
	case kAKSPrewarm:
		return kIOReturnSuccess;
	case kAKSGetLockState:
		if (args->scalarOutputCount < 1) return kIOReturnBadArgument;
		out[0] = kAKSStateFlags;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;
	case kAKSGetSystem:
	case kAKSGeneration:
		if (args->scalarOutputCount >= 1) {
			out[0] = 0;
			args->scalarOutputCount = 1;
		}
		return kIOReturnSuccess;
	case kAKSGetDeviceState:
	case kAKSGetExtendedState:
		return answer(args, der, deviceState(der, kAKSStateFlags, kAKSLockStateDisabled, 0, 0));
	case kAKSGetConfiguration:
		return answer(args, der, configuration(der));
	case kAKSGetBagUUID:
		return answer(args, bagUUID, sizeof(bagUUID));
	case kAKSNotifyStateSet:
		__atomic_store_n(&gAKSNotifyState, true, __ATOMIC_RELEASE);
		return kIOReturnSuccess;
	case kAKSNotifyStateIsSet:
		if (args->scalarOutputCount < 1) return kIOReturnBadArgument;
		out[0] = __atomic_load_n(&gAKSNotifyState, __ATOMIC_ACQUIRE);
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;
	case kAKSWrapKey: {
		uint8_t wrapped[8 + 64];
		size_t length = args->structureInputSize;
		if (!args->structureInput || length == 0 || length > 64 || args->scalarInputCount < 2)
			return kIOReturnBadArgument;
		memcpy(wrapped, kWrapMark, sizeof(kWrapMark));
		wrapped[4] = (uint8_t)args->scalarInput[1];
		wrapped[5] = wrapped[6] = wrapped[7] = 0;
		memcpy(wrapped + 8, args->structureInput, length);
		wrapMix(wrapped + 8, length);
		IOReturn ret = answer(args, wrapped, 8 + length);
		if (ret == kIOReturnSuccess && args->scalarOutputCount >= 1) {
			out[0] = args->scalarInput[1];
			args->scalarOutputCount = 1;
		}
		return ret;
	}
	case kAKSUnwrapKey: {
		uint8_t key[64];
		const uint8_t *wrapped = (const uint8_t *)args->structureInput;
		size_t length = args->structureInputSize;
		if (!wrapped || length <= 8 || length > 8 + sizeof(key) ||
		    memcmp(wrapped, kWrapMark, sizeof(kWrapMark)) != 0)
			return kIOReturnBadArgument;
		memcpy(key, wrapped + 8, length - 8);
		wrapMix(key, length - 8);
		return answer(args, key, length - 8);
	}
	default:
		break;
	}
	if (selector < 256 && !(gAKSLogged[selector / 64] & (1ULL << (selector % 64)))) {
		char procname[32] = "?";
		gAKSLogged[selector / 64] |= 1ULL << (selector % 64);
		proc_selfname(procname, sizeof(procname));
		IOLog("MiniAppleKeyStore: %s[%d] selector 0x%x unsupported\n",
		    procname, proc_selfpid(), selector);
	}
	return kIOReturnUnsupported;
}

/* USB `keybag`, `keybag reset`, `keybag reset erase` (bsd/dev/pong_usb_ctl.c). Never shows keys or passcodes. */
extern "C" int pong_keybag_usb(char *reply, size_t cap, const char *cmd);
int
pong_keybag_usb(char *reply, size_t cap, const char *cmd)
{
	static const char *states[] = { "unknown", "loaded", "damaged" };
	int rc = 0, n;
	bool reset = strncmp(cmd, "keybag reset", 12) == 0;

	if (!gKBLock) return snprintf(reply, cap, "keybag: AppleKeyStore not started (pong_software_keybag)\n");
	IOLockLock(gKBLock);
	if (reset) {
		kb.lastTry = 0;
		kbLoad(1);
		rc = kbReset(strcmp(cmd, "keybag reset erase") == 0);
	}
	n = snprintf(reply, cap, "keybag:%s%s on=%d file=%s has=%u locked=%d once=%d keys=%d%d%d failed=%u wait=%llus "
	    "iters=%u kdf=%ums gen=%llu slot=%d save_e=%d changed=%llu |",
	    reset ? " reset=" : "", reset ? (rc == 0 ? "ok" : rc == -1 ? "need-erase" : rc == -2 ? "no-data" : "write-failed") : "",
	    kb.on, states[kb.state], kb.rec.has, kb.locked, kb.once, kb.have[KB_A], kb.have[KB_C], kb.have[KB_D],
	    kb.rec.failed, (unsigned long long)(kb.state == KB_LOADED ? kbWait() : 0), kb.rec.iters, kb.kdfMs,
	    (unsigned long long)kb.rec.gen, kb.slot, kb.lastErr, (unsigned long long)kb.rec.changed_at);
	for (unsigned i = 0; i < 8 && i < gKBRingN && n > 0 && (size_t)n < cap; i++) {
		unsigned slot = (gKBRingN - 1 - i) % 8;
		n += snprintf(reply + n, cap - (size_t)n, " %x:%s:%x", gKBRing[slot].sel, gKBRing[slot].who,
		    (unsigned)gKBRing[slot].ret);
	}
	IOLockUnlock(gKBLock);
	if (n > 0 && (size_t)n < cap - 1) {
		reply[n++] = '\n';
		reply[n] = '\0';
	}
	return rc;
}

void
MiniAppleKeyStoreStart(void)
{
	IOService *resources = IOService::getResourceService();
	AppleKeyStore *store = OSTypeAlloc(AppleKeyStore);
	uint32_t passcode = 0;

	(void)PE_parse_boot_argn("pong_keybag_passcode", &passcode, sizeof(passcode));
	kb.on = passcode != 0;
	gKBLock = IOLockAlloc();
	if (!resources || !store || !store->init() || !store->attach(resources)) {
		OSSafeReleaseNULL(store);
		IOLog("MiniAppleKeyStore: software service creation failed\n");
		return;
	}
	if (!store->start(resources)) store->detach(resources);
	store->release();
}
#endif
