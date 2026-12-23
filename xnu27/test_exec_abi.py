#!/usr/bin/env python3
"""Run what exec and posix_spawn() do differently for the 27 user space on a PC, for 18.7.10 and 27.3.1 requests.

  test_exec_abi.py --xnu <patched XNU tree> [--cc cc]

Compiles the real text around stubs: struct _posix_spawnattr and the 27 block of bsd/sys/spawn_internal.h; from
bsd/kern/kern_exec.c the size selection, the log helpers and how launchd decides which user space this is; the grading
of bsd/dev/arm/kern_machdep.c; the answer of shared_region_check_np() in bsd/vm/vm_unix.c; the sysctls
and the sandbox requests of bsd/kern/kern_minimac.c. copyin() only reads what the caller owns. The expected places
of the attributes are the table below, written down from the user space of each release and not from the structures under
test. No kernel is started.
"""
import argparse
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

HARNESS = r"""
#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#undef __offsetof
#define __offsetof offsetof
#define NBINPREFS 4
typedef uint32_t darwin_sigset_t; typedef int darwin_pid_t; typedef int cpu_type_t, cpu_subtype_t, task_role_t;
#define sigset_t darwin_sigset_t
#define pid_t darwin_pid_t
@OPTIONS@
typedef void *_posix_spawn_port_actions_t, *_posix_spawn_mac_policy_extensions_t;
@STRUCT@
@BLOCK@
#define ENOENT 2
#define ENOMEM 12
#define EFAULT 14
#define EINVAL 22
#ifndef ENOTSUP
#define ENOTSUP 45
#endif
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define relaxed __ATOMIC_RELAXED
#define os_atomic_load(p, m) __atomic_load_n(p, m)
#define os_atomic_or_orig(p, v, m) __atomic_fetch_or(p, v, m)
typedef uint64_t user_addr_t;
static const uint8_t *user; static size_t user_size, most_read; static int log_lines;
static int copyin(user_addr_t at, void *to, size_t n)
{
	if (at != 0x1000 || n > user_size) return EFAULT;
	if (n > most_read) most_read = n;
	memcpy(to, user, n); return 0;
}
struct proc { char p_comm[17]; };
static int proc_getpid(struct proc *p) { (void)p; return 7; }
#define printf(...) (log_lines++, snprintf(line, sizeof(line), __VA_ARGS__))
static char line[256];
@STATE@

/* what posix_spawn() does with the attributes; returns the error, the result in *out */
static int spawn(int is_64, uint64_t attr_size, struct _posix_spawnattr *out)
{
	struct { uint64_t attr_size, attrp; } px_args = { attr_size, 0x1000 };
	struct _posix_spawnattr px_sa = {0};
	size_t px_sa_offset = offsetof(struct _posix_spawnattr, psa_ports);
	struct proc proc = { "test" }, *p = &proc;
	int error = 0;
	most_read = 0;
@SELECT@
bad:
	*out = px_sa;
	return error;
}
#undef printf

/* ---- which user space: process 1 loads a program, others are started, a program is graded */
#define CPU_ARCH_ABI64 0x01000000
#define CPU_TYPE_ARM64 (12 | CPU_ARCH_ABI64)
#define CPU_SUBTYPE_ARM64_ALL 0
#define CPU_SUBTYPE_ARM64_V8 1
#define CPU_SUBTYPE_ARM64E 2
#define CPU_SUBTYPE_MASK 0xff000000
#undef __unused
#define __unused __attribute__((unused))
#define __arm64__ 1
static int cpu_subtype(void) { return CPU_SUBTYPE_ARM64_V8; }
static int cpu_subtype32(void) { return 0; }
static int grade_arm64e_binary(int features) { (void)features; return 12; }
@GRADE@
#undef __arm64__
static int pivots;
static void vm_shared_region_pivot(void) { pivots++; }
static int task_pid(int task) { return task; }
static void loaded(int task, uint32_t subtype)
{
	struct { int ip_origcpusubtype; } params = { (int)subtype }, *imgp = &params;
@LOADED@
}
static int only_pid;
#define proc_getpid(p) ((void)(p), only_pid)
static void started(int pid) { void *p = NULL; only_pid = pid; @STARTED@ }
#undef proc_getpid
static int grade(uint32_t subtype) { return ml_grade_binary(CPU_TYPE_ARM64, (int)subtype, 0, false); }

/* ---- shared_region_check_np() */
@REGION@
#define SHARED_REGION_TRACE_ERROR(a)
static uint64_t written; static int writes, copyout_error, task_is_64;
static int copyout(const void *from, user_addr_t at, size_t n)
{
	if (copyout_error) return copyout_error;
	if (at != 0x2000 || n != 8) abort();
	memcpy(&written, from, n); writes++; return 0;
}
static int task_get_64bit_addr(int task) { (void)task; return task_is_64; }
static int region_answer(int error)
{
	struct { user_addr_t start_address; } args = { 0x2000 }, *uap = &args;
	uint64_t start_address = 0x180000000ULL;
	int task = 0;
	written = 0xdeadbeefdeadbeefULL; writes = 0;
@ANSWER@
	return error;
}

/* ---- the sysctls */
#define NSEC_PER_USEC 1000ULL
#define USEC_PER_SEC 1000000ULL
#undef USER_ADDR_NULL
#define USER_ADDR_NULL 0
struct sysctl_oid;
struct sysctl_req { size_t oldlen; user_addr_t newptr; uint8_t out[64]; size_t len; int taken; };
static int SYSCTL_OUT(struct sysctl_req *req, const void *p, size_t n)
{ memcpy(req->out + req->len, p, n); req->len += n; return 0; }
static int SYSCTL_IN(struct sysctl_req *req, void *p, size_t n) { memset(p, 0xff, n); req->taken += n; return 0; }
static void read_random(void *p, size_t n) { static uint8_t next = 0x10; memset(p, next += 2, n); }
static bool developer_mode_state(void) { return true; }
typedef uint64_t clock_sec_t; typedef uint32_t clock_usec_t;
/* 1000 ticks a second for the reader; every reading is later than the last, asleep for 50000 ticks */
static uint64_t ticks = 5000;
static void clock_get_calendar_absolute_and_microtime(clock_sec_t *s, clock_usec_t *us, uint64_t *abstime)
{ ticks += 7; *abstime = ticks; *s = 1800000000 + ticks / 1000; *us = ticks % 1000 * 1000; }
static uint64_t absolutetime_to_continuoustime(uint64_t t) { return t + 50000; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t * 1000000; }
@SYSCTL@
static struct sysctl_req ask(int value, size_t oldlen, user_addr_t newptr, int *error)
{
	struct sysctl_req req = { .oldlen = oldlen, .newptr = newptr };
	*error = minimac_value_27(NULL, NULL, value, &req);
	return req;
}

#define SANDBOX_SYSCALL_CONTAINER_PATH 4
static int minisandbox_container_path(user_addr_t arg) { return (int)arg; }
#define printf(...) (log_lines++, snprintf(line, sizeof(line), __VA_ARGS__))
@SANDBOX@
#undef printf
#define ROUNDS 20000
static uint64_t raced[ROUNDS]; static int winners; static int line_up[ROUNDS];
static void *race(void *arg)
{
	(void)arg;
	for (int i = 0; i < ROUNDS; i++) {
		/* all four at once; Darwin has no pthread_barrier */
		__atomic_fetch_add(&line_up[i], 1, __ATOMIC_ACQ_REL);
		while (__atomic_load_n(&line_up[i], __ATOMIC_ACQUIRE) != 4) sched_yield();
		if (exec_first_time(&raced[i], i)) __atomic_fetch_add(&winners, 1, __ATOMIC_RELAXED);
	}
	return NULL;
}

struct field { const char *name; unsigned from, to, size; };
/* 27.3.1 place, 18.7 place, bytes */
static const struct field fields[] = {
	{"flags", 0x00, 0x00, 2}, {"sigdefault", 0x04, 0x04, 4}, {"sigmask", 0x08, 0x08, 4}, {"pgroup", 0x0c, 0x0c, 4},
	{"binprefs", 0x10, 0x10, 16}, {"pcontrol", 0x20, 0x20, 4}, {"apptype", 0x24, 0x24, 4},
	{"cpumonitor_percent", 0x28, 0x28, 8}, {"cpumonitor_interval", 0x30, 0x30, 8}, {"reserved", 0x38, 0x38, 8},
	{"jetsam_flags", 0x40, 0x40, 2}, {"priority", 0x44, 0x44, 4}, {"memlimit_active", 0x48, 0x48, 4},
	{"memlimit_inactive", 0x4c, 0x4c, 4}, {"qos_clamp", 0x50, 0x50, 8}, {"darwin_role", 0x58, 0x58, 4},
	{"thread_limit", 0x5c, 0x5c, 4}, {"max_addr", 0x60, 0x60, 8}, {"no_smt", 0x68, 0x68, 1}, {"4k", 0x69, 0x69, 1},
	{"tecs", 0x6a, 0x6a, 1}, {"platform", 0x6c, 0x6c, 4}, {"subcpuprefs", 0x70, 0x70, 16}, {"options", 0x80, 0x80, 4},
	{"port_soft_limit", 0x84, 0x84, 4}, {"port_hard_limit", 0x88, 0x88, 4}, {"filedesc_soft_limit", 0x8c, 0x8c, 4},
	{"filedesc_hard_limit", 0x90, 0x90, 4}, {"crash_behavior", 0x94, 0x94, 4}, {"dataless_iopolicy", 0x98, 0x98, 4},
	{"crash_behavior_deadline", 0xa0, 0xa0, 8}, {"launch_type", 0xa8, 0xa8, 1}, {"sec_flags", 0xac, 0xaa, 2},
	{"crash_count", 0xb4, 0xac, 4}, {"throttle_timeout", 0xb8, 0xb0, 4}, {"kqworkloop_soft_limit", 0xbc, 0xb4, 4},
	{"kqworkloop_hard_limit", 0xc0, 0xb8, 4}, {"conclave_mem_limit", 0xc4, 0xbc, 4},
};
#define FIELDS (sizeof(fields) / sizeof(fields[0]))
#define CHECK(c, ...) do { checks++; if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); puts(""); failed++; } } while (0)

int main(void)
{
	uint8_t in[0x100]; struct _posix_spawnattr sa; const uint8_t *out = (const uint8_t *)&sa;
	static const uint8_t zero[0x100]; int checks = 0, failed = 0;
	(void)exec_port_actions_seen;
	user = in;

	/* 18.7: the bytes before the pointers arrive as they are, whatever they are */
	user_size = 0xf8;
	for (unsigned fill = 0; fill < 4; fill++) {
		for (unsigned i = 0; i < sizeof(in); i++) in[i] = fill == 0 ? (uint8_t)(i + 1) : fill == 1 ? 0xff : fill == 2 ? 0 : (uint8_t)(i * 37 + 11);
		CHECK(spawn(1, 0xf8, &sa) == 0, "0xf8 refused");
		CHECK(memcmp(out, in, 0xc0) == 0, "0xf8 changed");
		CHECK(memcmp(out + 0xc0, zero, 0x38) == 0, "0xf8 user pointers kept");
		CHECK(most_read == 0xc0, "0xf8 read %zu bytes", most_read);
	}
	CHECK(log_lines == 0, "0xf8 logged");

	/* 27: one field at a time, nothing else moves; the gaps hold garbage all the time */
	user_size = 0xc8;
	for (unsigned f = 0; f < FIELDS; f++) {
		uint8_t want[0xf8] = {0};
		memset(in, 0, sizeof(in));
		memset(in + 0xa9, 0xa5, 3); memset(in + 0xb1, 0x5a, 3); memset(in + 0xc8, 0xee, 0x38);
		for (unsigned i = 0; i < fields[f].size; i++) want[fields[f].to + i] = in[fields[f].from + i] = (uint8_t)(0x81 + f + 3 * i);
		CHECK(spawn(1, 0x100, &sa) == 0, "%s refused", fields[f].name);
		for (unsigned i = 0; i < 0xf8; i++) CHECK(out[i] == want[i], "%s: byte 0x%x is 0x%x, not 0x%x", fields[f].name, i, out[i], want[i]);
		CHECK(most_read == 0xc8, "0x100 read %zu bytes", most_read);
	}
	/* and all together, with no option the kernel does not know */
	exec_attr_extras_seen = 0; log_lines = 0;
	for (unsigned fill = 0; fill < 3; fill++) {
		for (unsigned i = 0; i < sizeof(in); i++) in[i] = fill == 0 ? (uint8_t)(i + 1) : fill == 1 ? 0xff : (uint8_t)(i * 37 + 11);
		in[0x80] &= 0xf; in[0x81] = in[0x82] = in[0x83] = in[0xae] = in[0xaf] = in[0xb0] = 0;
		CHECK(spawn(1, 0x100, &sa) == 0, "0x100 refused");
		for (unsigned f = 0; f < FIELDS; f++) CHECK(memcmp(out + fields[f].to, in + fields[f].from, fields[f].size) == 0, "%s", fields[f].name);
		CHECK(memcmp(out + 0xc0, zero, 0x38) == 0, "0x100 user pointers kept");
	}
	CHECK(log_lines == 0, "garbage in the gaps was logged: %s", line);
	/* the reader by member name, so that the names mean what the table says */
	CHECK(sa.psa_sec_flags == (uint16_t)(in[0xac] | in[0xad] << 8), "psa_sec_flags");
	CHECK(memcmp(&sa.psa_conclave_mem_limit, in + 0xc4, 4) == 0, "psa_conclave_mem_limit");
	CHECK(memcmp(&sa.psa_launch_type, in + 0xa8, 1) == 0, "psa_launch_type");

	/* 27: what has no place in the kernel structure is dropped, and said once */
	memset(in, 0, sizeof(in)); in[0xac] = 1; in[0xae] = 1;
	CHECK(spawn(1, 0x100, &sa) == 0 && sa.psa_sec_flags == 1 && log_lines == 1, "high security flags");
	CHECK(spawn(1, 0x100, &sa) == 0 && log_lines == 1, "high security flags said twice");
	in[0xae] = 0; in[0xb0] = 1;
	CHECK(spawn(1, 0x100, &sa) == 0 && log_lines == 2, "sanitizers");
	/* every unknown bit by itself, once; the known ones never */
	exec_attr_extras_seen = 0; log_lines = 0; memset(in, 0, sizeof(in));
	for (unsigned round = 0; round < 2; round++) {
		for (unsigned bit = 0; bit < 64; bit++) {
			uint32_t options = bit < 32 ? 1u << bit : 0, flags = bit < 32 ? 0 : 1u << (bit - 32);
			bool known = bit < 4 || (bit >= 32 && bit < 48);
			int lines = log_lines;
			memcpy(in + 0x80, &options, 4); memcpy(in + 0xac, &flags, 4);
			CHECK(spawn(1, 0x100, &sa) == 0 && log_lines == lines + (round == 0 && !known), "bit %u, round %u: %d lines",
			    bit, round, log_lines - lines);
			CHECK(memcmp(out + 0x80, &options, 4) == 0, "options 0x%x changed", options);
		}
	}
	/* 18.7 may say what it likes there */
	memset(in, 0xff, sizeof(in)); exec_attr_extras_seen = 0; log_lines = 0; user_size = 0xf8;
	CHECK(spawn(1, 0xf8, &sa) == 0 && log_lines == 0 && exec_attr_extras_seen == 0, "0xf8 took the 27 path");

	/* every other size is refused, untouched, and said once */
	user_size = sizeof(in); memset(in, 0xff, sizeof(in));
	for (unsigned size = 1; size < 0x400; size++) {
		if (size == 0xf8 || size == 0x100) continue;
		CHECK(spawn(1, size, &sa) == EINVAL, "size 0x%x", size);
		CHECK(memcmp(out, zero, sizeof(sa)) == 0 && most_read == 0, "size 0x%x was read", size);
	}
	static const uint64_t huge[] = { 1ULL << 32, (1ULL << 32) + 0xf8, (1ULL << 32) + 0x100, 1ULL << 63, ~0ULL, ~0ULL - 7 };
	for (unsigned i = 0; i < sizeof(huge) / sizeof(huge[0]); i++) {
		CHECK(spawn(1, huge[i], &sa) == EINVAL && most_read == 0, "size 0x%llx", (unsigned long long)huge[i]);
	}
	CHECK(spawn(1, 0, &sa) == EINVAL, "size 0 is for the caller of this code to skip");
	int before = log_lines; exec_attr_sizes_seen = 0;
	spawn(1, 0x110, &sa); spawn(1, 0x110, &sa); spawn(1, 0x108, &sa);
	CHECK(log_lines == before + 2, "refused sizes: %d lines", log_lines - before);

	/* 32-bit callers: any size, as before */
	CHECK(spawn(0, 0xdc, &sa) == 0 && memcmp(out, in, 0xc0) == 0 && most_read == 0xc0, "32-bit");
	CHECK(spawn(0, 0x100, &sa) == 0 && memcmp(out, in, 0xc0) == 0 && most_read == 0xc0, "32-bit, 0x100");

	/* unreadable memory: refused, and nothing of it is kept */
	for (user_size = 0; user_size < 0xc8; user_size++) {
		CHECK(spawn(1, 0x100, &sa) == EFAULT && memcmp(out, zero, sizeof(sa)) == 0, "short 0x100: 0x%zx", user_size);
		if (user_size < 0xc0) CHECK(spawn(1, 0xf8, &sa) == EFAULT && memcmp(out, zero, sizeof(sa)) == 0, "short 0xf8: 0x%zx", user_size);
	}

	/* many processes at once: one line for each value */
	pthread_t threads[4];
	for (unsigned i = 0; i < 4; i++) if (pthread_create(&threads[i], NULL, race, NULL)) abort();
	for (unsigned i = 0; i < 4; i++) pthread_join(threads[i], NULL);
	CHECK(winners == ROUNDS, "%d lines for %d values", winners, ROUNDS);

	/* before launchd: the kernel's own clock_initialize_calendar() must not find the clock */
	int error;
	for (int value = VALUE_DEVELOPER_MODE; value <= VALUE_CLOCK_OFFSET; value++) {
		CHECK(ask(value, 16, 0, &error).len == 0 && error == ENOENT, "value %d before launchd", value);
	}

	/* 18.7: static arm64 init, arm64 launchd, the rest. An arm64e program is as unacceptable as ever */
	loaded(1, CPU_SUBTYPE_ARM64_ALL); started(1); loaded(1, CPU_SUBTYPE_ARM64_ALL);
	CHECK(!pong_user_is_27() && pivots == 0, "18.7 launchd");
	started(2);
	CHECK(grade(CPU_SUBTYPE_ARM64E) == 0 && grade(CPU_SUBTYPE_ARM64_ALL) == 9 && grade(CPU_SUBTYPE_ARM64_V8) == 10, "18.7 grades");
	loaded(2, CPU_SUBTYPE_ARM64E); loaded(300, 0x80000002);
	CHECK(!pong_user_is_27() && pivots == 0 && grade(CPU_SUBTYPE_ARM64E) == 0, "another process decided");
	started(1); loaded(1, CPU_SUBTYPE_ARM64_ALL);   /* launchd execs itself */
	CHECK(!pong_user_is_27() && pivots == 0 && grade(CPU_SUBTYPE_ARM64E) == 0, "18.7 launchd again");
	for (int value = VALUE_DEVELOPER_MODE; value <= VALUE_CLOCK_OFFSET; value++) {
		CHECK(ask(value, 16, 0, &error).len == 0 && error == ENOENT, "value %d in 18.7", value);
	}
	task_is_64 = 1;
	CHECK(region_answer(ENOMEM) == ENOMEM && writes == 0, "18.7 ENOMEM wrote something");
	CHECK(region_answer(0) == 0 && writes == 1 && written == 0x180000000ULL, "18.7 region");

	/* 27: the same init, then an arm64e launchd: accepted, and the region the init left is not found again */
	pong_launchd_is_arm64e = pong_others_started = false;
	loaded(1, CPU_SUBTYPE_ARM64_ALL); started(1);
	CHECK(grade(CPU_SUBTYPE_ARM64E) == 8, "the init cannot exec the 27 launchd");
	loaded(1, 0x80000002);  /* with the versioned pointer authentication ABI bit */
	CHECK(pong_user_is_27() && pivots == 1, "27 launchd: %d pivots", pivots);
	started(2);
	CHECK(grade(CPU_SUBTYPE_ARM64E) == 8 && grade(CPU_SUBTYPE_ARM64_ALL) == 9, "27 grades");
	loaded(2, CPU_SUBTYPE_ARM64_ALL); loaded(1, 0x80000002);
	CHECK(pong_user_is_27() && pivots == 1, "27 launchd again: %d pivots", pivots);

	/* dyld 27: base = value >> 17, size = (value & 0x1ffff) << 30 */
	CHECK(region_answer(ENOMEM) == ENOMEM && writes == 1, "27 ENOMEM without a layout");
	CHECK(written >> 17 == 0x180000000ULL && (written & 0x1ffff) << 30 == 0x200000000ULL, "layout 0x%llx", (unsigned long long)written);
	CHECK(region_answer(0) == 0 && writes == 1 && written == 0x180000000ULL, "27 region");
	CHECK(region_answer(EINVAL) == EINVAL && writes == 0, "27 EINVAL wrote something");
	copyout_error = EFAULT;
	CHECK(region_answer(ENOMEM) == ENOMEM && region_answer(0) == EFAULT, "bad pointer");
	copyout_error = 0; task_is_64 = 0;
	CHECK(region_answer(ENOMEM) == ENOMEM && writes == 0, "8 bytes for a 32-bit caller");

	/* 27 sysctls */
	struct sysctl_req req; uint64_t pair[2]; int64_t offset; int one;
	for (int value = VALUE_DEVELOPER_MODE; value <= VALUE_DEVELOPER_MODE_RESOLVED; value++) {
		req = ask(value, 8, 0, &error); memcpy(&one, req.out, 4);
		CHECK(error == 0 && req.len == 4 && one == 1, "developer mode");
	}
	req = ask(VALUE_RESTRICTED_EXECUTION_MODE, 4, 0, &error); memcpy(&one, req.out, 4);
	CHECK(error == 0 && req.len == 4 && one == 0, "restricted execution mode %d", one);
	req = ask(VALUE_SANDBOX_SENTINEL, 0, 0, &error);
	CHECK(error == 0 && req.len == 13 && strlen((char *)req.out) == 12 && !strncmp((char *)req.out, ".sb-", 4), "sentinel %s", req.out);
	struct sysctl_req again = ask(VALUE_SANDBOX_SENTINEL, 64, 0, &error);
	CHECK(memcmp(req.out, again.out, 13) == 0, "the sentinel changed");
	CHECK(ask(VALUE_CLOCK_USECS, 8, 0, &error).len == 8 && error == 0, "clock, 8 bytes");
	CHECK(ask(VALUE_CLOCK_USECS, 0, 0, &error).len == 8 && error == 0, "clock, size only");
	req = ask(VALUE_CLOCK_USECS, 16, 0, &error); memcpy(pair, req.out, 16);
	CHECK(req.len == 16 && pair[0] == (pair[1] + 50000) * 1000, "the two clocks were read apart: %llu %llu",
	    (unsigned long long)pair[0], (unsigned long long)pair[1]);
	req = ask(VALUE_CLOCK_OFFSET, 8, 0x3000, &error); memcpy(&offset, req.out, 8);
	CHECK(error == 0 && req.len == 8 && req.taken == 8 && offset == 1800000000000000LL - 50000000, "offset %lld", (long long)offset);
	CHECK(ask(VALUE_CLOCK_OFFSET, 8, 0, &error).taken == 0 && error == 0, "offset, read only");

	/* sandbox requests: what 18.7 asks for keeps its answer, two of 27 are refused, each is said once */
	log_lines = 0;
	for (int round = 0; round < 2; round++) {
		for (int call = 0; call < 511; call++) {
			struct proc p = { "test" };
			int want = call == 4 ? 77 : call == 87 ? ENOENT : call == 89 ? ENOTSUP : 0;
			CHECK(minisandbox_policy_syscall(&p, call, 77) == want, "sandbox request %d", call);
			CHECK(round || strstr(line, call == 4 ? "answered" : want ? "refused" : "allowed"), "said of %d: %s", call, line);
		}
	}
	CHECK(log_lines == 511, "%d lines for 511 sandbox requests", log_lines);

	printf("%d checks, %d failed, %zu fields\n", checks, failed, FIELDS);
	return failed != 0;
}
"""


def between(text, first, last, name):
    if text.count(first) != 1:
        raise SystemExit(f'{name}: {text.count(first)} times {first!r}')
    start = text.index(first)
    return text[start:text.index(last, start) + len(last)]


def lines(text, pattern, name):
    found = re.findall(pattern, text, re.M)
    if not found:
        raise SystemExit(f'{name}: no {pattern!r}')
    return '\n'.join(found)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--xnu', type=Path, required=True)
    parser.add_argument('--cc', default=shutil.which('cc') or shutil.which('clang') or shutil.which('gcc'))
    args = parser.parse_args()
    header = (args.xnu / 'bsd/sys/spawn_internal.h').read_text(encoding='utf-8')
    source = (args.xnu / 'bsd/kern/kern_exec.c').read_text(encoding='utf-8')
    machdep = (args.xnu / 'bsd/dev/arm/kern_machdep.c').read_text(encoding='utf-8')
    region = (args.xnu / 'bsd/vm/vm_unix.c').read_text(encoding='utf-8')
    values = (args.xnu / 'bsd/kern/kern_minimac.c').read_text(encoding='utf-8')
    addresses = (args.xnu / 'osfmk/mach/shared_region.h').read_text(encoding='utf-8')
    select = between(source, '\t\t\tif (is_64 && px_args.attr_size == POSIX_SPAWNATTR_SIZE_27) {',
                     '\n\n\t\t\timgp->ip_px_sa = &px_sa;', 'kern_exec.c')
    text = (HARNESS
            .replace('@STRUCT@', between(header, 'typedef struct _posix_spawnattr {', '} *_posix_spawnattr_t;', 'spawn_internal.h'))
            .replace('@BLOCK@', between(header, '/* spawnattr 27 begin', '/* spawnattr 27 end */', 'spawn_internal.h'))
            .replace('@SELECT@', select.replace('imgp->ip_px_sa = &px_sa;', ''))
            .replace('@OPTIONS@', 'enum {\n' + lines(header, r'^\tPSA_OPTION_\w+ += \w+,', 'spawn_internal.h') + '\n};')
            .replace('@STATE@', between(source, 'static bool pong_launchd_is_arm64e', '(value % 64));\n}\n', 'kern_exec.c'))
            .replace('@LOADED@', between(source, '\tif (task_pid(task) == 1) {\n\t\tconst bool arm64e', '\n\t}\n', 'kern_exec.c'))
            .replace('@STARTED@', between(source, '\tif (proc_getpid(p) != 1 && !pong_others_started) {', '\n\t}\n', 'kern_exec.c'))
            .replace('@GRADE@', between(machdep, 'int\nml_grade_binary(', '\n}\n', 'kern_machdep.c'))
            .replace('@REGION@', lines(addresses, r'^#define SHARED_REGION_(?:BASE_ARM64|SIZE_ARM64_27)\s.*', 'shared_region.h') + '\n'
                     + between(region, '#define SHARED_REGION_LAYOUT_27', ');\n', 'vm_unix.c'))
            .replace('@ANSWER@', between(region, '\t\t\t/* Give the start address to the caller */', 'sizeof(layout));\n\t\t\t}\n', 'vm_unix.c'))
            .replace('@SYSCTL@', between(values, 'enum {\n\tVALUE_DEVELOPER_MODE,', '\treturn error;\n}\n', 'kern_minimac.c'))
            .replace('@SANDBOX@', between(values, 'static uint64_t minisandbox_seen[8];', '\treturn minisandbox_answer(call);\n}\n', 'kern_minimac.c')))
    with tempfile.TemporaryDirectory() as work:
        program, exe = Path(work) / 'exec_abi.c', Path(work) / 'exec_abi'
        program.write_text(text, encoding='utf-8', newline='\n')
        subprocess.run([args.cc, '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-missing-field-initializers',
                        '-Wno-format', '-g',    # uint64_t is unsigned long long on Darwin
                        '-pthread', '-fsanitize=address,undefined', str(program), '-o', str(exe)], check=True)
        raise SystemExit(subprocess.run([str(exe)]).returncode)


if __name__ == '__main__':
    main()
