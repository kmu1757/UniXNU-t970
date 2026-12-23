/*
 * EL0 instructions that iPadOS 27 user space may use and an ARMv8.2 core without PAuth, JSCVT and FCMA refuses:
 *
 *   PAC forms that the offline rewrite missed, with exactly the results of that rewrite
 *   FJCVTZS Wd, Dn, including NZCV and FPSR
 *   the five FCADD / FCMLA forms measured in the 27.3.1 cache; every other FCMA form is refused
 *
 * Plain C without kernel dependencies: sleh.c includes it, and xnu27/test_cpu27.py compiles the same file for user space
 * and compares it with QEMU's own implementation of the instructions.
 *
 * The PAC rules and the shape of the FJCVTZS conversion follow Bergamota (osfmk/arm64/bergamota_pacemu.h and
 * bergamota_fjcvtzs.h):
 *
 * MIT License
 *
 * Copyright (c) 2026 Moizes Sousa and the Bergamota contributors
 * Copyright (c) 2026 dipa-studio (ios-sweet, the project Bergamota is forked from)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation
 * files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy,
 * modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
 * COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */
#ifndef _ARM64_PONG_EMULATE27_H_
#define _ARM64_PONG_EMULATE27_H_

#include <stdint.h>
#include <stdbool.h>

#define PONG_FPSR_IOC   (1u << 0)
#define PONG_FPSR_IXC   (1u << 4)
#define PONG_FPSR_IDC   (1u << 7)
#define PONG_FPCR_FZ    (1u << 24)

/* ---- pointer authentication ---- */

struct pong_gpr {
	uint64_t x[31];
	uint64_t sp;
	uint64_t pc;
	uint32_t written;       /* bit r: x[r] was written, bit 31: sp was written; pc always changes */
};

enum pong_pac_result {
	PONG_PAC_NONE = 0,      /* not one of these instructions, nothing changed */
	PONG_PAC_DONE,
	PONG_PAC_FAULT,         /* LDRAA/LDRAB could not read *fault, nothing changed */
};

/* reads 8 bytes at a user address, returns 0 on success */
typedef int (*pong_load64_t)(uint64_t address, uint64_t *value);

static inline void
pong_gpr_write(struct pong_gpr *g, unsigned r, uint64_t value)
{
	if (r != 31) {
		g->x[r] = value;
		g->written |= 1u << r;
	}
}

/*
 * RETAA/RETAB -> RET, BRA* -> BR, BLRA* -> BLR, LDRAA/LDRAB -> LDR (with write-back), PAC, AUT and XPAC -> NOP,
 * PACGA Xd, Xn, Xm -> Xn ^ ROR(Xm, 13), PACGA Xd, Xn, SP -> Xn. A tag made by rewritten code must verify in code that was
 * not rewritten, so PACGA has to stay this one function. Unallocated Z forms stay undefined.
 */
static inline enum pong_pac_result
pong_pac_emulate(uint32_t w, struct pong_gpr *g, pong_load64_t load, uint64_t *fault)
{
	const unsigned rd = w & 31, rn = (w >> 5) & 31, rm = (w >> 16) & 31;
	const uint64_t next = g->pc + 4;
	const uint64_t xn = rn == 31 ? 0 : g->x[rn];

	g->written = 0;

	if ((w & 0xfffffbffu) == 0xd65f0bffu) {                 /* RETAA, RETAB */
		g->pc = g->x[30];
		return PONG_PAC_DONE;
	}
	if ((w & 0xfedff800u) == 0xd61f0800u) {                 /* BRAA, BLRAA, ...; bit 24 clear: the Z forms, Rm = 31 */
		if ((w & (1u << 24)) == 0 && rd != 31) {
			return PONG_PAC_NONE;
		}
		if (w & (1u << 21)) {
			pong_gpr_write(g, 30, next);
		}
		g->pc = xn;                                     /* read before LR is written: BLRAAZ X30 */
		return PONG_PAC_DONE;
	}
	if ((w & 0xffffc000u) == 0xdac10000u) {                 /* PAC*, AUT*; bit 13: the Z forms, Rn = 31 */
		if ((w & (1u << 13)) != 0 && rn != 31) {
			return PONG_PAC_NONE;
		}
		g->pc = next;
		return PONG_PAC_DONE;
	}
	if ((w & 0xfffffbe0u) == 0xdac143e0u ||                 /* XPACI, XPACD */
	    (w & 0xfffffbffu) == 0xdac18bfeu ||                 /* PACIA171615, PACIB171615 */
	    (w & 0xfffffbffu) == 0xdac1bbfeu) {                 /* AUTIA171615, AUTIB171615 */
		g->pc = next;
		return PONG_PAC_DONE;
	}
	if ((w & 0xffe0fc00u) == 0x9ac03000u) {                 /* PACGA */
		const uint64_t xm = rm == 31 ? 0 : g->x[rm];

		pong_gpr_write(g, rd, xn ^ (xm >> 13 | xm << 51));
		g->pc = next;
		return PONG_PAC_DONE;
	}
	if ((w & 0xff200400u) == 0xf8200400u) {                 /* LDRAA, LDRAB Xt, [Xn|SP, #simm10 * 8]{!} */
		const uint32_t imm10 = (w >> 22 & 1) << 9 | (w >> 12 & 0x1ff);
		const int64_t offset = ((int64_t)imm10 - (int64_t)(imm10 >> 9 << 10)) * 8;
		const uint64_t address = (rn == 31 ? g->sp : g->x[rn]) + (uint64_t)offset;
		uint64_t value = 0;

		if (load(address, &value) != 0) {
			*fault = address;
			return PONG_PAC_FAULT;
		}
		if (w & (1u << 11)) {
			if (rn == 31) {
				g->sp = address;
				g->written |= 1u << 31;
			} else {
				pong_gpr_write(g, rn, address);
			}
		}
		pong_gpr_write(g, rd, value);
		g->pc = next;
		return PONG_PAC_DONE;
	}
	return PONG_PAC_NONE;
}

/* ---- FJCVTZS Wd, Dn ---- */

static inline bool
pong_is_fjcvtzs(uint32_t w)
{
	return (w & 0xfffffc00u) == 0x1e7e0000u;
}

/*
 * Arm's FPToFixedJS: truncate toward zero whatever FPCR.RMode says, keep the low 32 bits. Returns PSTATE.Z, which is set only
 * if the value was exact, in the int32 range, not -0.0, and not a denormal that FPCR.FZ flushed. N, C and V are zero.
 */
static inline bool
pong_fjcvtzs(uint64_t bits, uint32_t fpcr, uint32_t *result, uint32_t *fpsr)
{
	const bool negative = bits >> 63;
	const int exponent = (int)(bits >> 52 & 0x7ff);
	uint64_t mantissa = bits & 0xfffffffffffffull;
	uint32_t low = 0;
	bool in_range = false, inexact = false;

	*result = 0;
	if (exponent == 0) {
		if (mantissa == 0) {
			return !negative;
		}
		*fpsr |= (fpcr & PONG_FPCR_FZ) ? PONG_FPSR_IDC : PONG_FPSR_IXC;
		return false;
	}
	if (exponent != 0x7ff) {
		const int shift = exponent - 1075;              /* value = mantissa * 2^shift */

		mantissa |= 1ull << 52;
		if (shift >= 0) {                               /* at least 2^52, so out of range */
			low = shift < 32 ? (uint32_t)(mantissa << shift) : 0;
		} else {
			const uint64_t whole = shift < -52 ? 0 : mantissa >> -shift;

			inexact = shift < -52 || whole << -shift != mantissa;
			in_range = whole <= 0x7fffffffull + negative;
			low = (uint32_t)whole;
		}
	}                                                       /* NaN and infinity: 0, invalid operation */
	*result = negative ? 0u - low : low;
	if (!in_range) {
		*fpsr |= PONG_FPSR_IOC;
	} else if (inexact) {
		*fpsr |= PONG_FPSR_IXC;
	}
	return in_range && !inexact;
}

/* ---- FCADD and FCMLA ---- */

typedef union {
	__uint128_t q;
	uint32_t s[4];
	uint64_t d[2];
} pong_vreg_t;

/*
 * One vector instruction under the thread's FPCR, collecting its FPSR; the caller's own FPCR and FPSR are put back. The core
 * does the arithmetic, so rounding, NaN selection, denormals and the cumulative flags are its own.
 */
#define PONG_FP_OP(op, arrangement, d, n, m, fpcr, fpsr)  do {                          \
	uint64_t _cr, _sr, _user = *(fpsr);                                             \
	__asm__ volatile (                                                              \
		"mrs %[cr], fpcr\n\t"  "mrs %[sr], fpsr\n\t"                            \
		"msr fpcr, %[ucr]\n\t" "msr fpsr, %[usr]\n\t"                           \
		op " %[vd]." arrangement ", %[vn]." arrangement ", %[vm]." arrangement "\n\t" \
		"mrs %[usr], fpsr\n\t"                                                  \
		"msr fpcr, %[cr]\n\t"  "msr fpsr, %[sr]"                                \
		: [vd] "+w" ((d)->q), [usr] "+r" (_user), [cr] "=&r" (_cr), [sr] "=&r" (_sr) \
		: [vn] "w" ((n)->q), [vm] "w" ((m)->q), [ucr] "r" ((uint64_t)(fpcr)));  \
	*(fpsr) = (uint32_t)_user;                                                      \
} while (0)

/*
 * FCADD Vd.4S/2D, Vn, Vm, #90/#270; FCMLA Vd.4S/2D, Vn, Vm, #rot; FCMLA Vd.4S, Vn.4S, Vm.S[index], #rot.
 * Each is the plain FADD or FMLA of Vn with a swapped and sign-flipped Vm. FNeg flips the sign of a NaN too, so the EOR is
 * the architected negation. Returns false, with nothing changed, for every other instruction word.
 */
static inline bool
pong_fcma_emulate(uint32_t w, pong_vreg_t v[32], uint32_t fpcr, uint32_t *fpsr)
{
	const bool fcadd = (w & 0xffa0ec00u) == 0x6e80e400u;
	const bool element = (w & 0xffe09400u) == 0x6f801000u;  /* size 10 (S), Q 1, L 0 */
	const bool is_double = !element && (w & (1u << 22)) != 0;
	pong_vreg_t *const vd = &v[w & 31];
	const pong_vreg_t *const vn = &v[w >> 5 & 31];
	pong_vreg_t n = *vn, m = v[w >> 16 & 31];
	unsigned rot;                                           /* quarter turns */

	if (fcadd) {
		rot = (w >> 12 & 1) ? 3 : 1;
	} else if (element) {
		rot = w >> 13 & 3;
		m.d[0] = m.d[1] = m.d[w >> 11 & 1];             /* Vm.S[index] names a pair */
	} else if ((w & 0xffa0e400u) == 0x6e80c400u) {
		rot = w >> 11 & 3;
	} else {
		return false;
	}

	/* m = m * i^rot, as (real, imaginary) pairs; for FCMLA, n = its real (0, 180) or imaginary (90, 270) part twice. */
	if (is_double) {
		const uint64_t sign = 1ull << 63, re = m.d[0], im = m.d[1];

		m.d[0] = (rot & 1 ? im : re) ^ (rot == 1 || rot == 2 ? sign : 0);
		m.d[1] = (rot & 1 ? re : im) ^ (rot >= 2 ? sign : 0);
		if (!fcadd) {
			n.d[0] = n.d[1] = vn->d[rot & 1];
		}
	} else {
		for (unsigned e = 0; e < 4; e += 2) {
			const uint32_t sign = 1u << 31, re = m.s[e], im = m.s[e + 1];

			m.s[e] = (rot & 1 ? im : re) ^ (rot == 1 || rot == 2 ? sign : 0);
			m.s[e + 1] = (rot & 1 ? re : im) ^ (rot >= 2 ? sign : 0);
			if (!fcadd) {
				n.s[e] = n.s[e + 1] = vn->s[e + (rot & 1)];
			}
		}
	}

	if (fcadd) {
		if (is_double) {
			PONG_FP_OP("fadd", "2d", vd, &n, &m, fpcr, fpsr);
		} else {
			PONG_FP_OP("fadd", "4s", vd, &n, &m, fpcr, fpsr);
		}
	} else if (is_double) {
		PONG_FP_OP("fmla", "2d", vd, &n, &m, fpcr, fpsr);
	} else {
		PONG_FP_OP("fmla", "4s", vd, &n, &m, fpcr, fpsr);
	}
	return true;
}

#endif /* _ARM64_PONG_EMULATE27_H_ */
