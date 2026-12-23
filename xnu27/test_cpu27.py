#!/usr/bin/env python3
"""PC test of the 'cpu' part of the iPadOS 27 support. Nothing here runs on a device or needs Apple files.

  1. osfmk/arm64/pong_emulate27.h, compiled for user space and run on an emulated Cortex-A72 (which has no PAuth, JSCVT or
     FCMA), against the real instructions on QEMU's 'max' CPU. Both run in Unicorn, that is QEMU's TCG engine as a library.
  2. The decoder against LLVM's, for every value of the opcode bits 31:21 and 15:10.
  3. The timebase arithmetic of machine_routines.c and pe_identify_machine.c, compiled from the source text for the host.
  4. The hook in sleh.c, from the source text with the saved state and copyin mocked: all registers, flags and FP state
     against the real instruction, the read fault, tagged addresses, and nothing at all on an 18.7 boot.
  5. Planted errors in all of these, each of which must be found.

  test_cpu27.py [xnu-tree] [--quick]     needs clang and libLLVM 18, an aarch64 linker, numpy and unicorn 2
"""
import ctypes, itertools, os, re, struct, subprocess, sys, tempfile
from fractions import Fraction
import numpy as np
from unicorn import Uc, UcError, UC_ARCH_ARM64, UC_MODE_ARM, UC_PROT_ALL
from unicorn.arm64_const import *

HERE = os.path.dirname(os.path.abspath(__file__))
ARGS = [a for a in sys.argv[1:] if not a.startswith('--')]
TREE = ARGS[0] if ARGS else os.environ.get('XNU27_TREE') or os.path.join(HERE, '../../work/next_os_20261222/xnu27-tree')
CLANG = next(c for c in ('clang-18', 'clang') if subprocess.run(['sh', '-c', f'command -v {c}'], capture_output=True).returncode == 0)
HEADER = open(os.path.join(TREE, 'osfmk/arm64/pong_emulate27.h'), encoding='utf-8').read()
CODE, DATA, STACK, SIZE = 0x10000000, 0x20000000, 0x30000000, 0x800000
STOP = CODE + SIZE - 0x1000

HARNESS = r'''
#include "pong_emulate27.h"
void *memcpy(void *d, const void *s, unsigned long n) { for (unsigned long i = 0; i < n; i++) ((volatile char *)d)[i] = ((const char *)s)[i]; return d; }
void *memset(void *d, int c, unsigned long n) { for (unsigned long i = 0; i < n; i++) ((volatile char *)d)[i] = (char)c; return d; }

struct fcma { pong_vreg_t d, n, m; uint32_t word, fpcr, fpsr, ok; };
void run_fcma(struct fcma *c, uint64_t count)
{
	for (; count; count--, c++) {
		pong_vreg_t v[32], old[32];
		uint32_t fpsr = c->fpsr;
		uint64_t cr = 0x00c00000, sr = 0x08000000 | (count & 0x9f), cr2, sr2;

		for (unsigned i = 0; i < 32; i++) { v[i].d[0] = i * 0x0101010101010101ull; v[i].d[1] = ~v[i].d[0]; }
		v[c->word & 31] = c->d; v[c->word >> 5 & 31] = c->n; v[c->word >> 16 & 31] = c->m;
		for (unsigned i = 0; i < 32; i++) old[i] = v[i];
		__asm__ volatile ("msr fpcr, %0\n msr fpsr, %1" :: "r" (cr), "r" (sr));
		c->ok = pong_fcma_emulate(c->word, v, c->fpcr, &fpsr);
		__asm__ volatile ("mrs %0, fpcr\n mrs %1, fpsr" : "=r" (cr2), "=r" (sr2));
		c->ok &= cr == cr2 && sr == sr2;                /* the caller's own FP state */
		for (unsigned i = 0; i < 32; i++) c->ok &= i == (c->word & 31) || v[i].q == old[i].q;
		c->d = v[c->word & 31];
		c->fpsr = fpsr;
	}
}

struct js { uint64_t bits; uint32_t fpcr, fpsr, result, nzcv; };
void run_js(struct js *c, uint64_t count)
{
	for (; count; count--, c++) c->nzcv = pong_fjcvtzs(c->bits, c->fpcr, &c->result, &c->fpsr) ? 1u << 30 : 0;
}

struct pac { struct pong_gpr g; uint32_t word, kind; uint64_t fault, lo, hi; };
static uint64_t lo, hi;
static int load(uint64_t a, uint64_t *v)
{
	if (a < lo || a > hi - 8) return 14;
	*v = *(uint64_t *)a;
	return 0;
}
void run_pac(struct pac *c, uint64_t count)
{
	for (; count; count--, c++) { lo = c->lo; hi = c->hi; c->kind = pong_pac_emulate(c->word, &c->g, load, &c->fault); }
}

/* 0: refused, 1: PAC, 2: FJCVTZS, 3: FCMA */
void run_decode(uint32_t *w, uint64_t count)
{
	static struct pong_gpr g;
	static pong_vreg_t v[32];
	uint64_t f;
	uint32_t s;

	lo = 1; hi = 8;
	for (; count; count--, w++) {
		g.pc = 0;
		*w = pong_is_fjcvtzs(*w) ? 2 : pong_fcma_emulate(*w, v, 0, &s) ? 3 : pong_pac_emulate(*w, &g, load, &f) != PONG_PAC_NONE;
	}
}
'''
PLANTED = [     # (text in the header, wrong text, the test that must find it)
    ("rot == 1 || rot == 2 ? sign : 0);\n		m.d[1]", "rot == 1 ? sign : 0);\n		m.d[1]", 'fcma'),
    ("m.s[e + 1] = (rot & 1 ? re : im) ^ (rot >= 2 ? sign : 0)", "m.s[e + 1] = (rot & 1 ? re : im) ^ (rot > 2 ? sign : 0)", 'fcma'),
    ("m.d[w >> 11 & 1]", "m.d[0]", 'fcma'),
    ('"msr fpcr, %[ucr]\\n\\t" ', '', 'fcma'),
    ('pong_vreg_t n = *vn, m = v[w >> 16 & 31];', 'pong_vreg_t n = v[w >> 16 & 31], m = *vn;', 'fcma'),
    ("0x7fffffffull + negative", "0x7fffffffull", 'js'),
    ("return !negative;", "return true;", 'js'),
    ("PONG_FPSR_IDC : PONG_FPSR_IXC", "PONG_FPSR_IXC : PONG_FPSR_IXC", 'js'),
    ("xm << 51", "xm << 50", 'pac'),
    ("(imm10 >> 9 << 10)", "(imm10 >> 9 << 9)", 'pac'),
    ("pong_gpr_write(g, 30, next);", "pong_gpr_write(g, 30, g->pc);", 'pac'),
    ("rm == 31 ? 0 : g->x[rm]", "rm == 31 ? g->sp : g->x[rm]", 'pac'),
    ("0xffa0ec00u", "0xffa0e400u", 'decode'),
    ("0xffe09400u", "0xffc09400u", 'decode'),
    ("rd != 31) {\n			return PONG_PAC_NONE", "rd == 32) {\n			return PONG_PAC_NONE", 'decode'),
]


def sh(*cmd):
    subprocess.run(cmd, check=True)


def build(tmp, name, text, suffix, march):
    src, elf = f'{tmp}/{name}{suffix}', f'{tmp}/{name}.elf'
    open(src, 'w').write(text)
    sh(CLANG, '--target=aarch64-linux-gnu', f'-march={march}', '-O2', '-ffreestanding', '-fno-builtin', '-nostdlib', '-static',
       '-fno-stack-protector', '-fno-pic', '-Wall', '-Wextra', '-Werror', '-Wno-unused-command-line-argument', '-I', tmp,
       f'-Wl,-N,--no-warn-rwx-segments,-Ttext={CODE:#x},-e,0,--build-id=none', '-o', elf, src)
    b = open(elf, 'rb').read()
    phoff, shoff = struct.unpack_from('<QQ', b, 32)
    phn, _, shn, _ = struct.unpack_from('<4H', b, 56)
    load, sym = [], {}
    for i in range(phn):
        t, _, off, va, _, fs = struct.unpack_from('<IIQQQQ', b, phoff + 56 * i)
        if t == 1:
            load.append((va, b[off:off + fs]))
    for i in range(shn):
        _, t, _, _, off, size, link = struct.unpack_from('<IIQQQQI', b, shoff + 64 * i)
        if t == 2:
            stro = struct.unpack_from('<Q', b, shoff + 64 * link + 24)[0]
            for o in range(off, off + size, 24):
                n, _, _, _, v, _ = struct.unpack_from('<IBBHQQ', b, o)
                sym[b[stro + n:b.find(b'\0', stro + n)].decode()] = v
    return load, sym


class Cpu:
    def __init__(self, model, image):
        self.uc = uc = Uc(UC_ARCH_ARM64, UC_MODE_ARM)
        uc.ctl_set_tcg_buffer_size(1 << 25)     # the default reserves 1 GB per emulator
        uc.ctl_set_cpu_model(model)
        for base in (CODE, DATA, STACK):
            uc.mem_map(base, SIZE, UC_PROT_ALL)
        uc.reg_write(UC_ARM64_REG_CPACR_EL1, 3 << 20)
        load, self.sym = image
        for va, data in load:
            uc.mem_write(va, data)

    def call(self, name, data, count):
        uc = self.uc
        uc.mem_write(DATA, data)
        for r, v in ((UC_ARM64_REG_X0, DATA), (UC_ARM64_REG_X1, count), (UC_ARM64_REG_X30, STOP), (UC_ARM64_REG_SP, STACK + SIZE - 64)):
            uc.reg_write(r, v)
        uc.emu_start(self.sym[name], STOP)
        assert uc.reg_read(UC_ARM64_REG_PC) == STOP
        return bytes(uc.mem_read(DATA, len(data)))


# ---- FCADD, FCMLA ----
FCMA = np.dtype([('d', 'u4', 4), ('n', 'u4', 4), ('m', 'u4', 4), ('word', 'u4'), ('fpcr', 'u4'), ('fpsr', 'u4'), ('ok', 'u4')])
SPECIAL32 = [0, 1, 2, 0x7fffff, 0x400000, 0x800000, 0x800001, 0x3f800000, 0x3f800001, 0x3fc00000, 0x40000000, 0x7f7fffff, 0x7f000000,
             0x7f800000, 0x7fc00000, 0x7fc12345, 0x7fffffff, 0x7f800001, 0x7fa54321, 0x33800000, 0x1f800000, 0x20000000, 0x5f800000, 0x4b800000]
SPECIAL64 = [0, 1, 2, 0xfffffffffffff, 0x8000000000000, 0x10000000000000, 0x10000000000001, 0x3ff << 52, (0x3ff << 52) + 1, 0x3ff8 << 48,
             0x400 << 52, 0x7fefffffffffffff, 0x7fe << 52, 0x7ff << 52, 0x7ff8 << 48, 0x7ff8000012345678, 0x7fffffffffffffff,
             (0x7ff << 52) + 1, 0x7ff4000054321000, 0x3ca << 52, 0x200 << 52, 0x1ff << 52, 0x5ff << 52, 0x434 << 52]
# (rd, rn, rm) with every way for them to overlap; an element's Vm goes over all 32
ALIAS = [(1, 2, 3), (4, 4, 3), (5, 2, 5), (6, 7, 7), (8, 8, 8), (31, 30, 29), (0, 31, 16)]


def fcma_forms():
    for t in ('4s', '2d'):
        for rot in (90, 270):
            yield 'fcadd v{0}.%s, v{1}.%s, v{2}.%s, #%d' % (t, t, t, rot), t
        for rot in (0, 90, 180, 270):
            yield 'fcmla v{0}.%s, v{1}.%s, v{2}.%s, #%d' % (t, t, t, rot), t
    for index, rot in itertools.product((0, 1), (0, 90, 180, 270)):
        yield 'fcmla v{0}.4s, v{1}.4s, v{2}.s[%d], #%d' % (index, rot), '4s'


def fcma_stubs(tmp):
    text, stubs = '', []
    for (form, t), regs in itertools.product(fcma_forms(), ALIAS):
        n, (d, a, b) = len(stubs), regs
        text += f'''.global stub{n}, insn{n}
stub{n}: ldr q{d}, [x0]
 ldr q{a}, [x0, #16]
 ldr q{b}, [x0, #32]
 ldp w2, w3, [x0, #52]
 msr fpcr, x2
 msr fpsr, x3
insn{n}: {form.format(*regs)}
 mrs x3, fpsr
 str q{d}, [x0], #56
 str w3, [x0], #8
 subs x1, x1, #1
 b.ne stub{n}
 msr fpcr, xzr
 ret
'''
        stubs.append((form.format(*regs), t, regs))
    image = build(tmp, 'stubs', text, '.s', 'armv8.3-a')
    words = []
    for n in range(len(stubs)):
        va, data = next(x for x in image[0] if x[0] <= image[1][f'insn{n}'] < x[0] + len(x[1]))
        words.append(struct.unpack_from('<I', data, image[1][f'insn{n}'] - va)[0])
    return image, stubs, words


def floats(rng, count, lanes, double):
    """count vectors: specials, any bits, and numbers close enough to round and cancel"""
    bits = 64 if double else 32
    u = np.uint64 if double else np.uint32
    pick = rng.integers(0, 3, (count, lanes))
    special = np.array(SPECIAL64 if double else SPECIAL32, u)[rng.integers(0, 24, (count, lanes))]
    anything = rng.integers(0, 1 << bits, (count, lanes), dtype=u)
    frac, bias = (52, 1023) if double else (23, 127)
    near = (rng.integers(bias - 3, bias + 4, (count, lanes), dtype=u) << u(frac)) | (anything & u((1 << frac) - 1))
    sign = rng.integers(0, 2, (count, lanes), dtype=u) << u(bits - 1)
    return (np.where(pick == 0, special, np.where(pick == 1, anything, near)) ^ sign).astype(u).view('<u4').reshape(count, 4)


def test_fcma(emulator, native, stubs, words, per_mode, seed=1):
    """every form, rotation, index and overlap x 16 FPCR modes; returns (vectors compared, differences, first difference)"""
    rng, done, bad, first = np.random.default_rng(seed), 0, 0, None
    modes = np.array([r << 22 | fz << 24 | dn << 25 for r in range(4) for fz in (0, 1) for dn in (0, 1)], 'u4')
    for n, (text, t, regs) in enumerate(stubs):
        c = np.zeros(16 * per_mode, FCMA)
        for f in 'dnm':
            c[f] = floats(rng, len(c), 2 if t == '2d' else 4, t == '2d')
        if per_mode >= 1024:            # each pair of specials in Vn and Vm at least once per mode, in the lanes that meet
            size = 24 * 24
            table = np.array(SPECIAL64 if t == '2d' else SPECIAL32, 'u8' if t == '2d' else 'u4')
            i, j = np.divmod(np.arange(size), 24)
            for k in range(16):
                part = slice(k * per_mode, k * per_mode + size)
                lanes = 2 if t == '2d' else 4
                c['n'][part] = np.repeat(table[i][:, None], lanes, 1).view('<u4').reshape(size, 4)
                c['m'][part] = np.repeat(table[j][:, None], lanes, 1).view('<u4').reshape(size, 4)
        c['fpcr'] = np.repeat(modes, per_mode)
        c['fpsr'] = rng.choice(np.array([0, 0, 0, 1, 0x10, 0x9f, 0x08000000, 0x08000080], 'u4'), len(c))
        c['word'] = words[n]
        want = np.frombuffer(native.call(f'stub{n}', c.tobytes(), len(c)), FCMA)
        got = np.frombuffer(emulator.call('run_fcma', c.tobytes(), len(c)), FCMA)
        differ = (want['d'] != got['d']).any(1) | (want['fpsr'] != got['fpsr']) | (got['ok'] != 1)
        done += len(c)
        bad += int(differ.sum())
        if differ.any() and first is None:
            i = int(np.argmax(differ))
            first = f'{text}: in {c[i]}\n  want {want[i]}\n  got  {got[i]}'
    return done, bad, first


# ---- FJCVTZS ----
JS = np.dtype([('bits', 'u8'), ('fpcr', 'u4'), ('fpsr', 'u4'), ('result', 'u4'), ('nzcv', 'u4')])
JS_STUB = '''.global stub
stub: ldr d1, [x0]
 ldp w2, w3, [x0, #8]
 msr fpcr, x2
 msr fpsr, x3
 mov x4, #-1
 msr nzcv, x4
 fjcvtzs w4, d1
 mrs x2, nzcv
 mrs x3, fpsr
 lsr x5, x4, #32
 cbnz x5, .
 stp w3, w4, [x0, #12]
 str w2, [x0, #20]
 add x0, x0, #24
 sub x1, x1, #1
 cbnz x1, stub
 msr fpcr, xzr
 ret
'''


def js_values(rng, count):
    v = [s << 63 | x for x in SPECIAL64 for s in (0, 1)]
    around = [0, 1, 2, 1 << 30, 1 << 31, 1 << 32, 1 << 33, 1 << 52, 1 << 53, 1 << 62, 1 << 63, 1 << 64, 1 << 83, 1 << 84, 1 << 85, 3 << 31]
    for a, delta, half, s in itertools.product(around, range(-3, 4), (0, 0.5, 0.25), (1, -1)):
        x = struct.unpack('<Q', struct.pack('<d', s * (a + delta + half)))[0]
        v += [x, x + 1, x - 1 if x else x]
    v += [e << 52 | f | s << 63 for e in range(2048) for f in (0, 1, (1 << 52) - 1, 0x8000000000000) for s in (0, 1)]
    r = rng.integers(0, 1 << 64, count, dtype='u8')
    r[: count // 2] = (r[: count // 2] & np.uint64(0x800fffffffffffff)) | (rng.integers(1020, 1115, count // 2, dtype='u8') << np.uint64(52))
    return np.concatenate([np.array(v, 'u8'), r])


def js_model(bits, fpcr):
    """Arm's FPToFixedJS written again with exact fractions: (result, Z, FPSR bits)"""
    sign, exponent, frac = bits >> 63, bits >> 52 & 0x7ff, bits & (1 << 52) - 1
    if exponent == 0x7ff:
        return 0, 0, 1
    if exponent == 0 and frac and fpcr >> 24 & 1:
        return 0, 0, 0x80
    value = Fraction(frac + (1 << 52 if exponent else 0)) * Fraction(2) ** (max(exponent, 1) - 1075) * (-1 if sign else 1)
    whole = int(value)                  # toward zero
    if not -(1 << 31) <= whole < 1 << 31:
        return whole & 0xffffffff, 0, 1
    if whole != value:
        return whole & 0xffffffff, 0, 0x10
    return whole & 0xffffffff, int(not (value == 0 and sign)), 0


def test_js(emulator, native, count, seed=2):
    rng = np.random.default_rng(seed)
    v = js_values(rng, count)
    modes = [r << 22 | fz << 24 | dn << 25 for r in range(4) for fz in (0, 1) for dn in (0, 1)]
    done = bad = flushed = 0
    first = None
    for mode in modes:
        c = np.zeros(len(v), JS)
        c['bits'], c['fpcr'] = v, mode
        c['fpsr'] = rng.choice(np.array([0, 0, 0x9f, 0x08000000], 'u4'), len(c))
        want = np.frombuffer(native.call('stub', c.tobytes(), len(c)), JS).copy()
        got = np.frombuffer(emulator.call('run_js', c.tobytes(), len(c)), JS)
        # This QEMU leaves Z set for a positive denormal that FZ flushed; Arm's FPToFixedJS clears it (js_model). A cleared Z
        # only sends JavaScript's conversion down its slow path, so it is also the safe answer.
        odd = (v >> np.uint64(52) == 0) & (v != 0) & bool(mode >> 24 & 1) & (want['nzcv'] == 1 << 30)
        flushed += int(odd.sum())
        want['nzcv'][odd] = 0
        differ = (want != got)
        for i in range(0, len(v), 1 if len(v) < 40000 else 37):
            r, z, flags = js_model(int(v[i]), mode)
            if (r, z << 30, flags | int(c['fpsr'][i])) != (int(got['result'][i]), int(got['nzcv'][i]), int(got['fpsr'][i])):
                differ[i] = True
        done += len(v)
        bad += int(differ.sum())
        if differ.any() and first is None:
            i = int(np.argmax(differ))
            first = f'{int(v[i]):#018x} fpcr {mode:#x}: want {want[i]} got {got[i]} model {js_model(int(v[i]), mode)}'
    return done, bad, first, flushed


# ---- PAC ----
PAC = struct.Struct('<33QI4xIIQQQ')
XREG = [UC_ARM64_REG_X0 + i for i in range(29)] + [UC_ARM64_REG_X29, UC_ARM64_REG_X30]


def udf_words(rng, size):
    """Random data that decodes as UDF: QEMU translates what a tested branch points at, and aborts on some random words."""
    return rng.integers(0, 1 << 16, size // 4, dtype='u4').tobytes()


def pac_words(rng):
    """(instruction, the plain instruction that the offline rewrite puts there)"""
    r = lambda: int(rng.choice([0, 1, 2, 17, 28, 29, 30]))
    r31 = lambda: int(rng.choice([0, 5, 29, 30, 31]))
    for b in (0, 1):
        yield 0xd65f0bff | b << 10, 0xd65f03c0
        for _ in range(40):
            n, m, d = r(), r31(), r31()
            yield 0xd71f0800 | b << 10 | n << 5 | m, 0xd61f0000 | n << 5
            yield 0xd73f0800 | b << 10 | n << 5 | m, 0xd63f0000 | n << 5
            yield 0xd61f081f | b << 10 | n << 5, 0xd61f0000 | n << 5
            yield 0xd63f081f | b << 10 | n << 5, 0xd63f0000 | n << 5
            for op in range(4):
                yield 0xdac10000 | op << 11 | b << 10 | n << 5 | d, 0xd503201f
                yield 0xdac123e0 | op << 11 | b << 10 | d, 0xd503201f
            yield 0xdac143e0 | b << 10 | r(), 0xd503201f
            yield 0x9ac03000 | m << 16 | n << 5 | d, (0xaa0003e0 | n << 16 | d) if m == 31 else (0xcac03400 | m << 16 | n << 5 | d)
            for w in (0, 1):
                n = int(rng.choice([1, 9, 29, 31]))
                imm = int(rng.choice([-512, -1, 0, 1, 31, int(rng.integers(-512, 512))]))
                t = int(rng.choice([0, 3, 30, 31]))
                word = 0xf8200400 | b << 23 | (imm >> 9 & 1) << 22 | (imm & 0x1ff) << 12 | w << 11 | n << 5 | t
                yield word, None
    for word in (0xdac18bfe, 0xdac18ffe, 0xdac1bbfe, 0xdac1bffe):
        yield word, 0xd503201f


def test_pac(emulator, native, rounds, seed=3):
    """Against the words that tools/pac27 writes, and, for all but PACGA and PAuth_LR, against the PAC instruction itself with
    the keys disabled in SCTLR_EL1: then PAC and AUT change nothing and the combined branches and loads do not authenticate."""
    rng, done, bad, first, own = np.random.default_rng(seed), 0, 0, None, 0
    uc = native.uc
    mid, lo, hi = DATA + SIZE // 2, DATA + SIZE // 4, DATA + SIZE * 3 // 4
    uc.mem_write(lo, udf_words(rng, hi - lo))
    emulator.uc.mem_write(lo, bytes(uc.mem_read(lo, hi - lo)))

    def run(word, g):
        uc.mem_write(CODE + 0x100000, struct.pack('<I', word))
        uc.ctl_remove_cache(CODE + 0x100000, CODE + 0x100004)
        for reg, v in zip(XREG, g):
            uc.reg_write(reg, v)
        uc.reg_write(UC_ARM64_REG_SP, g[31])
        uc.emu_start(CODE + 0x100000, 0, count=1)
        return [uc.reg_read(reg) for reg in XREG] + [uc.reg_read(UC_ARM64_REG_SP), uc.reg_read(UC_ARM64_REG_PC)]

    for _ in range(rounds):
        for word, plain in pac_words(rng):
            g = [mid + 8 * int(x) for x in rng.integers(-4096, 4096, 32)]
            g[31] &= ~15
            is_load, pacga = plain is None, word & 0xffe0fc00 == 0x9ac03000
            if pacga:
                g[:31] = [int(x) for x in rng.integers(0, 1 << 64, 31, dtype='u8')]
            record = PAC.pack(*g, CODE + 0x100000, 0xffffffff, word, 9, 0, lo, hi)
            out = PAC.unpack(emulator.call('run_pac', record, 1))
            got, kind, results = list(out[:33]), out[35], []
            if not is_load:
                results.append(run(plain, g))
            if not pacga and word not in (0xdac18bfe, 0xdac18ffe, 0xdac1bbfe, 0xdac1bffe):
                n, t = word >> 5 & 31, word & 31
                if not (is_load and word >> 11 & 1 and n == t):         # write-back to the loaded register: unpredictable
                    results.append(run(word, g))
                    own += 1
            done += 1
            wrong = kind != 1 or any(got != w for w in results)
            wrong |= any(got[i] != g[i] and not out[33] >> i & 1 for i in range(32))        # 'written' must name every change
            if is_load:                 # the same load with nothing readable: a fault, the address, no change
                out = PAC.unpack(emulator.call('run_pac', PAC.pack(*g, CODE, 0, word, 9, 0, 8, 16), 1))
                offset = ((word >> 12 & 0x1ff) - (word >> 22 & 1) * 512) * 8
                wrong |= out[35] != 2 or list(out[:33]) != g + [CODE] or out[36] != (g[word >> 5 & 31] + offset) & (1 << 64) - 1
            if wrong:
                bad += 1
                first = first or f'{word:#010x} kind {kind}\n  in   {[hex(x) for x in g]}\n  got  {[hex(x) for x in got]}\n  want {[[hex(x) for x in w] for w in results]}'
    return done, bad, first, own


# ---- the decoder ----
def llvm():
    L = ctypes.CDLL('libLLVM-18.so')
    for n in ('TargetInfo', 'TargetMC', 'Disassembler'):
        getattr(L, 'LLVMInitializeAArch64' + n)()
    L.LLVMCreateDisasmCPUFeatures.restype = ctypes.c_void_p
    ctx = ctypes.c_void_p(L.LLVMCreateDisasmCPUFeatures(b'aarch64-linux-gnu', b'generic', b'+all', None, 0, None, None))
    text = ctypes.create_string_buffer(256)
    run = L.LLVMDisasmInstruction
    run.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint64, ctypes.c_uint64, ctypes.c_char_p, ctypes.c_size_t]
    run.restype = ctypes.c_size_t
    return lambda w: text.value.decode().split('\t', 1)[1] if run(ctx, struct.pack('<I', w), 4, 0, text, 256) else ''


PAC_NAMES = re.compile(r'(reta[ab]|bl?ra[ab]z?|(pac|aut)[id]z?[ab]|(pac|aut)i[ab]171615|xpac[id]|pacga|ldra[ab])(\t|$)')


def decode_table():
    dis, words, want = llvm(), [], []
    registers = [(3, 3, 3), (31, 31, 31), (31, 3, 3), (3, 31, 3), (3, 3, 31), (1, 31, 31), (31, 31, 3)]
    for hi, lo in itertools.product(range(1 << 11), range(1 << 6)):
        if hi >> 0 & 0x7ff == 0:
            continue
        for m, n, d in registers:
            w = hi << 21 | m << 16 | lo << 10 | n << 5 | d
            t = dis(w)
            fcma = t.startswith(('fcadd\tv', 'fcmla\tv')) and ('.4s' in t or '.2d' in t)
            words.append(w)
            # LLVM refuses to name the unpredictable write-back to the loaded register; it is emulated as base first, value last
            unpredictable = w & 0xff200c00 == 0xf8200c00 and n == d != 31
            want.append(1 if PAC_NAMES.match(t) or unpredictable else 2 if t.startswith('fjcvtzs') else 3 if fcma else 0)
    for w in [0xdac18000 | x << 10 | 0x3fe for x in range(16)] + [0xdac10000 | x << 10 | 31 << 5 | 30 for x in range(64)] + [0xd65f0000 | x for x in range(1 << 16)]:
        words.append(w)
        want.append(1 if PAC_NAMES.match(dis(w)) else 0)
    return np.array(words, 'u4'), np.array(want, 'u4')


def test_decode(emulator, table):
    words, want = table
    got = np.concatenate([np.frombuffer(emulator.call('run_decode', words[i:i + (1 << 20)].tobytes(), len(words[i:i + (1 << 20)])), 'u4')
                          for i in range(0, len(words), 1 << 20)])
    differ = got != want
    first = None
    if differ.any():
        i = int(np.argmax(differ))
        first = f'{int(words[i]):#010x} {llvm()(int(words[i]))}: want {want[i]} got {got[i]}'
    return len(words), int(differ.sum()), first


# ---- the timebase ----
TIMEBASE = r'''
#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define __probable(x) (x)
#define SECURITY_READ_ONLY_LATE(t) t
typedef int DTEntry;
enum { kSuccess = 0, USER_TIMEBASE_NONE = 0, USER_TIMEBASE_SPEC = 1, CNTKCTL_EL1_PL0PCTEN = 1, CNTKCTL_EL1_PL0VCTEN = 2 };
static struct { unsigned long timebase_frequency_hz; } gPEClockFrequencyInfo;
static uint32_t boot_arg, property;
static unsigned property_size;
static bool PE_parse_boot_argn(const char *n, void *v, int s) { if (!boot_arg) return false; memcpy(v, &boot_arg, s); return !strcmp(n, "timebase-hz"); }
static int SecureDTGetProperty(DTEntry e, const char *n, void const **v, unsigned *s) { (void)e; if (!property || strcmp(n, "timebase-hz")) return -1; *v = &property; *s = property_size; return kSuccess; }
@SOURCE@
static uint64_t to_counter(uint32_t dec_value) { uint64_t ticks = dec_value; @SET@ return ticks; }
static uint32_t from_counter(uint32_t dec) { @GET@ return dec; }
static uint64_t el0_access(void) { uint64_t cntkctl = 0; @EL0@ return cntkctl; }
static unsigned long configure(unsigned long hz, uint32_t arg, uint32_t prop, unsigned size)
{
	ml_timebase_scale_num = ml_timebase_scale_den = 1;
	gPEClockFrequencyInfo.timebase_frequency_hz = hz; boot_arg = arg; property = prop; property_size = size;
	pe_scale_timebase(0);
	pe_scale_timebase(0);           /* a second running cpu node without its own timebase-frequency */
	return gPEClockFrequencyInfo.timebase_frequency_hz;
}
#define CHECK(c) do { checks++; if (!(c)) { printf("FAILED %s, line %d\n", #c, __LINE__); return 1; } } while (0)
int main(void)
{
	uint64_t checks = 0, s = 88172645463325252ull;
#define NEXT (s ^= s << 13, s ^= s >> 7, s ^= s << 17)

	/* off, and refused: nothing changes */
	const uint32_t off[][3] = { {0, 0, 4}, {19200000, 0, 4}, {0, 19200000, 4}, {0, 24000000, 8}, {24000001, 0, 4} };
	for (int i = 0; i < 5; i++) {
		CHECK(configure(19200000, off[i][0], off[i][1], off[i][2]) == 19200000);
		CHECK(!timebase_scaled() && user_timebase_type() == USER_TIMEBASE_SPEC && el0_access() == 3);
		for (int k = 0; k < 100000; k++) { NEXT; CHECK(timebase_from_counter(s) == s); CHECK(to_counter((uint32_t)s) == (uint32_t)s); CHECK(from_counter((uint32_t)s) == (uint32_t)s); }
	}
	/* 24 MHz over 19.2 MHz, by boot-arg, by property, and the boot-arg first */
	CHECK(configure(19200000, 0, 24000000, 4) == 24000000);
	CHECK(ml_timebase_scale_num == 5 && ml_timebase_scale_den == 4);
	CHECK(configure(19200000, 24000000, 48000000, 4) == 24000000);
	CHECK(ml_timebase_scale_num == 5 && ml_timebase_scale_den == 4);
	/* mach_absolute_time has to trap, and code that reads the counter itself must still be able to */
	CHECK(user_timebase_type() == USER_TIMEBASE_NONE && el0_access() == 3);
	uint64_t last = 0;
	for (uint64_t c = 0; c < 3000000; c++) { uint64_t t = timebase_from_counter(c); CHECK(t == c * 5 / 4 && t >= last); last = t; }
	for (int k = 0; k < 3000000; k++) {
		NEXT;
		uint64_t c = s >> (1 + s % 40);                /* the scaled value fits 64 bits */
		CHECK(timebase_from_counter(c) == (uint64_t)((unsigned __int128)c * 5 / 4));
		CHECK(timebase_from_counter(c + 1) - timebase_from_counter(c) - 1 <= 1);        /* always advances */
		/* a decrementer never fires early, and at most two ticks late */
		NEXT;
		uint32_t v = (uint32_t)s >> (1 + (s >> 32) % 31);
		uint64_t n = to_counter(v), passed = timebase_from_counter(c / 2 + n) - timebase_from_counter(c / 2);
		CHECK(n <= INT32_MAX && passed >= v && passed <= (uint64_t)v + 2);
		CHECK(from_counter((uint32_t)n) >= v && from_counter((uint32_t)n) <= (uint64_t)v + 1);
	}
	CHECK(to_counter(0) == 0 && to_counter(1) == 1 && to_counter(5) == 4 && to_counter(6) == 5);
	CHECK(to_counter(UINT32_MAX) == INT32_MAX);
	CHECK(from_counter(INT32_MAX) == INT32_MAX && from_counter(0) == 0 && from_counter((uint32_t)-7) == (uint32_t)-7);
	printf("%llu\n", (unsigned long long)checks);
	return 0;
}
'''
TIMEBASE_PLANTED = [('+ ml_timebase_scale_num - 1) / ml_timebase_scale_num', ') / ml_timebase_scale_num'),
                    ('counter % den * num / den', '0'), ('size == sizeof(target)', 'size'), ('(int32_t)dec > 0', 'true'),
                    ('if (timebase_scaled()) {\n\t\treturn USER_TIMEBASE_NONE', 'if (false) {\n\t\treturn USER_TIMEBASE_NONE'),
                    (' || timebase_scaled()', '')]


def take(text, start, end):
    i = text.index(start)
    return text[i:text.index(end, i) + len(end)]


def test_timebase(tmp, change=None):
    mr = open(os.path.join(TREE, 'osfmk/arm64/machine_routines.c'), encoding='utf-8').read()
    pe = open(os.path.join(TREE, 'pexpert/arm/pe_identify_machine.c'), encoding='utf-8').read()
    source = '\n'.join([take(mr, 'SECURITY_READ_ONLY_LATE(uint32_t) ml_timebase_scale_num = 1', '_den = 1;'), take(mr, 'static inline bool\ntimebase_scaled', '\n}\n'),
                        take(mr, 'uint8_t\nuser_timebase_type(void)\n{', '\n}\n'),
                        take(mr, 'static inline uint64_t\ntimebase_from_counter', '\n}\n'), take(pe, 'static void\npe_scale_timebase', '\n}\n')])
    text = TIMEBASE.replace('@SOURCE@', source).replace('@SET@', take(mr, '	if (timebase_scaled()) {\n		/* Rounded up', '\n	}\n'))
    text = text.replace('@GET@', take(mr, '	if (timebase_scaled() && ', '\n	}\n'))
    text = text.replace('@EL0@', take(mr, '	if (user_timebase_type() != ', '\n	}\n'))
    if change:
        assert text.count(change[0]) == 1, change
        text = text.replace(*change)
    open(f'{tmp}/timebase.c', 'w').write(text)
    sh(CLANG, '-O2', '-Wall', '-Wextra', '-Wno-unused-function', '-o', f'{tmp}/timebase', f'{tmp}/timebase.c')
    r = subprocess.run([f'{tmp}/timebase'], capture_output=True, text=True)
    return r.returncode == 0, r.stdout.strip()


# ---- the hook in sleh.c ----
HOOK = r"""
#pragma clang diagnostic ignored "-Wunused-function"
#include <stddef.h>
#include "pong_emulate27.h"
void *memcpy(void *d, const void *s, unsigned long n) { for (unsigned long i = 0; i < n; i++) ((volatile char *)d)[i] = ((const char *)s)[i]; return d; }
void *memset(void *d, int c, unsigned long n) { for (unsigned long i = 0; i < n; i++) ((volatile char *)d)[i] = (char)c; return d; }
typedef uint64_t user_addr_t, register_t;
typedef int64_t mach_exception_data_type_t;
typedef struct { uint64_t x[29], fp, lr, sp, pc; uint32_t cpsr, reserved; uint64_t far, esr; } arm_saved_state_t;
typedef struct { union { __uint128_t q[32]; } v; uint32_t fpsr, fpcr; } arm_neon_saved_state64_t, arm_neon_saved_state_t;
typedef struct thread { struct { arm_neon_saved_state_t *uNeon; uint64_t recover_esr, recover_far; } machine; } *thread_t;
struct hook { arm_saved_state_t s; arm_neon_saved_state_t n; uint64_t lo, hi, code[2]; uint32_t word, is27, handled, raised, prints, pad2; };
static struct hook *h;
static struct thread thread;
enum { KERN_INVALID_ADDRESS = 1, EXC_BAD_ACCESS = 1, ESR_EC_SHIFT = 26, ESR_EC_DABORT_EL0 = 0x24 };
#define ESR_EC_MASK (0x3full << 26)
#define PSR64_N (1u << 31)
#define PSR64_Z (1u << 30)
#define PSR64_C (1u << 29)
#define PSR64_V (1u << 28)
#define PSR64_IS_USER64(c) (((c) & 0x1f) == 0)
#define VM_USER_STRIP_TBI(v) ((v) & ~0xFF00000000000000ull)
#define __improbable(x) (x)
#define os_atomic_load(p, o) (*(p))
#define os_atomic_or_orig(p, v, o) (*(p) |= (v), *(p) & ~(v))
#define printf(...) (h->prints++)
#define exception_triage(e, c, count) do { h->raised = (e); h->code[0] = (uint64_t)(c)[0]; h->code[1] = (uint64_t)(c)[1]; return true; } while (0)
static thread_t current_thread(void) { return &thread; }
static bool pong_user_is_27(void) { return h->is27; }
static bool is_neon_saved_state64(arm_neon_saved_state_t *n) { return n != 0; }
static arm_neon_saved_state64_t *neon_state64(arm_neon_saved_state_t *n) { return n; }
/* like the kernel's: no tagged address, all 8 bytes or an error, the abort noted for the caller */
static int copyin(user_addr_t a, char *to, uint64_t size)
{
	if (a >= 0x458000000ull) return 14;
	if (a < h->lo || a > h->hi - size) { thread.machine.recover_esr = 0x25ull << 26 | 7; thread.machine.recover_far = a; to[0] = 1; return 14; }
	memcpy(to, (void *)a, size);
	return 0;
}
static uint64_t get_saved_state_reg(arm_saved_state_t *s, unsigned r) { return r < 29 ? s->x[r] : 0xbad; }
static uint64_t get_saved_state_fp(arm_saved_state_t *s) { return s->fp; }
static uint64_t get_saved_state_lr(arm_saved_state_t *s) { return s->lr; }
static uint64_t get_saved_state_sp(arm_saved_state_t *s) { return s->sp; }
static uint64_t get_saved_state_pc(arm_saved_state_t *s) { return s->pc; }
static uint32_t get_saved_state_cpsr(arm_saved_state_t *s) { return s->cpsr; }
static void set_user_saved_state_reg(arm_saved_state_t *s, unsigned r, register_t v) { if (r < 29) s->x[r] = v; else s->esr = 0xbad; }
static void set_saved_state_fp(arm_saved_state_t *s, register_t v) { s->fp = v; }
static void set_user_saved_state_lr(arm_saved_state_t *s, register_t v) { s->lr = v; }
static void set_saved_state_sp(arm_saved_state_t *s, register_t v) { s->sp = v; }
static void set_user_saved_state_pc(arm_saved_state_t *s, register_t v) { s->pc = v; }
static void add_user_saved_state_pc(arm_saved_state_t *s, int d) { s->pc += (unsigned long)d; }
static void set_user_saved_state_cpsr(arm_saved_state_t *s, uint32_t v) { s->cpsr = v; }
static void set_saved_state_esr(arm_saved_state_t *s, uint64_t v) { s->esr = v; }
static void set_saved_state_far(arm_saved_state_t *s, uint64_t v) { s->far = v; }
@SOURCE@
static bool hook(arm_saved_state_t *state, uint32_t instr) { @HOOK@ return false; }
void run_hook(struct hook *c, uint64_t count)
{
	for (; count; count--, c++) { h = c; thread.machine.uNeon = &c->n; thread.machine.recover_esr = ~0ull; c->handled = hook(&c->s, c->word); }
}
"""
HOOK_STATE = np.dtype([('x', 'u8', 32), ('pc', 'u8'), ('cpsr', 'u4'), ('reserved', 'u4'), ('far', 'u8'), ('esr', 'u8'), ('v', 'u8', 64),
                       ('fpsr', 'u4'), ('fpcr', 'u4'), ('npad', 'u8'), ('lo', 'u8'), ('hi', 'u8'), ('code', 'u8', 2), ('word', 'u4'), ('is27', 'u4'), ('handled', 'u4'),
                       ('raised', 'u4'), ('prints', 'u4'), ('pad2', 'u4'), ('end', 'u8')])
HOOK_PLANTED = [("set_saved_state_fp(state, (register_t)value);", "set_saved_state_fp(state, 0);"),
                ("gpr.x[29] = (uint64_t)get_saved_state_fp(state);", "gpr.x[29] = 0;"),
                ("~(uint32_t)(PSR64_N | PSR64_Z | PSR64_C | PSR64_V)", "~(uint32_t)(PSR64_N | PSR64_Z | PSR64_C)"),
                ("pong_emulate27_set_reg(state, instr & 31, result);", "set_user_saved_state_reg(state, instr & 31, result);"),
                ("if (r == 31) {", "if (r == 32) {"),
                ("VM_USER_STRIP_TBI(address)", "address"),
                ("(mach_exception_data_type_t)fault}", "0}"),
                ("pong_user_is_27() && ", ""),
                ("(uint64_t)ESR_EC_DABORT_EL0", "ESR_EC_DABORT_EL0"),
                ("thread->machine.recover_esr = 0;", "")]


def build_hook(tmp, change=None):
    sleh = open(os.path.join(TREE, 'osfmk/arm64/sleh.c'), encoding='utf-8').read()
    source = ''.join(take(sleh, f'static {name}(', '\n}\n') for name in ('int\npong_emulate27_load64', 'void\npong_emulate27_set_reg', 'bool\npong_emulate27'))
    text = HOOK.replace('@SOURCE@', source).replace('@HOOK@', take(sleh, '	if (PSR64_IS_USER64(get_saved_state_cpsr(state)) && pong_user_is_27()', '\n	}\n').replace('return;', 'return true;'))
    if change:
        assert text.count(change[0]) == 1, (text.count(change[0]), change)
        text = text.replace(*change)
    open(f'{tmp}/pong_emulate27.h', 'w').write(HEADER)
    return Cpu(UC_CPU_ARM64_A72, build(tmp, 'hook', text, '.c', 'armv8.2-a'))


def test_hook(emulator, native, words, rounds, seed=4):
    assert HOOK_STATE.fields['v'][1] == 288 and HOOK_STATE.itemsize == 880, HOOK_STATE.itemsize
    rng, uc, cases, want = np.random.default_rng(seed), native.uc, [], []
    mid, lo, hi = DATA + SIZE // 2, DATA + SIZE // 4, DATA + SIZE * 3 // 4
    uc.mem_write(lo, udf_words(rng, hi - lo))
    emulator.uc.mem_write(lo, bytes(uc.mem_read(lo, hi - lo)))
    vreg = [UC_ARM64_REG_V0 + i for i in range(32)]
    at = CODE + 0x200000

    def case(word):
        c = np.zeros(1, HOOK_STATE)
        c['x'] = [mid + 8 * int(x) for x in rng.integers(-4096, 4096, 32)]
        c['x'][0, 31] &= ~np.uint64(15)
        c['pc'], c['word'], c['is27'], c['lo'], c['hi'] = at, word, 1, lo, hi
        c['cpsr'] = int(rng.integers(0, 16)) << 28 | int(rng.integers(0, 2)) << 12          # NZCV, SSBS
        c['far'], c['esr'], c['reserved'], c['npad'] = 0x1111, 0x2222, 0x3333, 0x4444
        c['v'] = floats(rng, 32, 2, True).view('<u8').reshape(64) if rng.integers(0, 2) else floats(rng, 32, 4, False).view('<u8').reshape(64)
        c['fpcr'] = int(rng.integers(0, 16)) << 22
        c['fpsr'] = int(rng.choice([0, 0, 0x9f, 0x08000000]))
        return c

    def real(c):
        """what the instruction itself does"""
        g, w = c[0], c.copy()
        uc.mem_write(at, struct.pack('<I', int(g['word'])))
        uc.ctl_remove_cache(at, at + 4)
        for reg, v in zip(XREG + [UC_ARM64_REG_SP], g['x']):
            uc.reg_write(reg, int(v))
        for i in range(32):
            uc.reg_write(vreg[i], int(g['v'][2 * i]) | int(g['v'][2 * i + 1]) << 64)
        uc.reg_write(UC_ARM64_REG_NZCV, int(g['cpsr']) & 0xf0000000)
        uc.reg_write(UC_ARM64_REG_FPCR, int(g['fpcr']))
        uc.reg_write(UC_ARM64_REG_FPSR, int(g['fpsr']))
        uc.emu_start(at, 0, count=1)
        w['x'] = [uc.reg_read(r) for r in XREG + [UC_ARM64_REG_SP]]
        w['pc'] = uc.reg_read(UC_ARM64_REG_PC)
        w['cpsr'] = uc.reg_read(UC_ARM64_REG_NZCV) & 0xf0000000 | int(g['cpsr']) & 0x0fffffff
        for i in range(32):
            v = uc.reg_read(vreg[i])
            w['v'][0, 2 * i], w['v'][0, 2 * i + 1] = v & (1 << 64) - 1, v >> 64
        w['fpsr'] = uc.reg_read(UC_ARM64_REG_FPSR)
        w['handled'] = 1
        uc.reg_write(UC_ARM64_REG_FPCR, 0)
        return w

    for _ in range(rounds):
        todo = [w for w, plain in pac_words(rng) if w & 0xffe0fc00 != 0x9ac03000 and w not in (0xdac18bfe, 0xdac18ffe, 0xdac1bbfe, 0xdac1bffe)
                and not (plain is None and w >> 11 & 1 and w >> 5 & 31 == w & 31)]
        todo += words + [0x1e7e0000 | n << 5 | d for n in range(32) for d in (0, 7, 28, 29, 30, 31)]
        for word in todo:
            c = case(word)
            if word >> 10 == 0x1e7e0000 >> 10:
                bits = int(js_values(rng, 4)[-1 - int(rng.integers(0, 4))]) if rng.integers(0, 3) else struct.unpack('<Q', struct.pack('<d', float(rng.integers(-9, 9))))[0]
                if bits >> 52 & 0x7ff == 0 and bits << 1 & (1 << 64) - 1:
                    bits = 0            # flushed denormals are test_js's business
                c['v'][0, (word >> 5 & 31) * 2] = bits
            cases.append(c)
            want.append(real(c))
        # PACGA, all registers: the value that tools/pac27 computes
        for d, n, m in [(int(a), int(b), int(e)) for a, b, e in rng.integers(0, 32, (64, 3))]:
            c = case(0x9ac03000 | m << 16 | n << 5 | d)
            w, x = c.copy(), [int(v) for v in c['x'][0][:31]] + [0]
            if d != 31:
                w['x'][0, d] = x[n] ^ (x[m] >> 13 | x[m] << 51 & (1 << 64) - 1)
            w['pc'], w['handled'] = at + 4, 1
            cases.append(c); want.append(w)
        # LDRAA X3, [X9, #16]!: a tagged base, then unreadable, half readable, and beyond the user address space
        word = 0xf8200c00 | 2 << 12 | 9 << 5 | 3
        c = case(word); base = int(c['x'][0, 9]) | 0xab << 56; c['x'][0, 9] = base
        w = c.copy(); w['x'][0, 9] = base + 16; w['x'][0, 3] = struct.unpack('<Q', uc.mem_read((base & (1 << 56) - 1) + 16, 8))[0]
        w['pc'], w['handled'] = at + 4, 1
        cases.append(c); want.append(w)
        for base, aborts in ((lo - 4096, 1), (hi - 20, 1), (0xab << 56 | lo - 4096, 1), (0xffffff8000000000, 0), ((1 << 64) - 16, 1), ((1 << 64) - 8, 1)):
            c = case(word); c['x'][0, 9] = base; w = c.copy()
            address = base + 16 & (1 << 64) - 1
            w['handled'] = w['raised'] = 1; w['code'] = [1, address]
            if aborts:
                w['esr'], w['far'] = 0x24 << 26 | 7, address
            cases.append(c); want.append(w)
        # an 18.7 boot, a kernel or 32-bit frame, and other undefined words: refused, nothing changed
        for word in todo[::5] + [0, 0xe7ffdefe, 0xdac10800 | 1 << 13]:
            for is27, cpsr in ((0, 0), (1, 5), (1, 0x10)):
                c = case(word); c['is27'] = is27; c['cpsr'] = cpsr
                cases.append(c); want.append(c.copy())
        for word in (0, 0xe7ffdefe, 0xd4200000, 0x2e80e400, 0x6e40e400, 0x1e7e0400, 0x1e3e0000, 0xdac14400):
            c = case(word); cases.append(c); want.append(c.copy())
    cases, want = np.concatenate(cases), np.concatenate(want)
    got = np.concatenate([np.frombuffer(emulator.call('run_hook', cases[i:i + 1024].tobytes(), len(cases[i:i + 1024])), HOOK_STATE)
                          for i in range(0, len(cases), 1024)]).copy()
    prints = int(got['prints'].sum())
    got['prints'] = 0
    differ = got != want
    first = None
    if differ.any():
        i = int(np.argmax(differ))
        first = f'{int(cases[i]["word"]):#010x}: ' + ', '.join(f'{n} want {want[i][n]} got {got[i][n]}' for n in HOOK_STATE.names if not np.array_equal(want[i][n], got[i][n]))
    return len(cases), int(differ.sum()) + (prints != 3), first or (prints != 3 and f'{prints} log lines, not one per kind')


def main():
    quick = '--quick' in sys.argv
    failed = []

    def report(name, bad, text, first=None):
        print(f'{"FAILED" if bad else "ok"}  {name}: {text}', *([first] if first else []), sep='\n  ' if first else '', flush=True)
        if bad:
            failed.append(name)

    with tempfile.TemporaryDirectory() as tmp:
        def emulator(header):
            open(f'{tmp}/pong_emulate27.h', 'w').write(header)
            return Cpu(UC_CPU_ARM64_A72, build(tmp, 'harness', HARNESS, '.c', 'armv8.2-a'))

        image, stubs, words = fcma_stubs(tmp)
        native = Cpu(UC_CPU_ARM64_MAX, image)
        native_js = Cpu(UC_CPU_ARM64_MAX, build(tmp, 'js', JS_STUB, '.s', 'armv8.3-a'))
        plain = emulator(HEADER)

        # the emulating core must really refuse what it emulates
        for word in (words[0], 0x1e7e0041, 0x9ac23020):
            uc = Cpu(UC_CPU_ARM64_A72, ([(CODE, struct.pack('<I', word))], {})).uc
            try:
                uc.emu_start(CODE, CODE + 4, count=1)
                report('control', True, f'{word:#010x} did not trap on the A72')
            except UcError:
                pass

        table = decode_table()
        n, bad, first = test_decode(plain, table)
        report('decoder against LLVM', bad, f'{n} words, {int((table[1] != 0).sum())} of them to be emulated, {bad} differences', first)
        n, bad, first = test_fcma(plain, native, stubs, words, 256 if quick else 3000)
        report('FCADD and FCMLA', bad, f'{len(stubs)} instructions x 16 FPCR modes, {n} vectors, {bad} differences', first)
        n, bad, first, flushed = test_js(plain, native_js, 4000 if quick else 60000)
        report('FJCVTZS', bad, f'{n} conversions, {bad} differences ({flushed} flushed positive denormals judged by the Arm pseudocode, where this QEMU sets Z)', first)
        n, bad, first, own = test_pac(plain, native, 1 if quick else 8)
        report('PAC', bad, f'{n} instructions ({own} also against the real instruction), {bad} differences', first)
        n, bad, first = test_hook(build_hook(tmp), native, words, 1 if quick else 8)
        report('the hook in sleh.c', bad, f'{n} exceptions, {bad} differences', first)
        good, text = test_timebase(tmp)
        report('timebase', not good, f'{text} checks')

        found = 0
        for old, new, kind in PLANTED:
            assert HEADER.count(old) == 1, old
            broken = emulator(HEADER.replace(old, new).replace('-Werror', ''))
            bad = {'fcma': lambda: test_fcma(broken, native, stubs, words, 64)[1], 'js': lambda: test_js(broken, native_js, 1000)[1],
                   'pac': lambda: test_pac(broken, native, 1)[1], 'decode': lambda: test_decode(broken, table)[1]}[kind]()
            found += bad > 0
            if not bad:
                print('  not found:', old)
        for change in TIMEBASE_PLANTED:
            good, _ = test_timebase(tmp, change)
            found += not good
            if good:
                print('  not found:', change)
        for change in HOOK_PLANTED:
            bad = test_hook(build_hook(tmp, change), native, words, 1)[1]
            found += bad > 0
            if not bad:
                print('  not found:', change)
        total = len(PLANTED) + len(TIMEBASE_PLANTED) + len(HOOK_PLANTED)
        report('planted errors', found != total, f'{found} of {total} found')
    print('FAILED: ' + ', '.join(failed) if failed else 'all passed')
    return bool(failed)


if __name__ == '__main__':
    sys.exit(main())
