#!/usr/bin/env python3
"""Read a CI-built kernel back: what stage `full` must contain, looked up in the file and not in the build log.

  readback.py --kernel <mach.development.pong> [--control <the same of a commit before the 27 requests, up to 636eabe>]

Items: no undefined name; the T970 entry points and classes; no pointer-authentication instruction outside the hint
space (each one is an undefined instruction on this CPU); kalloc.c reads the __macho_list index of the native
prelink; vm_shared_region_slide_part_v5() stores rebased pointers that carry the authentication bit; the code for the
27 user space is there (USER27), and the string that must never reach its dyld is not.

The scanner is first run on a copy with one instruction of each kind planted in it. A stage `base` kernel is the
control for the rest: it has to fail on the entry points, the classes and the slide. With --control, every USER27 item
must be missing from that older kernel, or the item proves nothing.
Exit 0: every item passes. It says nothing about booting.
"""
import argparse
from array import array
from pathlib import Path
import struct
import sys

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'kits/NativePrelink'))
from native_prelink import macho  # noqa: E402

SYMBOLS = ['_pong_fts_init', '_pong_spen_init', '_pong_pogo_init', '_pong_buttons_init', '_pong_usb_ctl_init',
           '_pong_cpu_perf_init', '_native_pong_ui_services_start', '_native_pong_ufs_volume_device',
           '_kalloc_sparse_prelink_index_version']
# MiniIOMobileFramebuffer.cpp defines the classes under the names that user space matches.
CLASSES = ['NativeUfs', 'PongUfsBlock', 'ArmCpu', 'ArmDTPlatform', 'MiniIOSurface', 'IOMobileFramebuffer', 'T970Audio']
PAC = {  # name: (mask, value, an instruction to plant)
    'pac/aut/xpac': (0xFFFF0000, 0xDAC10000, 0xDAC10020),
    'pacga': (0xFFE0FC00, 0x9AC03000, 0x9AC33041),
    'braa/blraa/retaa/eretaa': (0xFE1FF800, 0xD61F0800, 0xD65F0BFF),
    'ldraa/ldrab': (0xFF200400, 0xF8200400, 0xF8200441),
    'key register': (0xFFDFFC00, 0xD5182000, None),  # S3_0_C2_C1..C3, told from TTBR (CRm 0) below
}


def scan(words):
    found = dict.fromkeys(PAC, 0)
    for word in words:
        top = word >> 24
        if top == 0xDA or top == 0x9A or top == 0xF8 or 0xD6 <= top <= 0xD7:
            for name in ('pac/aut/xpac', 'pacga', 'braa/blraa/retaa/eretaa', 'ldraa/ldrab'):
                mask, value, _ = PAC[name]
                found[name] += word & mask == value
        elif word & 0xFFDFF000 == 0xD5182000 and 1 <= word >> 8 & 15 <= 3:
            found['key register'] += 1
    return found


SYSCTLS = ['_security_mac_lockdown_mode_state_public', '_security_mac_amfi_developer_mode_status',
           '_security_mac_amfi_developer_mode_resolved', '_security_mac_amfi_restricted_execution_mode_status',
           '_security_mac_sandbox_sentinel', '_kern_monotonicclock_usecs', '_kern_monotonicclock_rate_usecs',
           '_kern_monotoniclock_offset_usecs']
FB_CLIENT = '__ZN29IOMobileFramebufferUserClient14externalMethodEjP25IOExternalMethodArgumentsP24IOExternalMethodDispatch' \
            'P8OSObjectPv'
SURFACE_TRAPS = '__ZN23IOSurfaceRootUserClient24getTargetAndTrapForIndexEPP9IOServicej'
FP_OPS = {0x4E20D400, 0x4E60D400, 0x4E20CC00, 0x4E60CC00}  # fadd 4s and 2d, fmla 4s and 2d
ROR13 = 0xCAC03400  # eor x?, x?, x?, ror #13: what PACGA stands for
IS_27 = '_pong_user_is_27'
SURFACE_METHOD = '__ZN23IOSurfaceRootUserClient18pongExternalMethodEjP25IOExternalMethodArguments' \
                 'P24IOExternalMethodDispatchP8OSObjectPv'
WIFI_EVENT = '__ZN12_GLOBAL__N_115on_connect_doneEi'
USER27 = [  # (what, test); a KeyError is a function or table that is not there
    ('arm64e programs are graded', lambda k: '_pong_accepts_arm64e' in k.calls('_ml_grade_binary')),
    ('launchd drops the region of our init', lambda k: '_vm_shared_region_pivot' in k.calls('_exec_mach_imgact')),
    ('ptrauth_disabled=1 for dyld', lambda k: b'ptrauth_disabled=1' in k.strings('_exec_add_apple_strings')),
    ('spawn attributes of 0xf8 and 0x100', lambda k: {0xF8, 0x100, 0xC8} <= k.constants('_posix_spawn')),
    # vm_shared_region_create() is inlined
    ('shared region of 8 GiB in 27', lambda k: 0x200000000 in k.constants('_vm_shared_region_lookup')
     and IS_27 in k.calls('_vm_shared_region_lookup')),
    ('region layout beside ENOMEM', lambda k: 0x3000000000008 in k.constants('_shared_region_check_np')
     and IS_27 in k.calls('_shared_region_check_np')),
    (f'{len(SYSCTLS)} sysctls', lambda k: all('_sysctl_' + name in k.names for name in SYSCTLS)),
    ('emulated instructions, 27 only', lambda k: IS_27 in k.calls('_handle_uncategorized') and
     FP_OPS | {ROR13} <= {w & 0xFFE0FC00 for w in k.function('_handle_uncategorized')[1]}),
    ('swap requests of 0x514 and 0x830', lambda k: {0x514, 0x830} <= k.constants(FB_CLIENT)),
    ('surface attachments of both releases', lambda k: k.table('__ZL21kSurfaceAttachments18', 4) == (0x90, 0x30, 0x74, 18)
     and k.table('__ZL21kSurfaceAttachments27', 4) == (0xA0, 0x34, 0x84, 22)),
    ('10 surface traps, 13 in 27', lambda k: {10, 13} <= k.constants(SURFACE_TRAPS) and IS_27 in k.calls(SURFACE_TRAPS)),
    ('timebase-hz, and 1/1 without it', lambda k: b'timebase-hz' in k.strings('_pe_identify_machine') and
     k.table('_ml_timebase_scale_num', 1) == k.table('_ml_timebase_scale_den', 1) == (1,)),
    ('storage class and app data requests refused', lambda k: {87, 89, 2, 45} <= k.constants('_minisandbox_policy_syscall')),
    ('empty transaction lists, 27 only', lambda k: 58 in k.constants(SURFACE_METHOD) and IS_27 in k.calls(SURFACE_METHOD)),
    ('association done with 0x21c zeros, 27 only', lambda k: 0x21C in k.constants(WIFI_EVENT) and IS_27 in k.calls(WIFI_EVENT)),
    ('idle tick in absolute time', lambda k: '_nanoseconds_to_absolutetime' in k.calls('__ZL16armcpuIdleNotifyPviPy')),
]


def has(kernel, test):
    try:
        return bool(test(kernel))
    except KeyError:
        return False


class Kernel:
    def __init__(self, data):
        self.data, self.segments = data, macho(data)['segments']
        at = next(offset for command, offset, _ in macho(data)['commands'] if command == 2)
        symoff, count, stroff, _ = struct.unpack_from('<4I', data, at + 8)
        self.names, self.undefined = {}, []
        for strx, kind, _, _, value in struct.iter_unpack('<IBBHQ', data[symoff:symoff + 16 * count]):
            if kind & 0xe0:
                continue
            name = data[stroff + strx:data.index(b'\0', stroff + strx)].decode()
            if kind & 0xe:
                self.names[name] = value
            else:
                self.undefined.append(name)
        self.starts = sorted(set(self.names.values()))

    def offset(self, address):
        return next((s['fileoff'] + address - s['va'] for s in self.segments
                     if s['va'] <= address < s['va'] + s['filesize']), None)

    def words(self, address, size):
        at = self.offset(address)
        return array('I', self.data[at:at + size // 4 * 4])

    def code(self):
        for segment in self.segments:
            if segment['initprot'] & 4:
                for section in segment['sections']:
                    if section['size']:
                        yield from self.words(section['va'], section['size'])

    def function(self, name):
        start = self.names[name]
        return start, self.words(start, next(a for a in self.starts if a > start) - start)

    def calls(self, name):
        """Names a function branches to, tail calls included."""
        start, words = self.function(name)
        targets = {start + 4 * (i + (w & 0x1FFFFFF) - (w & 0x2000000)) for i, w in enumerate(words) if w & 0x7C000000 == 0x14000000}
        return {n for n, address in self.names.items() if address in targets}

    def constants(self, name):
        """What the function puts together with movz + movk or compares with (cmp #imm). Not the bit masks of orr."""
        found, registers = set(), {}
        for w in self.function(name)[1]:
            shift, value, rd = (w >> 21 & 3) * 16, w >> 5 & 0xFFFF, w & 31
            if w & 0x7F800000 == 0x52800000:
                registers[rd] = value << shift
            elif w & 0x7F800000 == 0x72800000 and rd in registers:
                registers[rd] = registers[rd] & ~(0xFFFF << shift) | value << shift
            elif w & 0x7F80001F == 0x7100001F:
                found.add((w >> 10 & 0xFFF) << (w >> 22 & 1) * 12)
                continue
            else:
                continue
            found.add(registers[rd])
        return found

    def table(self, name, count):
        return struct.unpack_from(f'<{count}I', self.data, self.offset(self.names[name]))

    def strings(self, name):
        """What stands, up to a NUL, at each address the function forms with adrp + add."""
        start, words = self.function(name)
        for i, word in enumerate(words[:-1]):
            add = words[i + 1]
            if word & 0x9F000000 != 0x90000000 or add & 0xFFC00000 != 0x91000000 or add >> 5 & 31 != word & 31:
                continue
            page = (word >> 5 & 0x7FFFF) << 2 | word >> 29 & 3
            page -= (page & 1 << 20) << 1
            at = self.offset((start + 4 * i & ~0xFFF) + (page << 12) + (add >> 10 & 0xFFF))
            if at is not None:  # zero-fill data has no bytes in the file
                yield self.data[at:self.data.index(b'\0', at)]


def slide_stores_signed(kernel):
    """The part of the loop that stores must not be skipped on bit 63 (authenticated); without the #else in
    vm_shared_region.c the compiler emits exactly that branch. Eight byte stores or one 64-bit store must exist."""
    _, words = kernel.function('_vm_shared_region_slide_part_v5')
    skips = sum(w & 0xFEF80000 == 0xB6F80000 for w in words)                     # tbz/tbnz x?, #63
    stores = sum(w & 0xFFC00000 == 0x39000000 or w & 0xFFE00C00 == 0x38000C00 for w in words)  # strb
    wide = sum(w & 0xFFC00000 == 0xF9000000 for w in words)                       # str x
    return not skips and (stores >= 8 or wide >= 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--kernel', required=True, type=Path)
    parser.add_argument('--control', type=Path)
    args = parser.parse_args()
    kernel = Kernel(args.kernel.read_bytes())

    code = array('I', kernel.code())
    planted = [plant for _, _, plant in PAC.values() if plant] + [0xD5182100]  # msr APIAKeyLo_EL1, x0
    control = scan(list(code[:1000]) + planted)
    found = scan(code)
    absent = [s for s in SYMBOLS if s not in kernel.names]
    classes = [c for c in CLASSES if f'__ZN{len(c)}{c}10gMetaClassE' not in kernel.names]
    results = [
        ('scanner sees each planted instruction', all(n == 1 for n in control.values()), control),
        (f'undefined names, of {len(kernel.names)}', not kernel.undefined, kernel.undefined[:10]),
        (f'{len(SYMBOLS)} entry points', not absent, absent),
        (f'{len(CLASSES)} classes', not classes, classes),
        (f'trapping PAC instructions in {len(code)} words', not any(found.values()), found),
        ('kalloc reads __macho_list', b'__macho_list' in kernel.strings('_kalloc_type_view_parse'), ''),
        ('slide_part_v5 stores authenticated pointers', slide_stores_signed(kernel), ''),
        ('dyld_hw_tpro is nowhere, ptrauth_disabled=1 is', b'dyld_hw_tpro' not in kernel.data and
         b'\0ptrauth_disabled=1\0' in kernel.data, ''),
    ] + [('27: ' + what, has(kernel, test), '') for what, test in USER27]
    if args.control:
        older = Kernel(args.control.read_bytes())
        there = [what for what, test in USER27 if has(older, test)]
        results.append((f'control lacks all {len(USER27)} of the 27 items', not there, there))
    for text, good, detail in results:
        print('PASS' if good else 'FAIL', text, detail or '')
    return 0 if all(good for _, good, _ in results) else 1


if __name__ == '__main__':
    sys.exit(main())
