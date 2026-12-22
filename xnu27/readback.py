#!/usr/bin/env python3
"""Read a CI-built kernel back: what stage `full` must contain, looked up in the file and not in the build log.

  readback.py --kernel <mach.development.pong>

Items: no undefined name; the T970 entry points and classes; no pointer-authentication instruction outside the hint
space (each one is an undefined instruction on this CPU); kalloc.c reads the __macho_list index of the native
prelink; vm_shared_region_slide_part_v5() stores rebased pointers that carry the authentication bit.

The scanner is first run on a copy with one instruction of each kind planted in it. A stage `base` kernel is the
control for the rest: it has to fail on the entry points, the classes and the slide.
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
    kernel = Kernel(parser.parse_args().kernel.read_bytes())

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
    ]
    for text, good, detail in results:
        print('PASS' if good else 'FAIL', text, detail or '')
    return 0 if all(good for _, good, _ in results) else 1


if __name__ == '__main__':
    sys.exit(main())
