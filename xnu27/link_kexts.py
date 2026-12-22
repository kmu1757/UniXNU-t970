#!/usr/bin/env python3
"""Link the 14 arm64 kexts of the 22H374 kernelcache to a CI-built kernel and list every name it lacks.

  link_kexts.py --kernel <mach.development.pong> --prelinked <decompressed kernelcache> [--output <image>]

Uses plan() and emit() of kits/NativePrelink unchanged. Those stop at the first kernel name they cannot bind; here
all of them are collected, with the kexts that want them. The rest of emit() (segment placement, sparse index, Mach-O
rewrite) still runs with a placeholder address, so a layout problem shows up in the same run.

Exit 0: every pointer bound. 1: names missing. 2: the link cannot be made at all, or the control failed.
The image is written only on exit 0. It holds Apple code: --output inside this repository is refused.
A successful link is a statement about names and layout. It says nothing about ABI or booting.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'kits/NativePrelink'))
import emit_prelink  # noqa: E402
import native_prelink  # noqa: E402

# Same request as the 18.7 images that boot on the device.
FIXED_BASE = 0xfffffff00b000000  # configs/storage-seed-22H374.json "fixed"
ROOTS = ['com.apple.kec.corecrypto', 'com.apple.filesystems.apfs', 'com.apple.kec.Compression',
         'com.apple.AppleFSCompression.AppleFSCompressionTypeZlib']
# Linked so that their exports resolve; the native kernel has these roles, so they are not started.
LIBRARY_ONLY = {'com.apple.driver.AppleARMWatchdogTimer', 'com.apple.driver.AppleARMPlatform',
                'com.apple.driver.ApplePMGR', 'com.apple.driver.AppleEffaceableStorage',
                'com.apple.driver.AppleMobileFileIntegrity'}
# Its only personality waits for an AES accelerator this board does not have. The kext itself stays.
NO_PERSONALITY = {'com.apple.security.AppleImage4'}
KEXTS = 14
PLANTED = '_vnode_getattr'  # apfs and AppleImage4 want it; hidden from a copy of the kernel to prove a gap is seen


def strip_personalities(blob):
    value = native_prelink.unserialize_xml(blob)
    for entry in value.get('_PrelinkInfoDictionary', []):
        if entry.get('CFBundleIdentifier') in NO_PERSONALITY:
            entry.pop('IOKitPersonalities', None)
    return value


def link(native, original):
    """Return (image, report, missing); missing is [{names, candidates, target, pointers: {kext: count}}]."""
    segments = native_prelink.macho(original)['segments']
    slide = FIXED_BASE - min(s['va'] for s in segments if s['name'] in emit_prelink.COALESCED and s['size'])
    placeholder = next(s['va'] for s in native_prelink.macho(native)['segments'] if s['name'] == '__TEXT')
    unbound = {}
    strict = native_prelink.unique_kernel_binding

    def collect(address, original_exports, native_by_name):
        try:
            return strict(address, original_exports, native_by_name)
        except ValueError:
            names = original_exports.get(address, [])
            unbound[address] = {'names': names, 'target': address, 'candidates':
                                sorted({new for name in names for new in native_by_name.get(name, ())})}
            return placeholder

    saved = emit_prelink.unserialize_xml
    native_prelink.unique_kernel_binding, emit_prelink.unserialize_xml = collect, strip_personalities
    try:
        closure = native_prelink.plan(native, original, ROOTS, slide, verify_images=False)
        image, report = emit_prelink.emit(native, original, ROOTS, slide, verify_images=False,
                                          library_only_components=LIBRARY_ONLY & set(closure['components']))
    finally:
        native_prelink.unique_kernel_binding, emit_prelink.unserialize_xml = strict, saved
    for address, item in unbound.items():
        item['pointers'] = dict(Counter(b['module'] for b in report['bindings']
                                        if b['kind'] == 'kernel' and b['target'] == address))
    return image, report, sorted(unbound.values(), key=lambda item: (item['names'], item['target']))


def gap_is_seen(native, original):
    name = b'\0' + PLANTED.encode() + b'\0'
    if native.count(name) != 1:
        return False
    missing = link(native.replace(name, name.replace(b'_', b'~', 1)), original)[2]
    return PLANTED in [name for item in missing for name in item['names']]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--kernel', required=True, type=Path)
    parser.add_argument('--prelinked', required=True, type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.output:
        if args.output.resolve().is_relative_to(REPO):
            parser.error('--output is inside the public repository')
        if args.output.exists():
            parser.error('--output exists')
    native = args.kernel.read_bytes()
    original = native_prelink.arm64_image(args.prelinked.read_bytes())
    try:
        image, report, missing = link(native, original)
        control = gap_is_seen(native, original)
    except (ValueError, StopIteration) as error:
        print(f'LINK IMPOSSIBLE: {error!r}')
        return 2

    kexts = report['components'] + report['codeless_components']
    print(f'kexts: {len(kexts)}/{KEXTS}')
    wanted = Counter()
    for binding in report['bindings']:
        if binding['kind'] == 'kernel':
            wanted[binding['module']] += 1
    distinct = {b['target'] for b in report['bindings'] if b['kind'] == 'kernel'}
    for kext in kexts:
        lost = sum(kext in item['pointers'] for item in missing)
        print(f'  {kext}: {wanted[kext]} kernel pointers, {lost} names missing')
    print(f'pointers: {report["pointer_counts"]}, distinct kernel targets: {len(distinct)}')
    print(f'MISSING NAMES: {len(missing)}')
    for item in missing:
        why = 'absent' if not item['candidates'] else f'{len(item["candidates"])} different addresses'
        users = ', '.join(f'{kext} x{count}' for kext, count in sorted(item['pointers'].items()))
        print(f'  {" = ".join(item["names"]) or hex(item["target"])} [{why}] <- {users}')
    print(f'control: {PLANTED} hidden from a copy is {"reported" if control else "NOT REPORTED"}')
    if len(kexts) != KEXTS or not control:
        print('NO RESULT: unexpected kext set or failed control')
        return 2
    if missing:
        return 1
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_bytes(image)
        args.output.with_suffix('.json').write_text(json.dumps(report, indent=2) + '\n')
        print(f'wrote {len(image)} bytes')
    return 0


if __name__ == '__main__':
    sys.exit(main())
