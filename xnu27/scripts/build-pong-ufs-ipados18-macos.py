#!/usr/bin/env python3
"""Compile the Pong UFS transport and optional diagnostics."""
import hashlib
import argparse
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
from pong_native_inputs import build_env

DEVICE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DEVICE / 'scripts'))
import pong_paths
DEFAULT_TREE = pong_paths.build_tree(name='Pong-iPadOS18-native')
DEVELOPER = pong_paths.developer_dir()


def patch_native_ufs_for_t970(ufs_source: Path):
    try:
        import patch_native_ufs_t970
    except ImportError:
        for p in [Path(__file__).resolve().parent, Path(__file__).resolve().parents[1] / 'scripts', Path(__file__).resolve().parents[3] / 'scripts']:
            if p.exists() and str(p) not in sys.path:
                sys.path.insert(0, str(p))
        import patch_native_ufs_t970
    patch_native_ufs_t970.patch_native_ufs(ufs_source)
    # xnu27: a bad extent table must not turn into reads and writes of other files' blocks
    import ufs_extents_27
    ufs_extents_27.refuse_bad_extent_tables(ufs_source)

# IOStorageFamily-323 sources linked into the image when PONG_STORAGE_BINDING=self, plus the
# registration glue. Everything else in that repository either is DriverKit support
# (IOUserBlockStorageDevice, which needs iig-generated headers) or a partition scheme the
# Pong disks do not use (Apple, FDisk, AppleLabel).
STORAGE_FAMILY_SOURCES = ['IOStorage', 'IOMedia', 'IOBlockStorageDriver', 'IOMediaBSDClient',
                          'IOPartitionScheme', 'IOFilterScheme', 'IOGUIDPartitionScheme']


def compile_storage_family(command, out, env):
    """Compile the family; try every file and report all failures together, because a CI
    round trip is long and a second error should not wait behind the first."""
    family = pong_paths.storage_headers()
    patched = out / 'storage-family'
    patched.mkdir(parents=True, exist_ok=True)
    flags = [f for f in command[:command.index('-c')] if f not in ('-Wall', '-Wextra', '-Werror')]
    # IOPerfControl.h is not among the installed Kernel.framework headers of this tree; the
    # XNU source has it (it only needs IOService.h, kern/bits.h and OSPtr.h). IOMediaBSDClient
    # still uses 'register', which C++17 rejects as an error by default.
    xnu_iokit = out.parent.parent / '.cache/xnu-work/iokit'
    flags += ['-w', '-Wno-register', '-Wno-error', '-I' + str(family), '-I' + str(patched), '-I' + str(xnu_iokit)]
    jobs = []
    for name in STORAGE_FAMILY_SOURCES:
        source = family / (name + '.cpp')
        text = source.read_text(encoding='utf-8')
        if name == 'IOBlockStorageDriver':
            # The DriverKit user block device needs iig-generated headers and has no
            # provider here: this driver only ever sits on PongUfsBlock.
            for old, new in (('#include "IOUserBlockStorageDevice_kext.h"\n', ''),
                             ('OSDynamicCast(IOUserBlockStorageDevice, provider)', 'NULL'),
                             ('_perfControlClient = _userBlockStorageDevice->getPerfControlClient();',
                              '_perfControlClient = NULL;')):
                assert text.count(old) == 1, 'IOBlockStorageDriver.cpp anchor not found: ' + old
                text = text.replace(old, new)
            source = patched / (name + '.cpp')
            source.write_text(text, encoding='utf-8')
        jobs.append((name, source))
    jobs.append(('PongStorageFamily', DEVICE / 'drivers/PongStorageFamily.cpp'))
    objects, failures = [], []
    for name, source in jobs:
        obj = out / (name + '.o')
        result = subprocess.run(flags + ['-c', str(source), '-o', str(obj)], capture_output=True, text=True, env=env)
        (out / (name + '-build.log')).write_text(result.stdout + result.stderr)
        if result.returncode:
            errors = [line for line in (result.stderr + result.stdout).splitlines() if 'error:' in line]
            failures.append((name, errors[:12] or [result.stderr[-400:]]))
            continue
        subprocess.run(['xcrun', 'strip', '-S', str(obj)], check=True, env=env)
        objects.append(obj)
    if failures:
        for name, errors in failures:
            print('IOStorageFamily %s.cpp failed:' % name, file=sys.stderr)
            for line in errors:
                print('   ' + line, file=sys.stderr)
        raise SystemExit('%d of %d IOStorageFamily sources failed to compile' % (len(failures), len(jobs)))
    return objects


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tree', type=Path, default=DEFAULT_TREE,
                        help='XNU build tree whose Darwin 24 kernel headers should be used')
    parser.add_argument('--skip-image-verification', action='store_true',
                        help='compile/link without source or archive digests')
    args = parser.parse_args()
    tree = args.tree.resolve()
    if platform.system() != 'Darwin' or platform.machine() != 'x86_64':
        raise SystemExit('This continuation uses the Intel macOS toolchain')
    out = tree / 'build/native-ufs'
    out.mkdir(parents=True, exist_ok=True)
    subprocess.run([os.sys.executable, str(DEVICE/'scripts/prepare-ipados18-storage.py'), '--tree', str(tree)],check=True)
    ufs_source = DEVICE / 'drivers/NativeUfs'
    patch_native_ufs_for_t970(ufs_source)
    source = DEVICE / 'drivers/NativeUfs/NativeUfs.cpp'
    framework = tree / '.cache/fakeroot/System/Library/Frameworks/Kernel.framework/Versions/A'
    env = build_env()
    sdk = subprocess.check_output(
        ['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], text=True, env=env).strip()
    obj = out / 'NativeUfs.o'
    binding = os.environ.get('PONG_STORAGE_BINDING', 'self')
    if binding not in ('self', 'original'):
        raise SystemExit('PONG_STORAGE_BINDING must be self or original')
    trace_enabled = env.get('XNU_PONG_EARLY_TRACE') == '1' if 'XNU_PONG_EARLY_TRACE' in env else (
        'CONFIG_XNU_PONG_EARLY_TRACE=y' in (DEVICE / 'configs/pong_ipados18_defconfig').read_text().splitlines())
    command = ['xcrun', '--sdk', 'iphoneos', 'clang++', '-target', 'arm64-apple-ios18.0',
        '-isysroot', sdk, '-mkernel', '-ffreestanding', '-fno-builtin', '-fno-exceptions',
        '-fno-rtti', '-fno-stack-check', '-std=gnu++17', '-fblocks', '-O2',
        '-DKERNEL=1', '-DKERNEL_PRIVATE=1', '-DXNU_KERNEL_PRIVATE=1',
        '-DXNU_PONG_EARLY_TRACE=' + str(int(trace_enabled)),
        '-DXNU_PONG_SELF_STORAGE=' + str(int(binding == 'self')),
        '-DXNU_PONG_UFS_DATA=' + str(int('CONFIG_XNU_OWNER_DATA_UFS=y' in (DEVICE/'configs/pong_ipados18_defconfig').read_text().splitlines())),
        '-I' + str(DEVICE / 'mac-build/storage-abi18/include'),
        '-I' + str(tree / '.cache/xnu-work/EXTERNAL_HEADERS'),
        '-I' + str(framework / 'PrivateHeaders'), '-I' + str(framework / 'Headers'),
        '-Wall', '-Wextra', '-Werror', '-Wno-deprecated-declarations',
        # xnu27: the allocation macros of the 12377 headers (IOLib.h, OSValueObject.h, zalloc.h) use these.
        '-Wno-c99-designator', '-Wno-reorder-init-list',
        '-Wno-unused-parameter', '-c', str(source), '-o', str(obj)]
    result = subprocess.run(command, capture_output=True, text=True, env=env)
    (out / 'build.log').write_text(result.stdout + result.stderr)
    if result.returncode:
        raise SystemExit(result.stderr)
    transport = out / 'PongUfsTransport.o'
    command[command.index(str(source))] = str(source.with_name('PongUfsTransport.cpp'))
    command[-1] = str(transport)
    result = subprocess.run(command, capture_output=True, text=True, env=env)
    (out / 'transport-build.log').write_text(result.stdout + result.stderr)
    if result.returncode:
        raise SystemExit(result.stderr)
    # PONG_STORAGE_BINDING picks where IOBlockStorageDevice (the base class of
    # PongUfsBlock) comes from. 'self' compiles IOStorageFamily-323's own
    # IOBlockStorageDevice.cpp into this archive; it is the only choice that works
    # in an image without Apple's kernelcache merged in. 'original' binds to the
    # Apple 22H374 addresses, which exist only in the locally prelinked image.
    subprocess.run([str(Path(os.sys.executable)), str(DEVICE / 'scripts/bind-ipados18-storage.py'),
                    '--object', str(transport), '--output', str(out), '--mode', binding], check=True, env=env)
    if binding == 'original':
        base_objects = [out / 'original-bindings.o']
    else:
        # prepare-ipados18-storage.py compiled this exact source with these headers
        # to read the vtable layout; strip its debug info and link that object.
        reference = DEVICE / 'mac-build/storage-abi18/reference.o'
        base_object = out / 'IOBlockStorageDevice.o'
        shutil.copyfile(reference, base_object)
        subprocess.run(['xcrun', 'strip', '-S', str(base_object)], check=True, env=env)
        base_objects = [base_object] + compile_storage_family(command, out, env)
    archive = out / 'libNativeUfs.a'
    archive.unlink(missing_ok=True)
    subprocess.run(['xcrun', 'libtool', '-static', '-o', str(archive), str(obj), str(transport)] + [str(o) for o in base_objects],
                   check=True, env=env)
    report = {
        'host': platform.machine(), 'target': 'arm64-apple-ios18.0',
        'build_tree': str(tree),
        'source': str(source),
        'image_verification': 'skipped by request' if args.skip_image_verification else 'digest recorded',
        'storage_binding': binding, 'read_write_capable': True, 'runtime_write_arg': 'pong_ufs_readwrite=1',
        'write_scope': 'declared SHNGROOT OS/SystemOS/Data windows; each mount retains its own flags',
        'storage_commands': ['NOP', 'READ ATTRIBUTE', 'START STOP ACTIVE', 'TEST UNIT READY', 'READ CAPACITY', 'READ(10)', 'WRITE(10) FUA', 'SYNCHRONIZE CACHE(10)'],
        'smmu_writes': 'exclusive UFS SID 0xe0 only after queue stop',
        'optional_probes_default': 'off',
        'board': 'Nothing Phone (2) Pong / SM8475',
        'ufs_hc': '0x01d84000/0x3000', 'gcc_ufs_page': '0x00187000/0x1000',
        'stream_id': '0xe0', 'hardware_tested': False,
        'smmu_owned_context_banks': 78, 'smmu_owned_match_groups': 120,
    }
    if not args.skip_image_verification:
        report['source_sha256'] = hashlib.sha256(source.read_bytes()).hexdigest()
        report['sources_sha256'] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                                   for p in sorted(source.parent.iterdir()) if p.suffix in ('.h', '.cpp')}
        report['archive_sha256'] = hashlib.sha256(archive.read_bytes()).hexdigest()
    (out / 'build-report.json').write_text(json.dumps(report, indent=2) + '\n')
    export = DEVICE / 'mac-build/native-ufs'
    export.mkdir(parents=True, exist_ok=True)
    for name in ('libNativeUfs.a', 'build-report.json', 'build.log', 'bindings.json', 'transport-build.log'):
        shutil.copyfile(out / name, export / name)
    print('Compiled Pong NativeUfs read/write path (boot-arg gated):', archive)


if __name__ == '__main__':
    main()