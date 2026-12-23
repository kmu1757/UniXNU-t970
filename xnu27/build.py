#!/usr/bin/env python3
"""Build the xnu-12377 kernel for the stage named in STAGE, reusing the 18.7 build scripts unchanged.

  build.py --work <dir outside this checkout> [--stage base|tree|full] [--jobs N] [--prepare-only]

In --work: source/ is the overlay of this checkout (build-with-runtime.py --overlay-only, then xnu27/scripts/*
on top), tree/ is the build tree with refer/<pinned sources> and patches/xnu/. The kernel ends up at
tree/build/xnu/ios-obj/DEVELOPMENT_ARM64_PONG/mach.development.pong.
"""
import argparse
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import uuid

import check

HERE = check.HERE
REPO = HERE.parent
KERNEL = 'build/xnu/ios-obj/DEVELOPMENT_ARM64_PONG/mach.development.pong'
TREE_SCRIPTS = ('build-xnu-ipados18.sh', 'build-firehose.sh', 'prepare-xnu-source.py')
TAG_PREFIX = {'xnu': 'XNU', 'libplatform': 'LIBPLATFORM', 'libdispatch': 'LIBDISPATCH',
              'AvailabilityVersions': 'AVAILABILITYVERSIONS'}


def new_file_patch(group):
    """The group's files/ as one patch: the build script resets its XNU checkout and then only applies patches."""
    out = []
    for path in group['new']:
        lines = (HERE / 'files' / path).read_bytes().split(b'\n')
        ended = lines[-1] == b''
        if ended:
            lines.pop()
        name = path.encode()
        out.append(b'diff --git a/%s b/%s\nnew file mode 100644\n--- /dev/null\n+++ b/%s\n@@ -0,0 +1,%d @@\n'
                   % (name, name, name, len(lines)) + b''.join(b'+' + line + b'\n' for line in lines)
                   + (b'' if ended else b'\\ No newline at end of file\n'))
    return b''.join(out)


def stage_patches(data, stage, destination):
    shutil.rmtree(destination, ignore_errors=True)
    destination.mkdir(parents=True)
    for patch in (HERE / 'base').glob('*.patch'):
        shutil.copyfile(patch, destination / patch.name)
    for name in check.stage_groups(data, stage):
        group = data['group'][name]
        if not check.is_exported(name, group):
            raise SystemExit(f'refusing: STAGE={stage} needs {name}, which is not exported yet')
        if group['existing']:
            shutil.copyfile(HERE / f'patches/{name}.patch', destination / f'{name}.patch')
        if group['new']:
            (destination / f'{name}.files.patch').write_bytes(new_file_patch(group))
    return sorted(p.name for p in destination.iterdir())


def idle_tick_in_timebase(script):
    """patch_armcpu_t970.py counts the idle tick (boot-arg armcpu-idle-tick-us) in raw counter ticks and hands it to XNU as
    absolute time. With timebase-hz the two differ and the tick would come early. Without it the result is the same."""
    old = "  *newTimeoutTicks = (enter && us != 0) ? us * armcpuFrequency() / 1000000 : 0;\n"
    new = "  *newTimeoutTicks = 0;\n  if (enter && us != 0) nanoseconds_to_absolutetime(us * 1000, newTimeoutTicks);\n"
    text = script.read_bytes().decode()
    if text.count(old) != 1:
        raise SystemExit(f'refusing: {script.name} no longer has the idle tick line that xnu27 replaces')
    script.write_bytes(text.replace(old, new).encode())


def wifi_27(script):
    """build-t970-ath11k-link.py: the 27 requests of en0 (t970_wifi_27_edits.py) after the driver edits both builds share."""
    old = "NET_EDITS = NET_EDITS + REJOIN_EDITS\n"
    new = "from t970_wifi_27_edits import WIFI27_EDITS   # noqa: E402\nNET_EDITS = NET_EDITS + REJOIN_EDITS + WIFI27_EDITS\n"
    text = script.read_bytes().decode()
    if text.count(old) != 1:
        raise SystemExit(f'refusing: {script.name} no longer has the NET_EDITS line that xnu27 replaces')
    script.write_bytes(text.replace(old, new).encode())


def link(source, target):
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.is_symlink():
        target.unlink()
    target.symlink_to(source.resolve(), target_is_directory=True)


def fetch(source, target):
    if not (target / '.git').exists():
        subprocess.run(['git', '-c', 'advice.detachedHead=false', '-c', 'core.autocrlf=false', 'clone', '-q', '--depth', '1',
                        '--branch', source['ref'], source['git'], str(target)], check=True)
    head = subprocess.check_output(['git', '-C', str(target), 'rev-parse', 'HEAD'], text=True).strip()
    if head != source['commit']:
        raise SystemExit(f'refusing: {source["name"]} is {head}, pins.toml wants {source["commit"]}')
    print(f'{source["ref"]} {head}')


def environment(pins, stage, overlay, tree, jobs):
    env = {k: v for k, v in os.environ.items() if not k.startswith(('XNU_', 'UNIXNU_', 'PONG_STORAGE_BINDING'))}
    env.update(JOBS=str(jobs), UNIXNU_IOS_TARGET=pins['build']['ios_target'], PONG_BUILD_TREE=str(tree),
               SCAN_BUILD='', DO_CTFMERGE='0', CTFINSERT='', CTFCONVERT='', CTFMERGE='', CTFDUMP='')
    for source in pins['source']:
        if source['name'] in TAG_PREFIX:
            env[f'UNIXNU_{TAG_PREFIX[source["name"]]}_TAG'] = source['ref']
    xnu = pins['source'][0]
    env.update(UNIXNU_XNU_COMMIT=xnu['commit'], UNIXNU_XNU_DARWIN=xnu['darwin'], UNIXNU_XNU_VERSION=xnu['version'],
               UNIXNU_DRIVERKIT_TAG=xnu['driverkit_tag'], UNIXNU_TRUSTCACHE_TAG=xnu['trustcache_tag'])
    for line in (HERE / f'configs/{stage}_defconfig').read_text().splitlines():
        if line.startswith('CONFIG_'):
            key, value = line.removeprefix('CONFIG_').split('=', 1)
            env[key] = {'y': '1', 'n': '0'}.get(value, value.strip('"'))
    # The UUIDs of the root image in use: its volumes were given these names, and the 18.7 kernels carry the same ones.
    namespace = uuid.UUID('6f1b6a3e-7c2d-4a91-9e5b-0c4d8f2a1b77')
    for key, role in (('ROOT', 'os'), ('CACHE', 'systemos'), ('DATA', 'data')):
        env[f'XNU_OWNER_{key}_VOLUME_UUID'] = str(uuid.uuid5(namespace, 'pong-' + role))
    if env['XNU_ARM_DT_PLATFORM'] == '1':
        env['PONG_NATIVE_DRIVER_SOURCE'] = str(overlay)
    else:
        env.pop('PONG_NATIVE_DRIVER_SOURCE', None)
        if env['XNU_NATIVE_UFS'] == '1':
            # tree stage: the UFS code paths are compiled, its archive is neither built nor linked, but the build
            # script still reads the archive's time stamp.
            archive = tree / 'build/native-ufs/libNativeUfs.a'
            archive.parent.mkdir(parents=True, exist_ok=True)
            archive.touch()
    return env


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--work', type=Path, required=True)
    parser.add_argument('--stage', default=(HERE / 'STAGE').read_text().strip())
    parser.add_argument('--jobs', type=int, default=os.cpu_count())
    parser.add_argument('--prepare-only', action='store_true')
    args = parser.parse_args()
    data, pins = check.load()
    if args.stage not in data['stages']:
        raise SystemExit(f'unknown stage {args.stage}')
    work = args.work.resolve()
    overlay, tree = work / 'source', work / 'tree'

    names = stage_patches(data, args.stage, tree / 'patches/xnu')
    print(f'stage {args.stage}: {len(names)} patches, last {names[-1]}')
    environ = {k: v for k, v in os.environ.items() if k != 'UNIXNU_DEVICE'}
    subprocess.run([sys.executable, str(REPO / 'kits/PongPlatform24/build-with-runtime.py'),
                    '--overlay-only', '--overlay-dir', str(overlay)], env=environ, check=True)
    for script in sorted((HERE / 'scripts').iterdir()):
        if script.is_file() and script.name != 'README.md':
            shutil.copy2(script, overlay / 'scripts' / script.name)
            print(f'scripts/{script.name} replaced by the xnu27 copy')
    idle_tick_in_timebase(overlay / 'scripts/patch_armcpu_t970.py')
    wifi_27(overlay / 'scripts/build-t970-ath11k-link.py')
    for source in pins['source']:
        fetch(source, tree / 'refer' / source['name'])
        # The driver builders look for their sources here (pong_native_inputs.py, pong_paths.py).
        link(tree / 'refer' / source['name'], overlay / 'refer/ipados18' / source['ref'])
    for name in ('drivers', 'kits', 'package'):
        link(overlay / name, tree / name)
    (tree / 'scripts').mkdir(exist_ok=True)
    for name in TREE_SCRIPTS:
        shutil.copyfile(overlay / 'scripts' / name, tree / 'scripts' / name)
    env = environment(pins, args.stage, overlay, tree, args.jobs)
    # Without this record the build script starts from clean sources. With it, a second run in the same --work
    # tries to patch the already patched tree and stops at the first patch.
    (tree / '.cache/xnu-applied-patches.sha256').unlink(missing_ok=True)
    if args.prepare_only:
        return
    if platform.system() != 'Darwin':
        raise SystemExit('refusing: the build needs macOS; use --prepare-only elsewhere')
    xcode = subprocess.check_output(['xcodebuild', '-version'], text=True).split()[1]
    if xcode != pins['build']['xcode']:
        raise SystemExit(f'refusing: Xcode {xcode} is selected, pins.toml wants {pins["build"]["xcode"]}')
    env.setdefault('DEVELOPER_DIR', subprocess.check_output(['xcode-select', '-p'], text=True).strip())
    result = subprocess.run(['bash', 'scripts/build-xnu-ipados18.sh'], cwd=tree, env=env)
    if result.returncode:
        raise SystemExit(f'build-xnu-ipados18.sh exit {result.returncode}')
    kernel = tree / KERNEL
    if not kernel.is_file():
        raise SystemExit(f'{kernel} is missing after a successful build')
    print(f'{kernel} {kernel.stat().st_size} bytes')


if __name__ == '__main__':
    main()
