#!/usr/bin/env python3
"""Build the iPadOS 27.3.1 (24C101) versions of the user-space pieces: UI adapter + touch + sensors, audio plug-in, codec adapter,
and for arm64 the init (static, no arm64e form).

  build27.py --out DIR [--arch arm64|arm64e]   needs Xcode (macOS)
  build27.py --out DIR --sources               write only the edited audio sources, on any computer: the check that the edits still fit

The files in userland/ are not changed: the audio sources get their 27 edits in DIR/src. The recipes are those of userland/build-ipados18.py
(compile_ui, compile_audio, compile_init) and scripts/build-pong-audio-codecs.py. For arm64e the PAC instructions must be replaced
afterwards (pac27); that is not done here. No Apple file is needed or read besides the public SDK.
"""
import argparse
import plistlib
from pathlib import Path
import shutil
import subprocess

HERE = Path(__file__).resolve().parent
OLD = HERE.parents[1] / 'userland'


def once(text, old, new):
    if text.count(old) != 1:
        raise SystemExit(f'{text.count(old)} places, expected 1: {old[:90]!r}')
    return text.replace(old, new)


def between(text, first, last, new):
    """Replace from `first` up to, not including, `last`."""
    start = text.index(first)
    return once(text, text[start:text.index(last, start)], new)


HOST_CLOCK = '''// iPadOS 27: the kernel presents the 24 MHz timebase that CoreAudio's constant expects, so the constant is left alone (18.7 set it to
// 19.2 MHz here). The rate is recorded, and said when it is not 24 MHz: the audio server's IO cycles would come late then.
static void setHostClock(void) {
    T970AudioDiag *diag = (T970AudioDiag *)((uint8_t *)gControl + T970_AUDIO_DIAG_OFFSET);
    mach_timebase_info_data_t tb = {0};
    if (mach_timebase_info(&tb) || !tb.numer) return;
    const uint32_t rate = (uint32_t)(1000000000ull * tb.denom / tb.numer);
    diag->host_clock = rate;
    if (rate != 24000000) PONG_ROUTE_LOG("Pong audio27: timebase is %u Hz, CoreAudio expects 24000000\\n", rate);
}

'''


def audio_sources(src):
    """userland/'s audio sources with the 27 edits. An edited copy hides the original: #include "..." looks beside the file first."""
    src.mkdir(parents=True, exist_ok=True)
    route = (OLD / 'PongAudioRoute.h').read_bytes().decode()
    route = between(route, 'static void resolveEmbeddedSetter(void) {', '\nstatic ', '#include "PongAudioResolver27.h"\n')
    # 27's CMSMVAUtility_MakeConnectedPortRoutable takes as a second argument the value that 18.7's had built in: 1.
    route = once(route, 'static int (*makeConnectedPortRoutable)(UInt32);', 'static bool (*makeConnectedPortRoutable)(UInt32,int);')
    route = once(route, 'makeConnectedPortRoutable(selectedPortID)', 'makeConnectedPortRoutable(selectedPortID,1)')
    route = once(route, '#include <stdio.h>\n', '#include <stdbool.h>\n#include <stdio.h>\n')
    plugin = (OLD / 'T970AudioPlugIn.c').read_bytes().decode()
    plugin = between(plugin, "// CoreAudio's host clock frequency is a constant of 24 MHz", '// ---- Helpers ---', HOST_CLOCK)
    codecs = once((OLD / 'audio_codecs18.c').read_bytes().decode(), '#include "audio_clock18.h"\n', '')
    for name, text in (('PongAudioRoute.h', route), ('T970AudioPlugIn.c', plugin), ('audio_codecs18.c', codecs)):
        (src / name).write_bytes(text.encode())


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--arch', choices=('arm64', 'arm64e'), default='arm64')
    p.add_argument('--sources', action='store_true')
    a = p.parse_args()
    out = a.out.resolve()
    src = out / 'src'
    audio_sources(src)
    if a.sources:
        return print('audio sources edited:', *sorted(f.name for f in src.iterdir()))

    def sdk(name):
        return subprocess.check_output(['xcrun', '--sdk', name, '--show-sdk-path'], text=True).strip()

    def cc(target, *arguments):
        # arm64e has no classic rebase/bind form: only arm64 leaves fixup chains out, as the 18.7 builds do.
        chains = ['-Wl,-no_fixup_chains'] if a.arch == 'arm64' else []
        command = ['xcrun', '--sdk', 'iphoneos', 'clang', '-target', a.arch + '-apple-ios18.0', '-isysroot', sdk('iphoneos'),
                   '-Wall', '-Wextra', '-Werror', *chains, *map(str, arguments), '-o', str(target)]
        print('+', *command, flush=True)
        subprocess.run(command, check=True)

    def sign(path, *options):
        subprocess.run(['codesign', '--force', '--sign', '-', '--pagesize', '4096', *map(str, options), str(path)], check=True)

    ui = out / 'libpong-ui27.dylib'
    cc(ui, '-Oz', '-fblocks', '-dynamiclib', '-Wl,-dead_strip', '-install_name', '/pong/libpong-ui27.dylib', '-I', OLD,
       '-framework', 'CoreFoundation', '-framework', 'CoreGraphics', '-lobjc', HERE / 'ui_compat27.c', HERE / 'volume27.c',
       OLD / 'boot_snapshot18.c', OLD / 'touch.c', OLD / 'sensors_hid.c')
    subprocess.run(['strip', '-x', str(ui)], check=True)
    sign(ui)

    headers = out / 'sdk-headers/CoreAudio'   # the plug-in interface is in the iPad's CoreAudio, its two headers only in the macOS SDK
    headers.mkdir(parents=True, exist_ok=True)
    for name in ('AudioServerPlugIn.h', 'AudioHardwareBase.h'):
        shutil.copyfile(Path(sdk('macosx')) / 'System/Library/Frameworks/CoreAudio.framework/Headers' / name, headers / name)
    bundle = out / 'PongAudio.driver'
    bundle.mkdir(exist_ok=True)
    cc(bundle / 'PongAudio', '-Os', '-fblocks', '-bundle', '-fvisibility=hidden', '-I', headers.parent, '-I', HERE, '-I', OLD,
       '-framework', 'CoreFoundation', '-framework', 'IOKit', src / 'T970AudioPlugIn.c')
    factory = '341D03C1-9CF6-4163-A3E9-FA3AC191C764'
    (bundle / 'Info.plist').write_bytes(plistlib.dumps(dict(
        CFBundleDevelopmentRegion='en', CFBundleExecutable='PongAudio', CFBundleIdentifier='org.unixnu.pong.audio',
        CFBundleInfoDictionaryVersion='6.0', CFBundleName='PongAudio', CFBundlePackageType='BNDL', CFBundleShortVersionString='1.0',
        CFBundleVersion='1', CFBundleSupportedPlatforms=['iPhoneOS'], MinimumOSVersion='18.0',
        CFPlugInFactories={factory: 'PongAudio_Create'}, CFPlugInTypes={'443ABAB8-E7B3-491A-B985-BEB9187030DB': [factory]},
        AudioServerPlugIn_IOKitUserClients=['T970AudioUserClient'])))
    sign(bundle)

    codecs = out / 'libpong-audio-codecs27.dylib'
    cc(codecs, '-Os', '-dynamiclib', '-install_name', '/pong/libpong-audio-codecs27.dylib', '-I', OLD, '-framework', 'AudioToolbox',
       src / 'audio_codecs18.c')
    sign(codecs)
    built = [ui, bundle / 'PongAudio', codecs]
    if a.arch == 'arm64':
        init, mini = out / 'init', OLD / 'libmini'
        cc(init, '-Os', '-static', '-nostdlib', '-ffreestanding', '-fno-stack-protector', '-fno-stack-check', '-fno-builtin', '-I', mini,
           '-Wl,-e,_start', '-Wl,-pagezero_size,0x100000000', mini / 'start.S', mini / 'mini.c', HERE / 'init27.c')
        sign(init, '--entitlements', OLD / 'init-entitlements.plist')
        built.append(init)
    shutil.rmtree(out / 'sdk-headers')
    for path in built:
        subprocess.run(['file', str(path)], check=True)


if __name__ == '__main__':
    main()
