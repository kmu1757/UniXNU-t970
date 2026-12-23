# xnu-12377 kernel for the SM-T970

A new kernel, Apple xnu-12377.121.6 for arm64 without pointer authentication, meant for iPadOS 27.3.1. The first
goal is only that it compiles in CI and that the 14 arm64 kexts of the 18.7.10 kernelcache link to it. Nothing here
has booted. The 18.7 build on `main` does not use this directory.

| path | what |
|---|---|
| `base/` | 98 UniXNU patches, applied in name order. `SOURCE` says where each comes from and what was left out |
| `patches/<group>.patch` | our changes to existing files, one patch per group, on top of all of `base/` |
| `files/` | our new files, whole, at their XNU path |
| `groups.toml` | which group owns which file, and which groups each stage needs |
| `configs/<stage>_defconfig` | build switches of a stage |
| `STAGE` | the stage CI builds: `base`, `tree` or `full` |
| `tree_undefined.txt` | the names stage `tree` may lack at its link; the driver archives define them |
| `pins.toml` | source tags and commits |
| `scripts/` | replacements for shared build scripts, only where 12377 needs a difference; its README lists them |

    python xnu27/check.py                       # structure, markers, NUL, CR
    python xnu27/check.py --xnu <xnu checkout>  # also: everything applies without fuzz
    python xnu27/export.py                      # work tree status per group
    python xnu27/export.py 220-vm               # write one group from the work tree
    python xnu27/build.py --work <dir>          # macOS only; --prepare-only works anywhere with symlinks
    python xnu27/link_kexts.py --kernel <CI kernel> --prelinked <22H374 kernelcache>  # local only: kext names it lacks
    python xnu27/readback.py --kernel <CI kernel>  # drivers, classes, PAC instructions, kalloc index, slide, 27 requests
    python xnu27/test_ufs_extents.py            # root parser against good, truncated and corrupted extent tables
    python xnu27/test_exec_abi.py --xnu <patched tree>  # exec, posix_spawn, shared region answer, sysctls: 18.7 and 27
    python xnu27/test_fb_swap.py                # display requests of 18.7 and 27
    python xnu27/test_surface_abi.py            # surface requests of 18.7 and 27
    python xnu27/test_wifi_abi.py               # Wi-Fi requests of 18.7 and 27; needs the drivers/PongWifi submodule
    python xnu27/test_cpu27.py <patched tree>   # emulated instructions and the timebase; needs clang 18, numpy, unicorn 2

One kernel serves both user spaces. A request is told by its size where 18.7 and 27 send different ones, and any other
size is logged once and refused. Where no size tells them apart, `pong_user_is_27()` (kern_exec.c) does: true once process
1 is an arm64e program, which the 27 launchd is and the 18.7 one is not. Nothing of the 27 half has run on the tablet.

Boot-args this kernel adds to the 18.7 ones, all off by default:

| boot-arg | what |
|---|---|
| `pong_sr_trace=1` | log every shared cache check and mapping dyld asks for, and which check refused it |
| `timebase-hz=24000000` | show user space a 24 MHz timebase over the 19.2 MHz counter; also a device tree property of the cpu node |
| `native_tg_policy=1` | the thread group rules of `base/`: UI groups critical, connectivity daemons in groups of their own |

Edit in the merge work tree (see `export.py --help`), not in `patches/`. One person per group; do not commit in the
work tree.
