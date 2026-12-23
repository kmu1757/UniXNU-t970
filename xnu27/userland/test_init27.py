#!/usr/bin/env python3
"""Run the built init27 on any computer against a pretend file system and check what it asks the kernel for.

  test_init27.py INIT [LISTING]    needs unicorn; LISTING = "type mode uid gid size path target" lines (tabs) of 27.3.1's OS volume

Without LISTING only the parent directories the init relies on are pretended.
"""
import struct
import sys

from unicorn import UC_ARCH_ARM64, UC_HOOK_INTR, UC_MODE_ARM, Uc
from unicorn.arm64_const import (UC_ARM64_REG_NZCV, UC_ARM64_REG_SP, UC_ARM64_REG_X0, UC_ARM64_REG_X1, UC_ARM64_REG_X2, UC_ARM64_REG_X3,
                                 UC_ARM64_REG_X4, UC_ARM64_REG_X5, UC_ARM64_REG_X16)

DIR, REG, LNK = 0o040000, 0o100000, 0o120000
STACK = 0x200000000
VAR = '/private/var'
UI, CODECS, HAL = '/pong/libpong-ui27.dylib', '/pong/libpong-audio-codecs27.dylib', '/pong/audio-hal18'
TEMPLATE = {VAR + p: (DIR | 0o755, 0) for p in (
    '', '/db', '/db/diagnostics', '/db/timezone', '/installd', '/mobile', '/mobile/Library', '/root', '/root/Library', '/preferences')}
ROOT = {'/': (DIR | 0o755, 0), UI: (REG | 0o755, 0), CODECS: (REG | 0o755, 0), HAL: (DIR | 0o755, 0)}


class Kernel:
    def __init__(self, image, tree, data_dev=2, data_writable=True):
        self.tree, self.data_dev, self.data_writable = dict(tree), data_dev, data_writable
        self.contents, self.calls, self.fds, self.console, self.execed, self.status = {}, [], {}, '', None, None
        uc = self.uc = Uc(UC_ARCH_ARM64, UC_MODE_ARM)
        uc.ctl_set_tcg_buffer_size(16 << 20)                    # the default reserves 1 GB for each
        at, entry = 32, None
        for _ in range(struct.unpack_from('<I', image, 16)[0]):
            command, size = struct.unpack_from('<2I', image, at)
            if command == 0x19:
                address, length, offset, filled = struct.unpack_from('<4Q', image, at + 24)
                if filled or image[at + 8:at + 24].rstrip(b'\0') != b'__PAGEZERO':
                    uc.mem_map(address, length)
                    uc.mem_write(address, image[offset:offset + filled])
            elif command == 5:                                  # LC_UNIXTHREAD: x0-x28, fp, lr, sp, pc
                entry = struct.unpack_from('<Q', image, at + 16 + 32 * 8)[0]
            at += size
        uc.mem_map(STACK, 0x40000)
        sp = STACK + 0x3f000
        uc.mem_write(sp, struct.pack('<4Q', 0, 0, 0, 0))
        uc.reg_write(UC_ARM64_REG_SP, sp)
        uc.hook_add(UC_HOOK_INTR, self.trap)
        uc.emu_start(entry, 0, count=5000000)
        assert self.execed or self.status is not None, 'neither exec nor exit'

    def text(self, address):
        return bytes(self.uc.mem_read(address, 1100)).split(b'\0')[0].decode()

    def vector(self, address):
        out = []
        while (p := struct.unpack('<Q', self.uc.mem_read(address + 8 * len(out), 8))[0]):
            out.append(self.text(p))
        return out

    def writable(self, path):
        """0, or the errno of creating or changing `path`."""
        if path.startswith('/dev/'):
            return 0
        if not path.startswith(VAR + '/') or not self.data_writable:
            return 30
        return 0 if self.tree.get(path.rsplit('/', 1)[0], (0, 0))[0] & 0o170000 == DIR else 2

    def trap(self, uc, number, user):
        x = [uc.reg_read(r) for r in (UC_ARM64_REG_X0, UC_ARM64_REG_X1, UC_ARM64_REG_X2, UC_ARM64_REG_X3, UC_ARM64_REG_X4,
                                      UC_ARM64_REG_X5)]
        value, error = 0, 0
        call = uc.reg_read(UC_ARM64_REG_X16)
        path = self.text(x[0]) if call in (5, 10, 12, 15, 16, 57, 59, 136, 167, 274, 338, 340) else None
        if call == 1:
            self.status = x[0]
            return uc.emu_stop()
        elif call == 4:
            data = bytes(uc.mem_read(x[1], x[2]))
            target = self.fds[x[0]]
            value = len(data)
            if target == '/dev/console':
                self.console += data.decode()
            elif target != '/dev/null':
                self.contents[target] += data
        elif call == 5:
            if x[1] & 0x200:
                error = 17 if path in self.tree else self.writable(path)
                if not error:
                    self.tree[path], self.contents[path] = (REG | x[2] & 0o777, 0), b''
            elif not path.startswith('/dev/'):
                error = 2
            if not error:
                value = next(n for n in range(100) if n not in self.fds)
                self.fds[value] = path
        elif call == 6:
            del self.fds[x[0]]
        elif call == 10:
            error = 0 if path in self.tree else 2
            self.tree.pop(path, None)
        elif call == 12:
            pass
        elif call == 15:
            error = self.writable(path)
            if not error and path in self.tree:
                self.tree[path] = (self.tree[path][0] & 0o170000 | x[1], self.tree[path][1])
        elif call == 16:
            error = self.writable(path)
            assert x[1] == x[2]
            if not error:
                self.tree[path] = (self.tree[path][0], x[1])
        elif call == 57:
            path = self.text(x[1])
            error = 17 if path in self.tree else self.writable(path)
            if not error:
                self.tree[path], self.contents[path] = (LNK | 0o755, 0), self.text(x[0])
        elif call == 59:
            self.execed = path, self.vector(x[1]), self.vector(x[2]), dict(self.fds)
            return uc.emu_stop()
        elif call == 90:
            self.fds[x[1]] = self.fds[x[0]]
            value = x[1]
        elif call == 136:
            error = 17 if path in self.tree else self.writable(path)
            if not error:
                self.tree[path] = DIR | x[1] & 0o755, 0         # as with umask 022
        elif call == 167:
            self.calls.append(('mount', path, self.text(x[1]), x[2], self.text(x[3])))
        elif call == 274:
            assert x[1] == len(path) and x[5] == len(self.text(x[4])) + 1
            self.calls.append(('sysctl', path, self.text(x[4])))
        elif call in (338, 340):
            if path in self.tree:
                mode, uid = self.tree[path]
                device = self.data_dev if (path + '/').startswith(VAR + '/') else 1
                uc.mem_write(x[1], struct.pack('<iHHQII', device, mode, 1, 1, uid, uid).ljust(144, b'\0'))
            else:
                error = 2
        else:
            raise SystemExit(f'unexpected system call {call}')
        uc.reg_write(UC_ARM64_REG_X0, error or value)
        uc.reg_write(UC_ARM64_REG_NZCV, 0x20000000 if error else 0)


def main():
    image = open(sys.argv[1], 'rb').read()
    template, listed = dict(TEMPLATE), None
    if len(sys.argv) > 2:
        listed = {}
        for line in open(sys.argv[2], encoding='utf-8'):
            kind, mode, uid, _, _, path = line.rstrip('\n').split('\t')[:6]
            listed[path] = ({'d': DIR, 'f': REG, 'l': LNK}.get(kind, 0) | int(mode, 8), int(uid))
        template = {p: v for p, v in listed.items() if (p + '/').startswith(VAR + '/')}
        assert set(TEMPLATE) <= set(template)
        assert listed['/usr/share/zoneinfo.default'][0] & 0o170000 == DIR
        assert listed['/System/Library/Audio/Plug-Ins/HAL'][0] & 0o170000 == DIR

    first = Kernel(image, {**ROOT, **template})
    print(first.console)
    assert ' errors=0\n' in first.console and 'errno=' not in first.console.replace('errno=0', '')
    made = {p: v for p, v in first.tree.items() if p not in template and p not in ROOT}
    assert made and all(p.startswith(VAR + '/') for p in made) and VAR + '/.pong-write-check' not in made
    assert all(first.tree[p] == v for p, v in template.items()), 'the template was changed'
    assert not [p for p in made if any(w in p.lower() for w in ('purplebuddy', 'lockdown', 'activation', 'migration', 'setup'))]
    assert made[VAR + '/keybags'] == (DIR | 0o700, 0) and made[VAR + '/cores'] == (DIR | 0o1775, 0)
    assert made[VAR + '/installd/Library/Caches'] == (DIR | 0o700, 33) and made[VAR + '/db/uuidtext'] == (DIR | 0o755, 272)
    assert first.contents[VAR + '/db/timezone/zoneinfo'] == '/usr/share/zoneinfo.default'
    import plistlib
    assert plistlib.loads(first.contents[VAR + '/preferences/FeatureFlags/Domain/AirPlay.plist']) == {'airplayd': {'Enabled': False}}
    mount, sysctl = first.calls
    assert mount == ('mount', 'bindfs', '/System/Library/Audio/Plug-Ins/HAL', 1, HAL)
    assert sysctl[1] == 'kern.exec_inject' and len(sysctl[2]) < 1024
    rules = [r.split() for r in sysctl[2].split(';')]
    assert [r[0] for r in rules] == [UI, CODECS] and len(rules[0]) == 17 and len(rules[1]) == 7, rules
    if listed:
        names = {p.rsplit('/', 1)[1] for p, v in listed.items() if v[0] & 0o170000 == REG and v[0] & 0o111}
        missing = [n for r in rules for n in r[1:] if n not in names]
        assert not missing and 'tonelibraryd' not in names, missing
    path, argv, env, fds = first.execed
    assert (path, argv) == ('/sbin/launchd.ios', ['/sbin/launchd'])
    assert fds == {0: '/dev/null', 1: '/dev/null', 2: '/dev/console'}, fds
    assert not [e for e in env if e.startswith(('XPC_', 'LAUNCH_', 'DYLD_INSERT'))] and len(env) == 5
    for p, v in sorted(made.items()):
        print(f'{v[0]:06o} {v[1]:3} {p}')
    print(*sysctl[2].split('; '), *env, sep='\n')

    again = Kernel(image, first.tree)
    assert 'created=0 errors=0' in again.console and again.tree == first.tree and again.execed == first.execed
    for options in ({'data_dev': 1}, {'data_writable': False}):  # Data missing, Data read-only: nothing made, launchd still runs
        k = Kernel(image, {**ROOT, **template}, **options)
        assert k.tree == {**ROOT, **template} and k.execed == first.execed and 'created' not in k.console
    k = Kernel(image, {**template, '/': ROOT['/'], CODECS: (REG | 0o775, 0)})   # no library, one writable by its group, no plug-in directory
    assert not k.calls and k.execed == first.execed
    print('init27: all checks passed')


if __name__ == '__main__':
    main()
