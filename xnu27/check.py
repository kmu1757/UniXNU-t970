#!/usr/bin/env python3
"""Check xnu27/ without a compiler. Exit 1 on any FAIL.

  check.py                    contents of base/, patches/, files/ and groups.toml
  check.py --xnu <checkout>   also apply base/ and every exported group to that xnu-12377 checkout, without fuzz
  check.py --require-stage    also fail when STAGE needs a group that is not exported yet (CI uses this)

A group with existing files is exported once patches/<group>.patch exists; until then it is reported as pending.
"""
import argparse
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import tomllib

HERE = Path(__file__).resolve().parent
# A lone '=======' counts only as a whole line: XNU has longer rules of '=' in comments.
MARKER = re.compile(rb'^[+ -]?(?:(?:<<<<<<<|\|\|\|\|\|\|\||>>>>>>>)(?: |$)|=======$)', re.M)
LEFT_OUT = re.compile(rb'ios-auth|owner-compat', re.I)
LOCAL_PATH = re.compile(rb'[A-Za-z]:[/\\]+Users[/\\]|/mnt/[a-z]/Users/|/Users/(?!runner)\w|/home/(?!runner)\w')


def load():
    data = tomllib.loads((HERE / 'groups.toml').read_text(encoding='utf-8'))
    pins = tomllib.loads((HERE / 'pins.toml').read_text(encoding='utf-8'))
    return data, pins


def stage_groups(data, stage):
    names = data['stages'][stage]
    return sorted(data['group']) if names == ['*'] else names


def is_exported(name, group):
    return not group['existing'] or (HERE / 'patches' / f'{name}.patch').is_file()


def problems(raw):
    """Reasons a file must not be committed."""
    found = []
    if MARKER.search(raw):
        found.append('conflict marker')
    if b'\0' in raw:
        found.append('NUL byte')
    if b'\r' in raw:
        found.append('CR line end')
    if raw.startswith(b'\xef\xbb\xbf'):
        found.append('BOM')
    if LOCAL_PATH.search(raw):
        found.append('local path')
    return found


def patch_paths(raw):
    return re.findall(r'^diff --git a/(\S+) b/\S+$', raw.decode('utf-8', 'surrogateescape'), re.M)


def apply_to(repo, commit, patches):
    """Apply patches to a commit in a throwaway index; the checkout and its objects stay untouched.

    Returns (tree id, [(patch, error)]). git apply never uses fuzz.
    """
    with tempfile.TemporaryDirectory() as scratch:
        objects = subprocess.check_output(['git', '-C', str(repo), 'rev-parse', '--path-format=absolute',
                                           '--git-path', 'objects'], text=True).strip()
        os.mkdir(os.path.join(scratch, 'objects'))
        env = dict(os.environ, GIT_INDEX_FILE=os.path.join(scratch, 'index'),
                   GIT_OBJECT_DIRECTORY=os.path.join(scratch, 'objects'), GIT_ALTERNATE_OBJECT_DIRECTORIES=objects)

        def git(*args):
            return subprocess.run(['git', '-c', 'core.autocrlf=false', '-C', str(repo), *args], env=env,
                                  capture_output=True, text=True)
        read = git('read-tree', commit)
        if read.returncode:
            raise SystemExit(f'{repo}: {read.stderr}')
        failed = []
        for patch in patches:
            result = git('apply', '--cached', str(Path(patch).resolve()))
            if result.returncode:
                failed.append((Path(patch).name, result.stderr.strip()[-600:]))
        return git('write-tree').stdout.strip(), failed


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--xnu', type=Path)
    parser.add_argument('--require-stage', action='store_true')
    args = parser.parse_args()
    data, pins = load()
    groups, expect = data['group'], data['expect']
    failures = []

    def check(ok, text):
        print(('PASS ' if ok else 'FAIL ') + text)
        if not ok:
            failures.append(text)

    # The scanners must catch what they look for before a zero from them means anything.
    # The planted text is put together here so that this file does not contain it.
    planted = b'\xef\xbb\xbf\n' + b'<' * 7 + b' x\r\n\0C:' + b'\\Users\\x'
    check(problems(planted) == ['conflict marker', 'NUL byte', 'CR line end', 'BOM', 'local path']
          and problems(b'+' + b'=' * 7 + b'\n') == ['conflict marker'] and not problems(b'/* ======= */\n========\n'),
          'scanner catches a planted marker, NUL, CR, BOM and local path')

    base = sorted((HERE / 'base').glob('*.patch'))
    source = (HERE / 'base/SOURCE').read_bytes()
    listed = re.findall(r'^(\d{3}-\S+\.patch)\t', source.decode(), re.M)
    check(len(base) == expect['base'] and [p.name[:4] for p in base] == [f'{i:03d}-' for i in range(expect['base'])],
          f'base patches {len(base)}/{expect["base"]}, numbered without a gap')
    check([p.name for p in base] == listed and (HERE / 'base/LICENSE').is_file(), 'base/ matches SOURCE, LICENSE present')
    hits = [p.name for p in base if LEFT_OUT.search(p.name.encode() + p.read_bytes())]
    control = len(LEFT_OUT.findall(source))
    check(not hits and control > 0, f'left-out Apple ID patches in base: {len(hits)} (control: {control} hits in SOURCE)')

    stray = {key: [p for g in groups.values() for p in g[key]] for key in ('existing', 'new', 'keep_base')}
    for key, paths in stray.items():
        check(len(paths) == expect[key], f'{key} files in groups.toml {len(paths)}/{expect[key]}')
    owned = sum(stray.values(), []) + list(data['not_carried'])
    twice = sorted({p for p in owned if owned.count(p) > 1})
    check(not twice, f'files owned by two groups: {len(twice)} {twice or ""}')

    files = sorted(p.relative_to(HERE / 'files').as_posix() for p in (HERE / 'files').rglob('*') if p.is_file())
    difference = sorted(set(files) ^ set(stray['new']))
    check(not difference, f'files/ holds the {len(files)} new files {difference or ""}')

    patches = sorted((HERE / 'patches').glob('*.patch'))
    unknown = [p.name for p in patches if p.stem not in groups or not groups[p.stem]['existing']]
    check(not unknown, f'patches/ names a known group {unknown or ""}')
    pending = [name for name in sorted(groups) if not is_exported(name, groups[name])]
    for patch in patches:
        if patch.name in unknown:
            continue
        touched, mine = patch_paths(patch.read_bytes()), set(groups[patch.stem]['existing'])
        foreign, same = sorted(set(touched) - mine), sorted(mine - set(touched))
        check(touched and not foreign, f'{patch.name} changes {len(touched)} of its {len(mine)} files {foreign or ""}')
        if same:
            print(f'note {patch.name}: same as base27: {", ".join(same)}')

    own = [p for p in HERE.rglob('*') if p.is_file() and '__pycache__' not in p.parts]
    bad = [f'{p.relative_to(HERE).as_posix()}: {", ".join(found)}' for p in own if (found := problems(p.read_bytes()))]
    check(not bad, f'markers, NUL, CR, BOM, local paths in {len(own)} files: {len(bad)} {bad or ""}')

    if args.xnu:
        xnu = pins['source'][0]
        tree, failed = apply_to(args.xnu, xnu['commit'], base)
        check(not failed and tree == pins['build']['base_tree'],
              f'base/ on {xnu["ref"]}: {len(base) - len(failed)}/{len(base)} without fuzz, tree {tree}')
        for name, error in failed:
            print('     ' + name + ': ' + error)
        ready = [p for p in patches if p.name not in unknown]
        failed = apply_to(args.xnu, xnu['commit'], base + ready)[1]
        check(not failed, f'exported groups on top: {len(ready) - len(failed)}/{len(ready)} without fuzz {failed or ""}')

    stage = (HERE / 'STAGE').read_text().strip()
    check(stage in data['stages'] and (HERE / f'configs/{stage}_defconfig').is_file(), f'STAGE={stage} has a configuration')
    needed = [name for name in stage_groups(data, stage) if name in pending]
    print(f'pending groups: {", ".join(pending) or "none"}')
    if args.require_stage:
        check(not needed, f'STAGE={stage} has every group it needs {needed or ""}')
    elif needed:
        print(f'note STAGE={stage} cannot build yet, not exported: {", ".join(needed)}')
    print(f'{len(failures)} failed')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
