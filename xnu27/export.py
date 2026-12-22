#!/usr/bin/env python3
"""Write one group's work from the merge work tree into xnu27/.

  export.py                  status of every group: conflicts left, exported or not, changes outside any group
  export.py 220-vm           write patches/220-vm.patch and that group's files/, nothing else
  export.py 220-vm --dry-run the same checks without writing

The work tree is a git checkout of xnu-12377 with the tag base27 (base/ applied) and merged27 (the 18.7 patches
merged onto it, conflicts left in). Edits there stay uncommitted. Its place is $XNU27_TREE, else
../work/next_os_20261222/xnu27-tree beside this repository. The git index is never written, so several groups
can be edited and exported at the same time.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import check

HERE = check.HERE
TREE = Path(os.environ.get('XNU27_TREE', HERE.parents[1] / 'work/next_os_20261222/xnu27-tree'))


def git(*args):
    command = ['git', '--no-optional-locks', '-c', 'core.autocrlf=false', '-c', 'core.quotePath=false',
               '-C', str(TREE), *args]
    result = subprocess.run(command, capture_output=True)
    if result.returncode:
        raise SystemExit(result.stderr.decode(errors='replace'))
    return result.stdout


def conflicts(paths):
    return {p: n for p in paths if (TREE / p).is_file() and (n := (TREE / p).read_bytes().count(b'\n<<<<<<< '))}


def status(data):
    for name, group in sorted(data['group'].items()):
        left = conflicts(group['existing'] + group['new'])
        done = 'no patch needed' if not group['existing'] else 'exported' if check.is_exported(name, group) else 'pending'
        print(f'{name:12} {group["task"]:3} {done:16} conflicts {sum(left.values())} in {len(left)} files')
        for path in group['keep_base']:
            if (TREE / path).read_bytes() != git('show', 'base27:' + path):
                print(f'{"":17}keep_base, not reset yet: {path}')
    owned = {p for g in data['group'].values() for key in ('existing', 'new', 'keep_base') for p in g[key]}
    changed = git('diff', '--name-only', 'merged27').decode().split('\n') + \
        git('ls-files', '--others', '--exclude-standard').decode().split('\n')
    outside = sorted({p for p in changed if p} - owned - set(data['not_carried']))
    print(f'changed files in no group: {len(outside)}')
    for path in outside:
        print('  ' + path)


def export(name, group, dry_run):
    outputs, bad = {}, []
    for path in group['new']:
        if not (TREE / path).is_file():
            raise SystemExit(f'{path} is in groups.toml but not in the work tree')
        outputs[HERE / 'files' / path] = (TREE / path).read_bytes()
    patch = b''
    if group['existing']:
        patch = git('diff', '--no-color', '--no-ext-diff', '--no-textconv', '--no-renames', '--full-index',
                    '--diff-algorithm=myers', '--unified=3', '--src-prefix=a/', '--dst-prefix=b/', 'base27', '--',
                    *group['existing'])
        if not patch:
            raise SystemExit(f'{name}: no difference from base27')
        outputs[HERE / 'patches' / f'{name}.patch'] = patch
    # The whole files too, not only the patch: a marker line that base27 already had would not show in the patch.
    for path in group['existing'] + group['new']:
        bad += [f'{path}: {reason}' for reason in check.problems((TREE / path).read_bytes()) if reason != 'local path']
    for path, raw in outputs.items():
        bad += [f'{path.relative_to(HERE).as_posix()}: {reason}' for reason in check.problems(raw)]
    if bad:
        raise SystemExit(f'{name}: not exported\n  ' + '\n  '.join(bad))
    if patch:
        with tempfile.TemporaryDirectory() as scratch:
            trial = Path(scratch) / f'{name}.patch'
            trial.write_bytes(patch)
            failed = check.apply_to(TREE, 'base27', [trial])[1]
        if failed:
            raise SystemExit(f'{name}: does not apply to base27: {failed}')
    changed = [path for path, raw in outputs.items() if not path.is_file() or path.read_bytes() != raw]
    if not dry_run:
        for path in changed:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(outputs[path])
    touched = check.patch_paths(patch)
    print(f'{name}: patch changes {len(touched)} of {len(group["existing"])} files, {len(group["new"])} whole files, '
          f'{len(changed)} outputs {"would change" if dry_run else "written"}')
    for path in sorted(set(group['existing']) - set(touched)):
        print(f'  same as base27: {path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('group', nargs='?')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    data, _ = check.load()
    if not (TREE / '.git').exists():
        raise SystemExit(f'no work tree at {TREE}; set XNU27_TREE')
    if not args.group:
        return status(data)
    if args.group not in data['group']:
        raise SystemExit(f'unknown group {args.group}; one of: {", ".join(sorted(data["group"]))}')
    export(args.group, data['group'][args.group], args.dry_run)


if __name__ == '__main__':
    sys.exit(main())
