#!/usr/bin/env python3
"""Apply wuji's Ath12kWifi patches (WCN7860 "Peach v2" support + generic ath12k fixes) to a prepared module.

Usage: apply.py <Ath12kWifi module dir>
       apply.py --src-only <Ath12kWifi module dir> <directory>     only the second set, for the host tests

Run it right after the module's tools/prepare.sh and before compiling (in a copy of UniXNU-sheng's
scripts/build-ath12k-wifi.py: after the `tools/prepare.sh` subprocess call, before the compile jobs):

    subprocess.run(['python3', str(WUJI / 'patches/Ath12kWifi/apply.py'), str(module)], check=True)

prepare.sh lays out out/ath12k-src as symlinks into deps/linux plus generated copies, then applies the
component's own patches. Like tools/apply-ath12k-patches.py, each target that is still a symlink is
replaced by a regular copy first, so deps/ is never written. Patches go in with `git apply` (exact
context, no fuzz); one that is already applied (the tree was not re-prepared) is skipped, one that
applies neither way stops the build. The result is recorded in out/wuji-ath12k-patches.json.

The patches in series-src are for the component's own src/, include/, and shim/ (the AWDL bridge and runtime shim). The
component's checkout is never written: those directories are copied to out/wuji-src each time and the patches go in there;
build-ath12k-wifi.py prefers out/wuji-src/<rel> for any patched source or header. Its include/nw_wuji_src.h names the patch
set by its hash, which the kernel image then carries as the string "wuji-src <hash>".

Build-time A/B knobs (add -D... to the ath12k compile flags; defaults in brackets):
  NW_WCN7860_MAX_RADIOS [1]            wifi7/hw.c (0001)
  NW_WCN7860_INTERNAL_SLEEP_CLOCK [1]  wifi7/hw.c (0001)
  NW_WCN7860_MLO_TLV [0]               qmi.c (0003)
  NW_WCN7860_ON_DEMAND_MEM [2]         qmi.c (0003): 0 never, 1 always, 2 as PHY capability TLV 0x17 says
"""
import hashlib
import json
import os
import re
import subprocess
import sys
from pathlib import Path

here = Path(__file__).resolve().parent

def sha(data):
    return hashlib.sha256(data).hexdigest()

def names(series):
    return [line.strip() for line in (here / series).read_text().splitlines() if line.strip() and not line.startswith('#')]

def own_sources(module, copy):
    """The component's src/, include/, and shim/ with series-src applied, in `copy`."""
    for part in ('src', 'include', 'shim'):
        part_dir = module / part
        if not part_dir.is_dir():
            continue
        for source in sorted(part_dir.rglob('*')):
            if source.is_file():
                target = copy / source.relative_to(module)
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(source.read_bytes())
    records = []
    for name in names('series-src'):
        patch = here / name
        patch_text = patch.read_text()
        env = dict(os.environ, GIT_CEILING_DIRECTORIES=str(copy.parent))
        # a file the patch makes may still be there from the last time
        for target in re.findall(r'^--- /dev/null\n\+\+\+ b/(\S+)', patch_text, re.M):
            if (copy / target).exists():
                (copy / target).replace(copy / f'{target}.old')
        forward = subprocess.run(['git', 'apply', '-p1', '--check', str(patch)], cwd=copy, env=env, capture_output=True, text=True)
        if forward.returncode == 0:
            subprocess.run(['git', 'apply', '-p1', str(patch)], cwd=copy, env=env, check=True)
            state = 'applied'
        elif subprocess.run(['git', 'apply', '-p1', '--check', '-R', str(patch)], cwd=copy, env=env, capture_output=True, text=True).returncode == 0:
            state = 'already applied'
        else:
            sys.exit(f'{forward.stderr}{name}: does not apply to {copy}')
        for target in dict.fromkeys(re.findall(r'^\+\+\+ b/(\S+)', patch_text, re.M)):
            records.append({'patch': name, 'target': f'component {target}', 'state': state, 'patch_sha256': sha(patch.read_bytes()),
                            'output_sha256': sha((copy / target).read_bytes())})
        print(f'{name}: {state} to {copy}')
    identity = sha(b''.join((here / name).read_bytes() for name in names('series') + names('series-src')))[:12]
    (copy / 'include/nw_wuji_src.h').write_text(f'#define NW_WUJI_SRC "wuji-src {identity}"\n')
    return records

if sys.argv[1] == '--src-only':
    own_sources(Path(sys.argv[2]).resolve(), Path(sys.argv[3]).resolve())
    sys.exit()

module = Path(sys.argv[1]).resolve()
tree = module / 'out/ath12k-src'
if not (tree / 'wifi7/hw.c').is_file():
    sys.exit(f'{tree}: not a prepared Ath12kWifi tree (run tools/prepare.sh first)')

# git apply as a strict patch(1): exact context (offsets allowed, no fuzz), and unlike Apple's patch a reversed
# check never silently turns into a forward one. The ceiling keeps git from treating an enclosing repository
# (the component checkout) as the patch root.
git = ['git', 'apply', '-p1']
env = dict(os.environ, GIT_CEILING_DIRECTORIES=str(tree.parent))
records = []
for name in names('series'):
    patch = here / name
    text = patch.read_text()
    targets = re.findall(r'^\+\+\+ b/(\S+)', text, re.M)
    if not targets:
        sys.exit(f'{name}: no targets')
    inputs = {}
    for target in targets:
        destination = tree / target
        data = destination.read_bytes()
        inputs[target] = data
        if destination.is_symlink():
            destination.unlink()
            destination.write_bytes(data)
    forward = subprocess.run([*git, '--check', str(patch)], cwd=tree, env=env, capture_output=True, text=True)
    if forward.returncode == 0:
        subprocess.run([*git, str(patch)], cwd=tree, env=env, check=True)
        state = 'applied'
    elif subprocess.run([*git, '--check', '-R', str(patch)], cwd=tree, env=env, capture_output=True).returncode == 0:
        state = 'already applied'
    else:
        sys.stderr.write(forward.stderr)
        sys.exit(f'{name}: does not apply to {tree}')
    for target in targets:
        records.append({'patch': name, 'target': target, 'state': state,
                        'patch_sha256': sha(patch.read_bytes()),
                        'input_sha256': sha(inputs[target]),
                        'output_sha256': sha((tree / target).read_bytes())})
    print(f'{name}: {state} ({", ".join(dict.fromkeys(targets))})')
records += own_sources(module, module / 'out/wuji-src')
(module / 'out/wuji-ath12k-patches.json').write_text(json.dumps(records, indent=2) + '\n')
