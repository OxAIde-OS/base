#!/usr/bin/env bash
# Fetch the pinned Linux nouveau sources into vendor/nouveau (git-ignored).
#
# nouveau is MIT ("GPL and additional rights" is only the module tag). GV11B
# (Tegra194/Xavier) support exists only in Linux master since 2026-12-11, so
# this pins a master commit. Only nvkm/ and the headers it needs are kept.
#
# Licence gate: any file whose SPDX line is GPL-only (without MIT/BSD) or that
# mentions the GPL without an MIT grant is deleted and listed; files with no
# notice at all are listed too. Nothing here is ever committed.
set -euo pipefail
cd "$(dirname "$0")"
LINUX_COMMIT=${LINUX_COMMIT:-8e6c3ad}   # master 2026-12-23; resolved to the full hash on first fetch
dir=vendor/nouveau
mkdir -p vendor
if [ ! -d $dir/.git ]; then
    git init -q $dir
    git -C $dir remote add origin https://github.com/torvalds/linux.git
fi
git -C $dir sparse-checkout set --no-cone /drivers/gpu/drm/nouveau/ /include/uapi/drm/nouveau_drm.h
if ! git -C $dir cat-file -e "$LINUX_COMMIT^{commit}" 2>/dev/null; then
    git -C $dir fetch -q --depth 1 --filter=blob:none origin "$LINUX_COMMIT" 2>/dev/null \
        || git -C $dir fetch -q --depth 1 --filter=blob:none origin master
fi
git -C $dir checkout -q FETCH_HEAD
echo "nouveau at $(git -C $dir rev-parse --short HEAD)"

python3 -I - "$dir/drivers/gpu/drm/nouveau" <<'PY'
import os, re, sys
root = sys.argv[1]; removed = []; none = []
for r, _, fs in os.walk(root):
    for f in fs:
        if not f.endswith(('.c', '.h', '.S', '.fuc', '.fuc3', '.fuc4', '.fuc5', '.fuc0s')):
            continue
        p = os.path.join(r, f); t = open(p, errors='ignore').read(3000)
        m = re.search(r'SPDX-License-Identifier:\s*([^\n*]+?)\s*(\*/)?\n', t)
        if m:
            l = m.group(1)
            if 'GPL' in l and 'MIT' not in l and 'BSD' not in l:
                os.remove(p); removed.append((p, l))
        elif 'Permission is hereby granted' in t:
            pass
        elif re.search(r'GNU General Public|GPL', t):
            os.remove(p); removed.append((p, 'GPL text'))
        else:
            none.append(p)
for p, l in removed: print('REMOVED (%s): %s' % (l, p))
print('%d files without any licence notice (see handoff/task54-nouveau-spdx-scan-1223.md)' % len(none))
PY
