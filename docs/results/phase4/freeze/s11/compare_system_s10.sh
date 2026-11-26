#!/usr/bin/env bash
# Proof that the system under test in the s11 held-out evaluation is the s10 one, untouched since the s10 freeze.
# For every path present in BOTH manifests (manifest_kidnap.sha256 = s10 freeze, manifest_s11.sha256) it prints whether the two recorded hashes match.
# It FAILS (exit 1) when
#   - any shared path (binary, source, launch file, parameter file, map, visual DB, script) has different hashes in the two manifests, or
#   - an entry of the s10 manifest that is not s10-specific (everything except the s10 recording, the s10 trial files and the s10 driver) is missing from
#     the s11 manifest (the s11 freeze would then not cover part of the s10 system), or
#   - a shared file on disk no longer has the hash the s10 manifest recorded (three-way check; skip with --no-disk), or either manifest is missing.
# Entries only in the s11 manifest are listed as NEW (the s11 inputs and the new s11 scripts); they are informational.
#
# usage: compare_system_s10.sh [--quiet] [--no-disk] [S10_MANIFEST [S11_MANIFEST]]     (run from anywhere; paths in the manifests are workspace-relative)
#   --quiet : print only the differences and the summary (the driver uses it).
# Defaults: data/results/phase4/heldout/freeze/manifest_kidnap.sha256 and data/results/phase4/heldout_s11/freeze/manifest_s11.sha256.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../../../.." && pwd); cd "$WS"
QUIET=0; DISK=1; ARGS=()
for a in "$@"; do case "$a" in --quiet) QUIET=1;; --no-disk) DISK=0;; *) ARGS+=("$a");; esac; done
M10=${ARGS[0]:-data/results/phase4/heldout/freeze/manifest_kidnap.sha256}
M11=${ARGS[1]:-data/results/phase4/heldout_s11/freeze/manifest_s11.sha256}
python3 - "$M10" "$M11" "$QUIET" "$DISK" <<'PY'
import hashlib, os, re, sys
m10, m11, quiet, disk = sys.argv[1], sys.argv[2], sys.argv[3] == '1', sys.argv[4] == '1'
for m in (m10, m11):
    if not os.path.isfile(m):
        print('FAIL: manifest %s does not exist' % m); sys.exit(1)

def read(p):
    d = {}
    for ln in open(p):
        ln = ln.rstrip('\n')
        if not ln.strip():
            continue
        h, f = re.match(r'(\S+)\s+\*?(.*)$', ln).groups()
        d[f] = h
    return d

a, b = read(m10), read(m11)
S10_ONLY = re.compile(r'^data/sim/three_floor_identical/s10/|^data/results/phase4/heldout/(kidnap/|run_kidnap_heldout\.sh$)')

def cat(p):
    if re.match(r'^install(_vio5)?/', p): return 'binary'
    if re.match(r'^src/[^/]+/(src|include)/', p) or re.search(r'(CMakeLists\.txt|package\.xml)$', p) or p == 'storeyloc.repos': return 'source'
    if '/launch/' in p: return 'launch'
    if p.startswith('data/maps/p3_s06b_visual/'): return 'visual_db'
    if p.startswith('data/maps/'): return 'map'
    if '/config/' in p or p.startswith('config/') or p == 'scripts/env_localhost.sh': return 'param'
    if '/scripts/' in p: return 'script'
    return 'other'

common = [p for p in a if p in b]
n = {}; fail = []
for p in common:
    c = cat(p); same = a[p] == b[p]
    n.setdefault(c, [0, 0]); n[c][0 if same else 1] += 1
    if not same:
        fail.append('DIFF    %-9s %s  s10 %s  s11 %s' % (c, p, a[p][:12], b[p][:12]))
        print(fail[-1])
    elif not quiet:
        print('SAME    %-9s %s' % (c, p))
missing = [p for p in a if p not in b and not S10_ONLY.match(p)]
for p in missing:
    fail.append('MISSING %-9s %s  (in the s10 manifest, not in the s11 manifest)' % (cat(p), p)); print(fail[-1])
new = [p for p in b if p not in a]
if not quiet:
    for p in new:
        print('NEW     %-9s %s' % (cat(p), p))
if disk:
    bad = 0
    for p in common:
        if not os.path.isfile(p):
            h = None
        else:
            hh = hashlib.sha256()
            with open(p, 'rb') as f:
                for blk in iter(lambda: f.read(1 << 20), b''):
                    hh.update(blk)
            h = hh.hexdigest()
        if h != a[p]:
            bad += 1; fail.append('DISK    %-9s %s  on disk %s, s10 manifest %s' % (cat(p), p, 'missing' if h is None else h[:12], a[p][:12])); print(fail[-1])
print('shared entries: %d (%s); only in s10 manifest and s10-specific (recording, s10 trials, s10 driver): %d; only in s11 manifest (new): %d; s10 entries missing from s11: %d%s' % (
    len(common), ', '.join('%s %d same%s' % (c, v[0], ' / %d DIFFERENT' % v[1] if v[1] else '') for c, v in sorted(n.items())),
    len([p for p in a if p not in b and S10_ONLY.match(p)]), len(new), len(missing), '; disk check %s' % ('on' if disk else 'off')))
if fail:
    print('RESULT: FAIL (%d problem(s)): the s11 freeze does not carry the s10 system unchanged' % len(fail)); sys.exit(1)
print('RESULT: PASS: all %d shared entries are identical in the s10 and s11 manifests%s' % (len(common), ' and on disk' if disk else ''))
PY
