#!/usr/bin/env bash
# Proof that the system under test in the s12 held-out evaluation is the frozen fixed build: every file under install/ (symlinks resolved: install/ is a
# symlink install, so a path under it usually points into build/ or src/) is byte-identical to the same path under install_p4fix/ (the frozen copy of the
# fixed build, made with cp -aL, no symlinks). The driver (run_kidnap_heldout_s12.sh) calls this as a guard; make_manifest_s12.sh calls it after writing the manifest.
#
# Compared per path (relative to the install root), over the UNION of the files of both trees:
#   - the file set: a file only in install/ or only in install_p4fix/ is a FAILURE (new or missing file);
#   - the content (sha256 of the resolved target): any difference is a FAILURE;
#   - the executable bit of the resolved target (a binary that lost +x would not run): any difference is a FAILURE;
#   - a dangling symlink in either tree is a FAILURE.
# Python byte-code caches (`__pycache__/*.pyc`) are IGNORED by default (listed, not counted): python writes them next to a launch file the first time it is
# loaded (install/storeyloc_vio/share/storeyloc_vio/launch/__pycache__/vio.launch.cpython-312.pyc appeared that way on 2026-11-26 20:02 when another replay ran);
# they are not part of the build, python re-validates them against the source file's mtime and size, and the replays of the evaluation write them itself.
# --strict counts them as well (then the file sets must match exactly).
#
# Prints PASS / FAIL counts and exits 0 (PASS) or 1 (FAIL; also when a tree does not exist).
# usage: compare_system_s12.sh [--quiet] [--strict] [INSTALL_DIR [FROZEN_DIR]]     (run from anywhere; defaults: <workspace>/install <workspace>/install_p4fix)
#   --quiet : print only the failures and the summary (the driver uses it).
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../../../.." && pwd); cd "$WS"
QUIET=0; STRICT=0; ARGS=()
for a in "$@"; do case "$a" in --quiet) QUIET=1;; --strict) STRICT=1;; *) ARGS+=("$a");; esac; done
A=${ARGS[0]:-install}
B=${ARGS[1]:-install_p4fix}
python3 -I - "$A" "$B" "$QUIET" "$STRICT" <<'PY'
import hashlib, os, sys
a_root, b_root, quiet, strict = sys.argv[1], sys.argv[2], sys.argv[3] == '1', sys.argv[4] == '1'
for r in (a_root, b_root):
    if not os.path.isdir(r):
        print('FAIL: %s is not a directory' % r); sys.exit(1)

def is_cache(rel):
    return '__pycache__' in rel.split(os.sep)

def walk(root):
    """{relative path: absolute path} of every file under root, following symlinks (files and directories); dangling links are returned separately."""
    files, dangling = {}, []
    for d, ds, fs in os.walk(root, followlinks=True):
        for f in fs:
            p = os.path.join(d, f)
            if os.path.exists(p):
                files[os.path.relpath(p, root)] = p
            else:
                dangling.append(os.path.relpath(p, root))
    for d, ds, fs in os.walk(root, followlinks=False):   # dangling links (to a missing file or directory) are not listed by the walk above
        for n in ds + fs:
            p = os.path.join(d, n)
            if os.path.islink(p) and not os.path.exists(p):
                rel = os.path.relpath(p, root)
                if rel not in dangling:
                    dangling.append(rel)
    return files, sorted(dangling)

def sha(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for blk in iter(lambda: f.read(1 << 20), b''):
            h.update(blk)
    return h.hexdigest()

A, dA = walk(a_root)
B, dB = walk(b_root)
ign_a = sorted(k for k in A if is_cache(k)) if not strict else []
ign_b = sorted(k for k in B if is_cache(k)) if not strict else []
ka = set(A) - set(ign_a); kb = set(B) - set(ign_b)
fail = []; npass = 0; n_link = sum(1 for k in ka if os.path.islink(A[k]))
for k in sorted(ka | kb):
    if k not in kb:
        fail.append('ONLY IN %s: %s' % (a_root, k)); print(fail[-1]); continue
    if k not in ka:
        fail.append('ONLY IN %s: %s' % (b_root, k)); print(fail[-1]); continue
    ha, hb = sha(A[k]), sha(B[k])
    xa, xb = os.stat(A[k]).st_mode & 0o111, os.stat(B[k]).st_mode & 0o111
    if ha != hb:
        fail.append('DIFFERENT CONTENT: %s  (%s %s, %s %s)' % (k, a_root, ha[:12], b_root, hb[:12])); print(fail[-1])
    elif bool(xa) != bool(xb):
        fail.append('DIFFERENT EXEC BIT: %s  (%s %s, %s %s)' % (k, a_root, oct(xa), b_root, oct(xb))); print(fail[-1])
    else:
        npass += 1
        if not quiet:
            print('SAME  %s' % k)
for k in dA:
    fail.append('DANGLING SYMLINK in %s: %s' % (a_root, k)); print(fail[-1])
for k in dB:
    fail.append('DANGLING SYMLINK in %s: %s' % (b_root, k)); print(fail[-1])
if ign_a or ign_b:
    only = sorted((set(ign_a) ^ set(ign_b)))
    print('ignored python byte-code caches (__pycache__/*.pyc; not counted, --strict counts them): %d in %s, %d in %s%s' % (
        len(ign_a), a_root, len(ign_b), b_root, '; present in only one of the two: ' + ', '.join(only) if only else ''))
print('files compared: %d (%s: %d files, %d of them symlinks, resolved; %s: %d files); PASS %d, FAIL %d' % (
    len(ka | kb), a_root, len(ka), n_link, b_root, len(kb), npass, len(fail)))
if fail:
    print('RESULT: FAIL (%d problem(s)): %s is not byte-identical to the frozen fixed build %s' % (len(fail), a_root, b_root)); sys.exit(1)
print('RESULT: PASS: every file of %s (symlinks resolved) is byte-identical to %s' % (a_root, b_root))
PY
