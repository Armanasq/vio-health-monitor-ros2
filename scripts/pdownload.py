#!/usr/bin/env python3
"""Parallel ranged download. The ETH Research Collection throttles each connection
(~0.4 MB/s) and HEAD returns no Content-Length, so aria2c cannot split the file.
Usage: pdownload.py URL OUT SIZE MD5. Chunks are resumable curl range requests;
the joined file is MD5-verified against the repository's published checksum."""
import hashlib, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

url, out, size, md5 = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
CH = 64 << 20
parts = [(i, s, min(s + CH, size) - 1) for i, s in enumerate(range(0, size, CH))]
pdir = out + '.parts'
os.makedirs(pdir, exist_ok=True)


def get(p):
    i, a, b = p
    f, n = f'{pdir}/{i:05d}', b - a + 1
    for _ in range(50):
        have = os.path.getsize(f) if os.path.exists(f) else 0
        if have == n:
            return
        if have > n:
            os.remove(f)
            continue
        with open(f, 'ab') as fh:
            subprocess.run(['curl', '-sfL', '-A', 'Mozilla/5.0', '--max-time', '900',
                            '-r', f'{a + have}-{b}', url], stdout=fh)
    raise RuntimeError(f'chunk {i} failed')


if not (os.path.exists(out) and os.path.getsize(out) == size):
    with ThreadPoolExecutor(int(os.environ.get('NCONN', 24))) as ex:
        list(ex.map(get, parts))
    with open(out, 'wb') as o:
        for i, _, _ in parts:
            with open(f'{pdir}/{i:05d}', 'rb') as f:
                while (buf := f.read(1 << 24)):
                    o.write(buf)
h = hashlib.md5()
with open(out, 'rb') as f:
    while (buf := f.read(1 << 24)):
        h.update(buf)
ok = h.hexdigest() == md5
print(f'{os.path.basename(out)}: {"OK" if ok else "FAILED"} md5={h.hexdigest()} size={size}', flush=True)
if ok:
    subprocess.run(['rm', '-rf', pdir])
sys.exit(0 if ok else 1)
