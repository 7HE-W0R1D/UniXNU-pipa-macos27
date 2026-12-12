#!/usr/bin/env python3
"""Repack a pipa macOS boot.img so it fits the 192 MiB boot_a/boot_b partition.

The RAM disk of our images is a fixed 224 MiB FAT32 volume (label PIPAESP) holding
EFI/UniXNU/unixnu.toml and EFI/UniXNU/Payloads/*, about 179 MiB of files. This copies those
files into a new FAT32 volume just large enough, optionally edits the boot arguments in
unixnu.toml (e.g. drop pipa-restart-after=N for a persistent install), writes a new Android
boot header v1 ramdisk size and recomputes the v1 image ID. The UEFI ("kernel") part is kept
byte for byte.

usage: shrink-bootimg.py IN.img OUT.img [--drop-arg ARG ...] [--slack-mib N] [--limit-bytes N]
"""
import argparse, hashlib, math, struct, subprocess, sys, tempfile
from pathlib import Path

def image_id(parts):
    d = hashlib.sha1()
    for p in parts:
        d.update(p); d.update(struct.pack('<I', len(p)))
    return d.digest()

ap = argparse.ArgumentParser()
ap.add_argument('src', type=Path); ap.add_argument('dst', type=Path)
ap.add_argument('--drop-arg', action='append', default=[], help='remove boot argument tokens starting with this text')
ap.add_argument('--slack-mib', type=int, default=4)
ap.add_argument('--limit-bytes', type=int, default=0xC000000)
a = ap.parse_args()

img = a.src.read_bytes()
assert img[:8] == b'ANDROID!'
ks, _, rs = struct.unpack_from('<III', img, 8)
second = struct.unpack_from('<I', img, 24)[0]
page = struct.unpack_from('<I', img, 36)[0]
hver = struct.unpack_from('<I', img, 40)[0]
assert hver == 1 and second == 0, (hver, second)
dtbo_size = struct.unpack_from('<I', img, 1632)[0]
assert dtbo_size == 0, 'recovery dtbo not handled'
kpad = math.ceil(ks / page) * page
kernel = img[page:page + ks]
ram = img[page + kpad:page + kpad + rs]
assert img[576:596] == image_id([kernel, ram, b'', b'']), 'unexpected image ID layout'

with tempfile.TemporaryDirectory() as td:
    td = Path(td); old = td / 'old.img'; old.write_bytes(ram)
    tree = td / 'tree'; tree.mkdir()
    subprocess.run(['mcopy', '-s', '-n', '-i', str(old), '::/EFI', str(tree)], check=True)
    files = [p for p in tree.rglob('*') if p.is_file()]
    total = sum(p.stat().st_size for p in files)
    toml = tree / 'EFI/UniXNU/unixnu.toml'
    if a.drop_arg:
        text = toml.read_text()
        out = []
        for line in text.split('\n'):
            if line.startswith('args = "'):
                toks = line[len('args = "'):-1].split(' ')
                toks = [t for t in toks if not any(t.startswith(d) for d in a.drop_arg)]
                line = 'args = "' + ' '.join(toks) + '"'
            out.append(line)
        toml.write_text('\n'.join(out))
    label = 'PIPAESP'
    size = (total // (1 << 20) + a.slack_mib + 2) << 20
    new = td / 'new.img'
    subprocess.run(['dd', 'if=/dev/zero', f'of={new}', 'bs=1048576', f'count={size >> 20}'], check=True, capture_output=True)
    subprocess.run(['mformat', '-i', str(new), '-F', '-v', label, '::'], check=True)
    subprocess.run(['mcopy', '-s', '-i', str(new), str(tree / 'EFI'), '::/'], check=True)
    # verify every file round-trips
    chk = td / 'chk'; chk.mkdir()
    subprocess.run(['mcopy', '-s', '-n', '-i', str(new), '::/EFI', str(chk)], check=True)
    for p in files:
        q = chk / p.relative_to(tree)
        assert q.read_bytes() == p.read_bytes(), p
    ram2 = new.read_bytes()

hdr = bytearray(img[:page])
struct.pack_into('<I', hdr, 16, len(ram2))
hdr[576:596] = image_id([kernel, ram2, b'', b''])
rpad = math.ceil(len(ram2) / page) * page
outimg = bytes(hdr) + kernel + b'\0' * (kpad - ks) + ram2 + b'\0' * (rpad - len(ram2))
# anything after the ramdisk in the source (none expected for v1 without second/dtbo)
tail_start = page + kpad + math.ceil(rs / page) * page
assert len(img) <= tail_start + page, 'unexpected trailing data'
assert len(outimg) <= a.limit_bytes, f'{len(outimg)} B > limit {a.limit_bytes} B'
a.dst.write_bytes(outimg)
print(f'files {total} B, FAT {len(ram2)} B, image {len(outimg)} B (limit {a.limit_bytes}), sha256 {hashlib.sha256(outimg).hexdigest()}')
