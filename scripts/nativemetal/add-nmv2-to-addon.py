#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Add NativeAdrenoMetalV2.bundle (build-nmv2-bundle.sh) to a pipa GPU addon, beside NativeAdrenoMetal.bundle.

usage: add-nmv2-to-addon.py ADDON_IN TRUST_IN ADDON_OUT TRUST_OUT --bundle DIR --work WORK [--report JSON]

WORK holds UniXNU/ and device/ (this repository). Steps:
  1. device scripts/rewrite-arm64e-pac.py (pac*/aut* -> NOP, reta* -> RET, bra*/blra* -> BR/BLR): pipa has no
     FEAT_PAuth. Test-only, like the rest of the image (behaviour as under sw-pac=canonical).
  2. ad-hoc 4 KiB signature (device scripts/codesign-adhoc.py), identifier org.blu-sharky.NativeAdrenoMetalV2.
  3. Pack as GPUBundles/NativeAdrenoMetalV2.bundle/... and append its CDHash to the trust bundle.
The old bundle is untouched; the kernel picks one with boot argument pipa-metal-v2.
"""
import argparse
import hashlib
import importlib.util
import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

BUNDLE = 'GPUBundles/NativeAdrenoMetalV2.bundle'
EXE_NAME = 'NativeAdrenoMetalV2'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('addon_in', type=Path)
    p.add_argument('trust_in', type=Path)
    p.add_argument('addon_out', type=Path)
    p.add_argument('trust_out', type=Path)
    p.add_argument('--bundle', type=Path, required=True)
    p.add_argument('--work', type=Path, required=True)
    p.add_argument('--report', type=Path)
    p.add_argument('--tool', type=Path, action='append', default=[], help='extra executable for the addon bin/')
    a = p.parse_args()
    addon = load(a.work / 'UniXNU/scripts/addon-add-dir.py', 'addon')
    rewriter = a.work / 'device/scripts/rewrite-arm64e-pac.py'
    signer = a.work / 'device/scripts/codesign-adhoc.py'
    files = [f for f in addon.read(a.addon_in) if not f[0].startswith(BUNDLE + '/')]
    report = {}
    with tempfile.TemporaryDirectory() as td:
        b = Path(td) / 'NativeAdrenoMetalV2.bundle'
        shutil.copytree(a.bundle, b, symlinks=False)
        sig = b / 'Contents/_CodeSignature'
        if sig.exists():
            shutil.rmtree(sig)
        exe = b / 'Contents/MacOS' / EXE_NAME
        out = subprocess.run([sys.executable, str(rewriter), str(exe), '--in-place', '--verify', '--stats', '--json'],
                             check=True, capture_output=True, text=True).stdout
        report['rewrite'] = out[out.index('{'):] if '{' in out else out
        signed = subprocess.check_output([sys.executable, str(signer), '--identifier',
                                          'org.blu-sharky.NativeAdrenoMetalV2', str(b)], text=True)
        m = re.search(r'\b([0-9a-f]{40})\b', signed)
        assert m, signed
        cd = m.group(1)
        for path in sorted(x for x in b.rglob('*') if x.is_file()):
            rel = BUNDLE + '/' + path.relative_to(b).as_posix()
            mode = 0o755 if path.name == EXE_NAME else 0o644
            body = path.read_bytes()
            report.setdefault('files', {})[rel] = hashlib.sha256(body).hexdigest()
            files.append((rel, mode, body))
        hashes = [cd]
        for tool in a.tool:
            t = Path(td) / tool.name
            shutil.copyfile(tool, t)
            subprocess.run([sys.executable, str(rewriter), str(t), '--in-place', '--verify'], check=True, capture_output=True)
            m = re.search(r'\b([0-9a-f]{40})\b', subprocess.check_output(
                [sys.executable, str(signer), '--identifier', 'org.unixnu.pipa.' + tool.name, str(t)], text=True))
            assert m
            hashes.append(m.group(1))
            files = [f for f in files if f[0] != 'bin/' + tool.name] + [('bin/' + tool.name, 0o755, t.read_bytes())]
            report.setdefault('tools', {})[tool.name] = m.group(1)
    addon.write(a.addon_out, files)
    subprocess.run([sys.executable, str(a.work / 'UniXNU/scripts/trust-append-module.py'), str(a.trust_in),
                    str(a.trust_out), *hashes], check=True)
    report['cdhash'] = cd
    if a.report:
        a.report.write_text(json.dumps(report, indent=2))
    print(f'nmv2 bundle {cd}')


if __name__ == '__main__':
    main()
