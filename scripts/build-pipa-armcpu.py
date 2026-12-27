#!/usr/bin/env python3
"""Compile ArmCpu with dynamic GICD_TYPER SPI-IPI base for SM8250 (960 INTIDs -> base 952).

Upstream UniXNU drivers/ArmCpu/ArmCpu.cpp hardcodes kIpiSpiBase (1004 in the 2026-12 ArmCpu, 1008 before) (valid on
1020-INTID GICv3 distributors such as SM8550, out of range on SM8250's 960-INTID
GICv3, causing armcpu-spi-ipi=1 to deliver 0 IPIs). This script stages ArmCpu.cpp
with dynamic armcpu_spi_ipi_base = min(1008, capped_interrupts - 8) (= 952 on
SM8250), compiles with -Werror, audits the object, and writes build/armcpu/libArmCpu.a.
"""
import json
from pathlib import Path
import subprocess
import sys

from kernel_target import TRIPLE, check_object

ROOT = Path(__file__).resolve().parents[1]
src_orig = ROOT / 'drivers/ArmCpu/ArmCpu.cpp'
if not src_orig.is_file():
    sys.exit(f'build-pipa-armcpu: missing {src_orig}')

out = ROOT / 'build/armcpu'
out.mkdir(parents=True, exist_ok=True)

text = src_orig.read_text()
if 'volatile uint32_t armcpu_spi_ipi_base = 0;' not in text:
    replacements = [
        (
            'volatile uint64_t armcpu_ipi_sent = 0;       // SGIs the kernel asked ArmCpu::signalCPU to send\n',
            'volatile uint64_t armcpu_ipi_sent = 0;       // SGIs the kernel asked ArmCpu::signalCPU to send\n'
            'volatile uint32_t armcpu_spi_ipi_base = 0;   // INTID of the SPI that stands for IPI to core 0 (1004 on 1020-INTID GICs, 952 on SM8250)\n',
        ),
        (
            "static const uint32_t kIpiSpiBase = 1004;   // INTIDs 1004..1019 stand for 'IPI to logical core 0..15'\n"
            'static_assert (kIpiSpiBase + ARMCPU_SMP_SLOTS <= 1020 && (kIpiSpiBase / 32) == ((kIpiSpiBase + ARMCPU_SMP_SLOTS - 1) / 32),\n'
            '               "SPI IPI range must stay within one GICD word and below special INTID 1020");\n',
            "// Software-pended SPIs [kIpiSpiBase ..] stand for 'IPI to logical core 0..'. SM8250's GICD has 960 INTIDs, so initDistributor\n"
            "// moves the base from 1004 down to its top 8 (952); the 8 cores stay inside one GICD word.\n"
            'static uint32_t kIpiSpiBase = 1004;\n',
        ),
        (
            '  unsigned interrupts = ((read32 (dist, 4) & 31) + 1) * 32;\n'
            '  for (unsigned id = 32; id < interrupts && id < 1020; id += 32) {',
            '  unsigned interrupts = ((read32 (dist, 4) & 31) + 1) * 32;\n'
            '  if (interrupts < 1020) { kIpiSpiBase = interrupts >= 40 ? interrupts - 8U : 1004U; }\n'
            '  armcpu_spi_ipi_base = kIpiSpiBase;\n'
            '  for (unsigned id = 32; id < interrupts && id < 1020; id += 32) {',
        ),
    ]
    for old, new in replacements:
        if old not in text:
            sys.exit(f'build-pipa-armcpu: expected pattern not found in ArmCpu.cpp:\n{old}')
        text = text.replace(old, new, 1)

staged = out / 'ArmCpu.cpp'
staged.write_text(text)

recipe = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
record = json.loads(recipe.read_text().strip().rstrip(','))
destination = out / 'ArmCpu.o'
arguments = record['arguments']
command = []
index = 0
while index < len(arguments):
    value = arguments[index]
    if value == record['file']:
        command.append(str(staged))
    elif value == '-o':
        command.extend(['-o', str(destination)])
        index += 1
    elif value == '-Xclang' and arguments[index + 1].startswith('-W'):
        index += 1
    elif not value.startswith('-W'):
        command.append(value)
    index += 1
command.extend([
    '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
    '-Wno-c99-designator', '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion',
    '-Wno-unnecessary-virtual-specifier',
    '-I', str(src_orig.parent),
    '-I', str(ROOT / '.cache/xnu-work/osfmk'),
])
(out / 'compile-command.json').write_text(json.dumps(command, indent=2) + '\n')
result = subprocess.run(command, cwd=record['directory'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
(out / 'compile.log').write_text(result.stdout)
if result.returncode:
    raise SystemExit(result.stdout[-3500:])
check_object(destination.read_bytes(), 'ArmCpu')
archive = out / 'libArmCpu.a'
archive.unlink(missing_ok=True)
subprocess.run(['xcrun', 'ar', 'rcs', str(archive), str(destination)], check=True)
print(f'ArmCpu (pipa dynamic GICD SPI-IPI base): -Werror build and {TRIPLE} object audit passed')
