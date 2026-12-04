#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Embed compiled SPIR-V as aligned uint32_t arrays; build-time only."""
import struct
import sys
from pathlib import Path

output = ['/* Generated from isp.comp; do not edit. */', '#include <stdint.h>']
for stage in ('temporal', 'spatial', 'demosaic'):
    data = Path(sys.argv[1], stage + '.spv').read_bytes()
    words = struct.unpack('<' + 'I' * (len(data) // 4), data)
    assert words[0] == 0x07230203
    output.append('static const uint32_t ' + stage + '_spv[] = {')
    for start in range(0, len(words), 8):
        output.append(' ' + ','.join(f'0x{w:08x}' for w in words[start:start+8]) + ',')
    output.append('};')
Path(sys.argv[2]).write_text('\n'.join(output) + '\n')
