#!/usr/bin/env python3
"""Compact box3d_benchmark_fixture_probe output into exact whole-frame SHA-256 goldens."""
import hashlib
import struct
import sys
from pathlib import Path

source = Path(sys.argv[1]).read_bytes()
output = bytearray()
offset = 0
for bodies in (10001, 1502, 2101, 4901):
    for frame in (0, 1, 10, 60, 180):
        header = struct.unpack_from("<6i", source, offset)
        if header[:2] != (frame, bodies):
            raise ValueError(f"unexpected frame header {header}")
        size = 24 + bodies * 104
        raw = source[offset:offset + size]
        if len(raw) != size:
            raise ValueError("truncated native frame")
        output.extend(raw[:24])
        output.extend(hashlib.sha256(raw).digest())
        offset += size
if offset != len(source):
    raise ValueError("unexpected trailing native frames")
Path(sys.argv[2]).write_bytes(output)
print(f"{len(source)} bytes, SHA-256 {hashlib.sha256(source).hexdigest()}")
