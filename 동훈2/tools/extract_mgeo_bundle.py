#!/usr/bin/env python3
"""Extract embedded MGeo JSON TextAssets from a UnityFS map bundle (read only).

Requires the system python3-lz4 package. Never modifies the source bundle.
"""
import argparse
import io
import json
import re
import struct
from pathlib import Path

import lz4.block


def unpack(stream, fmt):
    return struct.unpack('>' + fmt, stream.read(struct.calcsize('>' + fmt)))


def cstring(stream):
    result = bytearray()
    while True:
        char = stream.read(1)
        if not char:
            raise EOFError('Truncated UnityFS header')
        if char == b'\0':
            return result.decode()
        result.extend(char)


def decompress(data, size, flags):
    compression = flags & 63
    if compression in (2, 3):
        return lz4.block.decompress(data, uncompressed_size=size)
    if compression == 0:
        return data
    raise ValueError(f'Unsupported compression: {compression}')


def extract(bundle, destination):
    with bundle.open('rb') as stream:
        if cstring(stream) != 'UnityFS':
            raise ValueError('Expected UnityFS bundle')
        version, = unpack(stream, 'I')
        cstring(stream)
        cstring(stream)
        _, compressed, uncompressed, flags = unpack(stream, 'QIII')
        if version >= 7:
            stream.seek((stream.tell() + 15) // 16 * 16)
        if flags & 128:
            raise ValueError('End-of-file block tables are not supported')
        info = io.BytesIO(decompress(stream.read(compressed), uncompressed, flags))
        info.read(16)
        count, = unpack(info, 'I')
        blocks = [unpack(info, 'IIH') for _ in range(count)]
        if flags & 512:
            stream.seek((stream.tell() + 15) // 16 * 16)
        data = bytearray()
        for size, compressed, block_flags in blocks:
            data.extend(decompress(stream.read(compressed), size, block_flags))

    assets = {}
    for match in re.finditer(rb'(?:[a-z][a-z_]{1,40}_set|global_info)', data):
        start, end = match.span()
        name = match.group().decode()
        if start < 4 or struct.unpack_from('<I', data, start - 4)[0] != end - start:
            continue
        aligned = (end + 3) // 4 * 4
        size, = struct.unpack_from('<I', data, aligned)
        if not 0 < size <= len(data) - aligned - 4:
            continue
        raw = bytes(data[aligned + 4:aligned + 4 + size])
        try:
            parsed = json.loads(raw)
        except (ValueError, UnicodeError):
            continue
        if not isinstance(parsed, (list, dict)):
            continue
        if name in assets and assets[name][0] != raw:
            raise ValueError(f'Multiple different assets named {name}')
        assets[name] = (raw, parsed)

    for name in ('global_info', 'node_set', 'link_set'):
        if name not in assets:
            raise ValueError(f'Missing {name}; nothing saved')
    nodes = {node['idx'] for node in assets['node_set'][1]}
    for link in assets['link_set'][1]:
        if link['from_node_idx'] not in nodes or link['to_node_idx'] not in nodes:
            raise ValueError(f"Missing endpoint for {link['idx']}")
        if len(link['points']) < 2:
            raise ValueError(f"Insufficient points for {link['idx']}")
    destination.mkdir(parents=True, exist_ok=True)
    for name, (raw, _) in assets.items():
        target = destination / (name + '.json')
        if target.exists():
            raise FileExistsError(target)
    for name, (raw, parsed) in assets.items():
        (destination / (name + '.json')).write_bytes(raw)
        print(f'{name}.json: {len(parsed)} entries')
    print('All link endpoints reference existing nodes.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bundle', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    extract(args.bundle, args.destination)
