#!/usr/bin/env python3
"""Stress test only. Copy an LIO cache, adding a linear x drift to odometry, never to the scans."""
import argparse
import math
from pathlib import Path
import struct


def inject(source, output, speed):
    if not math.isfinite(speed):
        raise ValueError("Expected finite drift speed in m/s")
    header = struct.Struct("=8dI")
    with source.open('rb') as src, output.open('xb') as dst:
        if src.read(8) != b'SLIOFR01':
            raise ValueError('Expected SLIOFR01')
        dst.write(b'SLIOFR01')
        start = None
        while True:
            record = src.read(header.size)
            if not record:
                break
            fields = list(header.unpack(record))
            if start is None:
                start = fields[0]
            fields[1] += speed * (fields[0] - start)
            count = fields[-1]
            if not 0 < count <= 2000000:
                raise ValueError('Invalid scan size')
            points = src.read(count * 12)
            if len(points) != count * 12:
                raise ValueError('Incomplete point data')
            dst.write(header.pack(*fields))
            dst.write(points)
        if start is None:
            raise ValueError('Empty cache')
        print(f'Injected {speed} m/s x drift. Final displacement {speed * (fields[0] - start):.6f} m')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--speed", type=float, default=.005)
    args = parser.parse_args()
    inject(args.source, args.output, args.speed)
