#!/usr/bin/env python3
"""Generate deterministic, non-periodic visual landmarks using only stdlib.

These are synthetic SLAM test textures, not trained visual vocabulary or
AprilTags. Checked-in PNG files make simulation independent of this script.
"""
import random
import struct
import zlib
import argparse
import math
from pathlib import Path


SPECS = {
    "north": (2048, 512, 11, (210, 182, 168), 64),
    "south": (2048, 512, 23, (173, 196, 220), 64),
    "east": (2048, 512, 37, (178, 211, 185), 64),
    "west": (2048, 512, 53, (218, 209, 170), 64),
    "block_a": (512, 512, 83, (218, 163, 155), 64),
    "block_b": (512, 512, 97, (222, 207, 153), 64),
    "block_c": (512, 512, 109, (165, 212, 175), 64),
    "block_d": (512, 512, 127, (221, 184, 148), 64),
}


def texture(width, height, seed, background, cell):
    rng = random.Random(seed)
    pixels = bytearray(bytes(background) * (width * height))

    def rect(x, y, w, h, color):
        x0, x1 = max(0, x), min(width, x + w)
        y0, y1 = max(0, y), min(height, y + h)
        if x1 <= x0 or y1 <= y0:
            return
        row = bytes(color) * (x1 - x0)
        for yy in range(y0, y1):
            start = (yy * width + x0) * 3
            pixels[start:start + len(row)] = row

    # Random positions, scales, tones and asymmetric notches produce unique
    # neighborhoods at several scales without fine per-pixel white noise.
    for y in range(0, height, cell):
        for x in range(0, width, cell):
            px, py = x + rng.randrange(cell // 3), y + rng.randrange(cell // 3)
            w, h = rng.randrange(cell // 3, cell), rng.randrange(cell // 3, cell)
            value = rng.randrange(15, 65)
            color = (value, value, value)
            rect(px, py, w, h, color)
            inset = rng.randrange(3, max(4, cell // 7))
            rect(px + inset, py + inset, w // 2, h // 2, (238, 235, 228))
            rect(px + w // 2, py + h // 2, w // 2 + 2, h // 3, background)
            # Independent small landmark breaks similarity of the large motif.
            sx, sy = x + rng.randrange(cell), y + rng.randrange(cell)
            size = rng.randrange(3, max(4, cell // 5))
            rect(sx, sy, size, size + 3, (245, 245, 240))
    rows = b"".join(b"\x00" + pixels[y*width*3:(y+1)*width*3]
                    for y in range(height))

    def chunk(kind, data):
        return (struct.pack(">I", len(data)) + kind + data +
                struct.pack(">I", zlib.crc32(kind + data) & 0xffffffff))

    return (b"\x89PNG\r\n\x1a\n" +
            chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)) +
            chunk(b"IDAT", zlib.compress(rows, 9)) + chunk(b"IEND", b""))


def floor_texture():
    """Matte, non-grid floor marks with landmarks at several spatial scales."""
    width = height = 2048
    rng = random.Random(71)
    pixels = bytearray(bytes((170, 175, 169)) * (width * height))
    palette = ((62, 79, 83), (90, 103, 95), (130, 105, 84),
               (197, 204, 192), (216, 196, 156), (111, 116, 120))

    def polygon(cx, cy, radius, color):
        count = rng.randrange(5, 10)
        phase = rng.random() * 2 * math.pi
        stretch = rng.uniform(0.65, 1.4)
        vertices = []
        for i in range(count):
            angle = phase + 2 * math.pi * i / count
            r = radius * rng.uniform(0.7, 1.2)
            vertices.append((cx + r * math.cos(angle) * stretch,
                             cy + r * math.sin(angle) / stretch))
        low = max(0, math.floor(min(y for _, y in vertices)))
        high = min(height - 1, math.ceil(max(y for _, y in vertices)))
        for y in range(low, high + 1):
            crossings = []
            for a, b in zip(vertices, vertices[1:] + vertices[:1]):
                if (a[1] <= y + 0.5 < b[1] or
                        b[1] <= y + 0.5 < a[1]):
                    crossings.append(a[0] + (y + 0.5 - a[1]) *
                                     (b[0] - a[0]) / (b[1] - a[1]))
            crossings.sort()
            for left, right in zip(crossings[::2], crossings[1::2]):
                x0 = max(0, math.ceil(left))
                x1 = min(width, math.ceil(right))
                if x1 > x0:
                    start = (y * width + x0) * 3
                    pixels[start:start + (x1 - x0) * 3] = bytes(color) * (x1 - x0)

    # Large, medium and small landmarks overlap irregularly, with no cell grid.
    for count, min_radius, max_radius in ((230, 30, 100),
                                          (1200, 10, 32),
                                          (1600, 4, 12)):
        for _ in range(count):
            polygon(rng.randrange(width), rng.randrange(height),
                    rng.uniform(min_radius, max_radius), rng.choice(palette))

    rows = b"".join(b"\x00" + pixels[y*width*3:(y+1)*width*3]
                    for y in range(height))

    def chunk(kind, data):
        return (struct.pack(">I", len(data)) + kind + data +
                struct.pack(">I", zlib.crc32(kind + data) & 0xffffffff))

    return (b"\x89PNG\r\n\x1a\n" +
            chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)) +
            chunk(b"IDAT", zlib.compress(rows, 9)) + chunk(b"IEND", b""))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--floor-only", action="store_true",
                        help="Regenerate only the floor texture")
    args = parser.parse_args()
    target = Path(__file__).resolve().parents[1] / "worlds/materials/textures"
    target.mkdir(parents=True, exist_ok=True)
    if not args.floor_only:
        for name, spec in SPECS.items():
            result = texture(*spec)
            (target / (name + ".png")).write_bytes(result)
            print(f"{name}.png: {len(result)} bytes")
    result = floor_texture()
    (target / "floor.png").write_bytes(result)
    print(f"floor.png: {len(result)} bytes")


if __name__ == "__main__":
    main()
