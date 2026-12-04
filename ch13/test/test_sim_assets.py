"""Check scene texture references and PNG integrity, including installed assets."""
import hashlib
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET
import zlib


def main():
    world = Path(sys.argv[1]).resolve()
    root = ET.parse(world).getroot()
    materials = root.findall(".//visual/material/pbr/metal")
    assert len(materials) == 9, "Expected floor, four walls and four obstacles"
    hashes = set()
    total = 0
    for material in materials:
        uri = material.findtext("albedo_map")
        if not uri:
            ground = root.find(".//model[@name='ground_plane']/link/visual/material")
            assert material is ground.find("pbr/metal"), "Only the floor may be texture-free"
            assert ground.findtext("diffuse") == "1 1 1 1", "Untextured floor must be white"
            assert material.findtext("metalness") == "0"
            assert material.findtext("roughness") == "1"
            continue
        path = world.parent / uri
        data = path.read_bytes()
        assert data[:8] == b"\x89PNG\r\n\x1a\n", path
        offset, compressed = 8, bytearray()
        width = height = 0
        ended = False
        while offset < len(data):
            size = struct.unpack_from(">I", data, offset)[0]
            kind = data[offset+4:offset+8]
            payload = data[offset+8:offset+8+size]
            crc = struct.unpack_from(">I", data, offset+8+size)[0]
            assert zlib.crc32(kind + payload) & 0xffffffff == crc, path
            if kind == b"IHDR":
                width, height, depth, color, _, _, interlace = struct.unpack(">IIBBBBB", payload)
                assert depth == 8 and color == 2 and interlace == 0, path
            elif kind == b"IDAT":
                compressed.extend(payload)
            elif kind == b"IEND":
                ended = True
            offset += size + 12
        assert ended and width > 0 and height > 0, path
        raw = zlib.decompress(compressed)
        assert len(raw) == height * (width * 3 + 1), path
        assert len(set(raw)) > 30, "Texture lacks intensity variation"
        hashes.add(hashlib.sha256(data).hexdigest())
        total += len(data)
    textured_count = sum(m.find("albedo_map") is not None for m in materials)
    assert len(hashes) == textured_count, "Textured surfaces must use distinct textures"
    assert root.find(".//model[@name='east_checkerboard']") is None
    print(f"{textured_count} distinct PNG textures valid and locally resolvable, {total} bytes: {world}")


if __name__ == "__main__":
    main()
