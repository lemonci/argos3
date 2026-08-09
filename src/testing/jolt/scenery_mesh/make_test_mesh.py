#!/usr/bin/env python3
"""
Write wall.gltf, the test asset for scenery mesh collision.

A single box wall, 0.2 m thick, standing across the path of a robot
driving along +x. Nothing here needs a modelling tool, and committing
the generator alongside the asset keeps the test auditable: the exact
vertex positions are what the assertions are written against.

Every triangle is wound INWARD, so from outside the box the robot only
ever sees back faces. That is deliberate. Physics engines treat mesh
triangles as one-sided, and imported art assets routinely contain
faces wound the wrong way; a wall like this is the failure the entity's
double_sided attribute exists to absorb, so the test asset is the bad
case rather than the good one.

Coordinates are written Z-up, matching ARGoS, so the test does not have
to rotate the asset to stand it upright. Real glTF exports are usually
Y-up and do need orientation="0,0,90"; that path is exercised by the
Bistro demo rather than here.

Usage:  make_test_mesh.py > wall.gltf
"""
import base64
import json
import struct
import sys

# Wall spanning x 0.9..1.1, y -1..1, z 0..0.6
X0, X1 = 0.9, 1.1
Y0, Y1 = -1.0, 1.0
Z0, Z1 = 0.0, 0.6

CORNERS = [
    (X0, Y0, Z0), (X1, Y0, Z0), (X1, Y1, Z0), (X0, Y1, Z0),
    (X0, Y0, Z1), (X1, Y0, Z1), (X1, Y1, Z1), (X0, Y1, Z1),
]

# Outward-facing (counter-clockwise seen from outside) box triangles
OUTWARD = [
    (0, 3, 2), (0, 2, 1),   # bottom, -z
    (4, 5, 6), (4, 6, 7),   # top, +z
    (0, 1, 5), (0, 5, 4),   # -y
    (3, 7, 6), (3, 6, 2),   # +y
    (0, 4, 7), (0, 7, 3),   # -x
    (1, 2, 6), (1, 6, 5),   # +x
]
# Reversed: the whole wall is inside out
TRIANGLES = [(c, b, a) for a, b, c in OUTWARD]


def main():
    positions = b"".join(struct.pack("<3f", *c) for c in CORNERS)
    indices = b"".join(struct.pack("<3H", *t) for t in TRIANGLES)
    # Accessor byte offsets must be aligned to their component size
    pad = (-len(positions)) % 4
    buffer = positions + b"\x00" * pad + indices
    gltf = {
        "asset": {
            "version": "2.0",
            "generator": "argos3 src/testing/jolt/scenery_mesh/make_test_mesh.py",
        },
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0, "name": "wall"}],
        "meshes": [{
            "name": "wall",
            "primitives": [{
                "attributes": {"POSITION": 0},
                "indices": 1,
                "material": 0,
                "mode": 4,
            }],
        }],
        # Named so the test can also exercise exclude_material
        "materials": [{"name": "TestWall_Concrete"}],
        "accessors": [
            {"bufferView": 0, "componentType": 5126, "count": len(CORNERS),
             "type": "VEC3",
             "min": [X0, Y0, Z0], "max": [X1, Y1, Z1]},
            {"bufferView": 1, "componentType": 5123,
             "count": len(TRIANGLES) * 3, "type": "SCALAR"},
        ],
        "bufferViews": [
            {"buffer": 0, "byteOffset": 0, "byteLength": len(positions),
             "target": 34962},
            {"buffer": 0, "byteOffset": len(positions) + pad,
             "byteLength": len(indices), "target": 34963},
        ],
        "buffers": [{
            "byteLength": len(buffer),
            "uri": "data:application/octet-stream;base64,"
                   + base64.b64encode(buffer).decode("ascii"),
        }],
    }
    json.dump(gltf, sys.stdout, indent=1)
    sys.stdout.write("\n")


if __name__ == "__main__":
    main()
