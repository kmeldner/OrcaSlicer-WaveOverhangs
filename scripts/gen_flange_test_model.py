#!/usr/bin/env python3
"""Generate a long, low "flanged bar" test model for the thermal dwell guard live print.

A long rectangular core stands on the plate, and a cap on top overhangs it by a few
millimetres on ALL four sides, so the wave overhangs print a continuous ring around the
part on every cap layer. Compared with the cantilever model (`gen_overhang_test_model.py`)
the overhang is short enough to hold (5-6 mm instead of 20 mm) and runs around the full
perimeter, which gives a long, slow, repeatable wave print.

    z
    ^
    |   +-----------------------------------------+   z = core_h + cap_t
    |   |                 cap                     |
    |   +-------+-------------------------+-------+   z = core_h   <-- ring underside (overhang)
    |     flange|          core           |flange
    |           |                         |
    |           +-------------------------+           z = 0
    +------------------------------------------------> x

Two (or more) identical copies are placed side by side along Y in one STL, so the file can
be imported as one object and split into parts, or copied further on the plate.

Usage:
    python3 gen_flange_test_model.py --output flange_test.stl
    python3 gen_flange_test_model.py --length 80 --width 12 --core-height 5 --flange 5.5 \
        --cap-thickness 4 --copies 2 --gap 12 --output flange_test.stl
"""

import argparse
import struct
import sys


def print_error(msg):
    print(f"\033[91m[ERROR]\033[0m {msg}")


def print_ok(msg):
    print(f"\033[92m[OK]\033[0m {msg}")


def quad(a, b, c, d):
    """Two triangles for the quad a-b-c-d (counter-clockwise seen from outside)."""
    return [(a, b, c), (a, c, d)]


def flanged_bar(length, width, core_h, flange, cap_t, x0=0.0, y0=0.0):
    """Closed, outward-wound triangle list for one flanged bar with its corner at (x0, y0, 0)."""
    # Core footprint (inner rectangle) and cap footprint (outer rectangle).
    ix0, ix1 = x0 + flange, x0 + flange + length
    iy0, iy1 = y0 + flange, y0 + flange + width
    ox0, ox1 = x0, x0 + length + 2 * flange
    oy0, oy1 = y0, y0 + width + 2 * flange
    z1 = core_h             # ring underside / top of the core
    z2 = core_h + cap_t     # cap top

    tris = []
    # Core bottom (faces -Z): clockwise seen from above = counter-clockwise from below.
    tris += quad((ix0, iy0, 0.0), (ix0, iy1, 0.0), (ix1, iy1, 0.0), (ix1, iy0, 0.0))
    # Core side walls, z 0..z1 (outward normals).
    tris += quad((ix0, iy0, 0.0), (ix1, iy0, 0.0), (ix1, iy0, z1), (ix0, iy0, z1))  # -Y
    tris += quad((ix1, iy0, 0.0), (ix1, iy1, 0.0), (ix1, iy1, z1), (ix1, iy0, z1))  # +X
    tris += quad((ix1, iy1, 0.0), (ix0, iy1, 0.0), (ix0, iy1, z1), (ix1, iy1, z1))  # +Y
    tris += quad((ix0, iy1, 0.0), (ix0, iy0, 0.0), (ix0, iy0, z1), (ix0, iy1, z1))  # -X
    # Ring underside at z1 (faces -Z): four trapezoids between the inner and outer rectangles.
    # Shares its inner edges with the core walls and its outer edges with the cap walls, so
    # the mesh has no T-junctions.
    tris += quad((ox0, oy0, z1), (ix0, iy0, z1), (ix1, iy0, z1), (ox1, oy0, z1))  # -Y strip
    tris += quad((ox1, oy0, z1), (ix1, iy0, z1), (ix1, iy1, z1), (ox1, oy1, z1))  # +X strip
    tris += quad((ox1, oy1, z1), (ix1, iy1, z1), (ix0, iy1, z1), (ox0, oy1, z1))  # +Y strip
    tris += quad((ox0, oy1, z1), (ix0, iy1, z1), (ix0, iy0, z1), (ox0, oy0, z1))  # -X strip
    # Cap side walls, z1..z2.
    tris += quad((ox0, oy0, z1), (ox1, oy0, z1), (ox1, oy0, z2), (ox0, oy0, z2))  # -Y
    tris += quad((ox1, oy0, z1), (ox1, oy1, z1), (ox1, oy1, z2), (ox1, oy0, z2))  # +X
    tris += quad((ox1, oy1, z1), (ox0, oy1, z1), (ox0, oy1, z2), (ox1, oy1, z2))  # +Y
    tris += quad((ox0, oy1, z1), (ox0, oy0, z1), (ox0, oy0, z2), (ox0, oy1, z2))  # -X
    # Cap top (faces +Z).
    tris += quad((ox0, oy0, z2), (ox1, oy0, z2), (ox1, oy1, z2), (ox0, oy1, z2))
    return tris


def normal(tri):
    (ax, ay, az), (bx, by, bz), (cx, cy, cz) = tri
    ux, uy, uz = bx - ax, by - ay, bz - az
    vx, vy, vz = cx - ax, cy - ay, cz - az
    nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    length = (nx * nx + ny * ny + nz * nz) ** 0.5
    return (nx / length, ny / length, nz / length) if length else (0.0, 0.0, 0.0)


def signed_volume(tris):
    total = 0.0
    for (ax, ay, az), (bx, by, bz), (cx, cy, cz) in tris:
        total += (ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx)) / 6.0
    return total


def validate(tris, expected_volume):
    edges = {}
    for tri in tris:
        for i in range(3):
            a, b = tri[i], tri[(i + 1) % 3]
            edges[(a, b)] = edges.get((a, b), 0) + 1
    unmatched = [e for e in edges if edges.get((e[1], e[0]), 0) != edges[e]]
    if unmatched:
        print_error(f"mesh is not closed: {len(unmatched)} unmatched half-edge(s)")
        return False
    dupes = [e for e, n in edges.items() if n != 1]
    if dupes:
        print_error(f"mesh is non-manifold: {len(dupes)} half-edge(s) used more than once")
        return False
    vol = signed_volume(tris)
    if vol <= 0.0:
        print_error(f"winding is inverted (signed volume {vol:.3f})")
        return False
    if abs(vol - expected_volume) > 1e-6 * max(1.0, expected_volume):
        print_error(f"volume {vol:.3f} != expected {expected_volume:.3f}")
        return False
    print_ok(f"mesh closed, manifold, outward-wound; volume {vol:.1f} mm^3")
    return True


def write_binary_stl(path, tris, header=b"thermal dwell guard flanged-bar test model"):
    with open(path, "wb") as f:
        f.write(header.ljust(80, b"\0"))
        f.write(struct.pack("<I", len(tris)))
        for tri in tris:
            f.write(struct.pack("<3f", *normal(tri)))
            for vertex in tri:
                f.write(struct.pack("<3f", *vertex))
            f.write(struct.pack("<H", 0))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--output", default="flange_test.stl", help="output STL path")
    parser.add_argument("--length", type=float, default=80.0, help="core length along X [mm]")
    parser.add_argument("--width", type=float, default=12.0, help="core width along Y [mm]")
    parser.add_argument("--core-height", type=float, default=5.0, help="gap between plate and ring underside [mm]")
    parser.add_argument("--flange", type=float, default=5.5, help="overhang beyond the core on every side [mm]")
    parser.add_argument("--cap-thickness", type=float, default=4.0, help="cap thickness above the ring [mm]")
    parser.add_argument("--copies", type=int, default=2, help="identical copies placed along Y")
    parser.add_argument("--gap", type=float, default=12.0, help="clear gap between copies [mm]")
    args = parser.parse_args()

    one = args.length * args.width * args.core_height + \
        (args.length + 2 * args.flange) * (args.width + 2 * args.flange) * args.cap_thickness
    pitch = args.width + 2 * args.flange + args.gap
    tris = []
    for i in range(args.copies):
        tris += flanged_bar(args.length, args.width, args.core_height, args.flange, args.cap_thickness,
                            x0=0.0, y0=i * pitch)
    if not validate(tris, one * args.copies):
        return 1
    write_binary_stl(args.output, tris)
    print_ok(f"wrote {args.output}: {len(tris)} triangles, {args.copies} cop{'y' if args.copies == 1 else 'ies'}")
    print(f"     core {args.length:g} x {args.width:g} x {args.core_height:g} mm, "
          f"cap {args.length + 2 * args.flange:g} x {args.width + 2 * args.flange:g} x {args.cap_thickness:g} mm, "
          f"ring overhang {args.flange:g} mm all round at z={args.core_height:g} mm, "
          f"total height {args.core_height + args.cap_thickness:g} mm")
    return 0


if __name__ == "__main__":
    sys.exit(main())
