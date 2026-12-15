#!/usr/bin/env python3
"""Generate undulating 3D terrain mesh (.obj/.mtl + textured albedo .png) for arena7575."""

import math
import os
import struct
import cv2
import numpy as np


def smoothstep(edge0: float, edge1: float, x: float) -> float:
    t = max(0.0, min(1.0, (x - edge0) / (edge1 - edge0)))
    return t * t * (3.0 - 2.0 * t)


def hill_height(wx: float, wy: float) -> float:
    # Multi-frequency smooth hills + ramps [0.0 .. 2.2m]
    wave = (
        0.95 * (0.5 + 0.5 * math.sin(wx * 0.14 + 0.5) * math.cos(wy * 0.13 - 0.3))
        + 0.75 * (0.5 + 0.5 * math.sin((wx + wy) * 0.11 + 1.1))
        + 0.50 * (0.5 + 0.5 * math.cos((wx - wy) * 0.17))
    )

    # Keep central pad/pillars/actor, 4 corner goals, and low plateau #9 level
    mask = 1.0
    flat_zones = [
        (0.0, 0.0, 6.0, 10.5),       # Center landing pad + Gazebo dynamic actor
        (-33.0, 32.0, 4.5, 8.0),     # NW corner waypoint
        (31.0, -32.0, 4.5, 8.0),     # SE corner waypoint
        (31.0, 32.0, 4.5, 8.0),      # NE corner waypoint
        (-33.0, -32.0, 4.5, 8.0),    # SW corner waypoint
        (14.74, -26.59, 8.0, 12.0),  # Keep 2.01m #9 barrier exposed cleanly for 3D climb tests
    ]
    for fx, fy, r0, r1 in flat_zones:
        d = math.hypot(wx - fx, wy - fy)
        mask *= smoothstep(r0, r1, d)

    # Fade gently to 0 near outer boundary so slab sits cleanly on z=0
    bx = min(wx - (-39.5), 35.5 - wx)
    by = min(wy - (-37.5), 37.5 - wy)
    edge_mask = smoothstep(1.0, 4.0, min(bx, by))
    return round(max(0.0, wave * mask * edge_mask), 4)


def main():
    out_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        'worlds', 'meshes'
    )
    os.makedirs(out_dir, exist_ok=True)

    # Neutral grayscale (S=0 in HSV) non-repeating multi-scale rocky texture so PyrLK tracks
    # unique terrain corners without periodic grid aliasing or false CAD wall segmentation.
    tex = np.full((256, 256, 3), 166, dtype=np.uint8)
    rng = np.random.default_rng(7)
    coarse = rng.integers(-18, 19, size=(32, 32, 1), dtype=np.int16)
    coarse_up = cv2.resize(coarse.astype(np.float32), (256, 256), interpolation=cv2.INTER_CUBIC)
    fine = rng.integers(-14, 15, size=(256, 256, 1), dtype=np.int16)
    tex = np.clip(
        tex.astype(np.float32) + coarse_up[:, :, None] + fine.astype(np.float32),
        122, 204
    ).astype(np.uint8)
    for _ in range(260):
        px, py = int(rng.integers(4, 252)), int(rng.integers(4, 252))
        col = int(rng.integers(112, 206))
        cv2.circle(tex, (px, py), int(rng.integers(2, 7)), (col, col, col), -1)
    cv2.imwrite(os.path.join(out_dir, 'terrain_albedo.png'), tex)

    mtl_path = os.path.join(out_dir, 'arena7575_hills.mtl')
    with open(mtl_path, 'w') as f:
        f.write('newmtl terrain_mat\n')
        f.write('Ka 0.55 0.55 0.55\n')
        f.write('Kd 0.85 0.85 0.85\n')
        f.write('Ks 0.05 0.05 0.05\n')
        f.write('map_Kd terrain_albedo.png\n')

    # Generate 52x52 terrain grid (~5,200 triangles) matching arena bounds [-39.5,35.5] x [-37.5,37.5]
    nx, ny = 52, 52
    x0, x1 = -39.5, 35.5
    y0, y1 = -37.5, 37.5

    obj_path = os.path.join(out_dir, 'arena7575_hills.obj')
    verts = []
    uvs = []
    heights = np.zeros((ny + 1, nx + 1))
    for iy in range(ny + 1):
        wy = y0 + (y1 - y0) * (iy / ny)
        for ix in range(nx + 1):
            wx = x0 + (x1 - x0) * (ix / nx)
            wz = hill_height(wx, wy)
            heights[iy, ix] = wz
            # Slightly submerge outer flat baseline below Arena slab z=0.01 so flat zones show arena pad
            z_mesh = wz if wz > 0.015 else -0.02
            verts.append((wx, wy, z_mesh))
            uvs.append((wx * 0.25, wy * 0.25))

    stride = nx + 1
    tris = []
    normals = np.zeros((len(verts), 3), dtype=np.float64)
    v_arr = np.asarray(verts, dtype=np.float64)
    for iy in range(ny):
        for ix in range(nx):
            i00 = iy * stride + ix
            i10 = iy * stride + (ix + 1)
            i01 = (iy + 1) * stride + ix
            i11 = (iy + 1) * stride + (ix + 1)
            for a, b, c in ((i00, i10, i11), (i00, i11, i01)):
                tris.append((a, b, c))
                fn = np.cross(v_arr[b] - v_arr[a], v_arr[c] - v_arr[a])
                nlen = np.linalg.norm(fn)
                if nlen > 1e-12:
                    fn /= nlen
                else:
                    fn = np.array([0.0, 0.0, 1.0])
                normals[a] += fn
                normals[b] += fn
                normals[c] += fn

    for idx in range(len(normals)):
        nlen = np.linalg.norm(normals[idx])
        normals[idx] = normals[idx] / nlen if nlen > 1e-12 else np.array([0.0, 0.0, 1.0])

    with open(obj_path, 'w') as f:
        f.write('# Procedural textured 3D terrain mesh for arena7575\n')
        f.write('mtllib arena7575_hills.mtl\n')
        f.write('usemtl terrain_mat\n')
        for vx, vy, vz in verts:
            f.write(f'v {vx:.4f} {vy:.4f} {vz:.4f}\n')
        for u, v in uvs:
            f.write(f'vt {u:.4f} {v:.4f}\n')
        for nxp, nyp, nzp in normals:
            f.write(f'vn {nxp:.5f} {nyp:.5f} {nzp:.5f}\n')
        for a, b, c in tris:
            a1, b1, c1 = a + 1, b + 1, c + 1
            f.write(f'f {a1}/{a1}/{a1} {b1}/{b1}/{b1} {c1}/{c1}/{c1}\n')

    stl_path = os.path.join(out_dir, 'arena7575_hills_col.stl')
    with open(stl_path, 'wb') as sf:
        sf.write(b'arena7575_hills_col binary STL'.ljust(80, b'\0'))
        sf.write(struct.pack('<I', len(tris)))
        for a, b, c in tris:
            va, vb, vc = v_arr[a], v_arr[b], v_arr[c]
            fn = np.cross(vb - va, vc - va)
            nlen = np.linalg.norm(fn)
            fn = fn / nlen if nlen > 1e-12 else np.array([0.0, 0.0, 1.0])
            sf.write(struct.pack(
                '<12fH',
                float(fn[0]), float(fn[1]), float(fn[2]),
                float(va[0]), float(va[1]), float(va[2]),
                float(vb[0]), float(vb[1]), float(vb[2]),
                float(vc[0]), float(vc[1]), float(vc[2]),
                0
            ))

    print(
        f'Generated terrain mesh: {len(verts)} verts, {len(tris)} tris, '
        f'min_z={heights.min():.2f}m, max_z={heights.max():.2f}m -> {obj_path} & {stl_path}'
    )


if __name__ == '__main__':
    main()
