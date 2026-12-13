#!/usr/bin/env python3
"""Generate the smooth continuous terrain mesh (STL) for outdoor_uneven.sdf."""

import os
import struct
import numpy as np


def _smoothstep(edge0: float, edge1: float, x: np.ndarray) -> np.ndarray:
    t = np.clip((x - edge0) / (edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _cosine_mound(x: np.ndarray, y: np.ndarray, cx: float, cy: float, rx: float, ry: float, height: float) -> np.ndarray:
    r2 = ((x - cx) / rx) ** 2 + ((y - cy) / ry) ** 2
    inside = r2 < 1.0
    z = np.zeros_like(x, dtype=np.float64)
    r = np.sqrt(np.where(inside, r2, 1.0))
    z[inside] = height * (0.5 * (1.0 + np.cos(np.pi * r[inside])))
    return z


def terrain_height(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Evaluate continuous terrain elevation z(x, y) in meters."""
    z = np.zeros_like(x, dtype=np.float64)

    # Zone 1: Rocker-bogie articulation lane (staggered smooth berms along y ≈ 0)
    z += _cosine_mound(x, y, cx=2.4, cy=0.32, rx=0.45, ry=0.42, height=0.065)
    z += _cosine_mound(x, y, cx=3.6, cy=-0.32, rx=0.48, ry=0.42, height=0.075)
    z += _cosine_mound(x, y, cx=4.9, cy=0.34, rx=0.50, ry=0.42, height=0.060)
    z += _cosine_mound(x, y, cx=5.4, cy=-0.34, rx=0.50, ry=0.42, height=0.055)

    # Zone 2: Incline & descent ramp (y in [2.2, 4.6], x in [1.5, 7.2], 0.36m plateau)
    ramp_y = _smoothstep(2.1, 2.5, y) * (1.0 - _smoothstep(4.3, 4.7, y))
    ramp_x = _smoothstep(1.5, 3.4, x) * (1.0 - _smoothstep(5.1, 7.1, x))
    z = np.maximum(z, 0.36 * ramp_x * ramp_y)

    # Zone 3: Gentle rolling outdoor undulation away from start pad & structured lanes
    pad_mask = 1.0 - (
        _smoothstep(-1.8, -1.2, x) * (1.0 - _smoothstep(5.8, 6.6, x))
        * _smoothstep(-1.4, -0.9, y) * (1.0 - _smoothstep(4.6, 5.2, y))
    )
    rolling = 0.040 * np.sin(0.55 * x) * np.cos(0.45 * y) + 0.025 * np.sin(1.05 * x + 0.75 * y)
    z += pad_mask * rolling

    return z


def write_binary_stl(path: str, x_min=-8.5, x_max=9.5, y_min=-8.5, y_max=8.5, step=0.15):
    xs = np.arange(x_min, x_max + step * 0.5, step)
    ys = np.arange(y_min, y_max + step * 0.5, step)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    gz = terrain_height(gx, gy)

    nx, ny = gx.shape
    v00 = np.stack([gx[:-1, :-1], gy[:-1, :-1], gz[:-1, :-1]], axis=-1).reshape(-1, 3)
    v10 = np.stack([gx[1:, :-1], gy[1:, :-1], gz[1:, :-1]], axis=-1).reshape(-1, 3)
    v01 = np.stack([gx[:-1, 1:], gy[:-1, 1:], gz[:-1, 1:]], axis=-1).reshape(-1, 3)
    v11 = np.stack([gx[1:, 1:], gy[1:, 1:], gz[1:, 1:]], axis=-1).reshape(-1, 3)

    tris = np.concatenate(
        [
            np.stack([v00, v10, v11], axis=1),
            np.stack([v00, v11, v01], axis=1),
        ],
        axis=0,
    ).astype(np.float32)

    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, norms, out=np.zeros_like(normals), where=norms > 1e-8).astype(np.float32)

    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(b"IGV Proving Ground Terrain Mesh".ljust(80, b"\0"))
        f.write(struct.pack("<I", len(tris)))
        rec_dtype = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
        buf = np.empty(len(tris), dtype=rec_dtype)
        buf["n"] = normals
        buf["v"] = tris
        buf["attr"] = 0
        buf.tofile(f)

    return len(tris), (nx, ny)


if __name__ == "__main__":
    out = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "worlds",
        "meshes",
        "proving_ground.stl",
    )
    n_tris, shape = write_binary_stl(out)
    print(f"Generated {out}: {n_tris} triangles ({shape[0]}x{shape[1]} grid)")
