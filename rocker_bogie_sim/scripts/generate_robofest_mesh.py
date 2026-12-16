#!/usr/bin/env python3
"""Generate the 12m x 8m Robofest PoC arena terrain mesh (ramp + H30 uneven lane)."""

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


def robofest_height(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Evaluate continuous elevation z(x, y) [m] with START=(0,0)."""
    z = np.zeros_like(x, dtype=np.float64)

    # 03 TERRAIN / RAMP: 3.2m long (x in [4.0, 7.2]) x 2.0m wide (y in [1.5, 3.5]), +0.15m height
    ramp_y = _smoothstep(1.45, 1.65, y) * (1.0 - _smoothstep(3.35, 3.55, y))
    ramp_x = _smoothstep(4.0, 5.1, x) * (1.0 - _smoothstep(6.1, 7.2, x))
    z = np.maximum(z, 0.15 * ramp_x * ramp_y)

    # UNEVEN / H30 MAX: 1.5m long (x in [1.5, 3.0]) x 1.8m wide (y in [1.6, 3.4]), 0.030m staggered bumps
    z += _cosine_mound(x, y, cx=2.65, cy=2.85, rx=0.28, ry=0.35, height=0.030)
    z += _cosine_mound(x, y, cx=2.65, cy=2.15, rx=0.28, ry=0.35, height=0.028)
    z += _cosine_mound(x, y, cx=1.95, cy=2.85, rx=0.28, ry=0.35, height=0.028)
    z += _cosine_mound(x, y, cx=1.95, cy=2.15, rx=0.28, ry=0.35, height=0.030)

    return z


def write_binary_stl(path: str, x_min=-1.6, x_max=10.6, y_min=-1.6, y_max=6.6, step=0.12):
    xs = np.arange(x_min, x_max + step * 0.5, step)
    ys = np.arange(y_min, y_max + step * 0.5, step)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    gz = robofest_height(gx, gy)

    v00 = np.stack([gx[:-1, :-1], gy[:-1, :-1], gz[:-1, :-1]], axis=-1).reshape(-1, 3)
    v10 = np.stack([gx[1:, :-1], gy[1:, :-1], gz[1:, :-1]], axis=-1).reshape(-1, 3)
    v01 = np.stack([gx[:-1, 1:], gy[:-1, 1:], gz[:-1, 1:]], axis=-1).reshape(-1, 3)
    v11 = np.stack([gx[1:, 1:], gy[1:, 1:], gz[1:, 1:]], axis=-1).reshape(-1, 3)

    tris = np.concatenate(
        [np.stack([v00, v10, v11], axis=1), np.stack([v00, v11, v01], axis=1)],
        axis=0,
    ).astype(np.float32)

    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, norms, out=np.zeros_like(normals), where=norms > 1e-8).astype(np.float32)

    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(b"Robofest PoC 12x8m Arena Mesh".ljust(80, b"\0"))
        f.write(struct.pack("<I", len(tris)))
        rec_dtype = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
        buf = np.empty(len(tris), dtype=rec_dtype)
        buf["n"] = normals
        buf["v"] = tris
        buf["attr"] = 0
        buf.tofile(f)

    return len(tris), gx.shape


if __name__ == "__main__":
    out = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "worlds",
        "meshes",
        "robofest_poc.stl",
    )
    n_tris, shape = write_binary_stl(out)
    print(f"Generated {out}: {n_tris} triangles ({shape[0]}x{shape[1]} grid)")
