"""Build length variants of the blue CAD rods while preserving their mounting ends."""

import math
from hashlib import sha256
from pathlib import Path
from struct import unpack_from

import mujoco
import numpy as np

ROD_MESHES = {
    "J1.1": "j1_1_shaft",
    "J1.2": "j1_2_arm",
    "J2": "j2_arm",
    "J3.1": "j3_1_arm",
}

STL_TRIANGLE = np.dtype([
    ("normal", "<f4", (3,)),
    ("vertices", "<f4", (3, 3)),
    ("attribute", "<u2"),
])


def read_rod_stl(path: Path) -> tuple[bytearray, np.ndarray]:
    data = bytearray(path.read_bytes())
    if len(data) < 84:
        raise ValueError(f"{path.name} 不是有效的二进制 STL。")
    triangle_count = unpack_from("<I", data, 80)[0]
    if triangle_count == 0 or len(data) != 84 + triangle_count * STL_TRIANGLE.itemsize:
        raise ValueError(f"{path.name} 的 STL 三角面记录不完整。")

    return data, np.frombuffer(data, dtype=STL_TRIANGLE, offset=84)


def resize_rod_stl(path: Path, name: str, length_mm: float, axis_scale: float) -> bytes:
    if not math.isfinite(length_mm) or length_mm <= 0:
        raise ValueError(f"{name} 的直杆长度必须是大于 0 的有限数值。")

    data, triangles = read_rod_stl(path)
    z = triangles["vertices"][..., 2]
    tip = np.isclose(z, z.max(), rtol=0, atol=1e-9)
    root_z = float(z.min())
    shoulder_z = float(z[~tip].max())
    target_z = root_z + (length_mm / 1000) / axis_scale
    if target_z > np.finfo(np.float32).max:
        raise ValueError(f"{name} 的直杆长度超出 STL 可表示范围。")
    if np.float32(target_z) <= shoulder_z:
        minimum_mm = (shoulder_z - root_z) * axis_scale * 1000
        raise ValueError(f"{name} 的直杆长度须大于 {minimum_mm:.4g} mm，以保留原有连接端。")

    # The rod shank faces reach the flat tip directly. Only that ring and cap translate.
    z[tip] = target_z
    changed = tip.any(axis=1)
    a, b, c = triangles["vertices"][changed].astype(float).transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    normal_lengths = np.linalg.norm(normals, axis=1)
    if (normal_lengths == 0).any():
        raise ValueError(f"{name} 的直杆网格在指定长度下出现退化三角面。")
    triangles["normal"][changed] = normals / normal_lengths[:, None]
    return bytes(data)


def rod_length_bounds(scene_path: Path) -> dict[str, tuple[float, float]]:
    """Return each rod's shortening limit and original length in millimetres."""
    spec = mujoco.MjSpec.from_file(str(scene_path.resolve()))
    bounds = {}
    for name, mesh_name in ROD_MESHES.items():
        mesh = spec.mesh(mesh_name)
        path = Path(spec.modelfiledir) / spec.meshdir / mesh.file
        _, triangles = read_rod_stl(path)
        z = triangles["vertices"][..., 2]
        tip_z = float(z.max())
        shoulder_z = float(z[~np.isclose(z, tip_z, rtol=0, atol=1e-9)].max())
        root_z = float(z.min())
        scale_mm = abs(float(mesh.scale[2])) * 1000
        bounds[name] = ((shoulder_z - root_z) * scale_mm, (tip_z - root_z) * scale_mm)
    return bounds


def compile_with_rod_lengths(scene_path: Path, rod_lengths_mm: dict[str, float]) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(scene_path.resolve()))
    with mujoco.MjVfs() as vfs:
        for name, length in rod_lengths_mm.items():
            if name not in ROD_MESHES:
                raise ValueError(f"未知直杆 {name}，可调直杆为 {', '.join(ROD_MESHES)}。")
            mesh = spec.mesh(ROD_MESHES[name])
            if mesh is None or not mesh.file.lower().endswith(".stl"):
                raise ValueError(f"当前场景缺少 {name} 的直杆 STL 网格。")
            axis_scale = abs(float(mesh.scale[2]))
            if not math.isfinite(axis_scale) or axis_scale == 0:
                raise ValueError(f"{name} 的直杆网格轴向比例无效。")
            path = Path(spec.modelfiledir) / spec.meshdir / mesh.file
            data = resize_rod_stl(path, name, length, axis_scale)
            # Keep MuJoCo's mesh cache from sharing the original STL or another variant.
            mesh.file = f"{mesh.name}-{sha256(data).hexdigest()}.stl"
            vfs[mesh.file] = data

        # Refine the camera framing from the compiled geometry at each configured length.
        spec.stat.center[:] = math.nan
        spec.stat.extent = math.nan
        return spec.compile(vfs=vfs)
