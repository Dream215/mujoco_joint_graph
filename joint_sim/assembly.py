"""Build a serial MuJoCo model from the standard CAD module names."""

from collections import Counter
from copy import deepcopy
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np

from .graph import JointGraph, JointNode
from .rod_geometry import ROD_MESHES, read_rod_stl, resize_rod_stl

IDENTITY = (1, 0, 0, 0)
FLIP_Z = (0, 1, 0, 0)
HALF_SQRT_2 = 2**-0.5
Z_TO_Y = (HALF_SQRT_2, -HALF_SQRT_2, 0, 0)
ORIGIN = (0, 0, 0)


@dataclass(frozen=True)
class Module:
    root: str
    carrier: str
    inlet: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    support_mesh: str | None = None
    first_inlet: tuple[float, float, float] | None = None


MODULES = {
    "S": Module("block_S", "block_S", ORIGIN, IDENTITY),
    "J1.1": Module("mount_J1.1", "base_J1.1", ORIGIN, IDENTITY),
    "J1.2": Module("base_J1.2", "swing_J1.2", (0, 0, 0.002), FLIP_Z),
    "J2": Module("mount_J2", "swing_J2", (0, -0.00075, 0.0015), Z_TO_Y,
                 "j2_base", (0, -0.008, 0.0015)),
    "J3.1": Module("mount_J3.1", "yaw_J3.1", (0, 0.0084, 0), Z_TO_Y,
                   "j3_1_base", ORIGIN),
}


def numbers(values) -> str:
    return " ".join(f"{value:.12g}" for value in values)


def vector(element: ET.Element, name: str, default: tuple) -> np.ndarray:
    value = element.get(name)
    return np.fromstring(value, sep=" ") if value else np.array(default, dtype=float)


def rotate(vector: tuple | np.ndarray, quat: tuple | np.ndarray) -> np.ndarray:
    result = np.empty(3)
    mujoco.mju_rotVecQuat(result, np.asarray(vector, dtype=float), np.asarray(quat, dtype=float))
    return result


class SerialAssembly:
    def __init__(self, scene_path: Path, sequence: list[str]) -> None:
        if not sequence or any(name not in MODULES for name in sequence):
            raise ValueError(f"序列中的模块必须为 {', '.join(MODULES)}。")
        if all(name == "S" for name in sequence):
            raise ValueError("序列至少需要一个旋转关节。")

        counts = Counter(sequence)
        occurrences = Counter()
        self.instances = []
        for kind in sequence:
            occurrences[kind] += 1
            name = f"{kind}_{occurrences[kind]}" if counts[kind] > 1 else kind
            self.instances.append((kind, name))

        scene_path = scene_path.resolve()
        self.scene = ET.parse(scene_path).getroot()
        include = self.scene.find("include")
        mechanism = ET.parse(scene_path.parent / include.attrib["file"]).getroot()
        self.scene.remove(include)
        self.scene.remove(self.scene.find("statistic"))
        self.mesh_dir = scene_path.parent / self.scene.find("compiler").attrib["meshdir"]
        self.scene.find("compiler").set("meshdir", self.mesh_dir.as_posix())
        self.bodies = {item.attrib["name"]: item for item in mechanism.findall("worldbody/body")}
        self.meshes = {item.attrib["name"]: item for item in mechanism.findall("asset/mesh")}
        self.actuators = {item.attrib["joint"]: item for item in mechanism.findall("actuator/position")}

        self.rod_meshes = {}
        self.rod_bounds = {}
        self.rod_roots = {}
        for kind, name in self.instances:
            if kind not in ROD_MESHES:
                continue
            source = self.meshes[ROD_MESHES[kind]]
            _, triangles = read_rod_stl(self.mesh_dir / source.attrib["file"])
            z = triangles["vertices"][..., 2]
            tip = np.isclose(z, z.max(), rtol=0, atol=1e-9)
            root = float(z.min())
            self.rod_meshes[name] = f"{name}__rod"
            self.rod_roots[name] = root
            self.rod_bounds[name] = ((float(z[~tip].max()) - root) * 1000, (float(z.max()) - root) * 1000)

        joint_names = [name + joint.attrib["name"].removeprefix(kind)
                       for kind, name in self.instances for joint in self.bodies[MODULES[kind].root].iter("joint")]
        self.graph = JointGraph([JointNode(name, f"servo_{name}") for name in joint_names],
                                list(zip(joint_names, joint_names[1:])))

    def compile(self, lengths: dict[str, float]) -> mujoco.MjModel:
        if unknown := lengths.keys() - self.rod_meshes.keys():
            raise ValueError(f"序列中没有这些可调圆杆：{', '.join(sorted(unknown))}。")

        scene = deepcopy(self.scene)
        scene.set("model", "serial_joint_assembly")
        asset = scene.find("asset")
        actuators = ET.SubElement(scene, "actuator")
        contacts = ET.SubElement(scene, "contact")
        parent = ET.SubElement(scene.find("worldbody"), "body", name="serial_root")
        outlet_pos, outlet_quat = np.zeros(3), np.array(IDENTITY, dtype=float)
        mesh_assets = dict(self.meshes)
        payloads = {}

        for index, (kind, name) in enumerate(self.instances):
            module = MODULES[kind]
            body = deepcopy(self.bodies[module.root])
            carrier = next(item for item in body.iter("body") if item.get("name") == module.carrier)
            if index and module.support_mesh:
                body.remove(next(geom for geom in body.findall("geom") if geom.get("mesh") == module.support_mesh))

            inlet = module.first_inlet if index == 0 and module.first_inlet is not None else module.inlet
            if name in self.rod_meshes:
                rod_asset, tip = self._rod(name, kind, lengths, payloads)
                mesh_assets[self.rod_meshes[name]] = rod_asset
            if kind == "J1.1":
                # The shaft on the rotating base carries the downstream modules in a chain.
                shaft = body.find("geom[@mesh='j1_1_shaft']")
                body.remove(shaft)
                carrier.append(shaft)
            reverse = np.array(module.orientation, dtype=float) * (1, -1, -1, -1)
            orientation = np.empty(4)
            mujoco.mju_mulQuat(orientation, outlet_quat, reverse)
            body.attrib.pop("xyaxes", None)
            body.set("quat", numbers(orientation))
            body.set("pos", numbers(outlet_pos - rotate(inlet, orientation)))

            if kind == "S":
                outgoing_geom = carrier.find("geom")
                outlet_pos, outlet_quat = np.array((0, 0, 0.010)), np.array(IDENTITY, dtype=float)
            else:
                outgoing_geom = next(geom for geom in carrier.findall("geom") if geom.get("mesh") == ROD_MESHES[kind])
                outgoing_geom.set("mesh", self.rod_meshes[name])
                outlet_quat = vector(outgoing_geom, "quat", IDENTITY)
                outlet_pos = vector(outgoing_geom, "pos", ORIGIN) + rotate((0, 0, tip), outlet_quat)
            if index < len(self.instances) - 1:
                outgoing_geom.set("material", "fixed")

            for item in body.iter():
                original = item.get("name")
                if item.tag == "body":
                    item.attrib.setdefault("gravcomp", "1")
                if item.tag == "joint":
                    joint = name + original.removeprefix(kind)
                    item.set("name", joint)
                    motor = deepcopy(self.actuators[original])
                    motor.set("name", f"servo_{joint}")
                    motor.set("joint", joint)
                    actuators.append(motor)
                elif original:
                    item.set("name", f"{name}__{original}")

            parent.append(body)
            if index and kind == "J3.1":
                # The preceding rod replaces the bored support and seats under the pin.
                ET.SubElement(contacts, "exclude", body1=parent.attrib["name"], body2=carrier.attrib["name"])
            parent = carrier

        for mesh_name in dict.fromkeys(geom.attrib["mesh"] for geom in scene.iter("geom") if "mesh" in geom.attrib):
            asset.append(deepcopy(mesh_assets[mesh_name]))

        with mujoco.MjVfs() as vfs:
            for path, data in payloads.items():
                vfs[path] = data
            model = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"), vfs=vfs)
        return model

    def _rod(self, name: str, kind: str, lengths: dict[str, float], payloads: dict) -> tuple[ET.Element, float]:
        asset = deepcopy(self.meshes[ROD_MESHES[kind]])
        asset.set("name", self.rod_meshes[name])
        length = lengths.get(name, self.rod_bounds[name][1])
        if name in lengths:
            data = resize_rod_stl(self.mesh_dir / asset.attrib["file"], name, length, 1)
            file = f"{self.rod_meshes[name]}-{sha256(data).hexdigest()}.stl"
            asset.set("file", file)
            payloads[file] = data
        return asset, self.rod_roots[name] + length / 1000
