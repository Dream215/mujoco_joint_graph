"""Load MJCF and advance the simulation with or without a viewer."""

import math
import time
from pathlib import Path

import mujoco

from .assembly import SerialAssembly
from .controller import JointController
from .graph import JointGraph
from .rod_geometry import ROD_MESHES, compile_with_rod_lengths, rod_length_bounds


# Recompiling a rod updates its mesh, the attached geom frame, and mass properties.
# Keep the live model and data objects because the passive Viewer holds references.
ROD_MODEL_FIELDS = (
    "mesh_vert", "mesh_normal", "mesh_pos", "mesh_quat", "mesh_graph", "mesh_extrema",
    "geom_pos", "geom_quat", "geom_size", "geom_sameframe", "geom_aabb", "geom_rbound",
    "bvh_aabb", "bvh_nodeid",
    "body_pos", "body_mass", "body_inertia", "body_ipos", "body_iquat", "body_subtreemass",
    "body_sameframe", "body_invweight0", "dof_M0", "dof_invweight0", "dof_length", "actuator_acc0",
    "light_poscom0",
)


class Simulation:
    def __init__(
        self, scene_path: Path, graph_path: Path, *, rod_lengths_mm: dict[str, float] | None = None,
        sequence: list[str] | None = None,
    ) -> None:
        self.scene_path = scene_path
        self.rod_lengths_mm = dict(rod_lengths_mm or {})
        self.assembly = SerialAssembly(scene_path, sequence) if sequence is not None else None
        if self.assembly or self.rod_lengths_mm:
            self.model = self.build_rod_model(self.rod_lengths_mm)
        else:
            self.model = mujoco.MjModel.from_xml_path(str(scene_path.resolve()))
        self.data = mujoco.MjData(self.model)
        self.graph = self.assembly.graph if self.assembly else JointGraph.from_json(graph_path)
        self.controller = JointController(self.model, self.data, self.graph)
        mujoco.mj_forward(self.model, self.data)

    def build_rod_model(self, lengths: dict[str, float]) -> mujoco.MjModel:
        if self.assembly:
            return self.assembly.compile(lengths)
        return compile_with_rod_lengths(self.scene_path, lengths)

    def step(self, count: int = 1) -> None:
        self.controller.clamp_controls()
        mujoco.mj_step(self.model, self.data, nstep=count)
        self.controller.update_state()

    def apply_rod_model(self, candidate: mujoco.MjModel, lengths: dict[str, float]) -> list[int]:
        """Apply a recompiled variant without replacing live integration state."""
        changed = [
            name for name, length in lengths.items() if self.rod_lengths_mm.get(name) != length
        ]
        rod_meshes = self.assembly.rod_meshes if self.assembly else ROD_MESHES
        mesh_ids = [self.model.mesh(rod_meshes[name]).id for name in changed]
        fields = [(getattr(self.model, key), getattr(candidate, key)) for key in ROD_MODEL_FIELDS]
        if any(current.shape != updated.shape for current, updated in fields):
            raise ValueError("新杆长改变了网格布局，请改用其他长度。")
        for current, updated in fields:
            current[:] = updated
        self.rod_lengths_mm = dict(lengths)
        mujoco.mj_forward(self.model, self.data)
        self.controller.update_state()
        return mesh_ids

    def run_viewer(self, *, rod_controls: bool = False) -> None:
        import mujoco.viewer
        from contextlib import ExitStack

        steps_per_frame = max(1, round(1 / (60 * self.model.opt.timestep)))
        frame_interval = steps_per_frame * self.model.opt.timestep
        next_frame = time.perf_counter()
        with ExitStack() as windows:
            viewer = windows.enter_context(
                mujoco.viewer.launch_passive(self.model, self.data, show_right_ui=True)
            )
            panel = None
            if rod_controls and (self.assembly is None or self.assembly.rod_bounds):
                from .rod_controls import RodControls

                bounds = self.assembly.rod_bounds if self.assembly else rod_length_bounds(self.scene_path)
                panel = RodControls(bounds, self.rod_lengths_mm)
                windows.callback(panel.close)
            with viewer.lock():
                viewer.cam.lookat[:] = self.model.stat.center
                viewer.cam.distance = 1.6 * self.model.stat.extent
                viewer.cam.azimuth = 125
                viewer.cam.elevation = -23
            while viewer.is_running():
                if panel is not None:
                    panel.poll(self, viewer)
                with viewer.lock():
                    self.step(steps_per_frame)
                viewer.sync()
                next_frame += frame_interval
                delay = next_frame - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_frame = time.perf_counter()
