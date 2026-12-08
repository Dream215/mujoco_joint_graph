"""Load MJCF and advance the simulation with or without a viewer."""

import math
import time
from pathlib import Path

import mujoco

from .controller import JointController
from .graph import JointGraph


class Simulation:
    def __init__(self, scene_path: Path, graph_path: Path) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(scene_path.resolve()))
        self.data = mujoco.MjData(self.model)
        self.graph = JointGraph.from_json(graph_path)
        self.controller = JointController(self.model, self.data, self.graph)
        mujoco.mj_forward(self.model, self.data)

    def step(self, count: int = 1) -> None:
        self.controller.clamp_controls()
        mujoco.mj_step(self.model, self.data, nstep=count)
        self.controller.update_state()

    def run_viewer(self) -> None:
        import mujoco.viewer

        steps_per_frame = max(1, round(1 / (60 * self.model.opt.timestep)))
        frame_interval = steps_per_frame * self.model.opt.timestep
        next_frame = time.perf_counter()
        with mujoco.viewer.launch_passive(self.model, self.data, show_right_ui=True) as viewer:
            with viewer.lock():
                viewer.cam.lookat[:] = self.model.stat.center
                viewer.cam.distance = 1.6 * self.model.stat.extent
                viewer.cam.azimuth = 125
                viewer.cam.elevation = -23
            while viewer.is_running():
                with viewer.lock():
                    self.step(steps_per_frame)
                viewer.sync()
                next_frame += frame_interval
                delay = next_frame - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_frame = time.perf_counter()
