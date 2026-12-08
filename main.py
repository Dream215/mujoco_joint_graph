"""Run the five CAD modules or another MJCF model with a joint graph."""

import argparse
from pathlib import Path

from joint_sim.simulation import Simulation

PROJECT_ROOT = Path(__file__).resolve().parent
DEFAULT_SCENE = PROJECT_ROOT / "models" / "scene.xml"
DEFAULT_GRAPH = PROJECT_ROOT / "config" / "joint_graph.json"


def angle_command(value: str) -> tuple[str, float]:
    name, separator, angle = value.partition("=")
    try:
        if not separator or not name.strip():
            raise ValueError
        return name.strip(), float(angle)
    except ValueError as error:
        raise argparse.ArgumentTypeError("角度参数格式为 关节名=度数，例如 J2=-20。") from error


def main() -> None:
    parser = argparse.ArgumentParser(description="MuJoCo 关节图与角度控制")
    parser.add_argument("--scene", type=Path, help="自定义 MuJoCo 场景 XML")
    parser.add_argument("--graph", type=Path, help="与自定义场景对应的关节图 JSON")
    parser.add_argument("--angle", action="append", type=angle_command, default=[], metavar="JOINT=DEG")
    parser.add_argument("--headless", action="store_true", help="关闭窗口，运行定步仿真并打印角度")
    parser.add_argument("--steps", type=int, default=1500, help="无窗口模式的仿真步数")
    args = parser.parse_args()
    if (args.scene is None) != (args.graph is None):
        parser.error("自定义场景需要同时提供 --scene 和 --graph。")
    if args.steps < 1:
        parser.error("--steps 必须为正整数。")

    try:
        sim = Simulation(args.scene or DEFAULT_SCENE, args.graph or DEFAULT_GRAPH)
        sim.controller.set_joint_angles(dict(args.angle))
    except (OSError, ValueError) as error:
        parser.error(str(error))

    if args.scene is None:
        print("已加载五个 CAD 模块。", flush=True)
    if not args.headless:
        print("在 MuJoCo Viewer 右侧 Control 面板调节各执行器，滑块单位为弧度。", flush=True)
        sim.run_viewer()
        return

    sim.step(args.steps)
    print(f"仿真时间 {sim.data.time:.3f} s")
    print(f"{'关节':<8} {'目标角 (°)':>10} {'实际角 (°)':>10}   下游")
    for name, node in sim.graph.nodes.items():
        downstream = ", ".join(sim.graph.successors(name)) or "—"
        print(f"{name:<8} {node.target_deg:>10.3f} {node.actual_deg:>10.3f}   {downstream}")


if __name__ == "__main__":
    main()
