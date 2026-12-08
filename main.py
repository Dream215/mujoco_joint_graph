"""Run the five CAD modules or another MJCF model with a joint graph."""

import argparse
from pathlib import Path

from joint_sim.simulation import Simulation

# 按从根部到末端的顺序填写模块。设为 [] 则打开独立工位。
ASSEMBLY_SEQUENCE = ["S", "J1.2", "J2", "J3.1", "J2", "J3.1", "J3.1"]

PROJECT_ROOT = Path(__file__).resolve().parent
DEFAULT_SCENE = PROJECT_ROOT / "models" / "scene.xml"
DEFAULT_GRAPH = PROJECT_ROOT / "config" / "joint_graph.json"


def named_value(value: str) -> tuple[str, float]:
    name, separator, number = value.partition("=")
    try:
        if not separator or not name.strip():
            raise ValueError
        return name.strip(), float(number)
    except ValueError as error:
        raise argparse.ArgumentTypeError("参数格式为 名称=数值，例如 J2=15。") from error


def main() -> None:
    parser = argparse.ArgumentParser(description="MuJoCo 关节图与角度控制")
    parser.add_argument("--scene", type=Path, help="自定义 MuJoCo 场景 XML")
    parser.add_argument("--graph", type=Path, help="与自定义场景对应的关节图 JSON")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--sequence", nargs="+", metavar="MODULE", help="覆盖代码中的拼接序列，例如 S,J1.2,J2,J3.1")
    modes.add_argument("--stations", action="store_true", help="打开五个独立工位")
    parser.add_argument("--angle", action="append", type=named_value, default=[], metavar="JOINT=DEG")
    parser.add_argument(
        "--rod-length-mm", action="append", type=named_value, default=[], metavar="ROD=MM",
        help="设置蓝色圆杆的总长度，可重复使用，例如 J1.2=12。",
    )
    parser.add_argument("--headless", action="store_true", help="关闭窗口，运行定步仿真并打印角度")
    parser.add_argument("--steps", type=int, default=1500, help="无窗口模式的仿真步数")
    args = parser.parse_args()
    if (args.scene is None) != (args.graph is None):
        parser.error("自定义场景需要同时提供 --scene 和 --graph。")
    if args.sequence and args.scene is not None:
        parser.error("--sequence 使用项目的 CAD 模块库，请单独运行自定义场景。")
    if args.steps < 1:
        parser.error("--steps 必须为正整数。")

    sequence = None
    if args.sequence:
        sequence = [name.strip() for part in args.sequence for name in part.split(",")]
    elif args.scene is None and not args.stations:
        sequence = ASSEMBLY_SEQUENCE or None

    try:
        rod_lengths = dict(args.rod_length_mm)
        sim = Simulation(args.scene or DEFAULT_SCENE, args.graph or DEFAULT_GRAPH,
                         rod_lengths_mm=rod_lengths, sequence=sequence)
        sim.controller.set_joint_angles(dict(args.angle))
    except (OSError, ValueError) as error:
        parser.error(str(error))

    if sim.assembly:
        chain = " → ".join(name for _, name in sim.assembly.instances)
        print(f"已自动拼接 {chain}。", flush=True)
    elif args.scene is None:
        print("已加载五个 CAD 模块。", flush=True)
    if rod_lengths:
        settings = "，".join(f"{name} {length:g} mm" for name, length in rod_lengths.items())
        print(f"蓝色圆杆长度设置为 {settings}。", flush=True)
    if not args.headless:
        print("在 MuJoCo Viewer 右侧 Control 面板调节各执行器，滑块单位为弧度。", flush=True)
        sim.run_viewer(rod_controls=args.scene is None)
        return

    sim.step(args.steps)
    print(f"仿真时间 {sim.data.time:.3f} s")
    print(f"{'关节':<8} {'目标角 (°)':>10} {'实际角 (°)':>10}   下游")
    for name, node in sim.graph.nodes.items():
        downstream = ", ".join(sim.graph.successors(name)) or "—"
        print(f"{name:<8} {node.target_deg:>10.3f} {node.actual_deg:>10.3f}   {downstream}")


if __name__ == "__main__":
    main()
