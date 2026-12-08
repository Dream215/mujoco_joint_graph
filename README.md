# MuJoCo 关节图仿真

项目在同一个 MuJoCo 场景中加载 `F:\MuJoCo\models` 的五个基础模块。四个旋转模块共有五个可控关节，每个关节对应一个图节点。`S` 为固定块。仿真使用项目内由 SolidWorks 模型导出的 STL 网格。

## 在 PyCharm 中运行

1. 在 PyCharm 中选择 **File → Open**，打开 `mujoco_joint_graph` 目录。
2. 在 **Settings → Project → Python Interpreter** 中选择现有环境 `F:\MuJoCo\.venv\Scripts\python.exe`。该环境已安装 MuJoCo 4.1.0。
3. 右键 `main.py`，选择 **Run 'main'**。在 MuJoCo Viewer 的右侧 **Control** 面板拖动对应滑块，单位为弧度。`servo_J1.2` 控制基座，`servo_J1.2.swing` 控制摆臂。

也可以从 PyCharm Terminal 使用度数给出起始目标。下面的命令同时控制五个关节，仿真 3 秒后打印目标角度、实际角度和下游节点。

```powershell
& 'F:\MuJoCo\.venv\Scripts\python.exe' .\main.py --headless --angle J1.1=30 --angle J1.2=360 --angle J1.2.swing=-25 --angle J2=35 --angle J3.1=90
```

在 Run Configuration 的 **Parameters** 中填写同样的 `--angle` 参数即可从指定目标启动窗口。`--headless` 用于只运行数值仿真。

## 在 Python 中设置和读取角度

```python
from main import DEFAULT_GRAPH, DEFAULT_SCENE
from joint_sim.simulation import Simulation

sim = Simulation(DEFAULT_SCENE, DEFAULT_GRAPH)
sim.controller.set_joint_angle("J1.2", 360)
sim.controller.set_joint_angles({"J1.2.swing": -25, "J2": 35, "J3.1": 90})
sim.step(1500)

node = sim.graph.nodes["J1.2"]
print(node.target_deg, node.actual_deg)
print(sim.graph.successors("J1.2"))
```

`config/joint_graph.json` 用 `nodes` 保存关节与执行器名称，用 `edges` 保存 `[上游节点, 下游节点]`。运行时的 `JointGraph` 使用邻接表，并保留各节点的目标和实测角度。当前图包含 `J1.2 → J1.2.swing`，表示基座回转时带动摆臂总成。使用整机模型时，在 MJCF 中建立实际刚体连接，在配套 JSON 中填写节点和边，并运行 `main.py --scene 路径 --graph 路径`。

## 模型与限位

| 模块或关节 | CAD 来源 | 运动与控制范围 |
| --- | --- | --- |
| `J1.1` | `J1.1.SLDPRT` | 下方蓝色基座绕局部 Z 轴旋转，−180° 至 180°，上方轴固定 |
| `J1.2` | `J1.2.SLDASM` | 基座绕竖直 Z 轴回转，0° 至 360° |
| `J1.2.swing` | `J1.2.SLDASM` | 摆臂绕装配局部 X 轴相对基座摆动，−54° 至 54° |
| `J2` | `J2.SLDASM` | 装配局部 Z，活动臂相对固定臂 −45° 至 45° |
| `J3.1` | `J3.1.SLDASM` | 装配局部 Y，安装后竖直，−180° 至 180° |
| `S` | `S.SLDPRT` | 固定块 |

`J1.1` 的源零件在仿真中沿台肩拆分为上下两部分。`J1.2.swing`、`J2` 和 `J3.1` 的轴线来自 SolidWorks 配合，零位采用保存的装配姿态。`J1.2.swing` 和 `J2` 的范围参考原装配的干涉验证。`J3.1` 的上臂和转轴随回转关节一起运动，内部夹角固定为 90°。

CAD 网格按米导入，场景有一张背景地面。场景使用统一估算密度和关节阻尼，CAD 网格关闭接触，适用于转轴、角度响应和图结构验证。

## 文件位置

| 路径 | 用途 |
| --- | --- |
| `main.py` | 窗口和命令行入口 |
| `config/joint_graph.json` | 关节节点及有向边 |
| `models/scene.xml` | MuJoCo 场景入口、材质与执行器增益 |
| `models/mechanism.xml` | 五个 CAD 工位的相对位姿、关节与执行器 |
| `models/meshes/` | 从零件导出的 STL 文件 |
| `joint_sim/graph.py` | 节点、邻接表与图加载 |
| `joint_sim/controller.py` | 模型绑定、度数转换、限位检查与角度读回 |
| `joint_sim/simulation.py` | MuJoCo 仿真步进和 Viewer 同步 |
