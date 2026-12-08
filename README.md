# MuJoCo 关节图仿真

项目在同一个 MuJoCo 场景中加载 `F:\MuJoCo\models` 的五个基础模块。四个旋转模块共有五个可控关节，每个关节对应一个图节点。`S` 为固定块。仿真使用项目内由 SolidWorks 模型导出的 STL 网格。

## 在 PyCharm 中运行

1. 在 PyCharm 中选择 **File → Open**，打开 `mujoco_joint_graph` 目录。
2. 在 **Settings → Project → Python Interpreter** 中选择现有环境 `F:\MuJoCo\.venv\Scripts\python.exe`。该环境已安装 MuJoCo 4.1.0。
3. 右键 `main.py`，选择 **Run 'main'**。在 MuJoCo Viewer 的右侧 **Control** 面板拖动对应滑块，单位为弧度。`servo_J1.2` 控制基座，`servo_J1.2.swing` 控制摆臂。

也可以从 PyCharm Terminal 使用度数给出起始目标。下面的命令在独立工位中同时控制五个关节，仿真 3 秒后打印目标角度、实际角度和下游节点。

```powershell
& 'F:\MuJoCo\.venv\Scripts\python.exe' .\main.py --stations --headless --angle J1.1=30 --angle J1.2=360 --angle J1.2.swing=-25 --angle J2=35 --angle J3.1=90
```

在 Run Configuration 的 **Parameters** 中填写同样的 `--angle` 参数即可从指定目标启动窗口。`--headless` 用于只运行数值仿真。

## 按序列自动拼接

在 `main.py` 顶部修改 `ASSEMBLY_SEQUENCE`，然后直接运行。默认示例为 `['S', 'J1.2', 'J2', 'J3.1']`，从固定根部排到末端。程序按相邻顺序定位各模块和关节转轴，并生成刚体树和关节图。模块编号可以调换或重复，安装朝向按现有 CAD 几何的约定确定。

在 PyCharm 的 **Run Configuration → Parameters** 中仍可用 `--sequence` 临时覆盖代码中的序列。将代码里的序列设为 `[]`，或传入 `--stations`，即可打开独立工位。

```powershell
& 'F:\MuJoCo\.venv\Scripts\python.exe' .\main.py --sequence S,J1.2,J2,J3.1 --angle J1.2.swing=25 --angle J2=-20 --rod-length-mm J1.2=12
```

当 `J2` 或 `J3.1` 前面已有模块时，程序用前一节的实际连接件替代模板中的灰色支杆。已经接入下游的部位显示为灰色，末端圆杆显示为蓝色。若 `J2` 或 `J3.1` 位于序列首位，其灰色支杆作为固定起点。`J1.1` 的圆形基座朝向上一节，下一节接在圆杆末端并随基座转动。`S` 作为刚性块参与拼接。

重复模块按出现顺序编号。例如 `--sequence S,J2,J2` 生成 `J2_1` 和 `J2_2`，可用 `--angle J2_2=30` 调节第二个关节。`J1.2` 实例的第二个关节继续使用 `.swing` 后缀。拖动长度滑块时，下游关节会随前一节杆端移动。同一个序列也可用 `Simulation(DEFAULT_SCENE, DEFAULT_GRAPH, sequence=["S", "J1.2", "J2"])` 启动。

## 设置蓝色圆杆长度

运行 `main.py` 后，在独立的 **圆杆长度 · mm** 面板拖动滑块，蓝色圆杆会在 Viewer 中随拖动伸缩。四根杆可独立调节，关节角度、角速度和控制目标会延续。关闭长度面板后，Viewer 仍会运行。

在 PyCharm 的 **Run Configuration → Parameters** 中加入 `--rod-length-mm J1.2=12`，可以将前排中间蓝色摆臂的初始长度设为 12 mm。长度为杆体沿自身轴线的总长。

| 编号 | 圆杆位置 | 原始长度 |
| --- | --- | --- |
| `J1.1` | 左侧蓝色基座上方的竖杆 | 5 mm |
| `J1.2` | 前排中间的蓝色摆臂 | 8 mm |
| `J2` | 后排中间的蓝色活动臂 | 约 7.29 mm |
| `J3.1` | 右侧的蓝色回转臂 | 8 mm |

可以在同一次启动时指定多根圆杆。

```powershell
& 'F:\MuJoCo\.venv\Scripts\python.exe' .\main.py --rod-length-mm J1.2=12 --rod-length-mm J3.1=15
```

Python 接口为 `Simulation(DEFAULT_SCENE, DEFAULT_GRAPH, rod_lengths_mm={"J1.2": 12, "J3.1": 15})`，用于设置启动时的长度。杆根的连接面与截面尺寸保持原样。运行时滑块会更新网格、质量属性和凸包碰撞几何。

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
| `J1.1` | `J1.1.SLDPRT` | 下方蓝色基座绕局部 Z 轴旋转，−180° 至 180°。独立工位中上方轴固定，串联时圆杆随基座转动 |
| `J1.2` | `J1.2.SLDASM` | 基座绕竖直 Z 轴回转，0° 至 360° |
| `J1.2.swing` | `J1.2.SLDASM` | 摆臂绕装配局部 X 轴相对基座摆动，−54° 至 54° |
| `J2` | `J2.SLDASM` | 装配局部 Z，活动臂相对固定臂 −45° 至 45° |
| `J3.1` | `J3.1.SLDASM` | 装配局部 Y，安装后竖直，−180° 至 180° |
| `S` | `S.SLDPRT` | 固定块 |

`J1.1` 的源零件在仿真中沿台肩拆分为上下两部分。`J1.2.swing`、`J2` 和 `J3.1` 的轴线来自 SolidWorks 配合，零位采用保存的装配姿态。`J1.2.swing` 和 `J2` 的范围参考原装配的干涉验证。`J3.1` 的上臂和转轴随回转关节一起运动，内部夹角固定为 90°。

CAD 网格按米导入，场景有一张可接触的地面。MuJoCo 使用凸包检测网格接触。J2 的销轴与活动臂、J3.1 的底座与销轴属于装配配合，已排除这两对接触。实时改长采用单点凸体接触，适用于仿真中的接触检查。

## 文件位置

| 路径 | 用途 |
| --- | --- |
| `main.py` | 窗口和命令行入口 |
| `config/joint_graph.json` | 关节节点及有向边 |
| `models/scene.xml` | MuJoCo 场景入口、材质与执行器增益 |
| `models/mechanism.xml` | 五个 CAD 工位的相对位姿、关节与执行器 |
| `models/meshes/` | 从零件导出的 STL 文件 |
| `joint_sim/assembly.py` | 将模块序列编译成串联 MJCF 和关节图 |
| `joint_sim/graph.py` | 节点、邻接表与图加载 |
| `joint_sim/controller.py` | 模型绑定、度数转换、限位检查与角度读回 |
| `joint_sim/simulation.py` | MuJoCo 仿真步进和 Viewer 同步 |
