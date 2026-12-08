"""Store controlled joints and their directed connections."""

import json
from dataclasses import dataclass
from pathlib import Path


@dataclass(slots=True)
class JointNode:
    name: str
    actuator: str
    target_deg: float = 0.0
    actual_deg: float = 0.0


class JointGraph:
    def __init__(self, nodes: list[JointNode], edges: list[tuple[str, str]]) -> None:
        self.nodes = {node.name: node for node in nodes}
        if not self.nodes or len(nodes) != len(self.nodes):
            raise ValueError("关节图至少需要一个节点，且关节名称必须唯一。")
        if len({node.actuator for node in nodes}) != len(nodes):
            raise ValueError("每个关节节点必须绑定不同的执行器。")

        self._outgoing: dict[str, list[str]] = {name: [] for name in self.nodes}
        for parent, child in edges:
            if parent not in self.nodes or child not in self.nodes:
                raise ValueError(f"边 {parent} → {child} 引用了未知关节。")
            if parent == child or child in self._outgoing[parent]:
                raise ValueError(f"边 {parent} → {child} 重复或连接到自身。")
            self._outgoing[parent].append(child)

    def successors(self, name: str) -> tuple[str, ...]:
        """Return the neighboring joints downstream of this joint."""
        return tuple(self._outgoing[name])

    @classmethod
    def from_json(cls, path: Path) -> "JointGraph":
        try:
            config = json.loads(path.read_text(encoding="utf-8-sig"))
            node_specs = config["nodes"]
            edge_specs = config["edges"]
            if not isinstance(node_specs, list) or not isinstance(edge_specs, list):
                raise ValueError("nodes 和 edges 必须为数组。")
            nodes = []
            for spec in node_specs:
                name, actuator = spec["name"], spec["actuator"]
                if not all(isinstance(item, str) and item.strip() for item in (name, actuator)):
                    raise ValueError("关节名称和执行器名称必须为非空字符串。")
                nodes.append(JointNode(name, actuator))

            edges = []
            for edge in edge_specs:
                if not isinstance(edge, list) or len(edge) != 2 or not all(
                    isinstance(name, str) for name in edge
                ):
                    raise ValueError("每条边必须由两个关节名称组成。")
                parent, child = edge
                edges.append((parent, child))
            return cls(nodes, edges)
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f"关节图 {path} 格式错误：{error}") from error
