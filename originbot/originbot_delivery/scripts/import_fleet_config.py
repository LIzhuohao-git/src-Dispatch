#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 fleet_center 的 demo_generated.json 导入车端配置。

车队调度要求中控和车端使用同一套节点名、坐标和 graph_version：

  fleet_center/config/demo_generated.json
      nodes    -> ~/.originbot_delivery/config/routes.json
      edges    -> routes.json（via 折线一并保留）
      stations -> ~/.originbot_delivery/config/stations.json
      version  -> 车端 graph_version

用法（在 RDK X5 上，先把 Windows 中控的配置文件拷过来）：

  python3 import_fleet_config.py --config /path/demo_generated.json \\
      --robot-id rb01 --home-node n11 --set-fleet --auto-home-pose

默认只写 routes.json / stations.json；--set-fleet 会同时把 robot_id、
graph_version、home_node（以及可选的 auto_home_pose）合并进
~/.originbot_delivery/config/robot_params.json 和 generated/fleet.json，
避免只改生成文件、下次 Web 保存参数又被覆盖。

注意：
  - 车端地图必须与中控 map 的 resolution/origin 在同一坐标系；
    否则节点名对上了，AMCL 位姿也对不上，中控会报 POSITION_MISMATCH。
  - 中控的 direction=a_to_b/b_to_a 目前会被车端 RouteGraphData 当双向；
    车队任务由中控下发折线点，不受影响；只有车端本地 route 模式会忽略单行。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shlex
import sys
import tempfile
from pathlib import Path


def load_json(path: Path) -> dict:
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
    except (OSError, ValueError) as exc:
        raise ValueError(f"读取 {path} 失败: {exc}") from None
    if not isinstance(data, dict):
        raise ValueError(f"{path} 顶层必须是 JSON 对象")
    return data


def atomic_write_json(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(
        prefix=path.name + ".", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as handle:
            json.dump(data, handle, indent=2, ensure_ascii=False)
            handle.write("\n")
    except Exception:
        try:
            os.unlink(name)
        except OSError:
            pass
        raise
    os.replace(name, path)


def _number(value, field: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{field} 不是数字: {value!r}") from None
    if not math.isfinite(result):
        raise ValueError(f"{field} 不是有限数字: {value!r}")
    return result


def build_routes(cfg: dict) -> dict:
    raw_nodes = cfg.get("nodes")
    raw_edges = cfg.get("edges")
    if not isinstance(raw_nodes, list) or not raw_nodes:
        raise ValueError("配置缺少 nodes 数组")
    if not isinstance(raw_edges, list):
        raise ValueError("配置缺少 edges 数组")

    stations_by_node: dict[str, str] = {}
    for station in cfg.get("stations", []):
        if not isinstance(station, dict):
            continue
        node_name = str(station.get("node") or "")
        name = str(station.get("name") or "")
        if node_name and name:
            stations_by_node[node_name] = name

    nodes = []
    names = set()
    for raw in raw_nodes:
        if not isinstance(raw, dict):
            raise ValueError("nodes 里存在非对象项")
        name = str(raw.get("name") or "").strip()
        if not name:
            raise ValueError("存在未命名节点")
        if name in names:
            raise ValueError(f"节点重名: {name}")
        names.add(name)
        entry = {
            "name": name,
            "x": round(_number(raw.get("x"), f"nodes[{name}].x"), 4),
            "y": round(_number(raw.get("y"), f"nodes[{name}].y"), 4),
            "yaw": round(_number(raw.get("yaw", 0.0), f"nodes[{name}].yaw"), 4),
        }
        station = str(raw.get("station") or stations_by_node.get(name) or "").strip()
        if station:
            entry["station"] = station
        nodes.append(entry)

    edges = []
    seen = set()
    for raw in raw_edges:
        if not isinstance(raw, dict):
            raise ValueError("edges 里存在非对象项")
        a = str(raw.get("a") or "")
        b = str(raw.get("b") or "")
        if a not in names or b not in names:
            raise ValueError(f"边引用了不存在的节点: {a}-{b}")
        if a == b:
            raise ValueError(f"边的两端不能相同: {a}")
        key = tuple(sorted((a, b)))
        if key in seen:
            raise ValueError(f"重复边: {a}-{b}")
        seen.add(key)
        entry = {"a": a, "b": b}
        via = raw.get("via") or []
        if via:
            clean = []
            for index, point in enumerate(via):
                try:
                    clean.append([
                        round(_number(point[0], f"edges[{a}-{b}].via[{index}][0]"), 4),
                        round(_number(point[1], f"edges[{a}-{b}].via[{index}][1]"), 4),
                    ])
                except (TypeError, IndexError):
                    raise ValueError(f"边 {a}-{b} 的 via 拐点格式错误") from None
            entry["via"] = clean
        edges.append(entry)

    return {"nodes": nodes, "edges": edges}


def build_stations(cfg: dict, nodes: list[dict]) -> dict:
    by_name = {node["name"]: node for node in nodes}
    stations = []
    seen = set()
    for raw in cfg.get("stations", []):
        if not isinstance(raw, dict):
            continue
        name = str(raw.get("name") or "").strip()
        node_name = str(raw.get("node") or "").strip()
        if not name or not node_name:
            continue
        node = by_name.get(node_name)
        if node is None:
            raise ValueError(
                f"站点 {name} 指向的节点 {node_name} 不在 nodes 里")
        stations.append({
            "name": name,
            "x": node["x"],
            "y": node["y"],
            "yaw": node.get("yaw", 0.0),
        })
        seen.add(name)

    # 节点自带 station、但 stations[] 没列出的，也补进车端站点表。
    for node in nodes:
        name = node.get("station")
        if name and name not in seen:
            stations.append({
                "name": name,
                "x": node["x"],
                "y": node["y"],
                "yaw": node.get("yaw", 0.0),
            })
            seen.add(name)

    return {"stations": stations}


def select_robot(cfg: dict, robot_id: str) -> dict:
    robots = [r for r in cfg.get("robots", []) if isinstance(r, dict)]
    if robot_id:
        for robot in robots:
            if str(robot.get("id")) == robot_id:
                return robot
        raise ValueError(f"配置里找不到 robot_id={robot_id}")
    if len(robots) == 1:
        return robots[0]
    raise ValueError(
        "配置里有多台车，请用 --robot-id 指定本车（例如 --robot-id rb01）")


def merge_fleet_params(
    config_dir: Path,
    robot_id: str,
    graph_version: str,
    home_node: str,
    auto_home_pose: bool,
    fleet_server: str,
    ros_domain_id,
) -> tuple[Path, Path]:
    """合并 robot_params.json 与 generated/fleet.json，返回两个路径。"""
    params_path = config_dir / "robot_params.json"
    generated_path = config_dir / "generated" / "fleet.json"

    params = load_json(params_path) if params_path.exists() else {}
    fleet = params.setdefault("fleet", {})
    if not isinstance(fleet, dict):
        fleet = {}
        params["fleet"] = fleet
    if robot_id:
        fleet["robot_id"] = robot_id
    fleet["graph_version"] = graph_version
    if home_node:
        fleet["home_node"] = home_node
    if auto_home_pose:
        fleet["auto_home_pose"] = True
    if fleet_server:
        fleet["fleet_server"] = fleet_server
    if ros_domain_id is not None:
        fleet["ros_domain_id"] = int(ros_domain_id)
    atomic_write_json(params_path, params)

    generated = load_json(generated_path) if generated_path.exists() else {}
    # 以 robot_params 的 fleet 值补全 generated，保留 generated 里已有的
    # ros_domain_id / ros_localhost_only / fleet_server 等字段。
    for key, value in fleet.items():
        if key in (
            "robot_id", "graph_version", "home_node", "auto_home_pose",
            "fleet_server", "ros_domain_id", "ros_localhost_only",
        ):
            generated[key] = value
    atomic_write_json(generated_path, generated)

    env_path = config_dir / "generated" / "fleet.env"
    values = generated
    if all(key in values for key in
           ("robot_id", "ros_domain_id", "fleet_server", "graph_version")):
        lines = [
            "# 由 import_fleet_config.py 生成；Web 参数页再次保存会覆盖本文件。",
            f"export ROBOT_ID={shlex.quote(str(values['robot_id']))}",
            f"export ROS_DOMAIN_ID={int(values['ros_domain_id'])}",
            "export ROS_LOCALHOST_ONLY="
            + ("1" if bool(values.get("ros_localhost_only", True)) else "0"),
            f"export FLEET_SERVER={shlex.quote(str(values['fleet_server']))}",
            f"export GRAPH_VERSION={shlex.quote(str(values['graph_version']))}",
        ]
        env_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    return params_path, generated_path


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description="把 fleet_center 配置导入车端 routes.json / stations.json")
    parser.add_argument("--config", required=True,
                        help="fleet_center 的 demo_generated.json / 完整配置")
    parser.add_argument(
        "--out-dir",
        default=str(Path.home() / ".originbot_delivery" / "config"),
        help="车端配置目录，默认 ~/.originbot_delivery/config")
    parser.add_argument("--robot-id", default="",
                        help="本车 ID；配置里只有一台车时可省略")
    parser.add_argument("--home-node", default="",
                        help="车端待命节点；默认取中控 robots[].home")
    parser.add_argument("--set-fleet", action="store_true",
                        help="同时写入 robot_params.json / generated/fleet.json")
    parser.add_argument("--auto-home-pose", action="store_true",
                        help="配合 --set-fleet：打开开机自动设初始位姿")
    parser.add_argument("--fleet-server", default="",
                        help="配合 --set-fleet：中控地址 ws://<IP>:8000")
    parser.add_argument("--ros-domain-id", type=int, default=None,
                        help="配合 --set-fleet：本车 ROS_DOMAIN_ID")
    parser.add_argument("--dry-run", action="store_true",
                        help="只打印结果，不写文件")
    args = parser.parse_args(argv)

    if args.ros_domain_id is not None and not (0 <= args.ros_domain_id <= 232):
        print("导入失败: ROS_DOMAIN_ID 必须在 0~232 之间", file=sys.stderr)
        return 2

    try:
        cfg = load_json(Path(args.config).expanduser())
        routes = build_routes(cfg)
        stations = build_stations(cfg, routes["nodes"])
        robot = select_robot(cfg, args.robot_id.strip())
    except ValueError as exc:
        print(f"导入失败: {exc}", file=sys.stderr)
        return 2

    robot_id = str(robot.get("id") or args.robot_id or "")
    home_node = (args.home_node or str(robot.get("home") or "")).strip()
    node_names = {node["name"] for node in routes["nodes"]}
    if home_node and home_node not in node_names:
        print(f"导入失败: home_node={home_node} 不在路网节点中", file=sys.stderr)
        return 2

    graph_version = str(cfg.get("version") or "")
    if not graph_version:
        print("导入失败: 配置缺少 version（车端 graph_version 无法设置）",
              file=sys.stderr)
        return 2
    out_dir = Path(args.out_dir).expanduser()
    routes_path = out_dir / "routes.json"
    stations_path = out_dir / "stations.json"

    print(f"中控版本 graph_version = {graph_version}")
    print(f"节点 {len(routes['nodes'])}，边 {len(routes['edges'])}，"
          f"站点 {len(stations['stations'])}")
    print(f"本车 robot_id = {robot_id or '(未指定)'}，"
          f"home_node = {home_node or '(未指定)'}")
    map_cfg = cfg.get("map") or {}
    if map_cfg:
        print("中控 map: resolution={} origin={} image={}".format(
            map_cfg.get("resolution"), map_cfg.get("origin"),
            map_cfg.get("image") or "(空，UI 不显示底图)"))
        print("  ⚠ 车端 AMCL 地图必须与中控 map 的 resolution/origin 一致")

    directions = {
        str(edge.get("direction", "both"))
        for edge in cfg.get("edges", []) if isinstance(edge, dict)
    } - {"both"}
    if directions:
        print("  ⚠ 中控存在单向边 {}；车端本地 route 模式会按双向处理，"
              "车队任务不受影响".format(", ".join(sorted(directions))))

    if args.dry_run:
        print(f"[dry-run] 将写入 {routes_path}")
        print(f"[dry-run] 将写入 {stations_path}")
        if args.set_fleet:
            print(f"[dry-run] 将更新 {out_dir / 'robot_params.json'}")
            print(f"[dry-run] 将更新 {out_dir / 'generated' / 'fleet.json'}")
        return 0

    atomic_write_json(routes_path, routes)
    atomic_write_json(stations_path, stations)
    print(f"已写入 {routes_path}")
    print(f"已写入 {stations_path}")

    if args.set_fleet:
        if not robot_id:
            print("导入失败: --set-fleet 需要 robot_id", file=sys.stderr)
            return 2
        params_path, generated_path = merge_fleet_params(
            out_dir, robot_id, graph_version, home_node,
            args.auto_home_pose, args.fleet_server, args.ros_domain_id)
        print(f"已更新 {params_path}")
        print(f"已更新 {generated_path}")
        print("请重启整车服务，让 fleet_agent/route_follower 读取新配置。")
    else:
        print("提示：还需在 Web 参数页“车队接入”把 graph_version 设为 "
              f"{graph_version}，home_node 设为 {home_node or '待命节点'}；"
              "或重跑本脚本并加 --set-fleet。")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
