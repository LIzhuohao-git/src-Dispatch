#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""真车侧 fleet_agent：把中控 WebSocket 协议接到本车 ROS 服务。

它做四件事：
  1. 主动连接中控（机器人不需要开放任何入站端口）；
  2. 把中控的 task / permit / cancel / mode 转成
     /delivery/fleet_task、/delivery/fleet_permit、/delivery/fleet_mode、
     /delivery/cancel_navigation 服务调用；
  3. 把 /route/fleet_state 与 /route/fleet_event 转发给中控；
  4. 做车端第二道租约看门狗：中控失联时取消任务，route_follower 的
     租约到期停车是第二道保险。

启动前先在小车 Web 参数页“车队接入”里填好 robot_id、ROS_DOMAIN_ID、
中控地址和地图版本；也可以显式传参。依赖 websockets：
    pip3 install websockets
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import queue
import threading
import time
from pathlib import Path

try:
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from rclpy.node import Node
    from originbot_msgs.msg import FleetEvent, FleetRobotState, OriginbotStatus
    from originbot_msgs.srv import (
        CancelNavigation,
        ControlSystem,
        ExecuteRoute,
        ExtendPermit,
        SetFleetMode,
    )
except ImportError as exc:  # 在 Windows 上只查看代码时会走到这里
    print("此脚本需要在 RDK X5 的 ROS 2 环境中运行。")
    print("缺少依赖:", exc)
    print("请先按 ROBOT_INTEGRATION.md 编译 originbot_msgs 的 fleet 消息/服务。")
    raise SystemExit(0)

try:
    import websockets
except ImportError:
    print("缺少 websockets，请先执行: pip3 install websockets")
    raise SystemExit(1)


# route_follower 处于这些状态时才上报 nav_state；IDLE/DONE 交给中控自己维护，
# 避免把中控刚设置的 LOADING/WAIT_ROUTE 覆盖成 IDLE。
ACTIVE_NAV_STATES = {
    "PLANNING", "ROTATE", "DRIVE", "ALIGN", "WAIT_PERMIT",
    "BLOCKED", "SAFE", "FAILED", "CANCELLED",
}


def _load_fleet_defaults():
    path = Path(
        os.environ.get(
            "ORIGINBOT_FLEET_CONFIG",
            Path.home() / ".originbot_delivery" / "config" / "generated" / "fleet.json",
        )
    )
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def _yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class FleetAgent(Node):
    def __init__(self, robot_id: str, server: str, graph_version: str):
        super().__init__("fleet_agent")
        self.robot_id = robot_id
        self.server = server.rstrip("/")
        self.graph_version = graph_version
        self.url = f"{self.server}/ws/robot/{self.robot_id}"

        # ---------- 本车状态（以 /route/fleet_state 为准） ----------
        self.mode = "SAFE"
        self.nav_state = "IDLE"
        self.task_id = ""
        self.current_node = ""
        self.current_edge = []
        self.node_source = ""
        self.node_distance = 0.0
        self.permit_index = 0
        self.localized = False
        self.lease_valid = True
        self.pose = (0.0, 0.0, 0.0)
        self.battery = 24.0
        self.blocked_sec = 0.0
        self.lease_sec = 10.0
        self.fleet_state_at = 0.0
        self.amcl_pose_at = 0.0
        self._route_stale = False

        # ---------- 运行控制 ----------
        self._mode_set = False
        self._safe_latched = False
        self._safe_applied = False
        self._local_latched = False
        self._ws_enabled = False
        self._last_stack_start = 0.0
        self._last_mode_attempt = 0.0
        self._last_center_msg = 0.0
        self._task_started_at = 0.0
        self._last_lease_refresh = 0.0

        self.cmd_queue: queue.Queue = queue.Queue()
        self._ws = None
        self._loop = None
        self._ws_ready = False

        # ---------- ROS 接口 ----------
        self.cli_task = self.create_client(ExecuteRoute, "/delivery/fleet_task")
        self.cli_permit = self.create_client(ExtendPermit, "/delivery/fleet_permit")
        self.cli_mode = self.create_client(SetFleetMode, "/delivery/fleet_mode")
        self.cli_cancel = self.create_client(
            CancelNavigation, "/delivery/cancel_navigation")
        self.cli_control = self.create_client(
            ControlSystem, "/delivery/control_system")

        self.create_subscription(
            FleetRobotState, "/route/fleet_state", self.on_fleet_state, 10)
        self.create_subscription(
            FleetEvent, "/route/fleet_event", self.on_fleet_event, 50)
        self.create_subscription(
            OriginbotStatus, "/originbot_status", self.on_status, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.on_pose, 10)
        # route_follower 状态中断时的紧急停车通道（不依赖跟随器还活着）
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        self.create_timer(0.5, self.tick)
        self.thread = threading.Thread(target=self._ws_thread_main, daemon=True)
        self.thread.start()
        self.get_logger().info(
            f"fleet_agent 启动: {self.url}（robot_id={robot_id}, "
            f"graph_version={graph_version}）")

    # ------------------------------------------------------------------
    # ROS 回调
    # ------------------------------------------------------------------
    def on_fleet_state(self, msg: FleetRobotState):
        # SAFE/LOCAL 锁存期间，不要被 route_follower 的旧模式包覆盖，
        # 否则会出现"已判 SAFE 但状态包又报 FLEET"的抖动。
        if msg.mode == "SAFE" or not (self._safe_latched or self._local_latched):
            self.mode = msg.mode or self.mode
        # 跟随器崩溃后重启会回到 LOCAL；若当前没有任务，允许 agent 自动
        # 重新切 FLEET，避免中控一直看到 LOCAL 而无法派单。
        if (
            msg.mode == "LOCAL"
            and self._mode_set
            and not self.task_id
            and not (self._safe_latched or self._local_latched)
        ):
            self._mode_set = False
        self.nav_state = msg.nav_state or self.nav_state
        self.current_node = msg.current_node
        self.current_edge = list(msg.current_edge)
        self.node_source = msg.node_source
        self.node_distance = float(msg.node_distance)
        self.permit_index = int(msg.permit_index)
        self.localized = bool(msg.localized)
        self.lease_valid = bool(msg.lease_valid)
        self.pose = (float(msg.pose_x), float(msg.pose_y), float(msg.pose_yaw))
        self.blocked_sec = float(msg.blocked_sec)
        self.fleet_state_at = time.monotonic()

    def on_fleet_event(self, msg: FleetEvent):
        self.send_event({
            "robot_id": self.robot_id,
            "task_id": msg.task_id,
            "event": msg.event,
            "node": msg.node,
            "edge": msg.edge,
            "detail": msg.detail,
            "index": int(msg.index),
        })
        if msg.task_id == self.task_id and msg.event in (
            "ARRIVED", "FAILED", "CANCELLED", "LEASE_LOST"
        ):
            self.task_id = ""

    def on_status(self, msg: OriginbotStatus):
        voltage = float(msg.battery_voltage)
        if voltage > 1.0:  # 没接电池/驱动未发布时是 0，不要把它当真实电压
            self.battery = voltage

    def on_pose(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose
        self.pose = (
            float(p.position.x),
            float(p.position.y),
            _yaw_from_quaternion(p.orientation),
        )
        self.amcl_pose_at = time.monotonic()

    # ------------------------------------------------------------------
    # WebSocket
    # ------------------------------------------------------------------
    def _ws_thread_main(self):
        asyncio.run(self._ws_loop())

    async def _ws_loop(self):
        while rclpy.ok():
            if not self._ws_enabled:
                await asyncio.sleep(0.5)
                continue
            try:
                async with websockets.connect(
                    self.url, ping_interval=20, ping_timeout=20, open_timeout=5.0
                ) as ws:
                    self._ws = ws
                    self._loop = asyncio.get_running_loop()
                    self._ws_ready = True
                    self._last_center_msg = time.monotonic()
                    await ws.send(json.dumps({
                        "type": "hello",
                        "robot_id": self.robot_id,
                        "graph_version": self.graph_version,
                        "mode": self.mode,
                        "current_node": self.current_node,
                        "node_source": self.node_source,
                        "node_distance": self.node_distance,
                        "battery_voltage": self.battery,
                    }, ensure_ascii=False))
                    self.get_logger().info("已连接中控")
                    async for raw in ws:
                        self._last_center_msg = time.monotonic()
                        try:
                            msg = json.loads(raw)
                        except (TypeError, ValueError):
                            continue
                        if msg.get("type") == "welcome":
                            remote = str(msg.get("graph_version", "") or "")
                            if remote and remote != self.graph_version:
                                self._enter_safe(
                                    f"地图/路网版本不一致：中控 {remote} / "
                                    f"本车 {self.graph_version}")
                            continue
                        self.cmd_queue.put(msg)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self.get_logger().warning(f"中控连接断开: {exc}; 3 秒后重连")
            finally:
                self._ws_ready = False
                self._ws = None
                self._loop = None
            await asyncio.sleep(3.0)

    def _send_json(self, payload: dict):
        if not self._ws_ready or self._ws is None or self._loop is None:
            return
        try:
            asyncio.run_coroutine_threadsafe(
                self._ws.send(json.dumps(payload, ensure_ascii=False)), self._loop
            )
        except RuntimeError:
            pass

    def send_state(self, state: dict):
        self._send_json({"type": "state", "state": state})

    def send_event(self, event: dict):
        self._send_json({"type": "event", "event": event})

    # ------------------------------------------------------------------
    # 周期任务
    # ------------------------------------------------------------------
    def tick(self):
        now = time.monotonic()
        if self._safe_latched:
            # SAFE 是 agent 主动锁存的安全状态：即使 route_follower 已经挂了，
            # 也持续发零速，避免底盘保持最后一帧速度。
            self._publish_zero()
        if self.task_id and (now - self.fleet_state_at) > 2.0:
            self._publish_zero()
            if not self._route_stale:
                self._route_stale = True
                self._fail_task(self.task_id, "route_follower 状态中断")
                self._enter_safe("route_follower 状态中断，已紧急停车")
        elif (now - self.fleet_state_at) <= 2.0:
            self._route_stale = False
        self._maybe_start_stack(now)
        self._maybe_request_fleet_mode(now)
        self._refresh_lease(now)
        self._watchdog(now)
        self._publish_state(now)

    def _refresh_lease(self, now: float):
        """车端本地续租，作为中控 permit 续租之外的第二道保险。

        中控现在会按 lease_sec/3 周期发送同下标 permit；agent 在 WS 仍连接
        时也主动刷新 route_follower 的租约，避免 ROS 服务短时漏收消息就
        误停。WS 断开后停止续租，route_follower 会在 lease_sec 到点时停车，
        失联必停的语义不变。
        """
        if not self.task_id or not self._ws_ready:
            return
        if not self.cli_permit.service_is_ready():
            return
        interval = max(1.0, min(5.0, self.lease_sec / 3.0))
        if now - self._last_lease_refresh < interval:
            return
        self._last_lease_refresh = now
        request = ExtendPermit.Request()
        request.task_id = self.task_id
        request.permit_index = self.permit_index
        request.lease_sec = self.lease_sec
        self.cli_permit.call_async(request)

    def _publish_zero(self):
        try:
            self.cmd_pub.publish(Twist())
        except Exception:
            pass

    def _maybe_start_stack(self, now: float):
        """整车刚上电时，由 agent 拉起底盘/导航/route，避免必须人工点 Web。"""
        if self.cli_mode.service_is_ready():
            return
        if now - self._last_stack_start < 10.0:
            return
        if not self.cli_control.service_is_ready():
            return
        self._last_stack_start = now
        self.get_logger().info("未发现路网跟随器，尝试启动底盘与导航栈")
        for subsystem in ("base", "navigation"):
            request = ControlSystem.Request()
            request.subsystem = subsystem
            request.enable = True
            self.cli_control.call_async(request)

    def _maybe_request_fleet_mode(self, now: float):
        if self._safe_latched:
            # 版本不一致/主动 SAFE 后重试下发 SAFE，直到服务真正收到
            if (
                not self._safe_applied
                and self.cli_mode.service_is_ready()
                and now - self._last_mode_attempt >= 5.0
            ):
                self._last_mode_attempt = now
                self.cmd_queue.put({"type": "set_mode", "mode": "SAFE"})
            return
        if self._mode_set or self._local_latched:
            return
        if not self.cli_mode.service_is_ready():
            return
        if not self.localized:
            return
        if now - self._last_mode_attempt < 5.0:
            return
        self._last_mode_attempt = now
        request = SetFleetMode.Request()
        request.mode = "FLEET"
        request.robot_id = self.robot_id
        request.graph_version = self.graph_version
        request.map_yaml = ""
        request.routes_file = ""
        request.stations_file = ""
        request.lease_sec = self.lease_sec
        future = self.cli_mode.call_async(request)

        def done(fut):
            try:
                result = fut.result()
            except Exception as exc:
                self.get_logger().warning(f"切换 FLEET 失败: {exc}")
                return
            if result is not None and result.success:
                self.mode = "FLEET"
                self._mode_set = True
                self._ws_enabled = True
                self.get_logger().info("已切换 FLEET 模式，开始连接中控")
            else:
                message = result.message if result is not None else "无返回"
                self.get_logger().warning(f"切换 FLEET 被拒绝: {message}")

        future.add_done_callback(done)

    def _watchdog(self, now: float):
        """中控失联/卡死时，agent 作为第二道保险取消任务。

        route_follower 自己的租约看门狗会在 lease_sec 到点时先停车并发
        LEASE_LOST；这里晚 3 秒再兜底，避免两边同时抢着发事件。
        """
        if not self.task_id:
            return
        if now - self._last_center_msg <= self.lease_sec + 3.0:
            return
        self.get_logger().error("中控超过租约时间无消息，取消任务并停车")
        self._call_cancel()
        self.task_id = ""
        self.nav_state = "SAFE"

    def _publish_state(self, now: float):
        if not self._ws_ready:
            return
        state_fresh = (now - self.fleet_state_at) < 2.0
        state = {
            "robot_id": self.robot_id,
            "mode": self.mode,
            "task_id": self.task_id,
            "current_node": self.current_node,
            "current_edge": list(self.current_edge) if self.current_edge else None,
            "node_source": self.node_source,
            "node_distance": self.node_distance,
            "pose": {
                "x": self.pose[0],
                "y": self.pose[1],
                "yaw": self.pose[2],
            },
            "permit_index": self.permit_index,
            "localized": bool(self.localized and state_fresh),
            "lease_valid": bool(self.lease_valid) if self.task_id else True,
            "battery_voltage": self.battery,
            "blocked_sec": self.blocked_sec,
        }
        if self.nav_state in ACTIVE_NAV_STATES:
            state["nav_state"] = self.nav_state
        self.send_state(state)

    # ------------------------------------------------------------------
    # 中控命令 -> ROS 服务
    # ------------------------------------------------------------------
    def process_commands(self):
        while True:
            try:
                msg = self.cmd_queue.get_nowait()
            except queue.Empty:
                return
            typ = msg.get("type")
            if typ == "task":
                self.on_task(msg)
            elif typ == "permit":
                self.on_permit(msg)
            elif typ == "cancel":
                self.on_cancel(msg)
            elif typ == "takeover":
                self.on_mode("LOCAL", msg)
            elif typ == "set_mode":
                self.on_mode(str(msg.get("mode", "FLEET")), msg)

    def on_task(self, msg: dict):
        task_id = str(msg.get("task_id", ""))
        if self.mode != "FLEET" or not self._mode_set:
            self.send_event({
                "robot_id": self.robot_id,
                "task_id": task_id,
                "event": "FAILED",
                "node": "",
                "edge": "",
                "detail": f"本车当前模式 {self.mode}，拒绝任务",
                "index": -1,
            })
            return

        path = msg.get("path") or {}
        points = path.get("points") or []
        points_x = []
        points_y = []
        for point in points:
            try:
                points_x.append(float(point[0]))
                points_y.append(float(point[1]))
            except (TypeError, ValueError, IndexError):
                continue
        node_names = [str(value) for value in path.get("nodes", [])]
        node_x = [float(value) for value in path.get("node_x", [])]
        node_y = [float(value) for value in path.get("node_y", [])]
        node_s = [float(value) for value in path.get("node_s", [])]

        request = ExecuteRoute.Request()
        request.task_id = task_id
        request.kind = str(msg.get("kind", ""))
        request.phase = str(msg.get("phase", ""))
        request.goal_station = str(msg.get("goal", ""))
        request.graph_version = self.graph_version
        request.node_names = node_names
        request.node_x = node_x
        request.node_y = node_y
        request.node_s = node_s
        request.points_x = points_x
        request.points_y = points_y
        request.permit_index = int(msg.get("permit_index", 0))
        request.lease_sec = float(msg.get("lease_sec", self.lease_sec))

        self.task_id = task_id
        self.lease_sec = max(1.0, request.lease_sec)
        self._last_lease_refresh = 0.0
        self.nav_state = "ASSIGNED"
        self._task_started_at = time.monotonic()
        self.get_logger().info(
            f"收到任务 {task_id} {request.phase} -> {request.goal_station}，"
            f"节点 {len(node_names)} 个，permit={request.permit_index}")

        if not self.cli_task.service_is_ready():
            self._fail_task(task_id, "fleet_task 服务未就绪")
            return
        future = self.cli_task.call_async(request)
        future.add_done_callback(
            lambda fut: self._on_task_result(task_id, fut))

    def _on_task_result(self, task_id: str, future):
        try:
            result = future.result()
        except Exception as exc:
            self._fail_task(task_id, f"fleet_task 调用失败: {exc}")
            return
        if result is None or not result.accepted:
            self._fail_task(
                task_id, result.message if result is not None else "无返回")
            return
        self.get_logger().info(f"任务 {task_id} 已受理: {result.message}")

    def _fail_task(self, task_id: str, detail: str):
        self.get_logger().error(f"任务 {task_id} 失败: {detail}")
        if self.task_id == task_id:
            self.task_id = ""
        self.send_event({
            "robot_id": self.robot_id,
            "task_id": task_id,
            "event": "FAILED",
            "node": "",
            "edge": "",
            "detail": detail,
            "index": -1,
        })

    def on_permit(self, msg: dict):
        task_id = str(msg.get("task_id", ""))
        if task_id != self.task_id:
            return
        request = ExtendPermit.Request()
        request.task_id = task_id
        request.permit_index = int(msg.get("permit_index", 0))
        request.lease_sec = float(msg.get("lease_sec", self.lease_sec))
        self.lease_sec = max(1.0, request.lease_sec)
        if not self.cli_permit.service_is_ready():
            self.get_logger().warning("fleet_permit 服务未就绪，许可未延长")
            return
        future = self.cli_permit.call_async(request)
        future.add_done_callback(self._log_service_result("fleet_permit"))

    def on_cancel(self, msg: dict):
        task_id = str(msg.get("task_id", self.task_id))
        self.get_logger().info(f"收到取消: {task_id} ({msg.get('reason', '')})")
        self.task_id = ""
        self.nav_state = "IDLE"
        if not self.cli_cancel.service_is_ready():
            self.get_logger().warning("cancel_navigation 服务未就绪")
            return
        future = self.cli_cancel.call_async(CancelNavigation.Request())
        future.add_done_callback(self._log_service_result("cancel_navigation"))

    def on_mode(self, mode: str, msg: dict):
        mode = mode.strip().upper()
        if mode not in ("LOCAL", "FLEET", "SAFE"):
            return
        request = SetFleetMode.Request()
        request.mode = mode
        request.robot_id = self.robot_id
        request.graph_version = self.graph_version
        request.map_yaml = ""
        request.routes_file = ""
        request.stations_file = ""
        request.lease_sec = float(msg.get("lease_sec", self.lease_sec))
        if not self.cli_mode.service_is_ready():
            self.get_logger().warning("fleet_mode 服务未就绪，模式切换被丢弃")
            return
        future = self.cli_mode.call_async(request)

        def done(fut):
            try:
                result = fut.result()
            except Exception as exc:
                self.get_logger().warning(f"切换 {mode} 失败: {exc}")
                return
            if result is not None and result.success:
                self.mode = mode
                self._mode_set = mode == "FLEET"
                # 人工接管后保持 LOCAL，直到中控明确发 set_mode FLEET
                # （clear_unknown），不能 5 秒后自动把控制权抢回来。
                if mode == "FLEET":
                    self._safe_latched = False
                    self._safe_applied = False
                    self._local_latched = False
                elif mode == "LOCAL":
                    self._local_latched = True
                    self._safe_latched = False
                    self._safe_applied = False
                else:
                    self._safe_latched = True
                    self._safe_applied = True
                    self._local_latched = False
                if mode != "FLEET":
                    self.task_id = ""
                self.get_logger().info(f"模式已切换为 {mode}")
            else:
                self.get_logger().warning(
                    f"切换 {mode} 被拒绝: "
                    f"{result.message if result is not None else '无返回'}")

        future.add_done_callback(done)

    def _call_cancel(self):
        if not self.cli_cancel.service_is_ready():
            return
        self.cli_cancel.call_async(CancelNavigation.Request())

    def _log_service_result(self, name: str):
        def done(fut):
            try:
                result = fut.result()
            except Exception as exc:
                self.get_logger().warning(f"{name} 调用失败: {exc}")
                return
            if result is None:
                self.get_logger().warning(f"{name} 无返回")
            elif hasattr(result, "success") and not result.success:
                self.get_logger().warning(f"{name} 返回失败: {result.message}")
        return done

    def _enter_safe(self, reason: str):
        if self._safe_latched:
            return
        self._safe_latched = True
        self.mode = "SAFE"
        self._mode_set = False
        self.get_logger().error(reason)
        # 这个方法可能跑在 WebSocket 线程；rclpy client 统一回主线程调用。
        self.cmd_queue.put({"type": "set_mode", "mode": "SAFE"})


def main():
    fleet = _load_fleet_defaults()
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--robot-id",
        default=os.environ.get("ROBOT_ID") or fleet.get("robot_id") or "",
        help="默认取 ROBOT_ID 或 fleet.json 的 robot_id",
    )
    parser.add_argument(
        "--server",
        default=os.environ.get("FLEET_SERVER") or fleet.get("fleet_server") or "",
        help="中控地址，例如 ws://192.168.1.10:8000",
    )
    parser.add_argument(
        "--graph-version",
        default=os.environ.get("GRAPH_VERSION")
        or fleet.get("graph_version")
        or "",
        help="地图/路网版本，必须与中控一致",
    )
    args = parser.parse_args()

    if not args.robot_id:
        print("未配置 robot_id：请在小车 Web 参数页填写，或传 --robot-id。")
        return 0
    if not args.server:
        print("未配置中控地址：请在小车 Web 参数页填写，或传 --server。")
        return 0

    # 独立运行 agent 时，也要让 rclpy 进入和整车相同的域；
    # 已经由 launch/systemd 设置过就不要覆盖。
    if "ROS_DOMAIN_ID" not in os.environ and "ros_domain_id" in fleet:
        os.environ["ROS_DOMAIN_ID"] = str(int(fleet["ros_domain_id"]))
    if "ROS_LOCALHOST_ONLY" not in os.environ and "ros_localhost_only" in fleet:
        os.environ["ROS_LOCALHOST_ONLY"] = (
            "1" if fleet["ros_localhost_only"] else "0"
        )

    rclpy.init()
    node = FleetAgent(args.robot_id, args.server, args.graph_version)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.process_commands()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
