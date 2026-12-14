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
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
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


def _authority_file() -> Path:
    """控制权锁存文件：与 fleet.json 放在同一配置目录。"""
    fleet_path = Path(
        os.environ.get(
            "ORIGINBOT_FLEET_CONFIG",
            Path.home() / ".originbot_delivery" / "config" / "generated" / "fleet.json",
        )
    )
    return fleet_path.parent / "control_authority.json"


def _load_authority() -> str:
    """重启后保留“车端已抢占”的锁，避免 agent 重启把控制权悄悄交回中控。"""
    try:
        data = json.loads(_authority_file().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return "released"
    if not isinstance(data, dict):
        return "released"
    value = str(data.get("authority") or "").strip().lower()
    return "local" if value == "local" else "released"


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
        # 控制权：released=允许中控接管/派单；local=车机 Web 已抢占。
        # 只有车端 Web 主动释放后，中控的 takeover/set_mode 才会被接受。
        # 锁存到文件，agent 重启也不会把控制权悄悄交回中控。
        self.authority = _load_authority()
        self.authority_at = time.time()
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
        # 本车 12V 电池；收到 /originbot_status 后会被真实电压覆盖。
        self.battery = 12.0
        self.blocked_sec = 0.0
        self.goal_station = ""
        self.progress_s = 0.0
        self.path_length = 0.0
        self.node_index = 0
        self.lease_sec = 10.0
        self.fleet_state_at = 0.0
        self.amcl_pose_at = 0.0
        self._route_stale = False

        # ---------- 运行控制 ----------
        self._mode_set = False
        self._safe_latched = False
        self._safe_applied = False
        # 若上次退出前是车端本地锁，重启后继续保持 LOCAL，直到 Web 释放。
        self._local_latched = self.authority == "local"
        # 模式服务是异步的：急停后立即恢复调度时，旧的 SAFE 回调可能
        # 比新的 FLEET 回调晚到；用序号只采纳最后一次请求的结果。
        self._mode_request_seq = 0
        # 车端本地锁也连中控：中控需要看到“已连接但被车端锁定”，
        # 才能正确显示控制权并拒绝接管；只是不接受任务。
        self._ws_enabled = self.authority == "local"
        self._last_stack_start = 0.0
        self._agent_started_at = time.monotonic()
        # 上电自动拉起整车只做一次；之后用户点“停止导航”不会被 agent 抢回去。
        self._stack_autostart_done = False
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
        # 车队任务由 route_follower 执行，不经过 delivery_server 的
        # active_nav_mode；取消/急停必须直接打到执行器，否则中央 cancel
        # 只会落到 Nav2 分支并返回“当前没有导航任务”。
        self.cli_route_cancel = self.create_client(
            CancelNavigation, "/route/cancel")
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

        # 控制权状态：TRANSIENT_LOCAL 让车机 Web 晚连也能拿到最后状态。
        control_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.control_pub = self.create_publisher(
            String, "/fleet/control_state", control_qos)
        self.create_service(
            Trigger, "/fleet/grab_control", self.grab_control_callback)
        self.create_service(
            Trigger, "/fleet/release_control", self.release_control_callback)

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
        self.goal_station = msg.goal_station
        self.progress_s = float(msg.progress_s)
        self.path_length = float(msg.path_length)
        self.node_index = int(msg.node_index)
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
                        "authority": self.authority,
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
        self._maybe_lock_local(now)
        self._maybe_request_fleet_mode(now)
        self._refresh_lease(now)
        self._watchdog(now)
        self._publish_state(now)
        self._publish_control_state()

    def _refresh_lease(self, now: float):
        """车端本地续租，只在中控仍有新消息时作为第二道保险。

        中控会按 lease_sec/3 周期发送同下标 permit；agent 在收到新的中控
        消息后才补发一次 ExtendPermit，避免 ROS 服务短时漏收消息就误停。
        中控暂停/崩溃/假死后不再有消息，这里自动停止续租，route_follower
        在 lease_sec 到点时停车——失联必停的语义不能被本地续租架空。
        """
        if not self.task_id or not self._ws_ready:
            return
        # 本地续租只是“ROS 服务偶尔漏收 permit”的补充，不能替代中控心跳。
        # 只有收到新的中控消息之后才允许续租：暂停/崩溃/假死时
        # _last_center_msg 不再前进，这里自动停手，lease 到期后停车。
        if self._last_center_msg <= self._last_lease_refresh:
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
        """整车刚上电时，由 agent 拉起一次底盘/导航/route。

        以前只要 /delivery/fleet_mode 服务短暂不可见就会再次启动导航，
        用户点“停止导航”后又被拉起来，地图拉取一直被互锁拦住。现在只在
        agent 启动后的初始阶段尝试一次，之后完全交给用户/中控控制。
        """
        if self._stack_autostart_done:
            return
        # 给 delivery_server 和 route_follower 留注册时间，避免刚启动就误判。
        if now - self._agent_started_at < 3.0:
            return
        if self.cli_mode.service_is_ready():
            # 导航/路网已经在跑，不需要 agent 再插手。
            self._stack_autostart_done = True
            return
        if not self.cli_control.service_is_ready():
            # 服务还没注册好，下一轮再试，不消耗这次机会。
            return
        self._stack_autostart_done = True
        self._last_stack_start = now
        subsystems = ["base"]
        if self._ekf_enabled():
            # 启用 EKF 时底盘会停发 odom->base_footprint（pub_odom=false），
            # 必须同时拉起 localization，否则没有 TF，AMCL 无法定位。
            subsystems.append("localization")
        subsystems.append("navigation")
        self.get_logger().info(
            "首次启动：自动拉起子系统 " + ", ".join(subsystems)
            + "（之后不再自动重启）")
        for subsystem in subsystems:
            request = ControlSystem.Request()
            request.subsystem = subsystem
            request.enable = True
            self.cli_control.call_async(request)

    @staticmethod
    def _ekf_enabled() -> bool:
        """读取 Web 参数页生成的 ekf.json（不存在/损坏视为关闭）。"""
        path = Path(
            os.environ.get(
                "ORIGINBOT_EKF_CONFIG",
                Path.home() / ".originbot_delivery" / "config" / "generated" / "ekf.json",
            )
        )
        try:
            return bool(json.loads(path.read_text(encoding="utf-8")).get("enabled", False))
        except (OSError, ValueError):
            return False

    def _maybe_lock_local(self, now: float):
        """车机 Web 已抢占时，若模式服务暂时不可用，周期重试切 LOCAL。"""
        if self.authority != "local" or self._safe_latched:
            return
        if self.mode == "LOCAL":
            return
        if not self.cli_mode.service_is_ready():
            return
        if now - self._last_mode_attempt < 5.0:
            return
        self._last_mode_attempt = now
        self.on_mode("LOCAL", {"type": "local_grab"})

    def _maybe_request_fleet_mode(self, now: float):
        if self._safe_latched:
            # 版本不一致/主动 SAFE 后重试下发 SAFE，直到服务真正收到
            if (
                not self._safe_applied
                and self.cli_mode.service_is_ready()
                and now - self._last_mode_attempt >= 5.0
            ):
                self._last_mode_attempt = now
                self.cmd_queue.put({
                    "type": "set_mode", "mode": "SAFE", "internal": True})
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
            # 请求发出后用户可能已在本地点了“抢占控制权”：这时旧的
            # FLEET 回调不能把模式改回 FLEET。
            if self.authority == "local" or self._local_latched:
                return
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
        self._enter_safe("中控失联，已取消任务并进入 SAFE")

    def _publish_state(self, now: float):
        if not self._ws_ready:
            return
        state_fresh = (now - self.fleet_state_at) < 2.0
        state = {
            "robot_id": self.robot_id,
            "mode": self.mode,
            "authority": self.authority,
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
            "goal_station": self.goal_station,
            "graph_version": self.graph_version,
            "progress_s": self.progress_s,
            "path_length": self.path_length,
            "node_index": self.node_index,
        }
        # route_follower 阻塞时控制状态仍是 DRIVE；如果原样转发，会把中控
        # 刚根据 BLOCKED 事件设置的 nav_state 覆盖掉。行驶阶段统一报 BLOCKED，
        # 让界面与阻塞超时逻辑保持一致。
        nav_state = self.nav_state
        if self.blocked_sec > 0.0 and nav_state in (
                "PLANNING", "ROTATE", "DRIVE", "ALIGN", "WAIT_PERMIT"):
            nav_state = "BLOCKED"
        if nav_state in ACTIVE_NAV_STATES:
            state["nav_state"] = nav_state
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
                if self.authority == "local":
                    self._reject_center_control("takeover")
                    continue
                self.on_mode("LOCAL", msg)
            elif typ == "set_mode":
                # 内部 SAFE 重试可能排在中控新的 set_mode FLEET 之后；
                # 若此时 SAFE 已被外部请求解除，丢弃这条过期重试。
                if msg.get("internal") and not self._safe_latched:
                    continue
                target = str(msg.get("mode", "FLEET")).strip().upper()
                if self.authority == "local" and target in ("FLEET", "LOCAL"):
                    self._reject_center_control("set_mode " + target)
                    continue
                self.on_mode(target, msg)

    def on_task(self, msg: dict):
        task_id = str(msg.get("task_id", ""))
        if self.authority == "local":
            self.send_event({
                "robot_id": self.robot_id,
                "task_id": task_id,
                "event": "AUTHORITY_DENIED",
                "node": "",
                "edge": "",
                "detail": "车端已抢占控制权，拒绝中控派单",
                "index": -1,
            })
            return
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
        # task 包本身就是一次许可下发，记一次“已续租”，避免下一拍
        # 在没有新中控消息时重复 ExtendPermit。
        self._last_lease_refresh = time.monotonic()
        self.nav_state = "ASSIGNED"
        self.goal_station = request.goal_station
        self.progress_s = 0.0
        self.path_length = node_s[-1] if node_s else 0.0
        self.node_index = 0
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
        if self.authority == "local":
            return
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
        self._last_lease_refresh = time.monotonic()

    def on_cancel(self, msg: dict):
        requested = str(msg.get("task_id") or "")
        # 网络/调度延迟可能让旧任务的 cancel 在新任务开始后才到；
        # 只接受“没有 task_id（急停）”或“task_id 与当前任务一致”的取消。
        if requested and self.task_id and requested != self.task_id:
            self.get_logger().info(
                f"忽略过期取消: {requested}（当前任务 {self.task_id}）")
            return
        reason = str(msg.get("reason") or "")
        task_id = requested or self.task_id
        self.get_logger().info(f"收到取消: {task_id} ({reason})")
        # 先急停，再让执行器清路径：中央 cancel 不能只等 route_follower
        # 的租约到期，否则最长会晚 lease_sec 才停。
        self._publish_zero()
        self._call_cancel()
        self.task_id = ""
        self.nav_state = "IDLE"
        if reason == "emergency":
            # 兼容只发 cancel 的旧中控；新版中控会再补一条 set_mode SAFE。
            self._enter_safe("收到中控紧急停止，已取消任务并停车", queue=False)

    def on_mode(self, mode: str, msg: dict):
        mode = mode.strip().upper()
        if mode not in ("LOCAL", "FLEET", "SAFE"):
            return
        self._mode_request_seq += 1
        seq = self._mode_request_seq
        if mode in ("FLEET", "LOCAL"):
            # 外部明确要求退出 SAFE：先解除锁存，让队列里可能排在
            # FLEET/LOCAL 之后的内部 SAFE 重试被丢弃。
            self._safe_latched = False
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
            if seq != self._mode_request_seq:
                return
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

    # ------------------------------------------------------------------
    # 控制权：车机 Web 抢占 / 释放
    # ------------------------------------------------------------------
    def _save_authority(self):
        path = _authority_file()
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp = path.with_name(path.name + ".tmp")
            tmp.write_text(
                json.dumps({
                    "authority": self.authority,
                    "updated_at": self.authority_at,
                }, ensure_ascii=False),
                encoding="utf-8",
            )
            os.replace(tmp, path)
        except OSError as exc:
            self.get_logger().warning(f"保存控制权状态失败：{exc}")

    def _publish_control_state(self):
        msg = String()
        msg.data = json.dumps({
            "authority": self.authority,
            "mode": self.mode,
            "task_id": self.task_id,
            "stamp": self.authority_at,
        }, ensure_ascii=False)
        self.control_pub.publish(msg)

    def _reject_center_control(self, action: str):
        """车端本地已抢占时拒绝中控接管/切模式，并回一条明确事件。"""
        self.get_logger().warning(
            f"拒绝中控 {action}：车机 Web 已抢占控制权，需先在车端释放")
        self.send_event({
            "robot_id": self.robot_id,
            "task_id": "",
            "event": "AUTHORITY_DENIED",
            "node": "",
            "edge": "",
            "detail": f"车端已抢占控制权，拒绝中控 {action}；请先在车机 Web 释放",
            "index": -1,
        })
        self._publish_control_state()

    def grab_control_callback(self, request, response):
        del request
        if self.authority == "local":
            response.success = False
            response.message = "车机 Web 已持有控制权，无需重复抢占"
            return response

        self.authority = "local"
        self.authority_at = time.time()
        self._save_authority()
        self._ws_enabled = True
        # 先锁存，避免 on_fleet_state 看到 LOCAL 后触发自动切回 FLEET。
        self._local_latched = True
        self._safe_latched = False
        self._safe_applied = False
        if self.task_id:
            self._publish_zero()
            self._call_cancel()
            self.task_id = ""
            self.nav_state = "IDLE"
        self.on_mode("LOCAL", {"type": "local_grab"})
        self.send_event({
            "robot_id": self.robot_id,
            "task_id": "",
            "event": "AUTHORITY_LOCAL",
            "node": "",
            "edge": "",
            "detail": "车机 Web 抢占控制权，中控暂停接管/派单",
            "index": -1,
        })
        self._publish_control_state()
        response.success = True
        response.message = "已抢占控制权：已取消中控任务并切换 LOCAL"
        return response

    def release_control_callback(self, request, response):
        del request
        if self.authority != "local":
            response.success = False
            response.message = "当前未持有本地控制权"
            return response

        self.authority = "released"
        self.authority_at = time.time()
        self._save_authority()
        self._local_latched = False
        if self._safe_latched or self.mode == "SAFE":
            # SAFE 是安全锁存，释放控制权不能绕过它；等人工恢复调度。
            response.message = "已释放控制权；车辆处于 SAFE，需在中控恢复调度"
        else:
            self.on_mode("FLEET", {"type": "local_release"})
            response.message = "已释放控制权，正在交回中控调度"
        self.send_event({
            "robot_id": self.robot_id,
            "task_id": "",
            "event": "AUTHORITY_RELEASED",
            "node": "",
            "edge": "",
            "detail": response.message,
            "index": -1,
        })
        self._publish_control_state()
        response.success = True
        return response

    def _cancel_route(self):
        """取消 route_follower 正在执行的车队任务。"""
        if not self.cli_route_cancel.service_is_ready():
            self.get_logger().warning("route/cancel 服务未就绪，车队任务未取消")
            return
        future = self.cli_route_cancel.call_async(CancelNavigation.Request())
        future.add_done_callback(self._log_service_result("route/cancel"))

    def _call_cancel(self):
        # 两条链路都发：车队任务在 route_follower，Web 本地导航在
        # delivery_server；任一服务未启动时另一条仍能生效。
        self._cancel_route()
        if not self.cli_cancel.service_is_ready():
            return
        future = self.cli_cancel.call_async(CancelNavigation.Request())
        future.add_done_callback(self._log_service_result("cancel_navigation"))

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

    def _enter_safe(self, reason: str, queue: bool = True):
        """锁存 SAFE 并让 route_follower 停车。

        queue=True 用于 tick/WebSocket 等非主线程：rclpy client 统一回主线程
        调用。on_cancel 已经跑在 process_commands 里，传 queue=False 直接
        下发，避免内部排队的 SAFE 落到后续 set_mode FLEET 之后又把车切回
        SAFE（急停后立即“恢复调度”的竞态）。
        """
        if self._safe_latched:
            return
        self._safe_latched = True
        self.mode = "SAFE"
        self._mode_set = False
        self.get_logger().error(reason)
        if queue:
            self.cmd_queue.put({
                "type": "set_mode", "mode": "SAFE", "internal": True})
        else:
            self.on_mode("SAFE", {})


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
    # launch_ros 的 Node 会追加 `--ros-args -r __node:=fleet_agent`；
    # 这些参数留给后面的 rclpy.init() 处理，argparse 不能因它们退出
    # （之前用 parse_args 导致 fleet_agent 每次启动即死）。
    args, _ = parser.parse_known_args()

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
        # SIGINT 时 rclpy 可能已经自行 shutdown，再调一次会抛
        # "rcl_shutdown already called"，导致停止开关在日志里显示失败。
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
