import json
import os
import subprocess
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _apply_fleet_env():
    """在创建任何 ROS 节点前，把 Web 参数页保存的车队身份写入环境。

    ROS_DOMAIN_ID / ROS_LOCALHOST_ONLY 只在 rclpy.init() 时读取，必须在
    launch 进程里先设置，子进程（delivery_server、web_server、rosbridge、
    delivery_server 再拉起的底盘/导航）才能继承到同一个域。
    """
    config_path = Path(
        os.environ.get(
            "ORIGINBOT_FLEET_CONFIG",
            Path.home() / ".originbot_delivery" / "config" / "generated" / "fleet.json",
        )
    )
    try:
        data = json.loads(config_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        # 首次启动还没有 fleet.json：至少把 DDS 限制在本机，避免多台
        # 未配置的新车在同一个默认域里互相串 topic/TF。
        os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
        print("[fleet] fleet.json 不存在，暂用 ROS_LOCALHOST_ONLY=1")
        return

    domain = data.get("ros_domain_id")
    try:
        domain = int(domain)
    except (TypeError, ValueError):
        domain = None
    if domain is not None and 0 <= domain <= 232:
        os.environ["ROS_DOMAIN_ID"] = str(domain)
    localhost_only = data.get("ros_localhost_only", True)
    if isinstance(localhost_only, str):
        localhost_only = localhost_only.strip().lower() in ("1", "true", "yes", "on")
    os.environ["ROS_LOCALHOST_ONLY"] = "1" if localhost_only else "0"
    for key, env_name in (
        ("robot_id", "ROBOT_ID"),
        ("fleet_server", "FLEET_SERVER"),
        ("graph_version", "GRAPH_VERSION"),
    ):
        value = str(data.get(key) or "").strip()
        if value:
            os.environ[env_name] = value
    print(
        f"[fleet] robot_id={os.environ.get('ROBOT_ID', '')} "
        f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '')} "
        f"ROS_LOCALHOST_ONLY={os.environ.get('ROS_LOCALHOST_ONLY', '')}"
    )


def _ensure_single_instance():
    result = subprocess.run(
        ["pgrep", "-f", "lib/originbot_delivery/delivery_server"],
        capture_output=True,
        text=True,
    )
    if result.returncode == 0:
        print(
            "检测到已有 delivery_server 在运行，请勿重复启动。"
            "如需重启，请先停止当前 delivery_bringup 再启动。",
            file=sys.stderr,
        )
        sys.exit(1)


def generate_launch_description():
    _apply_fleet_env()
    _ensure_single_instance()
    web_port = LaunchConfiguration("web_port", default="8080")
    rosbridge_port = LaunchConfiguration("rosbridge_port", default="9090")

    delivery_server = Node(
        package="originbot_delivery",
        executable="delivery_server",
        name="delivery_server",
        output="screen",
    )

    web_server = Node(
        package="originbot_delivery",
        executable="web_server",
        name="delivery_web_server",
        output="screen",
        parameters=[{"port": web_port}],
    )

    # 车队 agent 与整车服务同生共死；未配置 robot_id / 中控地址时
    # 节点会打印提示后正常退出，不影响本地 Web 调试。
    fleet_agent = Node(
        package="originbot_delivery",
        executable="fleet_agent",
        name="fleet_agent",
        output="screen",
    )

    rosbridge = Node(
        package="rosbridge_server",
        executable="rosbridge_websocket",
        name="rosbridge_websocket",
        output="screen",
        respawn=True,
        respawn_delay=2.0,
        parameters=[
            {
                "address": "0.0.0.0",
                "port": rosbridge_port,
                "retry_startup_delay": 2.0,
                "fragment_timeout": 600,
                "delay_between_messages": 0,
                "max_message_size": 10000000,
            }
        ],
    )

    rosapi = Node(
        package="rosapi",
        executable="rosapi_node",
        name="rosapi",
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("web_port", default_value="8080"),
        DeclareLaunchArgument("rosbridge_port", default_value="9090"),
        delivery_server,
        web_server,
        fleet_agent,
        rosbridge,
        rosapi,
    ])
