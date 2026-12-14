# Copyright 2019 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Author: Darby Lim
#
# 本文件负责 Cartographer 建图的两类参数：建图算法参数经 lua（cartographer_config_dir
# 指向的 lds_2d.lua），而**栅格地图分辨率不是 lua 选项** —— 它对应
# cartographer_occupancy_grid_node 的 -resolution 启动参数，所以单独经
# generated/cartographer.json 提供，见下方 _load_overrides()。

import json
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import ThisLaunchFileDir

# 栅格分辨率出厂默认值，与 cartographer.launch.py 长期以来的实际生效值一致。
# Web 端参数配置页可修改：~/.originbot_delivery/config/generated/cartographer.json
GRID_DEFAULTS = {"resolution": 0.10}


def _load_overrides():
    """读取 Web 端参数配置页生成的 cartographer 参数（当前只有栅格分辨率）。"""
    overrides_path = (
        Path.home() / ".originbot_delivery" / "config" / "generated" / "cartographer.json"
    )
    params = dict(GRID_DEFAULTS)
    try:
        with open(overrides_path, "r", encoding="utf-8") as handle:
            stored = json.load(handle)
    except (OSError, ValueError):
        return params
    for key in params:
        if key in stored:
            try:
                params[key] = float(stored[key])
            except (TypeError, ValueError):
                pass
    return params


def _resolve_resolution(context, fallback):
    """显式 launch 参数 > cartographer.json > 内置默认值。

    这里的 DeclareLaunchArgument 默认值必须留空串：非空默认值会被写进
    context.launch_configurations，于是 Web 端改的值永远不生效 ——
    robot.launch.py 的 pub_odom / correct_factor_* 踩过同样的坑。
    """
    try:
        text = context.launch_configurations.get("resolution", "")
    except AttributeError:
        text = ""
    if isinstance(text, str) and text.strip():
        try:
            return float(text)
        except ValueError:
            print(
                f"[cartographer.launch] resolution='{text}' 不是合法数字，"
                f"回落到 {fallback}"
            )
    return fallback


def _setup(context):
    resolution = _resolve_resolution(context, _load_overrides()["resolution"])
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [ThisLaunchFileDir(), '/occupancy_grid.launch.py']),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'resolution': str(resolution),
                'publish_period_sec': LaunchConfiguration('publish_period_sec'),
            }.items(),
        ),
    ]


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    cartographer_prefix = get_package_share_directory('originbot_navigation')
    cartographer_config_dir = LaunchConfiguration('cartographer_config_dir', default=os.path.join(
                                                  cartographer_prefix, 'config'))
    configuration_basename = LaunchConfiguration('configuration_basename',
                                                 default='lds_2d.lua')

    publish_period_sec = LaunchConfiguration('publish_period_sec', default='1.0')

    # Cartographer 要求 IMU 与 tracking_frame 重合（平移 < 1e-5），而 IMU
    # 实际安装在 imu_link（相对 base_link 有 x/y/z 偏移和 roll/yaw 旋转）。
    # imu_relay 把 /imu 原始数据旋转到 base_footprint 系后发布到
    # /imu_cartographer，cartographer 订阅该虚拟话题即可满足重合检查。
    imu_relay_node = Node(
        package='originbot_navigation',
        executable='imu_relay',
        name='imu_relay',
        output='screen',
    )

    return LaunchDescription([
        imu_relay_node,
        DeclareLaunchArgument(
            'cartographer_config_dir',
            default_value=cartographer_config_dir,
            description='Full path to config file to load'),
        DeclareLaunchArgument(
            'configuration_basename',
            default_value=configuration_basename,
            description='Name of lua file for cartographer'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),

        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time},
                        {'imu_topic': '/imu_cartographer'}],
            remappings=[('imu', '/imu_cartographer')],
            arguments=['-configuration_directory', cartographer_config_dir,
                       '-configuration_basename', configuration_basename]),

        # 栅格分辨率：默认值留空，由 _setup 按"launch 参数 > cartographer.json >
        # 内置默认"解析（见 _resolve_resolution 的说明）。
        DeclareLaunchArgument(
            'resolution',
            default_value='',
            description='OccupancyGrid 分辨率（米/格）；留空则读 Web 端生成的 '
                        'generated/cartographer.json'),

        DeclareLaunchArgument(
            'publish_period_sec',
            default_value=publish_period_sec,
            description='OccupancyGrid publishing period'),

        # OpaqueFunction 放在所有 DeclareLaunchArgument 之后，
        # 否则 context.launch_configurations 里还拿不到这些参数。
        OpaqueFunction(function=_setup),
    ])
