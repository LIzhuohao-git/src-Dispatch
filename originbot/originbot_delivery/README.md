# OriginBot Delivery

这个包在现有 OriginBot ROS 2 工程上补全送餐机器人需要的两层能力：

1. 用 ArUco 码给重复度较高的地图提供全局定位校正。
2. 通过 rosbridge 暴露一套 Web 可调用的任务服务，完成启动底盘、建图、站点管理、标志位管理和站点导航。

## 总体数据流

```text
base / lidar / camera
        |
        +-- /odom (odom -> base_footprint)
        +-- /imu
        +-- /scan
        +-- /image + /camera_info
                        |
              aruco_localization
                        |
                        +-- 建图期：自动登记标志位 map 系坐标 -> markers.json
                        +-- 导航期：/aruco/pose (map frame)，偏差超过阈值时
                                            |
                                            v
                                     /initialpose 重设 AMCL
                                            |
                                            v
                        Nav2 (map_server + AMCL + planner/controller/...)
```

`delivery_server` 的导航栈使用 **AMCL 定位**（`nav_bringup.launch.py`，即 nav2_bringup 自带 AMCL），
ArUco 识别到已登记标志位后，若与 AMCL 位姿偏差超过阈值（默认 0.3 m / 15°，最短 5 s 一次），
会向 `/initialpose` 重新发布位姿来纠正 AMCL。

TF 归属保持单一：

- `originbot_base` 唯一发布 `odom -> base_footprint`。
- 建图期 `map -> odom` 由所选建图算法发布；导航期由 AMCL 发布。
- 仓库同时提供无 AMCL 的全局 EKF 方案（`originbot_navigation` 的 `ekf_map.launch.py` +
  `nav_bringup_no_amcl.launch.py`，见 `launch/ekf.md`），但与本包 Web 流程互斥：
  不要同时运行 AMCL 和全局 EKF，否则会出现两个 `map -> odom`。

## 依赖

- RDK X5，推荐 ROS 2 Humble。
- `slam_toolbox`、`nav2_bringup`、`robot_localization`。
- `rosbridge_server`。
- `websockets`（`fleet_agent` 连接中控用；`pip3 install websockets`）。
- `python3-opencv` 以及包含 `cv2.aruco` 的 OpenCV contrib。
- 相机内参由 `/camera_info` 提供，通常来自 `hobot_usb_cam` 的标定文件。

## 构建

```bash
source /opt/ros/humble/setup.bash
# fleet 接入新增了 originbot_msgs 的 msg/srv，必须一起编译
colcon build --symlink-install --packages-select originbot_msgs originbot_delivery
source install/setup.bash
```

## Web 启动

```bash
ros2 launch originbot_delivery delivery_bringup.launch.py
```

浏览器打开：

```text
http://<RDK_X5_IP>:8080
```

页面中的 WebSocket 地址填写：

```text
ws://<RDK_X5_IP>:9090
```

## 车队接入配置（机器人 ID / ROS 域）

多台车跑同一份代码时，每台车必须有不同的 `robot_id` 和 `ROS_DOMAIN_ID`，
否则同一 DDS 域里的 `/scan`、`/cmd_vel`、`/tf` 会互相串。

打开参数配置页：

```text
http://<RDK_X5_IP>:8080/params.html
```

在“车队接入（机器人身份）”中填写：

| 参数 | 示例 | 说明 |
|---|---|---|
| 小车 ID | `rb01` | 必须与中控 `config/demo.json` 的 `robots[].id` 一致 |
| ROS_DOMAIN_ID | `11` | 每台车唯一，建议 11、12、13… |
| ROS 仅本机通信 | 开 | 机器人内部 DDS 不出本机，最安全 |
| 中控地址 | `ws://192.168.1.10:8000` | `fleet_agent` 连接的中控 |
| 地图/路网版本 | `demo-9x7` | 必须与中控 `demo_generated.json` 的 `version` 一致 |

> “ROS 仅本机通信”开启后，外部电脑的 `ros2 topic list` 看不到本车 topic；
> 这是有意的隔离。Web 页面和 rosbridge 走 TCP，不受影响。

保存后点“保存并重启整车服务”：

1. 参数写入 `~/.originbot_delivery/config/robot_params.json`；
2. 生成 `generated/fleet.json` 和 `generated/fleet.env`；
3. `delivery_bringup.launch.py` 在创建任何 ROS 节点前读取 `fleet.json`，
   设置 `ROS_DOMAIN_ID` / `ROS_LOCALHOST_ONLY`；
4. 整车服务重启，Web/rosbridge 一起切到新域，页面会断开约 10 秒。

> **注意**：`8080` 是 Web 页面，`9090` 是 rosbridge WebSocket，不是配置页面。
> `ROS_DOMAIN_ID` 是启动期环境变量，运行中的进程改不了；所以必须整栈重启。
> 如果机器人不是用 systemd 自启动，按钮会提示手动重启
> `ros2 launch originbot_delivery delivery_bringup.launch.py`。
> “重启整车服务”需要服务以 root 运行；若 `RUN_USER` 是普通用户，
> 请用 `sudo systemctl restart originbot-delivery`，或给该用户配置
> 免密 sudoers。

`fleet_agent` 可以直接读取 `fleet.json`；手动运行时也可以 source
`fleet.env`：

```bash
source ~/.originbot_delivery/config/generated/fleet.env
python3 fleet_agent.py   # 自动读取 robot_id / server / graph_version
```

> 如果 `fleet_agent` 是独立的 systemd 服务，修改 `ROS_DOMAIN_ID` 后
> 它也要一起重启，否则 agent 还在旧域里，看不到整车服务。最省事的做法是
> 把 agent 并入 `delivery_bringup.launch.py`，跟整车服务同生共死。

### 从 fleet_center 同步路网与版本

中控和车端必须使用同一套节点名、坐标和 `graph_version`。把 Windows 中控的
`config/demo_generated.json`（或现场生成的完整配置）拷到车上后执行：

```bash
python3 /userdata/dev_ws/src/originbot/originbot_delivery/scripts/import_fleet_config.py \
  --config /path/demo_generated.json \
  --robot-id rb01 --home-node n11 \
  --set-fleet --auto-home-pose
```

- 生成 `~/.originbot_delivery/config/routes.json` 与 `stations.json`；
- `--set-fleet` 会把 `robot_id`、`graph_version`、`home_node` 合并进
  `robot_params.json` 和 `generated/fleet.json`；
- `--auto-home-pose` 仅在“每次开机都停在待命节点”时开启，否则请去掉并在
  Web 地图上手动设初始位姿；
- 中控 `map` 的 `resolution`/`origin` 必须与车端 AMCL 地图一致，否则节点名
  对上了位姿也对不上；
- 改完重启整车服务，让 `fleet_agent` / `route_follower` 重新读取配置。

## 中控调度接入（fleet_agent）

车端已经实现中控协议。调度端（Windows `fleet_center`）不需要安装 ROS，
机器人主动外连中控 WebSocket，不需要开放任何入站端口。

### 车端新增接口

```text
/delivery/fleet_task     originbot_msgs/srv/ExecuteRoute    # 中控下发整条路径
/delivery/fleet_permit   originbot_msgs/srv/ExtendPermit    # 延长 permit 与租约
/delivery/fleet_mode     originbot_msgs/srv/SetFleetMode    # LOCAL / FLEET / SAFE
/route/fleet_state       originbot_msgs/msg/FleetRobotState # 5 Hz 状态
/route/fleet_event       originbot_msgs/msg/FleetEvent      # 节点/到站/阻塞/租约事件
/fleet/grab_control      std_srvs/srv/Trigger               # 车机 Web 抢占控制权
/fleet/release_control   std_srvs/srv/Trigger               # 车机 Web 释放控制权
/fleet/control_state     std_msgs/msg/String                # 控制权状态（JSON，latch）
```

这些服务由 `route_follower` 提供（permit 必须在执行器内部才能严格执行），
`delivery_server` 只订阅 `/route/fleet_state` 做 Web 端互锁。

### 行为约定

- `LOCAL`：Web 本地导航和手动遥控可用，中控任务会被拒绝；
- `FLEET`：只接受中控任务，Web 本地导航/手动模式自动锁定；
- `SAFE`：立即停车，等待人工处理；
- 控制权：车机 Web 点“抢占控制权”后上报 `authority=local`，立即取消中控
  任务并切 LOCAL；此时中控的 takeover/set_mode FLEET 都会被车端拒绝。
  只有在车机 Web 点“释放控制权”（`authority=released`）后，车辆才切回
  FLEET，中控才能重新接管/派单。锁存写入
  `~/.originbot_delivery/config/generated/control_authority.json`，agent
  重启后仍然有效；
- 路径由中控给，车端不再重新 Dijkstra；
- `permit_index` 是硬边界：到达边界且许可未延长时停车并发
  `WAITING_PERMIT`，绝不越过；
- 租约 `lease_sec` 到期未刷新：立即停车、发 `LEASE_LOST`、进入 SAFE；
- 激光缺失、TF 丢失、前方障碍都会发 `BLOCKED`，恢复后发 `BLOCKED_CLEARED`；
- 每跨过一个节点发 `NODE_PASSED`，中控据此释放已走过的边并延长许可；
- 空闲（无车队任务）且已定位时，按当前位姿把最近的路网节点作为
  `current_node` 上报，`node_source="NEAREST"`，并带 `node_distance`。
  中控据此恢复人工挪车后的位置和占用；距离超过
  “空闲位置上报距离”（`idle_node_max_dist`，默认 1.0 米）时上报空节点，
  中控会认为位置未知并拒绝派单，直到把车挪到节点附近。

### fleet_agent

`fleet_agent` 已作为独立可执行节点加入包内，并随
`delivery_bringup.launch.py` 一起启动。它负责：

1. 发现 `/delivery/fleet_mode` 不存在时，调用 `/delivery/control_system`
   拉起底盘和导航栈；
2. 等待 AMCL 定位可用（`/route/fleet_state.localized`）且服务就绪后，
   切 FLEET 并连接中控；
3. 转发任务、许可、取消、接管；上报状态和事件；
4. 中控失联超过 `lease_sec + 3s` 时取消任务（车端第二道保险）；
5. 人工接管后保持 LOCAL，直到中控明确发 `set_mode FLEET`，不会自动抢回控制权；
6. 车机 Web 抢占控制权后锁存 LOCAL，拒绝中控 takeover/set_mode，并把它
   持久化到 `control_authority.json`；只有 Web 点“释放控制权”才切回 FLEET。

依赖：

```bash
pip3 install websockets
```

### 初始位姿

AMCL 冷启动必须有初始位姿，定位起来后 `fleet_agent` 才会连接中控。

两种做法：

- **默认/安全**：每次开机在 Web 页面点一次“设定位姿”（或调用
  `/delivery/set_pose`）；
- **无人值守**：在“车队接入”里填写“待命节点”（如 `p1`）并打开
  “开机自动设初始位姿”。导航启动时会用 `routes.json` 里该节点的
  坐标设置 AMCL。**只有每次开机车都停在待命位时才能开启**，否则
  定位会从一个错误位置开始。

人工把车搬走再放下时，不要依赖开机自动设位姿：放下后先在 Web 地图上
重新设一次初始位姿，确认车标在正确位置，再让车切回 FLEET。车端会按
新位姿上报最近的节点，中控自动更新位置和占用，不需要手动改配置。

### 现场一致性检查

- 中控 `config/demo.json` 的节点/站点坐标必须和本车 `routes.json` 在
  同一张地图的 `map` 坐标系下；
- 中控与本车的 `version` / `graph_version` 必须完全一致，否则 agent
  会进入 SAFE；
- 每台车 `robot_id` 唯一且与中控 `robots[].id` 一致；
- 每台车 `ROS_DOMAIN_ID` 唯一，`ROS_LOCALHOST_ONLY=1`。

## 开机自启动

`delivery_bringup.launch.py` 只启动 Web / rosbridge 服务层，无需图形界面，适合开机自启。包内提供 systemd 服务模板和一键安装脚本（位于 `scripts/`）：

```bash
cd /userdata/dev_ws/src/originbot/originbot_delivery
sudo bash scripts/install_autostart.sh            # 安装并立即启动
sudo bash scripts/install_autostart.sh --no-start # 只安装并设置开机自启，暂不启动
sudo bash scripts/install_autostart.sh --uninstall # 卸载自启动
sudo bash scripts/install_autostart.sh --dry-run  # 预览生成的 systemd 配置，不实际安装
```

脚本会自动探测 ROS 环境（`/opt/ros/humble/setup.bash`）和工作空间（向上查找 `install/setup.bash`），也可通过环境变量覆盖：

```bash
sudo ROS_SETUP=/opt/ros/humble/setup.bash \
     WS_SETUP=/path/to/ws/install/setup.bash \
     RUN_USER=root \
     bash scripts/install_autostart.sh
```

安装后常用命令：

```bash
systemctl status originbot-delivery
journalctl -u originbot-delivery -f
```

注意：

- 服务开启后不要再手动运行 `ros2 launch originbot_delivery delivery_bringup.launch.py`，`delivery_bringup.launch.py` 的单实例保护会拒绝重复启动，导致服务反复重启。
- `delivery_server` 在页面操作时通过 `ros2 launch` 拉起底盘、雷达、相机和导航（见 `delivery_server.py` 的 `commands`），因此服务运行用户需要对相关设备节点有访问权限，RDK X5 默认 `root` 即可。
- 服务运行用户（`RUN_USER`）同时决定状态文件位置 `~/.originbot_delivery`，请保持与手动运行时一致，避免地图、站点等配置读取路径变化。
- 自启动只拉起 Web / rosbridge 服务层，底盘、雷达、相机仍需在页面点击 `Start Base`。

## 操作流程

1. 在 Web 页面点击 `Start Base`，启动底盘、雷达和相机。
2. 在 Web 页面的 `建图算法` 中选择 `SLAM Toolbox` 或 `Cartographer`，点击
   `Start Mapping`。该操作会启动所选建图算法，并同步启动 ArUco 定位用于自动登记标志位。
3. 遥控或手推机器人完成建图。每经过一个 ArUco 码时放慢速度，让相机连续识别到它
   （默认需 ≥5 帧、观测跨度 ≥1 s），节点会自动把该标志位的 map 系坐标写入
   `~/.originbot_delivery/config/markers.json`。
4. 建图完成后点击 `Save Map`。
5. 点击 `Start Navigation`。该操作会停止 Cartographer，并启动带 AMCL 的 Nav2，
   自动加载最近保存的地图，并把建图坐标系换算为 AMCL 初始位姿。
6. 在 `Stations` 面板建立站点（ArUco 标志位一般无需手动录入，建图时已自动登记）。
7. 从导航下拉框选择站点，点击 `Navigate`。导航过程中识别到已登记标志位时，
   会持续纠正 AMCL 定位。

保存地图后，`delivery_server` 会把最近一次保存的 `.yaml` 路径记录在 `~/.originbot_delivery/config/state.json` 中。下次启动导航时，如果没有额外指定地图，会自动加载这张最近保存的地图。

## 地图共享（车端上传 / 拉取）

车端 Web 的“地图”面板新增两个按钮：

- **上传到中控**：把当前选中的本车地图打包上传到 Windows 中控。
- **从中控拉取**：从“刷新中控地图”得到的地图列表中选择一张，覆盖本车地图。

一个地图包包含：

```text
<name>.yaml / <name>.pgm
stations.json
routes.json
markers.json
```

地图图片目前只接受 PGM（P5/P2），与 `nav2_map_server` 的输出一致。

中控按地图名称保存多张地图，并在 `fleet_center/central_maps/` 下维护：

```text
central_maps/
├── index.json              # 当前显示的地图、上传时间、来源车号、分辨率/origin
└── <name>/
    ├── map.yaml / map.pgm
    ├── stations.json / routes.json / markers.json
    ├── manifest.json
    └── preview.png         # 供中控 Web 直接显示
```

操作约定：

1. 中控地址复用 `~/.originbot_delivery/config/generated/fleet.json` 的 `fleet_server`，不再在车端页面重复填写。
2. 上传/拉取只在 `LOCAL` 模式允许；建图、导航、路网跟随任一运行时会拒绝，需先停止。
3. 拉取会先备份旧文件到 `~/originbot_maps/.map_backups/<name>-<时间>-<pid>/`，再覆盖地图、站点、路网和 ArUco 标记。
4. 拉取后 `state.json` 的 `last_map_yaml` 会指向新地图，但 AMCL 不会自动重定位；请在 Web 地图上重新设定初始位姿后再导航。
5. 中控上传成功后会更新自己的 `map.image/resolution/origin`，中控页面通过 `map_rev` 自动刷新地图和上传的站点/路网图层。
6. 中控地图面板右上角的 **“更新调度路网”** 按钮会把当前地图包的 `routes.json`/`stations.json` 应用为中控调度路网；要求无进行中任务，应用后各车仍需重新“从中控拉取”。`graph_version` 不变。

新增 ROS 服务：

```text
/delivery/map_sync   originbot_msgs/srv/MapSync
  command: list / upload / pull
  map_name: 上传=本车地图名；拉取=中控地图名（空=当前地图）
  data_json: list 返回中控地图列表；upload/pull 返回结果详情
```

中控新增 HTTP 接口：

```text
GET  /api/maps                 # 地图列表
POST /api/maps/upload          # 车端上传地图包（JSON + base64 pgm）
GET  /api/maps/latest          # 当前地图包
GET  /api/maps/<name>          # 指定地图包
POST /api/maps/<name>/current  # 切换中控当前显示地图
```

首次启用需重新编译：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select originbot_msgs originbot_delivery
source install/setup.bash
```

中控需要安装 Pillow（用于 PGM 转 PNG 预览）：

```bash
pip install pillow
```

## 键盘遥控

Web 控制台中的“键盘控制”面板用于建图或人工推车。先连接 rosbridge，点击“进入手动模式”，然后用以下按键控制：

```text
W / 上方向键：前进
S / 下方向键：后退
A / 左方向键：左转
D / 右方向键：右转
空格：急停
```

进入手动模式时会先请求取消当前导航任务，避免 Nav2 和键盘同时写入 `/cmd_vel`。退出手动模式或页面失去焦点时会立即发布零速度。

## ArUco 标定

每个 ArUco 标志位包含三个量：

- 物理标记 ID，以及物理标记边长。
- 标记在已保存地图中的全局坐标 `x/y`。
- 标记在 `map` 坐标系中的朝向 `yaw`。

配置会持久化到：

```text
~/.originbot_delivery/config/markers.json
```

### 相机内参标定（让兜底内参可信）

`camera_info_relay` 在收不到真实 `/camera_info` 时会兜底发布一份内参。若从未标定，
兜底只是占位值（`fx=fy=500`），ArUco 的 PnP 解算会产生系统性偏差（越远越偏）且无告警。
请用棋盘格实测一次，把兜底升级为标定值：

```bash
# 标定板：7 x 9 内角点（即 8 x 10 个方格，约 80x100mm）、方格边长 10mm，
# 贴平整硬板上。先在 Web 端"启动底盘"，然后在 RDK 上运行：
# （板面较小，手持棋盘在 0.15~0.35m 近距离内多角度采集，覆盖画面四角；
#   0.35m 处方格仍约 10px 可检出，尽量靠近采集）
ros2 run originbot_bringup calibrate_camera
```

- 结果写入 `~/.originbot_delivery/config/camera_calibration.yaml`，
  重启底盘（`camera_info_relay`）后自动作为兜底内参生效，启动日志会注明来源。
- `RMS 重投影误差 < 0.5px` 为优；`> 1.0px` 建议重标。
- 相机分辨率变化后必须重新标定。
- 无显示环境（SSH）时加 `--no-gui`；台架标定可加 `--device /dev/video0` 脱离 ROS 运行。

### 建图期自动登记（推荐）

`aruco_localization` 在建图期间会自动识别"尚未登记"的标志位：利用当前建图算法发布的
`map -> odom` TF，把相机观测到的标志位换算到 map 系，多次观测收敛后自动写入
`markers.json`。参数（`aruco_localization` 节点）：

```text
auto_register              true   是否开启自动登记
register_min_observations  5      最少观测帧数
register_min_span_sec      1.0    观测时间跨度下限（秒）
register_max_stddev        0.15   观测位置标准差上限（米），防止把抖动数据写进去
register_amcl_timeout      10.0   收到 AMCL 位姿后多少秒内禁止自动登记（导航期）
```

自动登记只在"没有 AMCL 位姿输入"时进行（即建图阶段）；进入导航后节点自动停止登记，
只做定位校正。若某次登记结果不理想，可在 Web 的 `ArUco Markers` 面板删除后重新建图录入。
环境中的标志位间隔建议 2~3 m。边长有两级配置：

- `markers.json` 顶层的 `marker_size` 与参数配置页「相机与 ArUco 规格」里的同名项是**全局默认值**；
- 每个标志位可以在 Web 的 `ArUco Markers` 面板里单独设 `size`，**该值优先**，未设置（或设为 0）的标志位才用全局值。

实际打印边长务必实测：差 1cm，距离解算约偏 6%。修改全局值不会影响已单独设过边长的标志位。

相机安装参数位于 `launch/aruco.launch.py`，默认假设相机在 `base_footprint` 前方。实际安装后必须校准 `camera_x/y/z` 和 `camera_yaw`，并确认 `/camera_info` 内参正确。

Web 页面支持在地图上直接取点。先加载已保存地图，然后在站点或 ArUco 标志位表单中点击“地图取点”，在地图上点击确定 `x/y`，按住并拖拽设置 `yaw`，坐标会自动填入表单。

## 轨道路线导航（route 模式）

除了默认的自由避障导航（Nav2：DWB 在代价地图上自由绕行），本包提供“轨道式”导航：
沿预设拓扑路网（Graph）行驶，**管到点也管路**，遇动态障碍不绕行而是停车等待。
两种模式共用同一套定位（AMCL 的 `map → odom`），区别只在目标发给谁：

| 模式 | 执行器 | 遇动态障碍 | 适用场景 |
|------|--------|-----------|----------|
| `free`（默认） | Nav2 bt_navigator | 自由绕行 | 开阔区域、允许绕行 |
| `route` | `route_follower`（本包） | **停车等待，无限等，消除后续走** | 固定配送路线、走廊、不允许偏离的路径 |

轨道路线模式的行为：

1. 规划：从当前位置投影到最近路网边“上车”（垂距超过 0.6m 则找最近节点直线上车，
   超过 1.5m 拒绝任务），Dijkstra（边权=折线长度）搜索到目标节点的最短边序列。
2. 跟随：投影式纯跟踪（lookahead 0.35m）沿边行驶，起步前先原地转向对准第一段路径；
   到点前自动减速，**到站后原地转到节点朝向（朝向对准，容差 0.1rad）**。
3. 安全：`/scan` 前向 ±30° 扇区 0.45m 内有障碍立即停车，**无限等待**（每 15s 提示一次），
   持续畅通 1.5s 后沿原路继续；激光数据缺失/过期同样停车等待（不盲走）；
   `map → base` TF 丢失停车等待恢复；速度带加速度斜率限幅。

### 路网文件与编辑器

路网保存在 `~/.originbot_delivery/config/routes.json`（route_follower 在每次导航时
自动热加载最新内容）：

```json
{
  "nodes": [{"name": "n1", "x": 1.2, "y": 0.5, "yaw": 0.0, "station": "kitchen"}],
  "edges": [{"a": "n1", "b": "n2", "via": [[2.0, 0.5]]}]
}
```

- 节点 `station` 字段（可选）：绑定到站点；route 模式按站点名导航时匹配它，
  到站朝向取节点 `yaw`。
- 边 `via`（可选）：走廊折线拐点；Web 编辑器 v1 生成直连边，需要拐弯时
  多放一个中间节点即可。

Web 端“路网”面板提供画布编辑器：

- **➕ 添加节点**：在地图上点击放置；自动吸附 0.3m 内的站点（继承位置与朝向）。
  按住拖动可直接设置朝向；不拖动时默认朝最近的节点/站点，不再固定 `yaw=0`；
- **🔗 连接节点**：依次点击两个节点连线（双向可通行）；
- **🧭 设置方向**：按住紫色节点拖动，实时修改该节点 `yaw`；也可在路网
  面板下方的节点表中直接输入 0–360°；
- **🗑 删除**：点击节点删除及其连线，点击连线删边；
- 编辑在本地进行，点**保存路网**才写入后端（结构/引用校验后原子写入）；
- “清空路网”立即生效并保存。

导航面板的“导航方式”下拉框选择 `自由避障（Nav2）` / `轨道路线（沿路网）`，
“开始导航”按所选模式下发；选 route 时若路网为空或目标站点不在路网中会直接拒绝并提示。
“取消导航”对两种模式都有效（delivery_server 根据当前任务模式分发）。

### 与 Nav2 的关系

route 模式**复用**导航栈（`nav_bringup.launch.py`）提供 AMCL 定位与初始位姿交接，
Nav2 空闲时不发布 `/cmd_vel`，route_follower 是唯一的速度写者，无冲突。
“启动导航/停止导航”会一并启停路网跟随器（子系统 `route`，日志在
`<地图目录>/logs/route.log`）。轨道路线不使用 Nav2 规划器/控制器/代价地图，
Nav2 参数调整对 route 模式无效（速度/减停等参数见 route_follower 声明）。

### 新增 ROS 接口

```text
/route/navigate       originbot_delivery/srv/NavigateToStation  # station_name=目标站点
/route/cancel         originbot_delivery/srv/CancelNavigation
/delivery/route       originbot_msgs/srv/RouteGraph              # list/save/clear 路网
/route/status         std_msgs/msg/String                        # 状态（转发到 /delivery/status）
/route/path           geometry_msgs/msg/Path                     # 当前规划路径（RViz 调试）
```

`NavigateToStation.srv` 新增 `mode` 字段（`free`/`route`，留空按 `free`，向后兼容旧前端）。

### 构建（route_follower 首次启用需重新编译两包）

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select originbot_msgs originbot_delivery
source install/setup.bash
sudo bash scripts/install_autostart.sh   # systemd 自启动场景需重装/重启服务
```

## ROS 接口

服务均通过 rosbridge 暴露给 Web：

```text
/delivery/control_system      originbot_delivery/srv/ControlSystem
/delivery/station             originbot_delivery/srv/StationEntry
/delivery/marker              originbot_delivery/srv/MarkerEntry
/delivery/navigate_to_station originbot_delivery/srv/NavigateToStation
/delivery/cancel_navigation   originbot_delivery/srv/CancelNavigation
/delivery/save_map            originbot_delivery/srv/SaveMap
```

ArUco 节点发布：

```text
/aruco/pose         geometry_msgs/msg/PoseWithCovarianceStamped
/aruco/debug_image  sensor_msgs/msg/Image
/aruco/compressed   sensor_msgs/msg/CompressedImage
/aruco/status       std_msgs/msg/String
```

Web 控制台的“摄像头”面板订阅 `/aruco/compressed` 显示实时标注画面，并订阅 `/aruco/status` 显示当前是否识别到 ArUco 码及其编号。这个功能沿用 TogetheROS 的 `hobot_usb_cam` 摄像头链路，把原 `camera_websoket_display.launch.py` 示例中的图像与算法结果展示方式整合进了 rosbridge Web 控制台。

注意：`/aruco/compressed` 必须使用 `compression: "none"`（JSON）订阅，不能使用 `cbor-raw`。当前 rosbridge 的 `cbor-raw` 会把 ROS 消息对象直接交给 CBOR 序列化，`sensor_msgs/CompressedImage` 无法被序列化，会报 `don't know how to cbor serialize object of type CompressedImage`。页面已在 `static/app.js` 中显式指定，并设置了 `throttle_rate: 100`（约 10 fps）控制图像流量。

“定位状态”面板根据 `/odometry/filtered` 的协方差和 `/aruco/status` 判断当前是否定位成功、显示定位置信度、机器人当前位置、最近站点和当前导航目标。

“IMU 状态”面板订阅 `/imu`，显示四元数、欧拉角、角速度和线加速度，并提供按钮调用 `/imu_calibrate` 服务。

任务状态发布：

```text
/delivery/status     std_msgs/msg/String
```
