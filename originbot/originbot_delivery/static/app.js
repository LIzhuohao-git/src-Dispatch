const state = {
  ros: null,
  connected: false,
  map: null,
  robotPose: null,
  imuData: null,
  stations: [],
  markers: [],
  manualMode: false,
  pressedKeys: new Set(),
  controlMode: "keyboard",              // 手动控制输入方式：keyboard / joystick
  joystick: { active: false, x: 0, y: 0 }, // 遥杆归一化偏移：x 右+，y 下+
  odomPose: null,      // /odom 的最新位姿 {t, x, y, yaw}（odom 系，t=ROS 时间戳秒）
  odomPoseBuf: [],     // /odom 位姿环形缓冲（含 ROS 时间戳），供点云按扫描时刻取位姿
  mapToOdom: null,     // 反解出的 map→odom 变换 {x, y, yaw}，用于位姿外推
  pickTarget: null,
  pickStartCanvas: null,
  pickCurrentCanvas: null,
  navigationTarget: null,
  // 循环行驶测试：null = 未运行；运行中为
  // { names:[站点名], cycles:轮数, cycle:当前轮(从1起), index:当前段(从0起),
  //   active:是否仍在跑, dispatching:是否正在下发本段 }
  loopTest: null,
  lastArucoStatusTime: 0,
  lastArucoIds: "",
  lastCameraImageTime: 0,
  scan: null,          // 激光雷达最新一帧 LaserScan
  scanCloud: [],       // 变换到地图(map)坐标系后的点 [ [xWorld, yWorld], ... ]
  scanStamp: 0,        // 最近一次收到 /scan 的时间戳(ms)
  showScan: true,      // 是否显示激光点云
  routeGraph: { nodes: [], edges: [] }, // 路网（拓扑 Graph），轨道路线导航用
  editingStation: null, // 正在编辑的站点原名；null = 新增模式（表单标题/按钮随之变化）
  routeEditMode: null, // null / "add" / "link" / "direction" / "delete"：画布路网编辑模式
  routeLinkSource: null, // 连线模式已选中的第一个节点名
  routeNodeDrag: null, // 添加/定向拖拽：{ kind, start, current, node, moved }
  fleetMode: "LOCAL",  // route_follower 的模式：LOCAL/FLEET/SAFE
  fleetTaskId: "",     // 当前车队任务号（FLEET 模式）
  fleetAgentEnabled: null, // fleet_agent 受控开关：true/false，null=未知
  controlAuthority: "", // released=允许中控接管 / local=车端已抢占
  authorityMode: "",    // 车端上报的当前模式（便于按钮判断）
  openedMap: "",        // 服务端当前打开/显示的地图名（map_file list 返回）
};

const statusLog = document.getElementById("status-log");
const mapCanvas = document.getElementById("map-canvas");
const ctx = mapCanvas.getContext("2d");
// 渲染缩放：把地图 1 格放大为多个 canvas 像素，避免小地图被 CSS 拉伸后模糊。
// 目标是让 canvas 内部分辨率稳定在 ~960px 宽，地图/点云/机器人姿态都清晰。
const RENDER_TARGET_WIDTH = 960;

function renderScale() {
  if (!state.map) return 8;
  return Math.max(1, Math.floor(RENDER_TARGET_WIDTH / state.map.info.width));
}

// ---------------- 地图视图：滚轮缩放 / 拖动平移 ----------------
// 分工：worldToCanvas() 只负责"世界坐标 → 基准坐标"（基准尺度下的一组位图像素），
// 画布上再统一套一层视图变换 (scale, tx, ty) 把基准坐标映射到屏幕 CSS 像素。
// 这样地图、点云、路网、站点、机器人全都会一起缩放，而且文字/线条是矢量绘制，
// 放大后依然清晰 —— 若改成把位图放大再让浏览器插值，字就糊了。
const MAP_ZOOM_MIN = 1;
const MAP_ZOOM_MAX = 8;
const mapView = { zoom: 1, fit: 1, scale: 1, tx: 0, ty: 0 };
let mapRaster = null;        // 静态地图栅格（离屏画布），只在地图变化时重建
let mapRasterSource = null;  // 对应哪一份 state.map
let mapRasterScale = 0;      // 按哪个基准尺度画的

function mapBaseSize() {
  if (!state.map) return { w: 0, h: 0 };
  const s = renderScale();
  return { w: state.map.info.width * s, h: state.map.info.height * s };
}

function mapViewBox() {
  return {
    w: Math.max(1, mapCanvas.clientWidth),
    h: Math.max(1, mapCanvas.clientHeight),
  };
}

// 1 倍缩放 = 整张地图恰好装进取景框；keepZoom 时保留当前放大倍数只重算居中
function fitMapView(keepZoom) {
  if (!state.map) return;
  const box = mapViewBox();
  const { w, h } = mapBaseSize();
  if (!w || !h) return;
  if (box.w <= 1 || box.h <= 1) return; // 布局还没完成，等下次 drawMap 再算
  mapView.fit = Math.min(box.w / w, box.h / h);
  if (!keepZoom) mapView.zoom = MAP_ZOOM_MIN;
  mapView.scale = mapView.fit * mapView.zoom;
  mapView.tx = (box.w - w * mapView.scale) / 2;
  mapView.ty = (box.h - h * mapView.scale) / 2;
}

// 缩放到指定倍数；给了 anchorEvent 就"钉住"光标下的那个地图点不动
function setMapZoom(zoom, anchorEvent) {
  if (!state.map) return;
  const box = mapViewBox();
  const { w, h } = mapBaseSize();
  if (!w || !h) return;
  const next = Math.min(MAP_ZOOM_MAX, Math.max(MAP_ZOOM_MIN, zoom));
  const rect = mapCanvas.getBoundingClientRect();
  const px = anchorEvent ? anchorEvent.clientX - rect.left : box.w / 2;
  const py = anchorEvent ? anchorEvent.clientY - rect.top : box.h / 2;
  const baseX = (px - mapView.tx) / mapView.scale;
  const baseY = (py - mapView.ty) / mapView.scale;
  mapView.zoom = next;
  mapView.scale = mapView.fit * next;
  mapView.tx = px - baseX * mapView.scale;
  mapView.ty = py - baseY * mapView.scale;
  drawMap();
}

// 静态地图栅格：按基准尺度画一次到离屏画布，之后每帧只做一次 drawImage。
// （原实现每帧都要逐格写 s×s 个像素，10Hz 下是白白的开销。）
function ensureMapRaster() {
  if (!state.map) return null;
  const s = renderScale();
  if (mapRaster && mapRasterSource === state.map && mapRasterScale === s) {
    return mapRaster;
  }
  const { width, height } = state.map.info;
  const cw = width * s;
  const ch = height * s;
  const off = document.createElement("canvas");
  off.width = cw;
  off.height = ch;
  const octx = off.getContext("2d");
  const imageData = octx.createImageData(cw, ch);
  for (let i = 0; i < state.map.data.length; i += 1) {
    const value = state.map.data[i];
    // OccupancyGrid.data 是 row-major，data[0] 对应 map 左下角(y 最小)；
    // canvas 的 y 轴向下，与 worldToCanvas 保持一致，需按行上下翻转。
    const col = i % width;
    const row = Math.floor(i / width);
    const canvasRow = height - 1 - row;
    let gray;
    if (value < 0) {
      gray = 170;
    } else if (value === 100) {
      gray = 20;
    } else {
      gray = 240;
    }
    const baseX = col * s;
    const baseY = canvasRow * s;
    for (let dy = 0; dy < s; dy += 1) {
      const rowStart = (baseY + dy) * cw + baseX;
      for (let dx = 0; dx < s; dx += 1) {
        const offset = (rowStart + dx) * 4;
        imageData.data[offset] = gray;
        imageData.data[offset + 1] = gray;
        imageData.data[offset + 2] = gray;
        imageData.data[offset + 3] = 255;
      }
    }
  }
  octx.putImageData(imageData, 0, 0);
  mapRaster = off;
  mapRasterSource = state.map;
  mapRasterScale = s;
  return mapRaster;
}
const rosHostInput = document.getElementById("ros-host");
let cmdVelPublisher = null;
let manualTimer = null;
// 上一次手动发布是否真的给了速度：用于"从动到停"时补发一次零就闭嘴，
// 而不是每个定时周期都发零（见 publishManualVelocity 的说明）。
let manualWasMoving = false;

if (!rosHostInput.value.trim() || rosHostInput.value.trim() === "127.0.0.1") {
  rosHostInput.value = window.location.hostname || "127.0.0.1";
}

function formatRosError(error, host, port) {
  if (error instanceof Error) return error.message;
  if (error && typeof error === "object" && "target" in error) {
    return `WebSocket 连接失败：${host}:${port}，请确认 rosbridge 已启动且端口可访问`;
  }
  return String(error);
}

function log(message) {
  const line = document.createElement("div");
  line.textContent = `${new Date().toLocaleTimeString("zh-CN")} ${message}`;
  statusLog.appendChild(line);
  statusLog.scrollTop = statusLog.scrollHeight;
  while (statusLog.children.length > 200) {
    statusLog.removeChild(statusLog.firstChild);
  }
}

function setConnectionState(connected) {
  state.connected = connected;
  const badge = document.getElementById("connection-state");
  badge.textContent = connected ? "在线" : "离线";
  badge.className = `badge ${connected ? "online" : "offline"}`;
  updateAuthorityUi();
}

function callService(name, type, request) {
  return new Promise((resolve, reject) => {
    const service = new ROSLIB.Service({
      ros: state.ros,
      name,
      serviceType: type,
    });
    service.callService(request, (result) => {
      if (result) resolve(result);
      else reject(new Error(`${name} 无返回结果`));
    }, reject);
  });
}

function connect() {
  const host = document.getElementById("ros-host").value.trim();
  const port = document.getElementById("ros-port").value.trim();
  if (state.ros) state.ros.close();
  state.ros = new ROSLIB.Ros({ url: `ws://${host}:${port}` });
  state.ros.on("connection", () => {
    setConnectionState(true);
    log(`已连接 ${host}:${port}`);
    subscribeToTopics();
    refreshStations();
    refreshMarkers();
    refreshMaps();
    refreshRouteGraph();
    refreshCentralMaps(true);
  });
  state.ros.on("error", (error) => log(`ROS 错误：${formatRosError(error, host, port)}`));
  state.ros.on("close", () => {
    setConnectionState(false);
    disableManualControl();
  });
}

function subscribeToTopics() {
  // 地图优先订阅 delivery_server 转发的 /delivery/map：/map 只在 map_server
  // 激活时 latch 一次，页面刷新时 rosbridge 的共享订阅偶尔会错过，表现为
  // "地图渲染没有了"；/delivery/map 会周期重发，后连接的页面也能拿到。
  // 兼容未重启的旧版服务：3 秒内没收到地图则回退到 /map。
  let mapTopic = null;
  let mapFallbackTimer = null;
  const onMap = (message) => {
    if (mapFallbackTimer) {
      clearTimeout(mapFallbackTimer);
      mapFallbackTimer = null;
    }
    const prevInfo = state.map && state.map.info;
    // 只有"换了地图"（尺寸/分辨率/原点变了）才复位视图。SLAM 建图期间 /map 会
    // 持续更新，那时若每次都复位，用户的缩放会被一直打断。
    const geometryChanged = !prevInfo
      || prevInfo.width !== message.info.width
      || prevInfo.height !== message.info.height
      || prevInfo.resolution !== message.info.resolution
      || prevInfo.origin.position.x !== message.info.origin.position.x
      || prevInfo.origin.position.y !== message.info.origin.position.y;
    state.map = message;
    if (geometryChanged) fitMapView(false);
    drawMap();
  };
  const subscribeMap = (topicName) => {
    if (mapTopic) mapTopic.unsubscribe();
    mapTopic = new ROSLIB.Topic({
      ros: state.ros,
      name: topicName,
      messageType: "nav_msgs/msg/OccupancyGrid",
    });
    mapTopic.subscribe(onMap);
  };
  subscribeMap("/delivery/map");
  mapFallbackTimer = setTimeout(() => {
    mapFallbackTimer = null;
    if (!state.map) {
      log("/delivery/map 未收到地图，回退订阅 /map");
      subscribeMap("/map");
    }
  }, 3000);

  // 车队模式互锁：FLEET/SAFE 下禁用 Web 本地导航与手动遥控，
  // 避免操作员和中控同时写 /cmd_vel。
  const fleetStateTopic = new ROSLIB.Topic({
    ros: state.ros,
    name: "/route/fleet_state",
    messageType: "originbot_msgs/msg/FleetRobotState",
  });
  fleetStateTopic.subscribe((message) => {
    const previous = state.fleetMode;
    state.fleetMode = message.mode || "LOCAL";
    state.fleetTaskId = message.task_id || "";
    if (previous !== state.fleetMode) {
      applyFleetModeUi();
      log(
        state.fleetMode === "FLEET"
          ? "小车已进入车队模式：Web 本地导航/手动控制已锁定"
          : `小车已切换到 ${state.fleetMode} 模式`,
      );
    }
  });

  // 车队接入开关状态（delivery_server 周期发布，TRANSIENT_LOCAL）。
  const fleetAgentTopic = new ROSLIB.Topic({
    ros: state.ros,
    name: "/fleet/agent_enabled",
    messageType: "std_msgs/msg/Bool",
  });
  fleetAgentTopic.subscribe((message) => {
    state.fleetAgentEnabled = !!message.data;
    updateFleetAgentUi();
  });

  // 控制权状态（fleet_agent 以 TRANSIENT_LOCAL 发布，晚连也能收到最后一帧）。
  const controlStateTopic = new ROSLIB.Topic({
    ros: state.ros,
    name: "/fleet/control_state",
    messageType: "std_msgs/msg/String",
  });
  controlStateTopic.subscribe((message) => {
    try {
      const payload = JSON.parse(message.data || "{}");
      state.controlAuthority = payload.authority || "";
      state.authorityMode = payload.mode || "";
    } catch (error) {
      state.controlAuthority = "";
      state.authorityMode = "";
    }
    updateAuthorityUi();
  });

  const poseTopic = new ROSLIB.Topic({
    ros: state.ros,
    name: "/amcl_pose",
    messageType: "geometry_msgs/msg/PoseWithCovarianceStamped",
  });
  poseTopic.subscribe((message) => {
    state.robotPose = message;
    // AMCL 只在滤波更新时才发布 /amcl_pose 与 map→odom TF（受 update_min_d/a
    // 门限限制），两次更新之间 amcl_pose 是旧值。这里用 amcl_pose 与收到它
    // 时刻的 /odom 反解出 map→odom，之后配合最新 /odom 外推出实时位姿，
    // 效果与 RViz 走 TF 链一致，消除点云/机器人图标的显示滞后。
    if (state.odomPose) {
      const p = message.pose.pose;
      const yawA = yawFromQuaternion(p.orientation);
      const o = state.odomPose;
      const yawMo = yawA - o.yaw;
      const cosMo = Math.cos(yawMo);
      const sinMo = Math.sin(yawMo);
      state.mapToOdom = {
        x: p.position.x - (o.x * cosMo - o.y * sinMo),
        y: p.position.y - (o.x * sinMo + o.y * cosMo),
        yaw: yawMo,
      };
    }
    drawMap();
    updateLocalizationStatus();
  });

  // 轮式里程计：用于在 AMCL 两次更新之间外推实时位姿（仅显示用）
  const odomTopic = new ROSLIB.Topic({
    ros: state.ros,
    name: "/odom",
    messageType: "nav_msgs/msg/Odometry",
    throttle_rate: 40,
  });
  odomTopic.subscribe((message) => {
    const p = message.pose.pose;
    const st = message.header && message.header.stamp;
    const entry = {
      // ROS 时钟域时间戳：与 /scan 的 stamp 同源，用于点云-位姿时间对齐
      t: st ? st.sec + (st.nanosec || 0) * 1e-9 : null,
      x: p.position.x,
      y: p.position.y,
      yaw: yawFromQuaternion(p.orientation),
    };
    state.odomPose = entry;
    state.odomPoseBuf.push(entry);
    if (state.odomPoseBuf.length > 40) state.odomPoseBuf.shift();
  });

  // 激光雷达点云：订阅 /scan，把 360° 测量点变换到地图坐标系后叠加。
  // 不设 throttle_rate，直接以雷达原生频率(~10Hz)重绘，保证实时性。
  const scanTopic = new ROSLIB.Topic({
    ros: state.ros,
    name: "/scan",
    messageType: "sensor_msgs/msg/LaserScan",
    throttle_rate: 0,
  });
  scanTopic.subscribe(handleScanMessage);

  const statusTopic = new ROSLIB.Topic({
    ros: state.ros,
    name: "/delivery/status",
    messageType: "std_msgs/msg/String",
  });
  statusTopic.subscribe((message) => {
    log(message.data);
    updateNavigationTargetFromStatus(message.data);
    updateLocalizationStatus();
    if (message.data.includes("已自动登记")) {
      refreshMarkers();
    }
  });

  cmdVelPublisher = new ROSLIB.Topic({
    ros: state.ros,
    name: "/cmd_vel",
    messageType: "geometry_msgs/msg/Twist",
  });

  const cameraTopic = new ROSLIB.Topic({
    ros: state.ros,
    name: "/aruco/compressed",
    messageType: "sensor_msgs/msg/CompressedImage",
    compression: "none",
    // 100ms 时 rosbridge 序列化 JPEG 的 CPU 占用接近一整个核，会挤压
    // Nav2 控制循环导致小车走走停停；500ms(约2帧/秒)足够看画面
    throttle_rate: 500,
  });
  cameraTopic.subscribe(handleCameraImage);

  const arucoStatusTopic = new ROSLIB.Topic({
    ros: state.ros,
    name: "/aruco/status",
    messageType: "std_msgs/msg/String",
  });
  arucoStatusTopic.subscribe(handleArucoStatus);

  const imuTopic = new ROSLIB.Topic({
    ros: state.ros,
    name: "/imu",
    messageType: "sensor_msgs/msg/Imu",
    // IMU 原生频率高，页面只做状态展示，限到 10Hz 降低 rosbridge 负担
    throttle_rate: 100,
  });
  imuTopic.subscribe(handleImuData);

  const batteryTopic = new ROSLIB.Topic({
    ros: state.ros,
    name: "/originbot_status",
    messageType: "originbot_msgs/msg/OriginbotStatus",
  });
  batteryTopic.subscribe(handleBatteryStatus);
}

// 激光雷达相对 base_link 的固定安装偏移，以 ldlidar/launch/stl06n.launch.py 发布的
// base_link->laser_link TF 为准: x=0.05 y=0 z=0.15, no rotation（z 对 2D 投影无影响）。
const LASER_TO_BASE_X = 0.05;
const LASER_TO_BASE_Y = 0.0;

// 从 amcl_pose(或四元数)提取绕 Z 轴的 yaw(弧度)
function yawFromQuaternion(q) {
  if (!q) return 0;
  return Math.atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z),
  );
}

// 用 map→odom 叠加指定的 odom 系位姿（默认传最新值；点云对齐时传历史值）
function composeMapPose(o) {
  if (!state.mapToOdom || !o) return null;
  const m = state.mapToOdom;
  const cosM = Math.cos(m.yaw);
  const sinM = Math.sin(m.yaw);
  return {
    x: m.x + (o.x * cosM - o.y * sinM),
    y: m.y + (o.x * sinM + o.y * cosM),
    yaw: m.yaw + o.yaw,
  };
}

// 从 /odom 缓冲里取与 t（ROS 秒）最接近的位姿；超过 0.3 秒视为不可信
function odomPoseAt(t) {
  const buf = state.odomPoseBuf;
  if (!t || !buf || !buf.length) return null;
  let best = null;
  let bestDt = Infinity;
  for (const entry of buf) {
    if (entry.t == null) continue;
    const dt = Math.abs(entry.t - t);
    if (dt < bestDt) {
      bestDt = dt;
      best = entry;
    }
  }
  return bestDt <= 0.3 ? best : null;
}

// 机器人基座在地图系的实时位姿：map→odom ∘ odom→base 外推；
// 没有 /odom 数据时退回最后一次 amcl_pose。无定位返回 null。
function getRobotMapPose() {
  if (state.mapToOdom && state.odomPose) {
    const m = state.mapToOdom;
    const o = state.odomPose;
    const cosM = Math.cos(m.yaw);
    const sinM = Math.sin(m.yaw);
    return {
      x: m.x + (o.x * cosM - o.y * sinM),
      y: m.y + (o.x * sinM + o.y * cosM),
      yaw: m.yaw + o.yaw,
    };
  }
  if (state.robotPose) {
    const p = state.robotPose.pose.pose;
    return {
      x: p.position.x,
      y: p.position.y,
      yaw: yawFromQuaternion(p.orientation),
    };
  }
  return null;
}

// 把 LaserScan 的每个有效测量点变换到地图(map)坐标系，写入 state.scanCloud。
// 变换 = 机器人 map 位姿(map→odom ∘ odom，AMCL 修正) ∘ laser→base 偏移。
// 该方法保持与雷达帧率一致(~10Hz)，仅在收到新帧时重算，避免额外开销。
function handleScanMessage(message) {
  if (!state.showScan) {
    state.scanCloud = [];
    return;
  }
  state.scan = message;
  state.scanStamp = Date.now();
  const angleMin = message.angle_min || 0;
  const angleInc = message.angle_increment || 0;
  const ranges = message.ranges || [];
  // 点云变换位姿与扫描时间戳对齐：从 /odom 缓冲取与 scan.stamp 最近的
  // 里程计位姿，再叠加最新 map→odom（AMCL 修正慢变，取最新等价于 TF 查询）。
  // 此前用"现在"的位姿变换"过去"的激光，车速 0.5m/s、链路延迟 0.2s 时
  // 点云与地图错位可达 10cm，表现为"地图和点云对不上"。
  const scanStampHeader = message.header && message.header.stamp;
  const scanSec = scanStampHeader
    ? scanStampHeader.sec + (scanStampHeader.nanosec || 0) * 1e-9
    : null;
  const alignedPose = composeMapPose(odomPoseAt(scanSec));
  const robotPose = alignedPose || getRobotMapPose();
  if (!robotPose) {
    state.scanCloud = [];
    return;
  }
  const robotX = robotPose.x;
  const robotY = robotPose.y;
  const robotYaw = robotPose.yaw;

  const cosY = Math.cos(robotYaw);
  const sinY = Math.sin(robotYaw);
  const points = [];
  const N = ranges.length;
  for (let i = 0; i < N; i += 1) {
    const r = ranges[i];
    // 过滤无效值(inf / NaN / 超量程)
    if (!(r > 0.05) || !(r < 30.0)) continue;
    const a = angleMin + i * angleInc;
    // laser 系下：x_laser 向前, y_laser 向左；标准极坐标 x=r*cos, y=r*sin
    let lx = r * Math.cos(a);
    let ly = r * Math.sin(a);
    // laser → base：固定平移
    const bx = lx + LASER_TO_BASE_X;
    const by = ly + LASER_TO_BASE_Y;
    // base → map：旋转(绕Z)+平移
    const wx = robotX + (bx * cosY - by * sinY);
    const wy = robotY + (bx * sinY + by * cosY);
    points.push([wx, wy]);
  }
  state.scanCloud = points;
  drawMap(); // 每帧重绘地图与点云
}

// 3S 锂电实测电压-电量分段（区间内线性插值）：
// 9.84-10.12V → 10-20%，10.12-10.65V → 20-40%，10.65-12V → 40-100%；
// 9.0V 以下视为 0%（约 3.0V/格，接近放空），12V 以上视为 100%。
const BATTERY_SEGMENTS = [
  [9.0, 9.84, 0, 10],
  [9.84, 10.12, 10, 20],
  [10.12, 10.65, 20, 40],
  [10.65, 12.0, 40, 100],
];

function batteryPercent(voltage) {
  if (voltage >= 12.0) return 100;
  for (const [v0, v1, p0, p1] of BATTERY_SEGMENTS) {
    if (voltage <= v1) {
      const percent = p0 + ((voltage - v0) / (v1 - v0)) * (p1 - p0);
      return Math.max(0, Math.min(100, percent));
    }
  }
  return 0;
}

function handleBatteryStatus(message) {
  const element = document.getElementById("battery-voltage");
  if (!element) return;
  const voltage = Number(message.battery_voltage) || 0;
  const percent = voltage > 0 ? batteryPercent(voltage) : 0;
  element.textContent = `${voltage.toFixed(2)} V（${percent.toFixed(0)}%）`;
  element.className = voltage > 0 && voltage < 9.84 ? "battery-low" : "";
}

function uint8ArrayToBase64(bytes) {
  let binary = "";
  const chunkSize = 0x8000;
  for (let i = 0; i < bytes.length; i += chunkSize) {
    const chunk = bytes.subarray(i, i + chunkSize);
    binary += String.fromCharCode.apply(null, chunk);
  }
  return btoa(binary);
}

function handleCameraImage(message) {
  const image = document.getElementById("camera-image");
  const placeholder = document.getElementById("camera-placeholder");
  if (placeholder) placeholder.classList.add("hidden");
  state.lastCameraImageTime = Date.now();
  if (typeof message.data === "string") {
    image.src = `data:image/jpeg;base64,${message.data}`;
  } else {
    image.src = `data:image/jpeg;base64,${uint8ArrayToBase64(message.data)}`;
  }
}

function handleArucoStatus(message) {
  const badge = document.getElementById("aruco-detection-state");
  const detail = document.getElementById("aruco-detection-detail");
  const ids = message.data || "";
  if (!ids || ids === "none") {
    badge.textContent = "未识别";
    badge.className = "badge offline";
    detail.textContent = "等待 ArUco 检测";
    state.lastArucoIds = "";
    updateLocalizationStatus();
    return;
  }
  badge.textContent = "已识别";
  badge.className = "badge online";
  detail.textContent = `已识别，id：${ids}`;
  state.lastArucoStatusTime = Date.now();
  if (ids !== state.lastArucoIds) {
    state.lastArucoIds = ids;
    showArucoToast(`已识别，id：${ids}`);
    log(`已识别 ArUco，id：${ids}`);
  }
  updateLocalizationStatus();
}

function showArucoToast(text) {
  const toast = document.getElementById("aruco-toast");
  if (!toast) return;
  toast.textContent = text;
  toast.classList.remove("hidden");
  clearTimeout(showArucoToast.timer);
  showArucoToast.timer = setTimeout(() => {
    toast.classList.add("hidden");
  }, 3000);
}

function updateCameraStatus() {
  const placeholder = document.getElementById("camera-placeholder");
  if (!placeholder) return;
  const hasFrame = Date.now() - state.lastCameraImageTime < 3000;
  placeholder.classList.toggle("hidden", state.connected && hasFrame);
}

function quaternionToEulerDegrees(q) {
  const sinrCosp = 2.0 * (q.w * q.x + q.y * q.z);
  const cosrCosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  const roll = Math.atan2(sinrCosp, cosrCosp);

  const sinp = 2.0 * (q.w * q.y - q.z * q.x);
  const pitch = Math.abs(sinp) >= 1.0
    ? Math.sign(sinp) * Math.PI / 2.0
    : Math.asin(sinp);

  const sinyCosp = 2.0 * (q.w * q.z + q.x * q.y);
  const cosyCosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const yaw = Math.atan2(sinyCosp, cosyCosp);

  return {
    roll: (roll * 180.0 / Math.PI).toFixed(1),
    pitch: (pitch * 180.0 / Math.PI).toFixed(1),
    yaw: (yaw * 180.0 / Math.PI).toFixed(1),
  };
}

function handleImuData(message) {
  state.imuData = message;
  const q = message.orientation;
  const euler = quaternionToEulerDegrees(q);
  document.getElementById("imu-quaternion").textContent =
    `${q.x.toFixed(3)}, ${q.y.toFixed(3)}, ${q.z.toFixed(3)}, ${q.w.toFixed(3)}`;
  document.getElementById("imu-euler").textContent =
    `${euler.roll}°, ${euler.pitch}°, ${euler.yaw}°`;

  const angular = message.angular_velocity;
  document.getElementById("imu-angular").textContent =
    `${angular.x.toFixed(3)}, ${angular.y.toFixed(3)}, ${angular.z.toFixed(3)} rad/s`;

  const linear = message.linear_acceleration;
  document.getElementById("imu-linear").textContent =
    `${linear.x.toFixed(3)}, ${linear.y.toFixed(3)}, ${linear.z.toFixed(3)} m/s²`;
}

function yawDegreesFromOdometry(odom) {
  const q = odom.pose.pose.orientation;
  const yaw = Math.atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z),
  );
  return ((yaw * 180.0) / Math.PI).toFixed(1);
}

function nearestStation() {
  if (!state.robotPose || !state.stations.length) return null;
  const position = state.robotPose.pose.pose.position;
  let nearest = null;
  let nearestDistance = Infinity;
  for (const station of state.stations) {
    const distance = Math.hypot(
      station.x - position.x,
      station.y - position.y,
    );
    if (distance < nearestDistance) {
      nearest = station;
      nearestDistance = distance;
    }
  }
  return { station: nearest, distance: nearestDistance };
}

// 站点名是唯一键（路网节点也按名称绑定站点），自动命名沿用现有编号习惯：
// 已有编号类站点（或还没有任何站点）时取最小可用整数，否则退回「站点N」。
function nextStationName() {
  const used = new Set(state.stations.map((station) => station.name));
  const numeric = used.size === 0 || [...used].some((name) => /^\d+$/.test(name));
  const make = (n) => (numeric ? String(n) : `站点${n}`);
  let n = 1;
  while (used.has(make(n))) n += 1;
  return make(n);
}

function updateLocalizationStatus() {
  const stateElement = document.getElementById("localization-state");
  const confidenceElement = document.getElementById("localization-confidence");
  const positionElement = document.getElementById("current-position");
  const stationElement = document.getElementById("current-station");
  const targetElement = document.getElementById("navigation-target");

  if (!state.robotPose) {
    stateElement.textContent = "等待定位数据";
    stateElement.className = "badge offline";
    confidenceElement.textContent = "--";
    positionElement.textContent = "--";
    stationElement.textContent = "--";
    targetElement.textContent = state.navigationTarget || "--";
    return;
  }

  const covariance = state.robotPose.pose.covariance || [];
  const positionVariance = Math.max(covariance[0] || 1, covariance[7] || 1);
  const yawVariance = covariance[35] || 1;
  const positionStd = Math.sqrt(positionVariance);
  const yawStdDeg = Math.sqrt(yawVariance) * 180.0 / Math.PI;
  const hasRecentAruco = Date.now() - state.lastArucoStatusTime < 2000;

  let stateText;
  let stateClass;
  if (hasRecentAruco) {
    stateText = "已定位（ArUco）";
    stateClass = "badge online";
  } else if (positionStd < 0.3) {
    stateText = "已定位（EKF）";
    stateClass = "badge online";
  } else if (positionStd < 0.8) {
    stateText = "定位中";
    stateClass = "badge online";
  } else {
    stateText = "定位置信度低";
    stateClass = "badge offline";
  }
  stateElement.textContent = stateText;
  stateElement.className = stateClass;

  if (positionStd < 0.12 && yawStdDeg < 8.0) {
    confidenceElement.textContent = "高";
  } else if (positionStd < 0.35 && yawStdDeg < 20.0) {
    confidenceElement.textContent = "中";
  } else {
    confidenceElement.textContent = "低";
  }

  const position = state.robotPose.pose.pose.position;
  positionElement.textContent = `x ${position.x.toFixed(2)}，y ${position.y.toFixed(2)}，航向 ${yawDegreesFromOdometry(state.robotPose)}°`;

  const nearest = nearestStation();
  if (nearest) {
    stationElement.textContent = `${nearest.station.name}（${nearest.distance.toFixed(2)} m）`;
  } else {
    stationElement.textContent = "未建立站点";
  }
  targetElement.textContent = state.navigationTarget || "--";
}

function updateNavigationTargetFromStatus(message) {
  const finished = message.includes("导航完成");
  const aborted =
    message.includes("导航已取消") ||
    message.includes("导航失败") ||
    message.includes("导航目标被拒绝");
  if (finished || aborted) {
    state.navigationTarget = null;
  } else if (message.includes("已开始前往 ")) {
    state.navigationTarget = message.replace("已开始前往 ", "");
  }
  updateLocalizationStatus();

  // 循环测试靠这里推进：到达一段就发下一段；本段失败/被取消则中止整个测试
  if (state.loopTest) {
    if (finished) {
      advanceLoopTest();
    } else if (aborted) {
      stopLoopTest(message.includes("导航失败")
        ? "■ 循环测试中止：本段导航失败"
        : "■ 循环测试中止：本段导航被取消");
    }
  }
}

function updateFleetAgentUi() {
  const badge = document.getElementById("fleet-agent-state");
  if (!badge) return;
  if (state.fleetAgentEnabled === null) {
    badge.textContent = "未知";
    badge.className = "badge offline";
  } else if (state.fleetAgentEnabled) {
    badge.textContent = "已启用";
    badge.className = "badge online";
  } else {
    badge.textContent = "已停止";
    badge.className = "badge offline";
  }
}

async function controlSystem(subsystem, enable) {
  let requestSubsystem = subsystem;
  if (subsystem === "mapping" && enable) {
    const mappingEngine = document.getElementById("mapping-algorithm").value;
    requestSubsystem = `mapping:${mappingEngine}`;
  }
  await callService(
    "/delivery/control_system",
    "originbot_msgs/srv/ControlSystem",
    { subsystem: requestSubsystem, enable },
  );
}

function publishCmdVel(linearX, angularZ) {
  if (!state.connected || !cmdVelPublisher) return;
  cmdVelPublisher.publish({
    linear: { x: linearX, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: angularZ },
  });
}

function stopManualTimer() {
  if (manualTimer) {
    clearInterval(manualTimer);
    manualTimer = null;
  }
}

function updateManualState() {
  const manualState = document.getElementById("manual-state");
  const button = document.getElementById("manual-mode");
  manualState.textContent = state.manualMode ? "手动模式已开启" : "手动模式已关闭";
  manualState.className = `manual-state${state.manualMode ? " active" : ""}`;
  button.textContent = state.manualMode ? "退出手动模式" : "进入手动模式";
}

// ---------- 控制权：车端抢占 / 释放 ----------
// 车端抢占后 agent 会锁存 LOCAL 并拒绝中控 takeover/set_mode，
// 只有本页“释放控制权”才会切回 FLEET 交回调度。
function updateAuthorityUi() {
  const badge = document.getElementById("authority-state");
  const detail = document.getElementById("authority-detail");
  const grab = document.getElementById("grab-control");
  const release = document.getElementById("release-control");
  if (!badge || !detail || !grab || !release) return;

  if (!state.connected) {
    badge.textContent = "离线";
    badge.className = "badge offline";
    detail.textContent = "连接 ROS 服务后可抢占/释放控制权";
    grab.disabled = true;
    release.disabled = true;
    return;
  }

  const authority = state.controlAuthority;
  if (authority === "local") {
    badge.textContent = "车端本地控制";
    badge.className = "badge offline";
    detail.textContent = "已抢占控制权，中控无法接管或派单";
    grab.disabled = true;
    release.disabled = false;
  } else if (authority === "released") {
    badge.textContent = "已释放";
    badge.className = "badge online";
    detail.textContent = "中控可接管/派单；需要本地控制时请先抢占";
    grab.disabled = false;
    release.disabled = true;
  } else {
    badge.textContent = "未上报";
    badge.className = "badge offline";
    detail.textContent = "fleet_agent 未运行或尚未上报控制权状态";
    grab.disabled = false;
    release.disabled = true;
  }
}

async function grabControl() {
  if (!state.connected) {
    log("请先连接 ROS 服务");
    return;
  }
  if (!window.confirm(
    "抢占控制权会立即取消中控任务并停车，切换到本地控制。\n"
    + "在车端点“释放控制权”之前，中控无法接管或派单。确认抢占？",
  )) {
    return;
  }
  try {
    const result = await callService(
      "/fleet/grab_control",
      "std_srvs/srv/Trigger",
      {},
    );
    log(result.message);
    if (!result.success) return;
    state.controlAuthority = "local";
    updateAuthorityUi();
  } catch (error) {
    log(`抢占控制权失败：${error}（fleet_agent 是否已启动？）`);
  }
}

async function releaseControl() {
  if (!state.connected) {
    log("请先连接 ROS 服务");
    return;
  }
  if (!window.confirm(
    "释放控制权后车辆会切回 FLEET，交回中控调度/派单。确认释放？",
  )) {
    return;
  }
  try {
    const result = await callService(
      "/fleet/release_control",
      "std_srvs/srv/Trigger",
      {},
    );
    log(result.message);
    if (!result.success) return;
    state.controlAuthority = "released";
    updateAuthorityUi();
  } catch (error) {
    log(`释放控制权失败：${error}（fleet_agent 是否已启动？）`);
  }
}

function applyFleetModeUi() {
  const locked = state.fleetMode !== "LOCAL";
  const navigateButton = document.getElementById("navigate");
  const manualButton = document.getElementById("manual-mode");
  if (navigateButton) {
    navigateButton.disabled = locked;
    navigateButton.title = locked ? "车队模式下由中控派单" : "";
  }
  if (manualButton) {
    manualButton.disabled = locked;
    manualButton.title = locked ? "车队模式下禁止手动遥控" : "";
  }
  if (locked && state.manualMode) {
    disableManualControl();
  }
}

function disableManualControl() {
  state.manualMode = false;
  state.pressedKeys.clear();
  resetJoystick();
  stopManualTimer();
  manualWasMoving = false;
  publishCmdVel(0, 0);
  updateManualState();
}

async function enableManualControl() {
  if (!state.connected) {
    log("请先连接 ROS 服务");
    return;
  }
  if (state.fleetMode !== "LOCAL") {
    log(`小车处于 ${state.fleetMode} 模式，禁止手动遥控；请先在中控人工接管`);
    return;
  }
  state.manualMode = true;
  updateManualState();
  try {
    await callService(
      "/delivery/cancel_navigation",
      "originbot_msgs/srv/CancelNavigation",
      {},
    );
  } catch (error) {
    log(`导航取消请求未执行：${error}`);
  }
  stopManualTimer();
  manualWasMoving = false;
  manualTimer = setInterval(publishManualVelocity, 50);
  log(
    state.controlMode === "joystick"
      ? "已进入手动模式，请拖动遥杆圆盘控制"
      : "已进入手动模式，请使用 W/A/S/D 或方向键控制",
  );
}

function publishManualVelocity() {
  const linear = Number(document.getElementById("manual-linear").value || 0);
  const angular = Number(document.getElementById("manual-angular").value || 0);
  const keys = state.pressedKeys;
  let linearX = 0;
  let angularZ = 0;

  if (state.controlMode === "joystick" && state.joystick.active) {
    // 遥杆：y 向下为屏幕正方向，上推(y<0)前进；x 右推为右转，
    // ROS 角速度 z 逆时针为正（左转），所以取负号。
    linearX = -state.joystick.y * linear;
    angularZ = -state.joystick.x * angular;
  } else if (state.controlMode === "keyboard") {
    if (keys.has("w") || keys.has("arrowup")) linearX = linear;
    if (keys.has("s") || keys.has("arrowdown")) linearX = -linear;
    if (keys.has("a") || keys.has("arrowleft")) angularZ = angular;
    if (keys.has("d") || keys.has("arrowright")) angularZ = -angular;
  }

  if (linearX === 0 && angularZ === 0) {
    // 没有输入时不要周期发零。手动模式是 50ms 定时发布，一旦用户在导航期间
    // 忘了退出手动模式，这条 20Hz 的零速流就会和 route_follower 的 20Hz 指令
    // 在 /cmd_vel 上互相覆盖——底盘按到达顺序执行，实际收到的是"走 25ms /
    // 停 25ms"的方波，表现为小车一卡一卡地抽搐。只在"上一拍还在动"时补发
    // 一次零把车停住，之后保持静默。
    if (manualWasMoving) {
      manualWasMoving = false;
      publishCmdVel(0, 0);
    }
    return;
  }

  manualWasMoving = true;
  publishCmdVel(linearX, angularZ);
}

async function setManualMode(enabled) {
  if (enabled) {
    await enableManualControl();
  } else {
    disableManualControl();
  }
}

// ---------- 虚拟遥杆控制 ----------
// 复用手动模式的速度上限（线速度/角速度输入框）与 50ms 定时发布，
// 遥杆只负责给出归一化方向量，实际 cmd_vel 仍由 publishManualVelocity 统一发出。

const JOYSTICK_DEAD_ZONE = 0.08; // 中心死区：避免松手附近微动导致小车缓慢漂移
let joystickPointerId = null;

function joystickElements() {
  return {
    pad: document.getElementById("joystick-pad"),
    knob: document.getElementById("joystick-knob"),
  };
}

function setJoystickKnobPosition(offsetX, offsetY) {
  const { pad, knob } = joystickElements();
  if (!pad || !knob) return;
  const maxRadius = Math.max(1, pad.clientWidth / 2 - knob.offsetWidth / 2);
  const distance = Math.hypot(offsetX, offsetY);
  const factor = distance > maxRadius ? maxRadius / distance : 1;
  knob.style.transform =
    `translate(${offsetX * factor}px, ${offsetY * factor}px)`;
}

function resetJoystick() {
  const { knob } = joystickElements();
  state.joystick.active = false;
  state.joystick.x = 0;
  state.joystick.y = 0;
  joystickPointerId = null;
  if (knob) knob.style.transform = "translate(0px, 0px)";
  const pad = document.getElementById("joystick-pad");
  if (pad) pad.classList.remove("active");
}

function updateJoystickFromEvent(event) {
  const { pad, knob } = joystickElements();
  if (!pad || !knob) return;
  const rect = pad.getBoundingClientRect();
  const centerX = rect.left + rect.width / 2;
  const centerY = rect.top + rect.height / 2;
  const maxRadius = Math.max(1, pad.clientWidth / 2 - knob.offsetWidth / 2);
  let offsetX = event.clientX - centerX;
  let offsetY = event.clientY - centerY;
  // 限制摇杆偏移不出圆盘
  const distance = Math.hypot(offsetX, offsetY);
  if (distance > maxRadius) {
    offsetX = (offsetX / distance) * maxRadius;
    offsetY = (offsetY / distance) * maxRadius;
  }
  setJoystickKnobPosition(offsetX, offsetY);

  let nx = offsetX / maxRadius;
  let ny = offsetY / maxRadius;
  if (Math.hypot(nx, ny) < JOYSTICK_DEAD_ZONE) {
    nx = 0;
    ny = 0;
  }
  state.joystick.x = nx;
  state.joystick.y = ny;
  state.joystick.active = true;
  publishManualVelocity();
}

function handleJoystickStart(event) {
  if (state.controlMode !== "joystick") return;
  event.preventDefault();
  if (!state.manualMode) {
    // 直接推动遥杆即视为想开车：自动进入手动模式（会取消进行中的导航）
    setManualMode(true);
  }
  const { pad } = joystickElements();
  joystickPointerId = event.pointerId;
  try {
    pad.setPointerCapture(event.pointerId);
  } catch (error) {
    // 部分浏览器对已释放的指针会抛错，忽略即可
  }
  pad.classList.add("active");
  updateJoystickFromEvent(event);
}

function handleJoystickMove(event) {
  if (joystickPointerId === null || event.pointerId !== joystickPointerId) return;
  event.preventDefault();
  updateJoystickFromEvent(event);
}

function handleJoystickEnd(event) {
  if (joystickPointerId === null || event.pointerId !== joystickPointerId) return;
  event.preventDefault();
  resetJoystick();
  if (state.manualMode) publishCmdVel(0, 0); // 松手即停
}

function setControlMode(mode) {
  if (state.controlMode === mode) return;
  if (state.manualMode) publishCmdVel(0, 0); // 切换输入方式前先停车
  state.controlMode = mode;
  resetJoystick();
  const keyboardButton = document.getElementById("control-mode-keyboard");
  const joystickButton = document.getElementById("control-mode-joystick");
  keyboardButton.classList.toggle("active", mode === "keyboard");
  joystickButton.classList.toggle("active", mode === "joystick");
  document.getElementById("joystick-pad").classList.toggle("hidden", mode !== "joystick");
  document.getElementById("joystick-hint").classList.toggle("hidden", mode !== "joystick");
  document.getElementById("keyboard-hint").classList.toggle("hidden", mode === "joystick");
}

// 导航面板的站点下拉框。
//
// 为什么不用原生 <select>：它的下拉弹层由浏览器/OS 自己绘制，CSS 控制不了
// "弹层里最多显示几项"（唯一近似手段是动态改 size，但那会把控件变成常驻的
// 列表框、并把它下面的面板整体顶开）。这里改用自定义浮动弹层：高度可限制
// （超过 10 项就滚动），也不挤动版面。
const stationDropdown = (() => {
  const root = document.getElementById("station-select");
  const toggle = root.querySelector(".dropdown-toggle");
  const label = root.querySelector(".dropdown-label");
  const menu = root.querySelector(".dropdown-menu");
  let value = "";
  let highlight = -1;

  const items = () => [...menu.querySelectorAll("li[data-value]")];

  function paint() {
    items().forEach((item, index) => {
      item.classList.toggle("selected", item.dataset.value === value);
      item.classList.toggle("highlight", index === highlight);
    });
  }

  function close() {
    menu.hidden = true;
    highlight = -1;
    toggle.setAttribute("aria-expanded", "false");
  }

  function open() {
    if (!items().length) return;
    menu.hidden = false;
    toggle.setAttribute("aria-expanded", "true");
    highlight = items().findIndex((item) => item.dataset.value === value);
    paint();
    if (items()[highlight]) items()[highlight].scrollIntoView({ block: "nearest" });
  }

  function choose(name) {
    value = name;
    label.textContent = name;
    paint();
    close();
  }

  function move(delta) {
    const list = items();
    if (!list.length) return;
    const base = highlight < 0 ? (delta > 0 ? -1 : 0) : highlight;
    highlight = (base + delta + list.length) % list.length;
    paint();
    list[highlight].scrollIntoView({ block: "nearest" });
  }

  root.addEventListener("click", (event) => {
    const item = event.target.closest("li[data-value]");
    if (item) {
      choose(item.dataset.value);
      return;
    }
    if (event.target.closest(".dropdown-toggle")) {
      if (menu.hidden) open();
      else close();
    }
  });

  // 点空白处关闭。挂在 document 上，否则弹层打开后没有"取消"的出口
  document.addEventListener("click", (event) => {
    if (!root.contains(event.target)) close();
  });

  root.addEventListener("keydown", (event) => {
    // 下面一律 preventDefault，避免 <button> 的原生 click 再触发一次开合
    if (event.key === "ArrowDown" || event.key === "ArrowUp") {
      event.preventDefault();
      if (menu.hidden) open();
      else move(event.key === "ArrowDown" ? 1 : -1);
    } else if (event.key === "Enter" || event.key === " ") {
      event.preventDefault();
      if (menu.hidden) open();
      else if (highlight >= 0) choose(items()[highlight].dataset.value);
    } else if (event.key === "Escape" && !menu.hidden) {
      event.preventDefault();
      close();
    }
  });

  return {
    /** 重新灌入选项；原先选中的还在就保留，不在则退回第一项。 */
    setOptions(names) {
      menu.textContent = "";
      for (const name of names) {
        const item = document.createElement("li");
        item.dataset.value = name;
        item.setAttribute("role", "option");
        item.textContent = name;
        menu.appendChild(item);
      }
      if (!names.includes(value)) value = names.length ? names[0] : "";
      label.textContent = value || "--";
      paint();
      if (!names.length) close();
    },
    getValue() {
      return value;
    },
  };
})();

async function refreshStations() {
  const result = await callService(
    "/delivery/station",
    "originbot_msgs/srv/StationEntry",
    { command: "list", name: "", x: 0, y: 0, yaw: 0 },
  );
  // 先整表取出再排序。站点名多为纯数字，直接按字符串排会得到 1、10、3 这种
  // 反直觉的顺序，所以用自然序（连续数字段按数值比较）。表格与导航下拉框
  // 共用这一个顺序，避免同一个面板里出现两种排列。
  const stations = [];
  for (let i = 0; i < result.names.length; i += 1) {
    stations.push({
      name: result.names[i],
      x: result.x[i],
      y: result.y[i],
      yaw: result.yaw[i],
    });
  }
  stations.sort((a, b) => a.name.localeCompare(b.name, undefined, { numeric: true }));
  state.stations = stations;

  stationDropdown.setOptions(stations.map((station) => station.name));

  const tbody = document.getElementById("station-list");
  tbody.textContent = "";
  for (const station of stations) {
    // 用 DOM API 而不是拼 innerHTML：站点名是用户输入的，含引号时
    // 拼进 data-* 属性会把按钮的属性截断
    const row = document.createElement("tr");
    for (const text of [
      station.name,
      station.x.toFixed(2),
      station.y.toFixed(2),
      station.yaw.toFixed(2),
    ]) {
      const cell = document.createElement("td");
      cell.textContent = text;
      row.appendChild(cell);
    }
    const actions = document.createElement("td");
    const editButton = document.createElement("button");
    editButton.textContent = "编辑";
    editButton.dataset.editStation = station.name;
    const deleteButton = document.createElement("button");
    deleteButton.textContent = "删除";
    deleteButton.dataset.station = station.name;
    actions.append(editButton, deleteButton);
    row.appendChild(actions);
    tbody.appendChild(row);
  }
  drawMap();
  updateLocalizationStatus();
}

// ---------------- 站点编辑 ----------------

// 把某个站点的当前值填进表单并进入编辑态；改完点「保存修改」。
function editStation(name) {
  const station = state.stations.find((item) => item.name === name);
  if (!station) return;
  const form = document.getElementById("station-form");
  form.querySelector('input[name="name"]').value = station.name;
  form.elements.x.value = station.x.toFixed(3);
  form.elements.y.value = station.y.toFixed(3);
  form.elements.yaw.value = station.yaw.toFixed(3);
  state.editingStation = name;
  updateStationFormMode();
  form.querySelector('input[name="name"]').focus();
}

// 表单在"新增"和"编辑"两种模式间切换：按钮文案、取消按钮、提示行
function updateStationFormMode() {
  const editing = state.editingStation !== null;
  document.getElementById("station-submit").textContent = editing ? "保存修改" : "添加";
  document.getElementById("station-cancel-edit").classList.toggle("hidden", !editing);
  const hint = document.getElementById("station-edit-hint");
  hint.classList.toggle("hidden", !editing);
  if (editing) {
    hint.textContent = `正在编辑站点「${state.editingStation}」——改名称会同步更新路网里对它的引用`;
  }
}

function cancelStationEdit() {
  state.editingStation = null;
  document.getElementById("station-form").reset();
  updateStationFormMode();
}

// 保存一次站点编辑。名称变了就当成"改名"，否则只是更新坐标。
// 返回是否成功（失败时保留编辑态，方便用户改完再试）。
async function saveStationEdit(oldName, newName, x, y, yaw) {
  const renamed = newName !== oldName;
  if (renamed && state.stations.some((station) => station.name === newName)) {
    log(`保存失败：已存在名为「${newName}」的站点，请换一个名称，或先删掉重名的那个。`);
    return false;
  }
  // 先按新名写入、再删旧名。顺序反过来的话，中间失败会把站点弄丢；
  // 这个顺序最坏只在失败时留下一个可见、可手动删除的重复站点。
  const saved = await callService(
    "/delivery/station",
    "originbot_msgs/srv/StationEntry",
    { command: "add", name: newName, x, y, yaw },
  );
  if (!saved.success) {
    log(`保存失败：${saved.message}`);
    return false;
  }

  if (renamed) {
    const removed = await callService(
      "/delivery/station",
      "originbot_msgs/srv/StationEntry",
      { command: "delete", name: oldName, x: 0, y: 0, yaw: 0 },
    );
    if (!removed.success) {
      log(`注意：旧站点「${oldName}」删除失败（${removed.message}），`
          + "请手动删除，否则会留下一个重复站点。");
    }
  }
  // 无论是否改名都要同步位姿 —— route 模式的目标坐标与朝向取自路网节点
  await syncRouteNodesToStation(oldName, newName, x, y, yaw);

  const values = `x=${x.toFixed(3)}，y=${y.toFixed(3)}，yaw=${yaw.toFixed(3)}`;
  log(renamed
    ? `站点「${oldName}」已改名为「${newName}」并保存（${values}）`
    : `站点「${newName}」已更新（${values}）`);
  return true;
}

// 路网节点的位姿是"建节点时从站点继承"的派生值：编辑器只允许在地图上点放节点，
// 没有单独编辑节点朝向的入口（吸附到站点时直接取站点 yaw，否则为 0）。
// 所以站点改名/改位姿后必须同步过去，否则会出现两种静默故障：
//   只改名不同步 → route 模式报「路网中没有站点 X 对应的节点」，直接拒绝导航
//   只改位姿不同步 → route 模式仍按节点里的旧坐标/旧朝向行驶与对准
//                    （free 模式读的是站点位姿，所以只有 route 模式会中招）
async function syncRouteNodesToStation(oldName, newName, x, y, yaw) {
  const affected = state.routeGraph.nodes.filter((node) => node.station === oldName);
  if (!affected.length) return;
  const renamed = newName !== oldName;
  for (const node of affected) {
    node.station = newName;
    node.x = x;
    node.y = y;
    node.yaw = yaw;
  }
  log(`  路网中有 ${affected.length} 个节点绑定该站点，已同步`
      + (renamed ? "站点名与位姿" : "位姿"));
  await saveRouteGraph(); // 内部会回读校验、重绘地图并打日志
}

async function refreshMarkers() {
  const result = await callService(
    "/delivery/marker",
    "originbot_msgs/srv/MarkerEntry",
    { command: "list", marker_id: 0, marker_size: 0, x: 0, y: 0, yaw: 0 },
  );
  const markers = [];
  for (let i = 0; i < result.marker_ids.length; i += 1) {
    markers.push({
      id: result.marker_ids[i],
      size: result.marker_sizes[i],
      x: result.x[i],
      y: result.y[i],
      yaw: result.yaw[i],
    });
  }
  // 轮询场景下列表没变化就什么都不做，避免每 5 秒重建表格/重绘地图
  if (JSON.stringify(markers) === JSON.stringify(state.markers)) return;
  state.markers = markers;
  const tbody = document.getElementById("marker-list");
  tbody.innerHTML = "";
  for (const marker of markers) {
    const row = document.createElement("tr");
    row.innerHTML = `
      <td>${marker.id}</td>
      <td>${marker.size.toFixed(2)}</td>
      <td>${marker.x.toFixed(2)}</td>
      <td>${marker.y.toFixed(2)}</td>
      <td>${marker.yaw.toFixed(2)}</td>
      <td><button data-marker="${marker.id}">删除</button></td>`;
    tbody.appendChild(row);
  }
  drawMap();
  updateLocalizationStatus();
}

// ---------- 路网（拓扑 Graph）画布编辑器 ----------
// 编辑在本地 state.routeGraph 上进行，点“保存路网”才写入后端 routes.json；
// 轨道路线导航（route 模式）由 route_follower 在导航时自动加载最新路网。

const ROUTE_SNAP_DISTANCE = 0.3; // 添加节点时吸附站点的半径（米）

function routeHitTolerance() {
  // 命中半径：取 12px 对应的世界距离，但至少 0.12m，保证小地图也好点
  if (!state.map) return 0.12;
  return Math.max(0.12, (12 * state.map.info.resolution) / renderScale());
}

function hitRouteNode(worldX, worldY) {
  const tol = routeHitTolerance();
  let best = null;
  let bestDist = Infinity;
  for (const node of state.routeGraph.nodes) {
    const d = Math.hypot(node.x - worldX, node.y - worldY);
    if (d < tol && d < bestDist) {
      best = node;
      bestDist = d;
    }
  }
  return best;
}

function hitStationForRoute(worldX, worldY) {
  // 连接模式下命中蓝色站点：半径略大于节点命中，方便直接点站点接入路网
  const tol = routeHitTolerance() * 1.2;
  let best = null;
  let bestDist = tol;
  for (const station of state.stations) {
    const d = Math.hypot(station.x - worldX, station.y - worldY);
    if (d < bestDist) {
      best = station;
      bestDist = d;
    }
  }
  return best;
}

function distPointToSegment(px, py, ax, ay, bx, by) {
  const dx = bx - ax;
  const dy = by - ay;
  const len2 = dx * dx + dy * dy;
  const t = len2 < 1e-12 ? 0 : Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / len2));
  return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
}

function hitRouteEdge(worldX, worldY) {
  const tol = routeHitTolerance() * 0.8;
  for (let i = 0; i < state.routeGraph.edges.length; i += 1) {
    const edge = state.routeGraph.edges[i];
    const a = state.routeGraph.nodes.find((n) => n.name === edge.a);
    const b = state.routeGraph.nodes.find((n) => n.name === edge.b);
    if (!a || !b) continue;
    const pts = [a, ...(edge.via || []).map(([vx, vy]) => ({ x: vx, y: vy })), b];
    for (let j = 1; j < pts.length; j += 1) {
      if (distPointToSegment(worldX, worldY, pts[j - 1].x, pts[j - 1].y, pts[j].x, pts[j].y) < tol) {
        return i;
      }
    }
  }
  return null;
}

function nextRouteNodeName() {
  let maxIndex = 0;
  for (const node of state.routeGraph.nodes) {
    const match = /^n(\d+)$/.exec(node.name);
    if (match) maxIndex = Math.max(maxIndex, Number(match[1]));
  }
  return `n${maxIndex + 1}`;
}

function escapeHtml(value) {
  return String(value ?? "").replace(/[&<>"']/g, (ch) => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
  }[ch]));
}

function normalizeYaw(yaw) {
  const twoPi = Math.PI * 2;
  let value = Number(yaw) || 0;
  value = ((value + Math.PI) % twoPi + twoPi) % twoPi - Math.PI;
  return value;
}

function yawDegrees(yaw) {
  const deg = (normalizeYaw(yaw) * 180) / Math.PI;
  return (deg + 360) % 360;
}

// 新增节点没拖方向时的默认朝向：指向离它最近的已有节点/站点，
// 即“从上一个点驶入”的方向，避免所有新节点都固定朝 +x。
function autoRouteYaw(world, snapped) {
  if (snapped) return snapped.yaw || 0;
  let best = null;
  let bestDist = 5.0;
  for (const node of state.routeGraph.nodes) {
    const d = Math.hypot(node.x - world.x, node.y - world.y);
    if (d > 0.05 && d < bestDist) {
      best = node;
      bestDist = d;
    }
  }
  if (best) {
    return Math.atan2(world.y - best.y, world.x - best.x);
  }
  return 0;
}

function addRouteNodeAt(world, yaw, inheritStationYaw = true) {
  // 吸附附近站点：继承站点位置、名称与朝向，保证到站逻辑与站点一致。
  let snapped = null;
  let snapDist = Infinity;
  for (const station of state.stations) {
    const d = Math.hypot(station.x - world.x, station.y - world.y);
    if (d < ROUTE_SNAP_DISTANCE && d < snapDist) {
      snapped = station;
      snapDist = d;
    }
  }
  if (snapped) {
    const bound = state.routeGraph.nodes.find((item) => item.station === snapped.name);
    if (bound) {
      log(`站点 ${snapped.name} 已绑定节点 ${bound.name}，不重复创建`);
      return null;
    }
  }
  const candidate = {
    name: nextRouteNodeName(),
    x: snapped ? snapped.x : Number(world.x.toFixed(4)),
    y: snapped ? snapped.y : Number(world.y.toFixed(4)),
    yaw: normalizeYaw(
      snapped && inheritStationYaw ? snapped.yaw : yaw,
    ),
  };
  if (snapped) candidate.station = snapped.name;
  const overlap = state.routeGraph.nodes.find(
    (item) => Math.hypot(item.x - candidate.x, item.y - candidate.y) < 0.05,
  );
  if (overlap) {
    log(`该位置已有节点 ${overlap.name}，不重复创建（如需重画请先在删除模式移除）`);
    return null;
  }
  state.routeGraph.nodes.push(candidate);
  log(
    `已添加节点 ${candidate.name}，朝向 ${yawDegrees(candidate.yaw).toFixed(0)}°`
    + (snapped ? `（吸附站点 ${snapped.name}）` : ""),
  );
  renderRouteNodeList();
  updateRouteHint();
  drawMap();
  return candidate;
}

function renderRouteNodeList() {
  const tbody = document.getElementById("route-node-list");
  if (!tbody) return;
  const nodes = state.routeGraph.nodes || [];
  if (!nodes.length) {
    tbody.innerHTML = '<tr><td colspan="5">暂无节点；用“添加节点”在地图上放置。</td></tr>';
    return;
  }
  tbody.innerHTML = nodes.map((node) => {
    const station = node.station ? escapeHtml(node.station) : "—";
    return "<tr>"
      + `<td><code>${escapeHtml(node.name)}</code></td>`
      + `<td>${Number(node.x).toFixed(2)}</td>`
      + `<td>${Number(node.y).toFixed(2)}</td>`
      + `<td><input type="number" min="0" max="360" step="1" `
      + `value="${yawDegrees(node.yaw).toFixed(0)}" `
      + `data-route-yaw="${escapeHtml(node.name)}" aria-label="${escapeHtml(node.name)} 朝向"></td>`
      + `<td>${station}</td>`
      + "</tr>";
  }).join("");
}

function updateRouteHint() {
  const hint = document.getElementById("route-hint");
  if (!hint) return;
  const counts = `节点数 ${state.routeGraph.nodes.length}，边数 ${state.routeGraph.edges.length}`;
  let modeText = "编辑提示：添加节点时自动吸附 0.3 米内的站点（继承站点朝向），按住拖动可同时设置方向；改完点“保存路网”生效。";
  if (state.routeEditMode === "add") {
    modeText = "添加节点模式：点击放置，按住拖动可直接设置朝向；不拖动时默认朝最近的节点/站点";
  } else if (state.routeEditMode === "link") {
    modeText = state.routeLinkSource
      ? `连接节点模式：已选中 ${state.routeLinkSource}，再点击另一个节点完成连线；点击空白处取消`
      : "连接节点模式：点击第一个节点（紫色节点或蓝色站点均可）";
  } else if (state.routeEditMode === "direction") {
    modeText = "设置方向模式：按住节点拖动，紫色短刻线会跟随鼠标；也可在下表直接输入角度";
  } else if (state.routeEditMode === "delete") {
    modeText = "删除模式：点击节点删除该节点及其连线；点击连线删除该边";
  }
  hint.textContent = `${modeText}。${counts}`;
}

function setRouteEditMode(mode) {
  if (state.routeEditMode === mode) {
    state.routeEditMode = null;
  } else {
    state.routeEditMode = mode;
    state.routeLinkSource = null;
  }
  // 与地图取点/设定位姿互斥：进入路网编辑时取消未完成的取点，
  // 否则画布点击被路网优先消费，取点永远完不成
  if (state.routeEditMode && state.pickTarget) {
    state.pickTarget = null;
    state.pickStartCanvas = null;
    state.pickCurrentCanvas = null;
    updatePickButtonState();
  }
  state.routeNodeDrag = null;
  for (const id of [
    "route-mode-add", "route-mode-link", "route-mode-direction", "route-mode-delete",
  ]) {
    const button = document.getElementById(id);
    if (button) button.classList.toggle("active", state.routeEditMode === id.replace("route-mode-", ""));
  }
  updateRouteHint();
  renderRouteNodeList();
  drawMap();
}

function handleRouteCanvasClick(event) {
  event.preventDefault();
  const canvasPoint = canvasPointFromEvent(event);
  const world = canvasToWorld(canvasPoint);
  if (!world) return;

  if (state.routeEditMode === "link") {
    // 优先命中紫色节点；没点中节点时再看蓝色站点——直接点站点也能接入路网：
    // 该站点已有绑定节点就复用，否则自动吸附生成一个再连线
    let node = hitRouteNode(world.x, world.y);
    if (!node) {
      const station = hitStationForRoute(world.x, world.y);
      if (station) {
        node = state.routeGraph.nodes.find((item) => item.station === station.name);
        if (!node) {
          node = {
            name: nextRouteNodeName(),
            x: station.x,
            y: station.y,
            yaw: station.yaw,
            station: station.name,
          };
          state.routeGraph.nodes.push(node);
          log(`路网节点 ${node.name} 已吸附站点 ${station.name}`);
        }
      }
    }
    if (!node) {
      state.routeLinkSource = null;
    } else if (!state.routeLinkSource) {
      state.routeLinkSource = node.name;
    } else if (state.routeLinkSource === node.name) {
      state.routeLinkSource = null;
    } else {
      const a = state.routeLinkSource;
      const b = node.name;
      const duplicate = state.routeGraph.edges.some(
        (edge) => (edge.a === a && edge.b === b) || (edge.a === b && edge.b === a),
      );
      if (!duplicate) {
        state.routeGraph.edges.push({ a, b });
        log(`路网连线：${a} ↔ ${b}`);
      } else {
        log(`${a} 与 ${b} 之间已有连线`);
      }
      state.routeLinkSource = null;
    }
  } else if (state.routeEditMode === "delete") {
    const node = hitRouteNode(world.x, world.y);
    if (node) {
      state.routeGraph.edges = state.routeGraph.edges.filter(
        (edge) => edge.a !== node.name && edge.b !== node.name,
      );
      state.routeGraph.nodes = state.routeGraph.nodes.filter(
        (item) => item.name !== node.name,
      );
      if (state.routeLinkSource === node.name) state.routeLinkSource = null;
      log(`已删除节点 ${node.name} 及其所有连线`);
    } else {
      const edgeIndex = hitRouteEdge(world.x, world.y);
      if (edgeIndex !== null) {
        const [removed] = state.routeGraph.edges.splice(edgeIndex, 1);
        log(`已删除连线 ${removed.a} ↔ ${removed.b}`);
      }
    }
  }
  renderRouteNodeList();
  updateRouteHint();
  drawMap();
}

// ---------- 路网节点添加/方向拖拽 ----------
const ROUTE_DRAG_PIXEL = 4; // 小于这个像素位移视为“点击”，不当作拖方向

function syncRouteYawInput(node) {
  const inputs = document.querySelectorAll(
    "#route-node-list input[data-route-yaw]");
  for (const input of inputs) {
    if (input.dataset.routeYaw === node.name) {
      input.value = yawDegrees(node.yaw).toFixed(0);
      break;
    }
  }
}

function startRouteAddDrag(event) {
  if (!state.map) return;
  event.preventDefault();
  const point = canvasPointFromEvent(event);
  state.routeNodeDrag = {
    kind: "add",
    start: point,
    current: point,
    node: null,
    moved: false,
  };
  drawMap();
}

function startRouteDirectionDrag(event) {
  if (!state.map) return;
  event.preventDefault();
  const point = canvasPointFromEvent(event);
  const world = canvasToWorld(point);
  if (!world) return;
  const node = hitRouteNode(world.x, world.y);
  if (!node) {
    log("设置方向：请按住紫色路网节点后拖动");
    return;
  }
  state.routeNodeDrag = {
    kind: "direction",
    start: point,
    current: point,
    node,
    moved: false,
  };
  drawMap();
}

function moveRouteDrag(event) {
  const drag = state.routeNodeDrag;
  if (!drag || !state.map) return;
  event.preventDefault();
  drag.current = canvasPointFromEvent(event);
  if (Math.hypot(
    drag.current.x - drag.start.x,
    drag.current.y - drag.start.y,
  ) > ROUTE_DRAG_PIXEL) {
    drag.moved = true;
  }
  if (drag.kind === "direction" && drag.moved) {
    const world = canvasToWorld(drag.current);
    if (world) {
      drag.node.yaw = normalizeYaw(
        Math.atan2(world.y - drag.node.y, world.x - drag.node.x),
      );
      syncRouteYawInput(drag.node);
    }
  }
  drawMap();
}

function endRouteDrag(event) {
  const drag = state.routeNodeDrag;
  if (!drag) return;
  event.preventDefault();
  if (state.map) drag.current = canvasPointFromEvent(event);
  state.routeNodeDrag = null;

  if (drag.kind === "add") {
    const startWorld = canvasToWorld(drag.start);
    const endWorld = canvasToWorld(drag.current);
    if (startWorld) {
      let yaw = autoRouteYaw(startWorld, null);
      if (
        drag.moved && endWorld
        && Math.hypot(endWorld.x - startWorld.x, endWorld.y - startWorld.y) > 0.01
      ) {
        yaw = Math.atan2(endWorld.y - startWorld.y, endWorld.x - startWorld.x);
      }
      addRouteNodeAt(startWorld, yaw, !drag.moved);
    }
  } else if (drag.kind === "direction") {
    if (drag.moved) {
      log(`节点 ${drag.node.name} 朝向已设为 ${yawDegrees(drag.node.yaw).toFixed(0)}°`);
    }
    renderRouteNodeList();
    updateRouteHint();
  }
  drawMap();
}

function cancelRouteDrag() {
  if (!state.routeNodeDrag) return;
  state.routeNodeDrag = null;
  drawMap();
}

async function refreshRouteGraph() {
  try {
    const result = await callService(
      "/delivery/route",
      "originbot_msgs/srv/RouteGraph",
      { command: "list", graph_json: "" },
    );
    if (!result.success) {
      log(`读取路网失败：${result.message}`);
      return;
    }
    state.routeGraph = JSON.parse(result.graph_json || "{\"nodes\":[],\"edges\":[]}");
    if (!Array.isArray(state.routeGraph.nodes)) state.routeGraph.nodes = [];
    if (!Array.isArray(state.routeGraph.edges)) state.routeGraph.edges = [];
    updateRouteHint();
    renderRouteNodeList();
    drawMap();
  } catch (error) {
    log(`读取路网失败：${error}`);
  }
}

async function saveRouteGraph() {
  try {
    const result = await callService(
      "/delivery/route",
      "originbot_msgs/srv/RouteGraph",
      { command: "save", graph_json: JSON.stringify(state.routeGraph) },
    );
    log(result.message);
    if (result.success && result.graph_json) {
      state.routeGraph = JSON.parse(result.graph_json);
      updateRouteHint();
      renderRouteNodeList();
      drawMap();
    }
  } catch (error) {
    log(`保存路网失败：${error}`);
  }
}

async function clearRouteGraph() {
  if (!window.confirm("确认清空整张路网？此操作会立即保存生效。")) return;
  try {
    const result = await callService(
      "/delivery/route",
      "originbot_msgs/srv/RouteGraph",
      { command: "clear", graph_json: "" },
    );
    log(result.message);
    state.routeGraph = { nodes: [], edges: [] };
    state.routeLinkSource = null;
    updateRouteHint();
    renderRouteNodeList();
    drawMap();
  } catch (error) {
    log(`清空路网失败：${error}`);
  }
}

function worldToCanvas(x, y) {
  if (!state.map) return null;
  const s = renderScale();
  const mx = (x - state.map.info.origin.position.x) / state.map.info.resolution;
  const my = (y - state.map.info.origin.position.y) / state.map.info.resolution;
  return { x: mx * s, y: (state.map.info.height - my) * s };
}

function canvasPointFromEvent(event) {
  const rect = mapCanvas.getBoundingClientRect();
  // 画布现在固定铺满取景框（不再用 object-fit 把位图缩进去），所以"事件坐标 →
  // 基准坐标"就是逆着视图变换算一次。返回的仍是基准坐标 —— 取点、拖拽朝向、
  // 路网编辑这些既有逻辑全都建立在这套坐标上，不用跟着改。
  const px = event.clientX - rect.left;
  const py = event.clientY - rect.top;
  return {
    x: (px - mapView.tx) / mapView.scale,
    y: (py - mapView.ty) / mapView.scale,
  };
}

function canvasToWorld(point) {
  if (!state.map || !point) return null;
  const s = renderScale();
  const { origin, resolution, height } = state.map.info;
  return {
    x: origin.position.x + (point.x / s) * resolution,
    y: origin.position.y + (height - point.y / s) * resolution,
  };
}

function updatePickButtonState() {
  document.querySelectorAll(".pick-button").forEach((button) => {
    const target = button.dataset.pickTarget;
    button.classList.toggle("active", state.pickTarget === target);
  });
  const hint = document.getElementById("pick-hint");
  if (!state.pickTarget) {
    hint.textContent = "点击“地图取点”后，可在地图上点击定位并拖拽设置朝向";
  } else if (state.pickTarget === "station") {
    hint.textContent = "当前正在为站点取点：点击确定位置，按住拖拽设置朝向";
  } else if (state.pickTarget === "pose") {
    hint.textContent = "当前正在设定位姿：点击确定机器人位置，按住拖拽设置朝向";
  } else {
    hint.textContent = "当前正在为 ArUco 标志位取点：点击确定位置，按住拖拽设置朝向";
  }
}

function setPickTarget(target) {
  if (state.pickTarget === target) {
    state.pickTarget = null;
  } else {
    state.pickTarget = target;
  }
  // 与路网编辑模式互斥：两者都消费画布点击，同时激活会互相拦截
  // （此前"路网添加节点 + 设定位姿"同时开启时，取点点击会被路网吞掉）
  if (state.pickTarget && state.routeEditMode) {
    setRouteEditMode(null);
  }
  state.pickStartCanvas = null;
  state.pickCurrentCanvas = null;
  updatePickButtonState();
  drawMap();
}

async function refreshMaps(preferredName = null) {
  try {
    const result = await callService(
      "/delivery/map_file",
      "originbot_msgs/srv/MapFile",
      { command: "list", map_name: "" },
    );
    const select = document.getElementById("map-select");
    if (!select) return;
    // 重建选项前记住当前选中项；刷新/重连后优先恢复它，
    // 没有则对齐服务端当前打开的地图，避免下拉框默认落到排序第一张旧图。
    const previous = preferredName || select.value || "";
    state.openedMap = result.current_map || "";
    select.innerHTML = "";
    const names = result.map_names || [];
    if (!names.length) {
      const option = document.createElement("option");
      option.value = "";
      option.textContent = "暂无已保存地图";
      select.appendChild(option);
      return;
    }
    for (const name of names) {
      const option = document.createElement("option");
      option.value = name;
      option.textContent = name;
      select.appendChild(option);
    }
    const desired = [previous, result.current_map].find(
      (name) => name && names.includes(name),
    );
    if (desired) select.value = desired;
  } catch (error) {
    log(`获取地图列表失败：${error}`);
  }
}

async function openSelectedMap() {
  const select = document.getElementById("map-select");
  const mapName = select ? select.value : "";
  if (!mapName) {
    log("请先选择地图");
    return;
  }
  try {
    const result = await callService(
      "/delivery/map_file",
      "originbot_msgs/srv/MapFile",
      { command: "open", map_name: mapName },
    );
    log(result.message);
    if (!result.success) {
      log(`打开地图失败：${result.message}`);
    } else {
      state.openedMap = mapName;
    }
  } catch (error) {
    log(`打开地图请求失败：${error}`);
  }
}

async function closeMap() {
  try {
    const result = await callService(
      "/delivery/map_file",
      "originbot_msgs/srv/MapFile",
      { command: "close", map_name: "" },
    );
    log(result.message);
  } catch (error) {
    log(`关闭地图请求失败：${error}`);
  }
}

function parseServiceJson(text) {
  try {
    return JSON.parse(text || "{}");
  } catch (error) {
    return {};
  }
}

async function refreshCentralMaps(quiet = false) {
  const select = document.getElementById("central-map-select");
  if (!select) return;
  try {
    const result = await callService(
      "/delivery/map_sync",
      "originbot_msgs/srv/MapSync",
      { command: "list", map_name: "" },
    );
    const data = parseServiceJson(result.data_json);
    const maps = Array.isArray(data.maps) ? data.maps : [];
    select.innerHTML = "";
    if (!maps.length) {
      const option = document.createElement("option");
      option.value = "";
      option.textContent = "中控暂无地图";
      select.appendChild(option);
      return;
    }
    for (const item of maps) {
      const option = document.createElement("option");
      option.value = item.name || "";
      const stamp = item.uploaded_at ? ` · ${item.uploaded_at}` : "";
      option.textContent = `${item.name || "未命名"}${stamp}`;
      select.appendChild(option);
    }
    if (data.current) select.value = data.current;
    if (!quiet) log(result.message);
  } catch (error) {
    if (!quiet) log(`获取中控地图列表失败：${error}`);
  }
}

async function uploadSelectedMap() {
  const localSelect = document.getElementById("map-select");
  const mapName = (localSelect && localSelect.value)
    || (document.getElementById("map-name")?.value || "").trim();
  if (!mapName) {
    log("请先选择或填写本车地图名称");
    return;
  }
  const openedNote = state.openedMap && state.openedMap !== mapName
    ? `\n\n注意：当前已打开显示的地图是 ${state.openedMap}，与所选地图不同。`
    : "";
  if (!window.confirm(
    `确认把本车地图 ${mapName}（含站点、路网、ArUco 标记）上传到中控？\n\n`
    + "上传只读取本车文件，不会覆盖本车地图；仅 LOCAL 模式可用，"
    + "导航运行中也可以上传。"
    + openedNote,
  )) {
    return;
  }
  try {
    log(`正在上传地图 ${mapName} 到中控……（等待中控响应）`);
    const result = await callService(
      "/delivery/map_sync",
      "originbot_msgs/srv/MapSync",
      { command: "upload", map_name: mapName },
    );
    log(result.message);
    if (result.success) {
      await refreshCentralMaps();
    } else if (/连接中控失败|timed out|HTTP|URLError/.test(result.message)) {
      log("提示：请确认中控 8000 端口可从本车访问，Windows 防火墙已放行。");
    }
  } catch (error) {
    log(`上传地图请求失败：${error}`);
  }
}

async function pullSelectedMap() {
  const select = document.getElementById("central-map-select");
  const mapName = select ? select.value : "";
  if (!mapName) {
    log("请先刷新并选择要拉取的中控地图");
    return;
  }
  if (!window.confirm(
    `确认从中控拉取地图 ${mapName} 并覆盖本车？\n\n`
    + "会同时覆盖本车的站点、路网和 ArUco 标记；旧文件会备份到 "
    + "~/originbot_maps/.map_backups。\n"
    + "建图、导航或路网跟随时会被拒绝。",
  )) {
    return;
  }
  try {
    const result = await callService(
      "/delivery/map_sync",
      "originbot_msgs/srv/MapSync",
      { command: "pull", map_name: mapName },
    );
    log(result.message);
    if (!result.success) return;
    // 以服务端返回的实际地图名为准（可能和列表里的请求名不同），
    // 拉取后让下拉框选中新地图，避免上传时选中旧图。
    const pulledName = parseServiceJson(result.data_json).name || mapName;
    await refreshMaps(pulledName);
    const localSelect = document.getElementById("map-select");
    if (localSelect) localSelect.value = pulledName;
    await refreshStations();
    await refreshMarkers();
    await refreshRouteGraph();
    // 若地图查看器没在运行，顺手打开新地图，让页面立即看到栅格。
    await openSelectedMap();
  } catch (error) {
    log(`拉取地图请求失败：${error}`);
  }
}

function fillPickForm(startWorld, endWorld, yaw) {
  if (!startWorld) return;
  const target = state.pickTarget;
  if (target === "station") {
    const form = document.getElementById("station-form");
    form.elements.x.value = startWorld.x.toFixed(3);
    form.elements.y.value = startWorld.y.toFixed(3);
    form.elements.yaw.value = yaw.toFixed(3);
  } else if (target === "marker") {
    const form = document.getElementById("marker-form");
    form.elements.x.value = startWorld.x.toFixed(3);
    form.elements.y.value = startWorld.y.toFixed(3);
    form.elements.yaw.value = yaw.toFixed(3);
  } else if (target === "pose") {
    callService(
      "/delivery/set_pose",
      "originbot_msgs/srv/SetPose",
      { x: startWorld.x, y: startWorld.y, yaw },
    )
      .then((result) => log(result.message))
      .catch((error) => log(`设定位姿失败：${error}`));
  }
  log(
    `已取点：x=${startWorld.x.toFixed(3)}，y=${startWorld.y.toFixed(3)}，yaw=${yaw.toFixed(3)}`,
  );
}

function startMapPick(event) {
  if (!state.pickTarget || !state.map) return;
  event.preventDefault();
  state.pickStartCanvas = canvasPointFromEvent(event);
  state.pickCurrentCanvas = state.pickStartCanvas;
}

function moveMapPick(event) {
  if (!state.pickStartCanvas) return;
  event.preventDefault();
  state.pickCurrentCanvas = canvasPointFromEvent(event);
  drawMap();
}

function endMapPick(event) {
  if (!state.pickStartCanvas || !state.map) return;
  event.preventDefault();
  const endCanvas = canvasPointFromEvent(event);
  const startWorld = canvasToWorld(state.pickStartCanvas);
  const endWorld = canvasToWorld(endCanvas);
  let yaw = 0;
  if (startWorld && endWorld) {
    const dx = endWorld.x - startWorld.x;
    const dy = endWorld.y - startWorld.y;
    if (Math.hypot(dx, dy) > 0.001) {
      yaw = Math.atan2(dy, dx);
    }
  }
  fillPickForm(startWorld, endWorld, yaw);
  state.pickTarget = null;
  state.pickStartCanvas = null;
  state.pickCurrentCanvas = null;
  updatePickButtonState();
  drawMap();
}

// 画一条带箭头的线段（canvas 坐标系），用于表示站点/标志位/机器人的朝向。
// 世界系 yaw 逆时针为正，canvas 的 y 轴向下，调用处需把 dy 取负。
function drawArrow(x0, y0, x1, y1, headSize, color, lineWidth) {
  const angle = Math.atan2(y1 - y0, x1 - x0);
  ctx.strokeStyle = color;
  ctx.lineWidth = lineWidth;
  ctx.beginPath();
  ctx.moveTo(x0, y0);
  ctx.lineTo(x1, y1);
  ctx.stroke();
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(
    x1 - headSize * Math.cos(angle - Math.PI / 6),
    y1 - headSize * Math.sin(angle - Math.PI / 6),
  );
  ctx.lineTo(
    x1 - headSize * Math.cos(angle + Math.PI / 6),
    y1 - headSize * Math.sin(angle + Math.PI / 6),
  );
  ctx.closePath();
  ctx.fill();
}

// 画带白色描边的文字标签，保证在地图深浅背景上都可读
function drawLabel(text, x, y, fontSize, color) {
  // 屏幕上的字号保持恒定：视图放大时按比例把基准字号缩回去，否则放到 8 倍时
  // 标签会撑满整屏。写字是矢量绘制，缩小后再被视图变换放大，依然清晰。
  const k = mapView.scale > 0 ? mapView.fit / mapView.scale : 1;
  const px = Math.max(1, fontSize * k);
  ctx.font = `bold ${px}px sans-serif`;
  ctx.textBaseline = "alphabetic";
  ctx.lineJoin = "round";
  ctx.lineWidth = Math.max(2 * k, px * 0.3);
  ctx.strokeStyle = "rgba(255, 255, 255, 0.92)";
  ctx.strokeText(text, x, y);
  ctx.fillStyle = color;
  ctx.fillText(text, x, y);
}

function drawMap() {
  if (!state.map) return;
  const s = renderScale();
  const box = mapViewBox();
  // 位图 = 取景框 CSS 尺寸 × dpr；只在尺寸变化时重设（重设 width 会清空画布）
  const dpr = Math.min(2, window.devicePixelRatio || 1);
  const bw = Math.round(box.w * dpr);
  const bh = Math.round(box.h * dpr);
  if (mapCanvas.width !== bw || mapCanvas.height !== bh) {
    mapCanvas.width = bw;
    mapCanvas.height = bh;
  }
  // 首帧（或布局刚完成）时把"1 倍"基准算出来
  if (mapView.fit <= 0) fitMapView(false);
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.clearRect(0, 0, bw, bh);
  // 视图变换：基准坐标 → 屏幕像素（含 dpr）。下面所有绘制都用基准坐标，
  // 于是地图、点云、路网、站点、机器人自动一起缩放。
  ctx.setTransform(
    dpr * mapView.scale, 0,
    0, dpr * mapView.scale,
    dpr * mapView.tx, dpr * mapView.ty,
  );
  const raster = ensureMapRaster();
  if (raster) {
    // 占用栅格放大时保持格子边界清晰，不做插值糊化
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(raster, 0, 0);
  }

  // 激光雷达点云(地图坐标系)：以绿色小方块批量绘制，10Hz 下保持流畅
  if (state.showScan && state.scanCloud && state.scanCloud.length) {
    ctx.fillStyle = "#00e676";
    const cloud = state.scanCloud;
    const dot = Math.max(2, Math.round(s / 2));
    for (let i = 0; i < cloud.length; i += 1) {
      const point = worldToCanvas(cloud[i][0], cloud[i][1]);
      if (point) {
        ctx.fillRect(point.x, point.y, dot, dot);
      }
    }
  }

  // 路网：紫色折线（边）+ 紫色圆点（节点），画在站点之下、点云之上。
  if (state.routeGraph.edges.length || state.routeGraph.nodes.length) {
    ctx.lineCap = "round";
    for (const edge of state.routeGraph.edges) {
      const a = state.routeGraph.nodes.find((n) => n.name === edge.a);
      const b = state.routeGraph.nodes.find((n) => n.name === edge.b);
      if (!a || !b) continue;
      const pts = [a, ...(edge.via || []).map(([vx, vy]) => ({ x: vx, y: vy })), b];
      ctx.strokeStyle = "rgba(147, 51, 234, 0.9)";
      ctx.lineWidth = Math.max(2, s * 0.5);
      ctx.setLineDash([]);
      ctx.beginPath();
      pts.forEach((p, i) => {
        const point = worldToCanvas(p.x, p.y);
        if (!point) return;
        if (i === 0) ctx.moveTo(point.x, point.y);
        else ctx.lineTo(point.x, point.y);
      });
      ctx.stroke();
      // 边中点画一个小箭头表示这段轨道（双向可行，箭头仅示意路径）
      if (pts.length >= 2) {
        const mid = pts[Math.floor(pts.length / 2)];
        const prev = pts[Math.floor(pts.length / 2) - 1];
        const pm = worldToCanvas(mid.x, mid.y);
        const pp = worldToCanvas(prev.x, prev.y);
        if (pm && pp) {
          const angle = Math.atan2(pm.y - pp.y, pm.x - pp.x);
          ctx.fillStyle = "rgba(147, 51, 234, 0.9)";
          ctx.beginPath();
          ctx.moveTo(pm.x, pm.y);
          ctx.lineTo(pm.x - 6 * Math.cos(angle - Math.PI / 6), pm.y - 6 * Math.sin(angle - Math.PI / 6));
          ctx.lineTo(pm.x - 6 * Math.cos(angle + Math.PI / 6), pm.y - 6 * Math.sin(angle + Math.PI / 6));
          ctx.closePath();
          ctx.fill();
        }
      }
    }
    const routeR = Math.max(3, s * 0.8);
    for (const node of state.routeGraph.nodes) {
      const point = worldToCanvas(node.x, node.y);
      if (!point) continue;
      ctx.beginPath();
      ctx.arc(point.x, point.y, routeR, 0, Math.PI * 2);
      ctx.fillStyle = "#9333ea";
      ctx.fill();
      ctx.strokeStyle = "rgba(255, 255, 255, 0.9)";
      ctx.lineWidth = Math.max(1, s * 0.2);
      ctx.stroke();
      // 节点朝向短刻线
      ctx.strokeStyle = "#9333ea";
      ctx.lineWidth = Math.max(1.2, s * 0.3);
      ctx.beginPath();
      ctx.moveTo(point.x, point.y);
      ctx.lineTo(
        point.x + Math.cos(node.yaw || 0) * routeR * 2.0,
        point.y - Math.sin(node.yaw || 0) * routeR * 2.0,
      );
      ctx.stroke();
      if (state.routeLinkSource === node.name) {
        ctx.beginPath();
        ctx.arc(point.x, point.y, routeR + 3, 0, Math.PI * 2);
        ctx.strokeStyle = "#f59e0b";
        ctx.lineWidth = Math.max(1.5, s * 0.4);
        ctx.stroke();
      }
      if (state.routeEditMode === "direction") {
        ctx.beginPath();
        ctx.arc(point.x, point.y, routeR + 2, 0, Math.PI * 2);
        ctx.strokeStyle = "rgba(245, 158, 11, 0.85)";
        ctx.lineWidth = Math.max(1, s * 0.25);
        ctx.stroke();
      }
      const nodeLabel = state.routeEditMode === "direction"
        ? `${node.name} ${yawDegrees(node.yaw).toFixed(0)}°`
        : node.name;
      drawLabel(nodeLabel, point.x + routeR + 2, point.y - routeR - 2, Math.max(9, Math.round(s * 1.4)), "#6b21a8");
    }
  }

  // 添加节点拖拽时实时预览方向线（即使当前还没有任何节点也要显示）
  const routeDrag = state.routeNodeDrag;
  if (routeDrag && routeDrag.kind === "add" && routeDrag.moved) {
    const startWorld = canvasToWorld(routeDrag.start);
    const endWorld = canvasToWorld(routeDrag.current);
    const startPoint = startWorld ? worldToCanvas(startWorld.x, startWorld.y) : null;
    const endPoint = endWorld ? worldToCanvas(endWorld.x, endWorld.y) : null;
    if (startPoint && endPoint) {
      drawArrow(
        startPoint.x, startPoint.y, endPoint.x, endPoint.y,
        Math.max(5, s * 1.2), "#0ea5e9", Math.max(2, s * 0.4));
    }
  }

  // 站点：蓝色圆点 + 朝向箭头 + 名称标签
  const stationR = Math.max(4, s * 1.1);
  const labelFontSize = Math.max(10, Math.round(s * 1.8));
  for (const station of state.stations) {
    const point = worldToCanvas(station.x, station.y);
    if (!point) continue;
    const arrowLen = stationR * 2.2;
    drawArrow(
      point.x,
      point.y,
      point.x + Math.cos(station.yaw) * arrowLen,
      point.y - Math.sin(station.yaw) * arrowLen,
      Math.max(4, s * 1.2),
      "#1677ff",
      Math.max(1.5, s * 0.4),
    );
    ctx.beginPath();
    ctx.arc(point.x, point.y, stationR, 0, Math.PI * 2);
    ctx.fillStyle = "#1677ff";
    ctx.fill();
    ctx.strokeStyle = "rgba(255, 255, 255, 0.9)";
    ctx.lineWidth = Math.max(1, s * 0.2);
    ctx.stroke();
    drawLabel(
      station.name,
      point.x + stationR + 2,
      point.y - stationR - 2,
      labelFontSize,
      "#0b3ea8",
    );
  }

  // ArUco 标志位：橙色方块 + 存储朝向刻线 + 编号标签（A+id）
  const markerHalf = Math.max(4, s * 1.1);
  for (const marker of state.markers) {
    const point = worldToCanvas(marker.x, marker.y);
    if (!point) continue;
    ctx.save();
    ctx.translate(point.x, point.y);
    // markers.json 的 yaw = 标志位 X 轴在世界系的方向；canvas y 轴向下取负
    ctx.rotate(-marker.yaw);
    ctx.fillStyle = "rgba(250, 140, 22, 0.85)";
    ctx.strokeStyle = "#d46b08";
    ctx.lineWidth = Math.max(1.2, s * 0.25);
    ctx.beginPath();
    ctx.rect(-markerHalf, -markerHalf, markerHalf * 2, markerHalf * 2);
    ctx.fill();
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(markerHalf * 1.7, 0);
    ctx.stroke();
    ctx.restore();
    drawLabel(
      `A${marker.id}`,
      point.x + markerHalf + 2,
      point.y + labelFontSize * 0.4,
      labelFontSize,
      "#d46b08",
    );
  }

  const liveRobotPose = getRobotMapPose();
  if (liveRobotPose) {
    const point = worldToCanvas(liveRobotPose.x, liveRobotPose.y);
    if (point) {
      const yaw = liveRobotPose.yaw;
      const robotR = Math.max(4, s);
      ctx.fillStyle = "#e02020";
      ctx.beginPath();
      ctx.arc(point.x, point.y, robotR, 0, Math.PI * 2);
      ctx.fill();

      const arrowLength = Math.max(10, s * 3.5);
      const arrowEndX = point.x + Math.cos(yaw) * arrowLength;
      const arrowEndY = point.y - Math.sin(yaw) * arrowLength;
      ctx.strokeStyle = "#e02020";
      ctx.lineWidth = Math.max(1.5, s * 0.4);
      ctx.beginPath();
      ctx.moveTo(point.x, point.y);
      ctx.lineTo(arrowEndX, arrowEndY);
      ctx.stroke();

      const arrowHeadSize = Math.max(4, s * 1.3);
      const angle = Math.atan2(
        arrowEndY - point.y,
        arrowEndX - point.x,
      );
      ctx.fillStyle = "#d4380d";
      ctx.beginPath();
      ctx.moveTo(arrowEndX, arrowEndY);
      ctx.lineTo(
        arrowEndX - arrowHeadSize * Math.cos(angle - Math.PI / 6),
        arrowEndY - arrowHeadSize * Math.sin(angle - Math.PI / 6),
      );
      ctx.lineTo(
        arrowEndX - arrowHeadSize * Math.cos(angle + Math.PI / 6),
        arrowEndY - arrowHeadSize * Math.sin(angle + Math.PI / 6),
      );
      ctx.closePath();
      ctx.fill();
    }
  }

  if (state.pickTarget && state.pickStartCanvas && state.pickCurrentCanvas) {
    const start = state.pickStartCanvas;
    const end = state.pickCurrentCanvas;
    ctx.strokeStyle = "#ff7a45";
    ctx.lineWidth = Math.max(1.5, s * 0.4);
    ctx.beginPath();
    ctx.moveTo(start.x, start.y);
    ctx.lineTo(end.x, end.y);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(start.x, start.y, Math.max(4, s), 0, Math.PI * 2);
    ctx.fillStyle = "#ff7a45";
    ctx.fill();
  }

  // 收尾：恢复单位变换，避免影响后续在画布上的其它绘制
  ctx.setTransform(1, 0, 0, 1, 0, 0);
}

document.getElementById("connection-form").addEventListener("submit", (event) => {
  event.preventDefault();
  connect();
});

document.querySelectorAll("[data-subsystem]").forEach((button) => {
  button.addEventListener("click", async () => {
    if (button.dataset.confirm && !window.confirm(button.dataset.confirm)) {
      return;
    }
    await controlSystem(button.dataset.subsystem, button.dataset.enable === "true");
  });
});

document.getElementById("save-map").addEventListener("click", async () => {
  const mapName = document.getElementById("map-name").value.trim() || "delivery_map";
  const result = await callService(
    "/delivery/save_map",
    "originbot_msgs/srv/SaveMap",
    { map_name: mapName },
  );
  log(result.message);
});

// 安全关机：先弹确认框，确认后调 /delivery/shutdown（服务端会先停子系统再 poweroff）
document.getElementById("shutdown").addEventListener("click", async () => {
  const confirmed = window.confirm(
    "确认安全关机？\n\n"
    + "将停止底盘/建图/导航等子系统，然后关闭系统（等效 systemctl poweroff）。\n"
    + "关机前建议先保存地图；系统指示灯熄灭前请不要直接断电。",
  );
  if (!confirmed) {
    log("已取消关机");
    return;
  }
  try {
    const result = await callService("/delivery/shutdown", "std_srvs/srv/Trigger", {});
    log(result.message);
  } catch (error) {
    log(`关机请求失败：${error}`);
  }
});

document.getElementById("open-map").addEventListener("click", openSelectedMap);
document.getElementById("close-map").addEventListener("click", closeMap);
document.getElementById("upload-map").addEventListener("click", uploadSelectedMap);
document.getElementById("refresh-central-maps").addEventListener("click", () => refreshCentralMaps());
document.getElementById("pull-map").addEventListener("click", pullSelectedMap);

// 激光点云显示/隐藏开关
{
  const scanToggle = document.getElementById("toggle-scan");
  if (scanToggle) {
    scanToggle.addEventListener("click", () => {
      state.showScan = !state.showScan;
      scanToggle.textContent = `激光点云：${state.showScan ? "开" : "关"}`;
      drawMap();
    });
  }
}

document.getElementById("station-form").addEventListener("submit", async (event) => {
  event.preventDefault();
  const form = new FormData(event.target);
  const name = String(form.get("name") || "").trim();
  const x = Number(form.get("x"));
  const y = Number(form.get("y"));
  const yaw = Number(form.get("yaw") || 0);
  if (!name) {
    log("站点名称不能为空");
    return;
  }
  if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(yaw)) {
    log("X / Y / 朝向必须是数字");
    return;
  }

  if (state.editingStation !== null) {
    // 编辑态：失败时保留编辑态，成功才退出并清空表单
    if (await saveStationEdit(state.editingStation, name, x, y, yaw)) {
      cancelStationEdit();
    }
  } else {
    const result = await callService(
      "/delivery/station",
      "originbot_msgs/srv/StationEntry",
      { command: "add", name, x, y, yaw },
    );
    log(result.message);
  }
  refreshStations();
});

document.getElementById("station-cancel-edit").addEventListener("click", () => {
  cancelStationEdit();
  log("已取消编辑");
});

// 把小车当前在地图上的位置直接记成一个站点。
// 名称取表单的名称框；留空则自动取下一个可用编号（见 nextStationName）。
document.getElementById("station-use-current").addEventListener("click", async () => {
  // 用与地图上机器人图标同一个位姿（map→odom ∘ odom 外推），
  // 保证"看到的位置"就是"记录下来的位置"；没定位时返回 null。
  const pose = getRobotMapPose();
  if (!pose) {
    log("添加站点失败：当前没有可用的地图定位。请先启动导航并等 AMCL 收敛，"
        + "或在「定位」面板用地图取点手动设定位姿。");
    return;
  }

  const form = document.getElementById("station-form");
  // 用 querySelector 而不是 form.elements.name：HTMLFormElement 自身有 name
  // 属性，同名取值容易踩歧义
  const nameInput = form.querySelector('input[name="name"]');
  const typed = nameInput.value.trim();

  // 编辑态下只把位置填进表单，不落盘 —— 表单里的名称是"正在编辑的那个站点"，
  // 直接保存等于悄悄把该站点挪走；由「保存修改」显式确认更安全。
  if (state.editingStation !== null) {
    form.elements.x.value = pose.x.toFixed(3);
    form.elements.y.value = pose.y.toFixed(3);
    form.elements.yaw.value = pose.yaw.toFixed(3);
    log(`已把当前位置填入表单（x=${pose.x.toFixed(3)}，y=${pose.y.toFixed(3)}，`
        + `yaw=${pose.yaw.toFixed(3)}），点「保存修改」生效。`);
    return;
  }

  const name = typed || nextStationName();
  const existed = state.stations.some((station) => station.name === name);

  // 顺手量一下离最近站点有多远：贴着重了多半是误操作，提示一句但不拦
  let near = null;
  for (const station of state.stations) {
    const distance = Math.hypot(station.x - pose.x, station.y - pose.y);
    if (station.name !== name && (!near || distance < near.distance)) {
      near = { name: station.name, distance };
    }
  }

  const result = await callService(
    "/delivery/station",
    "originbot_msgs/srv/StationEntry",
    {
      command: existed ? "update" : "add",
      name,
      x: pose.x,
      y: pose.y,
      yaw: pose.yaw,
    },
  );

  // 把记录下来的坐标回填到表单便于核对；地图取点也是这样留痕的
  form.elements.x.value = pose.x.toFixed(3);
  form.elements.y.value = pose.y.toFixed(3);
  form.elements.yaw.value = pose.yaw.toFixed(3);
  if (typed) nameInput.value = "";

  log(
    `【${name}】${result.message}：x=${pose.x.toFixed(3)}，y=${pose.y.toFixed(3)}，`
    + `yaw=${pose.yaw.toFixed(3)}`,
  );
  if (near && near.distance < 0.3) {
    log(`  提示：距站点「${near.name}」仅 ${near.distance.toFixed(2)} m，`
        + "如非有意贴放，建议删掉多余的那个。");
  }
  refreshStations();
});

document.getElementById("marker-form").addEventListener("submit", async (event) => {
  event.preventDefault();
  const form = new FormData(event.target);
  const result = await callService(
    "/delivery/marker",
    "originbot_msgs/srv/MarkerEntry",
    {
      command: "add",
      marker_id: Number(form.get("id")),
      marker_size: Number(form.get("size")),
      x: Number(form.get("x")),
      y: Number(form.get("y")),
      yaw: Number(form.get("yaw") || 0),
    },
  );
  log(result.message);
  refreshMarkers();
});

// 下发一次导航（清代价地图 → 调服务）。成功返回 result，被拒/失败返回 null。
// 循环测试与「开始导航」按钮共用这一段，避免两处各写一份清图与错误处理。
async function dispatchNavigation(stationName) {
  if (!stationName) return null;
  if (state.fleetMode !== "LOCAL") {
    log(`小车处于 ${state.fleetMode} 模式，Web 本地导航已锁定；请在中控派单`);
    return null;
  }
  // 全局代价地图的障碍层只标不擦（要靠激光射线穿过才擦除），历史上定位跑飞
  // 瞬间误标的“幽灵障碍”会一直残留，导致规划器报 No valid trajectories /
  // failed to generate a valid path。导航前先清空两个代价地图再发目标。
  state.navigationTarget = stationName;
  updateLocalizationStatus();
  try {
    try {
      await callService(
        "/global_costmap/clear_entirely_global_costmap",
        "nav2_msgs/srv/ClearEntireCostmap",
        {},
      );
      await callService(
        "/local_costmap/clear_entirely_local_costmap",
        "nav2_msgs/srv/ClearEntireCostmap",
        {},
      );
      log("已清空代价地图");
    } catch (clearError) {
      // 导航未启动时服务不存在，跳过即可，不阻塞导航请求
      log(`代价地图清理跳过：${clearError.message || clearError}`);
    }
    const result = await callService(
      "/delivery/navigate_to_station",
      "originbot_msgs/srv/NavigateToStation",
      {
        station_name: stationName,
        mode: document.getElementById("nav-mode").value || "free",
      },
    );
    log(result.message);
    if (
      result.message.includes("不可用") ||
      result.message.includes("被拒绝") ||
      result.message.includes("失败")
    ) {
      state.navigationTarget = null;
      updateLocalizationStatus();
      return null;
    }
    return result;
  } catch (error) {
    log(`导航请求失败：${error}`);
    state.navigationTarget = null;
    updateLocalizationStatus();
    return null;
  }
}

document.getElementById("navigate").addEventListener("click", async () => {
  const stationName = stationDropdown.getValue();
  if (!stationName) return;
  // 手动点「开始导航」视为打断循环测试，避免两套流程同时往下发目标
  if (state.loopTest) stopLoopTest("检测到手动导航，循环测试已停止");
  if (document.getElementById("nav-mode").value === "route" && !state.routeGraph.nodes.length) {
    const proceed = window.confirm(
      "路网为空：轨道路线导航需要先在“路网”面板绘制路网。\n\n"
      + "点击“确定”切换到自由避障导航，点击“取消”去绘制路网。");
    if (!proceed) return;
    document.getElementById("nav-mode").value = "free";
  }
  const button = document.getElementById("navigate");
  button.disabled = true;
  try {
    await dispatchNavigation(stationName);
  } finally {
    button.disabled = state.fleetMode !== "LOCAL";
  }
});

// ---------------- 循环行驶测试 ----------------
// 前端编排：一段导航结束后（靠 /delivery/status 的"导航完成"判定）自动下发下一段，
// 走完列表算一轮，重复指定轮数。全程复用 dispatchNavigation，导航方式取当前下拉框。

/** 把 "1,3" / "1 3" / "1，3；1 3" 之类解析成站点名数组。 */
function parseStationList(text) {
  return String(text || "")
    .split(/[,，;；\s]+/)
    .map((item) => item.trim())
    .filter(Boolean);
}

function updateLoopUi() {
  const t = state.loopTest;
  document.getElementById("loop-start").disabled = !!t;
  document.getElementById("loop-stop").classList.toggle("hidden", !t);
  const status = document.getElementById("loop-status");
  status.classList.toggle("hidden", !t);
  if (t) {
    status.textContent =
      `循环测试进行中：第 ${t.cycle}/${t.cycles} 轮，第 ${t.index + 1}/${t.names.length} 段`
      + ` → 站点 ${t.names[t.index]}`;
  }
}

async function startLoopTest() {
  const names = parseStationList(document.getElementById("loop-stations").value);
  const cycles = Math.max(1, Math.floor(Number(document.getElementById("loop-cycles").value) || 0));
  if (!names.length) {
    log("启动测试失败：请先填写循环站点，例如 1,3");
    return;
  }
  const known = state.stations.map((station) => station.name);
  const unknown = names.filter((name) => !known.includes(name));
  if (unknown.length) {
    log(`启动测试失败：站点「${unknown.join("、")}」不存在。`
        + `当前站点：${known.join("、") || "（一个都没有）"}`);
    return;
  }
  if (document.getElementById("nav-mode").value === "route" && !state.routeGraph.nodes.length) {
    const proceed = window.confirm(
      "路网为空：轨道路线导航需要先在“路网”面板绘制路网。\n\n"
      + "点击“确定”切换到自由避障导航，点击“取消”先取消本次测试。");
    if (!proceed) return;
    document.getElementById("nav-mode").value = "free";
  }
  state.loopTest = { names, cycles, cycle: 1, index: 0, active: true, dispatching: false };
  updateLoopUi();
  log(`▶ 循环测试开始：${names.join(" → ")}，共 ${cycles} 轮`
      + `（合计 ${names.length * cycles} 段，导航方式 ${document.getElementById("nav-mode").value}）`);
  await navigateLoopLeg();
}

async function navigateLoopLeg() {
  const t = state.loopTest;
  if (!t || !t.active) return;
  const target = t.names[t.index];
  updateLoopUi();
  log(`▶ 第 ${t.cycle}/${t.cycles} 轮 · 第 ${t.index + 1}/${t.names.length} 段 → ${target}`);
  t.dispatching = true;
  let result = null;
  try {
    result = await dispatchNavigation(target);
  } finally {
    t.dispatching = false;
  }
  if (!result) {
    // 下发即被拒（站点不存在、路网缺节点、导航未启动等），继续跑没有意义
    stopLoopTest("■ 循环测试中止：本段目标未受理");
  }
}

/** 一段跑完后推进游标；整轮跑完就进入下一轮。 */
function advanceLoopTest() {
  const t = state.loopTest;
  if (!t || !t.active || t.dispatching) return;
  const total = t.names.length * t.cycles;
  t.index += 1;
  if (t.index >= t.names.length) {
    t.index = 0;
    t.cycle += 1;
  }
  if (t.cycle > t.cycles) {
    const done = total;
    stopLoopTest(`✔ 循环测试完成：${t.cycles} 轮 / ${done} 段全部到达`);
    return;
  }
  navigateLoopLeg();
}

function stopLoopTest(reason) {
  const t = state.loopTest;
  if (!t) return;
  state.loopTest = null;
  updateLoopUi();
  if (reason) log(reason);
}

document.getElementById("loop-start").addEventListener("click", () => {
  startLoopTest();
});

document.getElementById("loop-stop").addEventListener("click", async () => {
  // 先清掉循环状态，再取消导航 —— 否则随之而来的"导航已取消"状态会再次触发中止逻辑
  stopLoopTest("■ 已取消循环测试");
  try {
    const result = await callService(
      "/delivery/cancel_navigation",
      "originbot_msgs/srv/CancelNavigation",
      {},
    );
    log(result.message);
  } catch (error) {
    log(`取消导航失败：${error}`);
  }
  state.navigationTarget = null;
  updateLocalizationStatus();
});

document.getElementById("cancel-navigation").addEventListener("click", async () => {
  const result = await callService(
    "/delivery/cancel_navigation",
    "originbot_msgs/srv/CancelNavigation",
    {},
  );
  log(result.message);
  state.navigationTarget = null;
  updateLocalizationStatus();
});

document.getElementById("station-list").addEventListener("click", async (event) => {
  const editButton = event.target.closest("button[data-edit-station]");
  if (editButton) {
    editStation(editButton.dataset.editStation);
    return;
  }
  const button = event.target.closest("button[data-station]");
  if (!button) return;
  // 正在编辑的站点被删掉时退出编辑态，否则「保存修改」会指向一个不存在的站点
  if (state.editingStation === button.dataset.station) cancelStationEdit();
  const result = await callService(
    "/delivery/station",
    "originbot_msgs/srv/StationEntry",
    { command: "delete", name: button.dataset.station, x: 0, y: 0, yaw: 0 },
  );
  log(result.message);
  refreshStations();
});

document.getElementById("route-node-list").addEventListener("input", (event) => {
  const input = event.target.closest("input[data-route-yaw]");
  if (!input || input.value.trim() === "") return;
  const node = state.routeGraph.nodes.find(
    (item) => item.name === input.dataset.routeYaw,
  );
  const deg = Number(input.value);
  if (!node || !Number.isFinite(deg)) return;
  node.yaw = normalizeYaw((deg * Math.PI) / 180);
  drawMap();
});

document.getElementById("route-node-list").addEventListener("change", (event) => {
  const input = event.target.closest("input[data-route-yaw]");
  if (!input) return;
  const node = state.routeGraph.nodes.find(
    (item) => item.name === input.dataset.routeYaw,
  );
  if (!node) return;
  log(`节点 ${node.name} 朝向已设为 ${yawDegrees(node.yaw).toFixed(0)}°`);
});

document.getElementById("marker-list").addEventListener("click", async (event) => {
  const button = event.target.closest("button[data-marker]");
  if (!button) return;
  const result = await callService(
    "/delivery/marker",
    "originbot_msgs/srv/MarkerEntry",
    {
      command: "delete",
      marker_id: Number(button.dataset.marker),
      marker_size: 0,
      x: 0,
      y: 0,
      yaw: 0,
    },
  );
  log(result.message);
  refreshMarkers();
});

document.getElementById("manual-mode").addEventListener("click", async () => {
  await setManualMode(!state.manualMode);
});

document.getElementById("grab-control").addEventListener("click", grabControl);
document.getElementById("release-control").addEventListener("click", releaseControl);

document.getElementById("control-mode-keyboard").addEventListener("click", () => {
  setControlMode("keyboard");
});

document.getElementById("control-mode-joystick").addEventListener("click", () => {
  setControlMode("joystick");
});

const joystickPad = document.getElementById("joystick-pad");
joystickPad.addEventListener("pointerdown", handleJoystickStart);
joystickPad.addEventListener("pointermove", handleJoystickMove);
joystickPad.addEventListener("pointerup", handleJoystickEnd);
joystickPad.addEventListener("pointercancel", handleJoystickEnd);

document.getElementById("station-pick").addEventListener("click", () => {
  setPickTarget("station");
});

document.getElementById("marker-pick").addEventListener("click", () => {
  setPickTarget("marker");
});

document.getElementById("pose-pick").addEventListener("click", () => {
  setPickTarget("pose");
});

// ---------- 路网编辑器按钮 ----------
document.getElementById("route-mode-add").addEventListener("click", () => setRouteEditMode("add"));
document.getElementById("route-mode-link").addEventListener("click", () => setRouteEditMode("link"));
document.getElementById("route-mode-direction").addEventListener("click", () => setRouteEditMode("direction"));
document.getElementById("route-mode-delete").addEventListener("click", () => setRouteEditMode("delete"));
document.getElementById("route-save").addEventListener("click", saveRouteGraph);
document.getElementById("route-clear").addEventListener("click", clearRouteGraph);

document.getElementById("imu-calibrate").addEventListener("click", async () => {
  const resultElement = document.getElementById("imu-calibrate-result");
  resultElement.textContent = "正在发送标定指令...";
  try {
    const result = await callService(
      "/imu_calibrate",
      "std_srvs/srv/Trigger",
      {},
    );
    resultElement.textContent = result.success
      ? `标定成功：${result.message}`
      : `标定失败：${result.message}`;
  } catch (error) {
    resultElement.textContent = `标定请求失败：${error}`;
  }
});

// ---- 地图缩放 / 平移 ----
let mapPan = null; // 拖动平移的起点（画布内 CSS 坐标 + 当时的位移）

// 滚轮缩放：以光标为锚点，缩放后光标下的那个地图点保持不动
mapCanvas.addEventListener("wheel", (event) => {
  if (!state.map) return;
  event.preventDefault(); // 别让整页跟着滚
  const factor = event.deltaY < 0 ? 1.15 : 1 / 1.15;
  setMapZoom(mapView.zoom * factor, event);
}, { passive: false });

// 双击复位到"整张地图铺满取景框"
mapCanvas.addEventListener("dblclick", () => {
  if (!state.map) return;
  fitMapView(false);
  drawMap();
});

mapCanvas.addEventListener("mousedown", (event) => {
  if (state.routeEditMode === "add") {
    startRouteAddDrag(event);
    return;
  }
  if (state.routeEditMode === "direction") {
    startRouteDirectionDrag(event);
    return;
  }
  if (state.routeEditMode) {
    handleRouteCanvasClick(event);
    return;
  }
  if (state.pickTarget) {
    startMapPick(event);
    return;
  }
  // 没有取点/路网编辑任务时，按住左键拖动 = 平移视图
  const rect = mapCanvas.getBoundingClientRect();
  mapPan = {
    x: event.clientX - rect.left,
    y: event.clientY - rect.top,
    tx: mapView.tx,
    ty: mapView.ty,
  };
  mapCanvas.style.cursor = "grabbing";
  event.preventDefault();
});

mapCanvas.addEventListener("mousemove", (event) => {
  if (!mapPan) return;
  const rect = mapCanvas.getBoundingClientRect();
  mapView.tx = mapPan.tx + (event.clientX - rect.left - mapPan.x);
  mapView.ty = mapPan.ty + (event.clientY - rect.top - mapPan.y);
  drawMap();
});

function endMapPan() {
  if (!mapPan) return;
  mapPan = null;
  mapCanvas.style.cursor = "crosshair";
}
mapCanvas.addEventListener("mouseup", endMapPan);
mapCanvas.addEventListener("mouseleave", endMapPan);
window.addEventListener("mouseup", endMapPan);

// 取景框尺寸变了：重算"1 倍"基准并保持当前放大倍数
window.addEventListener("resize", () => {
  if (!state.map) return;
  fitMapView(true);
  drawMap();
});

mapCanvas.addEventListener("mousemove", moveRouteDrag);
mapCanvas.addEventListener("mouseup", endRouteDrag);
window.addEventListener("mouseup", endRouteDrag);
mapCanvas.addEventListener("mouseleave", cancelRouteDrag);

mapCanvas.addEventListener("mousemove", moveMapPick);
mapCanvas.addEventListener("mouseup", endMapPick);
mapCanvas.addEventListener("mouseleave", () => {
  if (state.pickStartCanvas) {
    state.pickCurrentCanvas = null;
    drawMap();
  }
});

window.addEventListener("keydown", (event) => {
  if (!state.manualMode) return;
  const target = event.target;
  if (
    target instanceof HTMLInputElement ||
    target instanceof HTMLTextAreaElement ||
    target instanceof HTMLSelectElement
  ) {
    return;
  }

  const key = event.key.toLowerCase();
  const controlKeys = ["w", "a", "s", "d", "arrowup", "arrowdown", "arrowleft", "arrowright", " "];
  if (!controlKeys.includes(key)) return;
  event.preventDefault();

  if (key === " ") {
    state.pressedKeys.clear();
    publishCmdVel(0, 0);
    log("已急停");
    return;
  }

  state.pressedKeys.add(key);
});

window.addEventListener("keyup", (event) => {
  if (!state.manualMode) return;
  const key = event.key.toLowerCase();
  state.pressedKeys.delete(key);
  if (state.pressedKeys.size === 0) {
    publishCmdVel(0, 0);
  }
});

window.addEventListener("blur", () => {
  if (state.manualMode) {
    state.pressedKeys.clear();
    publishCmdVel(0, 0);
  }
});

updatePickButtonState();
updateManualState();
updateAuthorityUi();
updateLocalizationStatus();
updateRouteHint();
renderRouteNodeList();
setInterval(updateLocalizationStatus, 1000);
setInterval(updateCameraStatus, 1000);
// 建图期间 ArUco 可能自动登记新标志位：定时轮询让地图上尽快显示
setInterval(() => {
  if (state.connected) refreshMarkers().catch(() => {});
}, 5000);
setConnectionState(false);
