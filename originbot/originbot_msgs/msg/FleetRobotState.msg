# route_follower 发布的、供 fleet_agent 转发给中控的结构化状态。
string robot_id
string mode                 # LOCAL / FLEET / SAFE
string nav_state            # IDLE / ROTATE / DRIVE / ALIGN / WAIT_PERMIT / DONE / FAILED / SAFE
string task_id
string goal_station
string current_node
string[] current_edge
string node_source          # TASK / NEAREST / 空
float32 node_distance       # 当前位姿到 current_node 的距离（米）
string graph_version
float32 pose_x
float32 pose_y
float32 pose_yaw
float32 progress_s
float32 path_length
int32 node_index
int32 permit_index
bool localized
bool lease_valid
float32 battery_voltage
float32 blocked_sec
builtin_interfaces/Time stamp
