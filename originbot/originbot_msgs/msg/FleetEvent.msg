# 车端上报给中控的事件；index 用于 NODE_PASSED 的节点下标。
string robot_id
string task_id
string event                # NODE_PASSED / ARRIVED / WAITING_PERMIT / BLOCKED / BLOCKED_CLEARED / FAILED / CANCELLED / LEASE_LOST
string node
string edge
string detail
int32 index
builtin_interfaces/Time stamp
