# X30 定位和导航地图联动（106 主机）

## 地图目录约定

地图统一放在 `/home/ysc/x30_ws/maps/<地图ID>/`，文件名固定：

```text
maps/<地图ID>/
├── prior_map.pcd   # 定位用的完整点云
├── map.pcd         # 导航用的静态障碍点云
├── ground.pcd      # 导航地面点云，也用于任务目标投影
└── init_pose.yaml  # 启定位时根据指令写入
```

三个 PCD 须事先准备好，并使用同一个地图坐标系、单位和原点。`map.pcd`、
`ground.pcd` 可以是从 `prior_map.pcd` 分割得到的结果；不要单独平移或旋转其中一个文件。
现有 `x30_dlio` 使用原定位点云作为 `prior_map.pcd`，原导航障碍/地面文件迁入同目录。

## 一键启动

在 106 桌面使用原来的脚本：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/start_x30_task_flow.sh --bag
```

实机使用 `--live`；需要真实速度输出时使用 `--live --motion`。
`start_x30_ig_loc_navigation.sh` 和 `test_x30_ig_loc_navigation.sh` 同样采用地图联动。

定位分屏启动 `/x30_localization_control`；导航分屏启动 `/x30_navigation_control`。
两者先等待地图选择，收到 `start_loc` 后才启动 ig_loc 和该地图对应的导航/RViz。
RViz 继续使用原配置。bag 初始暂停，按空格播放/暂停。

该 launch 同时启动 `/x30_task_log_collector`，把任务执行、定位和导航日志统一保存到
`/home/ysc/x30_ws/logs/<taskId>/<YYYYMMDD_HHMMSS_微秒>/`，时间为北京时间。
通过 `start_x30_localization_control.sh task_log_root:=/其他日志目录` 可修改根目录。
任务结束后的 `stop_loc` 保留该记录节点，退出整个 task_flow 才停止它。

在任务后端模式下，执行器收到成功的 `/dog/task_plan` 后会自动依次发布 `stop_loc` 和
`start_loc`，等待旧导航、定位退出后再使用任务地图启动。初始位姿取任务请求
`start_leaf_id` 对应充电桩的 `pos` 和 `q`，因此机器狗需实际位于该起点。
同一地图的新规划也重启；无需先手动发送下方的启动命令。
`restart_on_task_plan:=false` 可关闭任务触发重启，保留手动地图控制方式。

## 启动同一地图的定位和导航

在另一个终端发送 ROS1 消息。以下使用现有测试地图和原初始位姿：

```bash
source /opt/ros/noetic/setup.bash
rostopic pub -1 /dog/need_odom nav_msgs/Odometry '{header: {stamp: now, frame_id: "start_loc"}, child_frame_id: "x30_dlio", pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}'
```

控制器按以下顺序处理：

1. 检查地图 ID、三个 PCD 和初始位姿；文件缺失或位姿无效时保留当前地图。
2. 若已有定位/导航，先取消任务、清除旧执行许可，停止旧导航，再停止旧定位。
3. 将指令中的 XYZ 写为 `t_init`，完整 xyzw 四元数归一化后转换为按行排列的 `R_init`。
4. 定位加载所选目录的 `prior_map.pcd`、`init_pose.yaml`；导航加载同目录的 `map.pcd`、`ground.pcd`。
5. 导航地图加载成功后发布当前地图状态。bag 模式此时开始播放，等待定位稳定再下发任务。

初始位姿文件格式：

```yaml
t_init: [0.0, 0.0, 0.0]
R_init: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
```

定位使用 `init_ok=true`、`init_method=1`。四元数保留 roll、pitch、yaw。
`start_loc` 中的位姿属于所选地图坐标系；当前机身外参为单位变换。

## 查看定位与导航地图状态

分别在两个终端执行：

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/localization_status
```

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/navigation_status
```

两者均为 `std_msgs/String`，内容为 JSON，包含 `state`、`map_id`、`session_id`、
`detail`、`wall_time`。`map_id` 和 `session_id` 相同且两者均为 `RUNNING`，表示
定位进程与导航地图已对应；执行自检还需要实时定位更新和导航 Action 就绪。
导航加载错误或任一控制器失联时，执行器拒绝新的执行许可。

检查定位实际参数和数据：

```bash
source /opt/ros/noetic/setup.bash
rosparam get /prior_map_path
rosparam get /t_init
rosparam get /R_init
cat /home/ysc/x30_ws/maps/x30_dlio/init_pose.yaml
rostopic echo -n 1 /odom
rosrun tf tf_echo map base_link
```

## 任务地图校验

任务的 `deviceMapId`、输入图中的 `map_id`（提供时）、规划结果中的 `map_id`，
必须与 `start_loc` 选择的地图 ID 一致。现有 bag 测试请求均已使用 `x30_dlio`。

收到新的 `start_loc`，即使地图 ID 相同，也按新初始位姿重新启动定位和导航。
原自检许可和地面缓存随之失效，需要重新下发任务并发送 `/dog/task_exec`。
执行器按本次加载会话接收地面点云，旧 `/mapground` 缓存不能覆盖新地图。
RViz 和规划器对外仍使用 `/mapground`。

## 停止定位和导航

```bash
source /opt/ros/noetic/setup.bash
rostopic pub -1 /dog/need_odom nav_msgs/Odometry '{header: {stamp: now, frame_id: "stop_loc"}, child_frame_id: ""}'
```

此时先取消任务并停止导航，再停止定位；两个监听节点继续等待。
任务执行器在每次发布 `/dog/task_status` 的 `task end` 后，也会自动发布一次
上述 `stop_loc`，覆盖正常完成、取消和运行失败。任务后端与控制监听节点保留，
下一份有效任务规划会重新启动定位和导航。
bag、任务规划后端、传感器和云台驱动继续运行。bag 暂停、无 `/clock` 时也能启停。
重复 stop 不报错。结束整套流程：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/stop_x30_task_flow.sh
```

`watch_x30_task_topics.sh` 已加入定位启停、定位状态、导航地图状态观察。

## 单独调试和代码

若只需要定位，不启用地图联动，可显式关闭导航管理：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
MANAGE_NAVIGATION=false bash scripts/start_x30_localization_control.sh
```

这种调试模式下，默认任务执行器的地图联动自检不会通过。

主要代码：

- ROS1 启停：`task_gen_ws/src/x30_localization_control/scripts/localization_control.py`。
- ROS2 导航管理：`dddmr_navigation/src/x30_task_executor/x30_task_executor/navigation_control.py`。
- 任务地图和缓存校验：同目录 `map_session.py`、`backend.py`、`node.py`。
- 定位 launch：`uav_localization/src/ig_loc/launch/x30.launch`。
- 定位基础配置：`uav_localization/src/ig_loc/config/x30.yaml`。
- 导航 launch：`dddmr_navigation/src/dddmr_p2p_move_base/launch/x30_ig_loc_navigation.launch`。

跨 ROS 的实包联动测试使用独立 ROS master 和 ROS2 domain 96，启动真实定位、
导航、桥接及规划器，只做任务自检，不发送 `/dog/task_exec` 或导航目标：

```bash
source /opt/ros/noetic/setup.bash
source /home/ysc/x30_ws/uav_localization/devel/setup.bash
source /home/ysc/x30_ws/task_gen_ws/devel/setup.bash --extend
python3 /home/ysc/x30_ws/task_gen_ws/src/x30_localization_control/test/test_navigation_map_link.py
```

## 验证结果

2026-10-29 在 106 完成编译和测试：18 项单元测试、8 项地图一致性检查、
14 项真实定位/导航/桥接实包联调检查、20 项任务执行回归检查通过。
另验证了地图加载失败后会停止本次创建的导航进程。
实包联调仅执行任务规划和自检；运动、取消和旧点云拒绝由隔离的模拟导航测试验证。
测试结束后测试进程已退出，原初始位姿已恢复。
结果目录：`/home/ysc/x30_ws/task_gen_ws/data/map_link_20261029/`。
