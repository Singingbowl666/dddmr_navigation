# X30 任务下发完整流程测试（106 主机）

本文所有宿主机命令都在 **106：`ysc@192.168.1.106`** 执行。ROS1 使用 Noetic，
ROS2 在 `dddmr_humble_dev` 容器内运行，ROS domain 为 0。
通过 ROS 命令模拟后端和拍照程序；本测试不需要启动 MQTT 服务或打点程序。
它覆盖 ROS 任务接口到规划、执行的流程，MQTT 网络链路需另外由真实后端验证。

## 1. 一键启动

在 106 桌面的终端执行，脚本会在一个 Terminator 窗口内分屏：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/start_x30_task_flow.sh --live
```

默认启动：

| 分屏/节点 | 用途 |
|---|---|
| 定位监听：`/x30_localization_control` | 等待 `/dog/need_odom start_loc` 后启动 ig_loc，使用 `/lidar_points`、`/imu/data`，发布 `/odom` 和定位 TF |
| 导航监听：`/x30_navigation_control` | 收到所选地图后启动地图发布、全局规划、`p2p_move_base`、RViz，提供 `/mapground` 和导航 Action |
| 任务后端：`/task_executor_task_gen`、`/x30_task_executor` | 请求规划、地面投影、自检、等待执行许可、顺序执行 |
| ROS1 命令终端 | 已 source Noetic，用于手动发布下文消息 |

任务日志自动保存到 `/home/ysc/x30_ws/logs/<taskId>/<YYYYMMDD_HHMMSS_微秒>/`，
时间采用北京时间。同一个 taskId 再次下发会创建新时间戳目录，重复投递同一 plan_id 不重复建目录。
每次记录包含 `task_executor.log`、`localization.log`、`navigation.log`、汇总 `all.log`，
以及原始 `request.json`、完整 `task_plan.json`、`task.json` 和结构化 `events.jsonl`。
定位完整控制台输出位于 `localization_console.log`，原生 ROS1 日志位于 `localization_ros/`；
导航控制台输出也写入 `navigation.log`。规划失败的原始请求和错误同样保存。
`/task_executor/status` 的 `log_dir` 字段会显示当次宿主机目录。
记录节点随定位控制分屏自动启动，日志写在宿主机，不需要更改 Docker 挂载。

ROS1 master、`ros1_bridge.service` 和实机雷达/IMU驱动沿用现有服务。
桥接服务未运行时，先执行：

```bash
sudo systemctl start ros1_bridge.service
```

默认速度输出 **`/dddmr_cmd_vel_test`**，用于观察规划速度。要让实机沿任务行走，
关闭本次启动后，改用以下命令，导航速度将发到 **`/cmd_vel`**：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/start_x30_task_flow.sh --live --motion
```

任务包含云台动作时加 `--with-ptz`；脚本复用可通信的 `/ptz_control_node`，
未运行时从原工作空间启动，**不会修改云台控制节点**：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/start_x30_task_flow.sh --live --motion --with-ptz
```

启动脚本先开启控制监听节点，不自动下发任务或执行许可。
收到成功的 `/dog/task_plan` 后，执行器会先停止旧导航、定位，再按任务地图 ID 重启，
初始位姿使用 `start_leaf_id` 对应充电桩的 `pos` 和 `q`；同图也重启。
因此机器狗需要位于该起始充电桩，不必事先手动发送 `start_loc`。
已有定位监听、定位、导航、执行器或 bag 播放时会提示退出，
请先停止旧流程，避免重复节点。统一停止命令（也可在没有桌面的 SSH 终端执行）：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/stop_x30_task_flow.sh
```

该脚本先请求取消执行器当前任务，再停止任务后端、定位、bag 和导航，
也会处理关闭终端后仍在 Docker 中运行的对应进程。
它保留 ROS master、桥接、雷达/IMU/云台驱动和话题观察窗口，不修改 `/use_sim_time`。
旧启动分屏可能仍显示结束信息，可手动关闭。停止后重新运行需要的启动命令即可。

只查看将停止哪些进程，不实际停止：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/stop_x30_task_flow.sh --dry-run
```

### 用 bag 测试

先停止实机 `/lidar_points`、`/imu/data` 的发布源；脚本检测到这些发布源会拒绝启动 bag，
不会自行关闭驱动。

在 106 上使用现有驱动停止脚本：

```bash
bash /home/ysc/jy_cog/drivers/scripts/lidar_driver_stop.sh livox
bash /home/ysc/jy_cog/drivers/scripts/imu_driver_stop.sh
```

雷达节点配置了 `respawn=true`，因此应停止其 roslaunch，不能只杀雷达子节点。
这两个原有脚本会停止对应驱动的 roslaunch，不停止 ROS master 和桥接。
检查实时消息是否已停止（bag 尚未启动时执行；有历史话题名不代表仍在发布）：

```bash
source /opt/ros/noetic/setup.bash
timeout 5s rostopic hz /lidar_points
timeout 5s rostopic hz /imu/data
```

停止后应收不到新消息。确认后再启动 bag。

```bash
cd /home/ysc/x30_ws/dddmr_navigation
BAG_RATE=1.0 bash scripts/start_x30_task_flow.sh --bag
```

默认 bag 为 `/home/ysc/bag_record/2026-10-20-16-14-13.bag`。指定其他 bag：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
BAG_RATE=1.0 bash scripts/start_x30_task_flow.sh --bag-path /home/ysc/bag_record/2026-10-20-16-14-13.bag
```

bag 分屏**初始暂停，不自动播放**。先点击 bag 分屏使其获得键盘焦点：

| 按键 | 操作 |
|---|---|
| 空格 | 播放 / 暂停切换，可重复操作 |
| Ctrl+C | 停止本次 bag 播放 |

空格需要在 bag 分屏中按，在 RViz 或其他分屏按不会控制 bag。
原来的三分屏脚本 `test_x30_ig_loc_navigation.sh` 也采用相同的初始暂停和空格控制方式。

如果想先测通信，可保持暂停，按后文命令发布 `/dog/task_req`，观察
`/dog/task_plan` 是否收到 `success:true` 的规划结果。
**规划成功与执行器自检成功是两个阶段**：bag 未播放时没有可用的定位更新，
执行器可能处于 `PRECHECK_WAIT`，随后报告定位不可用或过期，这是预期结果。
暂停不会暂停执行器的墙钟自检超时，默认自检超时为 15 秒。

准备测试自检和执行时，先暂停 bag，发布任务请求，等待状态出现 `MAP_READY` 后按空格开始播放，
让新定位产生数据；收到自检 `success` 后及时下发执行许可。若已超时，先停止并重置 bag 至轨迹起点，
再重新下发任务；不要在 bag 已播放到中途时用起始充电桩位姿重启定位。
bag 模式的定位、导航和执行器均使用模拟时间，速度固定输出到
`/dddmr_cmd_vel_test`。bag 结束后定位不再更新，再次下发/执行会因定位过期失败。

bag 是录制轨迹回放，不会响应规划速度改变运动。它可验证接口、规划和轨迹经过目标点时的到达判定；
不能验证机器人实际跟随速度绕障。若回放已越过某个目标，执行器也可能一直等不到到达。
第一次建议用下面不含拍照等待的请求。测试拍照等待时，可在等待期间手动暂停 bag，
发出继续信号后立即恢复，避免回放轨迹提前经过后续目标。

bag 测试结束、关闭 bag/定位/导航/执行器后，恢复实时驱动：

```bash
source /opt/ros/noetic/setup.bash
rosparam set /use_sim_time false
nohup bash /home/ysc/jy_cog/drivers/scripts/lidar_driver.sh livox > /tmp/x30_live_lidar.log 2>&1 < /dev/null &
nohup bash /home/ysc/jy_cog/drivers/scripts/imu_driver.sh > /tmp/x30_live_imu.log 2>&1 < /dev/null &
```

仅检查并生成启动命令，不运行节点或修改 `/use_sim_time`：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/start_x30_task_flow.sh --live --prepare-only
```

### 手动开启/停止定位（单独调试）

正常任务流程由执行器自动发送启停指令。下列手动命令保留用于独立调试，
之后收到有效任务规划仍会按任务起始充电桩位姿重启。

`/dog/need_odom` 使用 `nav_msgs/Odometry`。`child_frame_id` 指定地图 ID，定位读取
`/home/ysc/x30_ws/maps/<地图ID>/prior_map.pcd`，并将初始位姿写入同目录 `init_pose.yaml`。
导航同时读取该目录下的 `map.pcd`（障碍物）和 `ground.pcd`（地面）。三个 PCD 都须事先准备好，坐标系一致。
现有测试地图 ID 为 `x30_dlio`，初始位置和姿态沿用原定位配置：

```bash
source /opt/ros/noetic/setup.bash
rostopic pub -1 /dog/need_odom nav_msgs/Odometry '{header: {stamp: now, frame_id: "start_loc"}, child_frame_id: "x30_dlio", pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}'
```

查看状态：

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/localization_status
```

`RUNNING` 表示进程启动，持续定位结果还需要雷达/IMU 输入。停止定位：

```bash
source /opt/ros/noetic/setup.bash
rostopic pub -1 /dog/need_odom nav_msgs/Odometry '{header: {stamp: now, frame_id: "stop_loc"}, child_frame_id: ""}'
```

bag 暂停时也能启停。`stop_loc` 会先取消当前任务、停止导航，再停止定位，两个监听节点继续等待。
切换地图会清除旧执行许可和地面缓存，需重新下发任务。任务的 `deviceMapId`、图中 `map_id`
及规划结果 `map_id` 必须与当前选择一致；现有示例统一为 `x30_dlio`。

查看导航地图状态（`RUNNING` 表示新地图已加载，自检仍需要定位数据）：

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/navigation_status
```

完整说明见 [定位启停文档](x30_localization_control.md)。

## 2. 在下发前打开观察终端

可以用独立脚本一次打开下面的观察话题。在 106 桌面执行：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/watch_x30_task_topics.sh
```

一个 Terminator 窗口分成 13 个子终端，分别监听定位启停、定位状态、导航地图状态、请求、规划结果、自检反馈、执行进度、
任务起止、抓图请求、剩余任务、开始执行信号、拍照继续信号，以及 `/dddmr_cmd_vel_test`。
每个分屏顶部显示具体话题；每个话题另存一份日志到启动时打印的 `/tmp/x30_task_watch.*` 目录。

同时观察云台的命令、状态、到位结果（共 16 个子终端）：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/watch_x30_task_topics.sh --with-ptz
```

实机导航使用 `--motion` 时，将观察的速度话题切换为 `/cmd_vel`：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/watch_x30_task_topics.sh --with-ptz --cmd-vel-topic /cmd_vel
```

观察脚本只订阅消息，不启动定位/导航/云台，不发布任务或许可，不更改模拟时间，也不控制 bag。
先等待各分屏初始化，再在另一个终端下发任务；关闭这个观察窗口即可停止监听，机器人节点继续运行。
若某话题还没有发布者，其分屏会等待；bag 暂停时可能出现模拟时间提示，保持当前设置即可。

以下每条 `echo` 是持续监听命令，在不同终端执行，Ctrl+C 结束。
反馈和抓图请求不会替你永久保存，建议先监听再下发。

### `/dog/task_req`：输入任务请求，String 内装 JSON

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/task_req
```

`echo` 只监听，不发送请求。若出现 `no messages received and simulated time is active`，
先另开终端按第 3 节发布请求；bag 初始暂停、尚无人发布请求时出现此提示不代表通信故障。
可用 `rostopic info /dog/task_req` 查看发布者。bag 测试保持 `/use_sim_time=true`。

### `/dog/task_plan`：任务规划结果

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/task_plan
```

应包含 `plan_id`、`request`、`success: true`、`task`，其中 `task.seqs` 为规划顺序。
执行器随后依次报告 `MAP_STOPPING`、`MAP_STARTING`、`MAP_READY`，再进行自检。
规划失败、初始位姿无效或当前正在执行任务时，不重启定位和导航。

### `/dog/task_req_fdb`：执行器自检反馈

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/task_req_fdb
```

只有收到字面值 `success` 才进入待执行状态；其他内容是失败原因。
规划成功并不等于执行器自检已经通过。

### `/task_executor/status`：详细执行状态与到点信息

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /task_executor/status
```

正常顺序包括 `READY → RUNNING → NAVIGATING → NAV_ACCEPTED → NAV_PROGRESS → NAV_REACHED`；
每个子任务全部动作完成后有 `SUBTASK_COMPLETED`，节点全部动作完成后有 `NODE_COMPLETED`，
整个任务结束后有 `SUCCEEDED`。
`NAV_PROGRESS` 包含距离、航向误差和底层导航状态。`FAILED`、`PRECHECK_FAILED` 的
`message` 说明失败原因。`NAV_REACHED` 表示导航 Action 确认成功。

### `/dog/task_status`：任务开始/结束

每次实际任务结束（正常完成、取消或运行失败）发布 `task end` 后，执行器会再向
`/dog/need_odom` 发布一次 `stop_loc`，自动停止导航和定位。
控制监听节点和任务后端保持运行，下一次有效规划会重新启动对应地图。

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/task_status
```

实际开始发送 `task start`，正常结束、失败或取消发送 `task end`。
是否成功仍以 `/task_executor/status` 为准。

### `/dog/continue_exec_query`：给拍照程序的点位 ID

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/continue_exec_query
```

示例任务分别发送子任务 ID 字符串 `wait_bag_node_1`、`wait_bag_node_2`，不是 JSON。

### `/dog/unfinished_task_req`：失败/取消后的剩余任务

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/unfinished_task_req
```

格式为原始后端完整 JSON，保留 `taskId`、`missionId`，其中 `data.task_seqs`
只保留未完成的子任务 ID；正常成功不会发布该消息。一个子任务的全部动作成功后才算完成。

### 速度输出

默认测试模式及 bag 模式：

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dddmr_cmd_vel_test
```

`--live --motion` 模式：

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /cmd_vel
```

## 3. 第一步：向 `/dog/task_req` 发布完整请求

附带三个完整输入 JSON，位置来自之前在当前地图上录制的 bag 打点：

| 文件（位于 `src/x30_task_executor/examples/`） | 动作 |
|---|---|
| `task_request_bag.json` | 两个巡检点各等待 0.1 秒，无云台、无外部信号等待 |
| `task_request_bag_capture.json` | 两个巡检点各发送抓图请求，等待手动继续 |
| `task_request_bag_ptz.json` | 每点先执行云台 GOTO 并等到位，再抓图并等手动继续 |

这三个文件都是 **实际后端 `REQUEST / device.task.issue.route` 输入包**，不是 `generated_task.json`。
外层 `data` 包含 `taskId/missionId/deviceMapId` 和起终点，`data.data` 为 data_gen 图，
`data.task_seqs` 选择子任务 ID `wait_bag_node_1`、`wait_bag_node_2`，每个子任务就是一个巡检点位。
规划结果只包含选中的子任务，不会执行同一节点下其他未选中的子任务。
节点访问顺序由原有 TSP 优化，不要求与输入列表顺序相同；执行器按规划后的 `task.seqs` 执行。
这些坐标对应当前 `x30_dlio` 地图；实机行走前换成自己在同一地图中记录的任务。

普通节点使用 `pos=[x,y,z]` 和 `q=[qw,qx,qy,qz]`；叶节点同样使用 `q` 作为机器狗姿态。
任务生成器保留完整 `q`，执行器归一化后直接发送给 `/p2p_move_base` 的目标姿态，
不会先转为 yaw 再重建姿态。位置仍先投影到地面。
X30 配置已启用 `p2p_move_base.allow_goal_roll_pitch`，允许完整机身姿态作为目标。
只有缺少 `q` 的旧文件才回退读取 `yaw`；长度错误、零四元数或非有限数值会被拒绝。

先测试不含云台和抓图等待的版本，直接复制完整命令：

```bash
source /opt/ros/noetic/setup.bash
rostopic pub --once /dog/task_req std_msgs/String "$(python3 - <<'PY'
import json
from pathlib import Path
request = json.loads(Path('/home/ysc/x30_ws/dddmr_navigation/src/x30_task_executor/examples/task_request_bag.json').read_text())
print(json.dumps({'data': json.dumps(request, ensure_ascii=False)}, ensure_ascii=False))
PY
)"
```

测试拍照交互，改发下面完整命令（应在当前任务结束或取消后操作）：

```bash
source /opt/ros/noetic/setup.bash
rostopic pub --once /dog/task_req std_msgs/String "$(python3 - <<'PY'
import json
from pathlib import Path
request = json.loads(Path('/home/ysc/x30_ws/dddmr_navigation/src/x30_task_executor/examples/task_request_bag_capture.json').read_text())
print(json.dumps({'data': json.dumps(request, ensure_ascii=False)}, ensure_ascii=False))
PY
)"
```

需要真实云台时，先用 `--with-ptz` 启动，再发：

```bash
source /opt/ros/noetic/setup.bash
rostopic pub --once /dog/task_req std_msgs/String "$(python3 - <<'PY'
import json
from pathlib import Path
request = json.loads(Path('/home/ysc/x30_ws/dddmr_navigation/src/x30_task_executor/examples/task_request_bag_ptz.json').read_text())
print(json.dumps({'data': json.dumps(request, ensure_ascii=False)}, ensure_ascii=False))
PY
)"
```

该云台示例为相对机身 yaw：第一个点 0°、第二个点 15°，pitch=0°、zoom=1。
每个云台子任务为 `3 → 1 → 2 → 3`：先调整云台并等待到位（`need_wait=true`），
等待 1 秒，通知拍照并等待 `/dog/continue_exec`，最后复位 `yaw=0°、pitch=0°`、
zoom=1（`need_wait=false`），发送复位指令后继续。任务 yaw、pitch 均不取反；
负 yaw 仅转换为设备 `0～360°` 范围内的等价角度。
如要自行替换输入，仅修改命令中的绝对 JSON 路径。
不得向 `/dog/task_req` 直接发送规划结果；也不需要手动向 `/dog/task_plan` 发消息。

## 4. 第二步：自检通过后发布 `/dog/task_exec`

收到 `/dog/task_req_fdb` 的 `success` 后执行一次：

```bash
source /opt/ros/noetic/setup.bash
rostopic pub --once /dog/task_exec std_msgs/Empty '{}'
```

此时才发送首个导航目标，目标会先投影到 `/mapground` 的地面点。
提前发执行信号不会保留；执行过程中重复发也不会再启动一个任务。
收到许可后会再次检查定位等接口，因此长时间等待后应确保定位仍持续更新。

## 5. 第三步：收到抓图请求后回复 `/dog/continue_exec`

仅包含 `type=2` 动作的任务需要这一条。状态出现 `WAITING_FOR_SIGNAL`，且
`/dog/continue_exec_query` 发出当前点位 ID 后，模拟拍照完成：

```bash
source /opt/ros/noetic/setup.bash
rostopic pub --once /dog/continue_exec std_msgs/Empty '{}'
```

每个抓图请求各回复一次。不要提前发布或持续高频发布；提前收到的许可会被忽略。
这个信号只释放抓图等待，不能替代云台到位消息。
真实拍照程序已经自动回复时，无需再手动回复。

## 6. 云台相关的完整命令

观察执行器发出的 GOTO 指令：

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/ptz_cmd
```

观察云台反馈（应有 `available: true` 的 JSON 数据）：

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/ptz_status
```

观察到位结果（执行器等待匹配目标且 `state=OK`）：

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /dog/ptz_result
```

以下为**任务未执行时**的云台单独接口测试，会让真实云台移动：

```bash
source /opt/ros/noetic/setup.bash
rostopic pub --once /dog/ptz_cmd std_msgs/String 'data: "{\"type\":\"GOTO\",\"data\":{\"pan\":15.0,\"tilt\":0.0,\"zoom\":1.0,\"timeout\":30}}"'
```

单独停止云台：

```bash
source /opt/ros/noetic/setup.bash
rostopic pub --once /dog/ptz_cmd std_msgs/String 'data: "{\"type\":\"STOP\"}"'
```

`/dog/ptz_status` 和 `/dog/ptz_result` 由真实云台节点发布，整流程测试无需手动伪造。
实机模式脚本设置 `/use_sim_time=false`；bag 模式为 true，暂停 bag 也会影响原云台节点的
ROS 定时状态发布，云台完整测试优先用实时数据。

## 7. 取消与剩余任务测试

等待第一个或第二个抓图请求时，取消最容易观察剩余任务。取消是 ROS2 服务，
直接在宿主机复制以下完整命令即可：

```bash
docker exec -e ROS_DOMAIN_ID=0 -e ROS_LOCALHOST_ONLY=0 \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  dddmr_humble_dev bash -c '
source /opt/ros/humble/setup.bash
source /root/dddmr_navigation/install/setup.bash
ros2 service call /task_executor/cancel std_srvs/srv/Trigger "{}"
'
```

检查 `/task_executor/status` 的取消结果、`/dog/task_status` 的 `task end`、
`/dog/unfinished_task_req` 的剩余请求。
在第一个点抓图等待时取消，两个子任务都未完成；第一个点全部动作已完成，
第二个点等待时取消，则 `data.task_seqs` 剩余 `wait_bag_node_2`。
取消服务不是硬件急停；导航取消未确认会明确报告，并拒绝继续接收任务。

将一次收到的剩余请求保存为可再次发送的 JSON（先运行本命令，再取消）：

```bash
source /opt/ros/noetic/setup.bash
python3 - <<'PY'
import json, rospy
from pathlib import Path
from std_msgs.msg import String
rospy.init_node('save_x30_unfinished_request', anonymous=True)
message = rospy.wait_for_message('/dog/unfinished_task_req', String)
path = Path('/home/ysc/x30_ws/task_gen_ws/data/unfinished_task_request.json')
path.parent.mkdir(parents=True, exist_ok=True)
path.write_text(json.dumps(json.loads(message.data), ensure_ascii=False, indent=2) + '\n')
print(path)
PY
```

取消完成且定位仍有效时，再次下发剩余请求：

```bash
source /opt/ros/noetic/setup.bash
rostopic pub --once /dog/task_req std_msgs/String "$(python3 - <<'PY'
import json
from pathlib import Path
request = json.loads(Path('/home/ysc/x30_ws/task_gen_ws/data/unfinished_task_request.json').read_text())
print(json.dumps({'data': json.dumps(request, ensure_ascii=False)}, ensure_ascii=False))
PY
)"
```

重新收到 `success` 后，仍需再发送第 4 节的 `/dog/task_exec`。

## 8. 定位/桥接排查命令

```bash
source /opt/ros/noetic/setup.bash
rostopic hz /lidar_points
```

```bash
source /opt/ros/noetic/setup.bash
rostopic hz /imu/data
```

```bash
source /opt/ros/noetic/setup.bash
rostopic echo -n 1 /odom
```

检查 ROS2 地面云和导航 Action：

```bash
docker exec -e ROS_DOMAIN_ID=0 -e ROS_LOCALHOST_ONLY=0 \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  dddmr_humble_dev bash -c '
source /opt/ros/humble/setup.bash
source /root/dddmr_navigation/install/setup.bash
ros2 topic info /mapground
ros2 action info /p2p_move_base
'
```

检查定位 TF：

```bash
docker exec -it -e ROS_DOMAIN_ID=0 -e ROS_LOCALHOST_ONLY=0 \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  dddmr_humble_dev bash -c '
source /opt/ros/humble/setup.bash
source /root/dddmr_navigation/install/setup.bash
ros2 run tf2_ros tf2_echo map base_link
'
```

`/dog/task_req` 有消息但没有 `/dog/task_plan`，先检查任务规划分屏日志；
有规划结果但没有自检反馈，检查执行器是否运行及 `ros1_bridge.service`：

```bash
systemctl status ros1_bridge.service --no-pager
```

`WAITING_FOR_SIGNAL` 需要拍照继续许可；`WAITING_FOR_PTZ` 需要真实云台到位反馈；
`NAV_PROGRESS` 一直没有 `NAV_REACHED` 则应检查导航距离、恢复状态和定位更新。
