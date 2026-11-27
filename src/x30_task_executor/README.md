# X30 任务文件执行器

`x30_task_executor` 是 ROS2 Humble Python 包，按 `task.seqs` 顺序执行导航和巡检动作。
文件模式直接读取 task_gen 保存的 JSON，不订阅 `/uav/task`；后端模式接收独立规划节点
发布的 `/dog/task_plan` JSON。导航直接调用 DDDMR 的 `/p2p_move_base` Action。

完整流程的一键分屏入口为 `scripts/start_x30_task_flow.sh`，支持实机数据和 bag。
逐话题的完整发布/监听命令见 [任务下发测试文档](../../docs/x30_task_flow_test.md)，
完整输入请求位于本包的 `examples/task_request_bag*.json`。

## 每次任务的统一日志

task_flow 自动启动 ROS1 `/x30_task_log_collector`，默认目录：

```text
/home/ysc/x30_ws/logs/<taskId>/<YYYYMMDD_HHMMSS_微秒>/
  task_executor.log          # 执行器 ROS 日志、状态和反馈
  localization.log          # 定位 ROS 日志和控制状态
  localization_console.log  # 定位进程完整控制台输出
  localization_ros/         # 原生 ROS1 日志
  navigation.log            # 导航 ROS 日志、控制台输出和控制状态
  all.log                   # 三个模块的汇总日志
  events.jsonl              # 结构化 ROS2 日志、执行状态和导航输出
  request.json              # 后端原始请求
  task_plan.json            # 原始规划响应，含失败原因或归一化结果
  task.json                 # 规划成功时的任务
  metadata.json             # 原始 taskId、plan_id、北京时间
```

同一个 taskId 的每份新规划各有一个时间戳目录，不覆盖旧记录；重复 plan_id 不重复建立目录。
文件模式用输入文件名作为父目录，每次执行仍新建时间戳目录。
路径中的不安全字符会转义并附加摘要，原始 taskId 保存在 metadata.json。
任务状态 `/task_executor/status` 的 `log_dir` 指向实际宿主机目录。

`executor.yaml` 中 `task_logging_enabled=true` 默认开启记录，`task_log_timeout=15` 是
等待记录节点确认建目录的墙钟超时。自检在确认日志可写后才启动定位、导航。
单独启动执行器时，需要先运行定位控制 launch（包含记录节点），或单独运行
`rosrun x30_localization_control task_log_collector.py`；记录根目录由该节点 `~log_root`
或定位控制 launch 的 `task_log_root` 设置。
日志通过标准 String 话题跨 ROS1/ROS2 桥接传递，容器不直接写宿主机目录。

支持两种文件内容：

```json
{"success": true, "task": {"map_id": "...", "leaves": [], "nodes": [], "edges": [], "seqs": []}}
```

也可以直接保存其中的 `task` 对象。上例中的数组仅展示结构，执行文件需要有效的
图对象和非空 `seqs`。`success:false` 的生成结果会被拒绝。

## 后端通信模式（接口文档第一部分）

在 106 主机启动定位、导航控制监听节点后运行（完整入口为 task_flow 脚本）：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/start_x30_task_executor.sh --backend
# 使用 bag 定位时追加 use_sim_time:=true。
```

该命令启动一个独立 ROS1 task_gen 节点（`/task_executor_task_gen`）和 ROS2 执行器，
该脚本本身不启动定位、导航控制监听节点、雷达、IMU或云台驱动。
执行器收到有效规划后会通过现有控制节点重启定位和导航。退出脚本会停止本次启动的进程。
`ros1_bridge.service` 必须已运行，标准 String/Empty 消息由现有桥接传递。
已运行的文件执行器应先关闭；后端模式不会自动执行 task_file。

```text
mqtt_relay → /dog/task_req → task_gen 规划节点
                                 ↓ /dog/task_plan（规划结果 JSON）
                           x30_task_executor
                                 ↓ /dog/task_req_fdb：success 或具体错误
mqtt_relay → /dog/task_exec（Empty）→ 开始执行
```

`/dog/task_req` 接收实际后端的完整 `REQUEST / device.task.issue.route` 包。
外层 `data` 是业务任务参数，`data.data` 放 data_gen 图；
**`data.task_seqs` 是待巡检的 `subTaskId`，对应 `nodes[].sub_tasks[].id`**。
一个 subTask 就是一个巡检点位。例如：

```json
{
  "msgId": "消息编号",
  "type": "REQUEST",
  "command": "device.task.issue.route",
  "data": {
    "taskId": "任务编号", "missionId": "后端子任务编号", "deviceMapId": "目标地图ID",
    "start_leaf_id": "起始充电桩叶节点ID", "end_leaf_id": "终点充电桩叶节点ID",
    "task_seqs": ["subTaskId"], "allow_end_at_start": false,
    "data": {"map_id": "地图ID", "desc": "", "leaves": [], "nodes": [], "edges": []}
  }
}
```

上述空数组仅示意结构；实际请求应填入完整记录图及有效 ID。
单独的 data_gen 图尚未选择任务，不能直接作为完整请求；已生成的
`generated_task.json` 则使用下文的文件模式。

`missionId` 原样作为业务标识保留，巡检点位选择以 `task_seqs` 为准。
`allow_end_at_start` 在未指定 `end_leaf_id` 时决定能否把起点充电桩列为终点候选；
指定终点时使用该终点。执行器到达叶节点只完成导航，不自动触发进出充电桩动作。

规划器保留现有 TSP 优化：将选中子任务所属的节点作为无序必经点，在起终点之间优化访问顺序，
执行器严格执行规划结果 `task.seqs`，不按输入列表硬排顺序。
同一节点下只保留 `task_seqs` 选中的子任务，未选中的子任务不执行。
多个子任务可以共用一次节点到达；其他节点可以作为途经点，不执行其巡检子任务。

支持已经去掉通信外壳的业务 `data` 对象。规划入口兼容 `max_val→max_vel`、
`n1_as_src_actions→n1_pre_actions`、`n2_as_src_action(s)→n2_pre_actions`；冲突字段会被拒绝。
图缺失 `map_id` 时使用 `deviceMapId`。任务中的 `deviceMapId`、图 `map_id`、规划结果
`map_id` 必须一致；执行器据此通过 `/dog/need_odom` 选择定位和导航地图。
业务请求可省略轨迹默认速度/加速度，由 `task_gen.yaml` 的 `route_default_max_vel/acc` 提供，默认均为 0.5。
旧 `type="for task"` 请求仍可用：`task_seq_type="node"` 明确选择节点，
未指定时自动识别节点 ID，其他情况兼容旧子任务 ID。

规划节点直接订阅请求，执行器不接收请求后再转发规划。
规划节点发布的 `/dog/task_plan`（`std_msgs/String`）为：

```json
{"plan_id":"每次规划唯一编号", "request": {"原始后端包":"..."}, "normalized_request":{"内部规划输入":"..."}, "success":true, "task": {"规划结果":"..."}}
```

失败时为 `success:false` 和 `err_msg`。原始请求用于回传未完成巡检点位；plan_id 用于
忽略重复规划结果。收到新的有效规划后，执行器先发送 `stop_loc`，等待旧导航、定位停止，
再发送 `start_loc`。地图采用任务的地图 ID，初始位置和姿态取原始请求中
`start_leaf_id` 对应叶节点的 `pos` 和 `q=[qw,qx,qy,qz]`；完整四元数转换为消息的 xyzw 字段，
初始位置不做地面投影。机器狗此时应实际位于该起始充电桩。
即使地图相同也创建新定位会话；重复 plan_id、失败规划和忙碌时拒绝的规划不会触发重启。
两套控制器都确认新地图运行后，执行器保存规划 JSON 快照，检查全部目标的地面投影、
动作和云台角度，检查近期 `/odom`、map→base_link TF、导航 Action，以及任务需要时的
云台订阅和近期 `/dog/ptz_status`。自检不会发送导航目标或云台动作。
重启失败、地图文件缺失、超时或定位未更新时不发执行许可。可用 `expected_map_id` 限制地图标识。
`restart_on_task_plan` 默认启用，`map_restart_timeout` 默认 120 秒，使用墙钟。
需要沿用手动 `start_loc` 的调试模式时，可在启动脚本后追加 `restart_on_task_plan:=false`；
文件模式不会自动重启定位、导航。

自检通过后仅发布字面值 `success`，等待 `/dog/task_exec`；提前到达的执行许可会被
忽略，不保留给后续任务。许可到达后再次检查地图及接口，防止长时间等待后定位失效。
忙碌时拒绝替换当前任务；新规划结果会使旧的待执行任务失效。

执行子任务中的 `type=2` 动作时，向 `/dog/continue_exec_query` 发布一个普通字符串
（默认子任务 ID，例如 `st_0`），供拍照程序抓图；不是包含点位字段的 JSON。
拍照程序向 `/dog/continue_exec` 发布 Empty 后继续。`capture_id_source` 可配置为
`node_id`、`node_name`、`sub_task_id` 或 `sub_task_name`，名称为空时退回对应 ID。
云台的 `need_wait=true` 等待 `/dog/ptz_result` 的匹配到位结果，与抓图许可分开处理。

实际执行开始和结束分别发布 `/dog/task_status` 的 `task start`、`task end`。
每次发布 `task end` 后，再向 `/dog/need_odom` 发布一次 `stop_loc`（`child_frame_id` 为空），
由控制节点停止导航和定位，保留控制监听节点。正常完成、取消和运行失败均执行此流程；
预览、自检失败或实际任务尚未开始时不发送 `task end`，也不触发这次停止。
执行器不在结束清理中阻塞等待控制器退出，避免与导航的地图清理确认互相等待。
文件模式同样在任务结束后发送停止指令，再次运行前需重新启动定位和导航；
后端模式收到下一份有效规划时会自动按该任务重新启动。
失败或通过 `/task_executor/cancel` 取消后，向 `/dog/unfinished_task_req` 发布原请求 JSON，
完整保留通信包、`taskId`、`missionId` 等字段，仅将 `data.task_seqs` 替换为未完成子任务列表。
一个子任务的全部动作成功后才算该巡检点位完成；同一节点内部分子任务完成时只回传其余项。
所有选中子任务完成但返程失败时列表可以为空。节点的全部选中子任务完成后报告 `NODE_COMPLETED`。
旧的显式节点 ID 模式仍按节点整体回传；无子任务的节点在确认到达后完成。
节点掉电或强制杀进程不保证能发送终态消息。

相关参数在 `config/executor.yaml`，包括 `selfcheck_timeout`、`odometry_timeout`、
`ptz_status_timeout`、`task_snapshot_dir` 和上述话题名称。原来的 `/uav/task_gen`、
`/uav/task` 默认接口保持可用，后端脚本仅对自己启动的 task_gen 做话题 remap。

## 文件模式启动

在 106 上，先运行现有定位和导航，需要云台动作时再运行云台控制节点。文件模式只启动执行器自身。

先预览地面投影和执行顺序：

```bash
cd /home/ysc/x30_ws/dddmr_navigation
bash scripts/start_x30_task_executor.sh /绝对路径/generated_task.json --preview
```

预览会加载真实地面点云，发布计划，不发送导航目标、云台命令，也不等待巡检信号。
预览结束后按 Ctrl+C 关闭该执行器。

执行任务：

```bash
bash scripts/start_x30_task_executor.sh /绝对路径/generated_task.json
```

脚本将文件复制为 `/tmp` 中的快照，再在 `dddmr_humble_dev` 中运行 ROS2 节点。
快照保留供状态追溯和再次执行。可通过环境变量 `NAV_CONTAINER`、`ROS2_WS`、
`ROS_DOMAIN_ID` 覆盖容器、容器内工作空间和 ROS 域。

直接在已 source Humble 和导航工作空间的容器终端运行：

```bash
ros2 launch x30_task_executor task_executor.launch.py \
  task_file:=/tmp/generated_task.json
```

bag 模式可追加 `use_sim_time:=true`。等待、超时和取消使用墙钟，暂停 bag 不会冻结
执行器的服务与超时处理。执行器不设置 ROS1 的全局 `/use_sim_time`。

运行终端和 `/task_executor/status` 会报告当前步骤编号以及导航状态：
`NAVIGATING` 表示发送目标，`NAV_ACCEPTED` 表示导航接受目标，
`NAV_PROGRESS` 每两秒显示水平距离 `xy_error`（米）、航向误差 `yaw_error`（弧度）
以及底层导航状态（例如 `d_recovery_waitdone` 表示正在恢复）。
只有收到导航 Action 的成功结果才报告 `NAV_REACHED`；
全部步骤完成后报告 `SUCCEEDED Task complete`。等待期间没有 `NAV_REACHED`
表示尚未确认到点，失败会显示 `FAILED` 和原因。

## 地面投影与朝向

读取 `/mapground`，在目标 XY 周围建立地面候选集合，用记录高度减去
`body_height` 得到预期地面高度，以此选择实际地面点。该点的 XYZ 会作为导航目标，
因此 XY 可能发生搜索半径内的小幅吸附。多层地面通过高度窗口区分。

- `global_frame`：任务位置和地面点云的坐标系，默认 `map`。
- `body_height`：记录点相对地面的大致高度，默认 `0.5 m`。
- `ground_radius`：最大 XY 搜索半径，默认 `0.6 m`。
- `ground_max_height_error`：候选相对预期地面高度的最大误差，默认 `0.75 m`。
- `ground_max_above_source`：允许地面点高于记录点的余量，默认 `0.1 m`。

所有记录目标点在发送首个导航目标之前完成投影。空地面云、错误坐标系、局部无
地面点或高度不匹配都会导致失败；不使用固定 `z=0` 或远处点作为兜底。

端点使用 `nodes/leaves` 中的原始 `pos`，避免再次使用生成器给叶节点路径端点
添加的 `take_off_height`。起终点、巡检节点和引导点均投影到地面。
普通节点和叶节点的 `q=[qw,qx,qy,qz]` 校验并归一化后，直接填入
`/p2p_move_base` 的目标姿态，保留 roll/pitch；不经过 yaw 重建四元数。
X30 导航配置启用 `p2p_move_base.allow_goal_roll_pitch=true`，允许记录中的机身倾斜，
仍拒绝非有限数值和接近零的四元数；其他导航配置默认保留原有的竖直 Z 轴要求。
内部 yaw 只用于航向误差、状态展示和动作参考方向。`q` 存在时优先于旧 `yaw`，
无效 `q` 会在执行前拒绝；仅缺失 `q` 的旧文件才兼容 `yaw`，两者均缺失时按旧格式使用零航向。
路径中间引导点只有 XYZ，目标朝向继续按边的方向/朝向设置生成。
底层导航的到点/航向容差仍由 DDDMR 配置决定。
文件中的 `map_id` 不是坐标系名，也不会自动加载地图；
默认配置启用 `require_map_session=true`：任务与当前定位/导航地图 ID、加载会话必须对应。
地图目录统一为 `/home/ysc/x30_ws/maps/<map_id>/`，定位读取 `prior_map.pcd`，
导航读取 `map.pcd` 和 `ground.pcd`。导航地面点云使用本次加载的专用话题匹配当前会话，旧缓存不能
覆盖新地图。切换/停止地图会取消任务并使旧自检许可失效，需要重新下发任务。
`expected_map_id` 仍可作为额外的固定地图限制。

新增 `/x30_navigation_control` 节点监听定位状态并重启对应导航 launch；
`/dog/navigation_status` 发布当前地图状态。`/task_executor/map_reset`（Trigger）
由地图控制器在切换前调用，等待任务取消完成并清除准备任务及缓存。

## 顺序与动作

`seq.type=0/1/2` 分别引用叶节点、巡检节点、路径边。边 ID 被当作完整字符串查找，
`edge_1|+,edge_2|+` 无需拆开。合并边中的中间路径点仍依次导航，已由相邻端点 seq
负责的位置不重复发送。巡检节点先到点并对齐其 yaw，再执行 `sub_tasks.actions`。

动作支持：

| action.type | 行为 |
|---|---|
| 0 | 在当前位置发送航向目标；`yaw_ref=1` 为地图方向，`0` 为入场路径切线方向加偏角；仅支持最短角旋转 |
| 1 | 按 `duration` 等待，可取消 |
| 2 | 发布 `WAITING_FOR_SIGNAL`，等待匹配的继续令牌 |
| 3 | 按任务角度发送云台 `GOTO`；`need_wait=true` 时等待匹配的到位结果，`false` 时发送后继续 |

云台 yaw、pitch 当前均不取反；`ptz_pan_sign=1`、`ptz_tilt_sign=1`，与
`task_gen_ws/src/x30_task_gen/config/data_gen.yaml` 保持一致。任务 pitch 为 `-20°`
就发送 `tilt=-20°`。相对机身 yaw 只按设备范围表示为 `0..360°`，例如 `-30°`
等价于 `pan=330°`，方向不反转；旧世界朝向动作使用当前 `map → base_link` TF 换算。

打点生成的巡检子任务为 `3 → 1 → 2 → 3`：先转到记录角度并等待到位
（`need_wait=true`），定时等待，发抓图请求并等待继续信号，最后复位到相对机身
`cam_yaw_deg=361`、`cam_pitch_deg=91`、`cam_zoom_ratio=1`（`need_wait=false`），
执行器识别这对复位标记后发送 `pan=0`、`tilt=0`。
复位指令发出后即可执行下一步骤，不等 `/dog/ptz_result`。执行器按 JSON 中的动作
和 `need_wait` 执行，不在任意输入子任务末尾自动补动作。
复位标记必须成对填写 `361/91`；单独的水平角 `361` 或俯仰角 `91` 会被拒绝。
该复位目标固定为云台 `0/0`，不叠加机器人朝向或角度标定偏置；变焦仍按动作中的倍率执行。
`181°` 继续表示实际水平角，最终发送 `pan=181°`。
普通水平角接受 `[-180°,360°]`、俯仰角接受 `[-90°,90°]`，规划入口会把大于 180° 的
普通水平角转为等价负角；明确的 `0/0` 角度动作也仍可执行。
仅在本任务曾发送云台命令后，取消/失败才发送云台 `STOP`。

云台沿用 `/dog/ptz_cmd`、`/dog/ptz_result` 的现有 String JSON 协议，未修改云台
控制节点。当前云台节点在 ROS1 中，因此这两个话题仍需由现有桥接接入 ROS2；
任务文件本身不依赖桥接。

目前支持生成任务中的 `type=0` 路径边。`type=1` 多项式轨迹、未解析的双向边、
强制顺/逆时针转向以及正数的逐边/逐动作速度约束会在执行前明确拒绝，避免用
另一种运动方式代替。导航速度使用现有 DDDMR 配置。边的出发端 pre_actions
在进入该边之前执行。

## 状态、继续和取消

以下命令在已 source ROS2 的容器终端执行。

```bash
ros2 topic echo /task_executor/status
ros2 topic echo /task_executor/preview
```

状态包含 `execution_id`、`task_file`、`step_index`、`total_steps`、`dry_run`，
以及导航目标、动作标签或错误原因。

遇到 `WAITING_FOR_SIGNAL` 时，将状态中的 `wait_id` 原样回传：

按《机器狗-通信接口文档》第一部分，也可发布 `/dog/continue_exec`
（`std_msgs/Empty`）释放当前等待。执行器只在当前动作处于等待窗口时接收此信号，
不会将提前收到的许可保存给后续动作。Empty 本身不含任务编号，发送端应针对当前
等待逐次回复。

```bash
ros2 topic pub --once /dog/continue_exec std_msgs/msg/Empty '{}'
```

实际执行开始和结束会向 `/dog/task_status`（`std_msgs/String`）分别发布
`task start` 和 `task end`；取消、失败也会结束本次执行，并由
`/task_executor/status` 提供具体原因。预览不发布这两个执行信号。
`SUBTASK_COMPLETED` 仅在一个子任务的最后一个动作成功返回后发布。

原有带令牌的本地调试接口继续可用：

```bash
ros2 topic pub --once /task_executor/continue std_msgs/msg/String \
  'data: "{\"wait_id\":\"这里填当前wait_id\"}"'
```

也可附加 `execution_id`。错误或过期令牌不会释放当前等待。
`signal_timeout=0` 表示一直等待至收到令牌或取消。

取消当前任务：

```bash
ros2 service call /task_executor/cancel std_srvs/srv/Trigger '{}'
```

导航失败、拒绝、超时或云台失败时停止后续步骤；主动取消会取消本任务持有的导航
目标。若导航取消未得到确认，状态为 `CANCEL_UNCONFIRMED`，或失败状态中的
`navigation_cancel_confirmed=false`；此时拒绝新任务，需要检查导航状态后重启
执行器。执行器不直接发布 `/cmd_vel`。

完成后再次执行同一文件，或在空闲时改文件后执行：

```bash
ros2 param set /x30_task_executor task_file /容器内/新任务.json
ros2 service call /task_executor/start std_srvs/srv/Trigger '{}'
```

活跃任务期间拒绝重复启动和参数变更。修改其余运行配置后需重启节点。

## 编译与测试

`test/test_backend.py` 验证规划结果接收、自检/许可分离、抓图信号、重复结果、
失败和取消后的剩余任务，以及许可延迟后的接口重检；测试使用隔离 ROS 域和模拟机器人。


容器内：

```bash
source /opt/ros/humble/setup.bash
source /root/dddmr_navigation/install/setup.bash
cd /root/dddmr_navigation
colcon build --packages-select x30_task_executor --symlink-install
```

独立的手动测试启动脚本已清理，包内回归测试源码保留。
在已 source ROS2 和导航工作空间的容器终端运行：

```bash
env ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 python3 -m unittest discover \
  -s /root/dddmr_navigation/src/x30_task_executor/test -p test_core.py -v
env ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 python3 \
  /root/dddmr_navigation/src/x30_task_executor/test/test_integration.py
```

测试使用独立 ROS 域 91、模拟导航 Action 和模拟云台接口，检查文件读取、地面投影、
顺序、航向、继续令牌、失败、超时、取消和冻结时钟。不会向实机接口发送测试目标。
