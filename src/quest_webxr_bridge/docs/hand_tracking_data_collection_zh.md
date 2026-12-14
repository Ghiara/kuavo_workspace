# Quest WebXR 手模数采操作流程

本文是 `quest_webxr_bridge` 的唯一推荐操作入口，覆盖仿真链路验证、真机数采、
启动/终止手势、标准 rosbag 录制和录后校验。桥接层只调用 Kuavo 已有 ROS 接口，
不修改 Kuavo 控制器、IK、消息或硬件驱动。

## 单手模式（left / right）

仿真 `quest_webxr_bridge.launch` 和真机 `quest_webxr_real.launch` 均支持
`teleop_side:=left|right|both`，默认 `both`。下文原有的双手操作步骤适用于 `both`；
单手模式按本节替换人手跟踪和手势要求。仿真单手模式使用默认的
`quest_compatible_ik:=true`，不要切换到不经过输出适配器的旧 IK 路径。

以右手为例，基础系统需为 v49 上半身控制：`ROBOT_VERSION=49`，启动基础 launch 时保留
`only_half_up_body:=true with_ik:=false with_mm_ik:=false vr_remote_control:=false`。
基础系统已运行后，在桥接终端执行：

```bash
cd /home/kuavo/bowang/kuavo-ros-opensource-1.3.3-webxr
source devel/setup.bash
source .venv-webxr/bin/activate
export ROBOT_VERSION=49
# 仿真：等待右手启动手势，不会因启动进程直接运行机械臂准备动作。
roslaunch quest_webxr_bridge quest_webxr_bridge.launch \
  teleop_side:=right cert_file:=/path/to/cert.pem key_file:=/path/to/key.pem \
  enable_output:=false start_ik:=true quest_compatible_ik:=true
```

真机先按[安装说明](../INSTALL_zh.md)完成环境配置和现场姿态审核，再使用
[现场启动命令](head_camera_preview_zh.md)并将 `teleop_side` 改为 `right`。
首次联调保持两个真机运动许可为 `false`。

`left` / `both` 只需替换 `teleop_side`。这是进程启动参数，运行期间不动态换侧。
状态话题分别是 `/quest_webxr_kuavo_bridge/status`（仿真）和
`/quest_webxr_real/quest_webxr_kuavo_bridge/status`（真机），都显示 `teleop_side`。
桥接与适配器的选侧必须一致，否则进入 `TELEOP_SIDE_MISMATCH` 保持状态。

右手模式完整操作：

1. 左手可全程放下或离开视野。只要求右手和头显有效跟踪。
2. 右手张开、掌心向上保持 5 秒，然后释放手势 1 秒。机器人**双臂**执行 T → T_BENT → L。
3. 只用右手对齐机器人右侧 L 姿态，保持右手和头显稳定，完成标定和 IK 接管检查。
4. 右臂和右侧灵巧手跟随右手；左臂关节目标保持在自动动作结束后的反馈参考，左手保持中性张开。
5. 右手做“6”（拇指和小指伸展，中间三指弯曲），手腕静止保持 3 秒暂停。握拳和普通捏取不会暂停。
6. 暂停后可选择：右手张开、掌心向上 5 秒再释放，双臂回 L 并重新标定；或右手捏合 2 秒、释放 1 秒、
   再静止做“6”3 秒，双臂执行 L → T_BENT → T → HOME 并切换模式 1 完全退出。
7. LIMIT/低速恢复期间，右手静止做“6”3 秒可中止恢复并暂停。

“6”确认期间机械臂保持反馈姿态，停止更新手指。松开会取消暂停确认，沿原有标定锚点通过低速恢复继续控制。
静止容差默认 2.5 cm / 0.20 rad，相对倒计时起始姿态计算，超出会重新计时，追踪丢失会清零。
几何识别阈值配置为 `six_extended_ratio`、`six_folded_ratio`、`six_thumb_spread`，
静止容差为 `gesture_still_position_m`、`gesture_still_rotation_rad`，需要结合 Quest 实际识别效果调整。
本次实现未进行头显、MuJoCo 或真机运动实测，未修改真机姿态、运动解锁默认值或关节保护参数。

## 1. 先确认边界

- 不要同时启动 `load_kuavo_mujoco_sim_with_vr.launch`、
  `load_kuavo_real_with_vr.launch`、`launch_quest3_ik.launch`、
  `quest3_node.py` 或其他 Quest3 遥操作节点。
- 启动 Kuavo 基础系统时必须传 `with_ik:=false`。基础 launch 默认值为 `true`，
  不覆盖会同时启动 `arms_ik_node` 和桥接使用的 `ik_ros_uni.py`，造成两个 IK
  节点竞争 `/kuavo_arm_traj`。
- 两个桥接入口均使用 `start_ik:=true`。仿真入口同时保留 `quest_compatible_ik:=true`，
  以使用与原始 Quest3 数采兼容的 `ik_ros_uni.py` 输出链路。
- 手臂模式切换由桥接状态机唯一管理；`ik_ros_uni.py` 固定使用 `--send_srv=0`，避免
  IK 首帧与自动对齐路径争抢模式。旧命令中的 `ik_send_srv:=1` 仍可被 launch 接受，
  但不会再把切模式权限交给 IK。
- 双手握拳 3 秒只进入暂停保持，不代表完全退出；真机操作时急停必须始终可用。

## 2. 一次性准备

以下命令均从 Kuavo 工作空间根目录执行。t7875 是共享主机，Python 依赖只安装到
工作空间自己的 `.venv-webxr`；不要使用 `sudo pip`、`pip --user`，也不要修改
`~/.bashrc`。`--system-site-packages` 用于让虚拟环境读取主机已有的 ROS Noetic
Python 包，但新安装的包仍只写入该虚拟环境。

```bash
cd /home/yuan/nuoxu/kuavo-ros-opensource-1.3.3-webxr

source /opt/ros/noetic/setup.bash
source installed/setup.bash

python3 -m venv --system-site-packages .venv-webxr
source .venv-webxr/bin/activate
export PIP_REQUIRE_VIRTUALENV=true
python -c "import sys; print(sys.executable); print(sys.prefix)"
python -m pip --version
python -m pip install -r src/manipulation_nodes/quest_webxr_bridge/requirements.txt
python -m pip install questionary rich
python -c "import rospy, numpy, vuer, questionary, rich; print('Python/ROS dependencies OK')"

catkin config -DCMAKE_ASM_COMPILER=/usr/bin/as -DCMAKE_BUILD_TYPE=Release
catkin build --dry-run
catkin build --jobs 2 --parallel-jobs 2
source /home/yuan/nuoxu/kuavo-ros-opensource-1.3.3-webxr/devel/setup.bash
```

这里不带任何包名的 `catkin build` 会编译工作空间内所有未被 `CATKIN_IGNORE` 排除的
包，而不是只编译桥接包。如果 `python3 -m venv` 报缺少 `python3-venv`，停止并联系
主机管理员安装系统包，不要自行使用 sudo。若 `catkin build --dry-run` 报系统依赖
缺失，也先记录缺失项并让管理员处理，不要直接执行 `rosdep install`。

Quest 浏览器通过局域网使用 WebXR 时必须访问 HTTPS。准备一组 Quest 浏览器信任的
证书和私钥，后续分别替换 `<CERT_PEM>`、`<KEY_PEM>`；不要把私钥提交进仓库。
确认 Quest 和机器人电脑在可互访网络中，TCP 8012 端口可达。

## 3. 仿真链路验证

仿真用于检查“头显识别 -> 手势门控 -> 坐标对齐 -> IK -> 仿真关节”的完整控制
链路。仿真录制仍选择与真机相同的 22 个标准话题；普通 MuJoCo 不提供相机及部分
硬件数据源，这些话题允许没有消息，但三路 WebXR 控制话题必须完整。这样的仿真包
用于验证控制链路，不能替代要求 22 个话题全部有数据的真机正式包。

终端 A，启动 MuJoCo 基础系统并关闭其内置 IK/VR 链路：

```bash
cd /home/yuan/nuoxu/kuavo-ros-opensource-1.3.3-webxr
source /home/yuan/nuoxu/kuavo-ros-opensource-1.3.3-webxr/devel/setup.bash
roslaunch humanoid_controllers load_kuavo_mujoco_sim.launch \
  only_half_up_body:=true \
  with_ik:=false with_mm_ik:=false vr_remote_control:=false
```

终端 B，先以手势门控关闭的状态启动桥接：

```bash
cd /home/yuan/nuoxu/kuavo-ros-opensource-1.3.3-webxr
source /home/yuan/nuoxu/kuavo-ros-opensource-1.3.3-webxr/devel/setup.bash
source .venv-webxr/bin/activate
roslaunch quest_webxr_bridge quest_webxr_bridge.launch \
  cert_file:="<CERT_PEM>" key_file:="<KEY_PEM>" \
  enable_output:=false start_ik:=true quest_compatible_ik:=true \
  ik_send_srv:=0
```

终端二启动后桥接会立即发布真机数采一致的头部初始命令 `[0, +25]` 度，即低头
25 度；这不依赖 `enable_head`，而 `enable_head:=false` 只关闭后续头显动态跟随。
在 Quest 浏览器
打开 `https://<机器人电脑IP>:8012`，允许手部追踪并进入沉浸模式。执行第 6 节的
启动手势后先完全释放掌心向上姿势，然后面向机器人前方、双手张开保持舒适中立位。
桥接会在稳定多帧窗口内将头显水平前方对齐到 `base_link +X`，使用 R6 位置和 R7
末端姿态建立标定；标定完成前机器人输出始终关闭。

终端 C，做静态运行前检查：

```bash
source /home/yuan/nuoxu/kuavo-ros-opensource-1.3.3-webxr/devel/setup.bash
rosnode list | grep -E 'quest_webxr_kuavo_bridge|ik_ros_uni|arms_ik_node|quest3_node'
rostopic info /kuavo_arm_traj
rostopic info /control_robot_hand_position
rostopic info /robot_head_motion_data
rostopic echo /quest_webxr_kuavo_bridge/status
rosrun tf tf_echo base_link zarm_l6_link
rosrun tf tf_echo base_link zarm_r6_link
rosrun tf tf_echo base_link zarm_l7_end_effector
rosrun tf tf_echo base_link zarm_r7_end_effector
```

预期只有一个 `ik_ros_uni`，不应出现 `arms_ik_node` 或 `quest3_node`；三个控制
话题各自只能有预期发布者。v49 两阶段 IK 的位置使用 R6、姿态使用 R7 末端，所有
数值均在 `base_link` 中表达。启动后先做小幅前后、左右、上下和腕部转动，确认轴向
一致，再测试手指和头部。

## 4. 真机完整数采

真机前先完成第 3 节。机器人置于已标定、站稳且周围无人的安全状态，操作员握住急停，
首次运动只做小幅低速动作。保留机器人现场要求的版本、网络和安全参数；下面只列出
本桥接必须覆盖的参数。

终端 A，按该机器人正常方式取得所需权限并启动基础系统：

```bash
cd /home/yuan/nuoxu/kuavo-ros-opensource-1.3.3-webxr
source /home/yuan/nuoxu/kuavo-ros-opensource-1.3.3-webxr/devel/setup.bash
roslaunch humanoid_controllers load_kuavo_real.launch \
  only_half_up_body:=true \
  with_ik:=false with_mm_ik:=false vr_remote_control:=false
```

不要关闭 Kuavo 原有的关节保护、限位或急停保护。若现场标准真机命令带有机器人版本
等参数，将它们原样追加，但仍需保留上面的三个覆盖值。

终端 B，启动机器人既有的相机、灵巧手和状态发布节点。正式包以
`/mnt/data1/kuavo_tum_data/task1_bottle_pick/vr_record_2026-06-02-14-59-53.bag`
为格式基准，而不是旧版 `record_topics.json` 中的单相机十话题配置。完整 profile
包含 22 个话题，其中相机话题为：

```text
/cam_h/color/camera_info
/cam_h/color/image_raw/compressed
/cam_h/color/metadata
/cam_h/depth/image_raw/compressed
/cam_l/color/camera_info
/cam_l/color/image_raw/compressed
/cam_l/color/metadata
/cam_l/depth/image_rect_raw/compressed
/cam_r/color/camera_info
/cam_r/color/image_raw/compressed
/cam_r/color/metadata
/cam_r/depth/image_rect_raw/compressed
```

另外还必须有 `/dexhand/state`、`/dexhand/touch_state`、
`/humanoid_controller/wbc_arm_eef_pose`、`/joint_cmd`、`/sensors_data_raw`、`/tf`、
`/tf_static` 和三路控制话题。可用以下命令核对；相机型号不同则在相机启动层 remap，
不要改变 WebXR 数据集 profile：

```bash
rostopic list | grep -E '^/(cam_[hlr]|dexhand|joint_cmd|sensors_data_raw|tf)'
rostopic hz /cam_h/color/image_raw/compressed
rostopic hz /cam_l/color/image_raw/compressed
rostopic hz /cam_r/color/image_raw/compressed
```

终端 C，按[现场启动命令](head_camera_preview_zh.md)启动 `quest_webxr_real.launch`，
并在 Quest 3 打开该页中的现场地址。检查节点、发布者、TF 和轴向时，通过
`/quest_webxr_real/quest_webxr_kuavo_bridge/status` 查看真机状态。正式数采用头显手势启用遥操。

## 5. 正式录包顺序

WebXR 使用桥接包内独立的 `scripts/rosbag_tool.py` 和 `config/record_topics.json`，不修改
原 Quest3 工具。仿真和真机都选择参考包中完全相同的 22 个话题名；录后校验时，
`sim-control` 要求三路 WebXR 控制话题必须有有效消息，允许仿真没有数据源的相机和
硬件话题为空，`task1-bottle-pick` 则严格要求 22 个话题全部有数据。
推荐顺序是“先开始 rosbag，再用手势启动动作”，这样启停事件两侧都有数据边界。

终端 D：

```bash
cd /root/kuavo_ws

export ROS_HOME=/root/kuavo_ws/.docker-runtime/ros
export ROS_LOG_DIR=/root/kuavo_ws/.docker-runtime/ros/log
export WEBXR_ROSBAG_DIR=/root/kuavo_ws/.docker-runtime/records

source /opt/ros/noetic/setup.bash
source /root/kuavo_ws/installed/setup.bash
source /root/kuavo_ws/devel/setup.bash

# 可选：先确认脚本将选择 22 个话题，但不创建 bag
python3 src/manipulation_nodes/quest_webxr_bridge/scripts/rosbag_tool.py \
  --action record --dry-run

# 正式进入与真机工具相同的录制/回放菜单，输入 1 开始录制
python3 src/manipulation_nodes/quest_webxr_bridge/scripts/rosbag_tool.py
```

1. 确认脚本打印的目标文件名和 22 个话题正确。
2. 在 Quest 中执行“双手张开、掌心向上保持 5 秒”，观察头显倒计时完成。
3. 完全释放掌心向上姿势。机器人会以 5 度/秒的受限关节速度依次执行
   `T -> T_BENT -> L`；HUD 显示自动动作时，人和物体都要离开机器人工作空间。
4. 到达 L 型后，按 HUD 提示用双手对齐机器人 L 型姿势；先经过 3 秒准备倒计时，再
   保持不动完成稳定标定。IK 首帧连续性检查通过后才进入 `ACTIVE`。
5. 动作结束时执行“双手握拳保持 3 秒”，系统进入暂停保持，不会直接回零。
6. 暂停后，掌心向上保持 5 秒可重新移动到 L 型并标定；若要完全结束，先双手
   拇指/食指捏合 2 秒、释放 1 秒，再双手握拳 3 秒确认。机器人随后按
   `L -> T_BENT -> T -> HOME` 返回并切换到模式 1。
7. 回到录包终端按 `Ctrl+C`，等待工具提示保存完成后再关闭桥接或机器人。

上述录包命令的保存目录为：

```text
/root/kuavo_ws/.docker-runtime/records/YYYY-MM-DD/vr_record_<时间戳>.bag
```

该目录位于本项目挂载工作区，对应宿主机目录
`/home/yuan/nuoxu/kuavo-ros-opensource-1.3.3-webxr/.docker-runtime/records`。rosbag 不会为
从未收到消息的话题创建 connection，因此仿真包中的空相机/硬件话题可能不会出现
在 `rosbag info` 中；`sim-control` 校验会明确报告并允许这些空话题，且不会伪造
传感器消息。真机 `task1-bottle-pick` 中缺少任一话题仍判定为不对齐。

## 6. 头显启动、终止手势与防误触

以下逻辑全部位于桥接层，参数写在 `config/default.yaml`，头显 HUD 会显示说明、状态
和实时倒计时：

- 启动：双手都被稳定识别，双手张开且掌心向上，连续保持 5 秒。
- 暂停：双手都被稳定识别，双手握拳，连续保持 3 秒。
- 必须先有 3 帧连续有效的双手追踪；缺任意一只手不会触发。
- 手势中断会取消连续计时；短暂追踪异常最多宽限 0.8 秒，异常本身不会触发命令。
- 每次触发后，原触发姿势必须连续释放 1 秒，并经过 2 秒冷却，才可再次触发。
- 启动手势释放后，WebXR 输出保持关闭；适配器先从真实反馈进入保持，唯一发布
  `/kuavo_arm_traj`，再依次执行 T、T_BENT、L。每段必须反馈新鲜、全部关节进入
  2 度误差并连续保持 1 秒才能继续；超时或跟随误差触发安全保持。模式切换优先使用
  `/arm_traj_change_mode`；若该服务在半身启动中不存在，只有在适配器已经用新鲜反馈
  连续发布保持目标后，才回退到 `/humanoid_change_arm_ctrl_mode`。
- 到达 L 后才采集稳定 1 秒的标定窗口。标定后的 IK 只求解不执行，连续通过关节
  首帧差检查后才平滑切入 `ACTIVE`。
- 到达 L 后先显示 3 秒对齐准备倒计时；追踪失效会重置该倒计时，避免操作者还没有
  对齐就开始采集正式标定窗口。
- 标定把头显水平前方映射到 `base_link +X`，并分别使用 R6 位置、R7 末端姿态。
- WebXR 实时手指跟随只在 `ACTIVE` 状态下由适配器发布；暂停和退出确认手势不会
  传给机器人手指。自动动作只允许发布固定的自然张手命令，不发布操作者的手势形状。
- `ACTIVE` 中发生可恢复的 IK 越限、跳变、目标过期或 WebXR 追踪异常时，机器人以
  真实反馈保持，手指关闭，但 WebXR 和 IK 继续影子解算。手位重新安全且连续稳定后，
  连续 5 个新安全报告直接从实测关节位置以 `5°/s`、`10°/s²` 动态低速跟随。恢复
  始终使用首次 L 型标定建立的人手/机器人锚点，不会在任务空间内重新锚定。操作者
  不必静止，可以继续平缓移动；试验阶段完全取消目标与实测关节之间原有的 `20°`
  距离门槛，只要目标持续满足关节包络、工作空间和 IK 稳定性检查，机器人就通过
  `5°/s`、`10°/s²` 限速器继续追赶。误差进入 `3°` 并稳定后自动恢复正常速度；不需要
  pinch，也不会因固定时间自动进入暂停。只有主动回到 L 型重新对齐和标定才会建立
  新锚点。原 `20°` 门槛暂以注释形式保留，待仿真认可后再删除或恢复。
- 恢复 HUD 寻找安全解时显示简短阻塞原因，连续安全报告满足后直接进入低速跟随，
  不要求额外静止倒计时；低速移动时显示实时最大关节误差。只有误差进入 `3°` 后的
  最终稳定窗口显示倒计时。
- LIMIT 中双手握拳 3 秒可主动放弃恢复并进入暂停。pinch 只在暂停状态用于完全退出，
  不承担恢复功能。
- 暂停后掌心向上 5 秒表示重新对齐；双手 pinch 2 秒、释放 1 秒、再握拳 3 秒是
  完全结束的双层确认，随后执行 L、T_BENT、T、HOME 反向安全路径。
- 暂停菜单内的掌心向上和 pinch 分别显示独立实时倒计时，且 pinch 优先、两者互斥，
  不会再由 `PAUSED_HOLD` 通用文案覆盖。自动回 L 以及完全退出的自动路径都会通过唯一
  手部输出适配器持续发送自然张手命令 `[0, 0, 0, 0, 0, 0]`，避免将暂停握拳或退出
  确认手势保留到 L 型或模式 1。
- HUD 状态包括等待启动、启动倒计时、L 型对齐倒计时、运行中、终止倒计时、追踪
  无效、可恢复安全限制、自动恢复、释放保护、冷却和硬安全故障。沉浸模式使用随
  头显的 3D 文本，页面还提供 DOM/2D 回退显示。完整中英文对照见
  [`headset_hud_zh.md`](headset_hud_zh.md)。

对应默认参数：

```yaml
enable_gesture_control: true
gesture_start_hold: 5.0
gesture_stop_hold: 3.0
gesture_release_hold: 1.0
gesture_cooldown: 2.0
gesture_valid_frames: 3
gesture_invalid_grace: 0.8
calibration_hold: 1.0
calibration_prepare_hold: 3.0
calibration_min_samples: 30
calibration_max_position_spread: 0.015
calibration_max_rotation_spread: 0.12
thumb_swap: true
enable_thumb_swing: true
thumb_aux_dynamic: true
thumb_aux_value: 100
finger_close_denominators:
  thumb: 0.6
  index: 0.8
  middle: 0.8
  ring: 0.9
  pinky: 0.8
neutral_hand_position: [0, 0, 0, 0, 0, 0]
auto_joint_velocity_deg_s: [5.0]
auto_joint_acceleration_deg_s2: [10.0]
ik_handoff_limit_deg: 12.0
recovery_valid_frames: 5
recovery_complete_hold_s: 0.75
recovery_envelope_margin_deg: 0.5
recovery_candidate_delta_deg: 3.0
recovery_max_projection_m: 0.002
recovery_complete_error_deg: 3.0
# recovery_dynamic_follow_error_deg: 20.0  # 试验阶段停用，原值保留待回滚
recovery_joint_velocity_deg_s: [5.0]
recovery_joint_acceleration_deg_s2: [10.0]
exit_pinch_hold: 2.0
exit_release_hold: 1.0
exit_fist_hold: 3.0
startup_head_pitch_deg: 25.0
```

默认 WebXR 模式下，两个拇指通道都实时跟踪，发布顺序为
`[thumb_MCP, thumb_CMC, index, middle, ring, pinky]`。`thumb_aux_value` 只在
`thumb_aux_dynamic: false` 时生效；该兼容模式用于复现参考包中第二通道恒为 `100` 的
控制值，不适合检查实时拇指姿态跟随。

两个 launch 均支持独立开关 `enable_thumb_swing:=true/false`，默认 `true` 保持
原来的映射。要关闭大拇指侧摆，在第三步原命令末尾追加：

```bash
  enable_thumb_swing:=false
```

使用默认 `thumb_swap: true` 时，左右手六通道输出变为
`[大拇指弯曲值, 0, 食指值, 中指值, 无名指值, 小指值]`。侧摆在滤波后严格固定为
`0`，大拇指弯曲/伸直及其他手指正常跟随；单手模式中，未选中手的中立指令也遵守
侧摆为零的限制。该开关设为 `false` 时优先于旧的固定 `thumb_aux_value` 兼容模式，
同时取消将侧摆量合并进弯曲量的旧逻辑。设为 `true` 时恢复原映射及旧兼容模式行为。
该参数在启动时读取，修改后需重启第三步，可与 `enable_head_camera:=true` 同时使用。

`finger_close_denominators` 只缩放拇指闭合和其余四指闭合，不修改拇指侧摆。
每路内部闭合量除以对应参数后裁剪到 `0～100`；设为 `1.0` 即恢复该手指的原始映射，
参数必须是大于零的有限数值。左右手共用同一组参数。

调参只修改桥接包的 `config/default.yaml`，不要修改 Kuavo 底层代码。手动应急关闭桥接
输出可以调用：

```bash
rosservice call /quest_webxr_kuavo_bridge/set_enabled "data: false"
```

该服务会切到适配器保持状态；真正危险状态仍使用机器人急停。

## 7. 录后校验

先检查包信息，再运行桥接层校验器：

```bash
rosbag info "<WEBXR_BAG>"
rosrun quest_webxr_bridge validate_rosbag_alignment.py "<WEBXR_BAG>" \
  --profile sim-control
```

有一份已验证的原始 Quest3 手柄包时，做严格对齐比较：

```bash
rosrun quest_webxr_bridge validate_rosbag_alignment.py "<WEBXR_BAG>" \
  --profile task1-bottle-pick \
  --reference /mnt/data1/kuavo_tum_data/task1_bottle_pick/vr_record_2026-06-02-14-59-53.bag
```

校验器按所选 profile 检查 ROS 类型和 MD5，并检查 14 个手臂关节的
`name/position/velocity/effort`、双手各 6 通道及头部 `[yaw, pitch]`。WebXR 控制格式
适配器将 arm/hand 配对发布，使数量一致且时间差保持在同一控制周期内。arm/hand
与参考包比较 100 Hz 时序；头部速率受 Quest 浏览器帧率限制，只要求不低于 20 Hz，
不强行伪造成参考包的约 240 Hz。

没有参考包时，校验只能证明结构、字段和基本时序满足配置；“与某次原始手柄包的
统计时序一致”必须使用 `--reference` 才能得出。任何 `FAIL` 都不要进入数据集。

## 8. 结束顺序与故障判断

正常结束顺序：终止手势完成 -> 松手通过释放保护 -> rosbag `Ctrl+C` 保存 -> 关闭
桥接 -> 关闭相机 -> 按 Kuavo 标准流程关闭机器人/仿真。

常见问题：

- 头显无倒计时：确认已进入沉浸模式、浏览器授予手部追踪、HTTPS 证书受信任，并查看
  `/quest_webxr_kuavo_bridge/status`。
- 有手势但手臂不动：检查 `enable_output` 状态、TF、`ik_ros_uni`、手臂模式服务和
  `/kuavo_arm_traj` 的发布者。
- 手臂跳变：停止输出，在双手与机器人双臂匹配的中立位调用
  `/quest_webxr_kuavo_bridge/recalibrate`，再重新启动。
- bag 缺相机：相机驱动没有在录制期间发布规定话题；WebXR 桥接不会伪造相机数据。
- `/kuavo_arm_traj` 有多个发布者：关闭基础系统的内置 IK/原始 Quest 节点，使用
  `with_ik:=false vr_remote_control:=false` 重启。
