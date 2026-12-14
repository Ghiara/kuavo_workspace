# Quest WebXR 真机遥操安装说明

本包基于 [Kuavo ROS 开源工程 1.3.3](https://gitee.com/leju-robot/kuavo-ros-opensource/tree/1.3.3/)，在原工作空间中新增 `quest_webxr_bridge` 包，为 Quest 浏览器手部追踪提供 WebXR 遥操入口。它复用原版的 ROS 消息、Python IK、机器人模型、运控和硬件驱动，通过已有 ROS 接口控制机器人。

本文介绍通用的安装与真机接入流程。当前真机入口 `quest_webxr_real.launch` 和配套配置针对 **Kuavo v49 上半身控制**；其他机器人版本需要适配模型、关节布局、限位及标定姿态。

## 1. 环境与部署方式

先按原版 1.3.3 的说明准备可用的 Kuavo 工作空间及基础依赖，再安装本包。推荐沿用与原版匹配的容器环境。

| 项目 | 要求 |
| --- | --- |
| ROS | ROS 1 Noetic |
| Python | Python 3.8，与原版 IK 及预编译依赖保持一致 |
| IK | 原版 `motion_capture_ik`、Drake；原工程安装脚本使用 Drake 1.19.0 |
| 原版资源 | `installed/`、ROS 消息包、v49 模型与配置 |
| 安装工具 | catkin tools、Python venv/pip、OpenSSL |
| 头显 | 支持 WebXR 和手部追踪的 Quest 浏览器，能够访问桥接计算机的 HTTPS 服务 |

机器人端运行原有运控、硬件及反馈节点；桥接计算机运行本包、Python IK 和输出适配器。两端连接同一个 ROS Master。可选相机由机器人端已有的相机驱动发布，本包只订阅图像。

使用 Docker 时，容器应采用 host 网络，并将工作空间挂载进容器。下面的安装、编译和桥接命令在容器内执行；不用容器时，在对应的 ROS 环境中执行。容器名称、镜像和挂载位置由部署者选择。

## 2. 准备源码

已有 1.3.3 工作空间时直接复用。新建工作空间可执行：

```bash
git clone --branch 1.3.3 --single-branch \
  https://gitee.com/leju-robot/kuavo-ros-opensource.git kuavo_ws
```

取得本包源码后，将整个 `quest_webxr_bridge/` 目录放到原工作空间的以下位置：

```text
kuavo_ws/
├── installed/                         # 原版预编译依赖
└── src/
    └── manipulation_nodes/
        ├── motion_capture_ik/         # 原版 IK
        ├── kuavo_ros_interfaces/      # 原版消息接口
        └── quest_webxr_bridge/        # 新增的包
```

保留原版 `kuavo_msgs`、`kuavo_assets`，以及 IK 引用的 `noitom_hi5_hand_udp_python`、`handcontrollerdemorosnode` 等依赖。不要因为未启动旧 Quest 节点而移除其消息包。

原版 IK 使用的 `scripts/ik/torso_ik.pyc`、`lib/libplantIK.so` 等文件也应保留。只复制本包到空的 catkin 工作空间，不能代替原版基础环境。

以下用 `KUAVO_WS` 表示**当前执行环境内**的工作空间绝对路径。使用容器时，填写容器内挂载路径：

```bash
export KUAVO_WS='/path/to/kuavo_ws'
cd "$KUAVO_WS"
```

## 3. 安装 Python 依赖并编译

在已具备原版基础依赖的环境中执行：

```bash
cd "$KUAVO_WS"
source /opt/ros/noetic/setup.bash
source installed/setup.bash

python3 -m venv --system-site-packages .venv-webxr
source .venv-webxr/bin/activate
export PIP_REQUIRE_VIRTUALENV=true
python -m pip install -r \
  src/manipulation_nodes/quest_webxr_bridge/requirements.txt

export ROBOT_VERSION=49
export LD_LIBRARY_PATH="/opt/drake/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
export PYTHONPATH="/opt/drake/lib/python3.8/site-packages${PYTHONPATH:+:${PYTHONPATH}}"

catkin config -DCMAKE_ASM_COMPILER=/usr/bin/as -DCMAKE_BUILD_TYPE=Release
catkin build quest_webxr_bridge motion_capture_ik --jobs 2 --parallel-jobs 2
source devel/setup.bash
```

`--system-site-packages` 使虚拟环境可以读取原有 ROS Python 包。WebXR 依赖安装到工作空间的虚拟环境中；不要用系统级 pip 安装代替这一步。`requirements.txt` 已包含 Vuer、aiohttp、Pillow 等依赖及兼容性约束，应按该文件安装。

上面的构建只指定桥接包、IK 及其依赖，不要求新增仿真场景。若原版 IK 已构建完成，可以只增量构建 `quest_webxr_bridge`。

检查 Python 运行依赖：

```bash
python -c "import rospy, tf2_ros, numpy, vuer, aiohttp, PIL, pydrake, scipy, quaternion, IPython, matplotlib; print('Python dependencies OK')"
rospack find quest_webxr_bridge
rospack find motion_capture_ik
```

Drake、SciPy、numpy-quaternion、IPython、Matplotlib 等由原版 IK 使用，不完全包含在本包的 `requirements.txt` 中。若检查失败，应补齐原版环境或使用匹配的基础镜像。仅运行遥操不需要安装录包菜单使用的 `questionary`、`rich`。

## 4. 配置 HTTPS 证书

Quest 通过局域网访问 WebXR 时需要 HTTPS。准备证书和私钥，并确保头显浏览器信任该证书。证书中的 SAN 应包含头显实际访问的桥接计算机 IP 或域名。

下面是使用 IP 地址生成自签开发证书的示例。先将 `<EDGE_BROWSER_IP>` 替换为头显能够访问的桥接计算机地址：

```bash
export WEBXR_BROWSER_IP='<EDGE_BROWSER_IP>'
export WEBXR_CERT_DIR="$KUAVO_WS/.webxr-certs"
mkdir -p "$WEBXR_CERT_DIR"

openssl req -x509 -nodes -newkey rsa:2048 -sha256 -days 365 \
  -keyout "$WEBXR_CERT_DIR/webxr.key" \
  -out "$WEBXR_CERT_DIR/webxr.crt" \
  -subj "/CN=${WEBXR_BROWSER_IP}" \
  -addext "subjectAltName=IP:${WEBXR_BROWSER_IP}"
chmod 600 "$WEBXR_CERT_DIR/webxr.key"
```

生成自签证书不会自动建立浏览器信任，需要在头显端完成信任配置，也可使用设备信任的 CA 签发的证书。证书错误、访问地址与 SAN 不匹配时，先处理 HTTPS 问题，再进入 WebXR。

在宿主机生成证书时，应挂载到容器内，并在 launch 参数中填写容器可见的路径。虚拟环境、构建产物和证书私钥不应提交到源码仓库。

## 5. 配置 ROS 网络和机器人基础系统

分别确认以下地址，避免将头显访问地址与 ROS 通信地址混用：

| 占位符 | 含义 |
| --- | --- |
| `<ROBOT_MASTER_IP>` | 机器人基础系统使用的 ROS Master 地址 |
| `<EDGE_ROS_IP>` | 机器人端能够访问的桥接计算机地址；Docker host 网络下使用宿主机地址 |
| `<EDGE_BROWSER_IP>` | 头显浏览器能够访问的桥接计算机地址，可与 ROS 有线通信地址不同 |

两台计算机之间需要双向访问 Master 的 TCP 11311，以及 ROS 节点公布的 XML-RPC/TCPROS 端口。只放通 11311 不足以保证话题和服务通信。如果机器人节点通告主机名，桥接环境及容器内也应能将其解析到正确地址。头显需要能访问桥接计算机的 TCP 8012。

机器人端按原版真机流程加载环境并启动 v49 上半身基础系统。对于新的部署，可用原版入口显式关闭其内置 IK 和旧 VR 链路：

```bash
export ROBOT_VERSION=49
roslaunch humanoid_controllers load_kuavo_real.launch \
  robot_version:=49 \
  only_half_up_body:=true \
  with_ik:=false \
  with_mm_ik:=false \
  vr_remote_control:=false
```

基础系统应提供 `/sensors_data_raw`、所需 TF、`/arm_traj_change_mode` 服务，并接收 `/kuavo_arm_traj` 和 `/control_robot_hand_position`。真机配置只通过 `/arm_traj_change_mode` 切换手臂模式。

已有机器人部署可沿用已验证的基础入口。真机输出监测允许已知的 `/arms_ik_node` 静默注册，但旧 `/ik/two_arm_hand_pose_cmd` 必须没有输入发布者，该节点也不能实际发送关节指令；不能让两套遥操同时控制机器人。

## 6. 加载桥接环境并启动

每个新的桥接终端都需要加载环境。下面给出手动配置，不依赖包外脚本。将路径和地址占位符替换为实际值：

```bash
export KUAVO_WS='/path/to/kuavo_ws'
export ROBOT_MASTER_IP='<ROBOT_MASTER_IP>'
export EDGE_ROS_IP='<EDGE_ROS_IP>'
export WEBXR_CERT_DIR="$KUAVO_WS/.webxr-certs"

cd "$KUAVO_WS"
source /opt/ros/noetic/setup.bash
source installed/setup.bash
source devel/setup.bash
source .venv-webxr/bin/activate

export ROS_MASTER_URI="http://${ROBOT_MASTER_IP}:11311"
export ROS_IP="$EDGE_ROS_IP"
unset ROS_HOSTNAME
export ROBOT_VERSION=49
export WEBXR_PYTHON="$KUAVO_WS/.venv-webxr/bin/python3"
export LD_LIBRARY_PATH="/opt/drake/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
export PYTHONPATH="/opt/drake/lib/python3.8/site-packages${PYTHONPATH:+:${PYTHONPATH}}"
```

若部署同时提供了 `scripts/source_webxr_ros_env.sh`，也可以从工作空间根目录 source 该辅助脚本，替代上面的环境加载。该脚本不包含在本包内，也不会启动 ROS 节点。ROS Master 沿用机器人端已有系统，不在桥接计算机另建独立 Master。

首次安装联调保持两个真机运动许可参数为 `false`，检查连接、头显追踪和相机预览：

```bash
roslaunch quest_webxr_bridge quest_webxr_real.launch \
  teleop_side:=both \
  enable_thumb_swing:=false \
  cert_file:="$WEBXR_CERT_DIR/webxr.crt" \
  key_file:="$WEBXR_CERT_DIR/webxr.key" \
  start_ik:=true \
  enable_output:=false \
  enable_head:=false \
  publish_startup_head:=false \
  allow_real_motion:=false \
  real_pose_reviewed:=false \
  enable_head_camera:=true \
  head_camera_topic:=/cam_h/color/image_raw/compressed \
  head_camera_view_ratio:=0.5 \
  head_camera_fps:=20
```

启动命令会运行三个节点：WebXR 桥接节点、原版 Python IK、最终控制指令适配器。真机内部目标使用 `/quest_webxr/real/...` 话题，最终输出仍为原版机器人接口。

头显浏览器打开以下地址，将两处占位符替换成与证书匹配的实际地址，允许手部追踪并进入沉浸模式：

```text
https://<EDGE_BROWSER_IP>:8012/?ws=wss://<EDGE_BROWSER_IP>:8012&client=201
```

| 参数 | 示例行为 |
| --- | --- |
| `teleop_side:=both` | 双手遥操；也支持 `left`、`right` |
| `enable_thumb_swing:=false` | 关闭拇指侧摆，保留其余手指映射 |
| `enable_head:=false` | 关闭头显驱动的机器人头部跟随 |
| `publish_startup_head:=false` | 不发布启动头部姿态 |
| `enable_head_camera:=true` | 在头显中预览头部相机，独立于头部跟随 |
| `head_camera_view_ratio:=0.5` | 预览画面使用共同可见宽度的一半，并保持宽高比 |
| `head_camera_fps:=20` | 预览接收和推送帧率上限为 20 FPS |

不使用相机预览时将 `enable_head_camera` 改为 `false`。开启预览时，需要相机驱动已向同一个 Master 发布 `/cam_h/color/image_raw/compressed`，类型为 `sensor_msgs/CompressedImage`，内容为 JPEG 或 PNG。本包不启动相机服务，也不需要仿真相机包或场景文件。

完成当前机器人关节方向、反馈布局、限位和完整自动准备路径检查后，可在同一启动命令中将 `allow_real_motion`、`real_pose_reviewed` 都改为 `true`。`enable_output:=false` 只表示初始等待启用；两个运动许可为 `true` 后，启动手势可以进入自动对齐和遥操流程。

当前真机姿态与限制由 `config/real_v49.yaml` 和 `config/v49_real_calibration_poses.yaml` 提供。姿态配置需要匹配部署机器人，设置许可参数本身不构成硬件验证。

## 7. 检查安装与通信

在另一个已加载相同环境的桥接终端查看：

```bash
rosnode list
rostopic info /sensors_data_raw
rostopic info /kuavo_arm_traj
rostopic info /control_robot_hand_position
rostopic info /cam_h/color/image_raw/compressed
rosservice info /arm_traj_change_mode
rostopic echo -n 1 /quest_webxr_real/quest_webxr_kuavo_bridge/status
rostopic echo -n 1 /quest_webxr/real/arm_adapter_status
```

应能看到 `/quest_webxr_real/` 下的桥接、IK 和适配器节点。反馈使用 `kuavo_msgs/sensorsData`，当前 v49 手臂读取 `joint_data.joint_q[12:26]`；TF 需要包含 `base_link` 到左右 R6 手腕和 R7 末端的关系。

| 现象 | 优先检查 |
| --- | --- |
| 找不到包或消息类型 | 目录层级、原版依赖是否构建、是否 source `installed/` 与 `devel/` |
| 无法导入 Vuer、aiohttp 或 Pillow | `.venv-webxr`、`WEBXR_PYTHON` 和 `requirements.txt` 安装结果 |
| 无法导入 `pydrake` 或 IK 模块 | Drake 路径、Python 3.8、原版 IK 及预编译资源 |
| 有话题列表但收不到反馈 | `ROS_IP`、节点主机名解析、双向路由和节点端口 |
| 浏览器报证书错误或不能进入 WebXR | HTTPS 信任、证书 SAN、浏览器访问地址、8012 端口 |
| 头显没有相机画面 | 真实相机服务、话题名、类型及压缩图像是否持续发布 |
| 运动许可关闭或存在输出冲突 | 两个真机许可参数、其他控制发布者及适配器状态 |

手势、标定及暂停退出操作见 [头显状态与操作说明](docs/headset_hud_zh.md)。相机参数详见 [相机预览说明](docs/head_camera_preview_zh.md)。其他文档中的主机地址和路径应按本部署替换，安装入口以本文的通用配置为准。
