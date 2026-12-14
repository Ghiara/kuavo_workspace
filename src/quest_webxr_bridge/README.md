# Quest WebXR bridge for Kuavo

This package connects xteleop-style Quest browser hand tracking to existing
Kuavo ROS1 interfaces without changing any Kuavo controller, IK solver, message,
or hardware-driver code.

For host-independent installation and real-robot setup on top of Kuavo 1.3.3,
see [`INSTALL_zh.md`](INSTALL_zh.md).

For the complete simulation, real-robot and rosbag collection sequence, follow
[`docs/hand_tracking_data_collection_zh.md`](docs/hand_tracking_data_collection_zh.md).
For every headset HUD message, its Chinese meaning and the recoverable safety
flow, see [`docs/headset_hud_zh.md`](docs/headset_hud_zh.md). HUD code or text
changes must update that document in the same change.
In particular, start the Kuavo base launch with `with_ik:=false` and do not use
the stock `*_with_vr.launch` files at the same time as this bridge.

## Thumb swing switch

Both launch files accept `enable_thumb_swing:=false` to hold thumb swing at
exactly zero on both hands while thumb flexion/extension and the other fingers
continue following WebXR. The default `true` preserves the existing mapping.
With the default `thumb_swap: true`, the six output channels are
`[thumb_bend, thumb_swing, index, middle, ring, pinky]`, so disabling swing
produces `[thumb_bend, 0, index, middle, ring, pinky]`.
The restriction applies after filtering and to neutral/cached output, including
the inactive hand in a single-hand session. It also overrides fixed-aux legacy
mode while disabled, preventing the old rotation-to-flexion combination.
Restart the launch to change this setting; it can be combined with
`enable_head_camera:=true`.

## Head camera preview

Both launch files accept `enable_head_camera:=true` to add a head-following
color-camera panel inside immersive WebXR. The default is off and is independent
of `enable_head` (robot head motion). The panel preserves image aspect ratio and
occupies about two thirds of the common visible width, leaving room for the HUD.
See [`docs/head_camera_preview_zh.md`](docs/head_camera_preview_zh.md) for the
complete pro6000 wired-bridge command, sizing/FPS parameters and camera checks.

## Single-hand selection

Both launch files accept `teleop_side:=left|right|both` (default `both`).
For example, append `teleop_side:=right` to `quest_webxr_bridge.launch` or
`quest_webxr_real.launch`. Keep the default `quest_compatible_ik:=true` in
simulation; the selected-side output guard runs in the Python IK adapter.

In a single-hand session only the selected human hand and HMD must be tracked.
The other human hand may be absent. The robot still stages **both arms** through
T -> T_BENT -> L, then calibrates only the selected wrist and fingers. During
live IK/recovery the unselected arm's seven joint targets stay at the measured
post-staging reference, and its fingers stay at the configured neutral command.
The existing both-arm automatic realignment/exit paths remain available.
The adapter captures a new hold reference only after automatic motion completes;
a pause or transient tracking loss does not replace the session reference.
Bridge and adapter report `teleop_side` in status; a mismatch blocks motion.

Single-side gestures (use only the selected hand):

- Start / realign from pause: open hand, palm up, 5 s, then release for 1 s.
- Pause: thumb and pinky extended, index/middle/ring curled (Chinese **six** /
  shaka), wrist still for 3 s. An ordinary fist or pinch does not pause.
- During pause confirmation arm output holds measured feedback and finger
  updates are suppressed. Releasing the pose cancels the confirmation and
  enters guarded low-speed recovery from the original calibration anchor.
- Full exit from pause: thumb/index pinch 2 s, release 1 s, then a stationary
  six gesture 3 s. Both arms return L -> T_BENT -> T -> HOME, then mode 1.
- Abort low-speed recovery: stationary six gesture 3 s.

Stillness is relative to the first confirmation pose (defaults 0.025 m and
0.20 rad). Moving beyond the tolerance restarts the countdown; losing valid
tracking resets it. Configure `six_extended_ratio`, `six_folded_ratio`,
`six_thumb_spread`, `gesture_still_position_m`, `gesture_still_rotation_rad`
and the existing hold durations in the YAML files. Recognition thresholds are
initial geometric defaults and still require Quest/hardware evaluation.
No real-motion lock, pose target, joint limit or speed limit is relaxed.

## Headset start/stop gestures

The following gestures describe the default `both` mode.

The bridge ports xteleop's continuous-hold and anti-accidental-trigger design:

- Start: show both hands, open them, turn both palms upward, and hold for 5 s.
- Pause: make two fists and hold for 3 s. The command adapter stops live arm
  and finger tracking and holds the measured arm pose.
- From pause, palms-up for 5 s requests L-pose realignment. Full exit requires
  both thumb/index pinches for 2 s, release for 1 s, then two fists for 3 s.
  The two pause-menu countdowns are mutually exclusive and visible in the
  headset; pinch has priority over palms-up realignment.
- A command requires three consecutive valid two-hand frames. A broken pose
  cancels its timer; invalid tracking cannot execute a command.
- After a command, the triggering pose must be released continuously for 1 s,
  followed by the cooldown guard, before another command can trigger.
- The Quest page shows the gesture instruction, live countdown, tracking
  warning, release guard, and active state. It uses a head-following Vuer 3D
  text billboard inside immersive VR, plus a WebXR DOM overlay/2D fallback.
- After L pose is reached, a separate 3 s alignment countdown runs before the
  neutral calibration window. During ACTIVE, recoverable tracking/IK limits
  hold measured joint feedback while shadow IK continues from the original
  L-pose calibration anchor. Five consecutive safe reports immediately enter
  a live 5 deg/s recovery profile; the operator may keep moving while the
  robot follows the current safe target. Recovery never creates an anchor at
  a task pose. There is no fixed recovery timeout and no pinch is required;
  two fists for 3 s abort recovery into the normal paused state.
- Automatic L-pose realignment and full-exit arm paths publish the configured
  neutral open-hand command through the same single-owner adapter, so the
  selecting fist or pinch cannot remain on the robot hand.

All thresholds are bridge parameters in `config/default.yaml`; no Kuavo
low-level source is changed. The existing `~set_enabled` service remains as a
manual override and synchronizes the gesture state machine.

## Data path

```text
Quest browser (WebXR Hands)
  -> HTTPS/Vuer HAND_MOVE (two wrist matrices + 25 landmarks per hand)
  -> WebXR Y-up to Kuavo/project Z-up conversion
  -> calibration-relative wrist retargeting
  -> /ik/two_arm_hand_pose_cmd
  -> existing ik_ros_uni.py (Quest3-compatible default)
  -> /quest_webxr/internal_ik_arm_traj
  -> single-owner hold/auto/recovery/IK adapter + v49 joint safety limits
  -> /kuavo_arm_traj
  -> existing robot arm controller

25 landmarks
  -> six-channel finger retargeting
  -> /control_robot_hand_position
  -> existing dexterous-hand driver

physical WebXR viewer pose
  -> calibration-relative yaw/pitch in degrees
  -> /robot_head_motion_data
  -> existing head controller
```

WebXR does not expose the human elbow. The bridge therefore writes zero to
`elbow_pos_xyz`, which is the existing Kuavo convention for asking IK to choose
the redundant elbow posture.

## Dependencies

The Kuavo workspace remains ROS Noetic. Install the Python runtime dependencies
into the environment used by ROS:

```bash
python3 -m pip install -r src/manipulation_nodes/quest_webxr_bridge/requirements.txt
```

WebXR requires HTTPS when Quest connects over the LAN. Supply a certificate and
private key trusted by the Quest browser. Do not commit private keys to the
repository.

## Build and start safely

The package-only command below is for incremental development. For the t7875
deployment, isolated Python environment and full-workspace build, use the
Chinese operation guide linked above; its `catkin build` intentionally has no
package arguments.

```bash
cd /path/to/kuavo-ros-opensource-1.3.3
catkin build quest_webxr_bridge motion_capture_ik
source devel/setup.bash
source .venv-webxr/bin/activate

roslaunch quest_webxr_bridge quest_webxr_bridge.launch \
  cert_file:=/absolute/path/to/cert.pem \
  key_file:=/absolute/path/to/key.pem \
  enable_output:=false
```

The launch resolves its WebXR Python interpreter from the active environment's
`PATH` (or the optional `WEBXR_PYTHON` environment variable), so activate the
project virtual environment before starting it.

Open `https://ROBOT_PC_IP:8012` in the Quest browser and grant hand-tracking
permission. Verify tracking before enabling output:

```bash
rostopic echo /quest_webxr_kuavo_bridge/status
rosservice call /quest_webxr_kuavo_bridge/set_enabled "data: true"
```

Enabling starts the guarded state machine, not direct calibration. The adapter
first holds fresh measured feedback, the bridge safely requests mode 2, and the
robot moves through the reviewed T, T_BENT and L targets. Every stage requires
fresh feedback and a continuous in-tolerance hold. At L, match the robot pose
and remain still. Calibration aligns HMD horizontal forward to `base_link +X`,
anchors R6 positions and R7 orientations, then checks multiple unpublished IK
candidates against measured L joints before enabling live output.

`ik_ros_uni.py` is always launched with `--send_srv=0`; the bridge alone owns
the safe `/arm_traj_change_mode` transition. The legacy `ik_send_srv` launch
argument remains accepted for old terminal commands but cannot create a second
mode-switch owner.

## Alignment checklist

1. Start in simulation with output disabled.
2. Confirm `base_link -> zarm_l6_link`, `base_link -> zarm_r6_link`, and both
   `zarm_*7_end_effector` TFs exist. Two-stage v49 IK uses R6 position and R7
   end-effector orientation, all expressed in `base_link`.
3. Trigger start and release the palms-up gesture. Keep clear while the robot
   executes T -> T_BENT -> L; then match the L pose until calibration and the
   unpublished IK-handoff check complete.
4. Move both hands forward, left, and upward separately. If an axis is wrong,
   change `axis_mapping`; do not modify Kuavo IK.
5. Check rotation with small wrist motions. The bridge limits target translation
   and rotation speed before publishing to IK.
6. Check each finger. The six-channel order remains
   `[thumb_MCP, thumb_CMC, index, middle, ring, pinky]`. The default WebXR
   configuration enables live MCP bend and CMC opposition tracking. Set
   `thumb_aux_dynamic: false` only when reproducing the reference bag's fixed
   `[thumb_close, 100, index, middle, ring, pinky]` command values. Finger
   tracking output is permitted only in ACTIVE mode; automatic staging may
   publish only the configured neutral open-hand command.
7. Test browser exit, hand occlusion, and Wi-Fi interruption. Stale input makes
   the adapter enter a reported hold fault.
8. Only then repeat at low speed on the real robot.

## Quest3 rosbag compatibility

The task1 reference bag was produced by `/ik_ros_uni_cpp_node`: arm and hand
have identical counts, and its arm `JointState` has 14-element `position`,
`velocity`, and `effort` arrays. WebXR retains `ik_ros_uni.py` because it accepts
the bridge's calibrated robot-frame pose targets. In ACTIVE mode the adapter
publishes the rate-limited arm command and latest valid hand command with the
same timestamp. In hold, automatic motion, calibration and exit-confirmation
states it suppresses canonical finger output. This preserves the paired
arm/hand recording contract without actuating fingers from command gestures.

The WebXR path publishes the same three control topics and ROS types as the
stock Quest3 recording path:

```text
/kuavo_arm_traj                 sensor_msgs/JointState
/control_robot_hand_position   kuavo_msgs/robotHandPosition
/robot_head_motion_data        kuavo_ros_interfaces/robotHeadMotionData
```

The bridge-owned `config/record_topics.json` selects the exact same 22 topic
names found in the selected real-robot reference bag, including `/cam_h`,
`/cam_l`, `/cam_r`, dex-hand state, robot state, and TF. The recorder uses the
same interactive record/playback flow as the stock real-robot tool without
modifying Kuavo's original recorder or topic file:

```bash
cd /path/to/kuavo-ros-opensource-1.3.3
source devel/setup.bash
python3 src/manipulation_nodes/quest_webxr_bridge/scripts/rosbag_tool.py

# Non-interactive automation and command inspection are also available:
python3 src/manipulation_nodes/quest_webxr_bridge/scripts/rosbag_tool.py \
  --action record --dry-run
```

The default output root is `/root/kuavo_ws/records`. Simulation
may leave camera and hardware-only topics without messages; real task1
collection must verify that all 22 publishers are active. Validation retains
the separate `sim-control` and `task1-bottle-pick` policies below.

After recording, validate the selected profile, ROS types/MD5s, and control
payload layouts:

```bash
rosrun quest_webxr_bridge validate_rosbag_alignment.py /path/to/webxr.bag \
  --profile sim-control

# Stronger comparison when a known-good controller bag is available:
rosrun quest_webxr_bridge validate_rosbag_alignment.py /path/to/webxr.bag \
  --profile task1-bottle-pick --reference /path/to/quest3_controller.bag
```

For a compatible bag the validator checks 14 arm joint names plus 14-element
position/velocity/effort fields, six channels per hand, `[yaw, pitch]` head
data, and every topic selected by the profile. A topic that never publishes has
no rosbag connection entry; the simulation validator reports those empty source
topics as allowed instead of inventing placeholder sensor messages.

It also reports the median rate and Header-to-bag-time lag for every control
topic, plus nearest-neighbor arm-to-hand and head-to-hand offsets. With
`--reference`, arm/hand rate differences above 35% or median cross-topic offsets more
than 15 ms worse than the Quest3 reference (and above 20 ms absolute) fail the
comparison. Head rate is only required to remain above 20 Hz because the WebXR
browser frame rate and the Quest3 native transport rate are different.

The bridge runs its publication clock at 100 Hz, matching
`ik_ros_uni.controller_dt = 0.01`. New WebXR frames update the cached targets;
between frames, the latest valid hand target is republished exactly as the
stock Quest3 IK loop republishes its latest controller/hand-tracking state.
The IK node's unused internal hand publisher is remapped to
`/quest_webxr/internal_ik_hand_unused`, while the bridge hand command and IK arm
output are routed through the contract adapter. This prevents duplicate hand
publishers and keeps arm/hand message counts aligned.

## Interfaces and safety behavior

- `~set_enabled` (`std_srvs/SetBool`): start the guarded T -> T_BENT -> L
  sequence, or enter PAUSED_HOLD.
- `~recalibrate` (`std_srvs/Trigger`): safely return to L and recalibrate.
- `~status` (`std_msgs/String`): JSON state, input age, calibration state, and
  parser error count.
- Tracking older than `tracking_timeout` cannot refresh the IK target. During
  ACTIVE this enters measured-feedback hold; fresh stable tracking can recover
  through shadow IK from the original L-pose anchor and the low-speed recovery
  mode. Only an explicit return to L and neutral calibration creates a new
  anchor.
- Targets are rectangular-workspace clamped, constrained to the correct side
  of the body and a v49 shoulder-reach shell, then joint-limit, velocity and
  acceleration limited by the sole `/kuavo_arm_traj` publisher.
- The bridge must not run at the same time as `quest3_node.py` or another node
  publishing the same arm/hand command topics.
