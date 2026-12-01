# User interface

Node `/niryo_robot_user_interface` · status **active**

TCP server for PyNiryo: it decodes the JSON commands received on its TCP port and executes them, so most of its ROS interfaces are clients of the rest of the stack. Launched on all models, real robot and simulation.

_Generated from `components/user_interface.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`pyniryoClientConnectedStatus`](#pyniryoclientconnectedstatus) | topic | `/niryo_robot_user_interface/is_client_connected` | all | ✓ / ✓ |
| [`pingPyniryoServer`](#pingpyniryoserver) | service | `/niryo_robot_user_interface/ping` | ned, ned2, ned3_pro | ✓ / ✓ |
| [`blocklyHighlightedBlockEvent`](#blocklyhighlightedblockevent) | topic | `/niryo_robot_blockly/highlight_block` | all | ✓ / ✓ |
| [`blocklyBreakPointEvent`](#blocklybreakpointevent) | topic | `/niryo_robot_blockly/break_point` | all | ✓ / ✓ |
| [`pyniryoServerPortParam`](#pyniryoserverportparam) | parameter | `/niryo_robot_user_interface/tcp_port` | all | ✓ / ✓ |
| [`pyniryoServerIpAddressParam`](#pyniryoserveripaddressparam) | parameter | `/niryo_robot_user_interface/ip_address` | all | ✓ / ✓ |
| [`pyniryoServerInitializedParam`](#pyniryoserverinitializedparam) | parameter | `/niryo_robot_user_interface/initialized` | all | ✓ / ✓ |

### pyniryoClientConnectedStatus

`#user_interface`

**Topic** (publish, On change) · `/niryo_robot_user_interface/is_client_connected`  
latched: yes · queue size: 10  
Type: `std_msgs/Bool` · audience: clients

True while a TCP (PyNiryo) client is connected to the server, false otherwise (false published at startup).

<details><summary>Definition (from the interface file)</summary>

```
bool data
```
</details>

### pingPyniryoServer

`#user_interface`

**Service** (server) · `/niryo_robot_user_interface/ping`  
Type: `niryo_robot_msgs/Trigger` · audience: internal

Answers SUCCESS with the node name: lets niryo_robot_status check that the PyNiryo server is alive. Not created on Niryo One.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

### blocklyHighlightedBlockEvent

`#user_interface`

**Topic** (publish) · `/niryo_robot_blockly/highlight_block`  
latched: no · queue size: 10  
Type: `std_msgs/String` · audience: clients

Blockly block highlighting. Advertised but never published by this node.

<details><summary>Definition (from the interface file)</summary>

```
string data
```
</details>

### blocklyBreakPointEvent

`#user_interface`

**Topic** (publish) · `/niryo_robot_blockly/break_point`  
latched: no · queue size: 10  
Type: `std_msgs/Int32` · audience: clients

Blockly break points. Advertised but never published by this node.

<details><summary>Definition (from the interface file)</summary>

```
int32 data
```
</details>

### pyniryoServerPortParam

`#user_interface`

**Parameter** (read, Once at startup) · `/niryo_robot_user_interface/tcp_port`  
Type: `int` · audience: clients

TCP port of the PyNiryo server (default 40001). system-software opens / closes this port under the interface name "tcp_server".

### pyniryoServerIpAddressParam

`#user_interface` `#debug`

**Parameter** (read, Once at startup) · `/niryo_robot_user_interface/ip_address`  
Type: `string` · audience: debug

Read but ignored: the server always binds on all interfaces.

### pyniryoServerInitializedParam

`#user_interface`

**Parameter** (read_write, Once at startup) · `/niryo_robot_user_interface/initialized`  
Type: `bool` · audience: internal

Set to true once the TCP server is listening, false if the socket could not be opened.

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot/python_ros_wrapper/service_timeout` | parameter | read | `int` | clients |
| `/niryo_robot/python_ros_wrapper/action_connection_timeout` | parameter | read | `int` | clients |
| `/niryo_robot/python_ros_wrapper/action_execute_timeout` | parameter | read | `int` | clients |
| `/niryo_robot/python_ros_wrapper/action_preempt_timeout` | parameter | read | `int` | clients |
| `/niryo_robot/hardware_version` | parameter | read | `string` | internal |
| `/niryo_robot/simulation_mode` | parameter | read | `bool` | internal |
| `/niryo_robot_tools_commander/state_dict` | parameter | read | `dict` | internal |
| `/niryo_robot_arm_commander/joint_controller_name` | parameter | read | `string` | internal |
| `/niryo_robot_tools_commander/tool_list` | parameter | read | `list` | internal |
| `/niryo_robot_status/ping_ros_wrapper` | service | client | `niryo_robot_msgs/Ping` | internal |
| `/niryo_robot_arm_commander/robot_action` | action | client | `niryo_robot_arm_commander/RobotMove` | clients |
| `/niryo_robot_tools_commander/action_server` | action | client | `niryo_robot_tools_commander/Tool` | clients |
| `/niryo_robot/joints_interface/calibrate_motors` | service | client | `niryo_robot_msgs/SetInt` | clients |
| `/niryo_robot/learning_mode/activate` | service | client | `niryo_robot_msgs/SetBool` | clients |
| `/niryo_robot_arm_commander/set_max_velocity_scaling_factor` | service | client | `niryo_robot_msgs/SetInt` | clients |
| `/niryo_robot/jog_interface/enable` | service | client | `niryo_robot_msgs/SetBool` | clients |
| `/niryo_robot/jog_interface/jog_shift_commander` | service | client | `niryo_robot_arm_commander/JogShift` | clients |
| `/niryo_robot_joints_interface/get_home_position` | service | client | `niryo_robot_msgs/GetFloatList` | clients |
| `/niryo_robot_joints_interface/set_home_position` | service | client | `niryo_robot_msgs/SetFloatList` | clients |
| `/niryo_robot_joints_interface/reset_home_position` | service | client | `niryo_robot_msgs/Trigger` | clients |
| `/niryo_robot/kinematics/forward` | service | client | `niryo_robot_arm_commander/GetFK` | clients |
| `/niryo_robot/kinematics/inverse` | service | client | `niryo_robot_arm_commander/GetIK` | clients |
| `/niryo_robot_poses_handlers/get_pose` | service | client | `niryo_robot_poses_handlers/GetPose` | clients |
| `/niryo_robot_poses_handlers/manage_pose` | service | client | `niryo_robot_poses_handlers/ManagePose` | clients |
| `/niryo_robot_poses_handlers/pose_list` | topic | subscribe | `niryo_robot_msgs/BasicObjectArray` | clients |
| `/niryo_robot_arm_commander/manage_trajectory` | service | client | `niryo_robot_arm_commander/ManageTrajectory` | clients |
| `/niryo_robot_arm_commander/get_trajectory` | service | client | `niryo_robot_arm_commander/GetTrajectory` | clients |
| `/niryo_robot_arm_commander/trajectory_list` | topic | subscribe | `niryo_robot_msgs/BasicObjectArray` | clients |
| `/niryo_robot_poses_handlers/manage_dynamic_frame` | service | client | `niryo_robot_poses_handlers/ManageDynamicFrame` | clients |
| `/niryo_robot_poses_handlers/get_dynamic_frame` | service | client | `niryo_robot_poses_handlers/GetDynamicFrame` | clients |
| `/niryo_robot_poses_handlers/dynamic_frame_list` | topic | subscribe | `niryo_robot_msgs/BasicObjectArray` | clients |
| `/tf` | topic | subscribe | `tf2_msgs/TFMessage` | clients |
| `/niryo_robot_tools_commander/update_tool` | service | client | `niryo_robot_msgs/Trigger` | clients |
| `/niryo_robot_tools_commander/equip_electromagnet` | service | client | `niryo_robot_msgs/SetInt` | clients |
| `/niryo_robot_tools_commander/enable_tcp` | service | client | `niryo_robot_msgs/SetBool` | clients |
| `/niryo_robot_tools_commander/set_tcp` | service | client | `niryo_robot_tools_commander/SetTCP` | clients |
| `/niryo_robot_tools_commander/reset_tcp` | service | client | `niryo_robot_msgs/Trigger` | clients |
| `/niryo_robot/tools/reboot` | service | client | `niryo_robot_msgs/Trigger` | clients |
| `/niryo_robot/tools/control_gripper` | service | client | `tools_interface/ToolCommand` | clients |
| `/niryo_robot_tools_commander/current_id` | topic | subscribe | `std_msgs/Int32` | clients |
| `/niryo_robot_tools_commander/tcp` | topic | subscribe | `niryo_robot_tools_commander/TCP` | clients |
| `/niryo_robot_hardware/tools/motor` | topic | subscribe | `tools_interface/Tool` | clients |
| `/niryo_robot_rpi/set_digital_io_mode` | service | client | `niryo_robot_rpi/SetIOMode` | clients |
| `/niryo_robot_rpi/set_digital_io` | service | client | `niryo_robot_rpi/SetDigitalIO` | clients |
| `/niryo_robot_rpi/get_digital_io` | service | client | `niryo_robot_rpi/GetDigitalIO` | clients |
| `/niryo_robot_rpi/set_analog_io` | service | client | `niryo_robot_rpi/SetAnalogIO` | clients |
| `/niryo_robot_rpi/get_analog_io` | service | client | `niryo_robot_rpi/GetAnalogIO` | clients |
| `/niryo_robot_rpi/digital_io_state` | topic | subscribe | `niryo_robot_rpi/DigitalIOState` | clients |
| `/niryo_robot_rpi/analog_io_state` | topic | subscribe | `niryo_robot_rpi/AnalogIOState` | clients |
| `/joint_states` | topic | subscribe | `sensor_msgs/JointState` | clients |
| `/niryo_robot/robot_state` | topic | subscribe | `niryo_robot_msgs/RobotState` | clients |
| `/niryo_robot/learning_mode/state` | topic | subscribe | `std_msgs/Bool` | clients |
| `/niryo_robot/collision_detected` | topic | subscribe | `std_msgs/Bool` | clients |
| `/niryo_robot_hardware_interface/hardware_status` | topic | subscribe | `niryo_robot_msgs/HardwareStatus` | clients |
| `/niryo_robot/conveyor/ping_and_set_conveyor` | service | client | `conveyor_interface/SetConveyor` | clients |
| `/niryo_robot/conveyor/control_conveyor` | service | client | `conveyor_interface/ControlConveyor` | clients |
| `/niryo_robot/conveyor/feedback` | topic | subscribe | `conveyor_interface/ConveyorFeedbackArray` | clients |
| `/niryo_robot_vision/compressed_video_stream` | topic | subscribe | `sensor_msgs/CompressedImage` | clients |
| `/niryo_robot_vision/camera_intrinsics` | topic | subscribe | `sensor_msgs/CameraInfo` | clients |
| `/niryo_robot_vision/video_stream_parameters` | topic | subscribe | `niryo_robot_vision/ImageParameters` | clients |
| `/niryo_robot_vision/set_brightness` | service | client | `niryo_robot_vision/SetImageParameter` | clients |
| `/niryo_robot_vision/set_contrast` | service | client | `niryo_robot_vision/SetImageParameter` | clients |
| `/niryo_robot_vision/set_saturation` | service | client | `niryo_robot_vision/SetImageParameter` | clients |
| `/niryo_robot_vision/obj_detection_rel` | service | client | `niryo_robot_vision/ObjDetection` | clients |
| `/niryo_robot_poses_handlers/get_target_pose` | service | client | `niryo_robot_poses_handlers/GetTargetPose` | clients |
| `/niryo_robot_poses_handlers/manage_workspace` | service | client | `niryo_robot_poses_handlers/ManageWorkspace` | clients |
| `/niryo_robot_poses_handlers/get_workspace_ratio` | service | client | `niryo_robot_poses_handlers/GetWorkspaceRatio` | clients |
| `/niryo_robot_poses_handlers/get_workspace_poses` | service | client | `niryo_robot_poses_handlers/GetWorkspaceRobotPoses` | clients |
| `/niryo_robot_poses_handlers/get_workspace_points` | service | client | `niryo_robot_poses_handlers/GetWorkspacePoints` | clients |
| `/niryo_robot_poses_handlers/workspace_list` | topic | subscribe | `niryo_robot_msgs/BasicObjectArray` | clients |
| `/niryo_robot_led_ring/set_user_animation` | service | client | `niryo_robot_led_ring/LedUser` | clients |
| `/niryo_robot_led_ring/set_led_color` | service | client | `niryo_robot_led_ring/SetLedColor` | clients |
| `/niryo_robot_sound/play` | service | client | `niryo_robot_sound/PlaySound` | clients |
| `/niryo_robot_sound/set_volume` | service | client | `niryo_robot_msgs/SetInt` | clients |
| `/niryo_robot_sound/stop` | service | client | `niryo_robot_msgs/Trigger` | clients |
| `/niryo_robot_sound/text_to_speech` | service | client | `niryo_robot_sound/TextToSpeech` | clients |
| `/niryo_robot_sound/sound_database` | topic | subscribe | `niryo_robot_sound/SoundList` | clients |
| `/niryo_robot_sound/sound` | topic | subscribe | `std_msgs/String` | clients |
| `/niryo_robot_hardware_interface/end_effector_interface/custom_button_status` | topic | subscribe | `end_effector_interface/EEButtonStatus` | clients |
