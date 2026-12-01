# Modbus

Node `/niryo_robot_modbus` · status **active**

Modbus TCP server exposing robot state and commands as registers to PLCs. Launched on every model on the real robot, not in simulation.

_Generated from `components/modbus.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`modbusServerAddressParam`](#modbusserveraddressparam) | parameter | `/niryo_robot_modbus/server_address` | all | ✓ / ✗ |
| [`modbusServerPortParam`](#modbusserverportparam) | parameter | `/niryo_robot_modbus/server_port` | all | ✓ / ✗ |
| [`pingModbusServer`](#pingmodbusserver) | service | `/niryo_robot_modbus/ping` | ned, ned2, ned3_pro | ✓ / ✗ |

### modbusServerAddressParam

`#modbus` `#debug`

**Parameter** (read, Once at startup) · `/niryo_robot_modbus/server_address`  
Type: `string` · audience: debug

Bind address of the Modbus server (default 0.0.0.0).

### modbusServerPortParam

`#modbus`

**Parameter** (read, Once at startup) · `/niryo_robot_modbus/server_port`  
Type: `int` · audience: modbus

Initial Modbus port (default 5020). Overridden by the system-software setting "modbus_port", at startup and on setting updates.

<details><summary>Details</summary>

The port is written to the system API database when the setting does not exist.

</details>

### pingModbusServer

`#modbus`

**Service** (server) · `/niryo_robot_modbus/ping`  
Type: `niryo_robot_msgs/Trigger` · audience: internal

Answers SUCCESS with the node name: lets niryo_robot_status check that the Modbus server is alive.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_system_api_client/setting_update` | topic | subscribe | `niryo_robot_system_api_client/Setting` | system_software, modbus |
| `/niryo_robot_status/ping_ros_wrapper` | service | client | `niryo_robot_msgs/Ping` | internal |
| `/niryo_robot_blockly/highlight_block` | topic | publish | `std_msgs/String` | internal |
| `/niryo_robot_blockly/break_point` | topic | publish | `std_msgs/Int32` | internal |
| `/niryo_robot_poses_handlers/initialized` | parameter | read | `bool` | internal |
| `/niryo_robot_arm_commander/initialized` | parameter | read | `bool` | internal |
| `/niryo_robot_rpi/initialized` | parameter | read | `bool` | internal |
| `/niryo_robot_tools_commander/initialized` | parameter | read | `bool` | internal |
| `/niryo_robot_hardware_interface/conveyor/can/pool_id_list` | parameter | read | `list` | modbus |
| `/niryo_robot_hardware_interface/conveyor/ttl/pool_id_list` | parameter | read | `list` | modbus |
| `/niryo_robot/python_ros_wrapper/service_timeout` | parameter | read | `int` | modbus |
| `/niryo_robot/hardware_version` | parameter | read | `string` | modbus |
| `/niryo_robot_tools_commander/tool_list` | parameter | read | `list` | modbus |
| `/niryo_robot_rpi/digital_io_state` | topic | subscribe | `niryo_robot_rpi/DigitalIOState` | modbus |
| `/niryo_robot_rpi/analog_io_state` | topic | subscribe | `niryo_robot_rpi/AnalogIOState` | modbus |
| `/joint_states` | topic | subscribe | `sensor_msgs/JointState` | modbus |
| `/niryo_robot/robot_state` | topic | subscribe | `niryo_robot_msgs/RobotState` | modbus |
| `/niryo_robot/learning_mode/state` | topic | subscribe | `std_msgs/Bool` | modbus |
| `/niryo_robot/collision_detected` | topic | subscribe | `std_msgs/Bool` | modbus |
| `/niryo_robot_hardware_interface/hardware_status` | topic | subscribe | `niryo_robot_msgs/HardwareStatus` | modbus |
| `/niryo_robot/max_velocity_scaling_factor` | topic | subscribe | `std_msgs/Int32` | modbus |
| `/niryo_robot_rpi/storage_status` | topic | subscribe | `niryo_robot_rpi/StorageStatus` | modbus |
| `/niryo_robot/conveyor/feedback` | topic | subscribe | `conveyor_interface/ConveyorFeedbackArray` | modbus |
| `/niryo_robot_tools_commander/current_id` | topic | subscribe | `std_msgs/Int32` | modbus |
| `/niryo_robot_tools_commander/tcp` | topic | subscribe | `niryo_robot_tools_commander/TCP` | modbus |
| `/niryo_robot_hardware/tools/motor` | topic | subscribe | `tools_interface/Tool` | modbus |
| `/niryo_robot_status/robot_status` | topic | subscribe | `niryo_robot_status/RobotStatus` | modbus |
| `/niryo_robot_sound/sound_database` | topic | subscribe | `niryo_robot_sound/SoundList` | internal |
| `/niryo_robot_sound/sound` | topic | subscribe | `std_msgs/String` | internal |
| `/niryo_robot_hardware_interface/end_effector_interface/custom_button_status` | topic | subscribe | `end_effector_interface/EEButtonStatus` | internal |
| `/niryo_robot_rpi/get_digital_io` | service | client | `niryo_robot_rpi/GetDigitalIO` | modbus |
| `/niryo_robot_rpi/set_digital_io` | service | client | `niryo_robot_rpi/SetDigitalIO` | modbus |
| `/niryo_robot_rpi/get_analog_io` | service | client | `niryo_robot_rpi/GetAnalogIO` | modbus |
| `/niryo_robot_rpi/set_analog_io` | service | client | `niryo_robot_rpi/SetAnalogIO` | modbus |
| `/niryo_robot_tools_commander/update_tool` | service | client | `niryo_robot_msgs/Trigger` | modbus |
| `/niryo_robot_tools_commander/action_server` | action | client | `niryo_robot_tools_commander/Tool` | modbus |
| `/niryo_robot_tools_commander/enable_tcp` | service | client | `niryo_robot_msgs/SetBool` | modbus |
| `/niryo_robot_tools_commander/set_tcp` | service | client | `niryo_robot_tools_commander/SetTCP` | modbus |
| `/niryo_robot/conveyor/ping_and_set_conveyor` | service | client | `conveyor_interface/SetConveyor` | modbus |
| `/niryo_robot/conveyor/control_conveyor` | service | client | `conveyor_interface/ControlConveyor` | modbus |
| `/niryo_robot_arm_commander/robot_action` | action | client | `niryo_robot_arm_commander/RobotMove` | modbus |
| `/niryo_robot_arm_commander/stop_command` | service | client | `niryo_robot_msgs/Trigger` | modbus |
| `/niryo_robot/learning_mode/activate` | service | client | `niryo_robot_msgs/SetBool` | modbus |
| `/niryo_robot/joints_interface/request_new_calibration` | service | client | `niryo_robot_msgs/Trigger` | modbus |
| `/niryo_robot/joints_interface/calibrate_motors` | service | client | `niryo_robot_msgs/SetInt` | modbus |
| `/niryo_robot_arm_commander/set_max_velocity_scaling_factor` | service | client | `niryo_robot_msgs/SetInt` | modbus |
| `/niryo_robot_vision/obj_detection_rel` | service | client | `niryo_robot_vision/ObjDetection` | modbus |
| `/niryo_robot_poses_handlers/get_workspace_ratio` | service | client | `niryo_robot_poses_handlers/GetWorkspaceRatio` | modbus |
| `/niryo_robot_poses_handlers/get_target_pose` | service | client | `niryo_robot_poses_handlers/GetTargetPose` | modbus |
