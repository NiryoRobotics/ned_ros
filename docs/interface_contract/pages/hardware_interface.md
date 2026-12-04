# Hardware interface

Node `/niryo_robot_hardware_interface` · status **active**

Main low-level node: instantiates the CPU, TTL, CAN, tools, end effector, joints and conveyor interfaces in one process, aggregates the hardware status and firmware versions, and stops / reboots the motors on emergency stop.

_Generated from `components/hardware_interface.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`hardwareStatus`](#hardwarestatus) | topic | `/niryo_robot_hardware_interface/hardware_status` | all | ✓ / ✓ |
| [`softwareVersionsStatus`](#softwareversionsstatus) | topic | `/niryo_robot_hardware_interface/software_version` | all | ✓ / ✓ |
| [`startMotorsReport`](#startmotorsreport) | service | `/niryo_robot_hardware_interface/launch_motors_report` | all | ✓ / ✓ |
| [`stopMotorsReport`](#stopmotorsreport) | service | `/niryo_robot_hardware_interface/stop_motors_report` | all | ✓ / ✓ |
| [`rebootMotors`](#rebootmotors) | service | `/niryo_robot_hardware_interface/reboot_motors` | all | ✓ / ✓ |

### hardwareStatus

`#hardware_interface`

**Topic** (publish, 2 Hz) · `/niryo_robot_hardware_interface/hardware_status`  
latched: no · queue size: 10  
Type: [`niryo_robot_msgs/HardwareStatus`](types.md#niryo_robot_msgshardwarestatus) · audience: clients, modbus, internal

Aggregated hardware status: bus connection, CPU temperature (degC), hardware version, calibration flags, hardware_state, and per motor its type, temperature (degC), voltage (V) and hardware error.

<details><summary>Details</summary>

hardware_state is NORMAL, DEBUG during a motors report or REBOOT during a reboot. The motors are the joints, "End Effector", "Tool" and "Conveyor_<id>". error_message concatenates the CAN and TTL bus errors and, while a board waits for its firmware update, the "Waiting for the firmware update" lines.

</details>

### softwareVersionsStatus

`#hardware_interface`

**Topic** (publish, 2 Hz) · `/niryo_robot_hardware_interface/software_version`  
latched: no · queue size: 10  
Type: [`niryo_robot_msgs/SoftwareVersion`](types.md#niryo_robot_msgssoftwareversion) · audience: clients, internal

Robot software versions: Raspberry Pi image, ROS stack, hardware version, and for each motor board (joints, end effector, tool, conveyors) its name, firmware version and model number.

<details><summary>Details</summary>

While a firmware update is pending, the boards are not initialized and the versions read at startup are published instead.

</details>

### startMotorsReport

`#hardware_interface` `#debug`

**Service** (server) · `/niryo_robot_hardware_interface/launch_motors_report`  
Type: [`niryo_robot_msgs/Trigger`](types.md#niryo_robot_msgstrigger) · audience: debug

Run a motors self test on the TTL bus and, if enabled, the CAN bus; the control loops are paused during the test.

<details><summary>Details</summary>

SUCCESS if every bus is OK, otherwise FAILURE with the status of the steppers and of the Dynamixels in the message. hardware_status shows hardware_state DEBUG during the test, and keeps it after a successful report until stop_motors_report is called.

</details>

### stopMotorsReport

`#hardware_interface` `#debug`

**Service** (server) · `/niryo_robot_hardware_interface/stop_motors_report`  
Type: [`niryo_robot_msgs/Trigger`](types.md#niryo_robot_msgstrigger) · audience: debug

Leave the debug mode of the TTL / CAN drivers (stops a running motors report) and set hardware_state back to NORMAL. Always SUCCESS.

### rebootMotors

`#hardware_interface`

**Service** (server) · `/niryo_robot_hardware_interface/reboot_motors`  
Type: [`niryo_robot_msgs/Trigger`](types.md#niryo_robot_msgstrigger) · audience: clients

Reboot the joint motors, the tool and the end effector (not the CAN steppers). FAILURE lists the interfaces that failed.

<details><summary>Details</summary>

On Ned2 / Ned3 Pro the torque is restored after the reboot; on Ned2 a new calibration is then required. Learning mode is reset to its default (on for Niryo One / Ned, off for Ned2 / Ned3 Pro). Also triggered internally when the robot leaves ESTOP.

</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_status/robot_status` | topic | subscribe | `niryo_robot_status/RobotStatus` | internal |
| `/niryo_robot_arm_commander/robot_action/cancel` | topic | publish | `actionlib_msgs/GoalID` | internal |
| `/niryo_robot_programs_manager_v2/execute_program/cancel` | topic | publish | `actionlib_msgs/GoalID` | internal |
| `/niryo_robot_tools_commander/action_server/cancel` | topic | publish | `actionlib_msgs/GoalID` | internal |
| `/niryo_robot/info/image_version` | parameter | read | `string` | internal |
| `/niryo_robot/info/ros_version` | parameter | read | `string` | internal |
