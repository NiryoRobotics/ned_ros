# Status

Node `/niryo_robot_status` · status **active**

Robot status: aggregates the hardware status, motion, program, TCP / learning mode / jog states, node liveness and logs into one RobotStatus; heartbeat for system-software. Not launched on Niryo One.

_Generated from `components/status.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`robotStatus`](#robotstatus) | topic | `/niryo_robot_status/robot_status` | ned, ned2, ned3_pro | ✓ / ✓ |
| [`stackHeartbeatEvent`](#stackheartbeatevent) | topic | `/niryo_robot_status/heartbeat` | ned, ned2, ned3_pro | ✓ / ✓ |
| [`announceShutdown`](#announceshutdown) | service | `/niryo_robot_status/advertise_shutdown` | ned, ned2, ned3_pro | ✓ / ✓ |
| [`reportRosWrapperRunning`](#reportroswrapperrunning) | service | `/niryo_robot_status/ping_ros_wrapper` | ned, ned2, ned3_pro | ✓ / ✓ |
| [`motorDebugActiveStatus`](#motordebugactivestatus) | topic | `/niryo_robot_arm_commander/is_debug_motor_active` | ned, ned2, ned3_pro | ✓ / ✓ |

### robotStatus

`#status`

**Topic** (publish, On change (+ 2 Hz while booting when the boot message changes)) · `/niryo_robot_status/robot_status`  
latched: yes · queue size: 10  
Type: [`niryo_robot_status/RobotStatus`](types.md#niryo_robot_statusrobotstatus) · audience: clients, modbus, internal

Global status of the robot (booting, calibration needed, standby, moving, running autonomous, learning mode, pause, collision, motor error, estop, shutdown, update...), logs status, out of bounds flag and message.

### stackHeartbeatEvent

`#status`

**Topic** (publish, 1 Hz) · `/niryo_robot_status/heartbeat`  
latched: no · queue size: 1  
Type: [`std_msgs/Empty`](types.md#std_msgsempty) · audience: system_software

Liveness signal of the stack. system-software considers the stack down after 2 s without it.

### announceShutdown

`#status`

**Service** (server) · `/niryo_robot_status/advertise_shutdown`  
Type: [`niryo_robot_msgs/AdvertiseShutdown`](types.md#niryo_robot_msgsadvertiseshutdown) · audience: system_software, internal

Announce a shutdown, a reboot or an update: the robot status switches to that state (LED ring, sound).

### reportRosWrapperRunning

`#status`

**Service** (server) · `/niryo_robot_status/ping_ros_wrapper`  
Type: [`niryo_robot_msgs/Ping`](types.md#niryo_robot_msgsping) · audience: clients

Tells the status node that a Python ROS wrapper instance started (state true) or stopped (false): while a user program is alive the status is RUNNING_AUTONOMOUS.

<details><summary>Details</summary>

/niryo_robot_user_interface, /system_software_node and /niryo_robot_modbus are ignored.

</details>

### motorDebugActiveStatus

`#status`

**Topic** (subscribe) · `/niryo_robot_arm_commander/is_debug_motor_active`  
No queue_size  
Type: [`std_msgs/Bool`](types.md#std_msgsbool) · audience: internal

Motor debug status. No publisher in the stack.

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_hardware_interface/hardware_status` | topic | subscribe | `niryo_robot_msgs/HardwareStatus` | internal |
| `/niryo_robot_rpi/pause_state` | topic | subscribe | `niryo_robot_arm_commander/PausePlanExecution` | internal |
| `/niryo_robot_arm_commander/is_active` | topic | subscribe | `std_msgs/Bool` | internal |
| `/niryo_robot/jog_interface/is_enabled` | topic | subscribe | `std_msgs/Bool` | internal |
| `/niryo_robot_programs_manager_v2/execute_program/status` | topic | subscribe | `actionlib_msgs/GoalStatusArray` | internal |
| `/niryo_robot_user_interface/is_client_connected` | topic | subscribe | `std_msgs/Bool` | internal |
| `/niryo_robot/learning_mode/state` | topic | subscribe | `std_msgs/Bool` | internal |
| `/niryo_robot/collision_detected` | topic | subscribe | `std_msgs/Bool` | internal |
| `/joint_states` | topic | subscribe | `sensor_msgs/JointState` | internal |
| `/niryo_robot_arm_commander/learning_trajectory` | topic | subscribe | `std_msgs/Bool` | internal |
| `/niryo_robot_rpi/estop_status` | topic | subscribe | `std_msgs/Bool` | internal |
| `/rosout_agg` | topic | subscribe | `rosgraph_msgs/Log` | internal |
| `/niryo_robot_arm_commander/get_joints_limit` | service | client | `niryo_robot_arm_commander/GetJointLimits` | internal |
| `<node>/initialized` | parameter | read | `bool` | internal |
| `/niryo_robot/simulation_mode` | parameter | read | `bool` | internal |
