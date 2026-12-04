# ROS control

Node `/niryo_robot_hardware_interface (controller manager)`<br>`/controller_spawner` · status **active**

ros_control controllers of the arm, run by the controller manager of the joints interface: joint_state_controller and niryo_robot_follow_joint_trajectory_controller (position trajectory controller, joints joint_1..joint_6).

_Generated from `components/ros_control.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`jointStatesStream`](#jointstatesstream) | topic | `/joint_states` | all | ✓ / ✓ |
| [`followJointTrajectory`](#followjointtrajectory) | action | `/niryo_robot_follow_joint_trajectory_controller/follow_joint_trajectory` | all | ✓ / ✓ |
| [`trajectoryControllerStatus`](#trajectorycontrollerstatus) | topic | `/niryo_robot_follow_joint_trajectory_controller/state` | all | ✓ / ✓ |
| [`getTrajectoryPointAtTime`](#gettrajectorypointattime) | service | `/niryo_robot_follow_joint_trajectory_controller/query_state` | all | ✓ / ✓ |
| [`listControllers`](#listcontrollers) | service | `/controller_manager/list_controllers` | all | ✓ / ✓ |
| [`listControllerTypes`](#listcontrollertypes) | service | `/controller_manager/list_controller_types` | all | ✓ / ✓ |
| [`loadController`](#loadcontroller) | service | `/controller_manager/load_controller` | all | ✓ / ✓ |
| [`unloadController`](#unloadcontroller) | service | `/controller_manager/unload_controller` | all | ✓ / ✓ |
| [`switchController`](#switchcontroller) | service | `/controller_manager/switch_controller` | all | ✓ / ✓ |
| [`reloadControllerLibraries`](#reloadcontrollerlibraries) | service | `/controller_manager/reload_controller_libraries` | all | ✓ / ✓ |

### jointStatesStream

`#ros_control`

**Topic** (publish, 50 Hz) · `/joint_states`  
latched: no · queue size: 4  
Type: [`sensor_msgs/JointState`](types.md#sensor_msgsjointstate) · audience: clients, modbus, internal

Position (rad), velocity and effort of joint_1..joint_6 as read by the hardware interface.

### followJointTrajectory

`#ros_control`

**Action** (server, Feedback 10 Hz) · `/niryo_robot_follow_joint_trajectory_controller/follow_joint_trajectory`  
Type: [`control_msgs/FollowJointTrajectoryAction`](types.md#control_msgsfollowjointtrajectoryaction) · audience: clients, internal

Execute a joint trajectory (partial joints goals allowed). The commands are written to the motors only when the learning mode is off and the robot is calibrated.

<details><summary>Details</summary>

The path tolerance is disabled on Ned3 Pro.

</details>

### trajectoryControllerStatus

`#ros_control`

**Topic** (publish, 20 Hz) · `/niryo_robot_follow_joint_trajectory_controller/state`  
latched: no · queue size: 1  
Type: [`control_msgs/JointTrajectoryControllerState`](types.md#control_msgsjointtrajectorycontrollerstate) · audience: internal

Desired, actual and error positions / velocities of the joints of the trajectory controller.

### getTrajectoryPointAtTime

`#ros_control` `#debug`

**Service** (server) · `/niryo_robot_follow_joint_trajectory_controller/query_state`  
Type: [`control_msgs/QueryTrajectoryState`](types.md#control_msgsquerytrajectorystate) · audience: debug

Position / velocity / acceleration of the active trajectory at a given time.

### listControllers

`#ros_control` `#debug`

**Service** (server) · `/controller_manager/list_controllers`  
Type: [`controller_manager_msgs/ListControllers`](types.md#controller_manager_msgslistcontrollers) · audience: debug

List the loaded controllers and their state.

### listControllerTypes

`#ros_control` `#debug`

**Service** (server) · `/controller_manager/list_controller_types`  
Type: [`controller_manager_msgs/ListControllerTypes`](types.md#controller_manager_msgslistcontrollertypes) · audience: debug

List the available controller types.

### loadController

`#ros_control`

**Service** (server) · `/controller_manager/load_controller`  
Type: [`controller_manager_msgs/LoadController`](types.md#controller_manager_msgsloadcontroller) · audience: internal

Load a controller from its parameters.

### unloadController

`#ros_control`

**Service** (server) · `/controller_manager/unload_controller`  
Type: [`controller_manager_msgs/UnloadController`](types.md#controller_manager_msgsunloadcontroller) · audience: internal

Unload a controller.

### switchController

`#ros_control`

**Service** (server) · `/controller_manager/switch_controller`  
Type: [`controller_manager_msgs/SwitchController`](types.md#controller_manager_msgsswitchcontroller) · audience: internal

Start / stop controllers.

### reloadControllerLibraries

`#ros_control` `#debug`

**Service** (server) · `/controller_manager/reload_controller_libraries`  
Type: [`controller_manager_msgs/ReloadControllerLibraries`](types.md#controller_manager_msgsreloadcontrollerlibraries) · audience: debug

Reload the controller plugins (requires the controllers to be unloaded).

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_follow_joint_trajectory_controller/command` | topic | subscribe | `trajectory_msgs/JointTrajectory` | internal |
| `/niryo_robot_follow_joint_trajectory_controller` | parameter | read | `dict` | internal |
