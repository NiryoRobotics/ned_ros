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
Type: `sensor_msgs/JointState` · audience: clients, modbus, internal

Position (rad), velocity and effort of joint_1..joint_6 as read by the hardware interface.

<details><summary>Definition (from the interface file)</summary>

```
std_msgs/Header header
string[] name
float64[] position
float64[] velocity
float64[] effort
```
</details>

### followJointTrajectory

`#ros_control`

**Action** (server, Feedback 10 Hz) · `/niryo_robot_follow_joint_trajectory_controller/follow_joint_trajectory`  
Type: `control_msgs/FollowJointTrajectory` · audience: clients, internal

Execute a joint trajectory (partial joints goals allowed). The commands are written to the motors only when the learning mode is off and the robot is calibrated.

<details><summary>Details</summary>

The path tolerance is disabled on Ned3 Pro.

</details>

<details><summary>Definition (from the interface file)</summary>

```
trajectory_msgs/JointTrajectory trajectory
JointTolerance[] path_tolerance
JointTolerance[] goal_tolerance
duration goal_time_tolerance
---
int32 error_code
string error_string
---
Header header
string[] joint_names
trajectory_msgs/JointTrajectoryPoint desired
trajectory_msgs/JointTrajectoryPoint actual
trajectory_msgs/JointTrajectoryPoint error
```
</details>

### trajectoryControllerStatus

`#ros_control`

**Topic** (publish, 20 Hz) · `/niryo_robot_follow_joint_trajectory_controller/state`  
latched: no · queue size: 1  
Type: `control_msgs/JointTrajectoryControllerState` · audience: internal

Desired, actual and error positions / velocities of the joints of the trajectory controller.

<details><summary>Definition (from the interface file)</summary>

```
std_msgs/Header header
string[] joint_names
trajectory_msgs/JointTrajectoryPoint desired
trajectory_msgs/JointTrajectoryPoint actual
trajectory_msgs/JointTrajectoryPoint error
```
</details>

### getTrajectoryPointAtTime

`#ros_control` `#debug`

**Service** (server) · `/niryo_robot_follow_joint_trajectory_controller/query_state`  
Type: `control_msgs/QueryTrajectoryState` · audience: debug

Position / velocity / acceleration of the active trajectory at a given time.

<details><summary>Definition (from the interface file)</summary>

```
time time
---
string[] name
float64[] position
float64[] velocity
float64[] acceleration
```
</details>

### listControllers

`#ros_control` `#debug`

**Service** (server) · `/controller_manager/list_controllers`  
Type: `controller_manager_msgs/ListControllers` · audience: debug

List the loaded controllers and their state.

<details><summary>Definition (from the interface file)</summary>

```
---
controller_manager_msgs/ControllerState[] controller
```
</details>

### listControllerTypes

`#ros_control` `#debug`

**Service** (server) · `/controller_manager/list_controller_types`  
Type: `controller_manager_msgs/ListControllerTypes` · audience: debug

List the available controller types.

<details><summary>Definition (from the interface file)</summary>

```
---
string[] types
string[] base_classes
```
</details>

### loadController

`#ros_control`

**Service** (server) · `/controller_manager/load_controller`  
Type: `controller_manager_msgs/LoadController` · audience: internal

Load a controller from its parameters.

<details><summary>Definition (from the interface file)</summary>

```
string name
---
bool ok
```
</details>

### unloadController

`#ros_control`

**Service** (server) · `/controller_manager/unload_controller`  
Type: `controller_manager_msgs/UnloadController` · audience: internal

Unload a controller.

<details><summary>Definition (from the interface file)</summary>

```
string name
---
bool ok
```
</details>

### switchController

`#ros_control`

**Service** (server) · `/controller_manager/switch_controller`  
Type: `controller_manager_msgs/SwitchController` · audience: internal

Start / stop controllers.

<details><summary>Definition (from the interface file)</summary>

```
string[] start_controllers
string[] stop_controllers
int32 strictness
bool start_asap
float64 timeout
---
bool ok
```
</details>

### reloadControllerLibraries

`#ros_control` `#debug`

**Service** (server) · `/controller_manager/reload_controller_libraries`  
Type: `controller_manager_msgs/ReloadControllerLibraries` · audience: debug

Reload the controller plugins (requires the controllers to be unloaded).

<details><summary>Definition (from the interface file)</summary>

```
bool force_kill
---
bool ok
```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_follow_joint_trajectory_controller/command` | topic | subscribe | `trajectory_msgs/JointTrajectory` | internal |
| `/niryo_robot_follow_joint_trajectory_controller` | parameter | read | `dict` | internal |
