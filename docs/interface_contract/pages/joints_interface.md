# Joints interface

Node `/niryo_robot_hardware_interface`<br>`(sub-namespace /niryo_robot_hardware_interface/joints_interface)` · status **active**

ros_control hardware interface of the 6 arm joints (TTL steppers / Dynamixel, or CAN steppers on Niryo One / Ned): controller manager loop, calibration, learning mode (torque off), custom home position.

_Generated from `components/joints_interface.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`calibrateMotors`](#calibratemotors) | service | `/niryo_robot/joints_interface/calibrate_motors` | all | ✓ / ✓ |
| [`requestNewCalibration`](#requestnewcalibration) | service | `/niryo_robot/joints_interface/request_new_calibration` | all | ✓ / ✓ |
| [`factoryCalibrateMotors`](#factorycalibratemotors) | service | `/niryo_robot/joints_interface/factory_calibrate_motors` | ned3_pro | ✓ / ✓ |
| [`resetTrajectoryController`](#resettrajectorycontroller) | service | `/niryo_robot/joints_interface/steppers_reset_controller` | all | ✓ / ✓ |
| [`enableLearningMode`](#enablelearningmode) | service | `/niryo_robot/learning_mode/activate` | all | ✓ / ✓ |
| [`learningModeStatus`](#learningmodestatus) | topic | `/niryo_robot/learning_mode/state` | all | ✓ / ✓ |
| [`getHomePosition`](#gethomeposition) | service | `/niryo_robot_joints_interface/get_home_position` | all | ✓ / ✓ |
| [`setHomePosition`](#sethomeposition) | service | `/niryo_robot_joints_interface/set_home_position` | all | ✓ / ✓ |
| [`resetHomePosition`](#resethomeposition) | service | `/niryo_robot_joints_interface/reset_home_position` | all | ✓ / ✓ |
| [`jointStepperConfigParam`](#jointstepperconfigparam) | parameter | `/niryo_robot_hardware_interface/joints_interface/steppers/stepper_<n>` | all | ✓ / ✓ |
| [`jointDynamixelConfigParam`](#jointdynamixelconfigparam) | parameter | `/niryo_robot_hardware_interface/joints_interface/dynamixels/dxl_<n>` | all | ✓ / ✓ |

### calibrateMotors

`#joints_interface`

**Service** (server) · `/niryo_robot/joints_interface/calibrate_motors`  
Type: `niryo_robot_msgs/SetInt` · audience: clients, modbus, internal

Calibrate the steppers: value 1 = auto calibration, 2 = manual (Niryo One only; accepted as a no-op SUCCESS on the other robots).

<details><summary>Details</summary>

On Niryo One / Ned the learning mode is activated first. The control loop is paused during the calibration and the controller is reset after a success. Status CALIBRATION_NOT_DONE or FAILURE on error.

</details>

Example:

```
rosservice call /niryo_robot/joints_interface/calibrate_motors "value: 1"
```

<details><summary>Definition (from the interface file)</summary>

```
int32 value
---
int32 status
string message
```
</details>

### requestNewCalibration

`#joints_interface`

**Service** (server) · `/niryo_robot/joints_interface/request_new_calibration`  
Type: `niryo_robot_msgs/Trigger` · audience: clients, modbus, internal

Flag the steppers as needing a calibration (hardware_status.calibration_needed becomes true); the calibration itself is started by calibrate_motors.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

### factoryCalibrateMotors

`#joints_interface` `#debug`

**Service** (server) · `/niryo_robot/joints_interface/factory_calibrate_motors`  
Type: `joints_interface/FactoryCalibration` · audience: clients

Ned3 Pro factory calibration of the steppers: START starts it on the given stepper ids, STOP ends it and stores the result. FAILURE on any other hardware version. The control loop is paused during the call.

Example:

```
rosservice call /niryo_robot/joints_interface/factory_calibrate_motors "{command: 2, ids: [2, 3, 4]}"
```

<details><summary>Definition (from the interface file)</summary>

```
int8 START=2
int8 STOP=4

uint8 command
uint8[] ids
---
int32 status
string message
```
</details>

### resetTrajectoryController

`#joints_interface`

**Service** (server) · `/niryo_robot/joints_interface/steppers_reset_controller`  
Type: `niryo_robot_msgs/Trigger` · audience: internal

Reset the trajectory controller command to the current encoder position. Always SUCCESS.

<details><summary>Details</summary>

Niryo One / Ned: must be called before sending a trajectory, because the steppers may have missed steps; it also resynchronizes the motors. Ned2 / Ned3 Pro: used after a collision; the motor writes are blocked for a short time before the controller is reset.

</details>

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

### enableLearningMode

`#joints_interface`

**Service** (server) · `/niryo_robot/learning_mode/activate`  
Type: `niryo_robot_msgs/SetBool` · audience: clients, modbus, internal

Activate (true: torque off, the arm can be moved by hand) or deactivate (false: torque on) the learning mode.

<details><summary>Details</summary>

Moving with the torque on requires calibrated motors. Refused with CALIBRATION_NOT_DONE during a calibration. Deactivating resets the controller to the current position.

</details>

Example:

```
rosservice call /niryo_robot/learning_mode/activate "value: true"
```

<details><summary>Definition (from the interface file)</summary>

```
bool value
---
int32 status
string message
```
</details>

### learningModeStatus

`#joints_interface`

**Topic** (publish, On change (and once at startup)) · `/niryo_robot/learning_mode/state`  
latched: yes · queue size: 10  
Type: `std_msgs/Bool` · audience: clients, modbus, internal

True when the learning mode is on (torque off). Initial value: true on Niryo One / Ned, false on Ned2 / Ned3 Pro and in simulation.

<details><summary>Definition (from the interface file)</summary>

```
bool data
```
</details>

### getHomePosition

`#joints_interface`

**Service** (server) · `/niryo_robot_joints_interface/get_home_position`  
Type: `niryo_robot_msgs/GetFloatList` · audience: clients

Home position of the 6 joints (rad): the custom one stored in the settings database if all joints have one, otherwise the default home position.

<details><summary>Definition (from the interface file)</summary>

```
---
float32[] values
int32 status
string message
```
</details>

### setHomePosition

`#joints_interface`

**Service** (server) · `/niryo_robot_joints_interface/set_home_position`  
Type: `niryo_robot_msgs/SetFloatList` · audience: clients

Store a custom home position (6 values in rad, each within the joint limits) in the settings database. FAILURE if the count is wrong, a value is out of range or the write to the settings database fails.

Example:

```
rosservice call /niryo_robot_joints_interface/set_home_position "values: [0.0, 0.5, -1.25, 0.0, 0.0, 0.0]"
```

<details><summary>Definition (from the interface file)</summary>

```
float32[] values
---
int32 status
string message
```
</details>

### resetHomePosition

`#joints_interface`

**Service** (server) · `/niryo_robot_joints_interface/reset_home_position`  
Type: `niryo_robot_msgs/Trigger` · audience: clients

Erase the custom home position from the settings database and go back to the default home position. Always SUCCESS.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

### jointStepperConfigParam

`#joints_interface`

**Parameter** (read, Once at startup) · `/niryo_robot_hardware_interface/joints_interface/steppers/stepper_<n>`  
Type: `dict` · audience: internal

Stepper configuration of joint <n>: offset_position, default_home_position, limit_position_min/max (rad), direction, motor_ratio and velocity profile (rad/s, rad/s^2).

<details><summary>Schema</summary>

```
dict, e.g. {motor_ratio: 0.0872, offset_position: -2.9, default_home_position: 0.0, limit_position_min: -2.9, limit_position_max: 2.9, direction: 1, v_start: 0.0, a_1: 2.199, v_1: 0.628, a_max: 4.363, v_max: 1.571, d_max: 4.363, d_1: 2.143, v_stop: 0.0209, torque_percentage: 100}
```
</details>

### jointDynamixelConfigParam

`#joints_interface`

**Parameter** (read, Once at startup) · `/niryo_robot_hardware_interface/joints_interface/dynamixels/dxl_<n>`  
Type: `dict` · audience: internal

Dynamixel configuration of wrist joint <n>: offset, home position, limits, PID and feed-forward gains, velocity and acceleration profiles.

<details><summary>Schema</summary>

```
dict, e.g. {offset_position: -3.1415, default_home_position: 0.0, direction: 1, limit_position_min: -2.093, limit_position_max: 2.089, position_P_gain: 1292, position_I_gain: 163, position_D_gain: 0, velocity_P_gain: 0, velocity_I_gain: 0, FF1_gain: 0, FF2_gain: 0, acceleration_profile: 100, velocity_profile: 200}
```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_system_api_client/settings/get` | service | client | `niryo_robot_system_api_client/GetSettings` | internal |
| `/niryo_robot_system_api_client/settings/set` | service | client | `niryo_robot_system_api_client/SetSettings` | internal |
| `/niryo_robot_follow_joint_trajectory_controller/follow_joint_trajectory/result` | topic | subscribe | `control_msgs/FollowJointTrajectoryActionResult` | internal |
| `/niryo_robot_joints_interface/initialized` | parameter | read_write | `bool` | internal |
| `/niryo_robot/hardware_version` | parameter | read | `string` | internal |
