# TTL driver

Node `/niryo_robot_hardware_interface`<br>`(sub-namespace /niryo_robot_hardware_interface/ttl_driver)` · status **active**

Driver of the TTL (Dynamixel protocol 2.0) bus: Dynamixel motors, TTL steppers (Ned2 / Ned3 Pro), end effector panel, tools and TTL conveyors.

_Generated from `components/ttl_driver.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`endEffectorCollisionStatus`](#endeffectorcollisionstatus) | topic | `/niryo_robot/end_effector_interface/collision_detected` | ned2, ned3_pro | ✓ / ✓ |
| [`ttlStepperCalibrationStatus`](#ttlsteppercalibrationstatus) | topic | `/niryo_robot_hardware_interface/ttl_driver/calibration_status` | ned2, ned3_pro | ✓ / ✓ |
| [`setDynamixelLeds`](#setdynamixelleds) | service | `/niryo_robot/ttl_driver/set_dxl_leds` | all | ✓ / ✓ |
| [`writeTtlRegister`](#writettlregister) | service | `/niryo_robot/ttl_driver/send_custom_value` | all | ✓ / ✓ |
| [`readTtlRegister`](#readttlregister) | service | `/niryo_robot/ttl_driver/read_custom_value` | all | ✓ / ✓ |
| [`readDynamixelPid`](#readdynamixelpid) | service | `/niryo_robot/ttl_driver/read_pid_value` | all | ✓ / ✓ |
| [`writeDynamixelPid`](#writedynamixelpid) | service | `/niryo_robot/ttl_driver/write_pid_value` | all | ✓ / ✓ |
| [`readStepperVelocityProfile`](#readsteppervelocityprofile) | service | `/niryo_robot/ttl_driver/read_velocity_profile` | ned2, ned3_pro | ✓ / ✓ |
| [`writeStepperVelocityProfile`](#writesteppervelocityprofile) | service | `/niryo_robot/ttl_driver/write_velocity_profile` | ned2, ned3_pro | ✓ / ✓ |

### endEffectorCollisionStatus

`#ttl_driver`

**Topic** (publish, 100 Hz) · `/niryo_robot/end_effector_interface/collision_detected`  
latched: yes · queue size: 1  
Type: `std_msgs/Bool` · audience: internal

True while the end effector panel reports a collision (always false without end effector). The joints interface already stops the arm on a collision; no node of the stack subscribes to this topic.

<details><summary>Details</summary>

The arm commander subscribes to /niryo_robot/hardware_interface/collision_detected instead: the two names do not match, so it never receives this topic.

</details>

<details><summary>Definition (from the interface file)</summary>

```
bool data
```
</details>

### ttlStepperCalibrationStatus

`#ttl_driver` `#debug`

**Topic** (publish, During a calibration, at each homing status read of the TTL loop (to confirm)) · `/niryo_robot_hardware_interface/ttl_driver/calibration_status`  
latched: yes · queue size: 1  
Type: `ttl_driver/CalibrationStatus` · audience: debug

Calibration (homing) status of the TTL steppers: ids[] and status[] (unknown, calibrating, calibrated, error). A message may contain only the first steppers, the list being published while it is built.

<details><summary>Definition (from the interface file)</summary>

```
uint16 CALIBRATING = 2
uint16 CALIBRATED = 4
uint16 CALIBRATION_ERROR = 8
uint16 UNKNOWN = 0

uint16[] ids
uint16[] status
```
</details>

### setDynamixelLeds

`#ttl_driver` `#deprecated`

**Service** (server) · `/niryo_robot/ttl_driver/set_dxl_leds`  
Type: `niryo_robot_msgs/SetInt` · audience: deprecated_models, internal

Set the LED color of the Dynamixel motors of the configured LED motor type (value 0-7, bitmask 1 red, 2 green, 4 blue). Status SUCCESS or TTL_WRITE_ERROR; no-op SUCCESS in simulation.

Example:

```
rosservice call /niryo_robot/ttl_driver/set_dxl_leds "value: 2"
```

<details><summary>Definition (from the interface file)</summary>

```
int32 value
---
int32 status
string message
```
</details>

### writeTtlRegister

`#ttl_driver` `#debug`

**Service** (server) · `/niryo_robot/ttl_driver/send_custom_value`  
Type: `ttl_driver/WriteCustomValue` · audience: internal, debug

Write a raw register of a TTL device: id, reg_address, value, byte_number (1, 2 or 4).

Example:

```
rosservice call /niryo_robot/ttl_driver/send_custom_value "{id: 5, value: 200, reg_address: 112, byte_number: 4}"
```

<details><summary>Definition (from the interface file)</summary>

```
# Check XL-320 and XL-430 reference doc for
# the complete register table

uint8 id
int32 value
int32 reg_address
int32 byte_number
---
int32 status
string message
```
</details>

### readTtlRegister

`#ttl_driver` `#debug`

**Service** (server) · `/niryo_robot/ttl_driver/read_custom_value`  
Type: `ttl_driver/ReadCustomValue` · audience: debug

Read a raw register of a TTL device: id, reg_address, byte_number (1, 2 or 4).

Example:

```
rosservice call /niryo_robot/ttl_driver/read_custom_value "{id: 5, reg_address: 112, byte_number: 4}"
```

<details><summary>Definition (from the interface file)</summary>

```
# Check XL-320 and XL-430 reference doc for
# the complete register table

uint8 id
int32 reg_address
int32 byte_number
---
int32 value
int32 status
string message
```
</details>

### readDynamixelPid

`#ttl_driver` `#debug`

**Service** (server) · `/niryo_robot/ttl_driver/read_pid_value`  
Type: `ttl_driver/ReadPIDValue` · audience: debug

Read the position P/I/D, velocity P/I and feed-forward 1/2 gains of a Dynamixel motor (raw register values).

Example:

```
rosservice call /niryo_robot/ttl_driver/read_pid_value "id: 5"
```

<details><summary>Definition (from the interface file)</summary>

```
# Check XL-XXX motors reference doc for
# the complete register table

uint8 id
---
uint16 pos_p_gain
uint16 pos_i_gain
uint16 pos_d_gain

uint16 vel_p_gain
uint16 vel_i_gain

uint16 ff1_gain
uint16 ff2_gain

int32 status
string message
```
</details>

### writeDynamixelPid

`#ttl_driver` `#debug`

**Service** (server) · `/niryo_robot/ttl_driver/write_pid_value`  
Type: `ttl_driver/WritePIDValue` · audience: debug

Queue a write of the PID / feed-forward gains and the velocity / acceleration profiles of a Dynamixel motor. SUCCESS only means the command was queued.

<details><summary>Definition (from the interface file)</summary>

```
# Check XL-XXX motors reference doc for
# the complete register table

uint8 id
uint16 pos_p_gain
uint16 pos_i_gain
uint16 pos_d_gain

uint16 vel_p_gain
uint16 vel_i_gain

uint16 ff1_gain
uint16 ff2_gain

# vel and acc profile for dxl
uint32 vel_profile
uint32 acc_profile
---
int32 status
string message
```
</details>

### readStepperVelocityProfile

`#ttl_driver` `#debug`

**Service** (server) · `/niryo_robot/ttl_driver/read_velocity_profile`  
Type: `ttl_driver/ReadVelocityProfile` · audience: debug

Read the velocity profile of a TTL stepper, converted to rad/s (v_start, v_1, v_max, v_stop) and rad/s^2 (a_1, a_max, d_max, d_1).

Example:

```
rosservice call /niryo_robot/ttl_driver/read_velocity_profile "id: 2"
```

<details><summary>Definition (from the interface file)</summary>

```
# Check stepper ttl reference doc for
# the complete register table

uint8 id
---
float64 v_start

float64 a_1
float64 v_1

float64 a_max
float64 v_max
float64 d_max

float64 d_1

float64 v_stop

int32 status
string message
```
</details>

### writeStepperVelocityProfile

`#ttl_driver` `#debug`

**Service** (server) · `/niryo_robot/ttl_driver/write_velocity_profile`  
Type: `ttl_driver/WriteVelocityProfile` · audience: debug

Queue a write of the velocity profile of a TTL stepper (rad/s, rad/s^2). SUCCESS only means the command was queued.

<details><summary>Definition (from the interface file)</summary>

```
# Check stepper ttl reference doc for
# the complete register table

uint8 id

float64 v_start

float64 a_1
float64 v_1

float64 a_max
float64 v_max
float64 d_max

float64 d_1

float64 v_stop
---
int32 status
string message
```
</details>

## Dependencies

None.
