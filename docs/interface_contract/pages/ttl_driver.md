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
Type: [`std_msgs/Bool`](types.md#std_msgsbool) · audience: internal

True while the end effector panel reports a collision (always false without end effector). The joints interface already stops the arm on a collision; no node of the stack subscribes to this topic.

<details><summary>Details</summary>

The arm commander subscribes to /niryo_robot/hardware_interface/collision_detected instead: the two names do not match, so it never receives this topic.

</details>

### ttlStepperCalibrationStatus

`#ttl_driver` `#debug`

**Topic** (publish, During a calibration, at each homing status read of the TTL loop (to confirm)) · `/niryo_robot_hardware_interface/ttl_driver/calibration_status`  
latched: yes · queue size: 1  
Type: [`ttl_driver/CalibrationStatus`](types.md#ttl_drivercalibrationstatus) · audience: debug

Calibration (homing) status of the TTL steppers: ids[] and status[] (unknown, calibrating, calibrated, error). A message may contain only the first steppers, the list being published while it is built.

### setDynamixelLeds

`#ttl_driver` `#deprecated`

**Service** (server) · `/niryo_robot/ttl_driver/set_dxl_leds`  
Type: [`niryo_robot_msgs/SetInt`](types.md#niryo_robot_msgssetint) · audience: deprecated_models, internal

Set the LED color of the Dynamixel motors of the configured LED motor type (value 0-7, bitmask 1 red, 2 green, 4 blue). Status SUCCESS or TTL_WRITE_ERROR; no-op SUCCESS in simulation.

Example:

```
rosservice call /niryo_robot/ttl_driver/set_dxl_leds "value: 2"
```

### writeTtlRegister

`#ttl_driver` `#debug`

**Service** (server) · `/niryo_robot/ttl_driver/send_custom_value`  
Type: [`ttl_driver/WriteCustomValue`](types.md#ttl_driverwritecustomvalue) · audience: internal, debug

Write a raw register of a TTL device: id, reg_address, value, byte_number (1, 2 or 4).

Example:

```
rosservice call /niryo_robot/ttl_driver/send_custom_value "{id: 5, value: 200, reg_address: 112, byte_number: 4}"
```

### readTtlRegister

`#ttl_driver` `#debug`

**Service** (server) · `/niryo_robot/ttl_driver/read_custom_value`  
Type: [`ttl_driver/ReadCustomValue`](types.md#ttl_driverreadcustomvalue) · audience: debug

Read a raw register of a TTL device: id, reg_address, byte_number (1, 2 or 4).

Example:

```
rosservice call /niryo_robot/ttl_driver/read_custom_value "{id: 5, reg_address: 112, byte_number: 4}"
```

### readDynamixelPid

`#ttl_driver` `#debug`

**Service** (server) · `/niryo_robot/ttl_driver/read_pid_value`  
Type: [`ttl_driver/ReadPIDValue`](types.md#ttl_driverreadpidvalue) · audience: debug

Read the position P/I/D, velocity P/I and feed-forward 1/2 gains of a Dynamixel motor (raw register values).

Example:

```
rosservice call /niryo_robot/ttl_driver/read_pid_value "id: 5"
```

### writeDynamixelPid

`#ttl_driver` `#debug`

**Service** (server) · `/niryo_robot/ttl_driver/write_pid_value`  
Type: [`ttl_driver/WritePIDValue`](types.md#ttl_driverwritepidvalue) · audience: debug

Queue a write of the PID / feed-forward gains and the velocity / acceleration profiles of a Dynamixel motor. SUCCESS only means the command was queued.

### readStepperVelocityProfile

`#ttl_driver` `#debug`

**Service** (server) · `/niryo_robot/ttl_driver/read_velocity_profile`  
Type: [`ttl_driver/ReadVelocityProfile`](types.md#ttl_driverreadvelocityprofile) · audience: debug

Read the velocity profile of a TTL stepper, converted to rad/s (v_start, v_1, v_max, v_stop) and rad/s^2 (a_1, a_max, d_max, d_1).

Example:

```
rosservice call /niryo_robot/ttl_driver/read_velocity_profile "id: 2"
```

### writeStepperVelocityProfile

`#ttl_driver` `#debug`

**Service** (server) · `/niryo_robot/ttl_driver/write_velocity_profile`  
Type: [`ttl_driver/WriteVelocityProfile`](types.md#ttl_driverwritevelocityprofile) · audience: debug

Queue a write of the velocity profile of a TTL stepper (rad/s, rad/s^2). SUCCESS only means the command was queued.

## Dependencies

None.
