# End effector interface

Node `/niryo_robot_hardware_interface`<br>`(sub-namespace /niryo_robot_hardware_interface/end_effector_interface)` · status **active**

End effector panel of Ned2 / Ned3 Pro (TTL board): buttons (free drive, save position, custom), digital input / output, collision detection.

_Generated from `components/end_effector_interface.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`freeDriveButtonStatus`](#freedrivebuttonstatus) | topic | `/niryo_robot_hardware_interface/end_effector_interface/free_drive_button_status` | ned2, ned3_pro | ✓ / ✓ |
| [`savePositionButtonStatus`](#savepositionbuttonstatus) | topic | `/niryo_robot_hardware_interface/end_effector_interface/save_pos_button_status` | ned2, ned3_pro | ✓ / ✓ |
| [`customButtonStatus`](#custombuttonstatus) | topic | `/niryo_robot_hardware_interface/end_effector_interface/custom_button_status` | ned2, ned3_pro | ✓ / ✓ |
| [`endEffectorIoStatus`](#endeffectoriostatus) | topic | `/niryo_robot_hardware_interface/end_effector_interface/io_state` | ned2, ned3_pro | ✓ / ✓ |
| [`setEndEffectorDigitalOutput`](#setendeffectordigitaloutput) | service | `/niryo_robot_hardware_interface/end_effector_interface/set_ee_io_state` | ned2, ned3_pro | ✓ / ✓ |
| [`setEndEffectorDigitalInput`](#setendeffectordigitalinput) | service | `/niryo_robot_hardware_interface/end_effector_interface/set_ee_di_state` | ned2, ned3_pro | ✗ / ✓ |

### freeDriveButtonStatus

`#end_effector_interface`

**Topic** (publish, Up to 40 Hz, only when an action is pending) · `/niryo_robot_hardware_interface/end_effector_interface/free_drive_button_status`  
latched: yes · queue size: 10  
Type: `end_effector_interface/EEButtonStatus` · audience: internal

Last action of the free drive button (handle held, single / double / long push): one message per action. Not published in simulation.

<details><summary>Definition (from the interface file)</summary>

```
uint8 HANDLE_HELD_ACTION=0
uint8 LONG_PUSH_ACTION=1
uint8 SINGLE_PUSH_ACTION=2
uint8 DOUBLE_PUSH_ACTION=3
uint8 NO_ACTION=100

uint8 action
```
</details>

### savePositionButtonStatus

`#end_effector_interface`

**Topic** (publish, Up to 40 Hz, only when an action is pending) · `/niryo_robot_hardware_interface/end_effector_interface/save_pos_button_status`  
latched: yes · queue size: 10  
Type: `end_effector_interface/EEButtonStatus` · audience: internal

Last action of the save position button (handle held, single / double / long push): one message per action. Not published in simulation.

<details><summary>Definition (from the interface file)</summary>

```
uint8 HANDLE_HELD_ACTION=0
uint8 LONG_PUSH_ACTION=1
uint8 SINGLE_PUSH_ACTION=2
uint8 DOUBLE_PUSH_ACTION=3
uint8 NO_ACTION=100

uint8 action
```
</details>

### customButtonStatus

`#end_effector_interface`

**Topic** (publish, Up to 40 Hz, only when an action is pending) · `/niryo_robot_hardware_interface/end_effector_interface/custom_button_status`  
latched: yes · queue size: 10  
Type: `end_effector_interface/EEButtonStatus` · audience: clients, internal

Last action of the custom button (handle held, single / double / long push): one message per action. Not published in simulation.

<details><summary>Definition (from the interface file)</summary>

```
uint8 HANDLE_HELD_ACTION=0
uint8 LONG_PUSH_ACTION=1
uint8 SINGLE_PUSH_ACTION=2
uint8 DOUBLE_PUSH_ACTION=3
uint8 NO_ACTION=100

uint8 action
```
</details>

### endEffectorIoStatus

`#end_effector_interface`

**Topic** (publish, 40 Hz) · `/niryo_robot_hardware_interface/end_effector_interface/io_state`  
latched: yes · queue size: 10  
Type: `end_effector_interface/EEIOState` · audience: internal

State of the end effector digital input and output (bool).

<details><summary>Definition (from the interface file)</summary>

```
bool digital_input
bool digital_output
```
</details>

### setEndEffectorDigitalOutput

`#end_effector_interface`

**Service** (server) · `/niryo_robot_hardware_interface/end_effector_interface/set_ee_io_state`  
Type: `end_effector_interface/SetEEDigitalOut` · audience: internal

Set the end effector digital output. Returns state true once the command is queued; the service call fails if the end effector is not detected.

Example:

```
rosservice call /niryo_robot_hardware_interface/end_effector_interface/set_ee_io_state "data: true"
```

<details><summary>Definition (from the interface file)</summary>

```
bool data
---
bool state
```
</details>

### setEndEffectorDigitalInput

`#end_effector_interface` `#simulation`

**Service** (server) · `/niryo_robot_hardware_interface/end_effector_interface/set_ee_di_state`  
Type: `niryo_robot_msgs/SetBool` · audience: internal, simulation

Force the end effector digital input value (meant for the simulated end effector). SUCCESS once queued; the call fails with HARDWARE_NOT_SUPPORTED without end effector.

<details><summary>Definition (from the interface file)</summary>

```
bool value
---
int32 status
string message
```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot/simulation_mode` | parameter | read | `bool` | internal |
