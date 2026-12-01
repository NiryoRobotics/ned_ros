# Tools interface

Node `/niryo_robot_hardware_interface`<br>`(sub-namespace /niryo_robot_hardware_interface/tools_interface)` · status **active**

Dynamixel tools on the TTL bus (grippers, vacuum pump, electromagnet...): detection, low-level commands and connection state. Driven by niryo_robot_tools_commander.

_Generated from `components/tools_interface.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`toolMotorStatus`](#toolmotorstatus) | topic | `/niryo_robot_hardware/tools/motor` | all | ✓ / ✓ |
| [`detectToolMotor`](#detecttoolmotor) | service | `/niryo_robot/tools/ping_and_set_dxl_tool` | all | ✓ / ✓ |
| [`controlGripperMotor`](#controlgrippermotor) | service | `/niryo_robot/tools/control_gripper` | all | ✓ / ✓ |
| [`openGripperMotor`](#opengrippermotor) | service | `/niryo_robot/tools/open_gripper` | all | ✓ / ✓ |
| [`closeGripperMotor`](#closegrippermotor) | service | `/niryo_robot/tools/close_gripper` | all | ✓ / ✓ |
| [`pullVacuumPumpMotor`](#pullvacuumpumpmotor) | service | `/niryo_robot/tools/pull_air_vacuum_pump` | all | ✓ / ✓ |
| [`pushVacuumPumpMotor`](#pushvacuumpumpmotor) | service | `/niryo_robot/tools/push_air_vacuum_pump` | all | ✓ / ✓ |
| [`rebootToolMotor`](#reboottoolmotor) | service | `/niryo_robot/tools/reboot` | all | ✓ / ✓ |
| [`setSimulatedTool`](#setsimulatedtool) | service | `/niryo_robot/tools/change` | all | ✗ / ✓ |

### toolMotorStatus

`#tools_interface`

**Topic** (publish, 2 Hz) · `/niryo_robot_hardware/tools/motor`  
latched: yes · queue size: 1  
Type: `tools_interface/Tool` · audience: internal

Current tool: id (-1 / 0 if none), motor type, position and state (ping, gripper or vacuum pump state). The tool is unset after 3 consecutive failed pings.

<details><summary>Definition (from the interface file)</summary>

```
int8 id

int8 NO_MOTOR = 0
int8 STEPPER = 1
int8 XL430 = 2
int8 XL320 = 3
int8 XL330 = 4
int8 XC430 = 5
int8 XM430 = 6
int8 FAKE_DXL_MOTOR = 20

int8 motor_type

int16 position

int8 TOOL_STATE_PING_OK       = 1
int8 TOOL_STATE_PING_ERROR    = 2
int8 TOOL_STATE_WRONG_ID      = 3
int8 TOOL_STATE_TIMEOUT       = 4

int8 GRIPPER_STATE_OK      = 18

int8 VACUUM_PUMP_STATE_PULLED = 32
int8 VACUUM_PUMP_STATE_PUSHED = 33

int8 state
```
</details>

### detectToolMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/ping_and_set_dxl_tool`  
Type: `tools_interface/PingDxlTool` · audience: internal

Scan the TTL bus for a known tool, register and initialize it. Returns the tool (id -1 if none) and its state.

<details><summary>Definition (from the interface file)</summary>

```
---
int8 state
tools_interface/Tool tool
```
</details>

<details><summary>Nested type <code>tools_interface/Tool</code></summary>

```
int8 id

int8 NO_MOTOR = 0
int8 STEPPER = 1
int8 XL430 = 2
int8 XL320 = 3
int8 XL330 = 4
int8 XC430 = 5
int8 XM430 = 6
int8 FAKE_DXL_MOTOR = 20

int8 motor_type

int16 position

int8 TOOL_STATE_PING_OK       = 1
int8 TOOL_STATE_PING_ERROR    = 2
int8 TOOL_STATE_WRONG_ID      = 3
int8 TOOL_STATE_TIMEOUT       = 4

int8 GRIPPER_STATE_OK      = 18

int8 VACUUM_PUMP_STATE_PULLED = 32
int8 VACUUM_PUMP_STATE_PUSHED = 33

int8 state
```
</details>

### controlGripperMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/control_gripper`  
Type: `tools_interface/ToolCommand` · audience: clients, internal

Move the gripper id to position at speed with max_torque, wait until it stops, then apply hold_torque. Returns GRIPPER_STATE_OK, TIMEOUT, HARDWARE_ERROR or WRONG_ID.

Example:

```
rosservice call /niryo_robot/tools/control_gripper "{id: 11, position: 2300, speed: 500, hold_torque: 20, max_torque: 100}"
```

<details><summary>Definition (from the interface file)</summary>

```
uint8 id

uint16 position
uint16 speed
int16 hold_torque
int16 max_torque
---
uint8 state
```
</details>

### openGripperMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/open_gripper`  
Type: `tools_interface/ToolCommand` · audience: internal

Same behaviour as control_gripper.

<details><summary>Definition (from the interface file)</summary>

```
uint8 id

uint16 position
uint16 speed
int16 hold_torque
int16 max_torque
---
uint8 state
```
</details>

### closeGripperMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/close_gripper`  
Type: `tools_interface/ToolCommand` · audience: internal

Same behaviour as control_gripper.

<details><summary>Definition (from the interface file)</summary>

```
uint8 id

uint16 position
uint16 speed
int16 hold_torque
int16 max_torque
---
uint8 state
```
</details>

### pullVacuumPumpMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/pull_air_vacuum_pump`  
Type: `tools_interface/ToolCommand` · audience: internal

Vacuum pump id: move to position with max_torque, wait, then hold with hold_torque. Returns VACUUM_PUMP_STATE_PULLED or WRONG_ID.

<details><summary>Definition (from the interface file)</summary>

```
uint8 id

uint16 position
uint16 speed
int16 hold_torque
int16 max_torque
---
uint8 state
```
</details>

### pushVacuumPumpMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/push_air_vacuum_pump`  
Type: `tools_interface/ToolCommand` · audience: internal

Vacuum pump id: move to position with max_torque, wait, then release the torque. Returns VACUUM_PUMP_STATE_PUSHED or WRONG_ID.

<details><summary>Definition (from the interface file)</summary>

```
uint8 id

uint16 position
uint16 speed
int16 hold_torque
int16 max_torque
---
uint8 state
```
</details>

### rebootToolMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/reboot`  
Type: `niryo_robot_msgs/Trigger` · audience: clients, internal

Reboot the tool motor and reinitialize it. TOOL_FAILURE on error, SUCCESS "No Tool" without tool.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

### setSimulatedTool

`#tools_interface` `#simulation`

**Service** (server) · `/niryo_robot/tools/change`  
Type: `niryo_robot_msgs/SetInt` · audience: simulation, clients

Simulation only: change the id of the simulated tool (0 = no tool), then ping and set it. TOOL_ID_INVALID for an unknown id.

Example:

```
rosservice call /niryo_robot/tools/change "value: 11"
```

<details><summary>Definition (from the interface file)</summary>

```
int32 value
---
int32 status
string message
```
</details>

## Dependencies

None.
