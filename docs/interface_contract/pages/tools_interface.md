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
Type: [`tools_interface/Tool`](types.md#tools_interfacetool) · audience: internal

Current tool: id (-1 / 0 if none), motor type, position and state (ping state, or result of the last command: GRIPPER_STATE_OPEN / CLOSE / OK, VACUUM_PUMP_STATE_PULLED / PUSHED, TIMEOUT, HARDWARE_ERROR). The tool is unset after 3 consecutive failed pings.

### detectToolMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/ping_and_set_dxl_tool`  
Type: [`tools_interface/PingDxlTool`](types.md#tools_interfacepingdxltool) · audience: internal

Scan the TTL bus for a known tool, register and initialize it. Returns the tool (id -1 if none) and its state.

### controlGripperMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/control_gripper`  
Type: [`tools_interface/ToolCommand`](types.md#tools_interfacetoolcommand) · audience: clients, internal

Move the gripper id to position at speed with max_torque, wait until it stops, then apply hold_torque. Returns GRIPPER_STATE_OK, TIMEOUT, HARDWARE_ERROR or WRONG_ID. On success the tool topic publishes GRIPPER_STATE_OK.

Example:

```
rosservice call /niryo_robot/tools/control_gripper "{id: 11, position: 2300, speed: 500, hold_torque: 20, max_torque: 100}"
```

### openGripperMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/open_gripper`  
Type: [`tools_interface/ToolCommand`](types.md#tools_interfacetoolcommand) · audience: internal

Same motion and returned state as control_gripper. On success the tool topic publishes GRIPPER_STATE_OPEN: the position cannot tell whether a gripper holding an object is open.

### closeGripperMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/close_gripper`  
Type: [`tools_interface/ToolCommand`](types.md#tools_interfacetoolcommand) · audience: internal

Same motion and returned state as control_gripper. On success the tool topic publishes GRIPPER_STATE_CLOSE: the position cannot tell whether a gripper holding an object is closed.

### pullVacuumPumpMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/pull_air_vacuum_pump`  
Type: [`tools_interface/ToolCommand`](types.md#tools_interfacetoolcommand) · audience: internal

Vacuum pump id: move to position with max_torque, wait, then hold with hold_torque. Returns VACUUM_PUMP_STATE_PULLED or WRONG_ID.

### pushVacuumPumpMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/push_air_vacuum_pump`  
Type: [`tools_interface/ToolCommand`](types.md#tools_interfacetoolcommand) · audience: internal

Vacuum pump id: move to position with max_torque, wait, then release the torque. Returns VACUUM_PUMP_STATE_PUSHED or WRONG_ID.

### rebootToolMotor

`#tools_interface`

**Service** (server) · `/niryo_robot/tools/reboot`  
Type: [`niryo_robot_msgs/Trigger`](types.md#niryo_robot_msgstrigger) · audience: clients, internal

Reboot the tool motor and reinitialize it. TOOL_FAILURE on error, SUCCESS "No Tool" without tool.

### setSimulatedTool

`#tools_interface` `#simulation`

**Service** (server) · `/niryo_robot/tools/change`  
Type: [`niryo_robot_msgs/SetInt`](types.md#niryo_robot_msgssetint) · audience: simulation, clients

Simulation only: change the id of the simulated tool (0 = no tool), then ping and set it. TOOL_ID_INVALID for an unknown id.

Example:

```
rosservice call /niryo_robot/tools/change "value: 11"
```

## Dependencies

None.
