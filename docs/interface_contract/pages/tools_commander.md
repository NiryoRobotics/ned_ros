# Tools commander

Node `/niryo_robot_tools_commander` · status **active**

Commander of the end effector tools: tool detection, tool action server (gripper, vacuum pump, electromagnet / digital IO tools) and TCP management.

_Generated from `components/tools_commander.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`controlTool`](#controltool) | action | `/niryo_robot_tools_commander/action_server` | all | ✓ / ✓ |
| [`equippedToolIdStatus`](#equippedtoolidstatus) | topic | `/niryo_robot_tools_commander/current_id` | all | ✓ / ✓ |
| [`updateTool`](#updatetool) | service | `/niryo_robot_tools_commander/update_tool` | all | ✓ / ✓ |
| [`equipElectromagnet`](#equipelectromagnet) | service | `/niryo_robot_tools_commander/equip_electromagnet` | all | ✓ / ✓ |
| [`tcpSettingsStatus`](#tcpsettingsstatus) | topic | `/niryo_robot_tools_commander/tcp` | all | ✓ / ✓ |
| [`setTcp`](#settcp) | service | `/niryo_robot_tools_commander/set_tcp` | all | ✓ / ✓ |
| [`resetTcp`](#resettcp) | service | `/niryo_robot_tools_commander/reset_tcp` | all | ✓ / ✓ |
| [`enableTcp`](#enabletcp) | service | `/niryo_robot_tools_commander/enable_tcp` | all | ✓ / ✓ |
| [`toolDefinitionsParam`](#tooldefinitionsparam) | parameter | `/niryo_robot_tools_commander/tool_list` | all | ✓ / ✓ |
| [`toolStateCodesParam`](#toolstatecodesparam) | parameter | `/niryo_robot_tools_commander/state_dict` | all | ✓ / ✓ |
| [`toolsCommanderInitializedParam`](#toolscommanderinitializedparam) | parameter | `/niryo_robot_tools_commander/initialized` | all | ✓ / ✓ |
| [`tfStaticTransformsStream`](#tfstatictransformsstream) | topic | `/tf_static` | all | ✓ / ✓ |

### controlTool

`#tools_commander`

**Action** (server) · `/niryo_robot_tools_commander/action_server`  
Type: [`niryo_robot_tools_commander/ToolAction`](types.md#niryo_robot_tools_commandertoolaction) · audience: clients, modbus

Execute a command on the current tool: open / close a gripper, pull / push air with a vacuum pump, set up / activate / deactivate a digital IO tool (electromagnet).

<details><summary>Details</summary>

tool_id must match the current tool id and the command must be available for that tool, otherwise the goal is aborted (TOOL_FAILURE). speed applies to Niryo One / Ned grippers, max_torque_percentage / hold_torque_percentage to Ned2 / Ned3 Pro grippers, gpio to electromagnet / digital IO tools. No feedback is published.

</details>

Example:

```
rostopic pub -1 /niryo_robot_tools_commander/action_server/goal niryo_robot_tools_commander/ToolActionGoal "{goal: {cmd: {cmd_type: 1, tool_id: 11, speed: 500, max_torque_percentage: 100, hold_torque_percentage: 50}}}"
```

### equippedToolIdStatus

`#tools_commander`

**Topic** (publish, On change) · `/niryo_robot_tools_commander/current_id`  
latched: yes · queue size: 10  
Type: [`std_msgs/Int32`](types.md#std_msgsint32) · audience: clients, modbus, internal

Id of the current tool (0 = no tool, 11/12/13 grippers, 31/32 vacuum pumps, 30 electromagnet...).

### updateTool

`#tools_commander`

**Service** (server) · `/niryo_robot_tools_commander/update_tool`  
Type: [`niryo_robot_msgs/Trigger`](types.md#niryo_robot_msgstrigger) · audience: clients, modbus

Ping the Dynamixel tool and select it as current tool (no tool if none). TOOL_FAILURE if the ping fails, TOOL_ID_INVALID if the id is unknown.

### equipElectromagnet

`#tools_commander`

**Service** (server) · `/niryo_robot_tools_commander/equip_electromagnet`  
Type: [`niryo_robot_msgs/SetInt`](types.md#niryo_robot_msgssetint) · audience: clients

Select the electromagnet (value = its tool id, 30) as current tool: it cannot be detected automatically.

Example:

```
rosservice call /niryo_robot_tools_commander/equip_electromagnet "value: 30"
```

### tcpSettingsStatus

`#tools_commander`

**Topic** (publish, On change) · `/niryo_robot_tools_commander/tcp`  
latched: yes · queue size: 10  
Type: [`niryo_robot_tools_commander/TCP`](types.md#niryo_robot_tools_commandertcp) · audience: clients, modbus, internal

Current TCP: enabled flag and transform tool_link -> TCP (position in m, rpy in rad, quaternion). Republished when the tool or the TCP changes.

### setTcp

`#tools_commander`

**Service** (server) · `/niryo_robot_tools_commander/set_tcp`  
Type: [`niryo_robot_tools_commander/SetTCP`](types.md#niryo_robot_tools_commandersettcp) · audience: clients, modbus

Set a custom TCP relative to tool_link (position in m; orientation as quaternion, or rpy in rad if the quaternion is left empty) and enable it. The tcp_version field is not used.

Example:

```
rosservice call /niryo_robot_tools_commander/set_tcp "{position: {x: 0.05, y: 0.0, z: 0.0}, rpy: {roll: 0.0, pitch: 0.0, yaw: 0.0}}"
```

### resetTcp

`#tools_commander`

**Service** (server) · `/niryo_robot_tools_commander/reset_tcp`  
Type: [`niryo_robot_msgs/Trigger`](types.md#niryo_robot_msgstrigger) · audience: clients

Restore the default TCP of the current tool.

### enableTcp

`#tools_commander`

**Service** (server) · `/niryo_robot_tools_commander/enable_tcp`  
Type: [`niryo_robot_msgs/SetBool`](types.md#niryo_robot_msgssetbool) · audience: clients, modbus

Enable / disable the TCP: when disabled, TCP = tool_link (identity transform).

Example:

```
rosservice call /niryo_robot_tools_commander/enable_tcp "value: true"
```

### toolDefinitionsParam

`#tools_commander`

**Parameter** (read, Once at startup) · `/niryo_robot_tools_commander/tool_list`  
Type: `list` · audience: clients, internal

Tool definitions (id, name, type, transformation, available_commands, specs).

<details><summary>Schema</summary>

```
list of dict: type, id, name, transformation.{translation, quaternion}, available_commands, specs
```
</details>

### toolStateCodesParam

`#tools_commander`

**Parameter** (read, Once at startup) · `/niryo_robot_tools_commander/state_dict`  
Type: `dict` · audience: clients, internal

Tool state codes: ping_ok, gripper_ok, vacuum_pump_pulled...

<details><summary>Schema</summary>

```
dict: state name -> int code
```
</details>

### toolsCommanderInitializedParam

`#tools_commander`

**Parameter** (read_write, Once at startup) · `/niryo_robot_tools_commander/initialized`  
Type: `bool` · audience: internal

Set to true at the end of the initialisation of the node.

<details><summary>Schema</summary>

```
bool
```
</details>

### tfStaticTransformsStream

`#tools_commander`

**Topic** (publish, 2 Hz + on change) · `/tf_static`  
latched: yes  
Type: [`tf2_msgs/TFMessage`](types.md#tf2_msgstfmessage) · audience: internal, clients

Static transform tool_link -> TCP (identity when the TCP is disabled). Global topic shared with other publishers (the arm commander sends an identity TCP transform when none is available).

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_hardware/tools/motor` | topic | subscribe | `tools_interface/Tool` | internal |
| `/niryo_robot/tools/ping_and_set_dxl_tool` | service | client | `tools_interface/PingDxlTool` | internal |
| `/niryo_robot/tools/open_gripper` | service | client | `tools_interface/ToolCommand` | internal |
| `/niryo_robot/tools/close_gripper` | service | client | `tools_interface/ToolCommand` | internal |
| `/niryo_robot/tools/pull_air_vacuum_pump` | service | client | `tools_interface/ToolCommand` | internal |
| `/niryo_robot/tools/push_air_vacuum_pump` | service | client | `tools_interface/ToolCommand` | internal |
| `/niryo_robot_rpi/set_digital_io` | service | client | `niryo_robot_rpi/SetDigitalIO` | internal |
| `/niryo_robot_rpi/set_digital_io_mode` | service | client | `niryo_robot_rpi/SetIOMode` | internal |
| `/move_group` | action | client | `moveit_msgs/MoveGroup` | simulation |
| `/niryo_robot_rpi/digital_outputs` | parameter | read | `list` | internal |
| `/niryo_robot/hardware_version` | parameter | read | `string` | internal |
