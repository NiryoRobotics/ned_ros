# Program player

Node `/program_player` · status **active**

Driver of the Ned3 Pro program player box: LCD display and buttons to browse and play the programs of the programs manager v2. Launched only when program_player_enabled is true (by default on Ned3 Pro only).

_Generated from `components/program_player.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`niryoStudioHeartbeatCommand`](#niryostudioheartbeatcommand) | topic | `/niryo_studio_connection` | ned3_pro | ✓ / ✓ |

### niryoStudioHeartbeatCommand

`#program_player`

**Topic** (subscribe) · `/niryo_studio_connection`  
queue size: 1  
Type: `std_msgs/Empty` · audience: clients

Niryo Studio heartbeat, published by Niryo Studio through rosbridge: while it is received, the program player reports that Niryo Studio is connected.

<details><summary>Details</summary>

Niryo Studio is considered disconnected after 4 s without a message.

</details>

<details><summary>Definition (from the interface file)</summary>

```

```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_programs_manager_v2/execute_program` | action | client | `niryo_robot_programs_manager_v2/ExecuteProgram` | internal |
| `/niryo_robot_programs_manager_v2/execute_program/result` | topic | subscribe | `niryo_robot_programs_manager_v2/ExecuteProgramActionResult` | internal |
| `/niryo_robot_programs_manager_v2/program_list` | topic | subscribe | `niryo_robot_programs_manager_v2/ProgramList` | internal |
| `/niryo_robot_programs_manager_v2/stop_execution` | service | client | `niryo_robot_msgs/Trigger` | internal |
| `/niryo_robot_system_api_client/settings/get` | service | client | `niryo_robot_system_api_client/GetSettings` | internal |
| `/niryo_robot_hardware_interface/end_effector_interface/custom_button_status` | topic | publish | `end_effector_interface/EEButtonStatus` | clients, internal |
