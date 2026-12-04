# Programs manager v1

Node `/niryo_robot_programs_manager` · status **obsolete**

Former programs manager: storage and execution of Python and Blockly programs by name and language, autorun. Kept for Niryo Studio <= 4.1.2; still launched on every model next to v2.

_Generated from `components/programs_manager_v1.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`manageLegacyPrograms`](#managelegacyprograms) | service | `/niryo_robot_programs_manager/manage_program` | all | ✓ / ✓ |
| [`listLegacyPrograms`](#listlegacyprograms) | service | `/niryo_robot_programs_manager/get_program_list` | all | ✓ / ✓ |
| [`getLegacyProgram`](#getlegacyprogram) | service | `/niryo_robot_programs_manager/get_program` | all | ✓ / ✓ |
| [`executeLegacyProgram`](#executelegacyprogram) | service | `/niryo_robot_programs_manager/execute_program` | all | ✓ / ✓ |
| [`stopLegacyProgram`](#stoplegacyprogram) | service | `/niryo_robot_programs_manager/stop_program` | all | ✓ / ✓ |
| [`legacyProgramList`](#legacyprogramlist) | topic | `/niryo_robot_programs_manager/program_list` | all | ✓ / ✓ |
| [`legacyProgramRunningStatus`](#legacyprogramrunningstatus) | topic | `/niryo_robot_programs_manager/program_is_running` | all | ✓ / ✓ |
| [`setLegacyProgramAutorun`](#setlegacyprogramautorun) | service | `/niryo_robot_programs_manager/set_program_autorun` | all | ✓ / ✓ |
| [`getLegacyProgramAutorunSettings`](#getlegacyprogramautorunsettings) | service | `/niryo_robot_programs_manager/get_program_autorun_infos` | all | ✓ / ✓ |
| [`executeLegacyAutorunProgram`](#executelegacyautorunprogram) | service | `/niryo_robot_programs_manager/execute_program_autorun` | all | ✓ / ✓ |
| [`legacyProgramsManagerInitializedParam`](#legacyprogramsmanagerinitializedparam) | parameter | `/niryo_robot_programs_manager/initialized` | all | ✓ / ✓ |

### manageLegacyPrograms

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/manage_program`  
Type: [`niryo_robot_programs_manager/ManageProgram`](types.md#niryo_robot_programs_managermanageprogram) · audience: clients, deprecated_models

Save (with allow_overwrite) or delete a program of a given language (Python or Blockly).

### listLegacyPrograms

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/get_program_list`  
Type: [`niryo_robot_programs_manager/GetProgramList`](types.md#niryo_robot_programs_managergetprogramlist) · audience: clients, deprecated_models

Program names, languages and descriptions for a language, or for every language.

### getLegacyProgram

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/get_program`  
Type: [`niryo_robot_programs_manager/GetProgram`](types.md#niryo_robot_programs_managergetprogram) · audience: clients, deprecated_models

Code, description and saved_at of a program.

### executeLegacyProgram

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/execute_program`  
Type: [`niryo_robot_programs_manager/ExecuteProgram`](types.md#niryo_robot_programs_managerexecuteprogram) · audience: clients, deprecated_models

Execute a saved program (Python only) or a code string (saved as "Last Interpreted Blockly Code"). Blocking until the end of the program; returns its output.

### stopLegacyProgram

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/stop_program`  
Type: [`niryo_robot_msgs/Trigger`](types.md#niryo_robot_msgstrigger) · audience: clients, deprecated_models

Stop the running program and the current arm command.

### legacyProgramList

`#programs_manager_v1` `#deprecated`

**Topic** (publish, On change) · `/niryo_robot_programs_manager/program_list`  
latched: yes · queue size: 1  
Type: [`niryo_robot_programs_manager/ProgramList`](types.md#niryo_robot_programs_managerprogramlist) · audience: clients, deprecated_models

All programs (names, languages, descriptions), republished on each change.

### legacyProgramRunningStatus

`#programs_manager_v1` `#deprecated`

**Topic** (publish, On change) · `/niryo_robot_programs_manager/program_is_running`  
latched: yes · queue size: 1  
Type: [`niryo_robot_programs_manager/ProgramIsRunning`](types.md#niryo_robot_programs_managerprogramisrunning) · audience: clients, deprecated_models, internal

Execution state of the program and result of the last execution.

### setLegacyProgramAutorun

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/set_program_autorun`  
Type: [`niryo_robot_programs_manager/SetProgramAutorun`](types.md#niryo_robot_programs_managersetprogramautorun) · audience: clients, deprecated_models

Set the autorun program (language, name) and mode (disabled, one shot, loop).

### getLegacyProgramAutorunSettings

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/get_program_autorun_infos`  
Type: [`niryo_robot_programs_manager/GetProgramAutorunInfos`](types.md#niryo_robot_programs_managergetprogramautoruninfos) · audience: clients, deprecated_models

Autorun settings of v1.

### executeLegacyAutorunProgram

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/execute_program_autorun`  
Type: [`niryo_robot_msgs/Trigger`](types.md#niryo_robot_msgstrigger) · audience: clients, deprecated_models

Start the v1 autorun program without waiting for its end.

### legacyProgramsManagerInitializedParam

`#programs_manager_v1`

**Parameter** (read_write, Once at startup) · `/niryo_robot_programs_manager/initialized`  
Type: `bool` · audience: internal

Set to true at the end of the initialisation of the node.

<details><summary>Schema</summary>

```
bool
```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_arm_commander/stop_command` | service | client | `niryo_robot_msgs/Trigger` | internal |
