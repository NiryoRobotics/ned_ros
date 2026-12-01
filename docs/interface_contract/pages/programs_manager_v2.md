# Programs manager v2

Node `/niryo_robot_programs_manager_v2` · status **active**

Programs manager: programs identified by id (Python code with optional Blockly XML), execution through an action server, autorun. Program metadata and autorun settings are stored in the system-software database. Launched on every model.

_Generated from `components/programs_manager_v2.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`executeProgram`](#executeprogram) | action | `/niryo_robot_programs_manager_v2/execute_program` | all | ✓ / ✓ |
| [`createProgram`](#createprogram) | service | `/niryo_robot_programs_manager_v2/create_program` | all | ✓ / ✓ |
| [`updateProgram`](#updateprogram) | service | `/niryo_robot_programs_manager_v2/update_program` | all | ✓ / ✓ |
| [`deleteProgram`](#deleteprogram) | service | `/niryo_robot_programs_manager_v2/delete_program` | all | ✓ / ✓ |
| [`getProgram`](#getprogram) | service | `/niryo_robot_programs_manager_v2/get_program` | all | ✓ / ✓ |
| [`listPrograms`](#listprograms) | service | `/niryo_robot_programs_manager_v2/get_program_list` | all | ✓ / ✓ |
| [`programList`](#programlist) | topic | `/niryo_robot_programs_manager_v2/program_list` | all | ✓ / ✓ |
| [`stopProgram`](#stopprogram) | service | `/niryo_robot_programs_manager_v2/stop_execution` | all | ✓ / ✓ |
| [`setProgramAutorun`](#setprogramautorun) | service | `/niryo_robot_programs_manager_v2/set_program_autorun` | all | ✓ / ✓ |
| [`getProgramAutorunSettings`](#getprogramautorunsettings) | service | `/niryo_robot_programs_manager_v2/get_program_autorun_infos` | all | ✓ / ✓ |
| [`executeAutorunProgram`](#executeautorunprogram) | service | `/niryo_robot_programs_manager_v2/execute_program_autorun` | all | ✓ / ✓ |
| [`programsManagerInitializedParam`](#programsmanagerinitializedparam) | parameter | `/niryo_robot_programs_manager_v2/initialized` | all | ✓ / ✓ |

### executeProgram

`#programs_manager_v2`

**Action** (server) · `/niryo_robot_programs_manager_v2/execute_program`  
Type: `niryo_robot_programs_manager_v2/ExecuteProgram` · audience: clients, internal

Execute a saved program (program_id) or a Python code string (code_string, takes precedence). Feedback: accumulated stdout / stderr of the program. Cancel stops the program and the arm.

<details><summary>Details</summary>

Rejected if a program is already running (PROGRAMS_MANAGER_PROGRAM_ALREADY_RUNNING) or if the id does not exist.

</details>

Example:

```
rostopic pub -1 /niryo_robot_programs_manager_v2/execute_program/goal niryo_robot_programs_manager_v2/ExecuteProgramActionGoal "{goal: {program_id: '<id>'}}"
```

<details><summary>Definition (from the interface file)</summary>

```
# goal
string program_id
string code_string
---
# result
int16 status
string message
---
# feedback
string output
```
</details>

### createProgram

`#programs_manager_v2`

**Service** (server) · `/niryo_robot_programs_manager_v2/create_program`  
Type: `niryo_robot_programs_manager_v2/CreateProgram` · audience: clients

Create a program (name, description, python_code, blockly_code) and return its program_id.

Example:

```
rosservice call /niryo_robot_programs_manager_v2/create_program "{name: 'test', description: '', python_code: 'print(1)', blockly_code: ''}"
```

<details><summary>Definition (from the interface file)</summary>

```
# Program Name
string name
string description
string python_code
string blockly_code
---
int16 status
string message
string program_id
```
</details>

### updateProgram

`#programs_manager_v2`

**Service** (server) · `/niryo_robot_programs_manager_v2/update_program`  
Type: `niryo_robot_programs_manager_v2/UpdateProgram` · audience: clients

Update name, description and code of a program (PROGRAMS_MANAGER_FILE_DOES_NOT_EXIST if unknown id).

<details><summary>Definition (from the interface file)</summary>

```
string program_id
string name
string description
string python_code
string blockly_code
---
int16 status
string message
```
</details>

### deleteProgram

`#programs_manager_v2`

**Service** (server) · `/niryo_robot_programs_manager_v2/delete_program`  
Type: `niryo_robot_programs_manager_v2/DeleteProgram` · audience: clients

Delete a program by id.

<details><summary>Definition (from the interface file)</summary>

```
string program_id
---
int16 status
string message
```
</details>

### getProgram

`#programs_manager_v2`

**Service** (server) · `/niryo_robot_programs_manager_v2/get_program`  
Type: `niryo_robot_programs_manager_v2/GetProgram` · audience: clients

Read a program (metadata, Python and Blockly code) by id.

<details><summary>Definition (from the interface file)</summary>

```
string program_id
---
int32 status
string message
niryo_robot_programs_manager_v2/Program program
```
</details>

<details><summary>Nested type <code>niryo_robot_programs_manager_v2/Program</code></summary>

```
string program_id
string name
string description
bool has_blockly
string saved_at
string python_code
string blockly_code
```
</details>

### listPrograms

`#programs_manager_v2`

**Service** (server) · `/niryo_robot_programs_manager_v2/get_program_list`  
Type: `niryo_robot_programs_manager_v2/GetProgramList` · audience: clients

All programs with metadata and code.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
niryo_robot_programs_manager_v2/Program[] programs
```
</details>

<details><summary>Nested type <code>niryo_robot_programs_manager_v2/Program</code></summary>

```
string program_id
string name
string description
bool has_blockly
string saved_at
string python_code
string blockly_code
```
</details>

### programList

`#programs_manager_v2`

**Topic** (publish, On change) · `/niryo_robot_programs_manager_v2/program_list`  
latched: yes · queue size: 1  
Type: `niryo_robot_programs_manager_v2/ProgramList` · audience: clients, internal

All programs (id, name, description, has_blockly, saved_at, code), republished on each change.

<details><summary>Definition (from the interface file)</summary>

```
niryo_robot_programs_manager_v2/Program[] programs
```
</details>

<details><summary>Nested type <code>niryo_robot_programs_manager_v2/Program</code></summary>

```
string program_id
string name
string description
bool has_blockly
string saved_at
string python_code
string blockly_code
```
</details>

### stopProgram

`#programs_manager_v2`

**Service** (server) · `/niryo_robot_programs_manager_v2/stop_execution`  
Type: `niryo_robot_msgs/Trigger` · audience: clients, internal

Stop the running program (and the autorun loop), stop the arm and cancel all execute_program goals.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

### setProgramAutorun

`#programs_manager_v2`

**Service** (server) · `/niryo_robot_programs_manager_v2/set_program_autorun`  
Type: `niryo_robot_programs_manager_v2/SetProgramAutorun` · audience: clients

Set the autorun program id and mode (disabled, one shot, loop), stored in the system-software database.

Example:

```
rosservice call /niryo_robot_programs_manager_v2/set_program_autorun "{program_id: '<id>', mode: 1}"
```

<details><summary>Definition (from the interface file)</summary>

```
# Program id
string program_id

# Mode
int8 DISABLE = 0
int8 ONE_SHOT = 1
int8 LOOP = 2

int8 mode

---
int16 status
string message
```
</details>

### getProgramAutorunSettings

`#programs_manager_v2`

**Service** (server) · `/niryo_robot_programs_manager_v2/get_program_autorun_infos`  
Type: `niryo_robot_programs_manager_v2/GetProgramAutorunInfos` · audience: clients

Autorun program id and mode.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message

string program_id

# Mode
int8 DISABLE = 0
int8 ONE_SHOT = 1
int8 LOOP = 2

int8 mode
```
</details>

### executeAutorunProgram

`#programs_manager_v2`

**Service** (server) · `/niryo_robot_programs_manager_v2/execute_program_autorun`  
Type: `niryo_robot_msgs/Trigger` · audience: clients, internal

Start the autorun program (once, or in loop until stopped).

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

### programsManagerInitializedParam

`#programs_manager_v2`

**Parameter** (read_write, Once at startup) · `/niryo_robot_programs_manager_v2/initialized`  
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
| `/niryo_robot_programs_manager_v2/execute_program` | action | client | `niryo_robot_programs_manager_v2/ExecuteProgram` | internal |
| `/niryo_robot_arm_commander/stop_command` | service | client | `niryo_robot_msgs/Trigger` | internal |
