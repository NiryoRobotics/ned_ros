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
Type: `niryo_robot_programs_manager/ManageProgram` · audience: clients, deprecated_models

Save (with allow_overwrite) or delete a program of a given language (Python or Blockly).

<details><summary>Definition (from the interface file)</summary>

```
# Command
int32 SAVE = 1
int32 DELETE = -1
int8 cmd

# Program Name
string name

# - Creation
niryo_robot_programs_manager/ProgramLanguage language

string code
string description

bool allow_overwrite
---
int16 status
string message
```
</details>

<details><summary>Nested type <code>niryo_robot_programs_manager/ProgramLanguage</code></summary>

```
int8 NONE = -1

int8 ALL = 0

# Runnable
int8 PYTHON2 = 1
int8 PYTHON3 = 2

# Not Runnable
int8 BLOCKLY = 66

int8 used
```
</details>

### listLegacyPrograms

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/get_program_list`  
Type: `niryo_robot_programs_manager/GetProgramList` · audience: clients, deprecated_models

Program names, languages and descriptions for a language, or for every language.

<details><summary>Definition (from the interface file)</summary>

```
niryo_robot_programs_manager/ProgramLanguage language
---
string[] programs_names
niryo_robot_programs_manager/ProgramLanguageList[] list_of_language_list
string[] programs_description
```
</details>

<details><summary>Nested type <code>niryo_robot_programs_manager/ProgramLanguage</code></summary>

```
int8 NONE = -1

int8 ALL = 0

# Runnable
int8 PYTHON2 = 1
int8 PYTHON3 = 2

# Not Runnable
int8 BLOCKLY = 66

int8 used
```
</details>

<details><summary>Nested type <code>niryo_robot_programs_manager/ProgramLanguageList</code></summary>

```
niryo_robot_programs_manager/ProgramLanguage[] language_list
```
</details>

### getLegacyProgram

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/get_program`  
Type: `niryo_robot_programs_manager/GetProgram` · audience: clients, deprecated_models

Code, description and saved_at of a program.

<details><summary>Definition (from the interface file)</summary>

```
string name

niryo_robot_programs_manager/ProgramLanguage language
---
int32 status
string message

string code
string description
string saved_at
```
</details>

<details><summary>Nested type <code>niryo_robot_programs_manager/ProgramLanguage</code></summary>

```
int8 NONE = -1

int8 ALL = 0

# Runnable
int8 PYTHON2 = 1
int8 PYTHON3 = 2

# Not Runnable
int8 BLOCKLY = 66

int8 used
```
</details>

### executeLegacyProgram

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/execute_program`  
Type: `niryo_robot_programs_manager/ExecuteProgram` · audience: clients, deprecated_models

Execute a saved program (Python only) or a code string (saved as "Last Interpreted Blockly Code"). Blocking until the end of the program; returns its output.

<details><summary>Definition (from the interface file)</summary>

```
bool execute_from_string

string name
string code_string

niryo_robot_programs_manager/ProgramLanguage language
---
int16 status
string message
string output
```
</details>

<details><summary>Nested type <code>niryo_robot_programs_manager/ProgramLanguage</code></summary>

```
int8 NONE = -1

int8 ALL = 0

# Runnable
int8 PYTHON2 = 1
int8 PYTHON3 = 2

# Not Runnable
int8 BLOCKLY = 66

int8 used
```
</details>

### stopLegacyProgram

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/stop_program`  
Type: `niryo_robot_msgs/Trigger` · audience: clients, deprecated_models

Stop the running program and the current arm command.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

### legacyProgramList

`#programs_manager_v1` `#deprecated`

**Topic** (publish, On change) · `/niryo_robot_programs_manager/program_list`  
latched: yes · queue size: 1  
Type: `niryo_robot_programs_manager/ProgramList` · audience: clients, deprecated_models

All programs (names, languages, descriptions), republished on each change.

<details><summary>Definition (from the interface file)</summary>

```
string[] programs_names
niryo_robot_programs_manager/ProgramLanguageList[] list_of_language_list
string[] programs_description
```
</details>

<details><summary>Nested type <code>niryo_robot_programs_manager/ProgramLanguageList</code></summary>

```
niryo_robot_programs_manager/ProgramLanguage[] language_list
```
</details>

<details><summary>Nested type <code>niryo_robot_programs_manager/ProgramLanguage</code></summary>

```
int8 NONE = -1

int8 ALL = 0

# Runnable
int8 PYTHON2 = 1
int8 PYTHON3 = 2

# Not Runnable
int8 BLOCKLY = 66

int8 used
```
</details>

### legacyProgramRunningStatus

`#programs_manager_v1` `#deprecated`

**Topic** (publish, On change) · `/niryo_robot_programs_manager/program_is_running`  
latched: yes · queue size: 1  
Type: `niryo_robot_programs_manager/ProgramIsRunning` · audience: clients, deprecated_models, internal

Execution state of the program and result of the last execution.

<details><summary>Definition (from the interface file)</summary>

```
bool program_is_running

int8 EXECUTION_ERROR = -2
int8 FILE_ERROR = -1
int8 NONE = 0
int8 PREEMPTED = 1
int8 SUCCESS = 2

int8 last_execution_status
string last_execution_msg
```
</details>

### setLegacyProgramAutorun

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/set_program_autorun`  
Type: `niryo_robot_programs_manager/SetProgramAutorun` · audience: clients, deprecated_models

Set the autorun program (language, name) and mode (disabled, one shot, loop).

<details><summary>Definition (from the interface file)</summary>

```
# Program language
niryo_robot_programs_manager/ProgramLanguage language

# Program Name
string name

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

<details><summary>Nested type <code>niryo_robot_programs_manager/ProgramLanguage</code></summary>

```
int8 NONE = -1

int8 ALL = 0

# Runnable
int8 PYTHON2 = 1
int8 PYTHON3 = 2

# Not Runnable
int8 BLOCKLY = 66

int8 used
```
</details>

### getLegacyProgramAutorunSettings

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/get_program_autorun_infos`  
Type: `niryo_robot_programs_manager/GetProgramAutorunInfos` · audience: clients, deprecated_models

Autorun settings of v1.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message

niryo_robot_programs_manager/ProgramLanguage language
string name

# Mode
int8 ONE_SHOT = 1
int8 LOOP = 2

int8 mode
```
</details>

<details><summary>Nested type <code>niryo_robot_programs_manager/ProgramLanguage</code></summary>

```
int8 NONE = -1

int8 ALL = 0

# Runnable
int8 PYTHON2 = 1
int8 PYTHON3 = 2

# Not Runnable
int8 BLOCKLY = 66

int8 used
```
</details>

### executeLegacyAutorunProgram

`#programs_manager_v1` `#deprecated`

**Service** (server) · `/niryo_robot_programs_manager/execute_program_autorun`  
Type: `niryo_robot_msgs/Trigger` · audience: clients, deprecated_models

Start the v1 autorun program without waiting for its end.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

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
