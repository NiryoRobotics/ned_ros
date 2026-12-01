# RPi

Node `/niryo_robot_rpi` · status **active**

Raspberry Pi board management: IO panel (digital / analog IOs), top button, fans, shutdown / reboot, storage and logs, hotspot button (Ned2 / Ned3 Pro), status LED (Niryo One / Ned). A fake node replaces it in simulation.

_Generated from `components/rpi.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`digitalIoStatus`](#digitaliostatus) | topic | `/niryo_robot_rpi/digital_io_state` | all | ✓ / ✓ |
| [`analogIoStatus`](#analogiostatus) | topic | `/niryo_robot_rpi/analog_io_state` | ned2, ned3_pro | ✓ / ✓ |
| [`getDigitalIo`](#getdigitalio) | service | `/niryo_robot_rpi/get_digital_io` | all | ✓ / ✓ |
| [`setDigitalIo`](#setdigitalio) | service | `/niryo_robot_rpi/set_digital_io` | all | ✓ / ✓ |
| [`setDigitalIoMode`](#setdigitaliomode) | service | `/niryo_robot_rpi/set_digital_io_mode` | niryo_one, ned | ✓ / ✓ |
| [`getAnalogIo`](#getanalogio) | service | `/niryo_robot_rpi/get_analog_io` | ned2, ned3_pro | ✓ / ✓ |
| [`setAnalogIo`](#setanalogio) | service | `/niryo_robot_rpi/set_analog_io` | ned2, ned3_pro | ✓ / ✓ |
| [`scanI2cBus`](#scani2cbus) | service | `/niryo_robot_rpi/scan_i2c_bus` | ned2, ned3_pro | ✓ / ✗ |
| [`emergencyStopStatus`](#emergencystopstatus) | topic | `/niryo_robot_rpi/estop_status` | ned3_pro | ✓ / ✓ |
| [`shutdownRobot`](#shutdownrobot) | service | `/niryo_robot_rpi/shutdown_rpi` | all | ✓ / ✓ |
| [`programPauseStatus`](#programpausestatus) | topic | `/niryo_robot_rpi/pause_state` | all | ✓ / ✓ |
| [`setTopButtonMode`](#settopbuttonmode) | service | `/niryo_robot/rpi/change_button_mode` | all | ✓ / ✗ |
| [`userButtonPressedStatus`](#userbuttonpressedstatus) | topic | `/niryo_robot/rpi/is_button_pressed` | all | ✓ / ✓ |
| [`savePositionRequestedEvent`](#savepositionrequestedevent) | topic | `/niryo_robot/blockly/save_current_point` | all | ✓ / ✓ |
| [`hotspotButtonStatus`](#hotspotbuttonstatus) | topic | `/niryo_robot/hotspot_button_state` | ned2, ned3_pro | ✓ / ✓ |
| [`storageStatus`](#storagestatus) | topic | `/niryo_robot_rpi/storage_status` | all | ✓ / ✗ |
| [`rosLogStatus`](#roslogstatus) | topic | `/niryo_robot_rpi/ros_log_status` | all | ✓ / ✗ |
| [`purgeRosLogs`](#purgeroslogs) | service | `/niryo_robot_rpi/purge_ros_logs` | all | ✓ / ✗ |
| [`setRosLogPurgeOnStartup`](#setroslogpurgeonstartup) | service | `/niryo_robot_rpi/set_purge_ros_log_on_startup` | all | ✓ / ✗ |
| [`baseLedColorStatus`](#baseledcolorstatus) | topic | `/niryo_robot/rpi/led_state` | niryo_one, ned | ✓ / ✓ |
| [`setBaseLedColor`](#setbaseledcolor) | service | `/niryo_robot/rpi/set_led_state` | niryo_one, ned | ✓ / ✓ |
| [`blinkBaseLed`](#blinkbaseled) | service | `/niryo_robot_rpi/set_led_custom_blinker` | niryo_one, ned | ✓ / ✓ |
| [`rpiHardwareVersionParam`](#rpihardwareversionparam) | parameter | `/niryo_robot_rpi/hardware_version` | all | ✓ / ✓ |

### digitalIoStatus

`#rpi`

**Topic** (publish, 10 Hz + on change) · `/niryo_robot_rpi/digital_io_state`  
latched: yes · queue size: 10  
Type: `niryo_robot_rpi/DigitalIOState` · audience: clients, modbus

State (name, mode, value) of every digital input and output of the base panel; on Ned2 / Ned3 Pro it also contains the end effector digital IOs.

<details><summary>Definition (from the interface file)</summary>

```
niryo_robot_rpi/DigitalIO[] digital_inputs
niryo_robot_rpi/DigitalIO[] digital_outputs
```
</details>

<details><summary>Nested type <code>niryo_robot_rpi/DigitalIO</code></summary>

```
string name
bool value
```
</details>

### analogIoStatus

`#rpi`

**Topic** (publish, 10 Hz) · `/niryo_robot_rpi/analog_io_state`  
latched: yes · queue size: 10  
Type: `niryo_robot_rpi/AnalogIOState` · audience: clients, modbus

Value (V) of every analog input and output of the base panel (empty on Niryo One / Ned, which have no analog IOs).

<details><summary>Definition (from the interface file)</summary>

```
niryo_robot_rpi/AnalogIO[] analog_inputs
niryo_robot_rpi/AnalogIO[] analog_outputs
```
</details>

<details><summary>Nested type <code>niryo_robot_rpi/AnalogIO</code></summary>

```
string name
float64 value
```
</details>

### getDigitalIo

`#rpi`

**Service** (server) · `/niryo_robot_rpi/get_digital_io`  
Type: `niryo_robot_rpi/GetDigitalIO` · audience: clients, modbus

Read one digital IO by name (e.g. "DI1", "DO2").

Example:

```
rosservice call /niryo_robot_rpi/get_digital_io "{name: 'DI1'}"
```

<details><summary>Definition (from the interface file)</summary>

```
string name
---
int32 status
string message

bool value
```
</details>

### setDigitalIo

`#rpi`

**Service** (server) · `/niryo_robot_rpi/set_digital_io`  
Type: `niryo_robot_rpi/SetDigitalIO` · audience: clients, modbus, internal

Set one digital output by name.

Example:

```
rosservice call /niryo_robot_rpi/set_digital_io "{name: 'DO1', value: true}"
```

<details><summary>Definition (from the interface file)</summary>

```
string name
bool value

---
int32 status
string message
```
</details>

### setDigitalIoMode

`#rpi` `#deprecated`

**Service** (server) · `/niryo_robot_rpi/set_digital_io_mode`  
Type: `niryo_robot_rpi/SetIOMode` · audience: clients, internal, deprecated_models

Set a configurable pin as input or output (Niryo One / Ned panel only; the Ned2 / Ned3 Pro IOs have a fixed direction).

<details><summary>Definition (from the interface file)</summary>

```
string name

int8 OUTPUT = 0
int8 INPUT = 1
int8 mode

---
int32 status
string message
```
</details>

### getAnalogIo

`#rpi`

**Service** (server) · `/niryo_robot_rpi/get_analog_io`  
Type: `niryo_robot_rpi/GetAnalogIO` · audience: clients, modbus

Read one analog IO (V) by name.

<details><summary>Definition (from the interface file)</summary>

```
string name
---
int32 status
string message

float64 value
```
</details>

### setAnalogIo

`#rpi`

**Service** (server) · `/niryo_robot_rpi/set_analog_io`  
Type: `niryo_robot_rpi/SetAnalogIO` · audience: clients, modbus

Set one analog output (V) by name.

Example:

```
rosservice call /niryo_robot_rpi/set_analog_io "{name: 'AO1', value: 5.0}"
```

<details><summary>Definition (from the interface file)</summary>

```
string name
float64 value
---
int32 status
string message
```
</details>

### scanI2cBus

`#rpi`

**Service** (server) · `/niryo_robot_rpi/scan_i2c_bus`  
Type: `niryo_robot_rpi/ScanI2CBus` · audience: internal

Scan the I2C bus and report the missing components (MCP, DAC, ADC, sound card).

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message

bool is_ok
niryo_robot_rpi/I2CComponent[] missing
niryo_robot_rpi/I2CComponent[] detected
```
</details>

<details><summary>Nested type <code>niryo_robot_rpi/I2CComponent</code></summary>

```
uint32 bus
uint32 address
string info
```
</details>

### emergencyStopStatus

`#rpi`

**Topic** (publish, On change) · `/niryo_robot_rpi/estop_status`  
latched: no · queue size: 10  
Type: `std_msgs/Bool` · audience: internal

Emergency stop state read on the 12 V monitoring pin. Only advertised on Ned3 Pro.

<details><summary>Definition (from the interface file)</summary>

```
bool data
```
</details>

### shutdownRobot

`#rpi`

**Service** (server) · `/niryo_robot_rpi/shutdown_rpi`  
Type: `niryo_robot_msgs/AdvertiseShutdown` · audience: clients

Shut down or reboot the Raspberry Pi. The new state is first announced to niryo_robot_status and the learning mode is activated.

Example:

```
rosservice call /niryo_robot_rpi/shutdown_rpi "value: 2"
```

<details><summary>Definition (from the interface file)</summary>

```
int8 SHUTDOWN=1
int8 REBOOT=2
int8 UPDATE=3

int8 value
---
int32 status
string message
```
</details>

### programPauseStatus

`#rpi`

**Topic** (publish, On change) · `/niryo_robot_rpi/pause_state`  
latched: yes · queue size: 1  
Type: `niryo_robot_arm_commander/PausePlanExecution` · audience: internal, clients

Program pause state driven by the top button (play, pause, resume, cancel, standby).

<details><summary>Definition (from the interface file)</summary>

```
int8 STANDBY = 0
int8 PLAY = 1
int8 PAUSE = 2
int8 RESUME = 3
int8 CANCEL = 4

float64 PAUSE_TIMEOUT = 30.0

int8 state
```
</details>

### setTopButtonMode

`#rpi`

**Service** (server) · `/niryo_robot/rpi/change_button_mode`  
Type: `niryo_robot_msgs/SetInt` · audience: clients

Change the action of the top button (e.g. trigger the autorun program, nothing...).

<details><summary>Definition (from the interface file)</summary>

```
int32 value
---
int32 status
string message
```
</details>

### userButtonPressedStatus

`#rpi`

**Topic** (publish, On change) · `/niryo_robot/rpi/is_button_pressed`  
latched: yes · queue size: 1  
Type: `std_msgs/Bool` · audience: clients

State of the top button (Niryo One / Ned, simulation) or of the end effector custom button (Ned2 / Ned3 Pro).

<details><summary>Definition (from the interface file)</summary>

```
bool data
```
</details>

### savePositionRequestedEvent

`#rpi`

**Topic** (publish, On change) · `/niryo_robot/blockly/save_current_point`  
latched: no · queue size: 10  
Type: `std_msgs/Int32` · audience: internal, clients

Request to save the current position (end effector save button, or top button on Niryo One / Ned).

<details><summary>Definition (from the interface file)</summary>

```
int32 data
```
</details>

### hotspotButtonStatus

`#rpi`

**Topic** (publish, On change) · `/niryo_robot/hotspot_button_state`  
latched: no · queue size: 1  
Type: `niryo_robot_rpi/HotspotButtonStatus` · audience: internal

Press of the hotspot button (short / long / very long).

<details><summary>Definition (from the interface file)</summary>

```
int8 SHORT_PRESS = 1
int8 LONG_PRESS = 2
int8 VERY_LONG_PRESS = 3
int8 IGNORE_PRESS = 4
int8 mode

int8 PRESSED = 0
int8 RELEASED = 1
int8 state
```
</details>

### storageStatus

`#rpi`

**Topic** (publish, 0.33 Hz) · `/niryo_robot_rpi/storage_status`  
latched: no · queue size: 10  
Type: `niryo_robot_rpi/StorageStatus` · audience: clients

ROS log size and disk space (MB), purge-on-startup flag.

<details><summary>Definition (from the interface file)</summary>

```
std_msgs/Header header

# in MB
int32 log_size
int32 available_disk_size
int32 total_disk_size
bool purge_log_on_startup
```
</details>

### rosLogStatus

`#rpi`

**Topic** (publish, 0.33 Hz) · `/niryo_robot_rpi/ros_log_status`  
latched: no · queue size: 10  
Type: `niryo_robot_rpi/LogStatus` · audience: clients

ROS log size and available disk space (MB), purge-on-startup flag.

<details><summary>Definition (from the interface file)</summary>

```
# TODO: delete in 5.1
std_msgs/Header header

# in MB
int32 log_size
int32 available_disk_size
bool purge_log_on_startup
```
</details>

### purgeRosLogs

`#rpi`

**Service** (server) · `/niryo_robot_rpi/purge_ros_logs`  
Type: `niryo_robot_msgs/SetInt` · audience: clients

Delete the ROS logs (the request value is ignored).

<details><summary>Definition (from the interface file)</summary>

```
int32 value
---
int32 status
string message
```
</details>

### setRosLogPurgeOnStartup

`#rpi`

**Service** (server) · `/niryo_robot_rpi/set_purge_ros_log_on_startup`  
Type: `niryo_robot_msgs/SetInt` · audience: clients

Enable (1) or disable (0) the purge of the ROS logs at startup.

<details><summary>Definition (from the interface file)</summary>

```
int32 value
---
int32 status
string message
```
</details>

### baseLedColorStatus

`#rpi` `#deprecated`

**Topic** (publish, On change) · `/niryo_robot/rpi/led_state`  
latched: yes · queue size: 10  
Type: `std_msgs/Int8` · audience: deprecated_models

Color of the status LED of the Niryo One / Ned base.

<details><summary>Definition (from the interface file)</summary>

```
int8 data
```
</details>

### setBaseLedColor

`#rpi` `#deprecated`

**Service** (server) · `/niryo_robot/rpi/set_led_state`  
Type: `niryo_robot_msgs/SetInt` · audience: deprecated_models

Set the color of the status LED of the Niryo One / Ned base.

<details><summary>Definition (from the interface file)</summary>

```
int32 value
---
int32 status
string message
```
</details>

### blinkBaseLed

`#rpi` `#deprecated`

**Service** (server) · `/niryo_robot_rpi/set_led_custom_blinker`  
Type: `niryo_robot_rpi/LedBlinker` · audience: deprecated_models, internal

Blink the base status LED (1 to 100 Hz, duration 0 = infinite).

<details><summary>Definition (from the interface file)</summary>

```
uint8 LED_OFF = 0
uint8 LED_BLUE = 1
uint8 LED_GREEN = 2
uint8 LED_BLUE_GREEN = 3
uint8 LED_RED = 4
uint8 LED_PURPLE = 5
uint8 LED_RED_GREEN = 6
uint8 LED_WHITE = 7

bool activate
uint8 frequency # between 1hz and 100Hz
uint8 color
float32 blinker_duration # 0 for infinite
---
int32 status
string message
```
</details>

### rpiHardwareVersionParam

`#rpi`

**Parameter** (read) · `/niryo_robot_rpi/hardware_version`  
Type: `string` · audience: internal

Robot model seen by the node (one, ned, ned2, ned3pro); selects the Niryo One / Ned or the Ned2 / Ned3 Pro panel.

<details><summary>Schema</summary>

```
string: one | ned | ned2 | ned3pro
```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_hardware_interface/hardware_status` | topic | subscribe | `niryo_robot_msgs/HardwareStatus` | internal |
| `/niryo_robot_status/robot_status` | topic | subscribe | `niryo_robot_status/RobotStatus` | internal |
| `/niryo_robot_hardware_interface/end_effector_interface/free_drive_button_status` | topic | subscribe | `end_effector_interface/EEButtonStatus` | internal |
| `/niryo_robot_hardware_interface/end_effector_interface/save_pos_button_status` | topic | subscribe | `end_effector_interface/EEButtonStatus` | internal |
| `/niryo_robot_hardware_interface/end_effector_interface/custom_button_status` | topic | subscribe | `end_effector_interface/EEButtonStatus` | internal |
| `/niryo_robot_hardware_interface/end_effector_interface/io_state` | topic | subscribe | `end_effector_interface/EEIOState` | internal |
| `/niryo_robot_hardware_interface/end_effector_interface/set_ee_io_state` | service | client | `end_effector_interface/SetEEDigitalOut` | internal |
| `/niryo_robot_hardware_interface/end_effector_interface/set_ee_di_state` | service | client | `std_srvs/SetBool` | internal |
| `/niryo_robot/learning_mode/activate` | service | client | `niryo_robot_msgs/SetBool` | internal |
| `/niryo_robot/joints_interface/calibrate_motors` | service | client | `niryo_robot_msgs/SetInt` | internal |
| `/niryo_robot_arm_commander/stop_command` | service | client | `niryo_robot_msgs/Trigger` | internal |
| `/niryo_robot_programs_manager_v2/execute_program_autorun` | service | client | `niryo_robot_msgs/Trigger` | internal |
| `/niryo_robot_programs_manager_v2/execute_program` | action | client | `niryo_robot_programs_manager_v2/ExecuteProgram` | internal |
| `/niryo_robot_programs_manager/program_is_running` | topic | subscribe | `niryo_robot_programs_manager/ProgramIsRunning` | deprecated_models |
| `/niryo_robot_status/advertise_shutdown` | service | client | `niryo_robot_msgs/AdvertiseShutdown` | internal |
| `/niryo_robot_sound/overlay` | service | client | `niryo_robot_sound/PlaySound` | internal |
| `/niryo_robot_sound/sound` | topic | subscribe | `std_msgs/String` | internal |
| `/niryo_robot/ttl_driver/set_dxl_leds` | service | client | `niryo_robot_msgs/SetInt` | deprecated_models |
| `/niryo_robot/reboot_motors` | service | client | `niryo_robot_msgs/Trigger` | internal |
