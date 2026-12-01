# Conveyor interface

Node `/niryo_robot_hardware_interface`<br>`(sub-namespace /niryo_robot_hardware_interface/conveyor)` · status **active**

Management of up to two conveyors on the TTL bus (ids 9, 10) or, on Niryo One / Ned, on the CAN bus (ids 12, 13): attach / detach, control, periodic feedback.

_Generated from `components/conveyor_interface.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`manageConveyors`](#manageconveyors) | service | `/niryo_robot/conveyor/ping_and_set_conveyor` | all | ✓ / ✓ |
| [`controlConveyor`](#controlconveyor) | service | `/niryo_robot/conveyor/control_conveyor` | all | ✓ / ✓ |
| [`getConveyorHardwareId`](#getconveyorhardwareid) | service | `/niryo_robot/conveyor/get_hardware_id` | all | ✓ / ✓ |
| [`conveyorStatus`](#conveyorstatus) | topic | `/niryo_robot/conveyor/feedback` | all | ✓ / ✓ |
| [`ttlConveyorIdPoolParam`](#ttlconveyoridpoolparam) | parameter | `/niryo_robot_hardware_interface/conveyor/ttl/pool_id_list` | all | ✓ / ✓ |
| [`canConveyorIdPoolParam`](#canconveyoridpoolparam) | parameter | `/niryo_robot_hardware_interface/conveyor/can/pool_id_list` | niryo_one, ned | ✓ / ✓ |

### manageConveyors

`#conveyor_interface`

**Service** (server) · `/niryo_robot/conveyor/ping_and_set_conveyor`  
Type: `conveyor_interface/SetConveyor` · audience: clients, modbus

Attach a new conveyor (ADD: it gets the first free id of the pool, returned with its hardware_id) or detach one (REMOVE).

<details><summary>Details</summary>

ADD looks for a conveyor on the default id (8 on TTL, 6 on CAN) and assigns TTL id 9 or 10, or CAN id 12 or 13. Refused with CALIBRATION_IN_PROGRESS during a calibration. The conveyor feedback is published right after.

</details>

Example:

```
rosservice call /niryo_robot/conveyor/ping_and_set_conveyor "{cmd: 1, id: 0}"
```

<details><summary>Definition (from the interface file)</summary>

```
uint8 cmd
uint8 id

uint8 ADD = 1
uint8 REMOVE = 2

---
int16 id
int16 status
string message
string hardware_id
```
</details>

### controlConveyor

`#conveyor_interface`

**Service** (server) · `/niryo_robot/conveyor/control_conveyor`  
Type: `conveyor_interface/ControlConveyor` · audience: clients, modbus

Run (control_on true) or stop a conveyor: id, speed 0-100 (%), direction 1 forward / -1 backward.

<details><summary>Details</summary>

INVALID_PARAMETERS if the speed is out of range, CONVEYOR_ID_INVALID if the id is not attached. The direction is multiplied by the assembly direction of the configuration. The command is queued on the bus: SUCCESS does not mean it has been applied.

</details>

Example:

```
rosservice call /niryo_robot/conveyor/control_conveyor "{id: 9, control_on: true, speed: 50, direction: 1}"
```

<details><summary>Definition (from the interface file)</summary>

```
uint8 id

bool control_on
int16 speed
int8 direction
---
int16 status
string message
```
</details>

### getConveyorHardwareId

`#conveyor_interface`

**Service** (server) · `/niryo_robot/conveyor/get_hardware_id`  
Type: `conveyor_interface/GetHardwareId` · audience: clients

Hardware (serial) id of an attached conveyor; CONVEYOR_ID_INVALID if the id is not attached.

Example:

```
rosservice call /niryo_robot/conveyor/get_hardware_id "id: 9"
```

<details><summary>Definition (from the interface file)</summary>

```
uint8 id
---
int16 status
string message
string hardware_id
```
</details>

### conveyorStatus

`#conveyor_interface`

**Topic** (publish, 2 Hz + after each ping_and_set_conveyor) · `/niryo_robot/conveyor/feedback`  
latched: yes · queue size: 10  
Type: `conveyor_interface/ConveyorFeedbackArray` · audience: clients, modbus

One entry per attached conveyor: conveyor_id, running, speed (%), direction (1 / -1). A conveyor that no longer answers is detached before publishing.

<details><summary>Definition (from the interface file)</summary>

```
conveyor_interface/ConveyorFeedback[] conveyors
```
</details>

<details><summary>Nested type <code>conveyor_interface/ConveyorFeedback</code></summary>

```
#Conveyor id ( either 12 or 18)
uint8 conveyor_id
#Conveyor Connection state ( if it is enabled)
bool connection_state
# Conveyor Controls state : ON or OFF
bool running
# Conveyor Speed ( 1-> 100 %)
int16 speed
# Conveyor direction ( backward or forward)
int8 direction
```
</details>

### ttlConveyorIdPoolParam

`#conveyor_interface`

**Parameter** (read, Once at startup) · `/niryo_robot_hardware_interface/conveyor/ttl/pool_id_list`  
Type: `list` · audience: modbus

TTL ids a conveyor can be given ([9, 10]).

<details><summary>Schema</summary>

```
list of int, e.g. [9, 10]
```
</details>

### canConveyorIdPoolParam

`#conveyor_interface` `#deprecated`

**Parameter** (read, Once at startup) · `/niryo_robot_hardware_interface/conveyor/can/pool_id_list`  
Type: `list` · audience: modbus, deprecated_models

CAN ids a conveyor can be given ([12, 13]; Niryo One / Ned only).

<details><summary>Schema</summary>

```
list of int, e.g. [12, 13]
```
</details>

## Dependencies

None.
