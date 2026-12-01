# LED ring

Node `/niryo_robot_led_ring` · status **active**

LED ring of Ned2 / Ned3 Pro (30 LEDs): robot status display and user animations. Only launched on Ned2 / Ned3 Pro.

_Generated from `components/led_ring.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`ledRingStatus`](#ledringstatus) | topic | `/niryo_robot_led_ring/led_ring_status` | ned2, ned3_pro | ✓ / ✓ |
| [`setLedRingAnimation`](#setledringanimation) | service | `/niryo_robot_led_ring/set_user_animation` | ned2, ned3_pro | ✓ / ✓ |
| [`setLedRingSingleLedColor`](#setledringsingleledcolor) | service | `/niryo_robot_led_ring/set_led_color` | ned2, ned3_pro | ✓ / ✓ |
| [`getLedRingColors`](#getledringcolors) | service | `/niryo_robot_led_ring/get_led_colors` | ned2, ned3_pro | ✓ / ✓ |
| [`niryoStudioConnectionCommand`](#niryostudioconnectioncommand) | topic | `/niryo_robot_user_interface/niryo_studio_connection` | ned2, ned3_pro | ✓ / ✓ |

### ledRingStatus

`#led_ring`

**Topic** (publish, On change) · `/niryo_robot_led_ring/led_ring_status`  
latched: yes · queue size: 10  
Type: `niryo_robot_led_ring/LedRingStatus` · audience: clients

Current mode (robot status / user), animation, color and animation period.

<details><summary>Definition (from the interface file)</summary>

```
int32 ROBOT_STATUS = 1
int32 USER = 2

int32 led_mode

niryo_robot_led_ring/LedRingAnimation animation_mode

std_msgs/ColorRGBA animation_color # except for rainbow related animation
```
</details>

<details><summary>Nested type <code>niryo_robot_led_ring/LedRingAnimation</code></summary>

```
int32 NONE = -1
int32 SOLID = 1
int32 FLASHING = 2
int32 ALTERNATE = 3
int32 CHASE = 4
int32 COLOR_WIPE = 5
int32 RAINBOW = 6
int32 RAINBOW_CYLE = 7
int32 RAINBOW_CHASE = 8
int32 GO_UP = 9
int32 GO_UP_AND_DOWN = 10
int32 BREATH = 11
int32 SNAKE = 12
int32 CUSTOM = 13

int32 animation
```
</details>

### setLedRingAnimation

`#led_ring`

**Service** (server) · `/niryo_robot_led_ring/set_user_animation`  
Type: `niryo_robot_led_ring/LedUser` · audience: clients

Play a user animation (solid, flash, chase, rainbow, snake, custom per-LED colors...) with period, iterations and wait_end. Taken into account only in user mode.

Example:

```
rosservice call /niryo_robot_led_ring/set_user_animation "{animation_mode: {animation: 1}, colors: [{r: 255, g: 0, b: 0}], period: 0, iterations: 0, wait_end: false}"
```

<details><summary>Definition (from the interface file)</summary>

```
niryo_robot_led_ring/LedRingAnimation animation_mode

std_msgs/ColorRGBA[] colors
float64 period         # Time of 1 iteration in seconds
int16 iterations

# The service either wait for the iterations to finish to answer,
# or answer immediatly a Success after launching the function of Led Ring control.
# if iterations is 0, answer immediatly in any case, because the function never
# stops.
bool wait_end

---
int32 status
string message
```
</details>

<details><summary>Nested type <code>niryo_robot_led_ring/LedRingAnimation</code></summary>

```
int32 NONE = -1
int32 SOLID = 1
int32 FLASHING = 2
int32 ALTERNATE = 3
int32 CHASE = 4
int32 COLOR_WIPE = 5
int32 RAINBOW = 6
int32 RAINBOW_CYLE = 7
int32 RAINBOW_CHASE = 8
int32 GO_UP = 9
int32 GO_UP_AND_DOWN = 10
int32 BREATH = 11
int32 SNAKE = 12
int32 CUSTOM = 13

int32 animation
```
</details>

### setLedRingSingleLedColor

`#led_ring`

**Service** (server) · `/niryo_robot_led_ring/set_led_color`  
Type: `niryo_robot_led_ring/SetLedColor` · audience: clients

Set the color of one LED (id 0-29).

<details><summary>Definition (from the interface file)</summary>

```
int8 led_id
std_msgs/ColorRGBA color

---
int32 status
string message
```
</details>

### getLedRingColors

`#led_ring`

**Service** (server) · `/niryo_robot_led_ring/get_led_colors`  
Type: `niryo_robot_led_ring/GetLedColors` · audience: clients

Colors currently displayed by the 30 LEDs.

<details><summary>Definition (from the interface file)</summary>

```
---
std_msgs/ColorRGBA[] led_ring_colors
int32 status
string message
```
</details>

### niryoStudioConnectionCommand

`#led_ring`

**Topic** (subscribe) · `/niryo_robot_user_interface/niryo_studio_connection`  
No queue_size  
Type: `niryo_robot_user_interface/ConnectionState` · audience: clients

Connection state of a Niryo Studio client (CONNECTION / OK / CLOSE, with the client uuid); the LED ring flashes purple on a new connection. No publisher in the stack: expected from Niryo Studio through rosbridge (to be confirmed).

Example:

```
rostopic pub -1 /niryo_robot_user_interface/niryo_studio_connection niryo_robot_user_interface/ConnectionState "{uuid: 'studio-1', state: 'CONNECTION'}"
```

<details><summary>Definition (from the interface file)</summary>

```
string connection = CONNECTION
string ok = OK
string close = CLOSE

string uuid
string state
```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/visualization_marker_array` | topic | publish | `visualization_msgs/MarkerArray` | simulation, clients |
| `/niryo_robot_status/robot_status` | topic | subscribe | `niryo_robot_status/RobotStatus` | internal |
| `/niryo_robot/blockly/save_current_point` | topic | subscribe | `std_msgs/Int32` | internal |
| `/niryo_robot/hotspot_button_state` | topic | subscribe | `niryo_robot_rpi/HotspotButtonStatus` | internal |
