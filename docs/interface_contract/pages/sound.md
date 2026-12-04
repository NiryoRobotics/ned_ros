# Sound

Node `/niryo_robot_sound` · status **active**

Sound of Ned2 / Ned3 Pro: robot sounds on status changes, user sounds, volume, text to speech (needs Internet). Only launched on Ned2 / Ned3 Pro.

_Generated from `components/sound.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`playingSoundStatus`](#playingsoundstatus) | topic | `/niryo_robot_sound/sound` | ned2, ned3_pro | ✓ / ✓ |
| [`soundList`](#soundlist) | topic | `/niryo_robot_sound/sound_database` | ned2, ned3_pro | ✓ / ✓ |
| [`soundVolumeStatus`](#soundvolumestatus) | topic | `/niryo_robot_sound/volume` | ned2, ned3_pro | ✓ / ✓ |
| [`playSound`](#playsound) | service | `/niryo_robot_sound/play` | ned2, ned3_pro | ✓ / ✓ |
| [`overlaySound`](#overlaysound) | service | `/niryo_robot_sound/overlay` | ned2, ned3_pro | ✓ / ✓ |
| [`stopSound`](#stopsound) | service | `/niryo_robot_sound/stop` | ned2, ned3_pro | ✓ / ✓ |
| [`setSoundVolume`](#setsoundvolume) | service | `/niryo_robot_sound/set_volume` | ned2, ned3_pro | ✓ / ✓ |
| [`manageSounds`](#managesounds) | service | `/niryo_robot_sound/manage` | ned2, ned3_pro | ✓ / ✓ |
| [`sayText`](#saytext) | service | `/niryo_robot_sound/text_to_speech` | ned2, ned3_pro | ✓ / ✓ |
| [`shutdownSoundNameParam`](#shutdownsoundnameparam) | parameter | `/niryo_robot_sound/robot_sounds/turn_off_sound` | ned2, ned3_pro | ✓ / ✓ |
| [`niryoStudioHeartbeatCommand`](#niryostudioheartbeatcommand) | topic | `/niryo_studio_connection` | ned2, ned3_pro | ✓ / ✓ |

### playingSoundStatus

`#sound`

**Topic** (publish, On change) · `/niryo_robot_sound/sound`  
latched: yes · queue size: 10  
Type: `std_msgs/String` · audience: clients, internal

Name of the sound being played ("" when none).

<details><summary>Definition (from the interface file)</summary>

```
string data
```
</details>

### soundList

`#sound`

**Topic** (publish, On change) · `/niryo_robot_sound/sound_database`  
latched: yes · queue size: 10  
Type: `niryo_robot_sound/SoundList` · audience: clients

User and robot sounds available (name, duration).

<details><summary>Definition (from the interface file)</summary>

```
niryo_robot_sound/SoundObject[] sounds
```
</details>

<details><summary>Nested type <code>niryo_robot_sound/SoundObject</code></summary>

```
string name
float64 duration
```
</details>

### soundVolumeStatus

`#sound`

**Topic** (publish, On change) · `/niryo_robot_sound/volume`  
latched: yes · queue size: 10  
Type: `std_msgs/UInt8` · audience: clients

Current volume (0-200 %).

<details><summary>Definition (from the interface file)</summary>

```
uint8 data
```
</details>

### playSound

`#sound`

**Service** (server) · `/niryo_robot_sound/play`  
Type: `niryo_robot_sound/PlaySound` · audience: clients

Play a user sound between start_time_sec and end_time_sec (0 = whole sound), optionally waiting for its end.

Example:

```
rosservice call /niryo_robot_sound/play "{sound_name: 'ready.wav', start_time_sec: 0, end_time_sec: 0, wait_end: false}"
```

<details><summary>Definition (from the interface file)</summary>

```
string sound_name

float64 start_time_sec
float64 end_time_sec  #if 0 or if end_time_sec>sound_duration the entire sound will be played

bool wait_end

---
int32 status
string message
```
</details>

### overlaySound

`#sound`

**Service** (server) · `/niryo_robot_sound/overlay`  
Type: `niryo_robot_sound/PlaySound` · audience: internal

Play a sound over the current one.

<details><summary>Definition (from the interface file)</summary>

```
string sound_name

float64 start_time_sec
float64 end_time_sec  #if 0 or if end_time_sec>sound_duration the entire sound will be played

bool wait_end

---
int32 status
string message
```
</details>

### stopSound

`#sound`

**Service** (server) · `/niryo_robot_sound/stop`  
Type: `niryo_robot_msgs/Trigger` · audience: clients

Stop the sound being played.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

### setSoundVolume

`#sound`

**Service** (server) · `/niryo_robot_sound/set_volume`  
Type: `niryo_robot_msgs/SetInt` · audience: clients, internal

Set the volume (0-200 %); the value is persisted.

Example:

```
rosservice call /niryo_robot_sound/set_volume "value: 100"
```

<details><summary>Definition (from the interface file)</summary>

```
int32 value
---
int32 status
string message
```
</details>

### manageSounds

`#sound`

**Service** (server) · `/niryo_robot_sound/manage`  
Type: `niryo_robot_sound/ManageSound` · audience: clients

Add (with the base64 data) or delete a user sound.

<details><summary>Definition (from the interface file)</summary>

```
string sound_name

int8 ADD = 1
int8 DELETE = 2
int8 action

# Data to add a new sound
string sound_data

---
int32 status
string message
```
</details>

### sayText

`#sound`

**Service** (server) · `/niryo_robot_sound/text_to_speech`  
Type: `niryo_robot_sound/TextToSpeech` · audience: clients

Say a text in one of the supported languages (requires an Internet access).

<details><summary>Definition (from the interface file)</summary>

```
string text # < 100 char

int8 ENGLISH = 0
int8 FRENCH = 1
int8 SPANISH = 3
int8 MANDARIN = 4
int8 PORTUGUESE = 5

int8 language
---
bool success
string message
```
</details>

### shutdownSoundNameParam

`#sound`

**Parameter** (read) · `/niryo_robot_sound/robot_sounds/turn_off_sound`  
Type: `string` · audience: internal

Name of the shutdown sound.

<details><summary>Schema</summary>

```
string
```
</details>

### niryoStudioHeartbeatCommand

`#sound`

**Topic** (subscribe) · `/niryo_studio_connection`  
No queue_size  
Type: `std_msgs/Empty` · audience: clients

Niryo Studio heartbeat, published by Niryo Studio through rosbridge: each message plays the connection sound. On Ned3 Pro the program player also listens to it.

<details><summary>Details</summary>

No publisher in the stack. The program player considers Niryo Studio disconnected after 4 s without a message. The LED ring listens to /niryo_robot_user_interface/niryo_studio_connection instead.

</details>

<details><summary>Definition (from the interface file)</summary>

```

```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_sound/send_sound` | service | client | `niryo_robot_sound/ManageSound` | clients |
| `/niryo_robot_status/robot_status` | topic | subscribe | `niryo_robot_status/RobotStatus` | internal |
