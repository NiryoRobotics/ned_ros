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
Type: [`std_msgs/String`](types.md#std_msgsstring) · audience: clients, internal

Name of the sound being played ("" when none).

### soundList

`#sound`

**Topic** (publish, On change) · `/niryo_robot_sound/sound_database`  
latched: yes · queue size: 10  
Type: [`niryo_robot_sound/SoundList`](types.md#niryo_robot_soundsoundlist) · audience: clients

User and robot sounds available (name, duration).

### soundVolumeStatus

`#sound`

**Topic** (publish, On change) · `/niryo_robot_sound/volume`  
latched: yes · queue size: 10  
Type: [`std_msgs/UInt8`](types.md#std_msgsuint8) · audience: clients

Current volume (0-200 %).

### playSound

`#sound`

**Service** (server) · `/niryo_robot_sound/play`  
Type: [`niryo_robot_sound/PlaySound`](types.md#niryo_robot_soundplaysound) · audience: clients

Play a user sound between start_time_sec and end_time_sec (0 = whole sound), optionally waiting for its end.

Example:

```
rosservice call /niryo_robot_sound/play "{sound_name: 'ready.wav', start_time_sec: 0, end_time_sec: 0, wait_end: false}"
```

### overlaySound

`#sound`

**Service** (server) · `/niryo_robot_sound/overlay`  
Type: [`niryo_robot_sound/PlaySound`](types.md#niryo_robot_soundplaysound) · audience: internal

Play a sound over the current one.

### stopSound

`#sound`

**Service** (server) · `/niryo_robot_sound/stop`  
Type: [`niryo_robot_msgs/Trigger`](types.md#niryo_robot_msgstrigger) · audience: clients

Stop the sound being played.

### setSoundVolume

`#sound`

**Service** (server) · `/niryo_robot_sound/set_volume`  
Type: [`niryo_robot_msgs/SetInt`](types.md#niryo_robot_msgssetint) · audience: clients, internal

Set the volume (0-200 %); the value is persisted.

Example:

```
rosservice call /niryo_robot_sound/set_volume "value: 100"
```

### manageSounds

`#sound`

**Service** (server) · `/niryo_robot_sound/manage`  
Type: [`niryo_robot_sound/ManageSound`](types.md#niryo_robot_soundmanagesound) · audience: clients

Add (with the base64 data) or delete a user sound.

### sayText

`#sound`

**Service** (server) · `/niryo_robot_sound/text_to_speech`  
Type: [`niryo_robot_sound/TextToSpeech`](types.md#niryo_robot_soundtexttospeech) · audience: clients

Say a text in one of the supported languages (requires an Internet access).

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
Type: [`std_msgs/Empty`](types.md#std_msgsempty) · audience: clients

Niryo Studio heartbeat, published by Niryo Studio through rosbridge: each message plays the connection sound. On Ned3 Pro the program player also listens to it.

<details><summary>Details</summary>

No publisher in the stack. The program player considers Niryo Studio disconnected after 4 s without a message. The LED ring listens to /niryo_robot_user_interface/niryo_studio_connection instead.

</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_sound/send_sound` | service | client | `niryo_robot_sound/ManageSound` | clients |
| `/niryo_robot_status/robot_status` | topic | subscribe | `niryo_robot_status/RobotStatus` | internal |
