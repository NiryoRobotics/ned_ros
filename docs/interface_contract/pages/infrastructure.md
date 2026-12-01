# Infrastructure

Node `/rosbridge_websocket`<br>`/rosapi`<br>`/tf2_web_republisher`<br>`/foxglove_spawner`<br>`/foxglove_bridge` · status **active**

Third-party nodes and shared parameters started by niryo_robot_bringup: rosbridge (clients and system-software), tf2_web_republisher, Foxglove bridge, shared /niryo_robot parameters.

_Generated from `components/infrastructure.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`callRosapi`](#callrosapi) | service | `/rosapi/*` | all | ✓ / ✓ |
| [`republishTransformsForWeb`](#republishtransformsforweb) | action | `/tf2_web_republisher` | all | ✓ / ✓ |

### callRosapi

`#infrastructure`

**Service** (server) · `/rosapi/*`  
Type: `rosapi/*` · audience: clients

rosapi services (topics, services, params, node list...) launched with rosbridge.

<details><summary>Schema</summary>

```
See the rosapi package (Noetic).
```
</details>

### republishTransformsForWeb

`#infrastructure`

**Action** (server) · `/tf2_web_republisher`  
Type: `tf2_web_republisher/TFSubscription` · audience: clients

Throttled TF for web clients (roslibjs TFClient), e.g. the 3D view of Niryo Studio.

<details><summary>Schema</summary>

```
goal: string[] source_frames, string target_frame, float32 angular_thres, float32 trans_thres, float32 rate
---
---
geometry_msgs/TransformStamped[] transforms
```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot/hardware_version` | parameter | read | `string` | internal, clients |
| `/niryo_robot/simulation_mode` | parameter | read | `bool` | internal, clients |
| `/niryo_robot/info/robot_type` | parameter | read | `string` | clients |
| `/niryo_robot/info/ros_version` | parameter | read | `string` | internal |
| `/niryo_robot/info/image_version` | parameter | read | `string` | internal |
| `/niryo_robot/robot_state/rate_publish_state` | parameter | read | `double` | internal |
| `/niryo_robot/python_ros_wrapper/*` | parameter | read | `int` | clients |
