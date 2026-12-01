# System software

Node `system-software (rosbridge client, repository system-software)` · status **active**

Not a node of this repository: system-software connects to the stack as a rosbridge client. Listed here because it publishes the setting_update topic. Its HTTP / Socket.IO API is not covered by this contract.

_Generated from `components/system_software.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`settingUpdatedEvent`](#settingupdatedevent) | topic | `/niryo_robot_system_api_client/setting_update` | ned, ned2, ned3_pro | ✓ / ✓ |

### settingUpdatedEvent

`#system_software`

**Topic** (publish, On change) · `/niryo_robot_system_api_client/setting_update`  
Type: `niryo_robot_system_api_client/Setting` · audience: system_software

Settings changed in system-software (api_key, sharing_allowed, modbus_port...): one message (name, value, type) per change, published through rosbridge.

<details><summary>Definition (from the interface file)</summary>

```
string name
string value
string type
```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_status/advertise_shutdown` | service | client | `niryo_robot_msgs/AdvertiseShutdown` | system_software |
| `/niryo_robot_status/heartbeat` | topic | subscribe | `std_msgs/Empty` | system_software |
