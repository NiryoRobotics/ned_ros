# System API client

Node `/niryo_robot_system_api_client` · status **active**

Bridge from the stack to system-software: settings services backed by the system-software database (HTTP), report of the boards versions and firmware update at startup.

_Generated from `components/system_api_client.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`getSetting`](#getsetting) | service | `/niryo_robot_system_api_client/settings/get` | all | ✓ / ✓ |
| [`setSetting`](#setsetting) | service | `/niryo_robot_system_api_client/settings/set` | all | ✓ / ✓ |
| [`getDatabaseSetting`](#getdatabasesetting) | service | `/niryo_robot_database/settings/get` | all | ✓ / ✓ |
| [`setDatabaseSetting`](#setdatabasesetting) | service | `/niryo_robot_database/settings/set` | all | ✓ / ✓ |
| [`databaseSettingUpdatedEvent`](#databasesettingupdatedevent) | topic | `/niryo_robot_database/setting_update` | all | ✓ / ✓ |

### getSetting

`#system_api_client`

**Service** (server) · `/niryo_robot_system_api_client/settings/get`  
Type: [`niryo_robot_system_api_client/GetSettings`](types.md#niryo_robot_system_api_clientgetsettings) · audience: internal

Read a setting of the system-software database.

Example:

```
rosservice call /niryo_robot_system_api_client/settings/get "name: 'purge_ros_log_on_startup'"
```

### setSetting

`#system_api_client`

**Service** (server) · `/niryo_robot_system_api_client/settings/set`  
Type: [`niryo_robot_system_api_client/SetSettings`](types.md#niryo_robot_system_api_clientsetsettings) · audience: internal

Write a setting of the system-software database. The request type field is ignored: the value is stored as a string.

### getDatabaseSetting

`#system_api_client`

**Service** (server) · `/niryo_robot_database/settings/get`  
Type: [`niryo_robot_system_api_client/GetSettings`](types.md#niryo_robot_system_api_clientgetsettings) · audience: internal

Alias of /niryo_robot_system_api_client/settings/get kept for backward compatibility.

### setDatabaseSetting

`#system_api_client`

**Service** (server) · `/niryo_robot_database/settings/set`  
Type: [`niryo_robot_system_api_client/SetSettings`](types.md#niryo_robot_system_api_clientsetsettings) · audience: internal

Alias of /niryo_robot_system_api_client/settings/set kept for backward compatibility.

### databaseSettingUpdatedEvent

`#system_api_client`

**Topic** (publish, On change) · `/niryo_robot_database/setting_update`  
latched: no · queue size: 5  
Type: [`niryo_robot_database/Setting`](types.md#niryo_robot_databasesetting) · audience: internal

Relay of /niryo_robot_system_api_client/setting_update kept for backward compatibility.

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_system_api_client/setting_update` | topic | subscribe | `niryo_robot_system_api_client/Setting` | system_software, internal |
| `/niryo_robot_hardware_interface/software_version` | topic | subscribe | `niryo_robot_msgs/SoftwareVersion` | internal |
