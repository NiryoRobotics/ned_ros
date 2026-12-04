# Interface contract

Generated from `components/*.yaml` — do not edit. Rules: see the [README](../README.md). Fields of the types: see [ROS types](types.md).

| Component | Node | Provides | Uses |
|---|---|---|---|
| [Arm commander](arm_commander.md) | `/niryo_robot_arm_commander` | 31 | 22 |
| [Common interfaces](common_interfaces.md) | `All nodes` | 1 | 2 |
| [Conveyor interface](conveyor_interface.md) | `/niryo_robot_hardware_interface`<br>`(sub-namespace /niryo_robot_hardware_interface/conveyor)` | 6 | 0 |
| [CPU interface](cpu_interface.md) | `/niryo_robot_hardware_interface`<br>`(sub-namespace /niryo_robot_hardware_interface/cpu_interface)` | 2 | 0 |
| [End effector GUI](end_effector_gui.md) | `/end_effector_publisher_gui (rosrun)` | 0 | 3 |
| [End effector interface](end_effector_interface.md) | `/niryo_robot_hardware_interface`<br>`(sub-namespace /niryo_robot_hardware_interface/end_effector_interface)` | 6 | 1 |
| [Hardware interface](hardware_interface.md) | `/niryo_robot_hardware_interface` | 5 | 6 |
| [Infrastructure](infrastructure.md) | `/rosbridge_websocket`<br>`/rosapi`<br>`/tf2_web_republisher`<br>`/foxglove_spawner`<br>`/foxglove_bridge` | 2 | 7 |
| [Joints interface](joints_interface.md) | `/niryo_robot_hardware_interface`<br>`(sub-namespace /niryo_robot_hardware_interface/joints_interface)` | 11 | 5 |
| [LED ring](led_ring.md) | `/niryo_robot_led_ring` | 5 | 4 |
| [Metrics](metrics.md) | `/niryo_robot_metrics` | 2 | 0 |
| [Modbus](modbus.md) | `/niryo_robot_modbus` | 2 | 50 |
| [Poses handlers](poses_handlers.md) | `/niryo_robot_poses_handlers` | 22 | 4 |
| [Program player](program_player.md) | `/program_player` | 0 | 7 |
| [Programs manager v1](programs_manager_v1.md) | `/niryo_robot_programs_manager` | 11 | 1 |
| [Programs manager v2](programs_manager_v2.md) | `/niryo_robot_programs_manager_v2` | 12 | 2 |
| [Reports](reports.md) | `/niryo_robot_reports` | 4 | 6 |
| [ROS control](ros_control.md) | `/niryo_robot_hardware_interface (controller manager)`<br>`/controller_spawner` | 10 | 2 |
| [RPi](rpi.md) | `/niryo_robot_rpi` | 23 | 19 |
| [Sound](sound.md) | `/niryo_robot_sound` | 11 | 2 |
| [Status](status.md) | `/niryo_robot_status` | 5 | 15 |
| [System API client](system_api_client.md) | `/niryo_robot_system_api_client` | 5 | 2 |
| [System software](system_software.md) | `system-software (rosbridge client, repository system-software)` | 1 | 2 |
| [Tools commander](tools_commander.md) | `/niryo_robot_tools_commander` | 12 | 11 |
| [Tools interface](tools_interface.md) | `/niryo_robot_hardware_interface`<br>`(sub-namespace /niryo_robot_hardware_interface/tools_interface)` | 9 | 0 |
| [TTL debug tools](ttl_debug_tools.md) | `/read_custom_value`<br>`/send_custom_value` | 0 | 2 |
| [TTL driver](ttl_driver.md) | `/niryo_robot_hardware_interface`<br>`(sub-namespace /niryo_robot_hardware_interface/ttl_driver)` | 9 | 0 |
| [User interface](user_interface.md) | `/niryo_robot_user_interface` | 7 | 79 |
| [Vision](vision.md) | `/niryo_robot_vision` | 18 | 0 |

## Legend

| Field | Values |
|---|---|
| kind | topic, service, action, parameter |
| role | publish, subscribe, server, client, read, read_write |
| models | all, niryo_one, ned, ned2, ned3_pro |
| audience | clients, system_software, modbus, internal, debug, simulation, deprecated_models |
| availability | real, sim |
| status | active, obsolete |
