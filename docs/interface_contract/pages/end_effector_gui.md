# End effector GUI

Node `/end_effector_publisher_gui (rosrun)` · status **active**

Development tool: a small GUI that fakes the three end effector buttons. Not launched by the bringup.

_Generated from `components/end_effector_gui.yaml` — do not edit._

## Provided interfaces

None.

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_hardware_interface/end_effector_interface/free_drive_button_status` | topic | publish | `end_effector_interface/EEButtonStatus` | debug, simulation |
| `/niryo_robot_hardware_interface/end_effector_interface/save_pos_button_status` | topic | publish | `end_effector_interface/EEButtonStatus` | debug, simulation |
| `/niryo_robot_hardware_interface/end_effector_interface/custom_button_status` | topic | publish | `end_effector_interface/EEButtonStatus` | debug, simulation |
