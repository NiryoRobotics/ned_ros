# TTL debug tools

Node `/read_custom_value`<br>`/send_custom_value` · status **active**

Command line scripts of ttl_debug_tools to read / write a raw register of a TTL device while the stack runs (the ttl_debug_tools C++ binary talks to the bus directly, without ROS).

_Generated from `components/ttl_debug_tools.yaml` — do not edit._

## Provided interfaces

None.

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot/ttl_driver/read_custom_value` | service | client | `ttl_driver/ReadCustomValue` | debug |
| `/niryo_robot/ttl_driver/send_custom_value` | service | client | `ttl_driver/WriteCustomValue` | debug |
