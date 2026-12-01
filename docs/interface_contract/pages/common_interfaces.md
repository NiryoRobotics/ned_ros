# Common interfaces

Node `All nodes` · status **active**

Conventions shared by the nodes of the stack.

_Generated from `components/common_interfaces.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`aggregatedLogsStream`](#aggregatedlogsstream) | topic | `/rosout_agg` | all | ✓ / ✓ |

### aggregatedLogsStream

`#common_interfaces` `#debug`

**Topic** (publish, On change) · `/rosout_agg`  
latched: no  
Type: `rosgraph_msgs/Log` · audience: internal, debug

Aggregated logs of all the nodes (rosout).

<details><summary>Definition (from the interface file)</summary>

```
std_msgs/Header header
byte level
string name
string msg
string file
string function
uint32 line
string[] topics
```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `<node>/initialized` | parameter | read_write | `bool` | internal |
| `<node>/log_level` | parameter | read | `string` | debug |
