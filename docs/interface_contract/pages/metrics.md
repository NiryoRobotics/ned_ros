# Metrics

Node `/niryo_robot_metrics` · status **active**

System metrics on request: CPU, RAM, disk, temperature, uptime and boots. Not launched on Niryo One.

_Generated from `components/metrics.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`getMetric`](#getmetric) | service | `/niryo_robot_metrics/get_metric` | ned, ned2, ned3_pro | ✓ / ✓ |
| [`listMetrics`](#listmetrics) | service | `/niryo_robot_metrics/available_metrics` | ned, ned2, ned3_pro | ✓ / ✓ |

### getMetric

`#metrics`

**Service** (server) · `/niryo_robot_metrics/get_metric`  
Type: `niryo_robot_metrics/GetMetric` · audience: clients

Value of one metric by name (value as string, with its unit).

Example:

```
rosservice call /niryo_robot_metrics/get_metric "name: 'cpu_usage'"
```

<details><summary>Definition (from the interface file)</summary>

```
string name
---
uint8 status
niryo_robot_metrics/Metric metric
```
</details>

<details><summary>Nested type <code>niryo_robot_metrics/Metric</code></summary>

```
string name
string value
string unit
```
</details>

### listMetrics

`#metrics`

**Service** (server) · `/niryo_robot_metrics/available_metrics`  
Type: `niryo_robot_msgs/GetStringList` · audience: clients

Names of the available metrics.

<details><summary>Definition (from the interface file)</summary>

```
---
string[] string_list
```
</details>

## Dependencies

None.
