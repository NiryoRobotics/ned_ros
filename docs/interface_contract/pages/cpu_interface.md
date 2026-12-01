# CPU interface

Node `/niryo_robot_hardware_interface`<br>`(sub-namespace /niryo_robot_hardware_interface/cpu_interface)` · status **active**

Raspberry Pi CPU temperature monitoring: temperature in hardware_status, warning then shutdown of the Raspberry Pi above the thresholds. No topic or service of its own.

_Generated from `components/cpu_interface.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`cpuTemperatureWarnThresholdParam`](#cputemperaturewarnthresholdparam) | parameter | `/niryo_robot_hardware_interface/cpu_interface/temperature_warn_threshold` | all | ✓ / ✓ |
| [`cpuTemperatureShutdownThresholdParam`](#cputemperatureshutdownthresholdparam) | parameter | `/niryo_robot_hardware_interface/cpu_interface/temperature_shutdown_threshold` | all | ✓ / ✓ |

### cpuTemperatureWarnThresholdParam

`#cpu_interface`

**Parameter** (read, Once at startup) · `/niryo_robot_hardware_interface/cpu_interface/temperature_warn_threshold`  
Type: `int` · audience: internal

CPU temperature (degC, default 75) above which a warning is logged and the robot status raises its overheating warning.

<details><summary>Schema</summary>

```
int, e.g. 75
```
</details>

### cpuTemperatureShutdownThresholdParam

`#cpu_interface`

**Parameter** (read, Once at startup) · `/niryo_robot_hardware_interface/cpu_interface/temperature_shutdown_threshold`  
Type: `int` · audience: internal

CPU temperature (degC, default 85) above which the Raspberry Pi is shut down (not in simulation).

<details><summary>Schema</summary>

```
int, e.g. 85
```
</details>

## Dependencies

None.
