# Reports

Node `/niryo_robot_reports` · status **active**

Reports to the Niryo cloud: daily reports, test reports, alert reports from metrics thresholds, auto-diagnosis. Its cloud credentials come from system-software. Not launched on Niryo One.

_Generated from `components/reports.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`checkCloudConnection`](#checkcloudconnection) | service | `/niryo_robot_reports/check_connection` | ned, ned2, ned3_pro | ✓ / ✓ |
| [`runAutoDiagnosis`](#runautodiagnosis) | service | `/niryo_robot_reports/run_auto_diagnosis` | ned, ned2, ned3_pro | ✓ / ✓ |
| [`dailyReportCommand`](#dailyreportcommand) | topic | `/niryo_robot_reports/new_day` | ned, ned2, ned3_pro | ✓ / ✓ |
| [`testReportCommand`](#testreportcommand) | topic | `/niryo_robot_reports/test_report` | ned, ned2, ned3_pro | ✓ / ✓ |

### checkCloudConnection

`#reports`

**Service** (server) · `/niryo_robot_reports/check_connection`  
Type: `niryo_robot_reports/CheckConnection` · audience: internal, clients

Ping one cloud micro-service (daily, test, alert or auto-diagnosis reports).

<details><summary>Definition (from the interface file)</summary>

```
Service service
---
int32 status
bool result
```
</details>

<details><summary>Nested type <code>niryo_robot_reports/Service</code></summary>

```
int8 DAILY_REPORTS = 0
int8 TEST_REPORTS = 1
int8 ALERT_REPORTS = 2
int8 AUTO_DIAGNOSIS_REPORTS = 3

int8 to_test
```
</details>

### runAutoDiagnosis

`#reports`

**Service** (server) · `/niryo_robot_reports/run_auto_diagnosis`  
Type: `niryo_robot_reports/RunAutoDiagnosis` · audience: clients

Run the auto-diagnosis (I2C scan, LED, sound, connection, moves...) and send the report to the cloud.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

### dailyReportCommand

`#reports`

**Topic** (subscribe) · `/niryo_robot_reports/new_day`  
No queue_size  
Type: `std_msgs/Empty` · audience: internal

Trigger of the daily report, published by a system cron job, once a day and at boot.

Example:

```
rostopic pub --once /niryo_robot_reports/new_day std_msgs/Empty "{}"
```

<details><summary>Definition (from the interface file)</summary>

```

```
</details>

### testReportCommand

`#reports` `#debug`

**Topic** (subscribe) · `/niryo_robot_reports/test_report`  
No queue_size  
Type: `std_msgs/String` · audience: debug

JSON test report to send to the cloud, published by the end of production tests.

<details><summary>Definition (from the interface file)</summary>

```
string data
```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/niryo_robot_system_api_client/setting_update` | topic | subscribe | `niryo_robot_system_api_client/Setting` | system_software |
| `/niryo_robot_status/robot_status` | topic | subscribe | `niryo_robot_status/RobotStatus` | internal |
| `/niryo_robot_programs_manager_v2/execute_program` | action | client | `niryo_robot_programs_manager_v2/ExecuteProgram` | internal |
| `/niryo_robot_rpi/set_led_custom_blinker` | service | client | `niryo_robot_rpi/LedBlinker` | deprecated_models |
| `/niryo_robot_rpi/scan_i2c_bus` | service | client | `niryo_robot_rpi/ScanI2CBus` | internal |
| `/niryo_robot_sound/set_volume` | service | client | `niryo_robot_msgs/SetInt` | internal |
