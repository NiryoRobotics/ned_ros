# ROS types

Fields of the types of the provided topics, services and actions, and of the types they nest. Machine-readable form: `niryo_robot_bringup/config/ros_types.json`. Rules: see the [README](../README.md).

_Generated from the `.msg` / `.srv` / `.action` files and `external_types.yaml` — do not edit._

## Primitives

| Primitive | JSON encoding (rosbridge) |
|---|---|
| `bool` | JSON boolean |
| `int8` | JSON number (integer) |
| `uint8` | JSON number (integer) |
| `int16` | JSON number (integer) |
| `uint16` | JSON number (integer) |
| `int32` | JSON number (integer) |
| `uint32` | JSON number (integer) |
| `int64` | JSON number (integer); not exact above 2^53 in JavaScript |
| `uint64` | JSON number (integer); not exact above 2^53 in JavaScript |
| `float32` | JSON number; NaN and infinity are sent as null |
| `float64` | JSON number; NaN and infinity are sent as null |
| `string` | JSON string |
| `time` | JSON object {"secs": integer, "nsecs": integer} |
| `duration` | JSON object {"secs": integer, "nsecs": integer} |
| `char` | JSON number (integer); deprecated alias of uint8 |
| `byte` | JSON number (integer); deprecated alias of int8 |
| `uint8[]` | base64 JSON string in the messages sent by rosbridge, fixed-size arrays included; in the messages it receives, rosbridge takes a base64 string or an array of numbers |
| `char[]` | base64 JSON string in the messages sent by rosbridge, fixed-size arrays included; in the messages it receives, rosbridge takes a base64 string or an array of numbers |

## Types

### control_msgs/FollowJointTrajectoryAction

Action · external  
Used by: [`followJointTrajectory`](ros_control.md#followjointtrajectory)

**Goal**

| Field | Type | Description |
|---|---|---|
| `trajectory` | [`trajectory_msgs/JointTrajectory`](#trajectory_msgsjointtrajectory) |  |
| `path_tolerance` | [`control_msgs/JointTolerance[]`](#control_msgsjointtolerance) |  |
| `goal_tolerance` | [`control_msgs/JointTolerance[]`](#control_msgsjointtolerance) |  |
| `goal_time_tolerance` | `duration` |  |

**Result**

| Field | Type | Description |
|---|---|---|
| `error_code` | `int32` |  |
| `error_string` | `string` |  |

Constants: `SUCCESSFUL` = `0` (int32), `INVALID_GOAL` = `-1` (int32), `INVALID_JOINTS` = `-2` (int32), `OLD_HEADER_TIMESTAMP` = `-3` (int32), `PATH_TOLERANCE_VIOLATED` = `-4` (int32), `GOAL_TOLERANCE_VIOLATED` = `-5` (int32)

**Feedback**

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) |  |
| `joint_names` | `string[]` |  |
| `desired` | [`trajectory_msgs/JointTrajectoryPoint`](#trajectory_msgsjointtrajectorypoint) |  |
| `actual` | [`trajectory_msgs/JointTrajectoryPoint`](#trajectory_msgsjointtrajectorypoint) |  |
| `error` | [`trajectory_msgs/JointTrajectoryPoint`](#trajectory_msgsjointtrajectorypoint) |  |

### control_msgs/JointTolerance

Message · external  
Used by: [`control_msgs/FollowJointTrajectoryAction`](#control_msgsfollowjointtrajectoryaction)

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `position` | `float64` | in radians or meters (for a revolute or prismatic joint, respectively) |
| `velocity` | `float64` | in rad/sec or m/sec |
| `acceleration` | `float64` | in rad/sec^2 or m/sec^2 |

### control_msgs/JointTrajectoryControllerState

Message · external  
Used by: [`trajectoryControllerStatus`](ros_control.md#trajectorycontrollerstatus)

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) |  |
| `joint_names` | `string[]` |  |
| `desired` | [`trajectory_msgs/JointTrajectoryPoint`](#trajectory_msgsjointtrajectorypoint) |  |
| `actual` | [`trajectory_msgs/JointTrajectoryPoint`](#trajectory_msgsjointtrajectorypoint) |  |
| `error` | [`trajectory_msgs/JointTrajectoryPoint`](#trajectory_msgsjointtrajectorypoint) | Redundant, but useful |

### control_msgs/QueryTrajectoryState

Service · external  
Used by: [`getTrajectoryPointAtTime`](ros_control.md#gettrajectorypointattime)

**Request**

| Field | Type | Description |
|---|---|---|
| `time` | `time` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `name` | `string[]` |  |
| `position` | `float64[]` |  |
| `velocity` | `float64[]` |  |
| `acceleration` | `float64[]` |  |

### controller_manager_msgs/ControllerState

Message · external  
Used by: [`controller_manager_msgs/ListControllers`](#controller_manager_msgslistcontrollers)

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `state` | `string` |  |
| `type` | `string` |  |
| `claimed_resources` | [`controller_manager_msgs/HardwareInterfaceResources[]`](#controller_manager_msgshardwareinterfaceresources) |  |

### controller_manager_msgs/HardwareInterfaceResources

Message · external  
Used by: [`controller_manager_msgs/ControllerState`](#controller_manager_msgscontrollerstate)

| Field | Type | Description |
|---|---|---|
| `hardware_interface` | `string` |  |
| `resources` | `string[]` |  |

### controller_manager_msgs/ListControllerTypes

Service · external  
Used by: [`listControllerTypes`](ros_control.md#listcontrollertypes)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `types` | `string[]` |  |
| `base_classes` | `string[]` |  |

### controller_manager_msgs/ListControllers

Service · external  
Used by: [`listControllers`](ros_control.md#listcontrollers)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `controller` | [`controller_manager_msgs/ControllerState[]`](#controller_manager_msgscontrollerstate) |  |

### controller_manager_msgs/LoadController

Service · external  
Used by: [`loadController`](ros_control.md#loadcontroller)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `ok` | `bool` |  |

### controller_manager_msgs/ReloadControllerLibraries

Service · external  
Used by: [`reloadControllerLibraries`](ros_control.md#reloadcontrollerlibraries)

**Request**

| Field | Type | Description |
|---|---|---|
| `force_kill` | `bool` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `ok` | `bool` |  |

### controller_manager_msgs/SwitchController

Service · external  
Used by: [`switchController`](ros_control.md#switchcontroller)

**Request**

| Field | Type | Description |
|---|---|---|
| `start_controllers` | `string[]` |  |
| `stop_controllers` | `string[]` |  |
| `strictness` | `int32` |  |
| `start_asap` | `bool` |  |
| `timeout` | `float64` |  |

Constants: `BEST_EFFORT` = `1` (int32), `STRICT` = `2` (int32)

**Response**

| Field | Type | Description |
|---|---|---|
| `ok` | `bool` |  |

### controller_manager_msgs/UnloadController

Service · external  
Used by: [`unloadController`](ros_control.md#unloadcontroller)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `ok` | `bool` |  |

### conveyor_interface/ControlConveyor

Service · source `niryo_robot_hardware_stack/conveyor_interface/srv/ControlConveyor.srv`  
Used by: [`controlConveyor`](conveyor_interface.md#controlconveyor)

**Request**

| Field | Type | Description |
|---|---|---|
| `id` | `uint8` |  |
| `control_on` | `bool` |  |
| `speed` | `int16` |  |
| `direction` | `int8` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int16` |  |
| `message` | `string` |  |

### conveyor_interface/ConveyorFeedback

Message · source `niryo_robot_hardware_stack/conveyor_interface/msg/ConveyorFeedback.msg`  
Used by: [`conveyor_interface/ConveyorFeedbackArray`](#conveyor_interfaceconveyorfeedbackarray)

| Field | Type | Description |
|---|---|---|
| `conveyor_id` | `uint8` |  |
| `connection_state` | `bool` |  |
| `running` | `bool` |  |
| `speed` | `int16` |  |
| `direction` | `int8` |  |

### conveyor_interface/ConveyorFeedbackArray

Message · source `niryo_robot_hardware_stack/conveyor_interface/msg/ConveyorFeedbackArray.msg`  
Used by: [`conveyorStatus`](conveyor_interface.md#conveyorstatus)

| Field | Type | Description |
|---|---|---|
| `conveyors` | [`conveyor_interface/ConveyorFeedback[]`](#conveyor_interfaceconveyorfeedback) |  |

### conveyor_interface/GetHardwareId

Service · source `niryo_robot_hardware_stack/conveyor_interface/srv/GetHardwareId.srv`  
Used by: [`getConveyorHardwareId`](conveyor_interface.md#getconveyorhardwareid)

**Request**

| Field | Type | Description |
|---|---|---|
| `id` | `uint8` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int16` |  |
| `message` | `string` |  |
| `hardware_id` | `string` |  |

### conveyor_interface/SetConveyor

Service · source `niryo_robot_hardware_stack/conveyor_interface/srv/SetConveyor.srv`  
Used by: [`manageConveyors`](conveyor_interface.md#manageconveyors)

**Request**

| Field | Type | Description |
|---|---|---|
| `cmd` | `uint8` |  |
| `id` | `uint8` |  |

Constants: `ADD` = `1` (uint8), `REMOVE` = `2` (uint8)

**Response**

| Field | Type | Description |
|---|---|---|
| `id` | `int16` |  |
| `status` | `int16` |  |
| `message` | `string` |  |
| `hardware_id` | `string` |  |

### end_effector_interface/EEButtonStatus

Message · source `niryo_robot_hardware_stack/end_effector_interface/msg/EEButtonStatus.msg`  
Used by: [`freeDriveButtonStatus`](end_effector_interface.md#freedrivebuttonstatus), [`savePositionButtonStatus`](end_effector_interface.md#savepositionbuttonstatus), [`customButtonStatus`](end_effector_interface.md#custombuttonstatus)

| Field | Type | Description |
|---|---|---|
| `action` | `uint8` |  |

Constants: `HANDLE_HELD_ACTION` = `0` (uint8), `LONG_PUSH_ACTION` = `1` (uint8), `SINGLE_PUSH_ACTION` = `2` (uint8), `DOUBLE_PUSH_ACTION` = `3` (uint8), `NO_ACTION` = `100` (uint8)

### end_effector_interface/EEIOState

Message · source `niryo_robot_hardware_stack/end_effector_interface/msg/EEIOState.msg`  
Used by: [`endEffectorIoStatus`](end_effector_interface.md#endeffectoriostatus)

| Field | Type | Description |
|---|---|---|
| `digital_input` | `bool` |  |
| `digital_output` | `bool` |  |

### end_effector_interface/SetEEDigitalOut

Service · source `niryo_robot_hardware_stack/end_effector_interface/srv/SetEEDigitalOut.srv`  
Used by: [`setEndEffectorDigitalOutput`](end_effector_interface.md#setendeffectordigitaloutput)

**Request**

| Field | Type | Description |
|---|---|---|
| `data` | `bool` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `state` | `bool` |  |

### geometry_msgs/Point

Message · external  
Used by: [`geometry_msgs/Pose`](#geometry_msgspose), [`niryo_robot_arm_commander/ArmMoveCommand`](#niryo_robot_arm_commanderarmmovecommand), [`niryo_robot_msgs/RobotState`](#niryo_robot_msgsrobotstate), [`niryo_robot_poses_handlers/DynamicFrame`](#niryo_robot_poses_handlersdynamicframe), [`niryo_robot_poses_handlers/GetTransformPose`](#niryo_robot_poses_handlersgettransformpose), [`niryo_robot_poses_handlers/GetWorkspaceMatrixPoses`](#niryo_robot_poses_handlersgetworkspacematrixposes), [`niryo_robot_poses_handlers/GetWorkspacePoints`](#niryo_robot_poses_handlersgetworkspacepoints), [`niryo_robot_poses_handlers/NiryoPose`](#niryo_robot_poses_handlersniryopose), [`niryo_robot_poses_handlers/Workspace`](#niryo_robot_poses_handlersworkspace), [`niryo_robot_tools_commander/SetTCP`](#niryo_robot_tools_commandersettcp), [`niryo_robot_tools_commander/TCP`](#niryo_robot_tools_commandertcp), [`visualization_msgs/Marker`](#visualization_msgsmarker)

| Field | Type | Description |
|---|---|---|
| `x` | `float64` |  |
| `y` | `float64` |  |
| `z` | `float64` |  |

### geometry_msgs/Pose

Message · external  
Used by: [`geometry_msgs/PoseStamped`](#geometry_msgsposestamped), [`niryo_robot_arm_commander/ArmMoveCommand`](#niryo_robot_arm_commanderarmmovecommand), [`niryo_robot_arm_commander/ComputeTrajectory`](#niryo_robot_arm_commandercomputetrajectory), [`visualization_msgs/Marker`](#visualization_msgsmarker)

| Field | Type | Description |
|---|---|---|
| `position` | [`geometry_msgs/Point`](#geometry_msgspoint) |  |
| `orientation` | [`geometry_msgs/Quaternion`](#geometry_msgsquaternion) |  |

### geometry_msgs/PoseStamped

Message · external  
Used by: [`armRelativeTcpPoseStatus`](poses_handlers.md#armrelativetcpposestatus)

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) |  |
| `pose` | [`geometry_msgs/Pose`](#geometry_msgspose) |  |

### geometry_msgs/Quaternion

Message · external  
Used by: [`geometry_msgs/Pose`](#geometry_msgspose), [`geometry_msgs/Transform`](#geometry_msgstransform), [`niryo_robot_arm_commander/ArmMoveCommand`](#niryo_robot_arm_commanderarmmovecommand), [`niryo_robot_msgs/RobotState`](#niryo_robot_msgsrobotstate), [`niryo_robot_poses_handlers/DynamicFrame`](#niryo_robot_poses_handlersdynamicframe), [`niryo_robot_poses_handlers/GetWorkspaceMatrixPoses`](#niryo_robot_poses_handlersgetworkspacematrixposes), [`niryo_robot_poses_handlers/NiryoPose`](#niryo_robot_poses_handlersniryopose), [`niryo_robot_tools_commander/SetTCP`](#niryo_robot_tools_commandersettcp), [`niryo_robot_tools_commander/TCP`](#niryo_robot_tools_commandertcp)

| Field | Type | Description |
|---|---|---|
| `x` | `float64` |  |
| `y` | `float64` |  |
| `z` | `float64` |  |
| `w` | `float64` |  |

### geometry_msgs/Transform

Message · external  
Used by: [`geometry_msgs/TransformStamped`](#geometry_msgstransformstamped)

| Field | Type | Description |
|---|---|---|
| `translation` | [`geometry_msgs/Vector3`](#geometry_msgsvector3) |  |
| `rotation` | [`geometry_msgs/Quaternion`](#geometry_msgsquaternion) |  |

### geometry_msgs/TransformStamped

Message · external  
Used by: [`tf2_msgs/TFMessage`](#tf2_msgstfmessage)

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) |  |
| `child_frame_id` | `string` | the frame id of the child frame |
| `transform` | [`geometry_msgs/Transform`](#geometry_msgstransform) |  |

### geometry_msgs/Twist

Message · external  
Used by: [`niryo_robot_msgs/RobotState`](#niryo_robot_msgsrobotstate)

| Field | Type | Description |
|---|---|---|
| `linear` | [`geometry_msgs/Vector3`](#geometry_msgsvector3) |  |
| `angular` | [`geometry_msgs/Vector3`](#geometry_msgsvector3) |  |

### geometry_msgs/Vector3

Message · external  
Used by: [`geometry_msgs/Transform`](#geometry_msgstransform), [`geometry_msgs/Twist`](#geometry_msgstwist), [`visualization_msgs/Marker`](#visualization_msgsmarker)

| Field | Type | Description |
|---|---|---|
| `x` | `float64` |  |
| `y` | `float64` |  |
| `z` | `float64` |  |

### joints_interface/FactoryCalibration

Service · source `niryo_robot_hardware_stack/joints_interface/srv/FactoryCalibration.srv`  
Used by: [`factoryCalibrateMotors`](joints_interface.md#factorycalibratemotors)

**Request**

| Field | Type | Description |
|---|---|---|
| `command` | `uint8` |  |
| `ids` | `uint8[]` |  |

Constants: `START` = `2` (int8), `STOP` = `4` (int8)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_arm_commander/ArmMoveCommand

Message · source `niryo_robot_arm_commander/msg/ArmMoveCommand.msg`  
Used by: [`niryo_robot_arm_commander/RobotMoveAction`](#niryo_robot_arm_commanderrobotmoveaction)

| Field | Type | Description |
|---|---|---|
| `cmd_type` | `int32` |  |
| `tcp_version` | `int32` |  |
| `joints` | `float64[]` |  |
| `position` | [`geometry_msgs/Point`](#geometry_msgspoint) |  |
| `rpy` | [`niryo_robot_msgs/RPY`](#niryo_robot_msgsrpy) |  |
| `orientation` | [`geometry_msgs/Quaternion`](#geometry_msgsquaternion) |  |
| `shift` | [`niryo_robot_arm_commander/ShiftPose`](#niryo_robot_arm_commandershiftpose) |  |
| `list_poses` | [`geometry_msgs/Pose[]`](#geometry_msgspose) |  |
| `dist_smoothing` | `float32` |  |
| `trajectory` | [`trajectory_msgs/JointTrajectory`](#trajectory_msgsjointtrajectory) |  |
| `args` | `float64[]` |  |

Constants: `JOINTS` = `0` (int32): uses joints, `POSE` = `1` (int32): uses position and rpy, `POSITION` = `2` (int32): uses position, `RPY` = `3` (int32): uses rpy, `POSE_QUAT` = `4` (int32): uses position and orientation, `LINEAR_POSE` = `5` (int32): uses position and rpy, `SHIFT_POSE` = `6` (int32): uses shift, `SHIFT_LINEAR_POSE` = `7` (int32): uses shift, `EXECUTE_TRAJ` = `8` (int32): uses dist_smoothing, list_poses, `DRAW_SPIRAL` = `9` (int32), `DRAW_CIRCLE` = `10` (int32), `EXECUTE_FULL_TRAJ` = `11` (int32), `EXECUTE_RAW_TRAJ` = `12` (int32), `LEGACY` = `1` (int32), `DH_CONVENTION` = `2` (int32)

### niryo_robot_arm_commander/CommandJog

Message · source `niryo_robot_arm_commander/msg/CommandJog.msg`  
Used by: [`jogPoseCommand`](arm_commander.md#jogposecommand), [`jogJointsCommand`](arm_commander.md#jogjointscommand)

| Field | Type | Description |
|---|---|---|
| `cmd` | `int32` |  |
| `shift_values` | `float32[]` |  |
| `reference_frame` | `string` |  |

Constants: `JOINTS_SHIFT` = `1` (int32), `POSE_SHIFT` = `2` (int32)

### niryo_robot_arm_commander/ComputeTrajectory

Service · source `niryo_robot_arm_commander/srv/ComputeTrajectory.srv`  
Used by: [`computeWaypointedTrajectory`](arm_commander.md#computewaypointedtrajectory)

**Request**

| Field | Type | Description |
|---|---|---|
| `list_poses` | [`geometry_msgs/Pose[]`](#geometry_msgspose) |  |
| `dist_smoothing` | `float32` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `trajectory` | [`trajectory_msgs/JointTrajectory`](#trajectory_msgsjointtrajectory) |  |

### niryo_robot_arm_commander/GetFK

Service · source `niryo_robot_arm_commander/srv/GetFK.srv`  
Used by: [`computeForwardKinematics`](arm_commander.md#computeforwardkinematics)

**Request**

| Field | Type | Description |
|---|---|---|
| `joints` | `float32[]` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `pose` | [`niryo_robot_msgs/RobotState`](#niryo_robot_msgsrobotstate) |  |

### niryo_robot_arm_commander/GetIK

Service · source `niryo_robot_arm_commander/srv/GetIK.srv`  
Used by: [`computeInverseKinematics`](arm_commander.md#computeinversekinematics)

**Request**

| Field | Type | Description |
|---|---|---|
| `pose` | [`niryo_robot_msgs/RobotState`](#niryo_robot_msgsrobotstate) |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `joints` | `float32[]` |  |

### niryo_robot_arm_commander/GetJointLimits

Service · source `niryo_robot_arm_commander/srv/GetJointLimits.srv`  
Used by: [`getJointLimits`](arm_commander.md#getjointlimits)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `joint_limits` | [`niryo_robot_arm_commander/JointLimits[]`](#niryo_robot_arm_commanderjointlimits) |  |

### niryo_robot_arm_commander/GetTrajectory

Service · source `niryo_robot_arm_commander/srv/GetTrajectory.srv`  
Used by: [`getSavedTrajectory`](arm_commander.md#getsavedtrajectory)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `trajectory` | [`trajectory_msgs/JointTrajectory`](#trajectory_msgsjointtrajectory) |  |
| `corrected_trajectory` | `bool` |  |

### niryo_robot_arm_commander/JogShift

Service · source `niryo_robot_arm_commander/srv/JogShift.srv`  
Used by: [`jogArm`](arm_commander.md#jogarm)

**Request**

| Field | Type | Description |
|---|---|---|
| `cmd` | `int32` |  |
| `shift_values` | `float32[]` |  |
| `reference_frame` | `string` |  |

Constants: `JOINTS_SHIFT` = `1` (int32), `POSE_SHIFT` = `2` (int32)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_arm_commander/JointLimits

Message · source `niryo_robot_arm_commander/msg/JointLimits.msg`  
Used by: [`niryo_robot_arm_commander/GetJointLimits`](#niryo_robot_arm_commandergetjointlimits)

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `min` | `float64` |  |
| `max` | `float64` |  |

### niryo_robot_arm_commander/ManageTrajectory

Service · source `niryo_robot_arm_commander/srv/ManageTrajectory.srv`  
Used by: [`manageSavedTrajectories`](arm_commander.md#managesavedtrajectories)

**Request**

| Field | Type | Description |
|---|---|---|
| `cmd` | `int32` |  |
| `name` | `string` |  |
| `new_name` | `string` |  |
| `description` | `string` |  |
| `trajectory` | [`trajectory_msgs/JointTrajectory`](#trajectory_msgsjointtrajectory) |  |

Constants: `DELETE_ALL` = `-2` (int32), `DELETE` = `-1` (int32), `SAVE` = `1` (int32), `SAVE_LAST_LEARNED` = `2` (int32), `UPDATE` = `3` (int32), `EXECUTE` = `4` (int32), `EXECUTE_REGISTERED` = `5` (int32), `GO_TO_FIRST_POINT` = `6` (int32)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_arm_commander/PausePlanExecution

Message · source `niryo_robot_arm_commander/msg/PausePlanExecution.msg`  
Used by: [`programPauseStatus`](rpi.md#programpausestatus)

| Field | Type | Description |
|---|---|---|
| `state` | `int8` |  |

Constants: `STANDBY` = `0` (int8), `PLAY` = `1` (int8), `PAUSE` = `2` (int8), `RESUME` = `3` (int8), `CANCEL` = `4` (int8), `PAUSE_TIMEOUT` = `30.0` (float64)

### niryo_robot_arm_commander/RobotMoveAction

Action · source `niryo_robot_arm_commander/action/RobotMove.action`  
Used by: [`moveArm`](arm_commander.md#movearm)

**Goal**

| Field | Type | Description |
|---|---|---|
| `cmd` | [`niryo_robot_arm_commander/ArmMoveCommand`](#niryo_robot_arm_commanderarmmovecommand) |  |

**Result**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

**Feedback**

| Field | Type | Description |
|---|---|---|
| `state` | [`niryo_robot_msgs/RobotState`](#niryo_robot_msgsrobotstate) |  |

### niryo_robot_arm_commander/ShiftPose

Message · source `niryo_robot_arm_commander/msg/ShiftPose.msg`  
Used by: [`niryo_robot_arm_commander/ArmMoveCommand`](#niryo_robot_arm_commanderarmmovecommand)

| Field | Type | Description |
|---|---|---|
| `axis_number` | `int32` |  |
| `value` | `float64` |  |

### niryo_robot_database/Setting

Message · source `niryo_robot_database/msg/Setting.msg`  
Used by: [`databaseSettingUpdatedEvent`](system_api_client.md#databasesettingupdatedevent)

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `value` | `string` |  |
| `type` | `string` |  |

### niryo_robot_led_ring/GetLedColors

Service · source `niryo_robot_led_ring/srv/GetLedColors.srv`  
Used by: [`getLedRingColors`](led_ring.md#getledringcolors)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `led_ring_colors` | [`std_msgs/ColorRGBA[]`](#std_msgscolorrgba) |  |
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_led_ring/LedRingAnimation

Message · source `niryo_robot_led_ring/msg/LedRingAnimation.msg`  
Used by: [`niryo_robot_led_ring/LedRingStatus`](#niryo_robot_led_ringledringstatus), [`niryo_robot_led_ring/LedUser`](#niryo_robot_led_ringleduser)

| Field | Type | Description |
|---|---|---|
| `animation` | `int32` |  |

Constants: `NONE` = `-1` (int32), `SOLID` = `1` (int32), `FLASHING` = `2` (int32), `ALTERNATE` = `3` (int32), `CHASE` = `4` (int32), `COLOR_WIPE` = `5` (int32), `RAINBOW` = `6` (int32), `RAINBOW_CYLE` = `7` (int32), `RAINBOW_CHASE` = `8` (int32), `GO_UP` = `9` (int32), `GO_UP_AND_DOWN` = `10` (int32), `BREATH` = `11` (int32), `SNAKE` = `12` (int32), `CUSTOM` = `13` (int32)

### niryo_robot_led_ring/LedRingStatus

Message · source `niryo_robot_led_ring/msg/LedRingStatus.msg`  
Used by: [`ledRingStatus`](led_ring.md#ledringstatus)

| Field | Type | Description |
|---|---|---|
| `led_mode` | `int32` |  |
| `animation_mode` | [`niryo_robot_led_ring/LedRingAnimation`](#niryo_robot_led_ringledringanimation) |  |
| `animation_color` | [`std_msgs/ColorRGBA`](#std_msgscolorrgba) | except for rainbow related animation |

Constants: `ROBOT_STATUS` = `1` (int32), `USER` = `2` (int32)

### niryo_robot_led_ring/LedUser

Service · source `niryo_robot_led_ring/srv/LedUser.srv`  
Used by: [`setLedRingAnimation`](led_ring.md#setledringanimation)

**Request**

| Field | Type | Description |
|---|---|---|
| `animation_mode` | [`niryo_robot_led_ring/LedRingAnimation`](#niryo_robot_led_ringledringanimation) |  |
| `colors` | [`std_msgs/ColorRGBA[]`](#std_msgscolorrgba) |  |
| `period` | `float64` | Time of 1 iteration in seconds |
| `iterations` | `int16` |  |
| `wait_end` | `bool` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_led_ring/SetLedColor

Service · source `niryo_robot_led_ring/srv/SetLedColor.srv`  
Used by: [`setLedRingSingleLedColor`](led_ring.md#setledringsingleledcolor)

**Request**

| Field | Type | Description |
|---|---|---|
| `led_id` | `int8` |  |
| `color` | [`std_msgs/ColorRGBA`](#std_msgscolorrgba) |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_metrics/GetMetric

Service · source `niryo_robot_metrics/srv/GetMetric.srv`  
Used by: [`getMetric`](metrics.md#getmetric)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `uint8` |  |
| `metric` | [`niryo_robot_metrics/Metric`](#niryo_robot_metricsmetric) |  |

### niryo_robot_metrics/Metric

Message · source `niryo_robot_metrics/msg/Metric.msg`  
Used by: [`niryo_robot_metrics/GetMetric`](#niryo_robot_metricsgetmetric)

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `value` | `string` |  |
| `unit` | `string` |  |

### niryo_robot_msgs/AdvertiseShutdown

Service · source `niryo_robot_msgs/srv/AdvertiseShutdown.srv`  
Used by: [`shutdownRobot`](rpi.md#shutdownrobot), [`announceShutdown`](status.md#announceshutdown)

**Request**

| Field | Type | Description |
|---|---|---|
| `value` | `int8` |  |

Constants: `SHUTDOWN` = `1` (int8), `REBOOT` = `2` (int8), `UPDATE` = `3` (int8)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_msgs/BasicObject

Message · source `niryo_robot_msgs/msg/BasicObject.msg`  
Used by: [`niryo_robot_msgs/BasicObjectArray`](#niryo_robot_msgsbasicobjectarray), [`niryo_robot_msgs/GetNameDescriptionList`](#niryo_robot_msgsgetnamedescriptionlist)

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `description` | `string` |  |

### niryo_robot_msgs/BasicObjectArray

Message · source `niryo_robot_msgs/msg/BasicObjectArray.msg`  
Used by: [`savedTrajectoryList`](arm_commander.md#savedtrajectorylist), [`savedPoseList`](poses_handlers.md#savedposelist), [`workspaceList`](poses_handlers.md#workspacelist), [`dynamicFrameList`](poses_handlers.md#dynamicframelist)

| Field | Type | Description |
|---|---|---|
| `objects` | [`niryo_robot_msgs/BasicObject[]`](#niryo_robot_msgsbasicobject) |  |

### niryo_robot_msgs/GetBool

Service · source `niryo_robot_msgs/srv/GetBool.srv`  
Used by: [`isArmCommandActive`](arm_commander.md#isarmcommandactive)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `value` | `bool` |  |

### niryo_robot_msgs/GetFloatList

Service · source `niryo_robot_msgs/srv/GetFloatList.srv`  
Used by: [`getHomePosition`](joints_interface.md#gethomeposition)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `values` | `float32[]` |  |
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_msgs/GetNameDescriptionList

Service · source `niryo_robot_msgs/srv/GetNameDescriptionList.srv`  
Used by: [`listSavedTrajectories`](arm_commander.md#listsavedtrajectories), [`listSavedPoses`](poses_handlers.md#listsavedposes), [`listWorkspaces`](poses_handlers.md#listworkspaces), [`listDynamicFrames`](poses_handlers.md#listdynamicframes)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `name_list` | `string[]` |  |
| `description_list` | `string[]` |  |
| `objects` | [`niryo_robot_msgs/BasicObject[]`](#niryo_robot_msgsbasicobject) |  |

### niryo_robot_msgs/GetStringList

Service · source `niryo_robot_msgs/srv/GetStringList.srv`  
Used by: [`listMetrics`](metrics.md#listmetrics)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `string_list` | `string[]` |  |

### niryo_robot_msgs/HardwareStatus

Message · source `niryo_robot_msgs/msg/HardwareStatus.msg`  
Used by: [`hardwareStatus`](hardware_interface.md#hardwarestatus)

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) |  |
| `rpi_temperature` | `int32` |  |
| `hardware_version` | `string` |  |
| `hardware_state` | `int8` |  |
| `connection_up` | `bool` |  |
| `error_message` | `string` |  |
| `calibration_needed` | `bool` |  |
| `calibration_in_progress` | `bool` |  |
| `motor_names` | `string[]` |  |
| `motor_types` | `string[]` |  |
| `temperatures` | `int32[]` |  |
| `voltages` | `float64[]` |  |
| `hardware_errors` | `int32[]` |  |
| `hardware_errors_message` | `string[]` |  |

Constants: `ERROR` = `-1` (int8), `NORMAL` = `0` (int8), `DEBUG` = `1` (int8), `REBOOT` = `2` (int8)

### niryo_robot_msgs/ObjectPose

Message · source `niryo_robot_msgs/msg/ObjectPose.msg`  
Used by: [`niryo_robot_vision/ObjDetection`](#niryo_robot_visionobjdetection)

| Field | Type | Description |
|---|---|---|
| `x` | `float64` |  |
| `y` | `float64` |  |
| `z` | `float64` |  |
| `roll` | `float64` |  |
| `pitch` | `float64` |  |
| `yaw` | `float64` |  |

### niryo_robot_msgs/Ping

Service · source `niryo_robot_msgs/srv/Ping.srv`  
Used by: [`reportRosWrapperRunning`](status.md#reportroswrapperrunning)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `state` | `bool` |  |

**Response**

No field.

### niryo_robot_msgs/RPY

Message · source `niryo_robot_msgs/msg/RPY.msg`  
Used by: [`niryo_robot_arm_commander/ArmMoveCommand`](#niryo_robot_arm_commanderarmmovecommand), [`niryo_robot_msgs/RobotState`](#niryo_robot_msgsrobotstate), [`niryo_robot_poses_handlers/DynamicFrame`](#niryo_robot_poses_handlersdynamicframe), [`niryo_robot_poses_handlers/GetTransformPose`](#niryo_robot_poses_handlersgettransformpose), [`niryo_robot_poses_handlers/NiryoPose`](#niryo_robot_poses_handlersniryopose), [`niryo_robot_tools_commander/SetTCP`](#niryo_robot_tools_commandersettcp), [`niryo_robot_tools_commander/TCP`](#niryo_robot_tools_commandertcp)

| Field | Type | Description |
|---|---|---|
| `roll` | `float64` |  |
| `pitch` | `float64` |  |
| `yaw` | `float64` |  |

### niryo_robot_msgs/RobotState

Message · source `niryo_robot_msgs/msg/RobotState.msg`  
Used by: [`armTcpPoseStatus`](arm_commander.md#armtcpposestatus), [`niryo_robot_arm_commander/GetFK`](#niryo_robot_arm_commandergetfk), [`niryo_robot_arm_commander/GetIK`](#niryo_robot_arm_commandergetik), [`niryo_robot_arm_commander/RobotMoveAction`](#niryo_robot_arm_commanderrobotmoveaction), [`niryo_robot_poses_handlers/DynamicFrame`](#niryo_robot_poses_handlersdynamicframe), [`niryo_robot_poses_handlers/GetTargetPose`](#niryo_robot_poses_handlersgettargetpose), [`niryo_robot_poses_handlers/GetWorkspaceRobotPoses`](#niryo_robot_poses_handlersgetworkspacerobotposes), [`niryo_robot_poses_handlers/Workspace`](#niryo_robot_poses_handlersworkspace)

| Field | Type | Description |
|---|---|---|
| `position` | [`geometry_msgs/Point`](#geometry_msgspoint) |  |
| `rpy` | [`niryo_robot_msgs/RPY`](#niryo_robot_msgsrpy) |  |
| `orientation` | [`geometry_msgs/Quaternion`](#geometry_msgsquaternion) |  |
| `twist` | [`geometry_msgs/Twist`](#geometry_msgstwist) |  |
| `tcp_speed` | `float64` |  |

### niryo_robot_msgs/SetBool

Service · source `niryo_robot_msgs/srv/SetBool.srv`  
Used by: [`enableJog`](arm_commander.md#enablejog), [`setEndEffectorDigitalInput`](end_effector_interface.md#setendeffectordigitalinput), [`enableLearningMode`](joints_interface.md#enablelearningmode), [`enableTcp`](tools_commander.md#enabletcp), [`enableVideoStreaming`](vision.md#enablevideostreaming)

**Request**

| Field | Type | Description |
|---|---|---|
| `value` | `bool` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_msgs/SetFloatList

Service · source `niryo_robot_msgs/srv/SetFloatList.srv`  
Used by: [`setHomePosition`](joints_interface.md#sethomeposition)

**Request**

| Field | Type | Description |
|---|---|---|
| `values` | `float32[]` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_msgs/SetInt

Service · source `niryo_robot_msgs/srv/SetInt.srv`  
Used by: [`setArmMaxVelocity`](arm_commander.md#setarmmaxvelocity), [`setArmMaxAcceleration`](arm_commander.md#setarmmaxacceleration), [`calibrateMotors`](joints_interface.md#calibratemotors), [`setTopButtonMode`](rpi.md#settopbuttonmode), [`purgeRosLogs`](rpi.md#purgeroslogs), [`setRosLogPurgeOnStartup`](rpi.md#setroslogpurgeonstartup), [`setBaseLedColor`](rpi.md#setbaseledcolor), [`setSoundVolume`](sound.md#setsoundvolume), [`equipElectromagnet`](tools_commander.md#equipelectromagnet), [`setSimulatedTool`](tools_interface.md#setsimulatedtool), [`setDynamixelLeds`](ttl_driver.md#setdynamixelleds)

**Request**

| Field | Type | Description |
|---|---|---|
| `value` | `int32` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_msgs/SetString

Service · source `niryo_robot_msgs/srv/SetString.srv`  
Used by: [`setRelativeTcpPoseFrame`](poses_handlers.md#setrelativetcpposeframe), [`setVideoSource`](vision.md#setvideosource)

**Request**

| Field | Type | Description |
|---|---|---|
| `value` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_msgs/SoftwareVersion

Message · source `niryo_robot_msgs/msg/SoftwareVersion.msg`  
Used by: [`softwareVersionsStatus`](hardware_interface.md#softwareversionsstatus)

| Field | Type | Description |
|---|---|---|
| `rpi_image_version` | `string` |  |
| `ros_niryo_robot_version` | `string` |  |
| `robot_version` | `string` |  |
| `motor_names` | `string[]` |  |
| `stepper_firmware_versions` | `string[]` |  |
| `model_numbers` | `uint16[]` |  |

### niryo_robot_msgs/Trigger

Service · source `niryo_robot_msgs/srv/Trigger.srv`  
Used by: [`stopArm`](arm_commander.md#stoparm), [`startMotorsReport`](hardware_interface.md#startmotorsreport), [`stopMotorsReport`](hardware_interface.md#stopmotorsreport), [`rebootMotors`](hardware_interface.md#rebootmotors), [`requestNewCalibration`](joints_interface.md#requestnewcalibration), [`resetTrajectoryController`](joints_interface.md#resettrajectorycontroller), [`resetHomePosition`](joints_interface.md#resethomeposition), [`stopLegacyProgram`](programs_manager_v1.md#stoplegacyprogram), [`executeLegacyAutorunProgram`](programs_manager_v1.md#executelegacyautorunprogram), [`stopProgram`](programs_manager_v2.md#stopprogram), [`executeAutorunProgram`](programs_manager_v2.md#executeautorunprogram), [`stopSound`](sound.md#stopsound), [`updateTool`](tools_commander.md#updatetool), [`resetTcp`](tools_commander.md#resettcp), [`rebootToolMotor`](tools_interface.md#reboottoolmotor), [`pingPyniryoServer`](user_interface.md#pingpyniryoserver)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_poses_handlers/DynamicFrame

Message · source `niryo_robot_poses_handlers/msg/DynamicFrame.msg`  
Used by: [`niryo_robot_poses_handlers/GetDynamicFrame`](#niryo_robot_poses_handlersgetdynamicframe), [`niryo_robot_poses_handlers/ManageDynamicFrame`](#niryo_robot_poses_handlersmanagedynamicframe)

| Field | Type | Description |
|---|---|---|
| `name` | `string` | maximum length of dynamic_frame's name is 30 characters |
| `new_name` | `string` |  |
| `description` | `string` |  |
| `belong_to_workspace` | `bool` |  |
| `position` | [`geometry_msgs/Point`](#geometry_msgspoint) |  |
| `rpy` | [`niryo_robot_msgs/RPY`](#niryo_robot_msgsrpy) |  |
| `orientation` | [`geometry_msgs/Quaternion`](#geometry_msgsquaternion) |  |
| `points` | [`geometry_msgs/Point[]`](#geometry_msgspoint) |  |
| `poses` | [`niryo_robot_msgs/RobotState[]`](#niryo_robot_msgsrobotstate) |  |

### niryo_robot_poses_handlers/GetDynamicFrame

Service · source `niryo_robot_poses_handlers/srv/GetDynamicFrame.srv`  
Used by: [`getDynamicFrame`](poses_handlers.md#getdynamicframe)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `dynamic_frame` | [`niryo_robot_poses_handlers/DynamicFrame`](#niryo_robot_poses_handlersdynamicframe) |  |

### niryo_robot_poses_handlers/GetPose

Service · source `niryo_robot_poses_handlers/srv/GetPose.srv`  
Used by: [`getSavedPose`](poses_handlers.md#getsavedpose)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `pose` | [`niryo_robot_poses_handlers/NiryoPose`](#niryo_robot_poses_handlersniryopose) |  |

### niryo_robot_poses_handlers/GetTargetPose

Service · source `niryo_robot_poses_handlers/srv/GetTargetPose.srv`  
Used by: [`getWorkspaceTargetPose`](poses_handlers.md#getworkspacetargetpose)

**Request**

| Field | Type | Description |
|---|---|---|
| `workspace` | `string` |  |
| `height_offset` | `float32` |  |
| `x_rel` | `float32` |  |
| `y_rel` | `float32` |  |
| `yaw_rel` | `float32` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `target_pose` | [`niryo_robot_msgs/RobotState`](#niryo_robot_msgsrobotstate) |  |

### niryo_robot_poses_handlers/GetTransformPose

Service · source `niryo_robot_poses_handlers/srv/GetTransformPose.srv`  
Used by: [`transformPose`](poses_handlers.md#transformpose)

**Request**

| Field | Type | Description |
|---|---|---|
| `source_frame` | `string` |  |
| `local_frame` | `string` |  |
| `position` | [`geometry_msgs/Point`](#geometry_msgspoint) |  |
| `rpy` | [`niryo_robot_msgs/RPY`](#niryo_robot_msgsrpy) |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `position` | [`geometry_msgs/Point`](#geometry_msgspoint) |  |
| `rpy` | [`niryo_robot_msgs/RPY`](#niryo_robot_msgsrpy) |  |

### niryo_robot_poses_handlers/GetWorkspaceMatrixPoses

Service · source `niryo_robot_poses_handlers/srv/GetWorkspaceMatrixPoses.srv`  
Used by: [`getWorkspaceMatrixPoses`](poses_handlers.md#getworkspacematrixposes)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `matrix_position` | [`geometry_msgs/Point[]`](#geometry_msgspoint) |  |
| `matrix_orientation` | [`geometry_msgs/Quaternion[]`](#geometry_msgsquaternion) |  |

### niryo_robot_poses_handlers/GetWorkspacePoints

Service · source `niryo_robot_poses_handlers/srv/GetWorkspacePoints.srv`  
Used by: [`getWorkspacePoints`](poses_handlers.md#getworkspacepoints)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `points` | [`geometry_msgs/Point[]`](#geometry_msgspoint) |  |

### niryo_robot_poses_handlers/GetWorkspaceRatio

Service · source `niryo_robot_poses_handlers/srv/GetWorkspaceRatio.srv`  
Used by: [`getWorkspaceRatio`](poses_handlers.md#getworkspaceratio)

**Request**

| Field | Type | Description |
|---|---|---|
| `workspace` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `ratio` | `float32` | width/height |

### niryo_robot_poses_handlers/GetWorkspaceRobotPoses

Service · source `niryo_robot_poses_handlers/srv/GetWorkspaceRobotPoses.srv`  
Used by: [`getWorkspaceRobotPoses`](poses_handlers.md#getworkspacerobotposes)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `poses` | [`niryo_robot_msgs/RobotState[]`](#niryo_robot_msgsrobotstate) |  |

### niryo_robot_poses_handlers/ManageDynamicFrame

Service · source `niryo_robot_poses_handlers/srv/ManageDynamicFrame.srv`  
Used by: [`manageDynamicFrames`](poses_handlers.md#managedynamicframes)

**Request**

| Field | Type | Description |
|---|---|---|
| `cmd` | `int32` |  |
| `dynamic_frame` | [`niryo_robot_poses_handlers/DynamicFrame`](#niryo_robot_poses_handlersdynamicframe) |  |

Constants: `SAVE` = `1` (int32), `SAVE_WITH_POINTS` = `2` (int32), `EDIT` = `3` (int32), `DELETE` = `-1` (int32)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_poses_handlers/ManagePose

Service · source `niryo_robot_poses_handlers/srv/ManagePose.srv`  
Used by: [`manageSavedPoses`](poses_handlers.md#managesavedposes)

**Request**

| Field | Type | Description |
|---|---|---|
| `cmd` | `int32` |  |
| `pose` | [`niryo_robot_poses_handlers/NiryoPose`](#niryo_robot_poses_handlersniryopose) |  |

Constants: `SAVE` = `1` (int32), `DELETE` = `-1` (int32)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_poses_handlers/ManageWorkspace

Service · source `niryo_robot_poses_handlers/srv/ManageWorkspace.srv`  
Used by: [`manageWorkspaces`](poses_handlers.md#manageworkspaces)

**Request**

| Field | Type | Description |
|---|---|---|
| `cmd` | `int32` |  |
| `workspace` | [`niryo_robot_poses_handlers/Workspace`](#niryo_robot_poses_handlersworkspace) |  |

Constants: `SAVE` = `1` (int32), `SAVE_WITH_POINTS` = `2` (int32), `DELETE` = `-1` (int32)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_poses_handlers/NiryoPose

Message · source `niryo_robot_poses_handlers/msg/NiryoPose.msg`  
Used by: [`niryo_robot_poses_handlers/GetPose`](#niryo_robot_poses_handlersgetpose), [`niryo_robot_poses_handlers/ManagePose`](#niryo_robot_poses_handlersmanagepose)

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `description` | `string` |  |
| `pose_version` | `int32` |  |
| `tcp_version` | `string` |  |
| `joints` | `float64[]` |  |
| `position` | [`geometry_msgs/Point`](#geometry_msgspoint) |  |
| `rpy` | [`niryo_robot_msgs/RPY`](#niryo_robot_msgsrpy) |  |
| `orientation` | [`geometry_msgs/Quaternion`](#geometry_msgsquaternion) |  |

### niryo_robot_poses_handlers/Workspace

Message · source `niryo_robot_poses_handlers/msg/Workspace.msg`  
Used by: [`niryo_robot_poses_handlers/ManageWorkspace`](#niryo_robot_poses_handlersmanageworkspace)

| Field | Type | Description |
|---|---|---|
| `name` | `string` | maximum lenght of workspace's name is 30 characters |
| `description` | `string` |  |
| `points` | [`geometry_msgs/Point[]`](#geometry_msgspoint) |  |
| `poses` | [`niryo_robot_msgs/RobotState[]`](#niryo_robot_msgsrobotstate) |  |

### niryo_robot_programs_manager/ExecuteProgram

Service · source `niryo_robot_programs_manager/srv/ExecuteProgram.srv`  
Used by: [`executeLegacyProgram`](programs_manager_v1.md#executelegacyprogram)

**Request**

| Field | Type | Description |
|---|---|---|
| `execute_from_string` | `bool` |  |
| `name` | `string` |  |
| `code_string` | `string` |  |
| `language` | [`niryo_robot_programs_manager/ProgramLanguage`](#niryo_robot_programs_managerprogramlanguage) |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int16` |  |
| `message` | `string` |  |
| `output` | `string` |  |

### niryo_robot_programs_manager/GetProgram

Service · source `niryo_robot_programs_manager/srv/GetProgram.srv`  
Used by: [`getLegacyProgram`](programs_manager_v1.md#getlegacyprogram)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `language` | [`niryo_robot_programs_manager/ProgramLanguage`](#niryo_robot_programs_managerprogramlanguage) |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `code` | `string` |  |
| `description` | `string` |  |
| `saved_at` | `string` |  |

### niryo_robot_programs_manager/GetProgramAutorunInfos

Service · source `niryo_robot_programs_manager/srv/GetProgramAutorunInfos.srv`  
Used by: [`getLegacyProgramAutorunSettings`](programs_manager_v1.md#getlegacyprogramautorunsettings)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `language` | [`niryo_robot_programs_manager/ProgramLanguage`](#niryo_robot_programs_managerprogramlanguage) |  |
| `name` | `string` |  |
| `mode` | `int8` |  |

Constants: `ONE_SHOT` = `1` (int8), `LOOP` = `2` (int8)

### niryo_robot_programs_manager/GetProgramList

Service · source `niryo_robot_programs_manager/srv/GetProgramList.srv`  
Used by: [`listLegacyPrograms`](programs_manager_v1.md#listlegacyprograms)

**Request**

| Field | Type | Description |
|---|---|---|
| `language` | [`niryo_robot_programs_manager/ProgramLanguage`](#niryo_robot_programs_managerprogramlanguage) |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `programs_names` | `string[]` |  |
| `list_of_language_list` | [`niryo_robot_programs_manager/ProgramLanguageList[]`](#niryo_robot_programs_managerprogramlanguagelist) |  |
| `programs_description` | `string[]` |  |

### niryo_robot_programs_manager/ManageProgram

Service · source `niryo_robot_programs_manager/srv/ManageProgram.srv`  
Used by: [`manageLegacyPrograms`](programs_manager_v1.md#managelegacyprograms)

**Request**

| Field | Type | Description |
|---|---|---|
| `cmd` | `int8` |  |
| `name` | `string` |  |
| `language` | [`niryo_robot_programs_manager/ProgramLanguage`](#niryo_robot_programs_managerprogramlanguage) |  |
| `code` | `string` |  |
| `description` | `string` |  |
| `allow_overwrite` | `bool` |  |

Constants: `SAVE` = `1` (int32), `DELETE` = `-1` (int32)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int16` |  |
| `message` | `string` |  |

### niryo_robot_programs_manager/ProgramIsRunning

Message · source `niryo_robot_programs_manager/msg/ProgramIsRunning.msg`  
Used by: [`legacyProgramRunningStatus`](programs_manager_v1.md#legacyprogramrunningstatus)

| Field | Type | Description |
|---|---|---|
| `program_is_running` | `bool` |  |
| `last_execution_status` | `int8` |  |
| `last_execution_msg` | `string` |  |

Constants: `EXECUTION_ERROR` = `-2` (int8), `FILE_ERROR` = `-1` (int8), `NONE` = `0` (int8), `PREEMPTED` = `1` (int8), `SUCCESS` = `2` (int8)

### niryo_robot_programs_manager/ProgramLanguage

Message · source `niryo_robot_programs_manager/msg/ProgramLanguage.msg`  
Used by: [`niryo_robot_programs_manager/ExecuteProgram`](#niryo_robot_programs_managerexecuteprogram), [`niryo_robot_programs_manager/GetProgram`](#niryo_robot_programs_managergetprogram), [`niryo_robot_programs_manager/GetProgramAutorunInfos`](#niryo_robot_programs_managergetprogramautoruninfos), [`niryo_robot_programs_manager/GetProgramList`](#niryo_robot_programs_managergetprogramlist), [`niryo_robot_programs_manager/ManageProgram`](#niryo_robot_programs_managermanageprogram), [`niryo_robot_programs_manager/ProgramLanguageList`](#niryo_robot_programs_managerprogramlanguagelist), [`niryo_robot_programs_manager/SetProgramAutorun`](#niryo_robot_programs_managersetprogramautorun)

| Field | Type | Description |
|---|---|---|
| `used` | `int8` |  |

Constants: `NONE` = `-1` (int8), `ALL` = `0` (int8), `PYTHON2` = `1` (int8), `PYTHON3` = `2` (int8), `BLOCKLY` = `66` (int8)

### niryo_robot_programs_manager/ProgramLanguageList

Message · source `niryo_robot_programs_manager/msg/ProgramLanguageList.msg`  
Used by: [`niryo_robot_programs_manager/GetProgramList`](#niryo_robot_programs_managergetprogramlist), [`niryo_robot_programs_manager/ProgramList`](#niryo_robot_programs_managerprogramlist)

| Field | Type | Description |
|---|---|---|
| `language_list` | [`niryo_robot_programs_manager/ProgramLanguage[]`](#niryo_robot_programs_managerprogramlanguage) |  |

### niryo_robot_programs_manager/ProgramList

Message · source `niryo_robot_programs_manager/msg/ProgramList.msg`  
Used by: [`legacyProgramList`](programs_manager_v1.md#legacyprogramlist)

| Field | Type | Description |
|---|---|---|
| `programs_names` | `string[]` |  |
| `list_of_language_list` | [`niryo_robot_programs_manager/ProgramLanguageList[]`](#niryo_robot_programs_managerprogramlanguagelist) |  |
| `programs_description` | `string[]` |  |

### niryo_robot_programs_manager/SetProgramAutorun

Service · source `niryo_robot_programs_manager/srv/SetProgramAutorun.srv`  
Used by: [`setLegacyProgramAutorun`](programs_manager_v1.md#setlegacyprogramautorun)

**Request**

| Field | Type | Description |
|---|---|---|
| `language` | [`niryo_robot_programs_manager/ProgramLanguage`](#niryo_robot_programs_managerprogramlanguage) |  |
| `name` | `string` |  |
| `mode` | `int8` |  |

Constants: `DISABLE` = `0` (int8), `ONE_SHOT` = `1` (int8), `LOOP` = `2` (int8)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int16` |  |
| `message` | `string` |  |

### niryo_robot_programs_manager_v2/CreateProgram

Service · source `niryo_robot_programs_manager_v2/srv/CreateProgram.srv`  
Used by: [`createProgram`](programs_manager_v2.md#createprogram)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `description` | `string` |  |
| `python_code` | `string` |  |
| `blockly_code` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int16` |  |
| `message` | `string` |  |
| `program_id` | `string` |  |

### niryo_robot_programs_manager_v2/DeleteProgram

Service · source `niryo_robot_programs_manager_v2/srv/DeleteProgram.srv`  
Used by: [`deleteProgram`](programs_manager_v2.md#deleteprogram)

**Request**

| Field | Type | Description |
|---|---|---|
| `program_id` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int16` |  |
| `message` | `string` |  |

### niryo_robot_programs_manager_v2/ExecuteProgramAction

Action · source `niryo_robot_programs_manager_v2/action/ExecuteProgram.action`  
Used by: [`executeProgram`](programs_manager_v2.md#executeprogram)

**Goal**

| Field | Type | Description |
|---|---|---|
| `program_id` | `string` |  |
| `code_string` | `string` |  |

**Result**

| Field | Type | Description |
|---|---|---|
| `status` | `int16` |  |
| `message` | `string` |  |

**Feedback**

| Field | Type | Description |
|---|---|---|
| `output` | `string` |  |

### niryo_robot_programs_manager_v2/GetProgram

Service · source `niryo_robot_programs_manager_v2/srv/GetProgram.srv`  
Used by: [`getProgram`](programs_manager_v2.md#getprogram)

**Request**

| Field | Type | Description |
|---|---|---|
| `program_id` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `program` | [`niryo_robot_programs_manager_v2/Program`](#niryo_robot_programs_manager_v2program) |  |

### niryo_robot_programs_manager_v2/GetProgramAutorunInfos

Service · source `niryo_robot_programs_manager_v2/srv/GetProgramAutorunInfos.srv`  
Used by: [`getProgramAutorunSettings`](programs_manager_v2.md#getprogramautorunsettings)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `program_id` | `string` |  |
| `mode` | `int8` |  |

Constants: `DISABLE` = `0` (int8), `ONE_SHOT` = `1` (int8), `LOOP` = `2` (int8)

### niryo_robot_programs_manager_v2/GetProgramList

Service · source `niryo_robot_programs_manager_v2/srv/GetProgramList.srv`  
Used by: [`listPrograms`](programs_manager_v2.md#listprograms)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `programs` | [`niryo_robot_programs_manager_v2/Program[]`](#niryo_robot_programs_manager_v2program) |  |

### niryo_robot_programs_manager_v2/Program

Message · source `niryo_robot_programs_manager_v2/msg/Program.msg`  
Used by: [`niryo_robot_programs_manager_v2/GetProgram`](#niryo_robot_programs_manager_v2getprogram), [`niryo_robot_programs_manager_v2/GetProgramList`](#niryo_robot_programs_manager_v2getprogramlist), [`niryo_robot_programs_manager_v2/ProgramList`](#niryo_robot_programs_manager_v2programlist)

| Field | Type | Description |
|---|---|---|
| `program_id` | `string` |  |
| `name` | `string` |  |
| `description` | `string` |  |
| `has_blockly` | `bool` |  |
| `saved_at` | `string` |  |
| `python_code` | `string` |  |
| `blockly_code` | `string` |  |

### niryo_robot_programs_manager_v2/ProgramList

Message · source `niryo_robot_programs_manager_v2/msg/ProgramList.msg`  
Used by: [`programList`](programs_manager_v2.md#programlist)

| Field | Type | Description |
|---|---|---|
| `programs` | [`niryo_robot_programs_manager_v2/Program[]`](#niryo_robot_programs_manager_v2program) |  |

### niryo_robot_programs_manager_v2/SetProgramAutorun

Service · source `niryo_robot_programs_manager_v2/srv/SetProgramAutorun.srv`  
Used by: [`setProgramAutorun`](programs_manager_v2.md#setprogramautorun)

**Request**

| Field | Type | Description |
|---|---|---|
| `program_id` | `string` |  |
| `mode` | `int8` |  |

Constants: `DISABLE` = `0` (int8), `ONE_SHOT` = `1` (int8), `LOOP` = `2` (int8)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int16` |  |
| `message` | `string` |  |

### niryo_robot_programs_manager_v2/UpdateProgram

Service · source `niryo_robot_programs_manager_v2/srv/UpdateProgram.srv`  
Used by: [`updateProgram`](programs_manager_v2.md#updateprogram)

**Request**

| Field | Type | Description |
|---|---|---|
| `program_id` | `string` |  |
| `name` | `string` |  |
| `description` | `string` |  |
| `python_code` | `string` |  |
| `blockly_code` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int16` |  |
| `message` | `string` |  |

### niryo_robot_reports/CheckConnection

Service · source `niryo_robot_reports/srv/CheckConnection.srv`  
Used by: [`checkCloudConnection`](reports.md#checkcloudconnection)

**Request**

| Field | Type | Description |
|---|---|---|
| `service` | [`niryo_robot_reports/Service`](#niryo_robot_reportsservice) |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `result` | `bool` |  |

### niryo_robot_reports/RunAutoDiagnosis

Service · source `niryo_robot_reports/srv/RunAutoDiagnosis.srv`  
Used by: [`runAutoDiagnosis`](reports.md#runautodiagnosis)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_reports/Service

Message · source `niryo_robot_reports/msg/Service.msg`  
Used by: [`niryo_robot_reports/CheckConnection`](#niryo_robot_reportscheckconnection)

| Field | Type | Description |
|---|---|---|
| `to_test` | `int8` |  |

Constants: `DAILY_REPORTS` = `0` (int8), `TEST_REPORTS` = `1` (int8), `ALERT_REPORTS` = `2` (int8), `AUTO_DIAGNOSIS_REPORTS` = `3` (int8)

### niryo_robot_rpi/AnalogIO

Message · source `niryo_robot_rpi/msg/AnalogIO.msg`  
Used by: [`niryo_robot_rpi/AnalogIOState`](#niryo_robot_rpianalogiostate)

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `value` | `float64` |  |

### niryo_robot_rpi/AnalogIOState

Message · source `niryo_robot_rpi/msg/AnalogIOState.msg`  
Used by: [`analogIoStatus`](rpi.md#analogiostatus)

| Field | Type | Description |
|---|---|---|
| `analog_inputs` | [`niryo_robot_rpi/AnalogIO[]`](#niryo_robot_rpianalogio) |  |
| `analog_outputs` | [`niryo_robot_rpi/AnalogIO[]`](#niryo_robot_rpianalogio) |  |

### niryo_robot_rpi/DigitalIO

Message · source `niryo_robot_rpi/msg/DigitalIO.msg`  
Used by: [`niryo_robot_rpi/DigitalIOState`](#niryo_robot_rpidigitaliostate)

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `value` | `bool` |  |

### niryo_robot_rpi/DigitalIOState

Message · source `niryo_robot_rpi/msg/DigitalIOState.msg`  
Used by: [`digitalIoStatus`](rpi.md#digitaliostatus)

| Field | Type | Description |
|---|---|---|
| `digital_inputs` | [`niryo_robot_rpi/DigitalIO[]`](#niryo_robot_rpidigitalio) |  |
| `digital_outputs` | [`niryo_robot_rpi/DigitalIO[]`](#niryo_robot_rpidigitalio) |  |

### niryo_robot_rpi/GetAnalogIO

Service · source `niryo_robot_rpi/srv/GetAnalogIO.srv`  
Used by: [`getAnalogIo`](rpi.md#getanalogio)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `value` | `float64` |  |

### niryo_robot_rpi/GetDigitalIO

Service · source `niryo_robot_rpi/srv/GetDigitalIO.srv`  
Used by: [`getDigitalIo`](rpi.md#getdigitalio)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `value` | `bool` |  |

### niryo_robot_rpi/HotspotButtonStatus

Message · source `niryo_robot_rpi/msg/HotspotButtonStatus.msg`  
Used by: [`hotspotButtonStatus`](rpi.md#hotspotbuttonstatus)

| Field | Type | Description |
|---|---|---|
| `mode` | `int8` |  |
| `state` | `int8` |  |

Constants: `SHORT_PRESS` = `1` (int8), `LONG_PRESS` = `2` (int8), `VERY_LONG_PRESS` = `3` (int8), `IGNORE_PRESS` = `4` (int8), `PRESSED` = `0` (int8), `RELEASED` = `1` (int8)

### niryo_robot_rpi/I2CComponent

Message · source `niryo_robot_rpi/msg/I2CComponent.msg`  
Used by: [`niryo_robot_rpi/ScanI2CBus`](#niryo_robot_rpiscani2cbus)

| Field | Type | Description |
|---|---|---|
| `bus` | `uint32` |  |
| `address` | `uint32` |  |
| `info` | `string` |  |

### niryo_robot_rpi/LedBlinker

Service · source `niryo_robot_rpi/srv/LedBlinker.srv`  
Used by: [`blinkBaseLed`](rpi.md#blinkbaseled)

**Request**

| Field | Type | Description |
|---|---|---|
| `activate` | `bool` |  |
| `frequency` | `uint8` | between 1hz and 100Hz |
| `color` | `uint8` |  |
| `blinker_duration` | `float32` | 0 for infinite |

Constants: `LED_OFF` = `0` (uint8), `LED_BLUE` = `1` (uint8), `LED_GREEN` = `2` (uint8), `LED_BLUE_GREEN` = `3` (uint8), `LED_RED` = `4` (uint8), `LED_PURPLE` = `5` (uint8), `LED_RED_GREEN` = `6` (uint8), `LED_WHITE` = `7` (uint8)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_rpi/LogStatus

Message · source `niryo_robot_rpi/msg/LogStatus.msg`  
Used by: [`rosLogStatus`](rpi.md#roslogstatus)

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) |  |
| `log_size` | `int32` |  |
| `available_disk_size` | `int32` |  |
| `purge_log_on_startup` | `bool` |  |

### niryo_robot_rpi/ScanI2CBus

Service · source `niryo_robot_rpi/srv/ScanI2CBus.srv`  
Used by: [`scanI2cBus`](rpi.md#scani2cbus)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `is_ok` | `bool` |  |
| `missing` | [`niryo_robot_rpi/I2CComponent[]`](#niryo_robot_rpii2ccomponent) |  |
| `detected` | [`niryo_robot_rpi/I2CComponent[]`](#niryo_robot_rpii2ccomponent) |  |

### niryo_robot_rpi/SetAnalogIO

Service · source `niryo_robot_rpi/srv/SetAnalogIO.srv`  
Used by: [`setAnalogIo`](rpi.md#setanalogio)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `value` | `float64` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_rpi/SetDigitalIO

Service · source `niryo_robot_rpi/srv/SetDigitalIO.srv`  
Used by: [`setDigitalIo`](rpi.md#setdigitalio)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `value` | `bool` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_rpi/SetIOMode

Service · source `niryo_robot_rpi/srv/SetIOMode.srv`  
Used by: [`setDigitalIoMode`](rpi.md#setdigitaliomode)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `mode` | `int8` |  |

Constants: `OUTPUT` = `0` (int8), `INPUT` = `1` (int8)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_rpi/StorageStatus

Message · source `niryo_robot_rpi/msg/StorageStatus.msg`  
Used by: [`storageStatus`](rpi.md#storagestatus)

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) |  |
| `log_size` | `int32` |  |
| `available_disk_size` | `int32` |  |
| `total_disk_size` | `int32` |  |
| `purge_log_on_startup` | `bool` |  |

### niryo_robot_sound/ManageSound

Service · source `niryo_robot_sound/srv/ManageSound.srv`  
Used by: [`manageSounds`](sound.md#managesounds)

**Request**

| Field | Type | Description |
|---|---|---|
| `sound_name` | `string` |  |
| `action` | `int8` |  |
| `sound_data` | `string` |  |

Constants: `ADD` = `1` (int8), `DELETE` = `2` (int8)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_sound/PlaySound

Service · source `niryo_robot_sound/srv/PlaySound.srv`  
Used by: [`playSound`](sound.md#playsound), [`overlaySound`](sound.md#overlaysound)

**Request**

| Field | Type | Description |
|---|---|---|
| `sound_name` | `string` |  |
| `start_time_sec` | `float64` |  |
| `end_time_sec` | `float64` | if 0 or if end_time_sec>sound_duration the entire sound will be played |
| `wait_end` | `bool` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_sound/SoundList

Message · source `niryo_robot_sound/msg/SoundList.msg`  
Used by: [`soundList`](sound.md#soundlist)

| Field | Type | Description |
|---|---|---|
| `sounds` | [`niryo_robot_sound/SoundObject[]`](#niryo_robot_soundsoundobject) |  |

### niryo_robot_sound/SoundObject

Message · source `niryo_robot_sound/msg/SoundObject.msg`  
Used by: [`niryo_robot_sound/SoundList`](#niryo_robot_soundsoundlist)

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `duration` | `float64` |  |

### niryo_robot_sound/TextToSpeech

Service · source `niryo_robot_sound/srv/TextToSpeech.srv`  
Used by: [`sayText`](sound.md#saytext)

**Request**

| Field | Type | Description |
|---|---|---|
| `text` | `string` | < 100 char |
| `language` | `int8` |  |

Constants: `ENGLISH` = `0` (int8), `FRENCH` = `1` (int8), `SPANISH` = `3` (int8), `MANDARIN` = `4` (int8), `PORTUGUESE` = `5` (int8)

**Response**

| Field | Type | Description |
|---|---|---|
| `success` | `bool` |  |
| `message` | `string` |  |

### niryo_robot_status/RobotStatus

Message · source `niryo_robot_status/msg/RobotStatus.msg`  
Used by: [`robotStatus`](status.md#robotstatus)

| Field | Type | Description |
|---|---|---|
| `robot_status` | `int8` |  |
| `robot_status_str` | `string` |  |
| `robot_message` | `string` |  |
| `logs_status` | `int8` |  |
| `logs_status_str` | `string` |  |
| `logs_message` | `string` |  |
| `out_of_bounds` | `bool` |  |
| `rpi_overheating` | `bool` |  |

Constants: `UPDATE` = `-7` (int8), `REBOOT` = `-6` (int8), `SHUTDOWN` = `-5` (int8), `FATAL_ERROR` = `-4` (int8): Node crash, `MOTOR_ERROR` = `-3` (int8): Electrical/overload or disconnected motor error, `COLLISION` = `-2` (int8), `USER_PROGRAM_ERROR` = `-1` (int8), `UNKNOWN` = `0` (int8), `BOOTING` = `1` (int8): Robot is booting, `REBOOT_MOTOR` = `2` (int8), `CALIBRATION_NEEDED` = `3` (int8), `CALIBRATION_IN_PROGRESS` = `4` (int8), `LEARNING_MODE` = `5` (int8), `STANDBY` = `6` (int8): Torque ON, `MOVING` = `7` (int8): Moving with NiryoStudio interface or ros topics without user program, `RUNNING_AUTONOMOUS` = `8` (int8): User program is running, `RUNNING_DEBUG` = `9` (int8): Debug program is running, `PAUSE` = `10` (int8): User program paused, `LEARNING_MODE_AUTONOMOUS` = `11` (int8): User program is running + Learning mode activated, `LEARNING_TRAJECTORY` = `12` (int8), `ESTOP` = `13` (int8), `FATAL` = `-3` (int8), `ERROR` = `-2` (int8), `WARN` = `-1` (int8), `NONE` = `0` (int8)

### niryo_robot_system_api_client/GetSettings

Service · source `niryo_robot_system_api_client/srv/GetSettings.srv`  
Used by: [`getSetting`](system_api_client.md#getsetting), [`getDatabaseSetting`](system_api_client.md#getdatabasesetting)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `value` | `string` |  |
| `type` | `string` |  |

### niryo_robot_system_api_client/SetSettings

Service · source `niryo_robot_system_api_client/srv/SetSettings.srv`  
Used by: [`setSetting`](system_api_client.md#setsetting), [`setDatabaseSetting`](system_api_client.md#setdatabasesetting)

**Request**

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `value` | `string` |  |
| `type` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_system_api_client/Setting

Message · source `niryo_robot_system_api_client/msg/Setting.msg`  
Used by: [`settingUpdatedEvent`](system_software.md#settingupdatedevent)

| Field | Type | Description |
|---|---|---|
| `name` | `string` |  |
| `value` | `string` |  |
| `type` | `string` |  |

### niryo_robot_tools_commander/SetTCP

Service · source `niryo_robot_tools_commander/srv/SetTCP.srv`  
Used by: [`setTcp`](tools_commander.md#settcp)

**Request**

| Field | Type | Description |
|---|---|---|
| `position` | [`geometry_msgs/Point`](#geometry_msgspoint) |  |
| `rpy` | [`niryo_robot_msgs/RPY`](#niryo_robot_msgsrpy) |  |
| `orientation` | [`geometry_msgs/Quaternion`](#geometry_msgsquaternion) |  |
| `tcp_version` | `int32` |  |

Constants: `LEGACY` = `1` (int32), `DH_CONVENTION` = `2` (int32)

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_tools_commander/TCP

Message · source `niryo_robot_tools_commander/msg/TCP.msg`  
Used by: [`tcpSettingsStatus`](tools_commander.md#tcpsettingsstatus)

| Field | Type | Description |
|---|---|---|
| `enabled` | `bool` |  |
| `position` | [`geometry_msgs/Point`](#geometry_msgspoint) |  |
| `rpy` | [`niryo_robot_msgs/RPY`](#niryo_robot_msgsrpy) |  |
| `orientation` | [`geometry_msgs/Quaternion`](#geometry_msgsquaternion) |  |

### niryo_robot_tools_commander/ToolAction

Action · source `niryo_robot_tools_commander/action/Tool.action`  
Used by: [`controlTool`](tools_commander.md#controltool)

**Goal**

| Field | Type | Description |
|---|---|---|
| `cmd` | [`niryo_robot_tools_commander/ToolCommand`](#niryo_robot_tools_commandertoolcommand) |  |

**Result**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

**Feedback**

| Field | Type | Description |
|---|---|---|
| `progression` | `int32` |  |

### niryo_robot_tools_commander/ToolCommand

Message · source `niryo_robot_tools_commander/msg/ToolCommand.msg`  
Used by: [`niryo_robot_tools_commander/ToolAction`](#niryo_robot_tools_commandertoolaction)

| Field | Type | Description |
|---|---|---|
| `cmd_type` | `uint8` |  |
| `tool_id` | `int8` |  |
| `speed` | `uint16` |  |
| `max_torque_percentage` | `uint8` |  |
| `hold_torque_percentage` | `uint8` |  |
| `activate` | `bool` |  |
| `gpio` | `string` |  |

Constants: `OPEN_GRIPPER` = `1` (int8), `CLOSE_GRIPPER` = `2` (int8), `PULL_AIR_VACUUM_PUMP` = `10` (int8), `PUSH_AIR_VACUUM_PUMP` = `11` (int8), `SETUP_DIGITAL_IO` = `20` (int8), `ACTIVATE_DIGITAL_IO` = `21` (int8), `DEACTIVATE_DIGITAL_IO` = `22` (int8)

### niryo_robot_user_interface/ConnectionState

Message · source `niryo_robot_user_interface/msg/ConnectionState.msg`  
Used by: [`niryoStudioConnectionCommand`](led_ring.md#niryostudioconnectioncommand)

| Field | Type | Description |
|---|---|---|
| `uuid` | `string` |  |
| `state` | `string` |  |

Constants: `connection` = `"CONNECTION"` (string), `ok` = `"OK"` (string), `close` = `"CLOSE"` (string)

### niryo_robot_vision/ActivateDebugTopics

Service · source `niryo_robot_vision/srv/ActivateDebugTopics.srv`  
Used by: [`enableVisionDebugTopics`](vision.md#enablevisiondebugtopics)

**Request**

| Field | Type | Description |
|---|---|---|
| `topics` | [`niryo_robot_vision/ActiveDebugTopics`](#niryo_robot_visionactivedebugtopics) |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### niryo_robot_vision/ActiveDebugTopics

Message · source `niryo_robot_vision/msg/ActiveDebugTopics.msg`  
Used by: [`visionDebugActiveTopicsStatus`](vision.md#visiondebugactivetopicsstatus), [`niryo_robot_vision/ActivateDebugTopics`](#niryo_robot_visionactivatedebugtopics)

| Field | Type | Description |
|---|---|---|
| `red_channel` | `bool` |  |
| `green_channel` | `bool` |  |
| `blue_channel` | `bool` |  |
| `any_channel` | `bool` |  |
| `markers` | `bool` |  |

### niryo_robot_vision/DebugColorDetection

Service · source `niryo_robot_vision/srv/DebugColorDetection.srv`  
Used by: [`getVisionDebugColorImage`](vision.md#getvisiondebugcolorimage)

**Request**

| Field | Type | Description |
|---|---|---|
| `color` | `string` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `img` | [`sensor_msgs/CompressedImage`](#sensor_msgscompressedimage) |  |

### niryo_robot_vision/DebugMarkers

Service · source `niryo_robot_vision/srv/DebugMarkers.srv`  
Used by: [`getVisionDebugMarkersImage`](vision.md#getvisiondebugmarkersimage)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |
| `markers_detected` | `bool` |  |
| `img` | [`sensor_msgs/CompressedImage`](#sensor_msgscompressedimage) |  |

### niryo_robot_vision/ImageParameters

Message · source `niryo_robot_vision/msg/ImageParameters.msg`  
Used by: [`videoStreamParametersStatus`](vision.md#videostreamparametersstatus)

| Field | Type | Description |
|---|---|---|
| `brightness_factor` | `float64` |  |
| `contrast_factor` | `float64` |  |
| `saturation_factor` | `float64` |  |

### niryo_robot_vision/ObjDetection

Service · source `niryo_robot_vision/srv/ObjDetection.srv`  
Used by: [`detectObject`](vision.md#detectobject)

**Request**

| Field | Type | Description |
|---|---|---|
| `obj_type` | `string` |  |
| `obj_color` | `string` |  |
| `workspace_ratio` | `float32` |  |
| `ret_image` | `bool` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `obj_pose` | [`niryo_robot_msgs/ObjectPose`](#niryo_robot_msgsobjectpose) |  |
| `obj_type` | `string` |  |
| `obj_color` | `string` |  |
| `img` | [`sensor_msgs/CompressedImage`](#sensor_msgscompressedimage) |  |

### niryo_robot_vision/SetImageParameter

Service · source `niryo_robot_vision/srv/SetImageParameter.srv`  
Used by: [`setVideoBrightness`](vision.md#setvideobrightness), [`setVideoContrast`](vision.md#setvideocontrast), [`setVideoSaturation`](vision.md#setvideosaturation)

**Request**

| Field | Type | Description |
|---|---|---|
| `factor` | `float64` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### rosgraph_msgs/Log

Message · external  
Used by: [`aggregatedLogsStream`](common_interfaces.md#aggregatedlogsstream)

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) |  |
| `level` | `byte` |  |
| `name` | `string` | name of the node |
| `msg` | `string` | message |
| `file` | `string` | file the message came from |
| `function` | `string` | function the message came from |
| `line` | `uint32` | line the message came from |
| `topics` | `string[]` | topic names that the node publishes |

Constants: `DEBUG` = `1` (byte): debug level, `INFO` = `2` (byte): general level, `WARN` = `4` (byte): warning level, `ERROR` = `8` (byte): error level, `FATAL` = `16` (byte): fatal/critical level

### sensor_msgs/CameraInfo

Message · external  
Used by: [`cameraIntrinsicsStatus`](vision.md#cameraintrinsicsstatus)

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) | Header timestamp should be acquisition time of image |
| `height` | `uint32` |  |
| `width` | `uint32` |  |
| `distortion_model` | `string` |  |
| `D` | `float64[]` |  |
| `K` | `float64[9]` | 3x3 row-major matrix |
| `R` | `float64[9]` | 3x3 row-major matrix |
| `P` | `float64[12]` | 3x4 row-major matrix |
| `binning_x` | `uint32` |  |
| `binning_y` | `uint32` |  |
| `roi` | [`sensor_msgs/RegionOfInterest`](#sensor_msgsregionofinterest) |  |

### sensor_msgs/CompressedImage

Message · external  
Used by: [`cameraVideoStream`](vision.md#cameravideostream), [`visionDebugColorChannelStream`](vision.md#visiondebugcolorchannelstream), [`visionDebugMarkersStream`](vision.md#visiondebugmarkersstream), [`clientVideoStream`](vision.md#clientvideostream), [`gazeboCameraStream`](vision.md#gazebocamerastream), [`niryo_robot_vision/DebugColorDetection`](#niryo_robot_visiondebugcolordetection), [`niryo_robot_vision/DebugMarkers`](#niryo_robot_visiondebugmarkers), [`niryo_robot_vision/ObjDetection`](#niryo_robot_visionobjdetection)

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) | Header timestamp should be acquisition time of image |
| `format` | `string` | Specifies the format of the data |
| `data` | `uint8[]` | Compressed image buffer |

### sensor_msgs/JointState

Message · external  
Used by: [`jointStatesStream`](ros_control.md#jointstatesstream)

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) |  |
| `name` | `string[]` |  |
| `position` | `float64[]` |  |
| `velocity` | `float64[]` |  |
| `effort` | `float64[]` |  |

### sensor_msgs/RegionOfInterest

Message · external  
Used by: [`sensor_msgs/CameraInfo`](#sensor_msgscamerainfo)

| Field | Type | Description |
|---|---|---|
| `x_offset` | `uint32` | Leftmost pixel of the ROI |
| `y_offset` | `uint32` | Topmost pixel of the ROI |
| `height` | `uint32` | Height of ROI |
| `width` | `uint32` | Width of ROI |
| `do_rectify` | `bool` |  |

### std_msgs/Bool

Message · external  
Used by: [`armCommandActiveStatus`](arm_commander.md#armcommandactivestatus), [`jogEnabledStatus`](arm_commander.md#jogenabledstatus), [`trajectoryRecordingStatus`](arm_commander.md#trajectoryrecordingstatus), [`collisionDetectedEvent`](arm_commander.md#collisiondetectedevent), [`hardwareCollisionStatus`](arm_commander.md#hardwarecollisionstatus), [`learningModeStatus`](joints_interface.md#learningmodestatus), [`emergencyStopStatus`](rpi.md#emergencystopstatus), [`userButtonPressedStatus`](rpi.md#userbuttonpressedstatus), [`motorDebugActiveStatus`](status.md#motordebugactivestatus), [`endEffectorCollisionStatus`](ttl_driver.md#endeffectorcollisionstatus), [`pyniryoClientConnectedStatus`](user_interface.md#pyniryoclientconnectedstatus), [`videoStreamActiveStatus`](vision.md#videostreamactivestatus)

| Field | Type | Description |
|---|---|---|
| `data` | `bool` |  |

### std_msgs/ColorRGBA

Message · external  
Used by: [`niryo_robot_led_ring/GetLedColors`](#niryo_robot_led_ringgetledcolors), [`niryo_robot_led_ring/LedRingStatus`](#niryo_robot_led_ringledringstatus), [`niryo_robot_led_ring/LedUser`](#niryo_robot_led_ringleduser), [`niryo_robot_led_ring/SetLedColor`](#niryo_robot_led_ringsetledcolor), [`visualization_msgs/Marker`](#visualization_msgsmarker)

| Field | Type | Description |
|---|---|---|
| `r` | `float32` |  |
| `g` | `float32` |  |
| `b` | `float32` |  |
| `a` | `float32` |  |

### std_msgs/Empty

Message · external  
Used by: [`niryoStudioHeartbeatCommand`](program_player.md#niryostudioheartbeatcommand), [`dailyReportCommand`](reports.md#dailyreportcommand), [`stackHeartbeatEvent`](status.md#stackheartbeatevent)

No field.

### std_msgs/Header

Message · external  
Used by: [`control_msgs/FollowJointTrajectoryAction`](#control_msgsfollowjointtrajectoryaction), [`control_msgs/JointTrajectoryControllerState`](#control_msgsjointtrajectorycontrollerstate), [`geometry_msgs/PoseStamped`](#geometry_msgsposestamped), [`geometry_msgs/TransformStamped`](#geometry_msgstransformstamped), [`niryo_robot_msgs/HardwareStatus`](#niryo_robot_msgshardwarestatus), [`niryo_robot_rpi/LogStatus`](#niryo_robot_rpilogstatus), [`niryo_robot_rpi/StorageStatus`](#niryo_robot_rpistoragestatus), [`rosgraph_msgs/Log`](#rosgraph_msgslog), [`sensor_msgs/CameraInfo`](#sensor_msgscamerainfo), [`sensor_msgs/CompressedImage`](#sensor_msgscompressedimage), [`sensor_msgs/JointState`](#sensor_msgsjointstate), [`trajectory_msgs/JointTrajectory`](#trajectory_msgsjointtrajectory), [`visualization_msgs/Marker`](#visualization_msgsmarker)

| Field | Type | Description |
|---|---|---|
| `seq` | `uint32` |  |
| `stamp` | `time` |  |
| `frame_id` | `string` |  |

### std_msgs/Int32

Message · external  
Used by: [`armMaxVelocityStatus`](arm_commander.md#armmaxvelocitystatus), [`armMaxAccelerationStatus`](arm_commander.md#armmaxaccelerationstatus), [`trajectoryRecordedEvent`](arm_commander.md#trajectoryrecordedevent), [`savePositionRequestedEvent`](rpi.md#savepositionrequestedevent), [`equippedToolIdStatus`](tools_commander.md#equippedtoolidstatus), [`blocklyBreakPointEvent`](user_interface.md#blocklybreakpointevent)

| Field | Type | Description |
|---|---|---|
| `data` | `int32` |  |

### std_msgs/Int8

Message · external  
Used by: [`baseLedColorStatus`](rpi.md#baseledcolorstatus)

| Field | Type | Description |
|---|---|---|
| `data` | `int8` |  |

### std_msgs/String

Message · external  
Used by: [`jogErrorEvent`](arm_commander.md#jogerrorevent), [`moveitTrajectoryExecutionCommand`](arm_commander.md#moveittrajectoryexecutioncommand), [`testReportCommand`](reports.md#testreportcommand), [`playingSoundStatus`](sound.md#playingsoundstatus), [`blocklyHighlightedBlockEvent`](user_interface.md#blocklyhighlightedblockevent)

| Field | Type | Description |
|---|---|---|
| `data` | `string` |  |

### std_msgs/UInt8

Message · external  
Used by: [`soundVolumeStatus`](sound.md#soundvolumestatus)

| Field | Type | Description |
|---|---|---|
| `data` | `uint8` |  |

### tf2_msgs/TFMessage

Message · external  
Used by: [`tfTransformsStream`](poses_handlers.md#tftransformsstream), [`tfStaticTransformsStream`](tools_commander.md#tfstatictransformsstream)

| Field | Type | Description |
|---|---|---|
| `transforms` | [`geometry_msgs/TransformStamped[]`](#geometry_msgstransformstamped) |  |

### tools_interface/PingDxlTool

Service · source `niryo_robot_hardware_stack/tools_interface/srv/PingDxlTool.srv`  
Used by: [`detectToolMotor`](tools_interface.md#detecttoolmotor)

**Request**

No field.

**Response**

| Field | Type | Description |
|---|---|---|
| `state` | `int8` |  |
| `tool` | [`tools_interface/Tool`](#tools_interfacetool) |  |

### tools_interface/Tool

Message · source `niryo_robot_hardware_stack/tools_interface/msg/Tool.msg`  
Used by: [`toolMotorStatus`](tools_interface.md#toolmotorstatus), [`tools_interface/PingDxlTool`](#tools_interfacepingdxltool)

| Field | Type | Description |
|---|---|---|
| `id` | `int8` |  |
| `motor_type` | `int8` |  |
| `position` | `int16` |  |
| `state` | `int8` |  |

Constants: `NO_MOTOR` = `0` (int8), `STEPPER` = `1` (int8), `XL430` = `2` (int8), `XL320` = `3` (int8), `XL330` = `4` (int8), `XC430` = `5` (int8), `XM430` = `6` (int8), `FAKE_DXL_MOTOR` = `20` (int8), `TOOL_STATE_PING_OK` = `1` (int8), `TOOL_STATE_PING_ERROR` = `2` (int8), `TOOL_STATE_WRONG_ID` = `3` (int8), `TOOL_STATE_TIMEOUT` = `4` (int8), `GRIPPER_STATE_OK` = `18` (int8), `VACUUM_PUMP_STATE_PULLED` = `32` (int8), `VACUUM_PUMP_STATE_PUSHED` = `33` (int8)

### tools_interface/ToolCommand

Service · source `niryo_robot_hardware_stack/tools_interface/srv/ToolCommand.srv`  
Used by: [`controlGripperMotor`](tools_interface.md#controlgrippermotor), [`openGripperMotor`](tools_interface.md#opengrippermotor), [`closeGripperMotor`](tools_interface.md#closegrippermotor), [`pullVacuumPumpMotor`](tools_interface.md#pullvacuumpumpmotor), [`pushVacuumPumpMotor`](tools_interface.md#pushvacuumpumpmotor)

**Request**

| Field | Type | Description |
|---|---|---|
| `id` | `uint8` |  |
| `position` | `uint16` |  |
| `speed` | `uint16` |  |
| `hold_torque` | `int16` |  |
| `max_torque` | `int16` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `state` | `uint8` |  |

### trajectory_msgs/JointTrajectory

Message · external  
Used by: [`trajectoryControllerCommand`](arm_commander.md#trajectorycontrollercommand), [`control_msgs/FollowJointTrajectoryAction`](#control_msgsfollowjointtrajectoryaction), [`niryo_robot_arm_commander/ArmMoveCommand`](#niryo_robot_arm_commanderarmmovecommand), [`niryo_robot_arm_commander/ComputeTrajectory`](#niryo_robot_arm_commandercomputetrajectory), [`niryo_robot_arm_commander/GetTrajectory`](#niryo_robot_arm_commandergettrajectory), [`niryo_robot_arm_commander/ManageTrajectory`](#niryo_robot_arm_commandermanagetrajectory)

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) |  |
| `joint_names` | `string[]` |  |
| `points` | [`trajectory_msgs/JointTrajectoryPoint[]`](#trajectory_msgsjointtrajectorypoint) |  |

### trajectory_msgs/JointTrajectoryPoint

Message · external  
Used by: [`control_msgs/FollowJointTrajectoryAction`](#control_msgsfollowjointtrajectoryaction), [`control_msgs/JointTrajectoryControllerState`](#control_msgsjointtrajectorycontrollerstate), [`trajectory_msgs/JointTrajectory`](#trajectory_msgsjointtrajectory)

| Field | Type | Description |
|---|---|---|
| `positions` | `float64[]` |  |
| `velocities` | `float64[]` |  |
| `accelerations` | `float64[]` |  |
| `effort` | `float64[]` |  |
| `time_from_start` | `duration` |  |

### ttl_driver/CalibrationStatus

Message · source `niryo_robot_hardware_stack/ttl_driver/msg/CalibrationStatus.msg`  
Used by: [`ttlStepperCalibrationStatus`](ttl_driver.md#ttlsteppercalibrationstatus)

| Field | Type | Description |
|---|---|---|
| `ids` | `uint16[]` |  |
| `status` | `uint16[]` |  |

Constants: `CALIBRATING` = `2` (uint16), `CALIBRATED` = `4` (uint16), `CALIBRATION_ERROR` = `8` (uint16), `UNKNOWN` = `0` (uint16)

### ttl_driver/ReadCustomValue

Service · source `niryo_robot_hardware_stack/ttl_driver/srv/ReadCustomValue.srv`  
Used by: [`readTtlRegister`](ttl_driver.md#readttlregister)

**Request**

| Field | Type | Description |
|---|---|---|
| `id` | `uint8` |  |
| `reg_address` | `int32` |  |
| `byte_number` | `int32` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `value` | `int32` |  |
| `status` | `int32` |  |
| `message` | `string` |  |

### ttl_driver/ReadPIDValue

Service · source `niryo_robot_hardware_stack/ttl_driver/srv/ReadPIDValue.srv`  
Used by: [`readDynamixelPid`](ttl_driver.md#readdynamixelpid)

**Request**

| Field | Type | Description |
|---|---|---|
| `id` | `uint8` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `pos_p_gain` | `uint16` |  |
| `pos_i_gain` | `uint16` |  |
| `pos_d_gain` | `uint16` |  |
| `vel_p_gain` | `uint16` |  |
| `vel_i_gain` | `uint16` |  |
| `ff1_gain` | `uint16` |  |
| `ff2_gain` | `uint16` |  |
| `status` | `int32` |  |
| `message` | `string` |  |

### ttl_driver/ReadVelocityProfile

Service · source `niryo_robot_hardware_stack/ttl_driver/srv/ReadVelocityProfile.srv`  
Used by: [`readStepperVelocityProfile`](ttl_driver.md#readsteppervelocityprofile)

**Request**

| Field | Type | Description |
|---|---|---|
| `id` | `uint8` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `v_start` | `float64` |  |
| `a_1` | `float64` |  |
| `v_1` | `float64` |  |
| `a_max` | `float64` |  |
| `v_max` | `float64` |  |
| `d_max` | `float64` |  |
| `d_1` | `float64` |  |
| `v_stop` | `float64` |  |
| `status` | `int32` |  |
| `message` | `string` |  |

### ttl_driver/WriteCustomValue

Service · source `niryo_robot_hardware_stack/ttl_driver/srv/WriteCustomValue.srv`  
Used by: [`writeTtlRegister`](ttl_driver.md#writettlregister)

**Request**

| Field | Type | Description |
|---|---|---|
| `id` | `uint8` |  |
| `value` | `int32` |  |
| `reg_address` | `int32` |  |
| `byte_number` | `int32` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### ttl_driver/WritePIDValue

Service · source `niryo_robot_hardware_stack/ttl_driver/srv/WritePIDValue.srv`  
Used by: [`writeDynamixelPid`](ttl_driver.md#writedynamixelpid)

**Request**

| Field | Type | Description |
|---|---|---|
| `id` | `uint8` |  |
| `pos_p_gain` | `uint16` |  |
| `pos_i_gain` | `uint16` |  |
| `pos_d_gain` | `uint16` |  |
| `vel_p_gain` | `uint16` |  |
| `vel_i_gain` | `uint16` |  |
| `ff1_gain` | `uint16` |  |
| `ff2_gain` | `uint16` |  |
| `vel_profile` | `uint32` |  |
| `acc_profile` | `uint32` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### ttl_driver/WriteVelocityProfile

Service · source `niryo_robot_hardware_stack/ttl_driver/srv/WriteVelocityProfile.srv`  
Used by: [`writeStepperVelocityProfile`](ttl_driver.md#writesteppervelocityprofile)

**Request**

| Field | Type | Description |
|---|---|---|
| `id` | `uint8` |  |
| `v_start` | `float64` |  |
| `a_1` | `float64` |  |
| `v_1` | `float64` |  |
| `a_max` | `float64` |  |
| `v_max` | `float64` |  |
| `d_max` | `float64` |  |
| `d_1` | `float64` |  |
| `v_stop` | `float64` |  |

**Response**

| Field | Type | Description |
|---|---|---|
| `status` | `int32` |  |
| `message` | `string` |  |

### visualization_msgs/Marker

Message · external  
Used by: [`visualization_msgs/MarkerArray`](#visualization_msgsmarkerarray)

| Field | Type | Description |
|---|---|---|
| `header` | [`std_msgs/Header`](#std_msgsheader) | header for time/frame information |
| `ns` | `string` | Namespace to place this object in... used in conjunction with id to create a unique name for the object |
| `id` | `int32` | object ID useful in conjunction with the namespace for manipulating and deleting the object later |
| `type` | `int32` | Type of object |
| `action` | `int32` | 0 add/modify an object, 1 (deprecated), 2 deletes an object, 3 deletes all objects |
| `pose` | [`geometry_msgs/Pose`](#geometry_msgspose) | Pose of the object |
| `scale` | [`geometry_msgs/Vector3`](#geometry_msgsvector3) | Scale of the object 1,1,1 means default (usually 1 meter square) |
| `color` | [`std_msgs/ColorRGBA`](#std_msgscolorrgba) | Color [0.0-1.0] |
| `lifetime` | `duration` | How long the object should last before being automatically deleted.  0 means forever |
| `frame_locked` | `bool` | If this marker should be frame-locked, i.e. retransformed into its frame every timestep |
| `points` | [`geometry_msgs/Point[]`](#geometry_msgspoint) |  |
| `colors` | [`std_msgs/ColorRGBA[]`](#std_msgscolorrgba) |  |
| `text` | `string` |  |
| `mesh_resource` | `string` |  |
| `mesh_use_embedded_materials` | `bool` |  |

Constants: `ARROW` = `0` (uint8), `CUBE` = `1` (uint8), `SPHERE` = `2` (uint8), `CYLINDER` = `3` (uint8), `LINE_STRIP` = `4` (uint8), `LINE_LIST` = `5` (uint8), `CUBE_LIST` = `6` (uint8), `SPHERE_LIST` = `7` (uint8), `POINTS` = `8` (uint8), `TEXT_VIEW_FACING` = `9` (uint8), `MESH_RESOURCE` = `10` (uint8), `TRIANGLE_LIST` = `11` (uint8), `ADD` = `0` (uint8), `MODIFY` = `0` (uint8), `DELETE` = `2` (uint8), `DELETEALL` = `3` (uint8)

### visualization_msgs/MarkerArray

Message · external  
Used by: [`visualizationMarkersStream`](arm_commander.md#visualizationmarkersstream)

| Field | Type | Description |
|---|---|---|
| `markers` | [`visualization_msgs/Marker[]`](#visualization_msgsmarker) |  |
