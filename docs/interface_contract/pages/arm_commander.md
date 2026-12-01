# Arm commander

Node `/niryo_robot_arm_commander` · status **active**

Motion commander of the arm: executes all arm moves, jog, saved trajectories, kinematics, velocity / acceleration scaling, and publishes the TCP pose.

_Generated from `components/arm_commander.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`moveArm`](#movearm) | action | `/niryo_robot_arm_commander/robot_action` | all | ✓ / ✓ |
| [`stopArm`](#stoparm) | service | `/niryo_robot_arm_commander/stop_command` | all | ✓ / ✓ |
| [`armCommandActiveStatus`](#armcommandactivestatus) | topic | `/niryo_robot_arm_commander/is_active` | all | ✓ / ✓ |
| [`isArmCommandActive`](#isarmcommandactive) | service | `/niryo_robot_arm_commander/is_active` | all | ✓ / ✓ |
| [`computeWaypointedTrajectory`](#computewaypointedtrajectory) | service | `/niryo_robot_arm_commander/compute_waypointed_trajectory` | all | ✓ / ✓ |
| [`armMaxVelocityStatus`](#armmaxvelocitystatus) | topic | `/niryo_robot/max_velocity_scaling_factor` | all | ✓ / ✓ |
| [`armMaxAccelerationStatus`](#armmaxaccelerationstatus) | topic | `/niryo_robot/max_acceleration_scaling_factor` | all | ✓ / ✓ |
| [`setArmMaxVelocity`](#setarmmaxvelocity) | service | `/niryo_robot_arm_commander/set_max_velocity_scaling_factor` | all | ✓ / ✓ |
| [`setArmMaxAcceleration`](#setarmmaxacceleration) | service | `/niryo_robot_arm_commander/set_acceleration_factor` | all | ✓ / ✓ |
| [`getJointLimits`](#getjointlimits) | service | `/niryo_robot_arm_commander/get_joints_limit` | all | ✓ / ✓ |
| [`armTcpPoseStatus`](#armtcpposestatus) | topic | `/niryo_robot/robot_state` | all | ✓ / ✓ |
| [`computeForwardKinematics`](#computeforwardkinematics) | service | `/niryo_robot/kinematics/forward` | all | ✓ / ✓ |
| [`computeInverseKinematics`](#computeinversekinematics) | service | `/niryo_robot/kinematics/inverse` | all | ✓ / ✓ |
| [`enableJog`](#enablejog) | service | `/niryo_robot/jog_interface/enable` | all | ✓ / ✓ |
| [`jogEnabledStatus`](#jogenabledstatus) | topic | `/niryo_robot/jog_interface/is_enabled` | all | ✓ / ✓ |
| [`jogArm`](#jogarm) | service | `/niryo_robot/jog_interface/jog_shift_commander` | all | ✓ / ✓ |
| [`jogPoseCommand`](#jogposecommand) | topic | `/niryo_robot_arm_commander/send_jog_command_ik` | all | ✓ / ✓ |
| [`jogJointsCommand`](#jogjointscommand) | topic | `/niryo_robot_arm_commander/send_jog_joints_command` | all | ✓ / ✓ |
| [`jogErrorEvent`](#jogerrorevent) | topic | `/niryo_robot/jog_interface/errors` | all | ✓ / ✓ |
| [`manageSavedTrajectories`](#managesavedtrajectories) | service | `/niryo_robot_arm_commander/manage_trajectory` | all | ✓ / ✓ |
| [`getSavedTrajectory`](#getsavedtrajectory) | service | `/niryo_robot_arm_commander/get_trajectory` | all | ✓ / ✓ |
| [`listSavedTrajectories`](#listsavedtrajectories) | service | `/niryo_robot_arm_commander/get_trajectory_list` | all | ✓ / ✓ |
| [`savedTrajectoryList`](#savedtrajectorylist) | topic | `/niryo_robot_arm_commander/trajectory_list` | all | ✓ / ✓ |
| [`trajectoryRecordingStatus`](#trajectoryrecordingstatus) | topic | `/niryo_robot_arm_commander/learning_trajectory` | ned2, ned3_pro | ✓ / ✓ |
| [`trajectoryRecordedEvent`](#trajectoryrecordedevent) | topic | `/niryo_robot/blockly/save_trajectory` | ned2, ned3_pro | ✓ / ✓ |
| [`collisionDetectedEvent`](#collisiondetectedevent) | topic | `/niryo_robot/collision_detected` | all | ✓ / ✓ |
| [`hardwareCollisionStatus`](#hardwarecollisionstatus) | topic | `/niryo_robot/hardware_interface/collision_detected` | all | ✓ / ✓ |
| [`trajectoryControllerCommand`](#trajectorycontrollercommand) | topic | `/niryo_robot_follow_joint_trajectory_controller/command` | all | ✓ / ✓ |
| [`moveitTrajectoryExecutionCommand`](#moveittrajectoryexecutioncommand) | topic | `/trajectory_execution_event` | all | ✓ / ✓ |
| [`visualizationMarkersStream`](#visualizationmarkersstream) | topic | `/visualization_marker_array` | all | ✓ / ✓ |
| [`armCommanderInitializedParam`](#armcommanderinitializedparam) | parameter | `/niryo_robot_arm_commander/initialized` | all | ✓ / ✓ |

### moveArm

`#arm_commander`

**Action** (server) · `/niryo_robot_arm_commander/robot_action`  
Type: `niryo_robot_arm_commander/RobotMove` · audience: clients, modbus

Main motion interface: plans and executes one arm move command (joints, pose, linear, shift, trajectory, spiral, circle). Positions in m, angles in rad, poses are TCP poses in the world frame.

<details><summary>Details</summary>

The goal is rejected if the motors are disconnected, a calibration is needed or in progress, the jog controller is enabled, another goal is still active, or the learning mode cannot be deactivated (it is deactivated automatically). Result status: COLLISION when the controller preempts or aborts the trajectory, STOPPED on cancel, PAUSE_TIMEOUT after 30 s of pause. No feedback is published.

</details>

Example:

```
rostopic pub -1 /niryo_robot_arm_commander/robot_action/goal niryo_robot_arm_commander/RobotMoveActionGoal "{goal: {cmd: {cmd_type: 0, joints: [0.0, 0.5, -1.25, 0.0, 0.0, 0.0]}}}"
```

<details><summary>Definition (from the interface file)</summary>

```
# goal
niryo_robot_arm_commander/ArmMoveCommand cmd
---
# result
int32 status
string message
---
# feedback
niryo_robot_msgs/RobotState state
```
</details>

<details><summary>Nested type <code>niryo_robot_arm_commander/ArmMoveCommand</code></summary>

```
int32 JOINTS = 0            # uses joints
int32 POSE = 1              # uses position and rpy
int32 POSITION = 2          # uses position
int32 RPY = 3               # uses rpy
int32 POSE_QUAT = 4         # uses position and orientation
int32 LINEAR_POSE = 5       # uses position and rpy
int32 SHIFT_POSE = 6        # uses shift
int32 SHIFT_LINEAR_POSE = 7 # uses shift
int32 EXECUTE_TRAJ = 8      # uses dist_smoothing, list_poses
int32 DRAW_SPIRAL = 9
int32 DRAW_CIRCLE = 10
int32 EXECUTE_FULL_TRAJ = 11
int32 EXECUTE_RAW_TRAJ = 12

int32 cmd_type

int32 LEGACY = 1
int32 DH_CONVENTION = 2
int32 tcp_version

float64[] joints
geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
geometry_msgs/Quaternion orientation
niryo_robot_arm_commander/ShiftPose shift

geometry_msgs/Pose[] list_poses
float32 dist_smoothing

trajectory_msgs/JointTrajectory trajectory

float64[] args
```
</details>

<details><summary>Nested type <code>niryo_robot_msgs/RPY</code></summary>

```
# roll, pitch and yaw

float64 roll
float64 pitch
float64 yaw
```
</details>

<details><summary>Nested type <code>niryo_robot_arm_commander/ShiftPose</code></summary>

```
int32 axis_number
float64 value
```
</details>

<details><summary>Nested type <code>niryo_robot_msgs/RobotState</code></summary>

```
geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
geometry_msgs/Quaternion orientation

geometry_msgs/Twist twist
float64 tcp_speed
```
</details>

### stopArm

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/stop_command`  
Type: `niryo_robot_msgs/Trigger` · audience: clients, modbus, internal

Cancel the trajectory being executed; the current robot_action goal ends STOPPED. Always answers SUCCESS.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
```
</details>

### armCommandActiveStatus

`#arm_commander`

**Topic** (publish, 10 Hz) · `/niryo_robot_arm_commander/is_active`  
latched: no · queue size: 5  
Type: `std_msgs/Bool` · audience: internal, clients

True while a robot_action goal is pending or active.

<details><summary>Definition (from the interface file)</summary>

```
bool data
```
</details>

### isArmCommandActive

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/is_active`  
Type: `niryo_robot_msgs/GetBool` · audience: internal

Same information as the is_active topic, on request.

<details><summary>Definition (from the interface file)</summary>

```
---
bool value
```
</details>

### computeWaypointedTrajectory

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/compute_waypointed_trajectory`  
Type: `niryo_robot_arm_commander/ComputeTrajectory` · audience: clients

Compute, without executing, a smoothed cartesian trajectory through list_poses (TCP poses, world frame); dist_smoothing (m) is the blending distance around each waypoint. Returns a joint trajectory.

<details><summary>Definition (from the interface file)</summary>

```
geometry_msgs/Pose[] list_poses
float32 dist_smoothing

---

int32 status
string message
trajectory_msgs/JointTrajectory trajectory
```
</details>

### armMaxVelocityStatus

`#arm_commander`

**Topic** (publish, On change) · `/niryo_robot/max_velocity_scaling_factor`  
latched: yes · queue size: 10  
Type: `std_msgs/Int32` · audience: clients, modbus

Current arm max velocity, in % (1-200, default 100).

<details><summary>Details</summary>

Niryo One / Ned: 100 % is MoveIt factor 1.0. Ned2 / Ned3 Pro: 100 % is MoveIt factor 0.5 and 200 % is factor 1.0.

</details>

<details><summary>Definition (from the interface file)</summary>

```
int32 data
```
</details>

### armMaxAccelerationStatus

`#arm_commander`

**Topic** (publish, On change) · `/niryo_robot/max_acceleration_scaling_factor`  
latched: yes · queue size: 10  
Type: `std_msgs/Int32` · audience: clients

Current arm max acceleration, in % (same scale as the velocity).

<details><summary>Definition (from the interface file)</summary>

```
int32 data
```
</details>

### setArmMaxVelocity

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/set_max_velocity_scaling_factor`  
Type: `niryo_robot_msgs/SetInt` · audience: clients, modbus

Set the arm max velocity in % (1-200; above 100 is the experimental mode).

<details><summary>Details</summary>

Also sets the acceleration to max(40, value) % and rewrites the velocity / acceleration profiles of the motors. Answers INVALID_PARAMETERS outside 1-200.

</details>

Example:

```
rosservice call /niryo_robot_arm_commander/set_max_velocity_scaling_factor "value: 50"
```

<details><summary>Definition (from the interface file)</summary>

```
int32 value
---
int32 status
string message
```
</details>

### setArmMaxAcceleration

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/set_acceleration_factor`  
Type: `niryo_robot_msgs/SetInt` · audience: clients

Set the arm max acceleration in % (1-200, clamped to at least 40 % because the motors do not move below).

Example:

```
rosservice call /niryo_robot_arm_commander/set_acceleration_factor "value: 80"
```

<details><summary>Definition (from the interface file)</summary>

```
int32 value
---
int32 status
string message
```
</details>

### getJointLimits

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/get_joints_limit`  
Type: `niryo_robot_arm_commander/GetJointLimits` · audience: internal, clients

Joint limits (rad) of joint_1..joint_6, read from the URDF.

<details><summary>Definition (from the interface file)</summary>

```
---
niryo_robot_arm_commander/JointLimits[] joint_limits
```
</details>

<details><summary>Nested type <code>niryo_robot_arm_commander/JointLimits</code></summary>

```
string name
float64 min
float64 max
```
</details>

### armTcpPoseStatus

`#arm_commander`

**Topic** (publish, 5 Hz) · `/niryo_robot/robot_state`  
latched: no · queue size: 5  
Type: `niryo_robot_msgs/RobotState` · audience: clients, modbus, internal

TCP pose in base_link (position in m, rpy in rad, quaternion) with linear / angular twist and tcp_speed (m/s). Not published while the transform base_link -> TCP is unavailable.

<details><summary>Definition (from the interface file)</summary>

```
geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
geometry_msgs/Quaternion orientation

geometry_msgs/Twist twist
float64 tcp_speed
```
</details>

<details><summary>Nested type <code>niryo_robot_msgs/RPY</code></summary>

```
# roll, pitch and yaw

float64 roll
float64 pitch
float64 yaw
```
</details>

### computeForwardKinematics

`#arm_commander`

**Service** (server) · `/niryo_robot/kinematics/forward`  
Type: `niryo_robot_arm_commander/GetFK` · audience: clients

Forward kinematics: TCP pose (world frame) for the 6 given joint values (rad), with the current TCP applied. Status FORWARD_KINEMATICS_FAILURE on error.

Example:

```
rosservice call /niryo_robot/kinematics/forward "joints: [0.0, 0.5, -1.25, 0.0, 0.0, 0.0]"
```

<details><summary>Definition (from the interface file)</summary>

```
float32[] joints
---
int32 status
string message
niryo_robot_msgs/RobotState pose
```
</details>

<details><summary>Nested type <code>niryo_robot_msgs/RobotState</code></summary>

```
geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
geometry_msgs/Quaternion orientation

geometry_msgs/Twist twist
float64 tcp_speed
```
</details>

<details><summary>Nested type <code>niryo_robot_msgs/RPY</code></summary>

```
# roll, pitch and yaw

float64 roll
float64 pitch
float64 yaw
```
</details>

### computeInverseKinematics

`#arm_commander`

**Service** (server) · `/niryo_robot/kinematics/inverse`  
Type: `niryo_robot_arm_commander/GetIK` · audience: clients

Inverse kinematics: joint values (rad) reaching the given TCP pose (world frame), seeded with the current joints.

<details><summary>Definition (from the interface file)</summary>

```
niryo_robot_msgs/RobotState pose
---
int32 status
string message
float32[] joints
```
</details>

<details><summary>Nested type <code>niryo_robot_msgs/RobotState</code></summary>

```
geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
geometry_msgs/Quaternion orientation

geometry_msgs/Twist twist
float64 tcp_speed
```
</details>

<details><summary>Nested type <code>niryo_robot_msgs/RPY</code></summary>

```
# roll, pitch and yaw

float64 roll
float64 pitch
float64 yaw
```
</details>

### enableJog

`#arm_commander`

**Service** (server) · `/niryo_robot/jog_interface/enable`  
Type: `niryo_robot_msgs/SetBool` · audience: clients

Enable (true) or disable (false) the jog controller.

<details><summary>Details</summary>

Enabling fails (ABORTED) while a robot_action goal is active. Once enabled, robot_action goals are rejected, and the jog disables itself after 0.5 s without jog command.

</details>

Example:

```
rosservice call /niryo_robot/jog_interface/enable "value: true"
```

<details><summary>Definition (from the interface file)</summary>

```
bool value
---
int32 status
string message
```
</details>

### jogEnabledStatus

`#arm_commander`

**Topic** (publish, 1 Hz) · `/niryo_robot/jog_interface/is_enabled`  
latched: no · queue size: 3  
Type: `std_msgs/Bool` · audience: clients, internal

Jog controller enabled state.

<details><summary>Definition (from the interface file)</summary>

```
bool data
```
</details>

### jogArm

`#arm_commander`

**Service** (server) · `/niryo_robot/jog_interface/jog_shift_commander`  
Type: `niryo_robot_arm_commander/JogShift` · audience: clients

Jog the arm by a shift: 6 joint deltas (rad), or a pose delta (x, y, z in m; roll, pitch, yaw in rad) in reference_frame (default world). The jog must be enabled first.

<details><summary>Details</summary>

Maximum shift per call: 0.2 rad per joint; 0.05 m and 0.5 rad for a pose. Targets are validated (limits, IK, self collision) before being sent to the controller.

</details>

Example:

```
rosservice call /niryo_robot/jog_interface/jog_shift_commander "{cmd: 2, shift_values: [0.01, 0, 0, 0, 0, 0], reference_frame: 'world'}"
```

<details><summary>Definition (from the interface file)</summary>

```
int32 JOINTS_SHIFT = 1
int32 POSE_SHIFT = 2

int32 cmd

float32[] shift_values
string reference_frame

---
int32 status
string message
```
</details>

### jogPoseCommand

`#arm_commander`

**Topic** (subscribe) · `/niryo_robot_arm_commander/send_jog_command_ik`  
queue size: 20  
Type: `niryo_robot_arm_commander/CommandJog` · audience: clients

Pose jog as a topic (same semantics as the pose shift of jog_shift_commander, clamped to 5 cm / 0.5 rad), to avoid a service call per step. Errors are reported on /niryo_robot/jog_interface/errors.

<details><summary>Definition (from the interface file)</summary>

```
int32 JOINTS_SHIFT = 1
int32 POSE_SHIFT = 2

int32 cmd

float32[] shift_values
string reference_frame
```
</details>

### jogJointsCommand

`#arm_commander`

**Topic** (subscribe) · `/niryo_robot_arm_commander/send_jog_joints_command`  
queue size: 10  
Type: `niryo_robot_arm_commander/CommandJog` · audience: clients

Joint jog as a topic (deltas in rad, max 0.2 per joint). Commands arriving faster than the controller period are accumulated.

<details><summary>Definition (from the interface file)</summary>

```
int32 JOINTS_SHIFT = 1
int32 POSE_SHIFT = 2

int32 cmd

float32[] shift_values
string reference_frame
```
</details>

### jogErrorEvent

`#arm_commander`

**Topic** (publish, On error (3rd consecutive failed jog command)) · `/niryo_robot/jog_interface/errors`  
latched: no · queue size: 3  
Type: `std_msgs/String` · audience: clients

Error message of the topic jog interface (IK not found, limits, collision...), published after repeated failures of the same command.

<details><summary>Definition (from the interface file)</summary>

```
string data
```
</details>

### manageSavedTrajectories

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/manage_trajectory`  
Type: `niryo_robot_arm_commander/ManageTrajectory` · audience: clients

Manage the saved trajectories: save, rename the last trajectory recorded with the end effector button, update, execute, go to the first point, delete, delete all.

<details><summary>Details</summary>

Executions are blocking and bypass robot_action.

</details>

<details><summary>Definition (from the interface file)</summary>

```
int32 cmd
int32 DELETE_ALL = -2
int32 DELETE = -1
int32 SAVE = 1
int32 SAVE_LAST_LEARNED = 2
int32 UPDATE = 3
int32 EXECUTE = 4
int32 EXECUTE_REGISTERED = 5
int32 GO_TO_FIRST_POINT = 6

string name
string new_name
string description

trajectory_msgs/JointTrajectory trajectory
---
int32 status
string message
```
</details>

### getSavedTrajectory

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/get_trajectory`  
Type: `niryo_robot_arm_commander/GetTrajectory` · audience: clients

Read a saved trajectory; points out of the joint limits are clamped and corrected_trajectory is then true.

<details><summary>Definition (from the interface file)</summary>

```
string name
---
int32 status
string message
trajectory_msgs/JointTrajectory trajectory
bool corrected_trajectory
```
</details>

### listSavedTrajectories

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/get_trajectory_list`  
Type: `niryo_robot_msgs/GetNameDescriptionList` · audience: clients

Names and descriptions of the saved trajectories.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
# this service embed both old and new way to structure the datas in order to stay compatible with NS1/2
string[] name_list
string[] description_list
BasicObject[] objects
```
</details>

<details><summary>Nested type <code>niryo_robot_msgs/BasicObject</code></summary>

```
string name
string description
```
</details>

### savedTrajectoryList

`#arm_commander`

**Topic** (publish, On change) · `/niryo_robot_arm_commander/trajectory_list`  
latched: yes · queue size: 10  
Type: `niryo_robot_msgs/BasicObjectArray` · audience: clients

Saved trajectories (name, description), republished on each change.

<details><summary>Definition (from the interface file)</summary>

```
niryo_robot_msgs/BasicObject[] objects
```
</details>

<details><summary>Nested type <code>niryo_robot_msgs/BasicObject</code></summary>

```
string name
string description
```
</details>

### trajectoryRecordingStatus

`#arm_commander`

**Topic** (publish, On change) · `/niryo_robot_arm_commander/learning_trajectory`  
latched: no · queue size: 10  
Type: `std_msgs/Bool` · audience: internal, clients

True while a trajectory is being recorded by holding the end effector "save position" button (learning mode forced on), false at the end.

<details><summary>Definition (from the interface file)</summary>

```
bool data
```
</details>

### trajectoryRecordedEvent

`#arm_commander`

**Topic** (publish, Once per recorded trajectory) · `/niryo_robot/blockly/save_trajectory`  
latched: no · queue size: 10  
Type: `std_msgs/Int32` · audience: clients

Publishes 1 when a trajectory recorded with the end effector button has been stored as "last_executed_trajectory", so that Niryo Studio (Blockly) can propose to save it.

<details><summary>Definition (from the interface file)</summary>

```
int32 data
```
</details>

### collisionDetectedEvent

`#arm_commander`

**Topic** (publish, On collision) · `/niryo_robot/collision_detected`  
latched: no · queue size: 10  
Type: `std_msgs/Bool` · audience: clients, modbus

Publishes true when a trajectory is preempted or aborted by the controller (collision, or motor unable to follow). On Niryo One / Ned the learning mode is then activated.

<details><summary>Definition (from the interface file)</summary>

```
bool data
```
</details>

### hardwareCollisionStatus

`#arm_commander`

**Topic** (subscribe) · `/niryo_robot/hardware_interface/collision_detected`  
no queue_size  
Type: `std_msgs/Bool` · audience: internal

Dead subscription: no node publishes this name and the stored value is never used.

<details><summary>Details</summary>

The TTL driver publishes the collision on /niryo_robot/end_effector_interface/collision_detected: the two names do not match, so this subscription never receives anything.

</details>

<details><summary>Definition (from the interface file)</summary>

```
bool data
```
</details>

### trajectoryControllerCommand

`#arm_commander`

**Topic** (publish, Every 0.15 s while jogging; empty trajectory on abort) · `/niryo_robot_follow_joint_trajectory_controller/command`  
Not latched, queue 3 (jog) / queue 10 (executor)  
Type: `trajectory_msgs/JointTrajectory` · audience: internal

Direct commands to the joint trajectory controller: one-point jog targets, and an empty trajectory to hold position when a goal is aborted.

<details><summary>Definition (from the interface file)</summary>

```
std_msgs/Header header
string[] joint_names
trajectory_msgs/JointTrajectoryPoint[] points
```
</details>

### moveitTrajectoryExecutionCommand

`#arm_commander`

**Topic** (publish, On stop) · `/trajectory_execution_event`  
latched: no  
Type: `std_msgs/String` · audience: internal

"stop" message asking MoveIt move_group to cancel the trajectory execution.

<details><summary>Definition (from the interface file)</summary>

```
string data
```
</details>

### visualizationMarkersStream

`#arm_commander` `#debug`

**Topic** (publish, On each waypointed trajectory computation) · `/visualization_marker_array`  
latched: yes · queue size: 10  
Type: `visualization_msgs/MarkerArray` · audience: debug

RViz display of computed waypointed trajectories, only when ~display_trajectories is true (false by default). Global topic shared with other publishers (the LED ring publishes its markers on it).

<details><summary>Definition (from the interface file)</summary>

```
visualization_msgs/Marker[] markers
```
</details>

### armCommanderInitializedParam

`#arm_commander`

**Parameter** (read_write, Once at startup) · `/niryo_robot_arm_commander/initialized`  
Type: `bool` · audience: internal

Set to true at the end of the initialisation of the node.

<details><summary>Schema</summary>

```
bool
```
</details>

## Dependencies

| Name | Kind | Role | Type | Audience |
|---|---|---|---|---|
| `/tf_static` | topic | publish | `tf2_msgs/TFMessage` | internal |
| `/joint_states` | topic | subscribe | `sensor_msgs/JointState` | internal |
| `/niryo_robot/learning_mode/state` | topic | subscribe | `std_msgs/Bool` | internal |
| `/niryo_robot/learning_mode/activate` | service | client | `niryo_robot_msgs/SetBool` | internal |
| `/niryo_robot_hardware_interface/hardware_status` | topic | subscribe | `niryo_robot_msgs/HardwareStatus` | internal |
| `/niryo_robot_rpi/pause_state` | topic | subscribe | `niryo_robot_arm_commander/PausePlanExecution` | internal |
| `/niryo_robot_hardware_interface/end_effector_interface/save_pos_button_status` | topic | subscribe | `end_effector_interface/EEButtonStatus` | internal |
| `/niryo_robot/joints_interface/steppers_reset_controller` | service | client | `niryo_robot_msgs/Trigger` | internal |
| `/niryo_robot/ttl_driver/send_custom_value` | service | client | `ttl_driver/WriteCustomValue` | internal |
| `/niryo_robot_follow_joint_trajectory_controller/state` | topic | subscribe | `control_msgs/JointTrajectoryControllerState` | internal |
| `/niryo_robot_follow_joint_trajectory_controller/follow_joint_trajectory/goal` | topic | subscribe | `control_msgs/FollowJointTrajectoryActionGoal` | internal |
| `/niryo_robot_follow_joint_trajectory_controller/follow_joint_trajectory/result` | topic | subscribe | `control_msgs/FollowJointTrajectoryActionResult` | internal |
| `/move_group` | action | client | `moveit_msgs/MoveGroup` | internal |
| `/execute_trajectory` | action | client | `moveit_msgs/ExecuteTrajectory` | internal |
| `/compute_cartesian_path` | service | client | `moveit_msgs/GetCartesianPath` | internal |
| `/compute_fk` | service | client | `moveit_msgs/GetPositionFK` | internal |
| `/compute_ik` | service | client | `moveit_msgs/GetPositionIK` | internal |
| `/check_state_validity` | service | client | `moveit_msgs/GetStateValidity` | internal |
| `/niryo_robot/robot_command_validation` | parameter | read_write | `dict` | clients, internal |
| `/niryo_robot/robot_state/rate_publish_state` | parameter | read | `float` | internal |
| `/niryo_robot_poses_handlers/trajectories_dir` | parameter | read | `string` | internal |
| `/niryo_robot_hardware_interface/joints_interface/<steppers/stepper_N\|dynamixels/dxl_N>/<param>` | parameter | read | `float` | internal |
