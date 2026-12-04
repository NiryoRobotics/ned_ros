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
Type: [`niryo_robot_arm_commander/RobotMoveAction`](types.md#niryo_robot_arm_commanderrobotmoveaction) · audience: clients, modbus

Main motion interface: plans and executes one arm move command (joints, pose, linear, shift, trajectory, spiral, circle). Positions in m, angles in rad, poses are TCP poses in the world frame.

<details><summary>Details</summary>

The goal is rejected if the motors are disconnected, a calibration is needed or in progress, the jog controller is enabled, another goal is still active, or the learning mode cannot be deactivated (it is deactivated automatically). Result status: COLLISION when the controller preempts or aborts the trajectory, STOPPED on cancel, PAUSE_TIMEOUT after 30 s of pause. No feedback is published.

</details>

Example:

```
rostopic pub -1 /niryo_robot_arm_commander/robot_action/goal niryo_robot_arm_commander/RobotMoveActionGoal "{goal: {cmd: {cmd_type: 0, joints: [0.0, 0.5, -1.25, 0.0, 0.0, 0.0]}}}"
```

### stopArm

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/stop_command`  
Type: [`niryo_robot_msgs/Trigger`](types.md#niryo_robot_msgstrigger) · audience: clients, modbus, internal

Cancel the trajectory being executed; the current robot_action goal ends STOPPED. Always answers SUCCESS.

### armCommandActiveStatus

`#arm_commander`

**Topic** (publish, 10 Hz) · `/niryo_robot_arm_commander/is_active`  
latched: no · queue size: 5  
Type: [`std_msgs/Bool`](types.md#std_msgsbool) · audience: internal, clients

True while a robot_action goal is pending or active.

### isArmCommandActive

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/is_active`  
Type: [`niryo_robot_msgs/GetBool`](types.md#niryo_robot_msgsgetbool) · audience: internal

Same information as the is_active topic, on request.

### computeWaypointedTrajectory

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/compute_waypointed_trajectory`  
Type: [`niryo_robot_arm_commander/ComputeTrajectory`](types.md#niryo_robot_arm_commandercomputetrajectory) · audience: clients

Compute, without executing, a smoothed cartesian trajectory through list_poses (TCP poses, world frame); dist_smoothing (m) is the blending distance around each waypoint. Returns a joint trajectory.

### armMaxVelocityStatus

`#arm_commander`

**Topic** (publish, On change) · `/niryo_robot/max_velocity_scaling_factor`  
latched: yes · queue size: 10  
Type: [`std_msgs/Int32`](types.md#std_msgsint32) · audience: clients, modbus

Current arm max velocity, in % (1-200, default 100).

<details><summary>Details</summary>

Niryo One / Ned: 100 % is MoveIt factor 1.0. Ned2 / Ned3 Pro: 100 % is MoveIt factor 0.5 and 200 % is factor 1.0.

</details>

### armMaxAccelerationStatus

`#arm_commander`

**Topic** (publish, On change) · `/niryo_robot/max_acceleration_scaling_factor`  
latched: yes · queue size: 10  
Type: [`std_msgs/Int32`](types.md#std_msgsint32) · audience: clients

Current arm max acceleration, in % (same scale as the velocity).

### setArmMaxVelocity

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/set_max_velocity_scaling_factor`  
Type: [`niryo_robot_msgs/SetInt`](types.md#niryo_robot_msgssetint) · audience: clients, modbus

Set the arm max velocity in % (1-200; above 100 is the experimental mode).

<details><summary>Details</summary>

Also sets the acceleration to max(40, value) % and rewrites the velocity / acceleration profiles of the motors. Answers INVALID_PARAMETERS outside 1-200.

</details>

Example:

```
rosservice call /niryo_robot_arm_commander/set_max_velocity_scaling_factor "value: 50"
```

### setArmMaxAcceleration

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/set_acceleration_factor`  
Type: [`niryo_robot_msgs/SetInt`](types.md#niryo_robot_msgssetint) · audience: clients

Set the arm max acceleration in % (1-200, clamped to at least 40 % because the motors do not move below).

Example:

```
rosservice call /niryo_robot_arm_commander/set_acceleration_factor "value: 80"
```

### getJointLimits

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/get_joints_limit`  
Type: [`niryo_robot_arm_commander/GetJointLimits`](types.md#niryo_robot_arm_commandergetjointlimits) · audience: internal, clients

Joint limits (rad) of joint_1..joint_6, read from the URDF.

### armTcpPoseStatus

`#arm_commander`

**Topic** (publish, 5 Hz) · `/niryo_robot/robot_state`  
latched: no · queue size: 5  
Type: [`niryo_robot_msgs/RobotState`](types.md#niryo_robot_msgsrobotstate) · audience: clients, modbus, internal

TCP pose in base_link (position in m, rpy in rad, quaternion) with linear / angular twist and tcp_speed (m/s). Not published while the transform base_link -> TCP is unavailable.

### computeForwardKinematics

`#arm_commander`

**Service** (server) · `/niryo_robot/kinematics/forward`  
Type: [`niryo_robot_arm_commander/GetFK`](types.md#niryo_robot_arm_commandergetfk) · audience: clients

Forward kinematics: TCP pose (world frame) for the 6 given joint values (rad), with the current TCP applied. Status FORWARD_KINEMATICS_FAILURE on error.

Example:

```
rosservice call /niryo_robot/kinematics/forward "joints: [0.0, 0.5, -1.25, 0.0, 0.0, 0.0]"
```

### computeInverseKinematics

`#arm_commander`

**Service** (server) · `/niryo_robot/kinematics/inverse`  
Type: [`niryo_robot_arm_commander/GetIK`](types.md#niryo_robot_arm_commandergetik) · audience: clients

Inverse kinematics: joint values (rad) reaching the given TCP pose (world frame), seeded with the current joints.

### enableJog

`#arm_commander`

**Service** (server) · `/niryo_robot/jog_interface/enable`  
Type: [`niryo_robot_msgs/SetBool`](types.md#niryo_robot_msgssetbool) · audience: clients

Enable (true) or disable (false) the jog controller.

<details><summary>Details</summary>

Enabling fails (ABORTED) while a robot_action goal is active. Once enabled, robot_action goals are rejected, and the jog disables itself after 0.5 s without jog command.

</details>

Example:

```
rosservice call /niryo_robot/jog_interface/enable "value: true"
```

### jogEnabledStatus

`#arm_commander`

**Topic** (publish, 1 Hz) · `/niryo_robot/jog_interface/is_enabled`  
latched: no · queue size: 3  
Type: [`std_msgs/Bool`](types.md#std_msgsbool) · audience: clients, internal

Jog controller enabled state.

### jogArm

`#arm_commander`

**Service** (server) · `/niryo_robot/jog_interface/jog_shift_commander`  
Type: [`niryo_robot_arm_commander/JogShift`](types.md#niryo_robot_arm_commanderjogshift) · audience: clients

Jog the arm by a shift: 6 joint deltas (rad), or a pose delta (x, y, z in m; roll, pitch, yaw in rad) in reference_frame (default world). The jog must be enabled first.

<details><summary>Details</summary>

Maximum shift per call: 0.2 rad per joint; 0.05 m and 0.5 rad for a pose. Targets are validated (limits, IK, self collision) before being sent to the controller.

</details>

Example:

```
rosservice call /niryo_robot/jog_interface/jog_shift_commander "{cmd: 2, shift_values: [0.01, 0, 0, 0, 0, 0], reference_frame: 'world'}"
```

### jogPoseCommand

`#arm_commander`

**Topic** (subscribe) · `/niryo_robot_arm_commander/send_jog_command_ik`  
queue size: 20  
Type: [`niryo_robot_arm_commander/CommandJog`](types.md#niryo_robot_arm_commandercommandjog) · audience: clients

Pose jog as a topic (same semantics as the pose shift of jog_shift_commander, clamped to 5 cm / 0.5 rad), to avoid a service call per step. Errors are reported on /niryo_robot/jog_interface/errors.

### jogJointsCommand

`#arm_commander`

**Topic** (subscribe) · `/niryo_robot_arm_commander/send_jog_joints_command`  
queue size: 10  
Type: [`niryo_robot_arm_commander/CommandJog`](types.md#niryo_robot_arm_commandercommandjog) · audience: clients

Joint jog as a topic (deltas in rad, max 0.2 per joint). Commands arriving faster than the controller period are accumulated.

### jogErrorEvent

`#arm_commander`

**Topic** (publish, On error (3rd consecutive failed jog command)) · `/niryo_robot/jog_interface/errors`  
latched: no · queue size: 3  
Type: [`std_msgs/String`](types.md#std_msgsstring) · audience: clients

Error message of the topic jog interface (IK not found, limits, collision...), published after repeated failures of the same command.

### manageSavedTrajectories

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/manage_trajectory`  
Type: [`niryo_robot_arm_commander/ManageTrajectory`](types.md#niryo_robot_arm_commandermanagetrajectory) · audience: clients

Manage the saved trajectories: save, rename the last trajectory recorded with the end effector button, update, execute, go to the first point, delete, delete all.

<details><summary>Details</summary>

Executions are blocking and bypass robot_action.

</details>

### getSavedTrajectory

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/get_trajectory`  
Type: [`niryo_robot_arm_commander/GetTrajectory`](types.md#niryo_robot_arm_commandergettrajectory) · audience: clients

Read a saved trajectory; points out of the joint limits are clamped and corrected_trajectory is then true.

### listSavedTrajectories

`#arm_commander`

**Service** (server) · `/niryo_robot_arm_commander/get_trajectory_list`  
Type: [`niryo_robot_msgs/GetNameDescriptionList`](types.md#niryo_robot_msgsgetnamedescriptionlist) · audience: clients

Names and descriptions of the saved trajectories.

### savedTrajectoryList

`#arm_commander`

**Topic** (publish, On change) · `/niryo_robot_arm_commander/trajectory_list`  
latched: yes · queue size: 10  
Type: [`niryo_robot_msgs/BasicObjectArray`](types.md#niryo_robot_msgsbasicobjectarray) · audience: clients

Saved trajectories (name, description), republished on each change.

### trajectoryRecordingStatus

`#arm_commander`

**Topic** (publish, On change) · `/niryo_robot_arm_commander/learning_trajectory`  
latched: no · queue size: 10  
Type: [`std_msgs/Bool`](types.md#std_msgsbool) · audience: internal, clients

True while a trajectory is being recorded by holding the end effector "save position" button (learning mode forced on), false at the end.

### trajectoryRecordedEvent

`#arm_commander`

**Topic** (publish, Once per recorded trajectory) · `/niryo_robot/blockly/save_trajectory`  
latched: no · queue size: 10  
Type: [`std_msgs/Int32`](types.md#std_msgsint32) · audience: clients

Publishes 1 when a trajectory recorded with the end effector button has been stored as "last_executed_trajectory", so that Niryo Studio (Blockly) can propose to save it.

### collisionDetectedEvent

`#arm_commander`

**Topic** (publish, On collision) · `/niryo_robot/collision_detected`  
latched: no · queue size: 10  
Type: [`std_msgs/Bool`](types.md#std_msgsbool) · audience: clients, modbus

Publishes true when a trajectory is preempted or aborted by the controller (collision, or motor unable to follow). On Niryo One / Ned the learning mode is then activated.

### hardwareCollisionStatus

`#arm_commander`

**Topic** (subscribe) · `/niryo_robot/hardware_interface/collision_detected`  
no queue_size  
Type: [`std_msgs/Bool`](types.md#std_msgsbool) · audience: internal

Dead subscription: no node publishes this name and the stored value is never used.

<details><summary>Details</summary>

The TTL driver publishes the collision on /niryo_robot/end_effector_interface/collision_detected: the two names do not match, so this subscription never receives anything.

</details>

### trajectoryControllerCommand

`#arm_commander`

**Topic** (publish, Every 0.15 s while jogging; empty trajectory on abort) · `/niryo_robot_follow_joint_trajectory_controller/command`  
Not latched, queue 3 (jog) / queue 10 (executor)  
Type: [`trajectory_msgs/JointTrajectory`](types.md#trajectory_msgsjointtrajectory) · audience: internal

Direct commands to the joint trajectory controller: one-point jog targets, and an empty trajectory to hold position when a goal is aborted.

### moveitTrajectoryExecutionCommand

`#arm_commander`

**Topic** (publish, On stop) · `/trajectory_execution_event`  
latched: no  
Type: [`std_msgs/String`](types.md#std_msgsstring) · audience: internal

"stop" message asking MoveIt move_group to cancel the trajectory execution.

### visualizationMarkersStream

`#arm_commander` `#debug`

**Topic** (publish, On each waypointed trajectory computation) · `/visualization_marker_array`  
latched: yes · queue size: 10  
Type: [`visualization_msgs/MarkerArray`](types.md#visualization_msgsmarkerarray) · audience: debug

RViz display of computed waypointed trajectories, only when ~display_trajectories is true (false by default). Global topic shared with other publishers (the LED ring publishes its markers on it).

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
