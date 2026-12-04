# Poses handlers

Node `/niryo_robot_poses_handlers` · status **active**

Storage of user poses, workspaces, dynamic frames and grips, and conversion of workspace-relative object positions (vision) into robot poses.

_Generated from `components/poses_handlers.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`getWorkspaceTargetPose`](#getworkspacetargetpose) | service | `/niryo_robot_poses_handlers/get_target_pose` | all | ✓ / ✓ |
| [`manageSavedPoses`](#managesavedposes) | service | `/niryo_robot_poses_handlers/manage_pose` | all | ✓ / ✓ |
| [`getSavedPose`](#getsavedpose) | service | `/niryo_robot_poses_handlers/get_pose` | all | ✓ / ✓ |
| [`listSavedPoses`](#listsavedposes) | service | `/niryo_robot_poses_handlers/get_pose_list` | all | ✓ / ✓ |
| [`savedPoseList`](#savedposelist) | topic | `/niryo_robot_poses_handlers/pose_list` | all | ✓ / ✓ |
| [`manageWorkspaces`](#manageworkspaces) | service | `/niryo_robot_poses_handlers/manage_workspace` | all | ✓ / ✓ |
| [`getWorkspaceRatio`](#getworkspaceratio) | service | `/niryo_robot_poses_handlers/get_workspace_ratio` | all | ✓ / ✓ |
| [`getWorkspaceRobotPoses`](#getworkspacerobotposes) | service | `/niryo_robot_poses_handlers/get_workspace_poses` | all | ✓ / ✓ |
| [`getWorkspacePoints`](#getworkspacepoints) | service | `/niryo_robot_poses_handlers/get_workspace_points` | all | ✓ / ✓ |
| [`getWorkspaceMatrixPoses`](#getworkspacematrixposes) | service | `/niryo_robot_poses_handlers/get_workspace_matrix_poses` | all | ✓ / ✓ |
| [`listWorkspaces`](#listworkspaces) | service | `/niryo_robot_poses_handlers/get_workspace_list` | all | ✓ / ✓ |
| [`workspaceList`](#workspacelist) | topic | `/niryo_robot_poses_handlers/workspace_list` | all | ✓ / ✓ |
| [`manageDynamicFrames`](#managedynamicframes) | service | `/niryo_robot_poses_handlers/manage_dynamic_frame` | all | ✓ / ✓ |
| [`getDynamicFrame`](#getdynamicframe) | service | `/niryo_robot_poses_handlers/get_dynamic_frame` | all | ✓ / ✓ |
| [`listDynamicFrames`](#listdynamicframes) | service | `/niryo_robot_poses_handlers/get_dynamic_frame_list` | all | ✓ / ✓ |
| [`dynamicFrameList`](#dynamicframelist) | topic | `/niryo_robot_poses_handlers/dynamic_frame_list` | all | ✓ / ✓ |
| [`transformPose`](#transformpose) | service | `/niryo_robot_poses_handlers/get_transform_pose` | all | ✓ / ✓ |
| [`setRelativeTcpPoseFrame`](#setrelativetcpposeframe) | service | `/niryo_robot_poses_handlers/set_relative_transform_frame` | all | ✓ / ✓ |
| [`armRelativeTcpPoseStatus`](#armrelativetcpposestatus) | topic | `/niryo_robot_poses_handlers/relative_pose` | all | ✓ / ✓ |
| [`tfTransformsStream`](#tftransformsstream) | topic | `/tf` | all | ✓ / ✓ |
| [`trajectoriesDirectoryParam`](#trajectoriesdirectoryparam) | parameter | `/niryo_robot_poses_handlers/trajectories_dir` | all | ✓ / ✓ |
| [`posesHandlersInitializedParam`](#poseshandlersinitializedparam) | parameter | `/niryo_robot_poses_handlers/initialized` | all | ✓ / ✓ |

### getWorkspaceTargetPose

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_target_pose`  
Type: [`niryo_robot_poses_handlers/GetTargetPose`](types.md#niryo_robot_poses_handlersgettargetpose) · audience: clients, modbus

Robot pose to grab an object at (x_rel, y_rel in [0, 1], yaw_rel in rad) in the given workspace, with height_offset in m, using the grip of the current tool (or the TCP if enabled).

Example:

```
rosservice call /niryo_robot_poses_handlers/get_target_pose "{workspace: 'ws1', height_offset: 0.0, x_rel: 0.5, y_rel: 0.5, yaw_rel: 0.0}"
```

### manageSavedPoses

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/manage_pose`  
Type: [`niryo_robot_poses_handlers/ManagePose`](types.md#niryo_robot_poses_handlersmanagepose) · audience: clients

Save or delete a named pose (joints, TCP position / rpy / orientation).

### getSavedPose

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_pose`  
Type: [`niryo_robot_poses_handlers/GetPose`](types.md#niryo_robot_poses_handlersgetpose) · audience: clients

Read a saved pose.

Example:

```
rosservice call /niryo_robot_poses_handlers/get_pose "name: 'pose1'"
```

### listSavedPoses

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_pose_list`  
Type: [`niryo_robot_msgs/GetNameDescriptionList`](types.md#niryo_robot_msgsgetnamedescriptionlist) · audience: clients

Names and descriptions of the saved poses.

### savedPoseList

`#poses_handlers`

**Topic** (publish, On change) · `/niryo_robot_poses_handlers/pose_list`  
latched: yes · queue size: 10  
Type: [`niryo_robot_msgs/BasicObjectArray`](types.md#niryo_robot_msgsbasicobjectarray) · audience: clients

Saved poses (name, description), republished on each change.

### manageWorkspaces

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/manage_workspace`  
Type: [`niryo_robot_poses_handlers/ManageWorkspace`](types.md#niryo_robot_poses_handlersmanageworkspace) · audience: clients

Save a workspace from 4 robot poses or from 4 points, or delete it. Names are truncated to 30 characters.

### getWorkspaceRatio

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_workspace_ratio`  
Type: [`niryo_robot_poses_handlers/GetWorkspaceRatio`](types.md#niryo_robot_poses_handlersgetworkspaceratio) · audience: clients, modbus

Width / height ratio of a workspace (used to extract the workspace image in vision).

### getWorkspaceRobotPoses

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_workspace_poses`  
Type: [`niryo_robot_poses_handlers/GetWorkspaceRobotPoses`](types.md#niryo_robot_poses_handlersgetworkspacerobotposes) · audience: clients

The 4 robot poses used to define a workspace.

### getWorkspacePoints

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_workspace_points`  
Type: [`niryo_robot_poses_handlers/GetWorkspacePoints`](types.md#niryo_robot_poses_handlersgetworkspacepoints) · audience: clients

The 4 corners of a workspace (m, robot frame).

### getWorkspaceMatrixPoses

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_workspace_matrix_poses`  
Type: [`niryo_robot_poses_handlers/GetWorkspaceMatrixPoses`](types.md#niryo_robot_poses_handlersgetworkspacematrixposes) · audience: clients

The 4 corners of a workspace as Point / Quaternion.

### listWorkspaces

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_workspace_list`  
Type: [`niryo_robot_msgs/GetNameDescriptionList`](types.md#niryo_robot_msgsgetnamedescriptionlist) · audience: clients

Names and descriptions of the saved workspaces.

### workspaceList

`#poses_handlers`

**Topic** (publish, On change) · `/niryo_robot_poses_handlers/workspace_list`  
latched: yes · queue size: 10  
Type: [`niryo_robot_msgs/BasicObjectArray`](types.md#niryo_robot_msgsbasicobjectarray) · audience: clients

Saved workspaces (name, description), republished on each change.

### manageDynamicFrames

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/manage_dynamic_frame`  
Type: [`niryo_robot_poses_handlers/ManageDynamicFrame`](types.md#niryo_robot_poses_handlersmanagedynamicframe) · audience: clients

Save a dynamic frame from 3 robot poses or 3 points (origin, x axis, xy plane), edit its name / description, or delete it. The frame is broadcast on /tf.

### getDynamicFrame

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_dynamic_frame`  
Type: [`niryo_robot_poses_handlers/GetDynamicFrame`](types.md#niryo_robot_poses_handlersgetdynamicframe) · audience: clients

Read a dynamic frame.

### listDynamicFrames

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_dynamic_frame_list`  
Type: [`niryo_robot_msgs/GetNameDescriptionList`](types.md#niryo_robot_msgsgetnamedescriptionlist) · audience: clients

Names and descriptions of the dynamic frames.

### dynamicFrameList

`#poses_handlers`

**Topic** (publish, On change) · `/niryo_robot_poses_handlers/dynamic_frame_list`  
latched: yes · queue size: 10  
Type: [`niryo_robot_msgs/BasicObjectArray`](types.md#niryo_robot_msgsbasicobjectarray) · audience: clients

Dynamic frames (name, description), republished on each change.

### transformPose

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_transform_pose`  
Type: [`niryo_robot_poses_handlers/GetTransformPose`](types.md#niryo_robot_poses_handlersgettransformpose) · audience: clients

Express a position / rpy given in local_frame into source_frame.

### setRelativeTcpPoseFrame

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/set_relative_transform_frame`  
Type: [`niryo_robot_msgs/SetString`](types.md#niryo_robot_msgssetstring) · audience: clients

Select the frame in which ~relative_pose is published (empty string disables it).

Example:

```
rosservice call /niryo_robot_poses_handlers/set_relative_transform_frame "value: 'my_frame'"
```

### armRelativeTcpPoseStatus

`#poses_handlers`

**Topic** (publish, 30 Hz while a relative frame is set) · `/niryo_robot_poses_handlers/relative_pose`  
latched: no · queue size: 1  
Type: [`geometry_msgs/PoseStamped`](types.md#geometry_msgsposestamped) · audience: clients

Current TCP pose expressed in the frame set with set_relative_transform_frame.

### tfTransformsStream

`#poses_handlers`

**Topic** (publish, 1 Hz) · `/tf`  
latched: no  
Type: [`tf2_msgs/TFMessage`](types.md#tf2_msgstfmessage) · audience: internal, clients

world -> <dynamic frame> transforms of all saved dynamic frames, used by moves expressed in a frame. Global topic shared with other publishers (robot_state_publisher...): this entry only describes what the poses handlers broadcast.

### trajectoriesDirectoryParam

`#poses_handlers`

**Parameter** (read, Once at startup) · `/niryo_robot_poses_handlers/trajectories_dir`  
Type: `string` · audience: internal

Directory of the saved trajectories, read by the arm commander.

<details><summary>Schema</summary>

```
string (path)
```
</details>

### posesHandlersInitializedParam

`#poses_handlers`

**Parameter** (read_write, Once at startup) · `/niryo_robot_poses_handlers/initialized`  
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
| `/niryo_robot_tools_commander/tcp` | topic | subscribe | `niryo_robot_tools_commander/TCP` | internal |
| `/niryo_robot_tools_commander/current_id` | topic | subscribe | `std_msgs/Int32` | internal |
| `/niryo_robot/robot_state` | topic | subscribe | `niryo_robot_msgs/RobotState` | internal |
| `/niryo_robot_tools_commander/tool_list` | parameter | read | `list` | internal |
