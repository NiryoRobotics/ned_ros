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
Type: `niryo_robot_poses_handlers/GetTargetPose` · audience: clients, modbus

Robot pose to grab an object at (x_rel, y_rel in [0, 1], yaw_rel in rad) in the given workspace, with height_offset in m, using the grip of the current tool (or the TCP if enabled).

Example:

```
rosservice call /niryo_robot_poses_handlers/get_target_pose "{workspace: 'ws1', height_offset: 0.0, x_rel: 0.5, y_rel: 0.5, yaw_rel: 0.0}"
```

<details><summary>Definition (from the interface file)</summary>

```
string workspace
float32 height_offset
float32 x_rel
float32 y_rel
float32 yaw_rel
---
int32 status
string message
niryo_robot_msgs/RobotState target_pose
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

### manageSavedPoses

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/manage_pose`  
Type: `niryo_robot_poses_handlers/ManagePose` · audience: clients

Save or delete a named pose (joints, TCP position / rpy / orientation).

<details><summary>Definition (from the interface file)</summary>

```
int32 cmd
int32 SAVE = 1
int32 DELETE = -1

niryo_robot_poses_handlers/NiryoPose pose
---
int32 status
string message
```
</details>

<details><summary>Nested type <code>niryo_robot_poses_handlers/NiryoPose</code></summary>

```
string name
string description

int32 pose_version
string tcp_version

float64[] joints
geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
geometry_msgs/Quaternion orientation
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

### getSavedPose

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_pose`  
Type: `niryo_robot_poses_handlers/GetPose` · audience: clients

Read a saved pose.

Example:

```
rosservice call /niryo_robot_poses_handlers/get_pose "name: 'pose1'"
```

<details><summary>Definition (from the interface file)</summary>

```
string name
---
int32 status
string message
niryo_robot_poses_handlers/NiryoPose pose
```
</details>

<details><summary>Nested type <code>niryo_robot_poses_handlers/NiryoPose</code></summary>

```
string name
string description

int32 pose_version
string tcp_version

float64[] joints
geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
geometry_msgs/Quaternion orientation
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

### listSavedPoses

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_pose_list`  
Type: `niryo_robot_msgs/GetNameDescriptionList` · audience: clients

Names and descriptions of the saved poses.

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

### savedPoseList

`#poses_handlers`

**Topic** (publish, On change) · `/niryo_robot_poses_handlers/pose_list`  
latched: yes · queue size: 10  
Type: `niryo_robot_msgs/BasicObjectArray` · audience: clients

Saved poses (name, description), republished on each change.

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

### manageWorkspaces

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/manage_workspace`  
Type: `niryo_robot_poses_handlers/ManageWorkspace` · audience: clients

Save a workspace from 4 robot poses or from 4 points, or delete it. Names are truncated to 30 characters.

<details><summary>Definition (from the interface file)</summary>

```
int32 SAVE = 1
int32 SAVE_WITH_POINTS = 2
int32 DELETE = -1

int32 cmd

niryo_robot_poses_handlers/Workspace workspace

---
int32 status
string message
```
</details>

<details><summary>Nested type <code>niryo_robot_poses_handlers/Workspace</code></summary>

```
string name # maximum lenght of workspace's name is 30 characters
string description

geometry_msgs/Point[] points
niryo_robot_msgs/RobotState[] poses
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

### getWorkspaceRatio

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_workspace_ratio`  
Type: `niryo_robot_poses_handlers/GetWorkspaceRatio` · audience: clients, modbus

Width / height ratio of a workspace (used to extract the workspace image in vision).

<details><summary>Definition (from the interface file)</summary>

```
string workspace
---
int32 status
string message
float32 ratio  # width/height
```
</details>

### getWorkspaceRobotPoses

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_workspace_poses`  
Type: `niryo_robot_poses_handlers/GetWorkspaceRobotPoses` · audience: clients

The 4 robot poses used to define a workspace.

<details><summary>Definition (from the interface file)</summary>

```
string name
---
int32 status
string message
niryo_robot_msgs/RobotState[] poses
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

### getWorkspacePoints

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_workspace_points`  
Type: `niryo_robot_poses_handlers/GetWorkspacePoints` · audience: clients

The 4 corners of a workspace (m, robot frame).

<details><summary>Definition (from the interface file)</summary>

```
string name
---
int32 status
string message
geometry_msgs/Point[] points
```
</details>

### getWorkspaceMatrixPoses

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_workspace_matrix_poses`  
Type: `niryo_robot_poses_handlers/GetWorkspaceMatrixPoses` · audience: clients

The 4 corners of a workspace as Point / Quaternion.

<details><summary>Definition (from the interface file)</summary>

```
string name
---
int32 status
string message
geometry_msgs/Point[] matrix_position
geometry_msgs/Quaternion[] matrix_orientation
```
</details>

### listWorkspaces

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_workspace_list`  
Type: `niryo_robot_msgs/GetNameDescriptionList` · audience: clients

Names and descriptions of the saved workspaces.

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

### workspaceList

`#poses_handlers`

**Topic** (publish, On change) · `/niryo_robot_poses_handlers/workspace_list`  
latched: yes · queue size: 10  
Type: `niryo_robot_msgs/BasicObjectArray` · audience: clients

Saved workspaces (name, description), republished on each change.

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

### manageDynamicFrames

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/manage_dynamic_frame`  
Type: `niryo_robot_poses_handlers/ManageDynamicFrame` · audience: clients

Save a dynamic frame from 3 robot poses or 3 points (origin, x axis, xy plane), edit its name / description, or delete it. The frame is broadcast on /tf.

<details><summary>Definition (from the interface file)</summary>

```
int32 SAVE = 1
int32 SAVE_WITH_POINTS = 2
int32 EDIT = 3
int32 DELETE = -1

int32 cmd

niryo_robot_poses_handlers/DynamicFrame dynamic_frame

---
int32 status
string message
```
</details>

<details><summary>Nested type <code>niryo_robot_poses_handlers/DynamicFrame</code></summary>

```
string name # maximum length of dynamic_frame's name is 30 characters
string new_name
string description
bool belong_to_workspace

geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
geometry_msgs/Quaternion orientation

geometry_msgs/Point[] points
niryo_robot_msgs/RobotState[] poses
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

<details><summary>Nested type <code>niryo_robot_msgs/RobotState</code></summary>

```
geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
geometry_msgs/Quaternion orientation

geometry_msgs/Twist twist
float64 tcp_speed
```
</details>

### getDynamicFrame

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_dynamic_frame`  
Type: `niryo_robot_poses_handlers/GetDynamicFrame` · audience: clients

Read a dynamic frame.

<details><summary>Definition (from the interface file)</summary>

```
string name
---
int32 status
string message
niryo_robot_poses_handlers/DynamicFrame dynamic_frame
```
</details>

<details><summary>Nested type <code>niryo_robot_poses_handlers/DynamicFrame</code></summary>

```
string name # maximum length of dynamic_frame's name is 30 characters
string new_name
string description
bool belong_to_workspace

geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
geometry_msgs/Quaternion orientation

geometry_msgs/Point[] points
niryo_robot_msgs/RobotState[] poses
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

<details><summary>Nested type <code>niryo_robot_msgs/RobotState</code></summary>

```
geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
geometry_msgs/Quaternion orientation

geometry_msgs/Twist twist
float64 tcp_speed
```
</details>

### listDynamicFrames

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_dynamic_frame_list`  
Type: `niryo_robot_msgs/GetNameDescriptionList` · audience: clients

Names and descriptions of the dynamic frames.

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

### dynamicFrameList

`#poses_handlers`

**Topic** (publish, On change) · `/niryo_robot_poses_handlers/dynamic_frame_list`  
latched: yes · queue size: 10  
Type: `niryo_robot_msgs/BasicObjectArray` · audience: clients

Dynamic frames (name, description), republished on each change.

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

### transformPose

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/get_transform_pose`  
Type: `niryo_robot_poses_handlers/GetTransformPose` · audience: clients

Express a position / rpy given in local_frame into source_frame.

<details><summary>Definition (from the interface file)</summary>

```
string source_frame
string local_frame

geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
---
int32 status
string message
geometry_msgs/Point position
niryo_robot_msgs/RPY rpy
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

### setRelativeTcpPoseFrame

`#poses_handlers`

**Service** (server) · `/niryo_robot_poses_handlers/set_relative_transform_frame`  
Type: `niryo_robot_msgs/SetString` · audience: clients

Select the frame in which ~relative_pose is published (empty string disables it).

Example:

```
rosservice call /niryo_robot_poses_handlers/set_relative_transform_frame "value: 'my_frame'"
```

<details><summary>Definition (from the interface file)</summary>

```
string value
---
int32 status
string message
```
</details>

### armRelativeTcpPoseStatus

`#poses_handlers`

**Topic** (publish, 30 Hz while a relative frame is set) · `/niryo_robot_poses_handlers/relative_pose`  
latched: no · queue size: 1  
Type: `geometry_msgs/PoseStamped` · audience: clients

Current TCP pose expressed in the frame set with set_relative_transform_frame.

<details><summary>Definition (from the interface file)</summary>

```
std_msgs/Header header
geometry_msgs/Pose pose
```
</details>

### tfTransformsStream

`#poses_handlers`

**Topic** (publish, 1 Hz) · `/tf`  
latched: no  
Type: `tf2_msgs/TFMessage` · audience: internal, clients

world -> <dynamic frame> transforms of all saved dynamic frames, used by moves expressed in a frame. Global topic shared with other publishers (robot_state_publisher...): this entry only describes what the poses handlers broadcast.

<details><summary>Definition (from the interface file)</summary>

```
geometry_msgs/TransformStamped[] transforms
```
</details>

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
