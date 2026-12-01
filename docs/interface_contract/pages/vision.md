# Vision

Node `/niryo_robot_vision` · status **active**

Camera of the Vision Set: compressed video stream, image settings, object detection relative to a workspace, debug images. The source is the USB webcam or a client stream (Gazebo camera in simulation). Launched when vision_enabled.

_Generated from `components/vision.yaml` — do not edit._

## Provided interfaces

| Key | Kind | Name | Models | Real / Sim |
|---|---|---|---|---|
| [`cameraVideoStream`](#cameravideostream) | topic | `/niryo_robot_vision/compressed_video_stream` | all | ✓ / ✓ |
| [`videoStreamActiveStatus`](#videostreamactivestatus) | topic | `/niryo_robot_vision/video_stream_is_active` | all | ✓ / ✓ |
| [`cameraIntrinsicsStatus`](#cameraintrinsicsstatus) | topic | `/niryo_robot_vision/camera_intrinsics` | all | ✓ / ✓ |
| [`videoStreamParametersStatus`](#videostreamparametersstatus) | topic | `/niryo_robot_vision/video_stream_parameters` | all | ✓ / ✓ |
| [`enableVideoStreaming`](#enablevideostreaming) | service | `/niryo_robot_vision/start_stop_video_streaming` | all | ✓ / ✓ |
| [`setVideoSource`](#setvideosource) | service | `/niryo_robot_vision/set_source` | all | ✓ / ✓ |
| [`setVideoBrightness`](#setvideobrightness) | service | `/niryo_robot_vision/set_brightness` | all | ✓ / ✓ |
| [`setVideoContrast`](#setvideocontrast) | service | `/niryo_robot_vision/set_contrast` | all | ✓ / ✓ |
| [`setVideoSaturation`](#setvideosaturation) | service | `/niryo_robot_vision/set_saturation` | all | ✓ / ✓ |
| [`detectObject`](#detectobject) | service | `/niryo_robot_vision/obj_detection_rel` | all | ✓ / ✓ |
| [`getVisionDebugMarkersImage`](#getvisiondebugmarkersimage) | service | `/niryo_robot_vision/debug_markers` | all | ✓ / ✓ |
| [`getVisionDebugColorImage`](#getvisiondebugcolorimage) | service | `/niryo_robot_vision/debug_colors` | all | ✓ / ✓ |
| [`enableVisionDebugTopics`](#enablevisiondebugtopics) | service | `/niryo_robot_vision/debug/activate` | all | ✓ / ✓ |
| [`visionDebugActiveTopicsStatus`](#visiondebugactivetopicsstatus) | topic | `/niryo_robot_vision/debug/active_topics` | all | ✓ / ✓ |
| [`visionDebugColorChannelStream`](#visiondebugcolorchannelstream) | topic | `/niryo_robot_vision/debug/<red\|green\|blue\|any>_channel` | all | ✓ / ✓ |
| [`visionDebugMarkersStream`](#visiondebugmarkersstream) | topic | `/niryo_robot_vision/debug/markers` | all | ✓ / ✓ |
| [`clientVideoStream`](#clientvideostream) | topic | `/niryo_robot_vision/client_stream` | all | ✓ / ✓ |
| [`gazeboCameraStream`](#gazebocamerastream) | topic | `/gazebo_camera/image_raw/compressed` | all | ✗ / ✓ |

### cameraVideoStream

`#vision`

**Topic** (publish, 15 Hz while streaming) · `/niryo_robot_vision/compressed_video_stream`  
latched: no · queue size: 1  
Type: `sensor_msgs/CompressedImage` · audience: clients

JPEG frames of the camera.

<details><summary>Definition (from the interface file)</summary>

```
std_msgs/Header header
string format
uint8[] data
```
</details>

### videoStreamActiveStatus

`#vision`

**Topic** (publish, 2 Hz) · `/niryo_robot_vision/video_stream_is_active`  
latched: no · queue size: 2  
Type: `std_msgs/Bool` · audience: clients

True while frames are received from the source.

<details><summary>Definition (from the interface file)</summary>

```
bool data
```
</details>

### cameraIntrinsicsStatus

`#vision`

**Topic** (publish, Once at startup) · `/niryo_robot_vision/camera_intrinsics`  
latched: yes · queue size: 1  
Type: `sensor_msgs/CameraInfo` · audience: clients

Intrinsic matrix and distortion of the camera.

<details><summary>Definition (from the interface file)</summary>

```
std_msgs/Header header
uint32 height
uint32 width
string distortion_model
float64[] D
float64[9] K
float64[9] R
float64[12] P
uint32 binning_x
uint32 binning_y
sensor_msgs/RegionOfInterest roi
```
</details>

### videoStreamParametersStatus

`#vision`

**Topic** (publish, On change) · `/niryo_robot_vision/video_stream_parameters`  
latched: yes · queue size: 2  
Type: `niryo_robot_vision/ImageParameters` · audience: clients

Current brightness, contrast and saturation factors.

<details><summary>Definition (from the interface file)</summary>

```
float64 brightness_factor
float64 contrast_factor
float64 saturation_factor
```
</details>

### enableVideoStreaming

`#vision`

**Service** (server) · `/niryo_robot_vision/start_stop_video_streaming`  
Type: `niryo_robot_msgs/SetBool` · audience: clients

Start (true) or stop (false) the stream.

Example:

```
rosservice call /niryo_robot_vision/start_stop_video_streaming "value: true"
```

<details><summary>Definition (from the interface file)</summary>

```
bool value
---
int32 status
string message
```
</details>

### setVideoSource

`#vision`

**Service** (server) · `/niryo_robot_vision/set_source`  
Type: `niryo_robot_msgs/SetString` · audience: clients

Select the image source: "webcam" or "client" (frames published on ~client_stream).

<details><summary>Definition (from the interface file)</summary>

```
string value
---
int32 status
string message
```
</details>

### setVideoBrightness

`#vision`

**Service** (server) · `/niryo_robot_vision/set_brightness`  
Type: `niryo_robot_vision/SetImageParameter` · audience: clients

Brightness factor of the stream.

<details><summary>Definition (from the interface file)</summary>

```
float64 factor
---
int32 status
string message
```
</details>

### setVideoContrast

`#vision`

**Service** (server) · `/niryo_robot_vision/set_contrast`  
Type: `niryo_robot_vision/SetImageParameter` · audience: clients

Contrast factor of the stream.

<details><summary>Definition (from the interface file)</summary>

```
float64 factor
---
int32 status
string message
```
</details>

### setVideoSaturation

`#vision`

**Service** (server) · `/niryo_robot_vision/set_saturation`  
Type: `niryo_robot_vision/SetImageParameter` · audience: clients

Saturation factor of the stream.

<details><summary>Definition (from the interface file)</summary>

```
float64 factor
---
int32 status
string message
```
</details>

### detectObject

`#vision`

**Service** (server) · `/niryo_robot_vision/obj_detection_rel`  
Type: `niryo_robot_vision/ObjDetection` · audience: clients

Detect an object (shape, color) in the workspace seen by the camera; returns its pose relative to the workspace (x, y in [0, 1], yaw) and the annotated image.

<details><summary>Definition (from the interface file)</summary>

```
string obj_type
string obj_color
float32 workspace_ratio
bool ret_image
---
int32 status

niryo_robot_msgs/ObjectPose obj_pose

string obj_type
string obj_color

sensor_msgs/CompressedImage img
```
</details>

<details><summary>Nested type <code>niryo_robot_msgs/ObjectPose</code></summary>

```
float64 x
float64 y
float64 z

float64 roll
float64 pitch
float64 yaw
```
</details>

### getVisionDebugMarkersImage

`#vision`

**Service** (server) · `/niryo_robot_vision/debug_markers`  
Type: `niryo_robot_vision/DebugMarkers` · audience: clients

Image with the workspace markers drawn.

<details><summary>Definition (from the interface file)</summary>

```
---
int32 status
string message
bool markers_detected
sensor_msgs/CompressedImage img
```
</details>

### getVisionDebugColorImage

`#vision`

**Service** (server) · `/niryo_robot_vision/debug_colors`  
Type: `niryo_robot_vision/DebugColorDetection` · audience: clients

Image thresholded on a color.

<details><summary>Definition (from the interface file)</summary>

```
string color
---
int32 status
string message
sensor_msgs/CompressedImage img
```
</details>

### enableVisionDebugTopics

`#vision` `#debug`

**Service** (server) · `/niryo_robot_vision/debug/activate`  
Type: `niryo_robot_vision/ActivateDebugTopics` · audience: debug, clients

Enable / disable the publication of the debug image topics.

<details><summary>Definition (from the interface file)</summary>

```
niryo_robot_vision/ActiveDebugTopics topics
---
int32 status
string message
```
</details>

<details><summary>Nested type <code>niryo_robot_vision/ActiveDebugTopics</code></summary>

```
bool red_channel
bool green_channel
bool blue_channel
bool any_channel
bool markers
```
</details>

### visionDebugActiveTopicsStatus

`#vision` `#debug`

**Topic** (publish, On change) · `/niryo_robot_vision/debug/active_topics`  
latched: yes · queue size: 1  
Type: `niryo_robot_vision/ActiveDebugTopics` · audience: debug, clients

Debug topics currently enabled.

<details><summary>Definition (from the interface file)</summary>

```
bool red_channel
bool green_channel
bool blue_channel
bool any_channel
bool markers
```
</details>

### visionDebugColorChannelStream

`#vision` `#debug`

**Topic** (publish, 15 Hz when activated) · `/niryo_robot_vision/debug/<red|green|blue|any>_channel`  
latched: no · queue size: 1  
Type: `sensor_msgs/CompressedImage` · audience: debug, clients

Color thresholded image, one topic per color.

<details><summary>Definition (from the interface file)</summary>

```
std_msgs/Header header
string format
uint8[] data
```
</details>

### visionDebugMarkersStream

`#vision` `#debug`

**Topic** (publish, 15 Hz when activated) · `/niryo_robot_vision/debug/markers`  
latched: no · queue size: 1  
Type: `sensor_msgs/CompressedImage` · audience: debug, clients

Image with the detected workspace markers.

<details><summary>Definition (from the interface file)</summary>

```
std_msgs/Header header
string format
uint8[] data
```
</details>

### clientVideoStream

`#vision`

**Topic** (subscribe) · `/niryo_robot_vision/client_stream`  
queue size: 1  
Type: `sensor_msgs/CompressedImage` · audience: clients

Frames from an external client, used when the source is "client". In Gazebo the simulated camera topic is used instead.

<details><summary>Definition (from the interface file)</summary>

```
std_msgs/Header header
string format
uint8[] data
```
</details>

### gazeboCameraStream

`#vision` `#simulation`

**Topic** (subscribe) · `/gazebo_camera/image_raw/compressed`  
queue size: 1  
Type: `sensor_msgs/CompressedImage` · audience: simulation

Camera of the Gazebo simulation.

<details><summary>Definition (from the interface file)</summary>

```
std_msgs/Header header
string format
uint8[] data
```
</details>

## Dependencies

None.
