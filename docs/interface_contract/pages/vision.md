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
Type: [`sensor_msgs/CompressedImage`](types.md#sensor_msgscompressedimage) · audience: clients

JPEG frames of the camera.

### videoStreamActiveStatus

`#vision`

**Topic** (publish, 2 Hz) · `/niryo_robot_vision/video_stream_is_active`  
latched: no · queue size: 2  
Type: [`std_msgs/Bool`](types.md#std_msgsbool) · audience: clients

True while frames are received from the source.

### cameraIntrinsicsStatus

`#vision`

**Topic** (publish, Once at startup) · `/niryo_robot_vision/camera_intrinsics`  
latched: yes · queue size: 1  
Type: [`sensor_msgs/CameraInfo`](types.md#sensor_msgscamerainfo) · audience: clients

Intrinsic matrix and distortion of the camera.

### videoStreamParametersStatus

`#vision`

**Topic** (publish, On change) · `/niryo_robot_vision/video_stream_parameters`  
latched: yes · queue size: 2  
Type: [`niryo_robot_vision/ImageParameters`](types.md#niryo_robot_visionimageparameters) · audience: clients

Current brightness, contrast and saturation factors.

### enableVideoStreaming

`#vision`

**Service** (server) · `/niryo_robot_vision/start_stop_video_streaming`  
Type: [`niryo_robot_msgs/SetBool`](types.md#niryo_robot_msgssetbool) · audience: clients

Start (true) or stop (false) the stream.

Example:

```
rosservice call /niryo_robot_vision/start_stop_video_streaming "value: true"
```

### setVideoSource

`#vision`

**Service** (server) · `/niryo_robot_vision/set_source`  
Type: [`niryo_robot_msgs/SetString`](types.md#niryo_robot_msgssetstring) · audience: clients

Select the image source: "webcam" or "client" (frames published on ~client_stream).

### setVideoBrightness

`#vision`

**Service** (server) · `/niryo_robot_vision/set_brightness`  
Type: [`niryo_robot_vision/SetImageParameter`](types.md#niryo_robot_visionsetimageparameter) · audience: clients

Brightness factor of the stream.

### setVideoContrast

`#vision`

**Service** (server) · `/niryo_robot_vision/set_contrast`  
Type: [`niryo_robot_vision/SetImageParameter`](types.md#niryo_robot_visionsetimageparameter) · audience: clients

Contrast factor of the stream.

### setVideoSaturation

`#vision`

**Service** (server) · `/niryo_robot_vision/set_saturation`  
Type: [`niryo_robot_vision/SetImageParameter`](types.md#niryo_robot_visionsetimageparameter) · audience: clients

Saturation factor of the stream.

### detectObject

`#vision`

**Service** (server) · `/niryo_robot_vision/obj_detection_rel`  
Type: [`niryo_robot_vision/ObjDetection`](types.md#niryo_robot_visionobjdetection) · audience: clients

Detect an object (shape, color) in the workspace seen by the camera; returns its pose relative to the workspace (x, y in [0, 1], yaw) and the annotated image.

### getVisionDebugMarkersImage

`#vision`

**Service** (server) · `/niryo_robot_vision/debug_markers`  
Type: [`niryo_robot_vision/DebugMarkers`](types.md#niryo_robot_visiondebugmarkers) · audience: clients

Image with the workspace markers drawn.

### getVisionDebugColorImage

`#vision`

**Service** (server) · `/niryo_robot_vision/debug_colors`  
Type: [`niryo_robot_vision/DebugColorDetection`](types.md#niryo_robot_visiondebugcolordetection) · audience: clients

Image thresholded on a color.

### enableVisionDebugTopics

`#vision` `#debug`

**Service** (server) · `/niryo_robot_vision/debug/activate`  
Type: [`niryo_robot_vision/ActivateDebugTopics`](types.md#niryo_robot_visionactivatedebugtopics) · audience: debug, clients

Enable / disable the publication of the debug image topics.

### visionDebugActiveTopicsStatus

`#vision` `#debug`

**Topic** (publish, On change) · `/niryo_robot_vision/debug/active_topics`  
latched: yes · queue size: 1  
Type: [`niryo_robot_vision/ActiveDebugTopics`](types.md#niryo_robot_visionactivedebugtopics) · audience: debug, clients

Debug topics currently enabled.

### visionDebugColorChannelStream

`#vision` `#debug`

**Topic** (publish, 15 Hz when activated) · `/niryo_robot_vision/debug/<red|green|blue|any>_channel`  
latched: no · queue size: 1  
Type: [`sensor_msgs/CompressedImage`](types.md#sensor_msgscompressedimage) · audience: debug, clients

Color thresholded image, one topic per color.

### visionDebugMarkersStream

`#vision` `#debug`

**Topic** (publish, 15 Hz when activated) · `/niryo_robot_vision/debug/markers`  
latched: no · queue size: 1  
Type: [`sensor_msgs/CompressedImage`](types.md#sensor_msgscompressedimage) · audience: debug, clients

Image with the detected workspace markers.

### clientVideoStream

`#vision`

**Topic** (subscribe) · `/niryo_robot_vision/client_stream`  
queue size: 1  
Type: [`sensor_msgs/CompressedImage`](types.md#sensor_msgscompressedimage) · audience: clients

Frames from an external client, used when the source is "client". In Gazebo the simulated camera topic is used instead.

### gazeboCameraStream

`#vision` `#simulation`

**Topic** (subscribe) · `/gazebo_camera/image_raw/compressed`  
queue size: 1  
Type: [`sensor_msgs/CompressedImage`](types.md#sensor_msgscompressedimage) · audience: simulation

Camera of the Gazebo simulation.

## Dependencies

None.
