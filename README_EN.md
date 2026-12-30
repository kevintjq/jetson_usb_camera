<h1 align="center">Jetson USB Camera</h1>

<p align="center">V4L2 format detection · Jetson acceleration · ROS image publishing</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS-1-22314E?style=flat-square" alt="ROS1">
  <img src="https://img.shields.io/badge/C%2B%2B-11-00599C?style=flat-square" alt="C++11">
  <img src="https://img.shields.io/badge/Platform-Linux-555555?style=flat-square" alt="Linux">
  <img src="https://img.shields.io/badge/License-MIT-green?style=flat-square" alt="MIT License">
</p>

<p align="center">
  <a href="#quick-start">Quick start</a> ·
  <a href="#capture-settings">Capture settings</a> ·
  <a href="#topics-and-calibration">Topics and calibration</a> ·
  <a href="README.md">简体中文</a></p>

---

Capture USB camera images through GStreamer. The driver selects an input format at the requested resolution and frame rate, preferring direct output, then Jetson acceleration and software conversion. It supports MJPEG, H.264, H.265, common raw formats and 8-bit Bayer.

![Camera capture, frame checks and ROS output](docs/architecture-en.svg)

## Quick start

Run in a Linux shell with ROS 1 sourced. Hardware acceleration requires the GStreamer plugins supplied by JetPack.

```bash
sudo apt install ros-${ROS_DISTRO}-camera-info-manager pkg-config v4l-utils \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-{base,good,bad} gstreamer1.0-libav
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/kevintjq/jetson_usb_camera.git
cd ..
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
v4l2-ctl -d /dev/video0 --list-formats-ext
```

Choose a mode listed by the device. The ROS package is `jetson_gst_camera`. This example uses the default 1080p60 mode.

```bash
roslaunch jetson_gst_camera camera.launch device:=/dev/video0 width:=1920 height:=1080 framerate:=60
```

## Capture settings

Set the capture mode in the [launch file](launch/camera.launch) or override the arguments below. The node keeps the requested resolution and frame rate even when trying another path.

| Launch argument | Default | Description |
| --- | --- | --- |
| `device` | `/dev/video0` | Prefer a stable path under `/dev/v4l/by-id/` for multiple cameras |
| `width` / `height` | `1920` / `1080` | Image dimensions in pixels |
| `framerate` / `framerate_denominator` | `60` / `1` | Use `60000` / `1001` for approximately 59.94 FPS |
| `output_encoding` | `bgr8` | Also supports `rgba8` |

Edit [camera.yaml](config/camera.yaml) for topics, frame ID and timeouts, or pass `config:=/absolute/path/camera.yaml`. On error, end of stream or 3 seconds without a usable frame, the node tries the remaining paths. Once all fail, it waits 2 seconds before probing again.

## Topics and calibration

| Default topic | Message type | Contents |
| --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` | Uncompressed image |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | Same timestamp and frame ID as the corresponding image |

The default camera is uncalibrated (`K[0] = 0`). The bundled [camera_info.yaml](config/camera_info.yaml) is a template. Set `camera_info_url` to a real calibration for the camera and resolution, such as `file:///absolute/path/camera_info.yaml`. Startup fails if the specified calibration cannot be loaded.

The driver maps GStreamer PTS and pipeline clock readings to ROS time. Accuracy depends on the source driver. It drops frames older than 0.5 seconds and rejects duplicate or decreasing timestamps across reconnects. If the ROS clock jumps backward, wait for it to catch up or restart the node.
