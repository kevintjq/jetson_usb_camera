<h1 align="center">Jetson USB Camera</h1>

<p align="center">V4L2 格式探测 · Jetson 硬件加速 · ROS 图像发布</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS-1-22314E?style=flat-square" alt="ROS1">
  <img src="https://img.shields.io/badge/C%2B%2B-11-00599C?style=flat-square" alt="C++11">
  <img src="https://img.shields.io/badge/Platform-Linux-555555?style=flat-square" alt="Linux">
  <img src="https://img.shields.io/badge/License-MIT-green?style=flat-square" alt="MIT License">
</p>

<p align="center">
  <a href="#快速开始">快速开始</a> ·
  <a href="#采集配置">采集配置</a> ·
  <a href="#话题与标定">话题与标定</a> ·
  <a href="README_EN.md">English</a></p>

---

通过 GStreamer 采集 USB 摄像头图像，按指定分辨率和帧率自动选择输入格式。优先直接输出，其次尝试 Jetson 硬件加速和软件转换。支持 MJPEG、H.264、H.265、常见原始格式与 8 位 Bayer。

![USB 摄像头经格式选择和帧检查后发布图像与相机信息](docs/architecture-zh.svg)

## 快速开始

在已加载 ROS 1 环境的 Linux 终端中执行。Jetson 硬件加速需要 JetPack 提供的 GStreamer 插件。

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

根据设备支持的模式启动。ROS 包名为 `jetson_gst_camera`，以下示例使用默认的 1080p60。

```bash
roslaunch jetson_gst_camera camera.launch device:=/dev/video0 width:=1920 height:=1080 framerate:=60
```

## 采集配置

在[启动文件](launch/camera.launch)中设置采集模式，或通过同名参数覆盖。节点不会自动降低分辨率或帧率。

| 启动参数 | 默认值 | 说明 |
| --- | --- | --- |
| `device` | `/dev/video0` | 多相机建议用 `/dev/v4l/by-id/` 下的稳定路径 |
| `width` / `height` | `1920` / `1080` | 图像宽高，单位为像素 |
| `framerate` / `framerate_denominator` | `60` / `1` | 59.94 FPS 可设为 `60000` / `1001` |
| `output_encoding` | `bgr8` | 也支持 `rgba8` |

在 [camera.yaml](config/camera.yaml) 中修改话题、坐标系和超时参数，或通过 `config:=/绝对路径/camera.yaml` 加载其他配置。出错、流结束或连续 3 秒没有有效帧时，节点尝试剩余路径。全部失败后等待 2 秒再探测。

## 话题与标定

| 默认话题 | 消息类型 | 内容 |
| --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` | 未压缩图像 |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | 与对应图像共用时间戳和坐标系 |

默认发布未标定信息（`K[0] = 0`）。[camera_info.yaml](config/camera_info.yaml) 仅为模板。使用相机和当前分辨率对应的真实标定文件，将 `camera_info_url` 设为 `file:///绝对路径/camera_info.yaml`。指定文件无法加载时，节点会停止启动。

图像时间由 GStreamer PTS 和管道时钟映射到 ROS 时间，精度取决于驱动。节点丢弃超过 0.5 秒的旧帧和重复或倒序的时间戳。重连后仍要求时间递增，若 ROS 时钟回退，需等待时间追上或重启节点。
