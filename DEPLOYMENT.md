# 海康工业相机 ROS 迁移部署手册

本文用于将本仓库部署到一台新的相机主机。适用环境：

- Ubuntu 20.04
- ROS Noetic
- HIKROBOT（海康机器人）工业相机
- x86_64 工控机或 NVIDIA Jetson/Orin aarch64

部署原则很简单：**目标机先独立安装官方 MVS SDK，并确认官方客户端可以取流；然后
复制本仓库、安装 ROS 依赖并重新编译，即可启动驱动和预览。** MVS SDK 不包含在本
仓库中，必须根据目标机架构从海康机器人官网下载并安装。

## 快速部署（MVS 已正确安装）

目标机已经安装 ROS Noetic 和对应架构的官方 MVS，并且源码已经位于
`/data/hikcamera` 时，可直接执行：

```bash
cd /data/hikcamera
source /opt/ros/noetic/setup.bash

sudo apt update
sudo apt install -y python3-numpy python3-opencv python3-rosdep
rosdep install --from-paths src --ignore-src -r -y

catkin_make \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo
source devel/setup.bash

roslaunch hik_camera camera.launch
```

驱动启动后，在另一个同样执行过两个 `source` 命令的终端预览：

```bash
rosrun hik_camera industry_camera_preview
```

首次部署、不同 CPU 架构迁移或遇到问题时，请按后续章节完整检查。

## 1. 部署后的接口

默认启动命令：

```bash
roslaunch hik_camera camera.launch
```

需要在启动时指定分辨率时，可传入 `resolution` 档位：

```bash
roslaunch hik_camera camera.launch resolution:=1080p
```

支持 `current`（默认，不修改）、`full`（相机最大尺寸）、`1080p`（1920×1080）、
`720p`（1280×720）和 `vga`（640×480）。除 `current` 外均在停止取流阶段设置相机
ROI；小尺寸是居中裁剪而非缩放，所选档位不符合相机范围或步进时节点会停止并报错。

默认 ROS 接口：

| 类型 | 名称 |
| --- | --- |
| 驱动节点 | `/industrial_camera/driver` |
| 原始图像 | `/industrial_camera/image_raw` |
| 相机信息 | `/industrial_camera/camera_info` |
| 扩展帧信息 | `/industrial_camera/frame_info` |
| TF frame | `industrial_camera_optical_frame` |

实时预览命令：

```bash
rosrun hik_camera industry_camera_preview
```

## 2. 目标机准备

先确认系统和 CPU 架构：

```bash
lsb_release -a
uname -m
```

预期系统为 Ubuntu 20.04。常见架构输出：

- 普通工控机：`x86_64`
- Jetson/Orin：`aarch64`

确认 ROS Noetic 已安装：

```bash
source /opt/ros/noetic/setup.bash
rosversion -d
```

预期输出：

```text
noetic
```

如果 `/opt/ros/noetic` 不存在，请先按照 ROS 官方方式安装 ROS Noetic，再继续本文。

## 3. 从官网安装 MVS

### 3.1 下载正确的安装包

访问海康机器人（HIKROBOT）官方网站，在下载中心获取 Linux 版 MVS。下载时必须选择
与目标机一致的 CPU 架构：

- x86_64 工控机选择 64 位 x86 Linux 包；
- Jetson/Orin 选择 ARM64/aarch64 Linux 包。

不要把其他机器上的 `/opt/MVS` 直接复制过来，也不要在 x86 和 aarch64 之间混用 SDK。
按照官方安装包内的说明完成安装；若安装程序要求重启或重新插拔相机，应照做。

### 3.2 检查 SDK 文件

默认安装路径是 `/opt/MVS`。先检查头文件：

```bash
ls -l /opt/MVS/include/MvCameraControl.h
```

x86_64 检查动态库：

```bash
ls -l /opt/MVS/lib/64/libMvCameraControl.so
```

Jetson/Orin aarch64 检查动态库：

```bash
ls -l /opt/MVS/lib/aarch64/libMvCameraControl.so
```

如果 MVS 安装在其他位置，记住安装根目录，编译时通过 `-DMVS_ROOT` 指定。

### 3.3 用官方客户端验证相机

在编译 ROS 驱动之前，先打开 MVS 官方客户端并确认：

1. 能枚举到相机；
2. 能打开相机；
3. 能看到实时画面；
4. 能读到相机序列号；
5. 曝光、增益和像素格式可以正常设置。

GigE 相机还应确认相机与网卡处于同一网段；USB 相机应确认官方安装程序提供的设备
权限规则已经生效。

验证完成后，**必须停止取流并退出 MVS 客户端**。相机通常只能被一个程序独占打开，
客户端未关闭时 ROS 驱动可能找到相机却无法打开。

## 4. 迁移本仓库

### 4.1 在原机器打包

只迁移源码和配置，不要迁移 `build/`、`devel/`、`install/`。这些目录包含原机器的
绝对路径和架构相关产物，必须在目标机重新生成。

在 `hikcamera` 的上级目录执行：

```bash
tar \
  --exclude='hikcamera/build' \
  --exclude='hikcamera/devel' \
  --exclude='hikcamera/install' \
  -czf hikcamera_ros.tar.gz hikcamera
```

通过 U 盘、局域网或 `scp` 将 `hikcamera_ros.tar.gz` 复制到目标机。例如部署到
`/data/hikcamera`：

```bash
sudo mkdir -p /data
sudo chown "$USER:$USER" /data
tar -xzf hikcamera_ros.tar.gz -C /data
cd /data/hikcamera
```

如果使用 Git 管理源码，也可以直接在目标机克隆仓库，同样不要复制其他机器生成的
Catkin 构建目录。

### 4.2 检查工作区结构

```bash
cd /data/hikcamera
ls src/hik_camera/package.xml
ls src/hik_camera/launch/camera.launch
ls src/hik_camera/scripts/industry_camera_preview
```

三个文件都能找到后再继续。

## 5. 安装 ROS 和预览依赖

```bash
sudo apt update
sudo apt install -y \
  python3-numpy \
  python3-opencv \
  python3-rosdep \
  ros-noetic-message-generation \
  ros-noetic-message-runtime \
  ros-noetic-roscpp \
  ros-noetic-rospy \
  ros-noetic-sensor-msgs \
  ros-noetic-std-msgs
```

如果这台机器从未初始化过 rosdep，执行一次：

```bash
sudo rosdep init
rosdep update
```

如果 `sudo rosdep init` 提示已经存在 sources list，说明已经初始化，可直接继续。

使用 rosdep 再检查一次工作区依赖：

```bash
cd /data/hikcamera
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

MVS 是厂商 SDK，不由 rosdep 安装；它应已经在第 3 节手动安装完成。

## 6. 编译工作区

### 6.1 MVS 安装在 `/opt/MVS`

```bash
cd /data/hikcamera
source /opt/ros/noetic/setup.bash
catkin_make \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo
source devel/setup.bash
```

必须显式使用 `/usr/bin/python3`，避免 Miniconda/Anaconda 的 Python 抢占 Catkin，导致
Noetic 找不到系统 `empy`、ROS Python 包或 NumPy。

### 6.2 MVS 安装在自定义目录

假设 MVS 根目录为 `/opt/vendor/MVS`：

```bash
cd /data/hikcamera
source /opt/ros/noetic/setup.bash
catkin_make \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DMVS_ROOT=/opt/vendor/MVS
source devel/setup.bash
```

### 6.3 检查编译结果

```bash
ls -l devel/lib/hik_camera/hik_camera_node
ls -l devel/lib/hik_camera/industry_camera_preview
ldd devel/lib/hik_camera/hik_camera_node | grep -E 'MvCamera|not found'
```

`libMvCameraControl.so` 应指向目标机实际的 MVS 库，输出中不应出现 `not found`。

## 7. 启动相机和实时预览

### 7.1 启动 ROS 驱动

终端 1：

```bash
cd /data/hikcamera
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch hik_camera camera.launch
```

正常情况下日志中会出现：

```text
Camera is streaming: image_raw, camera_info, frame_info
```

默认打开枚举到的第一台相机。正式部署建议固定序列号：

```bash
roslaunch hik_camera camera.launch serial_number:=DA9850257
```

将示例序列号替换为 MVS 官方客户端中读取到的实际序列号。

### 7.2 使用 rosrun 预览

保持驱动运行，打开终端 2：

```bash
cd /data/hikcamera
source /opt/ros/noetic/setup.bash
source devel/setup.bash
rosrun hik_camera industry_camera_preview
```

预览节点默认订阅 `/industrial_camera/image_raw`，并显示分辨率、编码、帧率和帧序号。
按 `q` 或 `Esc` 关闭预览；关闭预览不会停止相机驱动。

预览其他命名空间的相机：

```bash
rosrun hik_camera industry_camera_preview \
  _image_topic:=/front_camera/image_raw
```

调整最大显示尺寸：

```bash
rosrun hik_camera industry_camera_preview \
  _max_width:=1920 _max_height:=1080
```

预览需要图形桌面和有效的 `DISPLAY`。通过 SSH 远程部署且没有图形转发时，可以正常
运行驱动和发布 ROS 图像，但无法在远端弹出预览窗口。

## 8. 部署验收

驱动运行时，在另一个已加载工作区环境的终端执行：

```bash
cd /data/hikcamera
source /opt/ros/noetic/setup.bash
source devel/setup.bash

rosnode list
rostopic info /industrial_camera/image_raw
rostopic hz /industrial_camera/image_raw
rostopic echo -n 1 /industrial_camera/image_raw/header
rostopic echo -n 1 /industrial_camera/camera_info
```

至少确认：

- 存在 `/industrial_camera/driver`；
- `/industrial_camera/image_raw` 持续发布；
- 图像帧率符合现场要求；
- `frame_id` 为 `industrial_camera_optical_frame`；
- `industry_camera_preview` 能显示实时画面；
- 关闭预览后驱动仍持续发布图像。

## 9. 常见故障

### 9.1 `HIKROBOT MVS SDK not found`

目标机未安装 MVS、安装包架构错误、安装路径不是 `/opt/MVS`，或没有传入正确的
`-DMVS_ROOT`。按第 3 节检查头文件和对应架构的动态库。

### 9.2 `libMvCameraControl.so => not found`

MVS 动态库没有被系统动态加载器找到。优先重新检查官方 MVS 安装是否完整，并按照
官方安装说明配置运行环境。修复后重新运行 `ldd`，不要把其他 CPU 架构的库复制过来。

### 9.3 Catkin 找不到 `empy` 或 ROS Python 模块

通常是 Conda Python 抢占。清理本次构建产物后，重新使用系统 Python 编译：

```bash
cd /data/hikcamera
rm -rf build devel
source /opt/ros/noetic/setup.bash
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3
source devel/setup.bash
```

这里只删除当前工作区自动生成的 `build/` 和 `devel/`，不会删除源码。

### 9.4 `No devices found`

- 先用 MVS 官方客户端确认能枚举相机；
- GigE 相机检查网卡和相机是否同网段；
- USB 相机重新插拔，并检查 MVS 安装的设备权限规则；
- 检查网线、USB 线和相机供电。

### 9.5 找到相机但无法打开

关闭 MVS 官方客户端以及其他可能占用相机的进程，再重新启动 ROS 驱动。

### 9.6 有 Topic 但没有图像

```bash
rostopic hz /industrial_camera/image_raw
```

如果没有帧，检查触发模式、曝光和相机参数。外触发模式已经开启但现场没有触发信号时，
相机不会输出图像。默认配置使用 `TriggerMode: Off`。

### 9.7 预览窗口无法打开

确认目标机安装了 `python3-opencv`，当前会话有图形桌面，并且 `DISPLAY` 有效：

```bash
echo "$DISPLAY"
/usr/bin/python3 -c "import cv2, numpy, rospy; print(cv2.__version__)"
```

驱动进程不依赖 OpenCV。即使预览无法启动，也可以通过 `rostopic hz` 判断 ROS 图像是否
仍在正常发布。

## 10. 迁移注意事项

- MVS 必须在每台目标机上从官网下载并安装，不能随本仓库分发；
- x86_64 与 aarch64 的 MVS 库和 Catkin 构建产物不能混用；
- 不要迁移 `build/`、`devel/`、`install/`，目标机必须重新编译；
- 工业相机默认保持 `/industrial_camera/*`，不要改回 Orbbec 使用的 `/camera/*`；
- 多台工业相机必须配置不同的 `camera_name`、`serial_number` 和 `frame_id`；
- MVS 客户端和 ROS 驱动不要同时占用同一台相机；
- 预览是独立 ROS 进程，生产服务只需要图像 Topic 时可以不启动预览。
