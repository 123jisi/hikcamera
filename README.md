# 海康工业相机 ROS Noetic 驱动

适用环境：Ubuntu 20.04、ROS Noetic、HIKROBOT MVS SDK。仓库已整理为标准 catkin 工作区：主驱动位于 `src/hik_camera`，原有旧代码位于 `legacy/`，不会参与构建。

在新机器上部署请阅读 [`DEPLOYMENT.md`](DEPLOYMENT.md)。文档包含 MVS 官网安装后的
源码迁移、依赖安装、编译、启动、`rosrun` 实时预览和验收排障流程。

## 1. 安装依赖

先安装海康机器人官网提供的 Linux MVS SDK。默认安装位置应为 `/opt/MVS`；至少确认以下两个文件存在：

```bash
ls /opt/MVS/include/MvCameraControl.h
ls /opt/MVS/lib/64/libMvCameraControl.so
```

如果 SDK 安装在别处，编译时使用 `-DMVS_ROOT=/实际路径`。ROS 依赖可通过以下命令安装：

```bash
sudo apt update
sudo apt install ros-noetic-image-transport ros-noetic-message-generation \
  ros-noetic-message-runtime ros-noetic-rqt-image-view \
  python3-numpy python3-opencv
```

## 2. 编译

在本仓库根目录执行：

```bash
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3
source devel/setup.bash
```

SDK 不在 `/opt/MVS` 时：

```bash
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DMVS_ROOT=/实际的/MVS/目录
```

## 3. 启动相机

连接相机并先用 MVS 客户端确认能找到、能取流。然后执行：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch hik_camera camera.launch
```

默认打开枚举到的第一台相机。生产环境建议指定机身序列号：

```bash
roslaunch hik_camera camera.launch serial_number:=DA1234567
```

启动时可以选择分辨率档位：

```bash
roslaunch hik_camera camera.launch resolution:=1080p
```

可用档位如下：

| `resolution` | 输出尺寸 | 说明 |
| --- | --- | --- |
| `current` | 不修改 | 默认值；保持相机当前设置或 `camera.yaml` 中的 ROI，兼容原有启动行为 |
| `full` | 相机最大尺寸 | 运行时读取相机的 `Width/Height` 最大值；MV-CS050-10GC 为 2448×2048 |
| `1080p` | 1920×1080 | 居中 ROI |
| `720p` | 1280×720 | 居中 ROI |
| `vga` | 640×480 | 居中 ROI |

低于最大尺寸的档位通过相机的 ROI 功能裁剪传感器中央区域，不会缩放整幅画面，因此
视野会变小。驱动会在开始取流前读取相机报告的范围和步进并校验档位；若当前型号不
支持所选尺寸，节点会给出错误并停止，不会悄悄使用错误分辨率。显式 `resolution`
档位在 `camera.yaml` 加载后应用，因此会覆盖其中的 `Width`、`Height`、`OffsetX` 和
`OffsetY`；使用默认的 `current` 则不会覆盖。

也可以修改命名空间和 TF frame：

```bash
roslaunch hik_camera camera.launch \
  camera_name:=front_camera \
  serial_number:=DA1234567 \
  frame_id:=front_camera_optical_frame
```

默认接口：

| 类型 | 名称 | 说明 |
| --- | --- | --- |
| Topic | `/industrial_camera/image_raw` | `sensor_msgs/Image` 图像 |
| Topic | `/industrial_camera/camera_info` | 图像尺寸等信息；标定矩阵目前为空 |
| Topic | `/industrial_camera/frame_info` | 带 MVS 帧号、曝光、增益等扩展信息 |
| Service | `/industrial_camera/get_*_value` | 按类型读取 GenICam 参数 |
| Service | `/industrial_camera/set_*_value` | 按类型设置 GenICam 参数 |
| Service | `/industrial_camera/execute_command` | 执行 GenICam Command 节点 |

检查和查看图像：

```bash
rostopic hz /industrial_camera/image_raw
rosrun hik_camera industry_camera_preview
```

预览窗口默认订阅 `/industrial_camera/image_raw`，显示分辨率、编码、帧率和帧序号；
按 `q` 或 `Esc` 退出。预览是独立进程，关闭窗口不会停止相机驱动。程序默认将
大图等比例缩放到不超过 1280×720，仅影响显示，不改变 ROS 中的原始图像。

预览其他话题或调整最大显示尺寸：

```bash
rosrun hik_camera industry_camera_preview _image_topic:=/front_camera/image_raw
rosrun hik_camera industry_camera_preview _max_width:=1920 _max_height:=1080
```

也可以使用 ROS 话题重映射：

```bash
rosrun hik_camera industry_camera_preview \
  /industrial_camera/image_raw:=/front_camera/image_raw
```

注意：`_image_topic` 是节点私有参数，优先推荐第一种写法。预览节点支持驱动发布的
`mono8` 和 `rgb8`，也兼容常见的 `8UC1` 和 `bgr8`。它直接读取 ROS 图像数据，
不依赖 `cv_bridge`，也不会把 OpenCV 重新引入相机驱动进程。

## 4. 配置曝光、增益和触发

编辑 `src/hik_camera/config/camera.yaml`。`camera_parameters` 是有序列表，节点会在打开相机后、开始取流前依次写入：

```yaml
camera_parameters:
  - {name: TriggerMode, value: "Off"}
  - {name: PixelFormat, value: "Mono8"}
  - {name: ExposureAuto, value: "Off"}
  - {name: ExposureTime, value: 1000.0}
  - {name: GainAuto, value: "Off"}
  - {name: Gain, value: 0.0}
```

不同型号支持的节点、枚举名和范围不同。不支持或不可写的项会打印警告并跳过；建议先在 MVS 客户端中验证参数。

运行时读取或修改参数示例：

```bash
rosservice call /industrial_camera/get_float_value "str_key: 'ExposureTime'"
rosservice call /industrial_camera/set_float_value "str_key: 'ExposureTime'
value: 2000.0"
rosservice call /industrial_camera/set_enum_value "str_key: 'TriggerMode'
strvalue: 'Off'"
```

## 5. 多相机

每台相机必须使用不同的 `camera_name` 和 `serial_number`。可新建一个 launch 文件并两次 include：

```xml
<launch>
  <include file="$(find hik_camera)/launch/camera.launch">
    <arg name="camera_name" value="camera_0" />
    <arg name="serial_number" value="SERIAL_0" />
  </include>
  <include file="$(find hik_camera)/launch/camera.launch">
    <arg name="camera_name" value="camera_1" />
    <arg name="serial_number" value="SERIAL_1" />
  </include>
</launch>
```

## 6. 当前没有插相机时

这是正常的：实际执行 `roslaunch` 后，驱动会输出 `No devices found`，随后节点退出。此时仍可只验证 launch 文件解析和节点名称：

```bash
source /opt/ros/noetic/setup.bash
export ROS_PACKAGE_PATH="$PWD/src:$ROS_PACKAGE_PATH"
roslaunch hik_camera camera.launch --nodes
```

预期输出 `/industrial_camera/driver`。等 SDK 安装且相机接入后再完成取流验证。

## 常见问题

- `HIKROBOT MVS SDK not found`：SDK 未安装、架构不匹配，或需要传 `-DMVS_ROOT=...`。
- catkin 使用了 Miniconda/Anaconda 的 Python：按上面的命令显式传入 `-DPYTHON_EXECUTABLE=/usr/bin/python3`。
- `No devices found`：先检查 MVS 客户端；GigE 相机要保证网卡与相机同网段，USB 相机要确认 SDK 安装的 udev 规则已生效。
- 找到相机但打不开：关闭正在独占相机的 MVS 客户端，再启动 ROS 节点。
- 参数设置失败：相机不支持该节点、值超出范围，或参数在当前采集/触发状态下不可写。
- 有 topic 但没图：检查 `rostopic hz`、曝光和触发模式；外触发开启但没有触发信号时不会出图。
