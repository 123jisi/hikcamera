# hik_camera

ROS Noetic 海康机器人（HIKROBOT）工业相机驱动包。默认入口：

```bash
roslaunch hik_camera camera.launch
```

完整的安装、编译、参数和多相机说明见仓库根目录的 `README.md`。

相机驱动启动后，可在另一个终端运行独立预览节点：

```bash
rosrun hik_camera industry_camera_preview
```

按 `q` 或 `Esc` 关闭预览。默认订阅 `/industrial_camera/image_raw`。
