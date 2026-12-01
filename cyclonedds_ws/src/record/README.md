# Go2 前置相机录像：官方 SDK 独立拉流 + GStreamer MJPEG 录像

`VideoClient` 与 rclpy 不在同一进程中创建 CycloneDDS 参与者，避开此前 rclpy 直连
`/api/videohub/request` 收不到回复、混用 SDK 时崩溃（`free(): invalid pointer`）
的问题。独立 C++ 进程通过 stdout 传输「长度前缀 + 完整 JPEG」帧流，Python 节点负责
截图和 GStreamer 录像，**不需要 H.264 编码器**。

## 构建

SDK 默认位置为 `~/unitree_sdk2-main`，可用 CMake 变量 `UNITREE_SDK_ROOT` 改写。
在仓库根目录执行（会同时编译 C++ 拉流程序）：

```bash
source /opt/ros/humble/setup.bash && colcon build --base-paths cyclonedds_ws/src --packages-select record --cmake-args -DUNITREE_SDK_ROOT=$HOME/unitree_sdk2-main
```

单独构建 SDK 拉流程序（调试用，可选）：

```bash
cmake -S cyclonedds_ws/src/record/sdk_frame_source -B /tmp/go2-record-sdk-build -DUNITREE_SDK_ROOT=$HOME/unitree_sdk2-main
```

```bash
cmake --build /tmp/go2-record-sdk-build -j2
```

安装后的 `lib/record/go2_frame_source` 会被节点自动找到；也可以用
`GO2_FRAME_SOURCE=/绝对路径/go2_frame_source` 指定其他构建产物。注意：官方示例
`go2_video_client` 会循环写 JPG 文件，**不能**作为本节点的帧源。

## 运行

```bash
source /opt/ros/humble/setup.bash && source cyclonedds_ws/install/setup.bash && ros2 run record record_node --ros-args -p network_interface:=enp130s0
```

在运行终端按 **回车** 截图，按 **r + 回车** 开始/停止录像，按 **q + 回车** 或
**Ctrl+C** 退出。退出时会发送 GStreamer EOS，写完 AVI 索引后才结束进程。

- 截图：`~/go2_frames/*.jpg`（约 134 KB，1920×1080）
- 录像：`~/go2_videos/record_*.avi`，MJPG 编码、无音轨，可拖动进度条
- 默认 DDS 域 0；`network_interface` 默认空字符串，由 SDK 自动选网卡
- 默认请求间隔约 0.33 秒（`request_fps:=3.0`）、请求超时 3 秒；真机实测约 3 fps
- AVI 以 `request_fps` 作为名义帧率，另写每帧 PTS 保持实际时长（`gst-discoverer`
  显示的时长与实际录像时长一致）
- 拉流子进程异常退出时节点会记录错误并自行退出，不会假运行
- 子进程环境会移除父进程的 `LD_LIBRARY_PATH`：工作区自带的 CycloneDDS 与 SDK
  随附版本 ABI 不兼容，混用会导致 `free(): invalid pointer`

可用 ROS 参数：

```bash
ros2 run record record_node --ros-args -p save_dir:=$HOME/go2_frames -p video_dir:=$HOME/go2_videos -p request_fps:=3.0 -p request_timeout:=3.0 -p network_interface:=enp130s0
```

## 系统依赖

```bash
sudo apt install cmake g++ python3-gi gir1.2-gstreamer-1.0 gir1.2-gst-plugins-base-1.0 gstreamer1.0-plugins-base gstreamer1.0-plugins-good
```

SDK 从 `UNITREE_SDK_ROOT` 的 `include/`、`lib/<架构>/` 和 `thirdparty/` 加载。
Python 使用系统 `python3-gi`，**不要在 venv 中运行**（除非 venv 可以访问系统包）。
无需 `libgstreamer*-dev`、ffmpeg、OpenCV 或 H.264 插件。

## 验证录像

```bash
gst-discoverer-1.0 $HOME/go2_videos/record_YYYYMMDD_HHMMSS.avi
```

应看到 `video/mjpeg`、1920×1080、名义 3 fps，时长与实际录像时长一致。播放：

```bash
gst-launch-1.0 playbin uri=file://$HOME/go2_videos/record_YYYYMMDD_HHMMSS.avi
```

若提示无相机帧，先确认网线连接、本机地址在 `192.168.123.0/24`，再查看 SDK
错误日志。`q`/Ctrl+C 停止后，SDK 子进程会由节点负责回收。
