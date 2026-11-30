# round2_perception

目前只监视题目传感器输入，货物检测、OCR、交通标志、视觉障碍投影尚待实现。

- 输入：`/camera/image_raw`、`/camera/camera_info`、`/scan`，使用传感器 QoS。
- 输出：自己的 `/round2/perception/status`，`std_msgs/msg/String` JSON。
- `ever_received` 表示曾收到消息，`fresh` 表示最近一次回调距当前未超过配置的墙钟秒数。
- 消息计数和到达时间只说明传输状态，不证明图像质量、时间戳正确或识别成功。
- 仿真暂停后，数据会逐渐变为不新鲜；状态心跳采用单调时钟，仍持续发布。
- 不发布 `/cargo/detections`、`/board/ocr`、`/road/events` 等尚未实现的裁判输出。

独立启动：`ros2 launch round2_perception perception.launch.py use_sim_time:=true`。
