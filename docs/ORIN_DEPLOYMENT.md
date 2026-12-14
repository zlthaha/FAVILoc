# Jetson Orin 部署说明

本分支面向 ROS 2 Humble、ARM64 和 TensorRT 10。依赖与构建步骤见[安装指南](INSTALL.md)。

## 构建与资源

- 让 OpenCV 与 `cv_bridge` 使用相同的 ABI。若系统包与自编译的 OpenCV 不兼容，请重新构建匹配版本并加载对应工作区。
- 建议逐包构建，限制编译并发数。可用[资源保护工具](../tools/README.md#build-with-resource-reserves)设置可用内存与磁盘空间下限。
- 按[推理说明](../tools/orin_inference/README.md)在目标设备上构建 TensorRT 引擎。不要复用其他架构的引擎。

## 数据与回放

1. 设置 `FAVILOC_ROOT` 并检查序列的五份[配置文件](../config/README.md)。确认相机标定、IMU 话题、地图原点、模型和地图库一致。
2. 用 `ros2 bag info /path/to/bag` 检查消息类型及时间范围。Humble 若提示 `bad conversion`，检查 metadata 中的 QoS 字段是否兼容当前 rosbag2，保留输入数据原件。
3. 周至序列使用 `/left_camera/image/compressed` 和 `/imu/data_raw`。运行时检查图像解码、消息时间戳和仿真时钟。使用 GNSS 辅助初始化的数据集还需提供相应的 ROS 2 消息和适配器。
4. 按[快速开始](../README.md#quick-start)执行 1× 回放，等待异步任务处理完成。检查消息计数、VIO 重启、全局初始化和末端轨迹覆盖，再按[评估协议](REPRODUCIBILITY.md)评分。消息链路正常不等于定位精度达标。

ROS 1 的批处理脚本不能直接用于 ROS 2。周至回放工具见[工具说明](../tools/README.md)。
