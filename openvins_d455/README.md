# Orin NX / OpenVINS D455 单独台架

仅供静态、手持或回放实验。无解锁、控制或飞控桥接，不连接 PX4。
不加载 Isaac ROS 或 V2 工作区；只复用本机固定的 Docker 基础镜像。
不要同时运行其他相机程序。原工程与本工程不能同时占用 D455。

## 启动

在开发板运行：

    cd /home/LOCAL_USER/workspaces/openvins_d455
    bash scripts/bench.sh

保持相机静止并朝向有纹理的场景，待初始化。Ctrl+C 退出。如断线：
`docker stop -t 10 ov-d455-bench`。仅驱动测试：`bash scripts/bench.sh camera`。
容器隔离网络、ROS_DOMAIN_ID=84，只读挂载 /ov。另开 SSH 会话查看：

    docker exec ov-d455-bench bash -c 'source /opt/ros/humble/setup.bash && ros2 topic list --no-daemon'
    docker exec ov-d455-bench bash -c 'source /opt/ros/humble/setup.bash && ros2 topic hz /openvins/odomimu'

/openvins/poseimu 为视觉更新位姿；/openvins/odomimu 为 IMU 传播输出。
参考系是 global，子坐标系 imu（不是 camera_link 或飞机机体）。
比较算法前须对齐坐标与时间基准。台架未连接 V2 健康监控。

## 可复现性

源码 https://github.com/rpng/open_vins （master 快照，包版本 2.7.0）。
只提取 ov_core、ov_init、ov_msckf、config/rs_d455、LICENSE、ReadMe.md。
完整下载 SHA256 a3583dc129b1d3bb61477077317333c40dc9c6676896325efa19424f990218b3
板上 openvins_src_bench.tgz SHA256 c18d86db2e81d8421770176c3198f183ef06bd4fbf15f845074a88c2d33d40c7
源码在 src/open_vins-master，使用 bash scripts/build.sh 可增量重建。
组件包提供的 rs_d455 示例为彩色单目；本部署只使用 /ov/config/estimator_config.yaml。

## 环境注意事项

本镜像有两套 Boost。默认 CMake 找到 1.74，但 /usr/include/boost 是 1.80。
scripts/build.sh 指定 /usr/lib/cmake/Boost-1.80.0，避免 find_parent_path_size 未定义。
本机 RealSense 驱动启用了 CUDA；即便 OpenVINS 本身用 CPU，也需在运行时指定
--runtime nvidia。只有图像话题而无数据时，先检查日志中的 rscuda 和 USB 告警。
Linux USB serial 对应 ASIC，RealSense ROS serial_no 要使用 SDK 的相机编号。

单独检查相机：bash scripts/bench.sh camera。另一个 SSH 终端执行：

    docker exec ov-d455-bench bash -c 'source /opt/ros/humble/setup.bash && ros2 topic hz /camera/infra1/image_rect_raw'
    docker exec ov-d455-bench bash -c 'source /opt/ros/humble/setup.bash && ros2 topic hz /camera/imu'

关闭相机测试后再启动 VIO。图像话题应为 mono8、RELIABLE，IMU 使用传感器 QoS。

## 校准边界

仅匹配相机 LOCAL_SDK_SERIAL / ASIC LOCAL_ASIC_SERIAL；640×360 30 Hz 红外矫正图、200 Hz 合并 IMU。
T_imu_cam 为 SDK 红外光学系至陀螺仪光学系，不是飞机安装外参。
固定内外参、零时间偏移初值，未做独立时延或 Allan 标定。IMU 噪声沿用上游示例。
静止初始化允许启动阶段零速更新，运动后不持续施加。未验证动态精度、重定位或飞行安全。
