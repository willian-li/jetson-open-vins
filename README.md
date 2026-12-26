# Jetson OpenVINS → PX4 室内视觉定位

Orin NX、D455、ROS 2 Humble、PX4 1.15.2。这里保存的是 89 号飞行测试对应的工程快照，**不是经过飞行安全验证的发行版**。默认分支的导入历史是按现存文件和备份重建的，不是原始开发时间线。

## 从哪里看改动

- [提交列表](https://github.com/willian-li/jetson-open-vins/commits/openvins/flight-89/)：按功能分组，点开一条提交查看逐行修改。
- [比较冷启动修改前和当前基线](https://github.com/willian-li/jetson-open-vins/compare/f2a92b7...3381b9e)：早期 C++ 桥接、核心、测试和 smoke 脚本来自板端 before_coldfix。其他文件按当前状态分组，不代表历史每个中间版均可独立运行。
- 后续使用独立分支和小提交，注明改动原因、验证条件与尚未验证的风险。建议用 git log --oneline 和 git show <提交号> 查看差异。

## 目录与状态

| 目录 | 用途 |
| --- | --- |
| [openvins_d455](openvins_d455) | 双目、IMU 配置，构建及启动脚本；上游 OpenVINS 源码按子目录说明另取 |
| [openvins_px4_bridge](openvins_px4_bridge) | 早期 Python 桥接、测试及 PX4 消息定义；保留消息包原许可证 |
| [ov_flight_bridge](ov_flight_bridge) | 当前 C++ 桥接、质量门限、台架测试、独立 DDS 代理和录包脚本 |

子目录 README 和计划含早期阶段记录。run.sh 用于隔离验证；flight.sh 的 ground-live 分支会向真实飞控发送定位，不要把它当作仿真启动器。不可在空中重启或清除锁定。独立代理减少重复连接，未解决所有重连及启动阻塞问题。

## 复现边界

- 公开副本替换了 LOCAL_ASIC_SERIAL、LOCAL_SDK_SERIAL、LOCAL_USER 和 LOCAL_PX4_IP。它们是文件内占位符，不会自动读取环境变量。仅在私有工作副本中按实际硬件替换，不要提交设备标识。相机标定不可直接套用到其他设备。
- 依赖板端 Docker 镜像、NVIDIA runtime、OpenVINS 安装树、Micro XRCE-DDS Agent 2.4.2 和匹配固件的消息构建产物。镜像和编译目录不在仓库内。fc15/probe/src 提供本次用到的 5 个消息定义。不是即克隆即运行的完整系统镜像。
- 当前仅发送位姿，速度字段未启用。最近的速度检查是隔离诊断，没有修改桥接；89 号录包不含原始 odomimu。垂直速度偏差、振动和航向状态仍需验证。
- 不含原始飞行日志、录包、视频、个人数据目录、密钥及其他项目。
