# OpenVINS flight bridge Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 独立桥接持续提供有效视觉观测，过期不补发，原点不可信时锁定。
**Architecture:** 单独的飞控回传与视觉接收执行器，最新样本有界缓存。纯 C++ 判定器负责时间、质量、对齐和恢复；预览与实发严格分离。
**Tech Stack:** Orin NX / Docker / ROS 2 Humble / C++17 / px4_msgs 1.15.2 / systemd
**Spec:** docs/superpowers/specs/2026-12-26-openvins-flight-design.md

## Global Constraints
~/workspaces/ov_flight_bridge，旧工程只读。无控制或解锁命令，不改飞控。仅显式实发可发布 /fmu/in/vehicle_visual_odometry。默认隔离，禁止实发自启。姿态 40 ms、视觉 120 ms、连续性 160 ms；失锁后地面人工重建，禁止空中冷启动。

## Review Focus
1. 姿态延迟 70 ms：拒绝过期帧但不退出。
2. 阻塞 340 ms 或视觉重启：锁定，后续好帧也不自动恢复。
3. 校时回退或非有限值：不得发出错误时间或姿态。
4. 模拟解锁和距离超过 2 m：持续有效，启动已解锁则禁止输出。
5. 无订阅者、重复发布者、无数据或纹理丢失：阻止不安全发送，日志可查。

### Task 1: 判定和转换
Files: ov_flight_bridge/{core.hpp,test.cpp}。接口：bool Gate::accept(const Sample&)，bool Gate::tick(double)，FRD 位姿与单位四元数。
- [ ] 先写断言：70 ms 时 !accept && !locked；340 ms 时 !accept && locked；另测回退、重启、NaN、航向、冷启动、跨解锁、质量和距离。
- [ ] g++ -std=c++17 test.cpp -o test，确认缺少实现，再实现时间窗口、连续健康帧和锁存。运行 ./test，断言全部通过；保存独立版本。

### Task 2: ROS 2 接口与验证
Files: ov_flight_bridge/{bridge.cpp,CMakeLists.txt,smoke.py}。消费 Task 1，订阅 poseimu、左右红外、姿态、状态、局部位置、估计标志。输出 px4_msgs::msg::VehicleOdometry，velocity=NaN，杆臂只在 PX4。
- [ ] 先用模拟输入断言隔离输出存在、唯一且无 /fmu/in 话题。缺节点时应失败。
- [ ] 接入 ROS 时间映射、队列、纹理、端点保护和诊断。容器 cmake 构建并执行 python3 smoke.py，检查预热、位姿、频率和断流后无旧帧；保存版本。

### Task 3: 部署
Files: ov_flight_bridge/{run.sh,ov-bridge.service,README.md}。使用已有镜像与只读依赖，日志轮转，无 SSH 依赖。
- [ ] 检查默认无网络、无实发，bash -n run.sh；板端运行 bash run.sh test，记录实测结果。服务模板不启用。独立目录快照，无现有 Git 仓库。
- [ ] 单列后续拆桨实发、30 分钟稳定性、SSH 断开、失效接管和恢复验收；不把模拟通过当成准飞。
