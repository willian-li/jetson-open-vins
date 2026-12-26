# Orin NX / PX4 地面验证

仅用于已拆桨、动力断开、未解锁的台架。未启用自启，未修改飞控。

- 在本工程运行 bash dds-base.sh 创建一个独立代理 ov-dds-base。只启动一次，已有同名容器时拒绝重复启动。启动前确认没有其他代理占用 UDP 8888。
- bash vision-bench.sh 只拉起限时相机和 OpenVINS（ov-bench-real），共用代理 IPC，不启动实发。重测前只停止对应的视觉容器，保留代理。勿同时使用其他实发节点。
- 代理 connected 不等于可用。必须核对持续更新的姿态、状态、本地位置、估计器标志、遥控器和地面状态；无回传时不启动实发。不可在空中重启或清锁。
- python3 -B session_check.py cold.ADep77/orb.log cold.DiuEfR/orb.log cold.L4LXwj/orb.log 对比 uORB 快照。只检测四项共同增加，不证明无任何泄漏。
- python3 -B coldcheck.py cold.ADep77 cold.DiuEfR cold.L4LXwj 对比桥接输出与飞控融合标志。首轮出现第三次发布阻塞，因此整组应返回非零。

常驻代理只规避频繁重建会话，不修复飞控固件重连路径；意外断线仍需重新核查。
