# OpenVINS PX4 隔离预览（非飞行版）
在 Orin NX 的 ~/workspaces/openvins_px4_bridge 执行：
    
    python3 -m unittest
    python3 replay.py ../openvins_d455/logs
    bash bench.sh

Ctrl+C 停止，或另一个终端 docker stop -t 10 ov-preview-only。
需要板上原有镜像、D455 和相邻工程的只读构建产物。仅 Docker none/private，域 84，禁止传参，不启动 Agent。不要作为实机发布节点使用。
日志中的 REPORT 行每秒一次，python3 summarize.py reports/live.XXXXXX/run.log 汇总最后一次运行。历史数据在 reports/replay.json。接收器为同进程内独立 ROS 节点，不是 PX4。

- /openvins/poseimu 驱动 /bench/ov/preview；odomimu 与 points_msckf 只作诊断，后者是特征点云而非可靠跟踪状态。/bench/ov/health 提供计数和锁定原因。角速度、速度不输出有效值。
- z 向上世界系变为任意航向 FRD；假设光学系右下前、机体前右下，原点仍为 D455 IMU，不做杆臂平移。协方差位置世界系、角误差假定本地，符号置换只需对角线。CSV 缺交叉项。采样时间和处理时间使用同一模拟起点，不是 PX4 同步时间。
- 预热 9 帧。延迟 >120ms、时间回退、异常方差、无效姿态、图像与位姿偏差 >90ms、断流 >160ms 或运动超限会阻断。位移门限 0.025+3.5dt 米，转角 0.05+4dt 弧度。图像纹理代理为 6 像素抽样的平均水平绝对差，单侧 <1.8 或双侧 <2.5 拦截；仅适合当前分辨率实验，不代表能检出所有失跟。质量为实验评分，不是概率。
- 故障锁定至重启，不补发、不自动重对齐。resets 是本次保护计数；未跨进程保留坐标重置计数。真实固件匹配、重初始化协议、实测安装、时钟、杆臂、故障降级和 EKF2 验证均未完成。
- 首次板上启动需手动小幅移动以退出初始零速状态。保持电机断电、飞控断开，测试仅手持相机。
