# ov_flight_bridge — Orin NX 台架候选版

**不准飞。** 当前部署不接真实 PX4。旧工程不改；没有解锁、模式、航点、参数控制。任何带模拟消息的测试严禁移入 host 网络或连接真实 DDS Agent。不要用 root 运行脚本。

在板端 ~/workspaces/ov_flight_bridge 运行：
- bash run.sh test：无网络编译、纯 C++ 回归、合成 ROS 测试，包含模拟解锁和 500 ms 中断。
- bash run.sh camera：先完成 test；单独占用指定 D455，静止、镜头无遮挡、拆桨断动力。真实 OpenVINS + **模拟**静止 PX4；约 52 秒后结束。
- bash run.sh preview：只启动隔离桥接，默认等待消息，独自运行没有上游。ov-bridge.service 仅是这个预览的 systemd 模板，未安装。Docker 限制日志大小；一次性测试容器退出自动删除，长期日志须由 journald 或外部收集。无视频落盘。
- 停止：前台 Ctrl+C；先用 docker ps 确认本工程容器名再 docker stop。旧工程不受影响。

依赖：固定镜像、只读 ../openvins_px4_bridge/fc15/probe/install 和 ../openvins_d455。旧工程移动或重编后须重新验证消息 ABI。相机话题契约沿用 global、640×360 红外和当前标称外参；位置是相机 IMU 原点，由飞控做杆臂修正。仅送位姿，速度未知。纹理分数不是 OpenVINS 真实跟踪置信度。

实发分支仅供后续台架评审，启动器不传实发选项。必须另行核对 PX4 1.15.2、UXRCE_DDS_SYNCT=0、时间漂移、来源唯一、QoS、姿态安装误差、时延和 EKF 实际接收。时钟由最近 200 个姿态包的最小到达偏移估计，不能排除固定网络延迟。需验证同一发布进程内静默重定位和真实遮挡；未取得直接追踪状态时无法保证发现全部重置。

待办：独立的实际数据源和代理服务联调，拆桨真实融合、重启与 SSH 断开、30 分钟连续运行，检查故障保护和手动接管。实发服务不得自动清除锁定。隔离短测不证明飞行可靠。

状态：30 连续静止帧完成初始航向对齐；姿态>40 ms 或视觉>120 ms 拒发。已开始输出后，姿态过旧只跳过该帧，姿态恢复后的第一帧合格数据即可继续发送，30 Hz 下最多连续跳过三帧；视觉过旧仍需三帧合格才恢复，期间再遇姿态过旧会重新计数。160 ms 连续性上限、跳变、低纹理、时间倒退、端点异常或发现视觉发布者更换等触发锁定。锁定不自行清除。只允许地面确认上锁、检查原因后人工重新启动预热。禁止空中重启。查看 state、locked、ev、age、peak_gap、arm 和 resets；时间单位秒，角度内部弧度。

日志：每秒一行 mono= 周期记录不变，末尾新增 skipped（累计跳过帧数）和 log_dropped（日志队列满时丢弃的行数）。另有三种事件行：
- event=skip：跳过一帧，reason 为具体原因，附姿态、视觉、状态、局部位置、标志的年龄和距上次发布的时间 gap。开始输出前只在原因变化时写；开始输出后每帧一行，最多连续 20 行，之后每秒 2 行。
- event=lock：锁定时立即写一次，prior 是锁定前的状态。例如 reason=time_gap prior=attitude_stale 表示姿态过旧持续到超过 160 ms。
- event=skip_summary：没有单独成行的跳帧，按原因计数；每 10 秒、锁定时和退出时写出。锁定后的帧不再逐帧记录，看周期记录的 rx 和 sent。
state 和 reason 使用同一组名称，原来的 tracking、endpoint、stale 等已拆成具体条件，例如 texture_low、flags_old、output_subscribers、attitude_stale。日志由单独线程写出，磁盘变慢时丢弃日志行，不阻塞视觉发布。
