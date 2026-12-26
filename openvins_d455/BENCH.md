# OpenVINS D455 | 台架记录
固定镜像与操作见 README。logs/rebuild.log: 3 packages finished (11min 17s).
logs/vio1.log: successful initialization. Motion Module force pause 和 IMU Calibration is not available 告警仍在。
无飞控话题，容器网络 none。独立 ROS 订阅 63 秒统计：

|流|消息|Hz|最大戳间隔 ms|
|---|---:|---:|---:|
|左、右红外各|1889|29.993|33.35|
|IMU|12508|198.518|10.01|
|odomimu|12507|198.518|10.01|
|poseimu|1890|29.993|33.35|

1889 对相同时间戳；odomimu 位置全部有限，最大相邻位移 0.176 mm，距采样首点最远 2.048 mm。静止初始化与零速更新可能抑制位移，不能推断动态精度或遮挡恢复表现。
下一步：台架验证已知距离和转角、遮挡和恢复，复测 IMU 时延及标定。未接飞控，不可据此起飞。
