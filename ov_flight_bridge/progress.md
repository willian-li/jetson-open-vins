# SDD ledger — plan: docs/superpowers/plans/2026-12-26-openvins-flight.md
Ruling: 独立非 Git 目录，使用本地补丁与板端校验代替 Git 分支和提交脚本；无 Git 版本回退。
1→2: Sample / Gate 时间单位秒，姿态 wxyz，输出 FRD。
2→3: 构建 bridge；容器默认禁止对外网络，部署不激活。
Task 1: complete. g++ -std=c++17 -Wall -Wextra -Werror test.cpp -o test && ./test: PASS. Fixed NaN component check and alternating stale recovery deadline after failing tests.
Task 2: complete (isolated). bash run.sh test: PASS, 172 frames 29.9965 Hz. Synthetic arm transition; 500ms source gap latches. Reliable fixture initially failed; reliable output depth 1 with 40ms lifespan passed.
Task 3: complete (isolated). bash run.sh camera: PASS real D455 and OpenVINS, synthetic disarmed FC; 1183 frames 29.9865 Hz, max gap 40.725 ms, max age 34.744 ms. bash -n and systemd-analyze verify passed; other system units have warnings.
Final review: self-review only; no delegation authorized. No test of actual FC link, true time offset, air restart, or long-run reliability. No live service installed. Not flight approved.
