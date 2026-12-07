# Go2-W 室外沿路导航

ROS 2 Humble 与 Nav2 的二维沿路规划和跟踪示例，使用虚拟底盘与合成地图。实验入口可记录轨迹和导航结果，便于检查路径与跟踪。

安装 Ubuntu 22.04、ROS 2 Humble、Nav2 和 Cyclone DDS 的 ROS 中间件。可视化还需 RViz、NumPy、Pillow 与 PyYAML。

```bash
bash tools/sim/run_sim_wide.sh 156.5 105
SIM_RVIZ=1 bash tools/sim/run_sim_wide.sh
```

第一条做短程检查，第二条运行完整示例。程序打印输出目录，轨迹保存在其中的 `traj.json`。合成地图供复跑使用，历史校园路网 71.20 m 记录来自原场景验收。

部署代码、现场证据、RTK 服务和实车条件另行维护。第三方依赖见 NOTICE。
