# Astra S + ORB-SLAM3 教学 Wiki

这套系统运行在：

- 宿主机：`moki@192.168.2.112`
- Docker：`wheeltec_noetic`
- ROS：Noetic
- 工作空间：`/home/orbslam3_ws`
- ROS 包：`/home/orbslam3_ws/src/orb_slam3_ros`

当前只运行 Astra S 与 ORB-SLAM3，不启动雷达、底盘、GMapping 或容器内
RViz。RViz 在另一台 ROS 虚拟机上运行。

## 阅读顺序

1. [系统架构](architecture.md)
2. [启动、停止与后台日志](runbook.md)
3. [配置参数审计](configuration.md)
4. [代码导读](code-tour.md)
5. [ROS 话题与 RViz](ros-and-rviz.md)
6. [调试手册](debugging.md)
7. [当前版本验证记录](verification.md)

## 最常用命令

```bash
ssh moki@192.168.2.112

/home/moki/orbslam_docker.sh start
/home/moki/orbslam_docker.sh status
/home/moki/orbslam_docker.sh logs
/home/moki/orbslam_docker.sh health
/home/moki/orbslam_docker.sh stop
```

## 先理解三个事实

1. `/orb_slam3/all_points` 是 ORB 特征形成的稀疏地图，不是深度相机的
   稠密点云。
2. `world` 是 ORB-SLAM3 初始化时建立的局部世界坐标系，不是导航系统的
   `map`。
3. RGB-D 深度单位必须和 `DepthMapFactor` 一致。当前深度是 `32FC1`
   米，因此缩放值必须是 `1.0`。

