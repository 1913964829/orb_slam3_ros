# 当前版本验证记录

验证日期：2026-06-23

## 构建

```text
catkin build orb_slam3_ros -j2
Result: success
```

构建日志中只有 ORB-SLAM3、g2o 和 Eigen 的既有弃用/未使用参数警告，
没有编译或链接错误。

## 运行健康检查

```text
RGB:                 29.8 Hz
registered depth:    29.8 Hz
RGB-D pairs:         29.7 Hz
camera pose:         19.3 Hz
tracking image:      19.3 Hz
tracked points:      19.2 Hz
all points:          19.2 Hz
keyframe markers:    19.2 Hz
RGB-depth delta:     0.022 s average
pose delay:          0.117 s average, 0.160 s maximum
all_points delay:    0.123 s average, 0.167 s maximum
```

配置和数据检查：

```text
RGB resolution:      640x480, matches config
RGB encoding:        rgb8, matches Camera.RGB=1
depth encoding:      32FC1
DepthMapFactor:      1.0
camera intrinsics:   match CameraInfo
all_points:          finite, nonzero points
map scale:           meter-sized
marker timestamp:    valid
TF:                  world -> orb_camera available
```

自动检查汇总：

```text
0 failures, 0 warnings
```

## 已解决问题

1. 深度被重复除以 1000，地图缩小 1000 倍。
2. RGB-D 订阅队列积压，输出延迟约 3.5 秒。
3. 关键帧 Marker 循环越界。
4. Marker 时间戳为零。
5. 点云包含空、bad 或非有限地图点的风险。
6. ORB 光学位姿错误占用 `camera_link` 名称。
7. RViz 使用不存在的 intensity 字段和错误的 RGB 话题。
8. `package.xml` 与 `CMakeLists.txt` 的 ROS 依赖声明不完整。

## 未解决但已记录

相机驱动仍使用默认标定，真实 RGB/深度标定文件尚未生成。这不会阻止
当前系统运行，但会限制精度。

