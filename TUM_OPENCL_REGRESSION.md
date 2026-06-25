# ORB-SLAM3 OpenCL TUM RGB-D Regression

验证日期：2026-06-25

## 1. 结论

在 RK3588 的 `wheeltec_noetic` 容器内，使用 TUM RGB-D `freiburg1_xyz` 对 CPU FAST 与 Mali OpenCL FAST 各执行 3 次交错顺序回归。六项验收条件全部通过：ATE、平移 RPE、旋转 RPE、轨迹覆盖率、跟踪 OK 比例和丢失比例均未出现超出阈值的回退。

OpenCL 版本在该序列上的精度与 CPU 版本处于同一水平：

- ATE RMSE 中位数：CPU 10.533 mm，OpenCL 10.741 mm，差异 +1.98%。
- 平移 RPE RMSE 中位数：CPU 17.684 mm，OpenCL 17.743 mm，差异 +0.33%。
- 旋转 RPE RMSE 中位数：CPU 1.146 deg，OpenCL 1.156 deg，差异 +0.90%。
- 两种模式均为 792/792 帧处于 `OK`，`LOST` 和 `RECENTLY_LOST` 均为 0。
- 两种模式均有 790/792 个估计姿态与真值成功关联，轨迹比例 99.747%。

因此，可以确认当前 OpenCL FAST 实现在 `freiburg1_xyz` 上没有可观察到的可靠性回退。它不是对所有数据集和运动条件的普遍证明；更强结论仍需覆盖快速旋转、弱纹理、动态物体和不同相机序列。

## 2. 被测环境

| 项目 | 值 |
|---|---|
| SoC | Rockchip RK3588 |
| GPU | Mali-G610 r0p0 |
| 容器 | `wheeltec_noetic` |
| 仓库 | `/home/orbslam3_ws/src/orb_slam3_ros` |
| 分支 | `feature/rk3588-opencl` |
| 算法基线提交 | `2c7ef4a624aa55f284521657affd4a17fda76d2d` |
| 模式 | ORB-SLAM3 原生 RGB-D，无 ROS，无 Viewer |
| CPU 亲和性 | `taskset -c 4-7` |
| OpenMP | `OMP_NUM_THREADS=4` |
| 相机配置 | `config/RGB-D/TUM1.yaml` |
| 数据集 | `rgbd_dataset_freiburg1_xyz` |

数据集包含 798 张 RGB 图和 798 张深度图。`tum_associate.py` 使用 20 ms 最大时间差和一对一匹配，生成 792 对严格关联帧。

## 3. 验证方法

`rgbd_tum_regression` 关闭 Pangolin Viewer，按数据集时间戳喂入 RGB-D 图像，并记录：

- 每帧跟踪耗时、跟踪状态和已跟踪地图点数量。
- `CameraTrajectory.txt` 与 `KeyFrameTrajectory.txt`。
- 输入帧数、耗时均值、中位数、P95 和状态计数。

`tum_evaluate.py` 使用以下规则评估：

- 估计轨迹与真值的最大时间关联误差为 20 ms。
- ATE 先进行刚体 SE(3) 对齐，不允许缩放。
- RPE 时间间隔为 1.0 s。
- 合成轨迹自测在已知刚体变换下得到约 `1e-9 m` 的 ATE/RPE，验证了评估器的对齐和相对位姿计算。

正式测试交错执行，以减小顺序和热状态偏差：

1. CPU run 1，OpenCL run 1。
2. OpenCL run 2，CPU run 2。
3. CPU run 3，OpenCL run 3。

CPU 仅设置 `ORB_SLAM3_OPENCL=false`；OpenCL 仅设置 `ORB_SLAM3_OPENCL=true`，其他输入和参数相同。

## 4. 逐轮结果

| 模式 | 轮次 | ATE RMSE (mm) | 平移 RPE (mm) | 旋转 RPE (deg) | 轨迹比例 | OK 比例 | 中位跟踪 (ms) | P95 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| CPU | 1 | 10.599 | 17.565 | 1.158 | 99.747% | 100% | 42.620 | 49.210 |
| CPU | 2 | 10.533 | 17.781 | 1.139 | 99.747% | 100% | 42.717 | 48.933 |
| CPU | 3 | 10.493 | 17.684 | 1.146 | 99.747% | 100% | 43.817 | 50.429 |
| OpenCL | 1 | 10.319 | 17.365 | 1.125 | 99.747% | 100% | 41.498 | 48.739 |
| OpenCL | 2 | 10.811 | 17.857 | 1.161 | 99.747% | 100% | 41.214 | 48.763 |
| OpenCL | 3 | 10.741 | 17.743 | 1.156 | 99.747% | 100% | 45.723 | 52.954 |

## 5. 中位数比较

| 指标 | CPU | OpenCL | OpenCL 相对变化 |
|---|---:|---:|---:|
| ATE RMSE | 10.533 mm | 10.741 mm | +1.98% |
| 平移 RPE RMSE | 17.684 mm | 17.743 mm | +0.33% |
| 旋转 RPE RMSE | 1.146 deg | 1.156 deg | +0.90% |
| 轨迹比例 | 99.747% | 99.747% | 0 |
| OK 比例 | 100% | 100% | 0 |
| LOST 比例 | 0% | 0% | 0 |
| 中位跟踪耗时 | 42.717 ms | 41.498 ms | -2.85% |
| P95 跟踪耗时 | 49.210 ms | 48.763 ms | -0.91% |

中位耗时对应约 `1.029x` 端到端加速。OpenCL run 3 的总跟踪耗时高于另外两轮，但 OpenCL 稀疏 FAST 管线在 700 帧时仍为 6.707 ms/frame，与 run 1 的 6.718 和 run 2 的 6.628 接近。这表明该轮波动更可能来自 CPU 侧跟踪、局部建图、调度或热状态，而不是 OpenCL 内核本身；这是由日志作出的推断，尚未通过温度和频率采样单独证明。

本次原生 TUM 测试的端到端收益小于此前 ROS 实时链路测得的约 18% 至 24%。两者工作负载、输入节奏和系统状态不同，不能直接互换。当前结论应表述为：精度可靠性已经通过该序列回归；性能收益依场景变化，在本次原生 TUM 测试中为中位耗时降低 2.85%。

## 6. 验收门槛

汇总脚本采用以下门槛：

- OpenCL ATE 中位数不高于 `CPU * 1.20 + 0.005 m`。
- OpenCL 平移 RPE 中位数不高于 `CPU * 1.20 + 0.005 m`。
- OpenCL 旋转 RPE 中位数不高于 `CPU * 1.20 + 0.10 deg`。
- 轨迹比例和 OK 比例下降不超过 1 个百分点。
- LOST 比例增加不超过 1 个百分点。

`freiburg1_xyz` 的所有检查均为 `true`。

## 7. 复现方法

数据集默认放在：

```text
/home/orbslam3_regression_data/rgbd_dataset_freiburg1_xyz
```

重新生成严格关联：

```bash
python3 tools/tum_associate.py \
  /home/orbslam3_regression_data/rgbd_dataset_freiburg1_xyz/rgb.txt \
  /home/orbslam3_regression_data/rgbd_dataset_freiburg1_xyz/depth.txt \
  /home/orbslam3_regression_data/rgbd_dataset_freiburg1_xyz/associations_regression.txt
```

执行 3 轮 CPU/OpenCL 回归：

```bash
TUM_RUNS=3 \
TUM_RESULTS_ROOT=/home/orbslam3_regression_results \
bash tools/run_tum_opencl_regression.sh
```

主要输出：

```text
/home/orbslam3_regression_results/summary.json
/home/orbslam3_regression_results/rgbd_dataset_freiburg1_xyz/*/runner_summary.json
/home/orbslam3_regression_results/rgbd_dataset_freiburg1_xyz/*/evaluation.json
/home/orbslam3_regression_results/rgbd_dataset_freiburg1_xyz/*/frame_metrics.csv
/home/orbslam3_regression_results/rgbd_dataset_freiburg1_xyz/*/run.log
```

## 8. 下一步验证

为扩大结论范围，建议继续加入：

- `freiburg1_desk`：纹理、遮挡和相机运动更复杂。
- `freiburg2_xyz` 或其他不同标定序列：验证相机参数变化。
- 快速旋转和运动模糊序列：检验 FAST 候选差异是否放大。
- 连续温度、CPU/GPU 频率与功耗采样：解释端到端性能波动。
- 固定随机性和重复 10 次以上：建立置信区间，而不仅比较 3 次中位数。
