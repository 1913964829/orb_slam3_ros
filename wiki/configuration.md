# 配置参数审计

配置文件：

```text
/home/orbslam3_ws/src/orb_slam3_ros/config/AstraS_RGBD.yaml
```

## 当前解析器

当前文件没有 `File.version`，所以 ORB-SLAM3 使用旧格式解析器
`Tracking::ParseCamParamFile()`。

真正生效的键：

| 参数 | 当前值 | 作用 |
|---|---:|---|
| `Camera.fx/fy` | `570.3422` | 焦距，像素 |
| `Camera.cx/cy` | `319.5/239.5` | 主点，像素 |
| `Camera.width/height` | `640/480` | 输入尺寸 |
| `Camera.fps` | `30` | 关键帧时间相关参数 |
| `Camera.RGB` | `1` | 输入是 RGB 排列 |
| `Camera.bf` | `40` | RGB-D 虚拟双目参数 |
| `ThDepth` | `40` | 近点阈值系数 |
| `DepthMapFactor` | `1` | 深度单位换算 |
| `ORBextractor.*` | 见配置 | 特征提取 |
| `Viewer.*` | 见配置 | Pangolin 参数 |

没有 `File.version` 时，`Stereo.*` 和 `RGBD.*` 新格式别名不被读取。
审计后的配置删除了这些重复键，避免修改了看似正确但不生效的参数。

## 内参与 CameraInfo

实时 `/camera/rgb/camera_info`：

```text
fx = 570.3422241210938
fy = 570.3422241210938
cx = 319.5
cy = 239.5
width = 640
height = 480
```

与 ORB 配置一致。

## 深度单位

实时深度话题：

```text
topic:    /camera/depth_registered/image_raw
encoding: 32FC1
unit:     meters
```

所以必须使用：

```yaml
DepthMapFactor: 1.0
```

常见规则：

| 深度编码 | 常见单位 | `DepthMapFactor` |
|---|---|---:|
| `32FC1` | 米 | `1.0` |
| `16UC1` | 毫米 | `1000.0` |

先前的 `1000.0` 把米又除以 1000，2 至 6 米的地图被缩成 2 至 6 毫米。

## 颜色顺序

RGB 话题编码是 `rgb8`，所以：

```yaml
Camera.RGB: 1
```

若改订阅 `bgr8` 图像，必须改为 `0`。

## 近点阈值

旧解析器计算：

```text
close_threshold = Camera.bf * ThDepth / fx
                = 40 * 40 / 570.342
                = 约 2.8 米
```

小于该深度的点被视为 close point，在 RGB-D 跟踪和关键帧处理中更重要。
这不是相机最大测距范围。

## ORB 特征参数

```yaml
ORBextractor.nFeatures: 1000
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 20
ORBextractor.minThFAST: 7
```

- `nFeatures` 增大：地图更密，CPU 更高。
- `iniThFAST` 降低：弱纹理区更容易找点，也可能引入较差特征。
- `nLevels` 增大：尺度适应更强，计算量更大。

调参时一次只改一项，并记录帧率、延迟、跟踪状态和地图点数量。

## 本次同时修复的非 YAML 问题

### 输入队列

旧代码 RGB/深度订阅队列均为 100。相机 30 Hz，而 ORB 约 19 Hz，
导致历史帧积压，输出延迟约 3.5 秒。

修复后：

```text
subscriber queue = 1
synchronizer queue = 5
```

实测输出延迟约 0.12 秒。

### Marker 越界

旧关键帧循环使用 `i <= size`，会访问数组末尾之后的元素。已改成
`i < size`，并补上消息时间戳。

### 点云过滤

现在发布前过滤：

- 空指针
- ORB 已标记为 bad 的地图点
- NaN/Inf 坐标

### TF 语义

旧 launch 发布 `world -> camera_link`，但 ORB 位姿使用光学坐标轴。
现改为：

```text
world -> orb_camera
```

## 仍建议做真实标定

驱动提示以下文件不存在：

```text
/root/.ros/camera_info/rgb_Astra_Orbbec.yaml
/root/.ros/camera_info/depth_Astra_Orbbec.yaml
```

当前默认内参与 CameraInfo 一致，足以运行，但不等于完成了真实镜头标定。
后续建议：

1. 标定 RGB 内参和畸变。
2. 确认注册深度与 RGB 像素对齐。
3. 用已知距离检查深度尺度。
4. 让驱动 CameraInfo 与 ORB 配置使用同一组结果。

