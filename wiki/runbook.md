# 启动、停止与后台日志

## 后台启动原理

实际核心命令：

```bash
docker exec -d wheeltec_noetic bash -lc \
  '/home/start_camera_orbslam.sh > /tmp/camera_orbslam.log 2>&1'
```

逐段解释：

- `docker exec`：在已运行容器中执行命令。
- `-d`：detached，后台运行，SSH 不等待程序结束。
- `bash -lc`：在容器中执行完整 Bash 命令。
- `>`：标准输出写入文件，每次启动覆盖旧日志。
- `2>&1`：标准错误合并到同一日志。
- `/tmp/camera_orbslam.log`：容器内的汇总日志。

持续查看：

```bash
docker exec -it wheeltec_noetic \
  tail -n 100 -f /tmp/camera_orbslam.log
```

按 `Ctrl+C` 只退出 `tail`，不会停止 ORB-SLAM3。

## 推荐管理脚本

宿主机脚本：

```text
/home/moki/orbslam_docker.sh
```

用法：

```bash
/home/moki/orbslam_docker.sh start
/home/moki/orbslam_docker.sh status
/home/moki/orbslam_docker.sh logs
/home/moki/orbslam_docker.sh health
/home/moki/orbslam_docker.sh stop
/home/moki/orbslam_docker.sh restart
```

## 前台运行

需要直接观察启动时：

```bash
docker exec -it wheeltec_noetic /home/start_camera_orbslam.sh
```

这时 `Ctrl+C` 会交给 `roslaunch`，相机与 ORB 节点一起正常退出。

## 两层日志

汇总日志：

```text
/tmp/camera_orbslam.log
```

适合查看启动参数、词典加载、地图初始化和控制台警告。

ROS 节点日志：

```bash
docker exec -it wheeltec_noetic bash
ls -dt /root/.ros/log/* | head
grep -RniE 'error|fatal|exception|usb' /root/.ros/log/latest
```

每次 `roslaunch` 会创建 UUID 目录，包含 `master.log`、`rosout.log`、
ORB 节点和相机节点日志。

## `/tmp` 日志特点

- 它在容器内，不是宿主机 `/tmp`。
- 当前用 `>`，重启会覆盖。
- 删除容器后日志消失。
- 长期保存应改为宿主机挂载目录或按时间戳归档。

