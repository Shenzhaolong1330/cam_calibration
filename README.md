# RealSense Robot Base Calibration

用外部 RealSense 相机观测机器人末端附近的 AprilTag / ArUco marker，估计外部相机在机器人 `base` 坐标系下的位姿：

```text
T_base_external_camera
```

![Calibration overlay](docs/assets/calibration_overlay.png)

## 功能

- 支持外部 RealSense 彩色图像实时预览
- 支持 AprilTag 和 ArUco marker 检测
- 支持 marker 坐标轴、边框、id、位姿和稳定性可视化
- 支持手动采样：鼠标点击、空格、`c`、enter
- 支持保存每次标定的结果、配置和采样截图
- 支持多次重复实验，自动按时间戳归档到 `results/`

## 坐标关系

程序使用的坐标链是：

```text
T_base_camera = T_base_ee * T_ee_tag * inverse(T_camera_marker)
```

其中：

- `T_base_ee`：机器人位姿提供器返回的末端位姿
- `T_camera_marker`：RealSense 画面中 marker 相对于相机的位姿
- `T_ee_tag`：marker 相对于机器人末端 `ee` 的固定安装位姿

最终输出的 `T_base_external_camera` 就是外部相机坐标系到机器人 base 坐标系的 4x4 变换。

## 安装

推荐使用 conda：

```bash
conda env create -f environment.yml
conda activate cam-calibration
```

也可以用 pip：

```bash
pip uninstall -y opencv-python
pip install -r requirements.txt
```

ArUco 检测需要 `opencv-contrib-python`。RealSense 还需要系统安装 librealsense，并配置好 USB/udev 权限。

## 配置

主要参数集中在 [config/default.yaml](config/default.yaml)：

```yaml
# Robot pose provider. Any HTTP service is OK as long as it returns T_base_ee.
flask_url: "http://192.168.1.10:5000"
pose_endpoint: "/getpos"
robot_pose_timeout: 5.0

tag_size: 0.015
tag_id: 21
marker_backend: "apriltag"  # auto, apriltag, aruco
tag_family: "tag16h5 tag25h9 tag36h10 tag36h11"
aruco_dictionary: "auto"
ee_to_tag: "examples/ee_to_tag_identity.json"

serial: "401622073044"
width: 1280
height: 720
fps: 30

samples: 5
capture_mode: "manual"
debug_view: true

results_dir: "results"
output: "external_camera_in_base.json"
append_timestamp_to_output: true
save_sample_images: true
sample_image_mode: "overlay"
```

`T_ee_tag` 放在 [examples/ee_to_tag_identity.json](examples/ee_to_tag_identity.json)。这个文件必须根据 marker 在末端上的真实安装位置和朝向填写。

## 运行

实时预览，不保存结果：

```bash
python3 calibrate_external_camera.py \
  --config config/default.yaml \
  --view-only \
  --debug-view
```

正式标定：

```bash
python3 calibrate_external_camera.py --config config/default.yaml
```

命令行参数会覆盖配置文件。例如临时改采样数：

```bash
python3 calibrate_external_camera.py \
  --config config/default.yaml \
  --samples 20
```

## 采样

视频窗口左上角会显示当前检测状态：

```text
target: apriltag:21
T_camera_marker: x= ... y= ... z= ... m
stability: 5/5
samples 1/5
```

当 `stability` 达到要求后，可以用下面任一种方式采样：

- 鼠标左键点击视频窗口
- 空格
- `c`
- enter

采样成功后终端会打印：

```text
[001/5] T_base_camera xyz = ...
```

如果没有采样成功，程序会打印原因，例如 marker 当前丢失、稳定性不足，或机器人位姿接口超时。

## 输出

每次标定会保存到一个独立目录：

```text
results/
  external_camera_in_base_20260515_211900/
    external_camera_in_base.json
    config_used.json
    images/
      sample_001_overlay.png
      sample_002_overlay.png
      ...
```

`external_camera_in_base.json` 中的核心字段：

```json
{
  "t_base_external_camera": {
    "xyz": [0.0, 0.0, 0.0],
    "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
    "matrix": [[...], [...], [...], [...]]
  }
}
```

`samples` 字段会记录每次采样的图片路径、`T_camera_marker` 和该样本单独算出的 `T_base_external_camera`。`config_used.json` 保存本次运行实际使用的参数，方便复现。

如果想同时保存原始图和带标注图：

```yaml
sample_image_mode: "both"
```

## 机器人位姿接口

标定程序只要求能在采样瞬间拿到 `T_base_ee`，也就是末端 `ee` 在机器人 `base` 坐标系下的位姿。这个位姿可以来自任意系统：

- 一个 Flask/FastAPI HTTP 服务
- ROS/ROS2 节点包装出来的 HTTP 服务
- 机器人 SDK 写的小型 pose server
- 你自己的控制程序，只要能返回当前末端位姿

当前脚本内置的是 HTTP POST provider。配置项是：

```yaml
flask_url: "http://192.168.1.10:5000"
pose_endpoint: "/getpos"
robot_pose_timeout: 5.0
```

程序会调用：

```bash
curl -X POST http://192.168.1.10:5000/getpos
```

虽然配置名沿用了 `flask_url`，服务端不一定必须是 Flask；只要这个 URL 能返回当前 `T_base_ee` 即可。

推荐返回 JSON，包含 `xyz` 平移和 `xyzw` 四元数：

```json
{
  "xyz": [0.1, 0.2, 0.3],
  "quat_xyzw": [0.0, 0.0, 0.0, 1.0]
}
```

也支持简单列表，顺序是：

```json
[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0]
```

即：

```text
x y z qx qy qz qw
```

程序还兼容这些常见 JSON 结构：

```json
{
  "position": {"x": 0.1, "y": 0.2, "z": 0.3},
  "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
}
```

```json
{
  "x": 0.1,
  "y": 0.2,
  "z": 0.3,
  "qx": 0.0,
  "qy": 0.0,
  "qz": 0.0,
  "qw": 1.0
}
```

不建议用欧拉角接口做标定，因为轴顺序和单位很容易造成隐性错误。

## 稳定性建议

正式标定时建议收窄 marker 检测范围：

```yaml
marker_backend: "apriltag"
tag_family: "tag25h9"
tag_id: 21
```

如果误检较多：

```yaml
min_marker_perimeter_px: 160.0
max_pose_error_px: 4.0
```

如果位姿跳变较多：

```yaml
stable_required_frames: 8
max_translation_jump_m: 0.015
max_rotation_jump_deg: 10.0
```

如果 marker 太小、反光、虚焦，或者几乎完全正对相机，AprilTag 的姿态解算可能会不稳定。让 marker 在画面里更大一些、光照更均匀，或者让 marker 稍微有一点倾角，通常会明显改善。

## 常见问题

**RealSense 超时**

检查相机序列号、USB 带宽、是否被 `realsense-viewer` 占用。可以先降到：

```yaml
width: 640
height: 480
fps: 30
```

**按空格没有反应**

OpenCV 只接收视频窗口里的按键。先点击视频窗口，再按空格；或者直接鼠标左键点击视频画面触发采样。

**机器人位姿接口超时**

程序会跳过本次采样并继续运行。可以增大：

```yaml
robot_pose_timeout: 10.0
```

**AprilTag 警告 `more than one new minima found`**

这是底层姿态求解提示，通常表示平面 marker 姿态存在歧义或图像质量不足。只要仍然输出 `T_camera_marker`，程序没有崩溃。
