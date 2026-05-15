# RealSense 外部相机到机器人 Base 标定

这个程序用于估计外部 RealSense 相机在机器人基座坐标系下的位姿：

```text
T_base_external_camera
```

你的思路基本正确：机器人接口给出末端在 base 下的位姿，外部相机看到贴在末端附近的 AprilTag 或 ArUco marker 后，可以通过坐标链求外部相机相对于 base 的位姿。

需要注意的一点是：marker 的坐标系不一定等于末端 `ee` 坐标系。必须知道或近似指定：

```text
T_ee_tag
```

程序使用的坐标链是：

```text
T_base_camera = T_base_ee * T_ee_tag * inverse(T_camera_marker)
```

其中：

- `T_base_ee` 来自你的 Flask 接口，例如 `POST /getpos`
- `T_camera_marker` 来自外部 RealSense 图像中的 AprilTag/ArUco 位姿估计
- `T_ee_tag` 是你测量或配置的 marker 相对于末端的固定安装位姿

如果 marker 的坐标系可以近似看作和 `ee` 完全重合，可以先使用 `examples/ee_to_tag_identity.json` 跑通流程。但真实使用时建议测量 marker 中心相对于 `ee` 原点的位置和朝向，否则结果会带有这个安装误差。

## 安装依赖

推荐使用 conda 创建独立环境：

```bash
conda env create -f environment.yml
conda activate cam-calibration
```

也可以直接用 pip：

```bash
pip uninstall -y opencv-python
pip install -r requirements.txt
```

ArUco 检测需要 `opencv-contrib-python`，只装 `opencv-python` 通常没有完整的 `cv2.aruco` 模块。

RealSense 还需要系统已正确安装 librealsense/udev 规则，并且当前用户有 USB 设备访问权限。

## 实时可视化预览

常用参数可以统一写在 [config/default.yaml](/home/deepcybo/cam_calibration/config/default.yaml) 里。比如只想预览时，可以先把配置里的 `view_only` 改成 `true`，然后运行：

```bash
python3 calibrate_external_camera.py --config config/default.yaml
```

如果只想确认 AprilTag/ArUco 是否在外部相机视野内，并实时查看 `T_camera_marker`，可以使用只预览模式：

```bash
python3 calibrate_external_camera.py \
  --config config/default.yaml \
  --view-only \
  --debug-view
```

窗口中会显示：

- 识别到的 marker backend、id 和检测误差
- `T_camera_marker` 的 xyz 平移，单位是米
- marker 的绿色边框和三维坐标轴

按 `q` 或 `esc` 退出。

也可以用 `Ctrl+C` 退出；程序会显式停止 RealSense pipeline 并关闭 OpenCV 窗口。

## 运行标定

推荐先编辑 [config/default.yaml](/home/deepcybo/cam_calibration/config/default.yaml)，把下面这些字段改成你的实际值：

```yaml
flask_url: "http://192.168.1.10:5000"
pose_endpoint: "/getpos"
robot_pose_timeout: 5.0
tag_size: 0.08
tag_id: 0
marker_backend: "auto"
tag_family: "tag16h5 tag25h9 tag36h10 tag36h11"
aruco_dictionary: "auto"
ee_to_tag: "examples/ee_to_tag_identity.json"
serial:
width: 640
height: 480
fps: 30
samples: 30
capture_mode: "manual"
debug_view: true
append_timestamp_to_output: true
save_sample_images: true
```

然后直接运行：

```bash
python3 calibrate_external_camera.py --config config/default.yaml
```

命令行参数会覆盖配置文件里的同名字段，所以临时改 tag 尺寸或样本数可以这样：

```bash
python3 calibrate_external_camera.py \
  --config config/default.yaml \
  --tag-size 0.10 \
  --samples 50
```

示例：

```bash
python3 calibrate_external_camera.py \
  --config config/default.yaml \
  --flask-url http://192.168.1.10:5000 \
  --pose-endpoint /getpos \
  --tag-size 0.08 \
  --tag-id 0 \
  --ee-to-tag examples/ee_to_tag_identity.json \
  --samples 30 \
  --output external_camera_in_base.json \
  --debug-view
```

开启 `--debug-view` 后，视频窗口会实时显示当前识别到的 AprilTag/ArUco 和位置。当程序采集到样本后，也会显示最近一次计算得到的 `T_base_camera`。

默认是自动采样。如果你想自己控制采样时机，可以使用手动模式：

```bash
python3 calibrate_external_camera.py \
  --config config/default.yaml \
  --flask-url http://192.168.1.10:5000 \
  --pose-endpoint /getpos \
  --tag-size 0.08 \
  --tag-id 0 \
  --ee-to-tag examples/ee_to_tag_identity.json \
  --samples 20 \
  --capture-mode manual \
  --debug-view
```

手动模式下，确认 tag 稳定可见后按空格采样；按 `q` 或 `esc` 可提前退出。

如果电脑上连接了多个 RealSense，建议指定外部相机序列号：

```bash
python3 calibrate_external_camera.py \
  --config config/default.yaml \
  --flask-url http://192.168.1.10:5000 \
  --serial 123456789 \
  --tag-id 0
```

输出文件中的 `t_base_external_camera` 即外部相机坐标系到机器人 base 坐标系的变换。

默认配置会给输出文件自动追加时间戳，避免重复测试时覆盖旧结果：

```yaml
results_dir: "results"
output: "external_camera_in_base.json"
append_timestamp_to_output: true
save_sample_images: true
```

实际保存结果类似：

```text
results/external_camera_in_base_20260515_143012/
  external_camera_in_base.json
  config_used.json
  images/
    sample_001.png
    sample_002.png
    ...
```

`external_camera_in_base.json` 里的 `samples` 字段会记录每张图片路径，以及对应的 `T_camera_marker` 和该样本算出的 `T_base_external_camera`。`config_used.json` 保存本次运行实际使用的参数，方便以后复现。

如果希望固定覆盖同一个文件，可以设置：

```yaml
append_timestamp_to_output: false
```

## RealSense 没有图像或超时

如果看到类似：

```text
RuntimeError: Frame didn't arrive within 5000
```

通常是 RealSense 没有按当前配置输出 color frame。优先检查：

- `serial` 是否是外部相机的序列号
- 是否有其他程序占用了相机，比如 `realsense-viewer`
- USB 线、供电和带宽是否稳定
- 分辨率/FPS 是否被相机支持

建议先用更稳的配置跑通：

```yaml
width: 640
height: 480
fps: 30
frame_timeout_ms: 10000
max_frame_timeouts: 20
```

也可以临时覆盖：

```bash
python3 calibrate_external_camera.py \
  --config config/default.yaml \
  --view-only \
  --width 640 \
  --height 480 \
  --fps 30
```

## 看得到 marker 但识别不到

先把 `config/default.yaml` 里的 `tag_id` 改成空值，让程序接受任何 id：

```yaml
tag_id:
```

然后运行预览：

```bash
python3 calibrate_external_camera.py \
  --config config/default.yaml \
  --view-only \
  --debug-view
```

如果画面里出现黄色框和 `ignored apriltag:...` 或 `ignored aruco:...`，说明检测库已经识别到了 marker，只是 `tag_id` 配错了。把配置里的 `tag_id` 改成画面显示的 id 即可。

如果完全没有框，优先检查：

- marker 在画面中是否太小，15 mm 的 marker 建议靠近一些或提高到 `1280x720`
- 图像是否虚焦、反光、运动模糊或 marker 打印边缘不清晰
- marker 是否被遮挡，外圈黑白边框是否完整
- 如果是 AprilTag，`tag_family` 是否正确
- 如果是 ArUco，OpenCV 是否安装了 `opencv-contrib-python`

预览窗口中按 `s` 可以把当前相机画面保存到 `debug_frames/`，用于检查 marker 在图像里到底有多大、是否清晰。终端也会周期性打印检测数量：

```text
Detected markers: 0
```

现在默认配置会同时尝试 AprilTag 和 ArUco：

```yaml
marker_backend: "auto"
tag_family: "tag16h5 tag25h9 tag36h10 tag36h11"
aruco_dictionary: "auto"
```

如果你确定只用 ArUco，可以设置：

```yaml
marker_backend: "aruco"
aruco_dictionary: "DICT_4X4_50"
tag_id: 0
```

如果你确定只用 AprilTag，可以设置：

```yaml
marker_backend: "apriltag"
tag_family: "tag16h5 tag25h9 tag36h10 tag36h11"
```

`marker_backend: "auto"` 适合排查阶段，但它会扫描更多码型，复杂背景里更容易把键盘、纹理、屏幕边缘误识别成 marker。正式标定时建议收窄到确定的 backend、dictionary/family 和 id。

如果出现误检，可以提高最小周长过滤：

```yaml
min_marker_perimeter_px: 160.0
max_pose_error_px: 4.0
```

`min_marker_perimeter_px` 是 marker 四条边在图像里的总像素长度。15 mm 的小 marker 如果离相机很近，通常可以设到 `120` 或 `160`；如果设太高，真正的 marker 也会被过滤掉。

如果能识别但位姿经常跳变，可以提高稳定性门槛：

```yaml
stable_required_frames: 8
max_translation_jump_m: 0.015
max_rotation_jump_deg: 10.0
```

手动采样时，窗口左上角会显示 `stability: 当前帧数/要求帧数`。只有连续稳定达到要求后，按空格、`c`、enter，或在视频窗口里鼠标左键点击，才会采样；否则程序会跳过这次采样。

如果按空格没有反应，通常是 OpenCV 视频窗口没有获得键盘焦点。先鼠标点一下视频窗口再按键，或者直接左键点击视频画面触发采样。终端出现 `Capture requested by mouse click.` 表示点击采样请求已经被程序收到。

`stability` 是连续稳定检测计数，达到阈值后就允许采样。显示会封顶在 `5/5` 这类形式；内部计数可能继续增加，表示目标已经稳定很久了。短暂丢帧时，如果没有超过 `max_missing_detections`，程序会保留这个稳定状态，但采样仍然需要当前帧检测到目标。

如果按采样键后 Flask `/getpos` 超时，程序会跳过这次采样并继续运行。可以适当增大：

```yaml
robot_pose_timeout: 5.0
```

如果终端反复出现：

```text
Error, more than one new minima found.
```

这是 AprilTag 底层位姿求解的警告，通常表示平面 marker 的姿态存在歧义或图像质量不足；只要仍然输出 `T_camera_marker`，程序没有崩溃。默认配置会静默这类底层警告：

```yaml
suppress_detector_warnings: true
```

要从源头缓解，可以让 marker 不要完全正对相机、增大 marker 在画面里的像素尺寸、改善光照/对焦，或者提高 `min_marker_perimeter_px` 和降低 `max_pose_error_px`。

## Flask 位姿接口格式

程序默认调用：

```bash
curl -X POST http://<flask_url>:5000/getpos
```

并假设返回的是 `xyz` 平移和 `xyzw` 四元数。支持常见 JSON：

```json
{
  "xyz": [0.1, 0.2, 0.3],
  "quat_xyzw": [0.0, 0.0, 0.0, 1.0]
}
```

也支持简单列表：

```json
[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0]
```

如果接口返回纯文本，只要里面能按顺序解析出 7 个数字，也可以工作：

```text
x y z qx qy qz qw
```

如果你实际 `/getpos` 返回欧拉角，请不要直接用它；建议使用四元数接口。欧拉角的轴顺序和单位容易出错。

## 标定建议

- marker 要尽量平整、固定，尺寸 `--tag-size` 必须填真实边长，单位是米。
- 多采样时可以让机器人停在几个不同姿态，保证 marker 始终在外部相机中清晰可见。
- 如果 `T_ee_tag` 配置不准，最终 `T_base_external_camera` 会系统性偏移。
- 眼在手上的 RealSense 不参与这个外部相机到 base 的计算，除非你还想额外标定手眼相机的 `T_ee_camera`。
