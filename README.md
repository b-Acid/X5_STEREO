# X5_MIPI_STEREO

立体相机录制与 Web 控制系统，运行于 D-Robotics RDK S100（X5 芯片）。
双目 sc132gs-1280p（RAW10，1088×1280）经 VIN→ISP→VSE 管线输出 NV12，录制为 `.sraw` 格式。
提供 Web 服务，可通过浏览器实时预览、控制录制、拍照、调节 ISP 参数。

## 硬件

| 通道 | MIPI Host | I2C Bus | I2C Addr | GPIO |
|------|-----------|---------|----------|------|
| 左目 | vcon@0    | 6       | 0x32     | 353  |
| 右目 | vcon@2    | 4       | 0x33     | 351  |

相机安装时旋转了 90°，物理基线约 **80 mm**（水平）。

## 编译

```bash
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j4
```

依赖：hobot_mipi_cam（x5 传感器源码）、HBN VPF SDK（`/usr/hobot`）

Python 依赖：

```bash
pip3 install fastapi uvicorn[standard] opencv-python-headless
```

## 运行

### Web 模式（默认）

```bash
# 终端 1：启动 C++ 采集程序（不自动录制，等待 Web 指令）
sudo ./build/stereo_recorder --output-dir /home/sunrise/record_data

# 终端 2：启动 Python Web 服务
python3 web_server.py
```

浏览器访问 `http://<设备IP>:8080`，可以：
- 实时预览左右目画面（MJPEG，10fps，鱼眼原始图）
- 选择录制帧率（1/2/5/10/15/30 fps），点击开始/停止录制
- 拍照保存 PNG（左右各一张，已旋转至正向）
- 触发自动白平衡（ISP 收敛后锁定双目，自动补偿暖色偏移）
- 手动调节曝光时间、模拟增益、数字增益

### 纯命令行模式

```bash
# 启动即录制，Ctrl+C 停止
sudo ./build/stereo_recorder --output-dir /home/sunrise/record_data --no-web

# 指定帧率和时长
sudo ./build/stereo_recorder --output-dir /home/sunrise/record_data --no-web --fps 10 --duration 30

# 全部选项
sudo ./build/stereo_recorder --help
```

输出文件：`stereo_YYYYMMDD_HHMMSS.sraw`

## 工具脚本

### decode_sraw.py — 抽帧预览

```bash
# 每隔 30 帧抽一帧，保存最多 10 对 JPEG，自动旋转至正向
python3 decode_sraw.py <file.sraw> --out-dir /tmp/frames --every 30 --max 10 --rotate
```

### rectify_preview.py — 离线立体矫正

```bash
# 对 sraw 文件做 fisheye undistort + stereo rectify，输出矫正后图像和极线可视化
python3 rectify_preview.py calib.yaml <file.sraw> --frame 0 --out /tmp/rectified.jpg

# 也可以直接传左右图像
python3 rectify_preview.py calib.yaml left.jpg right.jpg --out /tmp/rectified.jpg
```

## 标定文件 calib.yaml

fisheye 模型，OpenCV `cv2.fisheye` API。

| 参数 | 值 |
|------|----|
| 模型 | fisheye (Kannala-Brandt) |
| 图像尺寸（标定空间） | 1280 × 1088（旋转后，宽>高） |
| 基线 | 80.275 mm |
| 立体重投影误差 (RMS) | 0.328 px |

> **注意**：标定在相机旋转 90° 后的图像（1280×1088）上完成。
> sraw 原始图像为 1088×1280，处理时需先顺时针旋转 90° 再进行矫正。

## .sraw 格式

所有整数小端序。

**文件头（32 字节）**

| 偏移 | 类型      | 字段     | 说明                       |
|------|-----------|----------|----------------------------|
| 0    | uint8[8]  | magic    | `SRAW\x00\x01\x00\x00`     |
| 8    | uint32    | version  | 1                          |
| 12   | uint32    | width    | VSE 输出宽度（像素）       |
| 16   | uint32    | height   | VSE 输出高度（像素）       |
| 20   | uint32    | fps      | 帧率                       |
| 24   | uint32    | format   | 0 = NV12                   |
| 28   | uint32    | reserved | 0                          |

**帧头（32 字节，每帧重复）**

| 偏移 | 类型   | 字段         | 说明                        |
|------|--------|--------------|-----------------------------|
| 0    | uint32 | marker       | `0x0F1A4E01`                |
| 4    | uint32 | frame_id     | 单调递增帧号                |
| 8    | uint64 | timestamp_ns | 左目相机硬件时间戳（ns）    |
| 16   | uint64 | sys_ts_ns    | 系统时钟时间戳（ns）        |
| 24   | uint32 | left_size    | 左目 NV12 数据字节数        |
| 28   | uint32 | right_size   | 右目 NV12 数据字节数        |

帧头后紧跟 `left_size` 字节左目 NV12，再跟 `right_size` 字节右目 NV12。

**NV12 内存布局**（`left_size = right_size = width × height × 3 / 2`）：
- Y 平面：`width × height` 字节，行主序
- UV 平面：`width × height / 2` 字节，U/V 交错，半分辨率

## unpack_sraw（C++ 工具）

```bash
./build/unpack_sraw <file.sraw> <output_dir>
```

## 架构

```
[RDK S100]
  stereo_recorder (C++)
    ├── VIN→ISP→VSE 采集
    ├── SyncQueue 双目时间戳同步
    ├── Recorder 写入 .sraw
    └── WebBridge
          ├── POSIX 共享内存 /stereo_preview  →  Python 读取预览帧
          └── Unix Socket /tmp/stereo_ctrl.sock  ←  Python 发送控制命令

  web_server.py (Python FastAPI)
    ├── GET  /stream/left|right   MJPEG 预览流（10fps，鱼眼原始）
    ├── POST /record/start|stop   录制控制（支持指定帧率）
    ├── POST /capture             拍照 PNG（旋转至正向）
    ├── GET/POST /isp             ISP 参数读写
    ├── POST /isp/auto_awb        自动白平衡重收敛并锁定
    └── GET  /                    Web UI（单页，无需安装）
```
