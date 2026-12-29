# ESP32 双轴云台追踪（Pan-Tilt Face Tracker）

用一块 **经典 ESP32** 驱动两个 20KG 舵机，配一个 **USB 摄像头**，在 **PC 端**用 OpenCV 做人脸检测，
把目标始终锁在画面中央；带一个 **左右分栏的网页控制台**（左边实时画面、右边操作）。

> 这个仓库的重点不是"又一个云台追踪"，而是**把踩过的坑和实测数据留全**：
> 检出率、延迟分解、6 种控制律对比、两轴耦合实测。想复刻的人可以少走几天弯路。

![状态](https://img.shields.io/badge/status-working-brightgreen) ![python](https://img.shields.io/badge/python-3.12-blue) ![opencv](https://img.shields.io/badge/opencv-4.14-blue)

## 3 分钟上手

> 先说最容易搞错的一点：**摄像头插电脑，不插 ESP32**。ESP32 只负责收角度、转舵机，视觉全在 PC 上跑。

**需要的东西**（单台约 ¥283，明细见 [docs/COST.md](docs/COST.md)）

| 件 | 规格 | 要点 |
|---|---|---|
| 主控 | 经典 ESP32 + 30P 扩展板 | 扩展板 ¥3.9 够用，不用自己画电源板 |
| 舵机 ×2 | RDS3218 20KG 金属齿 | PAN→GPIO14，TILT→GPIO13，与板子共地 |
| 摄像头 | UVC 免驱 1080p30 广角 | 插电脑 USB，别插板子 |
| 支架 | 两轴亚克力/铝支架 | 本结构是「下=俯仰、上=左右」 |

**四步跑起来**

1. **烧固件（约 1 分钟）**：下 [Release v1.0](https://github.com/wz261012/esp32-gimbal-tracker/releases/tag/v1.0) 里的 `gimbal_ctrl.ino.merged.bin`，用 ESP32 Flash Download Tool 按地址 `0x0` 烧；要改代码就用 Arduino IDE 打开 `firmware/servo-test-web.ino`。
2. **拿到板子 IP**：烧完串口会打印 IP，浏览器能打开 `http://<板子IP>/` 出网页控制台就算通了。
3. **跑电脑端**：`pip install opencv-python numpy` → 改 `pc/gimbal_web.py` 顶部的 `ESP_IP` → `python pc/gimbal_web.py --port 8080`（Windows 直接双击 `pc/start.cmd`）。
4. **点「人脸」**：打开 `http://127.0.0.1:8080`，点「人脸」自动追；只想追某个人就点画面里那张脸（点谁追谁）。

**别踩这三个坑**

- 摄像头同一时刻只能被一个进程打开，先关掉微信/QQ 的视频功能，否则拿到 0 帧；
- Windows 上必须 `cv2.CAP_MSMF`，且不要设 MJPG/FPS 属性，否则取不到帧；
- 背对亮窗户 = 0 检出，7 种预处理都救不回来，只能换朝向或补光。

跑通之后再回来看第五节「关键设计」和 `docs/STAGES.md`，那里才是踩坑换来的细节。



---

## English Summary

An ESP32 drives two 20 KG servos (pan-tilt) while a **PC** does the vision with OpenCV.
A web console shows the camera stream on the left and controls on the right.

- **Detection**: YuNet face (98-100% hit rate), HSV color, template matching (click to lock)
- **Control**: 30 Hz, time-limited angular rate (3.5 deg/step pan, 2 deg/step tilt), 20 px deadband, 0.45 s coasting on detection dropouts
- **Measured**: 100% detection over 30 s (static / slow / fast head movement); axis cross-coupling 1-2%
- **Known limits**: face range 0.6-1.5 m, diagonal fast motion drops detection to ~42%, no human-body tracking
- **Hardware cost**: about ¥283 per unit (servos ¥130, camera ¥108, rest ¥45)
- Docs: `docs/STAGES.md` (full engineering log, Chinese) · `docs/COST.md` (BOM)

> Firmware and PC code comments are in Chinese; identifiers are English.

---

## 实物

![实物](docs/images/hardware.jpg)

> 经典 ESP32 + 30P 扩展板（右下）、两个 RDS3218 20KG 舵机、USB 广角摄像头（橡皮筋固定）。
> 结构是**下=俯仰、上=左右**。

## 界面

![界面](docs/images/ui.png)

> 左：实时画面（带绿框=检测到的目标 / 橙框=模板锁定区）。右：状态条 + 自动追踪四行 + 手动区。
> 截图时摄像头没接（左侧黑屏、状态显示离线），实际运行时左侧是 640×480 实时画面。

## 一、效果（实测，不是估计）

| 场景 | 结果 |
|---|---|
| 人脸追踪，静止 10s | **100%** 检出 |
| 人脸追踪，慢速左右移动 10s | **100%** 检出 |
| 人脸追踪，快速甩头 10s | **100%** 检出（YuNet，侧脸也不丢） |
| 平均跟随误差 | 40-90 px（640×480 画面内） |
| 颜色块追踪（静止） | 93% 检出 |
| 两轴机械耦合 | **1-2%**（可忽略，无需解耦） |
| 端到端延迟 | 约 110 ms（30fps 取帧 + 33ms 控制周期 + 舵机） |

## 二、硬件清单（单台约 ¥283）

| 部件 | 规格 | 参考价 |
|---|---|---|
| 舵机 ×2 | DSSERVO RDS3218 20KG 金属齿 | ¥65 ×2 |
| 摄像头 | UVC 免驱，OV2710，1080p30，3mm/98° 广角，2m 线 | ¥108 |
| 云台支架 | 两轴亚克力/铝支架（含底座、螺丝） | ¥26 |
| 主控 | 经典 ESP32（ESP32-D0WD-V3） | ¥15.2 |
| 扩展板 | ESP32 30P Expansion Board | ¥3.9 |
| 电源 | 90W Type-C 充电器（插扩展板） | 已有 |

### 关于这块 ¥3.9 的 30P 扩展板 —— 完全够用

> 本项目一开始准备自己画电源板，最后直接用这块扩展板跑通了全部需求。

板载肖特基（SS24 级，约 2A）和 47µF 电容，按"大电流舵机"标准看确实偏弱，**但本项目的工况不是大电流**：

| 工况 | 电流特征 | 实测结果 |
|---|---|---|
| 正常追踪（小步跟随 + 200°/s 限速 + 硬限位） | 峰值低、持续时间短 | 连续 30 秒 / 5 分钟测试 **0 次重启** |
| 早期压力测试：两轴同时全速往返（每帧 10°，持续数分钟） | 持续接近峰值 | ❌ 掉压重启（复现过） |

**结论：正常追踪不用换板、不用加电容。** 只有做"两轴全速连续扫描 / 长时间堵转"这类工况，才需要独立 5V/3A 电源。
本项目通过**限速（200°/s）+ 限位（10-170 / 30-150）+ 小步控制**把电流压在了扩展板能力之内。

**接线**：PAN → `GPIO14`，TILT → `GPIO13`，舵机电源取扩展板 5V 与主板**共地**。
摄像头插在**电脑**上（不是 ESP32）—— 这是本项目的核心分工。

### ⚠️ 云台结构：本项目是「下=俯仰、上=左右」（与很多云台相反）

```
        ┌────────────┐
        │ 摄像头      │
        ├────────────┤
        │  上层舵机   │  PAN（水平/左右） → GPIO14
        ├────────────┤
        │  下层舵机   │  TILT（俯仰/上下） → GPIO13   ← 托着整根上轴
        └────────────┘
             底座
```

- 市面很多云台是「下层转左右、上层转上下」，**装法不同，代码里的轴序要跟着改**
- 本结构下：下层（tilt）转的时候，整根上轴跟着倾斜 → 这就是耦合的来源
  （实测只有 1-2%，可忽略，见第五节第 7 条）
- **俯仰舵机是装反的**，所以固件里有 `#define INVERT_TILT 1`（输出取反）
- 实测方向约定（改代码时别弄反）：
  - `pan` 增大 = 相机**左**转（画面内容右移）
  - `tilt` 增大 = 相机**下**压（画面内容上移）
  - 因此 PC 端 `PAN_SIGN = -1`、`TILT_SIGN = +1`

## 三、架构

```
┌──────────┐   USB (UVC 30fps)   ┌─────────────────────────┐
│ USB 摄像头 │ ──────────────────→ │  PC：gimbal_web.py       │
└──────────┘                     │  · OpenCV 检测（YuNet等） │
                                 │  · 控制律（角度→指令）    │
┌──────────┐   TCP 8266 (20Hz)   │  · 网页服务 8080          │
│  ESP32   │ ←────────────────── │  · MJPEG 推流             │
│  双舵机  │   "P90 T90\n"       └─────────────────────────┘
└──────────┘                                ↑ 浏览器
```

**为什么把视觉放 PC**：ESP32 跑不动人脸检测；USB 摄像头直连 PC 延迟最低。
ESP32 只负责"收角度、平滑地转到位"。

## 四、快速开始

### 1. 烧固件
用 Arduino IDE / arduino-cli 打开 `firmware/servo-test-web.ino`，FQBN `esp32:esp32:esp32`。
烧完后板子会：
- 开一个网页控制台（`http://<板子IP>/`）
- 开 **TCP 8266**，接受 `P<角度> T<角度>` 指令
- 支持 **OTA**：`curl -F "file=@xxx.bin" http://<板子IP>/update`

### 2. 跑电脑端
```bash
pip install opencv-python numpy
# 把 pc/gimbal_web.py 顶部的 ESP_IP 改成你板子的 IP
python pc/gimbal_web.py --port 8080
```
浏览器打开 `http://127.0.0.1:8080`（Windows 可双击 `pc/start.cmd`，带自动重启与日志）。

### 3. 用
- 点「人脸」→ 自动跟脸
- **点画面里某张脸** → 只跟这张（"点谁追谁"）
- 点「颜色」+ 选红/黄/绿/蓝 → 追色块
- 点「物体」→ 再点画面 → 按纹理锁定跟随（橙框显示锁定区与匹配分数）

## 五、关键设计（踩坑换来的，别乱改）

### 1. 控制律：按时间限速，不要按帧步进
```
❌ 每帧走 4° → 30fps 就是 120°/s，一有偏差就冲过头 → 丢目标 → 来回摆
✅ 30 Hz 更新，水平单次 ≤3.5°/俯仰 ≤2°（约 105°/60°/s），死区 20px
```
### 2. 丢框惯性（COAST）
检测偶尔漏一帧时，按上次方向继续走 **0.45s** 并逐步衰减 —— 快速移动时不再"停下来等检测"。

### 3. 人脸用 YuNet，不用 Haar
| 检测器 | 静止检出 | 侧脸 | 依赖 |
|---|---|---|---|
| Haar 级联 | 84-99%（抖动大）| 差 | 无 |
| **YuNet（DNN）** | **98-100%** | 支持 | 227KB onnx |

Haar 在逆光/侧脸基本失效；YuNet 稳得多。

### 4. 摄像头必须独占 + 用 MSMF
- 同一时刻**只能一个进程**打开摄像头，否则第二个拿到 0 帧
- Windows 上必须 `cv2.CAP_MSMF`；**不要**设 MJPG/FPS 属性（会导致取不到帧）
- 设 `CAP_PROP_BUFFERSIZE=1` 可省一帧排队延迟

### 5. 分辨率：480p 比 720p 更好
| 分辨率 | 帧率 | 人脸检出 |
|---|---|---|
| **640×480** | 30 | **98-100%** |
| 1280×720 | 30 | 45-65% |

（720p 下相机是裁切+插值，人脸有效像素没变多，反而更差）

### 6. 逆光是致命的
背对亮窗户时，7 种预处理（equalizeHist / gamma / CLAHE / 曝光补偿）**全部 0 检出**。
解决方式只有：换朝向或补光。**这不是算法能救的。**

### 7. 两轴机械耦合可忽略
实测 20° 阶跃：pan→画面 dx=177px，dy=4px；tilt→dy=-175px，dx=3px。
交叉增益 1-2%，所以两轴独立 P 控制就够，不需要 cos(tilt) 补偿。

## 六、TCP 协议（8266）

| 指令 | 说明 |
|---|---|
| `P<n> T<n>\n` | 设置目标角度（0-180，固件内裁剪到限位） |
| `V<n>` | 平滑速度（度/秒） |

固件限位：水平 **10-170°**、俯仰 **30-150°**（可改 `servo-test-web.ino` 顶部常量）。
上电**保持上次位置**，不甩中位。

## 七、已知限制

- 人脸有效距离 **0.6-1.5m**（640×480 + 98° 广角，2m 后框小于 25px 容易丢）
- 斜向快速移动时检出率降到 ~42%（两方向叠加，人脸在画面里跑得远）
- 颜色追踪受面积阈值限制，远距离小色块检不到
- 物体模板跟踪只在**小范围**稳定，快速移动/旋转/遮挡会丢
- 人形（HOG/upperbody）在"坐着/半身"场景**不可用**，实测 0-5%

## 八、目录结构

```
firmware/servo-test-web.ino   固件（WebServer + TCP + OTA + 限位 + 平滑）
pc/gimbal_web.py              电脑端主程序（检测 + 控制 + 网页）
pc/models/…yunet….onnx        YuNet 人脸模型（缺失时自动退回 Haar）
pc/coupling_test.py           两轴耦合测量脚本
pc/start.cmd                  Windows 一键启动（清旧实例/开浏览器/自动重启）
docs/STAGES.md              开发过程、实测数据、失败的尝试（最有参考价值）
docs/COST.md              BOM 与实际价格
```

## 九、第三方许可

- `pc/models/face_detection_yunet_2023mar.onnx` 来自 [OpenCV Zoo · face_detection_yunet](https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet)：**模型文件本身是 MIT**，版权归 `Copyright (c) 2020 Shiqi Yu`，许可全文见 [`pc/models/LICENSE-YuNet.txt`](pc/models/LICENSE-YuNet.txt)。
- 注意区分：MIT 只针对这个模型文件；**OpenCV Zoo 仓库整体是 Apache-2.0**，两个别混。
- 本项目自身代码（Python、固件、网页）：MIT，见 [`LICENSE`](LICENSE)。
- 若把本项目打包成 exe 再分发，除本仓库许可外，还需一并附带 OpenCV（Apache-2.0）与 NumPy（BSD-3-Clause）的许可文本。
