#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gimbal_web.py —— 云台网页控制台（左：视频；右：操作）

一、怎么用
    双击 启动网页控制台.cmd   → 浏览器打开 http://127.0.0.1:8080
    右上「关 / 人脸 / 红 / 绿」切换手动与自动追踪

二、已验证的事实（别乱改）
    · 摄像头必须用 CAP_MSMF；不要设 MJPG/FOURCC/FPS（会取不到帧）
    · 摄像头是独占的：本程序运行期间别的程序打不开它
    · 固件限位：水平 10-170，俯仰 30-150
    · 方向：pan 增大 = 相机左转；tilt 增大 = 相机下压
    · 硬件很稳：固定角度 10 秒画面漂移 < 1 像素

三、控制策略
    5Hz 点动：每 200ms 修正一次，单次最多 10°（先动一下，等它走完）
    —— 这是目前在 100-150ms 延迟下唯一稳的策略；
       换成高频连续控制会因延迟自激而左右乱摆（已实测）
"""
import argparse
import json
import os
import socket
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import cv2
import numpy as np

# ---------------- 配置 ----------------
ESP_IP = "192.168.1.50"      # ← 改成你自己板子的 IP（板子状态页 / 路由器后台能看到）
ESP_PORT = 8266
CAM_INDEX = 0
W, H = 640, 480     # 720p 实测检出更差（65% vs 99%），固定用 480p

PAN_MIN, PAN_MAX = 10, 170
TILT_MIN, TILT_MAX = 30, 150
PAN_SIGN = -1        # 目标偏右 → pan 减小（相机右转）
TILT_SIGN = 1        # 目标偏下 → tilt 增大（相机下压）

UPDATE_HZ = 30.0     # 每帧都更新（30Hz），延迟从 67ms 降到 33ms
MAX_JUMP = 3.5       # 水平单次最多改多少度（30Hz 下约 105°/s）
TILT_JUMP = 2.0      # 俯仰单次最多改多少度（30Hz 下约 60°/s）
KP = 0.020           # 偏差(px) → 角度(deg)
DEADBAND = 20.0      # 死区内不动
SEND_HZ = 20.0       # 向板子发指令的频率

MED_N = 3            # 误差中值滤波帧数
PICK = {"x": None, "y": None}      # 点选指定：只跟离这个点最近的目标
COAST_S = 0.45       # 丢框后按上次方向继续走的时长（秒）
COAST_DECAY = 0.75   # 每次修正时步长衰减

COLOR_RANGES = {
    "red":   [((0, 150, 60), (8, 255, 255)), ((172, 150, 60), (179, 255, 255))],
    "yellow": [((20, 120, 90), (36, 255, 255))],
    "green": [((40, 90, 60), (85, 255, 255))],
    "blue":  [((95, 120, 60), (130, 255, 255))],
}

lock = threading.Lock()
STATE = {
    "pan": 90.0, "tilt": 90.0,
    "tcp": False, "fps": 0.0,
    "track": False, "tracker": "off",
    "slew": 100, "ex": 0.0, "ey": 0.0, "box": None,
    "tilt_freeze": False, "hits": 0, "frames": 0,
    "color": "red", "mil": False, "score": 0.0,
}
FRAME = {"jpeg": None}
EXH = deque(maxlen=MED_N)
EYH = deque(maxlen=MED_N)
LAST = {"upd": 0.0, "seen": 0.0}


# ---------------- 板子连接 ----------------
class Esp:
    def __init__(self, ip, port):
        self.ip, self.port = ip, port
        self.sock = None
        self.connected = False
        threading.Thread(target=self._loop, daemon=True).start()

    def _connect(self):
        try:
            s = socket.create_connection((self.ip, self.port), timeout=2)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.sock, self.connected = s, True
            print(f"[tcp] connected {self.ip}:{self.port}")
        except Exception as e:
            self.connected = False
            print(f"[tcp] connect failed: {e}")

    def _loop(self):
        period = 1.0 / SEND_HZ
        last = (None, None)
        while True:
            if not self.connected:
                self._connect()
                time.sleep(0.7)
                continue
            with lock:
                p, t = int(STATE["pan"]), int(STATE["tilt"])
            if (p, t) != last:
                try:
                    self.sock.sendall(f"P{p} T{t}\n".encode())
                    last = (p, t)
                except Exception:
                    self.connected = False
                    try:
                        self.sock.close()
                    except Exception:
                        pass
            time.sleep(period)

    def send_raw(self, text):
        if self.connected:
            try:
                self.sock.sendall((text + "\n").encode())
            except Exception:
                self.connected = False


# ---------------- 检测 ----------------
class Detector:
    """人脸 / 颜色 / 人形 三种检测；物体（模板）在追踪函数里处理"""

    def __init__(self):
        path = os.path.join(cv2.data.haarcascades, "haarcascade_frontalface_default.xml")
        self.face = cv2.CascadeClassifier(path)
        # 人脸：优先用 OpenCV 官方 YuNet（DNN，比 Haar 稳，支持侧脸）
        self.yunet = None
        try:
            here = os.path.dirname(os.path.abspath(__file__))
            cands = [os.path.join(here, "face_detection_yunet_2023mar.onnx"),
                     os.path.join(here, "models", "face_detection_yunet_2023mar.onnx")]
            mp = next((c for c in cands if os.path.exists(c)), cands[-1])
            if os.path.exists(mp):
                self.yunet = cv2.FaceDetectorYN.create(mp, "", (640, 480), 0.6, 0.3, 5000)
                print("[face] YuNet 已加载")
            else:
                print("[face] 未找到 YuNet 模型，用 Haar")
        except Exception as e:
            print(f"[face] YuNet 加载失败（{e}），用 Haar")
        self.last_c = None
        self.last_t = 0.0
        self.last_box = None      # 上一次的框，用来划 ROI
        # 人形：上半身级联（HOG 只认全身站姿，坐着认不出，已实测淘汰）
        up = os.path.join(cv2.data.haarcascades, "haarcascade_upperbody.xml")
        self.upper = cv2.CascadeClassifier(up)

    def _pick(self, boxes, gate=300.0):
        """点选优先；否则有历史位置时选最近的，避免在候选之间来回跳"""
        if not boxes:
            return None
        if PICK["x"] is not None:
            px, py = PICK["x"], PICK["y"]
            boxes.sort(key=lambda b: (b[0] + b[2] / 2 - px) ** 2 + (b[1] + b[3] / 2 - py) ** 2)
            b = boxes[0]
            d = ((b[0] + b[2] / 2 - px) ** 2 + (b[1] + b[3] / 2 - py) ** 2) ** 0.5
            if d > 260:                 # 离点选处太远，视为该目标不在了
                return None
            self.last_c = (b[0] + b[2] / 2, b[1] + b[3] / 2)
            self.last_t = time.time()
            self.last_box = (int(b[0]), int(b[1]), int(b[2]), int(b[3]))
            return b
        if self.last_c is not None and (time.time() - self.last_t) < 2.0:
            lx, ly = self.last_c
            boxes.sort(key=lambda b: (b[0] + b[2] / 2 - lx) ** 2 + (b[1] + b[3] / 2 - ly) ** 2)
            b = boxes[0]
            if ((b[0] + b[2] / 2 - lx) ** 2 + (b[1] + b[3] / 2 - ly) ** 2) ** 0.5 > gate:
                return None
        else:
            b = max(boxes, key=lambda z: z[2] * z[3])
        self.last_c = (b[0] + b[2] / 2, b[1] + b[3] / 2)
        self.last_t = time.time()
        self.last_box = (int(b[0]), int(b[1]), int(b[2]), int(b[3]))
        return b

    def _roi(self, w, h):
        """上一帧框的 2 倍范围，裁到画面内；没有历史就返回全屏"""
        if self.last_box is None or (time.time() - self.last_t) > 1.0:
            return 0, 0, w, h
        x, y, bw, bh = self.last_box
        cx, cy = x + bw / 2, y + bh / 2
        half = max(bw, bh)            # 半径 = 框大小 → 覆盖 2 倍范围
        x0 = max(0, int(cx - half)); y0 = max(0, int(cy - half))
        x1 = min(w, int(cx + half)); y1 = min(h, int(cy + half))
        if x1 - x0 < 60 or y1 - y0 < 60:
            return 0, 0, w, h
        return x0, y0, x1, y1

    def detect(self, frame, mode, color="red"):
        if mode == "off":
            return None
        h0, w0 = frame.shape[:2]
        bx0, by0, bx1, by1 = self._roi(w0, h0)
        crop = frame[by0:by1, bx0:bx1] if (bx0 or by0 or bx1 < w0 or by1 < h0) else frame
        b = self._detect_in(crop, mode, color)
        if b is not None:
            g = (int(b[0] + bx0), int(b[1] + by0), int(b[2]), int(b[3]))
            self.last_box = g          # 存全屏坐标，供下一帧划 ROI
            return g
        # ROI 里没找到 → 全屏再找一次（保证能重新捕获）
        if crop is not frame:
            b = self._detect_in(frame, mode, color)
            if b is not None:
                self.last_box = (int(b[0]), int(b[1]), int(b[2]), int(b[3]))
                return b
        return None

    def _detect_in(self, frame, mode, color="red"):

        if mode == "face":
            if self.yunet is not None:
                hh, ww = frame.shape[:2]
                self.yunet.setInputSize((ww, hh))
                _ret, faces = self.yunet.detect(frame)
                boxes = []
                if faces is not None:
                    for f in faces:
                        if float(f[-1]) >= 0.6:
                            boxes.append((int(f[0]), int(f[1]), int(f[2]), int(f[3])))
                return self._pick(boxes)
            gray = cv2.equalizeHist(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            small = cv2.resize(gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
            faces = self.face.detectMultiScale(small, 1.1, 5, minSize=(35, 35))
            return self._pick([(x * 2, y * 2, w * 2, h * 2) for (x, y, w, h) in faces])

        if mode == "human":
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            sc = 0.6
            small = cv2.resize(gray, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA)
            rs = self.upper.detectMultiScale(small, 1.05, 3, minSize=(60, 60))
            boxes = [(int(x / sc), int(y / sc), int(w / sc), int(h / sc)) for (x, y, w, h) in rs]
            return self._pick(boxes, gate=400.0)

        # color
        lo_hi = COLOR_RANGES.get(color, COLOR_RANGES["red"])
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in lo_hi:
            mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cands = []
        for c in cnts:
            a = cv2.contourArea(c)
            if a < 2000 or a > 80000:
                continue
            bx, by, bw, bh = cv2.boundingRect(c)
            if not (0.6 <= bw / max(1, bh) <= 1.7):
                continue
            cands.append((bx, by, bw, bh))
        # 和人脸一样：有历史就选最近的（100px 内），避免在几个同色块之间跳
        return self._pick(cands, gate=100.0)


# ---------------- 物体（模板匹配） ----------------
TPL = {"img": None, "box": None, "score": 0.0, "age": 0}


def tpl_lock(frame, box):
    g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    x, y, w, h = [int(v) for v in box]
    x, y = max(0, x), max(0, y)
    w = min(w, g.shape[1] - x)
    h = min(h, g.shape[0] - y)
    if w < 30 or h < 30:
        return False
    TPL["img"] = g[y:y + h, x:x + w].copy()
    TPL["box"] = (x, y, w, h)
    TPL["age"] = 0
    return True


def tpl_update(frame):
    if TPL["img"] is None or TPL["box"] is None:
        return None
    g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    x, y, w, h = TPL["box"]
    pad = 80
    x0, y0 = max(0, x - pad), max(0, y - pad)
    x1, y1 = min(g.shape[1], x + w + pad), min(g.shape[0], y + h + pad)
    if x1 - x0 < w + 8 or y1 - y0 < h + 8:
        return None
    roi = g[y0:y1, x0:x1]
    res = cv2.matchTemplate(roi, TPL["img"], cv2.TM_CCOEFF_NORMED)
    _, score, _, loc = cv2.minMaxLoc(res)
    TPL["score"] = float(score)
    if score < 0.45:
        return None
    nx, ny = x0 + loc[0], y0 + loc[1]
    TPL["box"] = (nx, ny, w, h)
    TPL["age"] += 1
    if TPL["age"] % 40 == 0:
        patch = g[ny:ny + h, nx:nx + w]
        if patch.shape[:2] == (h, w):
            TPL["img"] = patch.copy()
    return (nx, ny, w, h)


# ---------------- 取帧 + 追踪 ----------------
def open_camera():
    for name, api in (("MSMF", cv2.CAP_MSMF), ("DSHOW", cv2.CAP_DSHOW)):
        cap = cv2.VideoCapture(CAM_INDEX, api)
        if not cap.isOpened():
            cap.release()
            continue
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
        try:
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # 不取排队旧帧，减一帧延迟
        except Exception:
            pass
        t0 = time.time()
        while time.time() - t0 < 2.5:
            ok, f = cap.read()
            if ok and f is not None:
                print(f"[cam] {name} ok {f.shape[1]}x{f.shape[0]}")
                for _ in range(15):
                    cap.read()
                return cap, name
            time.sleep(0.05)
        print(f"[cam] {name} 无帧，换下一个")
        cap.release()
    return None, None


def capture_loop(det):
    cap, backend = open_camera()
    if cap is None:
        print("[cam] 所有后端都失败")
        return
    n = 0
    t0 = time.time()
    fails = 0
    while True:
        ok, f = cap.read()
        if not ok:
            fails += 1
            if fails > 300:
                print("[cam] 设备失联，重开")
                cap.release()
                time.sleep(1.0)
                cap, backend = open_camera()
                if cap is None:
                    print("[cam] 重开失败")
                    return
                fails = 0
            time.sleep(0.02)
            continue
        fails = 0
        n += 1
        if n % 30 == 0:
            with lock:
                STATE["frames"] = n
                STATE["fps"] = 30.0 / max(0.001, time.time() - t0)
            t0 = time.time()

        with lock:
            mode = STATE["tracker"] if STATE["track"] else "off"
            color = STATE["color"]
        box = None
        try:
            if mode == "template":
                box = tpl_update(f)
                if box is None:
                    with lock:
                        STATE["mil"] = False
                        if TPL["img"] is None:
                            mode = "off"
            else:
                box = det.detect(f, mode, color)
        except Exception as e:
            print(f"[det] error: {e}")
            box = None
        now = time.time()

        if box:
            x, y, w, h = int(box[0]), int(box[1]), int(box[2]), int(box[3])
            cx, cy = int(x + w / 2), int(y + h / 2)
            EXH.append(cx - W / 2)
            EYH.append(cy - H / 2)
            ex = float(np.median(EXH))
            ey = float(np.median(EYH))
            LAST["seen"] = now
            with lock:
                STATE["hits"] += 1
                STATE["box"] = (int(x), int(y), int(w), int(h))
                STATE["score"] = TPL.get("score", 0.0)
                STATE["ex"], STATE["ey"] = ex, ey
                if STATE["track"] and (now - LAST["upd"] >= 1.0 / UPDATE_HZ):
                    LAST["upd"] = now
                    if abs(ex) > DEADBAND:
                        d = max(-MAX_JUMP, min(MAX_JUMP, KP * ex))
                        LAST["d"] = d                      # 记住这一步，丢框时沿用
                        LAST["dsign"] = 1 if ex > 0 else -1
                        STATE["pan"] = max(PAN_MIN, min(PAN_MAX, STATE["pan"] + PAN_SIGN * d))
                    if (not STATE["tilt_freeze"]) and abs(ey) > DEADBAND:
                        d = max(-TILT_JUMP, min(TILT_JUMP, KP * ey))
                        STATE["tilt"] = max(TILT_MIN, min(TILT_MAX, STATE["tilt"] + TILT_SIGN * d))
            if mode == "template":
                cv2.rectangle(f, (x, y), (x + w, y + h), (0, 165, 255), 2)   # 橙 = 模板锁定
                cv2.putText(f, f"LOCK {TPL.get('score', 0):.2f}", (x, max(14, y - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 1)
            else:
                cv2.rectangle(f, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.line(f, (W // 2, H // 2), (cx, cy), (0, 0, 255), 2)
        else:
            with lock:
                STATE["box"] = None
                # 识别没跟上的间隙：沿用上次方向继续走一小段，逐渐减速
                gap = now - LAST["seen"] if LAST["seen"] else 99.0
                if STATE["track"] and gap < COAST_S and LAST.get("d", 0.0) > 0.5:
                    if now - LAST["upd"] >= 1.0 / UPDATE_HZ:
                        LAST["upd"] = now
                        d = LAST["d"] * COAST_DECAY
                        LAST["d"] = d
                        STATE["pan"] = max(PAN_MIN, min(PAN_MAX,
                                          STATE["pan"] + PAN_SIGN * LAST["dsign"] * d))

        with lock:
            cv2.putText(f, f"pan={STATE['pan']:.0f} tilt={STATE['tilt']:.0f} {backend}",
                        (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.putText(f, "TRACK" if STATE["track"] else "MANUAL",
                        (8, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 200, 255) if STATE["track"] else (180, 180, 180), 2)
        FRAME["raw"] = f
        try:
            ok, buf = cv2.imencode(".jpg", f, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                FRAME["jpeg"] = buf.tobytes()
        except Exception as e:
            print(f"[enc] error: {e}")


PAGE = """<!DOCTYPE html><html lang="zh"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>云台控制台</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#0b0f14;color:#cfe3e3;font-family:system-ui,-apple-system,sans-serif;height:100vh;overflow:hidden}
#app{display:flex;height:100vh}
#left{flex:1;background:#000;display:flex;align-items:center;justify-content:center;min-width:0}
#left img{max-width:100%;max-height:100%;object-fit:contain}
#right{width:400px;flex:0 0 400px;padding:10px;border-left:1px solid #223141;
  display:flex;flex-direction:column;gap:8px;overflow:hidden}
h1{font-size:15px;margin:0;display:flex;align-items:center;gap:8px}
h1 .badge{font-size:11px;color:#8fb6c6;font-weight:400}
.small{font-size:11px;color:#8fb6c6}
/* 角度 + 状态：紧凑一行 */
.top{display:flex;align-items:center;gap:10px;background:#121a24;border:1px solid #223141;
  border-radius:9px;padding:8px 10px}
.top .ang{text-align:center;min-width:58px}
.top .ang .k{font-size:10px;color:#8fb6c6}
.top .ang .v{font-size:22px;font-weight:700;color:#7ef0a8;font-variant-numeric:tabular-nums;line-height:1.1}
.top .sep{width:1px;height:30px;background:#223141}
.top .st{display:grid;grid-template-columns:1fr 1fr;gap:0 10px;font-size:11px;color:#8fb6c6;flex:1}
.top .st b{color:#cfe3e3;font-weight:500;font-variant-numeric:tabular-nums}
/* 追踪区：占一半高度，留出扩展空间 */
#track{flex:1 1 50%;min-height:180px;display:flex;flex-direction:column;
  background:#121a24;border:1px solid #223141;border-radius:10px;padding:10px;gap:8px}
#track h3{margin:0;font-size:12px;color:#8fb6c6;font-weight:500}
#track .modes{display:grid;grid-template-columns:repeat(4,1fr);gap:6px}
#track .cat{flex:1;display:flex;flex-direction:column;justify-content:center;gap:5px;
  border-top:1px solid #1c2836;padding-top:6px}
#track .cat:first-of-type{border-top:0;padding-top:0}
#track .cat .row1{display:flex;align-items:center;gap:8px}
#track .cat .lbl{font-size:12px;color:#8fb6c6;min-width:34px}
#track .cat .opts{display:flex;gap:5px;flex-wrap:wrap}
#track .cat .sub{font-size:10px;color:#4a6070;padding-left:42px}
#track .cat .sub.unv{color:#a04444}
#track .lbl.unv{color:#e05656}
#track .btn.unv{color:#e05656;border-color:#5a2b2b}
#track .lbl.ok{color:#7ef0a8}
#track .btn.ok{color:#7ef0a8;border-color:#2f5a3d}
/* 手动区：压小 */
#manual{flex:0 0 auto;background:#121a24;border:1px solid #223141;border-radius:10px;padding:8px 10px}
#manual h3{margin:0 0 6px;font-size:12px;color:#8fb6c6;font-weight:500}
.padrow{display:flex;align-items:center;gap:8px}
.pad{display:grid;grid-template-columns:repeat(3,34px);grid-template-rows:repeat(3,28px);gap:4px}
.pad button{border-radius:7px;border:1px solid #2b4152;background:#16222e;color:#cfe3e3;
  font-size:13px;cursor:pointer;padding:0}
.pad button:active{background:#21374a}
.pad .sp{visibility:hidden;border:0;background:none}
.ctl{display:flex;flex-direction:column;gap:5px;flex:1}
.ctl .line{display:flex;align-items:center;gap:5px;font-size:11px;color:#8fb6c6}
.btn{padding:6px 8px;border-radius:7px;border:1px solid #2b4152;background:#16222e;
  color:#cfe3e3;font-size:12px;cursor:pointer;text-align:center;white-space:nowrap}
.btn.on{border-color:#3ddc84;color:#7ef0a8}
select{background:#0e1720;color:#cfe3e3;border:1px solid #2b4152;border-radius:6px;padding:4px 6px;font-size:12px}
</style></head><body><div id="app">
<div id="left"><img id="video" src="/stream" title="点画面 = 锁定该位置（物体模式）" onclick="pickTarget(event)"></div>
<div id="right">
  <h1>云台控制台 <span class="badge" id="conn">--</span></h1>

  <div class="top">
    <div class="ang"><div class="k">水平</div><div class="v" id="pan">--</div></div>
    <div class="ang"><div class="k">俯仰</div><div class="v" id="tilt">--</div></div>
    <div class="sep"></div>
    <div class="st">
      <div>TCP <b id="tcp">--</b></div>
      <div>帧率 <b id="fps">--</b></div>
      <div>模式 <b id="mode">--</b></div>
      <div>偏差 <b id="err">--</b></div>
    </div>
  </div>

  <div id="track">
    <h3 style="display:flex;justify-content:space-between;align-items:center">
      <span>自动追踪</span>
      <button class="btn" id="bt_off" onclick="setTrack('off')" style="padding:2px 10px">关</button>
    </h3>

    <div class="cat">
      <div class="row1">
        <span class="lbl ok">人脸</span>
        <div class="opts"><button class="btn ok" id="bt_face" onclick="setTrack('face')">跟脸</button></div>
      </div>
    </div>

    <div class="cat">
      <div class="row1">
        <span class="lbl ok">颜色</span>
        <div class="opts">
          <button class="btn" id="ct_red"    onclick="setColor('red')">红</button>
          <button class="btn" id="ct_yellow" onclick="setColor('yellow')">黄</button>
          <button class="btn" id="ct_green"  onclick="setColor('green')">绿</button>
          <button class="btn" id="ct_blue"   onclick="setColor('blue')">蓝</button>
        </div>
      </div>
      <div class="sub">同类色干扰时会跳，尽量只留一个目标</div>
    </div>

    <div class="cat">
      <div class="row1">
        <span class="lbl unv">人形</span>
        <div class="opts"><button class="btn unv" id="bt_human" onclick="setTrack('human')">跟人</button></div>
      </div>
      <div class="sub unv">不适用：坐着/半身认不出（实测 5%），跟人请用「人脸」</div>
    </div>

    <div class="cat">
      <div class="row1">
        <span class="lbl unv">物体</span>
        <div class="opts">
          <button class="btn unv" id="bt_template" onclick="setTrack('template')">模板跟随</button>
          <button class="btn unv" onclick="lockTarget()">锁定</button>
        </div>
      </div>
      <div class="sub unv">点画面里要跟的东西即可锁定（橙框=锁定区），小范围稳定</div>
    </div>
  </div>

  <div id="manual">
    <h3>手动</h3>
    <div class="padrow">
      <div class="pad">
        <button class="sp"></button><button onclick="jog(1,-1)">&#9650;</button><button class="sp"></button>
        <button onclick="jog(0,-1)">&#9664;</button><button class="sp"></button><button onclick="jog(0,1)">&#9654;</button>
        <button class="sp"></button><button onclick="jog(1,1)">&#9660;</button><button class="sp"></button>
      </div>
      <div class="ctl">
        <div class="line">
          <button class="btn" style="flex:1" onclick="home(0)">水平回中</button>
          <button class="btn" style="flex:1" onclick="home(1)">俯仰回中</button>
        </div>
        <div class="line">
          步进 <select id="step"><option>5</option><option>15</option><option>20</option><option>45</option></select>
          平滑 <select id="slewsel"><option>40</option><option>60</option><option selected>100</option><option>150</option><option>200</option></select>
          <button class="btn" onclick="applySlew()">应用</button>
        </div>
      </div>
    </div>
  </div>
</div></div>
<script>
function stepVal(){return parseInt(document.getElementById('step').value,10)||5;}
function jog(ch,dir){fetch('/api/cmd?ch='+ch+'&do=step&deg='+(dir*stepVal())).catch(function(){});}
function home(ch){fetch('/api/cmd?ch='+ch+'&do=home').catch(function(){});}
function applySlew(){fetch('/api/slew?v='+document.getElementById('slewsel').value).catch(function(){});}
function setTrack(m,c){
  c = c || 'red';
  fetch('/api/track?mode='+m+'&color='+c).catch(function(){});
}
function setColor(c){ fetch('/api/track?mode=color&color='+c).catch(function(){}); }
function lockTarget(){fetch('/api/lock').catch(function(){});}
function pickTarget(ev){
  var img=document.getElementById('video');
  if(!img.naturalWidth) return;
  var r=img.getBoundingClientRect();
  var scale=Math.min(r.width/img.naturalWidth, r.height/img.naturalHeight);
  var dw=img.naturalWidth*scale, dh=img.naturalHeight*scale;
  var ox=r.left+(r.width-dw)/2, oy=r.top+(r.height-dh)/2;
  var x=(ev.clientX-ox)/scale, y=(ev.clientY-oy)/scale;
  if(x<0||y<0||x>img.naturalWidth||y>img.naturalHeight) return;
  fetch('/api/lock?x='+Math.round(x)+'&y='+Math.round(y)+'&size=120').catch(function(){});
}
function tick(){
  fetch('/api/status').then(function(r){return r.json()}).then(function(j){
    document.getElementById('pan').textContent=Math.round(j.pan);
    document.getElementById('tilt').textContent=Math.round(j.tilt);
    document.getElementById('tcp').textContent=j.tcp?'已连':'断开';
    document.getElementById('conn').textContent=j.tcp?'在线':'离线';
    document.getElementById('fps').textContent=j.fps.toFixed(0);
    document.getElementById('mode').textContent=j.track?j.tracker:'手动';
    document.getElementById('err').textContent=Math.round(j.ex)+','+Math.round(j.ey);
    curMode = j.tracker;
    var pk = j.pick && j.pick[0]!==null;
    document.getElementById('conn').textContent=(j.tcp?'在线':'离线')+(pk?' · 已指定目标':'');
    ['off','face','human','template'].forEach(function(m){
      var el=document.getElementById('bt_'+m);
      if(el) el.className='btn'+(j.tracker===m?' on':'');
    });
    ['red','yellow','green','blue'].forEach(function(c){
      var el=document.getElementById('ct_'+c);
      if(el) el.className='btn'+((j.tracker==='color'&&j.color===c)?' on':'');
    });
  }).catch(function(){
    document.getElementById('conn').textContent='断线';
  });
  setTimeout(tick,700);
}
tick();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path == "/":
            body = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif u.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=fr")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while True:
                    jpg = FRAME["jpeg"]
                    if jpg:
                        self.wfile.write(b"--fr\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpg)).encode() + b"\r\n\r\n")
                        self.wfile.write(jpg)
                        self.wfile.write(b"\r\n")
                    time.sleep(0.033)
            except Exception:
                return
        elif u.path == "/api/status":
            with lock:
                d = dict(STATE)
                d["tcp"] = ESP.connected
                d["pick"] = [PICK["x"], PICK["y"]]
            body = json.dumps(d).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif u.path == "/api/cmd":
            ch = int(q.get("ch", ["0"])[0])
            do = q.get("do", ["step"])[0]
            deg = int(q.get("deg", ["5"])[0])
            with lock:
                lo, hi = (PAN_MIN, PAN_MAX) if ch == 0 else (TILT_MIN, TILT_MAX)
                key = "pan" if ch == 0 else "tilt"
                if do == "step":
                    STATE[key] = max(lo, min(hi, STATE[key] + deg))
                elif do == "home":
                    STATE[key] = 90.0
            self._ok()
        elif u.path == "/api/slew":
            with lock:
                STATE["slew"] = int(q.get("v", ["100"])[0])
            self._ok()
        elif u.path == "/api/track":
            mode = q.get("mode", ["off"])[0]
            color = q.get("color", [None])[0]
            with lock:
                if color:
                    STATE["color"] = color
                STATE["tracker"] = mode
                STATE["track"] = (mode != "off")
                if mode in ("off", "template"):
                    PICK["x"] = PICK["y"] = None
                if mode == "template":
                    STATE["mil"] = (TPL["img"] is not None)
            EXH.clear()
            EYH.clear()
            self._ok()
        elif u.path == "/api/pick":
            try:
                PICK["x"] = float(q["x"][0]); PICK["y"] = float(q["y"][0])
                print(f"[pick] target ({PICK['x']:.0f},{PICK['y']:.0f})")
            except Exception:
                PICK["x"] = PICK["y"] = None
            self._ok()
        elif u.path == "/api/pick_clear":
            PICK["x"] = PICK["y"] = None
            self._ok()
        elif u.path == "/api/lock":
            side = int(q.get("size", ["120"])[0])
            if "x" in q and "y" in q:
                cxp = int(float(q["x"][0]))
                cyp = int(float(q["y"][0]))
                box = (cxp - side // 2, cyp - side // 2, side, side)
            else:
                with lock:
                    b = STATE["box"]
                box = b if b else (W // 2 - side // 2, H // 2 - side // 2, side, side)
            try:
                raw = FRAME.get("raw")
                if raw is None:
                    raise RuntimeError("还没有图像帧")
                okk = tpl_lock(raw, box)
                with lock:
                    STATE["mil"] = bool(okk)
                    if okk:
                        STATE["tracker"] = "template"
                        STATE["track"] = True
                print(f"[tpl] lock {box} ok={okk}")
            except Exception as e:
                print(f"[tpl] lock failed: {e}")
            self._ok()
        elif u.path == "/api/unlock":
            TPL["img"] = None
            TPL["box"] = None
            with lock:
                STATE["mil"] = False
            self._ok()
        else:
            self.send_error(404)

    def _ok(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/plain")
        self.send_header("Content-Length", "2")
        self.end_headers()
        self.wfile.write(b"ok")


ESP = None


def main():
    global ESP
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default=ESP_IP)
    ap.add_argument("--port", type=int, default=8080)
    args = ap.parse_args()
    ESP = Esp(args.ip, ESP_PORT)
    threading.Thread(target=capture_loop, args=(Detector(),), daemon=True).start()
    srv = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    print(f"[web] http://127.0.0.1:{args.port}")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
