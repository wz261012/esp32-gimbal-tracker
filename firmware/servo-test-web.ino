/*
 * servo-test-web.ino — 舵机网页测试台（经典 ESP32）· 双轴 · 同步 HTTP 版
 *
 * v6：
 *   · 限位 10°-170°（防止顶死堵转把板子打死）
 *   · 回到同步 WebServer（异步 WebSocket 版在高频命令下会 panic）
 *   · 硬件 LEDC 50Hz（不受 WiFi 中断影响）
 *   · 固定 IP <board-ip> + 掉线重连 + 60s 重启
 *
 * 网页：http://<board-ip>
 * 接线：1 号信号→GPIO13，2 号→GPIO14；舵机 V+ 外部 5-6V，GND 共地
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <ArduinoOTA.h>

// ===== 网络 =====
const char *DEF_SSID = "YOUR_WIFI_SSID";      // ← 改成你的 2.4G WiFi 名
const char *DEF_PASS = "YOUR_WIFI_PASSWORD";  // ← 改成你的 WiFi 密码
const char *AP_SSID  = "ServoTest";
const char *AP_PASS  = "12345678";

IPAddress STATIC_IP(192, 168, 1, 109);
IPAddress STATIC_GW(192, 168, 1, 1);
IPAddress STATIC_MASK(255, 255, 255, 0);
IPAddress STATIC_DNS(192, 168, 1, 1);

// ===== 舵机 =====
#define SERVO_COUNT 2
const int SERVO_PIN[SERVO_COUNT] = { 14, 13 };   // ch0=PAN(GPIO14) ch1=TILT(GPIO13)
const int PULSE_MIN = 500, PULSE_MAX = 2500;

const int ANGLE_MIN = 10;      // 水平限位（ch0）
const int ANGLE_MAX = 170;
const int TILT_MIN  = 30;      // 俯仰限位（ch1，2026-11-20 用户要求收窄）
const int TILT_MAX  = 150;

/* 每轴限位查表：0=水平，1=俯仰 */
inline int axMin(int i) { return i == 0 ? ANGLE_MIN : TILT_MIN; }
inline int axMax(int i) { return i == 0 ? ANGLE_MAX : TILT_MAX; }
const int ANGLE_HOME = 90;

int stepDeg = 5, holdDegPerSec = 30;
int curAngle[SERVO_COUNT] = { ANGLE_HOME, ANGLE_HOME };
int dirArr[SERVO_COUNT]   = { 0, 0 };
int tgtAngle[SERVO_COUNT] = { ANGLE_HOME, ANGLE_HOME };   /* 目标角：所有指令只改它 */
int slewDps = 100;                                          /* 平滑速度 度/秒 */
float accMove[SERVO_COUNT] = { 0, 0 };                     /* 平滑累加器 */
unsigned long lastSaveMs = 0;
float accArr[SERVO_COUNT] = { 0, 0 };
unsigned long lastHoldMs[SERVO_COUNT] = { 0, 0 };
unsigned long lastMoveMs = 0;

Preferences prefs;
WebServer server(80);
WiFiServer tcp(8266);
WiFiClient tcpClient;
String tcpBuf;
int tcpCmdCount = 0;
bool portalMode = false;
/* 技术规范 §1.2 预置 WiFi 名单（最多 5 个） */
struct WifiCred { char ssid[33]; char pass[65]; };
WifiCred wifiList[5];
int  wifiCount = 0, wifiIdx = 0;
bool wifiUp = false, wifiDone = false;
unsigned long wifiTryMs = 0;

// ===== 舵机输出 =====
inline uint32_t angleToDuty(int a) {
  a = constrain(a, ANGLE_MIN, ANGLE_MAX);   /* 归一化 0-180 */
  int us = PULSE_MIN + (PULSE_MAX - PULSE_MIN) * a / 180;
  return (uint32_t)us * 65536UL / 20000UL;
}
#define INVERT_TILT 1   // 俯仰舵机装反，输出取反
void servoWrite(int i) {
  int a = curAngle[i];
  if (i == 1 && INVERT_TILT) a = 180 - a;
  ledcWrite(SERVO_PIN[i], angleToDuty(a));
}

// ===== 运动更新 =====
/* ===================== TCP 8266（电脑端追踪用） =====================
   电脑 → 板：  P<水平> T<俯仰> V<ms/度>
   板 → 电脑：  ACK <p> <t> <v>（每 10 条） / LOG <文本> / ERR <原因>
*/
void logLine(const String &msg) {
  Serial.println(msg);
  if (tcpClient && tcpClient.connected()) { tcpClient.print("LOG "); tcpClient.println(msg); }
}

void tcpApply(String line) {
  line.trim();
  if (!line.length()) return;

  int p = -999, t = -999, v = -999;
  for (int i = 0; i < (int)line.length(); i++) {
    char kind = 0;
    char c = line[i];
    if (c == 'P' || c == 'p') kind = 'P';
    else if (c == 'T' || c == 't') kind = 'T';
    else if (c == 'V' || c == 'v') kind = 'V';
    if (!kind) continue;
    int j = i + 1;
    while (j < (int)line.length() && line[j] == ' ') j++;
    int st = j;
    if (j < (int)line.length() && (line[j] == '-' || line[j] == '+')) j++;
    while (j < (int)line.length() && isDigit(line[j])) j++;
    if (j > st) {
      long val = line.substring(st, j).toInt();
      if (kind == 'P') p = (int)val;
      else if (kind == 'T') t = (int)val;
      else v = (int)val;
    }
    i = j;
  }
  if (p == -999 && t == -999 && v == -999) {
    if (tcpClient && tcpClient.connected()) tcpClient.println("ERR no P/T/V");
    return;
  }

  if (v != -999) {                       /* V = ms/度 → 换算成 hold 速度（度/秒） */
    int ms = constrain(v, 1, 200);
    holdDegPerSec = constrain((int)(1000 / ms), 5, 180);
  }
  if (p != -999) { tgtAngle[0] = constrain(p, axMin(0), axMax(0)); dirArr[0] = 0; }
  if (t != -999) { tgtAngle[1] = constrain(t, axMin(1), axMax(1)); dirArr[1] = 0; }

  tcpCmdCount++;
  if (tcpCmdCount % 10 == 0 && tcpClient && tcpClient.connected()) {
    char a[40];
    snprintf(a, sizeof(a), "ACK %d %d %d", curAngle[0], curAngle[1], holdDegPerSec);
    tcpClient.println(a);
  }
}

void tcpTask() {
  if (tcp.hasClient()) {
    WiFiClient nc = tcp.available();
    if (nc) {
      if (tcpClient && tcpClient.connected()) { tcpClient.stop(); }
      tcpClient = nc;
      tcpClient.setNoDelay(true);
      tcpClient.setTimeout(1);
      tcpBuf = "";
      logLine("client connected");
    }
  }
  if (!tcpClient) return;
  if (!tcpClient.connected()) { tcpClient.stop(); return; }
  while (tcpClient.available()) {
    char c = tcpClient.read();
    if (c == '\n') { tcpApply(tcpBuf); tcpBuf = ""; }
    else if (c != '\r') { if (tcpBuf.length() < 40) tcpBuf += c; else tcpBuf = ""; }
  }
}

void updateMotion() {
  unsigned long now = millis();
  if (lastMoveMs == 0) { lastMoveMs = now; return; }
  float dt = (now - lastMoveMs) / 1000.0f;
  lastMoveMs = now;
  if (dt > 0.5f) dt = 0.5f;

  for (int i = 0; i < SERVO_COUNT; i++) {
    /* 长按：改目标角 */
    if (dirArr[i] != 0 && now - lastHoldMs[i] > 1500) dirArr[i] = 0;
    if (dirArr[i] != 0) {
      accArr[i] += dirArr[i] * holdDegPerSec * dt;
      int whole = (int)accArr[i];
      if (whole != 0) {
        accArr[i] -= whole;
        tgtAngle[i] = constrain(tgtAngle[i] + whole, axMin(i), axMax(i));
        if (tgtAngle[i] <= axMin(i) || tgtAngle[i] >= axMax(i)) dirArr[i] = 0;
      }
    }

    /* 所有来源统一平滑逼近（防跳变、防电流冲击） */
    if (curAngle[i] != tgtAngle[i]) {
      accMove[i] += slewDps * dt;
      int step = (int)accMove[i];
      if (step > 0) {
        accMove[i] -= step;
        if (tgtAngle[i] > curAngle[i]) curAngle[i] = min(tgtAngle[i], curAngle[i] + step);
        else                           curAngle[i] = max(tgtAngle[i], curAngle[i] - step);
        servoWrite(i);
      }
    } else {
      accMove[i] = 0;
    }
  }

  /* 停稳一次就记一次位置（写 flash 只发生在停下那一刻，不在运动中） */
  {
    static bool wasMoving = false;
    static unsigned long lastSave = 0;
    bool moving = (curAngle[0] != tgtAngle[0] || curAngle[1] != tgtAngle[1]);
    if (wasMoving && !moving && (now - lastSave > 3000)) {
      lastSave = now;
      prefs.begin("servo", false);
      prefs.putInt("a0", curAngle[0]);
      prefs.putInt("a1", curAngle[1]);
      prefs.end();
    }
    wasMoving = moving;
  }
}

// ===== 网页 =====
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>云台状态</title><style>
body{margin:0;background:#0b0f14;color:#cfe3e3;font-family:system-ui,-apple-system,sans-serif}
#w{max-width:460px;margin:0 auto;padding:16px}
h1{font-size:18px;margin:4px 0 2px;font-weight:600}
.sub{font-size:12px;color:#6a8798;margin-bottom:14px}
.dot{display:inline-block;width:8px;height:8px;border-radius:50%;background:#3ddc84;margin-right:6px}
.dot.off{background:#c0392b}
.angles{display:flex;gap:10px;margin:10px 0 16px}
.ang{flex:1;background:#121a24;border:1px solid #223141;border-radius:12px;padding:14px;text-align:center}
.ang .lab{font-size:12px;color:#8fb6c6}
.ang .val{font-size:38px;font-weight:700;color:#7ef0a8;line-height:1.15;font-variant-numeric:tabular-nums}
.ang .deg{font-size:16px;color:#7ef0a8}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.cell{background:#121a24;border:1px solid #223141;border-radius:9px;padding:10px 12px}
.cell .k{font-size:11px;color:#8fb6c6}
.cell .v{font-size:15px;color:#cfe3e3;font-variant-numeric:tabular-nums}
.warn{color:#ffb45e}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin:8px 0 4px}
.pad button{padding:15px 0;border-radius:10px;border:1px solid #2b4152;background:#16222e;color:#cfe3e3;font-size:20px;cursor:pointer}
.pad button:active{background:#21374a}
.pad .sp{visibility:hidden;border:0;background:none}
.selrow{display:flex;align-items:center;gap:8px;font-size:13px;color:#8fb6c6;margin-top:6px}
.selrow select{background:#0e1720;color:#cfe3e3;border:1px solid #2b4152;border-radius:8px;padding:8px 10px;font-size:14px}
h3.sec{font-size:13px;color:#8fb6c6;margin:20px 0 6px;font-weight:500}
.row{display:flex;gap:8px;margin-top:14px}
.btn{flex:1;padding:11px;border-radius:9px;border:1px solid #2b4152;background:#16222e;color:#cfe3e3;font-size:14px;text-align:center;text-decoration:none;cursor:pointer}
</style></head><body><div id="w">
<h1>ESP32 云台</h1>
<div class="sub"><span class="dot" id="dot"></span><span id="ip">连接中…</span></div>
<div class="angles">
  <div class="ang"><div class="lab">水平（顶部）</div>
    <div><span class="val" id="pan">--</span><span class="deg">°</span></div></div>
  <div class="ang"><div class="lab">俯仰（底部）</div>
    <div><span class="val" id="tilt">--</span><span class="deg">°</span></div></div>
</div>
<div class="grid">
  <div class="cell"><div class="k">平滑速度</div><div class="v" id="spd">--</div></div>
  <div class="cell"><div class="k">已收指令</div><div class="v" id="cmd">--</div></div>
  <div class="cell"><div class="k">运行时间</div><div class="v" id="up">--</div></div>
  <div class="cell"><div class="k">TCP 连接</div><div class="v" id="tcp">--</div></div>
  <div class="cell"><div class="k">WiFi 信号</div><div class="v" id="rssi">--</div></div>
  <div class="cell"><div class="k">可用内存</div><div class="v" id="heap">--</div></div>
</div>
<h3 class="sec">手动测试</h3>
<div class="pad">
  <button class="sp"></button><button onclick="jog(1,-1)">&#9650;</button><button class="sp"></button>
  <button onclick="jog(0,-1)">&#9664;</button><button class="sp"></button><button onclick="jog(0,1)">&#9654;</button>
  <button class="sp"></button><button onclick="jog(1,1)">&#9660;</button><button class="sp"></button>
</div>
<div class="row" style="margin-top:2px">
  <button class="btn" onclick="home(0)">水平回中</button>
  <button class="btn" onclick="home(1)">俯仰回中</button>
</div>
<div class="selrow">步进
  <select id="step"><option>5</option><option>15</option><option>20</option><option>45</option></select> 度
</div>
<h3 class="sec">平滑速度（度/秒）</h3>
<div class="row">
  <button class="btn" onclick="setSlew(40)">慢 40</button>
  <button class="btn" onclick="setSlew(100)">中 100</button>
  <button class="btn" onclick="setSlew(200)">快 200</button>
</div>
<div class="selrow">自定义
  <select id="slsel"><option>40</option><option>60</option><option selected>100</option><option>150</option><option>200</option><option>300</option></select>
  <button class="btn" style="flex:0 0 90px;padding:9px" onclick="setSlew(parseInt(document.getElementById('slsel').value,10))">应用</button>
</div>
<div class="row">
  <a class="btn" href="/cfg">配网</a>
  <a class="btn" href="/update">升级</a>
</div>
</div>
<script>
function stepVal(){return parseInt(document.getElementById('step').value,10)||5;}
function jog(ch,dir){fetch('/cmd?ch='+ch+'&do=step&deg='+(dir*stepVal())).catch(function(){});}
function home(ch){fetch('/cmd?ch='+ch+'&do=home').catch(function(){});}
function setSlew(v){fetch('/cmd?do=cfg&slew='+v).catch(function(){});}
function fmtUp(s){var m=Math.floor(s/60),h=Math.floor(m/60);
  if(h) return h+'h'+(m%60)+'m'; if(m) return m+'m'+(s%60)+'s'; return s+'s';}
function tick(){
  fetch('/status').then(function(r){return r.json()}).then(function(j){
    document.getElementById('dot').className='dot';
    document.getElementById('ip').textContent=(j.ip||'--')+(j.sta?('  ('+j.sta+')'):'');
    document.getElementById('pan').textContent=j.a[0];
    document.getElementById('tilt').textContent=j.a[1];
    document.getElementById('spd').textContent=j.spd+' °/s';
    document.getElementById('cmd').textContent=j.cmd;
    document.getElementById('up').textContent=fmtUp(j.up);
    document.getElementById('tcp').textContent=j.tcp?'已连接':'未连接';
    document.getElementById('tcp').className='v'+(j.tcp?'':' warn');
    document.getElementById('rssi').textContent=(j.rssi||0)+' dBm';
    document.getElementById('heap').textContent=Math.round(j.heap/1024)+' KB';
  }).catch(function(){
    document.getElementById('dot').className='dot off';
    document.getElementById('ip').textContent='连接断开';
  });
  setTimeout(tick,1000);
}
tick();
</script></body></html>)HTML";

const char PAGECFG[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>云台配网</title><style>
body{margin:0;background:#0b0f14;color:#cfe3e3;font-family:system-ui,sans-serif}
#w{max-width:460px;margin:0 auto;padding:18px}
h1{font-size:18px;color:#7ef0a8;margin:4px 0 12px}
label{display:block;font-size:13px;color:#8fb6c6;margin:14px 0 6px}
input{width:100%;box-sizing:border-box;padding:12px;border-radius:8px;border:1px solid #2b4152;background:#0e1720;color:#cfe3e3;font-size:15px}
.btn{display:block;width:100%;box-sizing:border-box;padding:13px;border-radius:9px;border:1px solid #2b4152;background:#16222e;color:#cfe3e3;font-size:15px;margin-top:14px;text-align:center;text-decoration:none}
p{font-size:12px;color:#6a8798}
</style></head><body><div id="w">
<h1>配网</h1>
<form method="GET" action="/savewifi">
  <label>WiFi 名称（2.4G）</label><input name="ssid" required>
  <label>密码</label><input name="pass" type="password">
  <button class="btn" type="submit">保存并重启</button>
</form>
<p>保存后板子会重启并尝试连接。失败 3 次会进入配网模式。</p>
<a class="btn" href="/">返回状态页</a>
</div></body></html>)HTML";

const char PAGEOTA[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>云台升级</title><style>
body{margin:0;background:#0b0f14;color:#cfe3e3;font-family:system-ui,sans-serif}
#w{max-width:460px;margin:0 auto;padding:18px}
h1{font-size:18px;color:#7ef0a8;margin:4px 0 12px}
.btn{display:block;width:100%;box-sizing:border-box;padding:13px;border-radius:9px;border:1px solid #2b4152;background:#16222e;color:#cfe3e3;font-size:15px;margin-top:14px;text-align:center;text-decoration:none}
p{font-size:13px;color:#8fb6c6}
</style></head><body><div id="w">
<h1>固件升级（OTA）</h1>
<p>选 .ino.bin 上传，约 15 秒，完成后自动重启。</p>
<input type="file" id="f" style="width:100%;margin-top:10px">
<button class="btn" onclick="up()">上传并升级</button>
<div id="msg" style="margin-top:12px;color:#ffb45e"></div>
<script>
function up(){
  var f=document.getElementById('f').files[0];
  if(!f){document.getElementById('msg').textContent='先选文件';return;}
  var fd=new FormData(); fd.append('file',f);
  document.getElementById('msg').textContent='上传中…';
  fetch('/update',{method:'POST',body:fd}).then(function(){document.getElementById('msg').textContent='完成，板子重启中';})
  .catch(function(){document.getElementById('msg').textContent='上传失败';});
}
</script>
<a class="btn" href="/">返回状态页</a>
</div></body></html>)HTML";


const char PORTAL[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="zh"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>配网</title>
<style>body{font-family:-apple-system,"Microsoft YaHei",sans-serif;background:#111;color:#eee;padding:20px}
input{width:100%;padding:12px;margin:6px 0 14px;border-radius:8px;border:1px solid #3a4150;background:#1c1f26;color:#eee;font-size:16px}
button{width:100%;padding:14px;border:0;border-radius:10px;background:#2563eb;color:#fff;font-size:17px}
h1{font-size:18px;color:#4ade80}p{color:#9aa3b2;font-size:13px}</style></head><body>
<h1>给舵机测试台配网</h1><p>填家里 WiFi（2.4G），保存后自动重启。</p>
<form method="GET" action="/save"><label>WiFi 名称</label><input name="ssid" required>
<label>密码</label><input name="pass" type="password"><button type="submit">保存并重启</button></form></body></html>)HTML";

// 用固定缓冲区生成 JSON（不走 String 拼接，减少堆操作与崩溃风险）
char gJson[420];
const char *statusJson() {
  bool sta = (WiFi.status() == WL_CONNECTED);
  snprintf(gJson, sizeof(gJson),
           "{\"a\":[%d,%d],\"up\":%lu,\"rst\":%d,\"heap\":%u,\"ver\":\"v9-ui\","
           "\"spd\":%d,\"cmd\":%d,\"tcp\":%d,\"rssi\":%d,\"ip\":\"%s\",\"sta\":\"%s\"}",
           curAngle[0], curAngle[1],
           (unsigned long)(millis() / 1000),
           (int)esp_reset_reason(),
           (unsigned)ESP.getFreeHeap(),
           slewDps, tcpCmdCount,
           (tcpClient && tcpClient.connected()) ? 1 : 0,
           WiFi.RSSI(),
           sta ? WiFi.localIP().toString().c_str() : "",
           sta ? WiFi.SSID().c_str() : "");
  return gJson;
}

bool trySTA(const String &ssid, const String &pass, int seconds) {
  if (ssid.length() == 0) return false;
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid.c_str(), pass.c_str());
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < (unsigned long)seconds * 1000) { delay(200); Serial.print("."); }
  Serial.println();
  return WiFi.status() == WL_CONNECTED;
}

void startPortal() {
  portalMode = true;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("[portal] http://"); Serial.println(WiFi.softAPIP());
  server.on("/", []() { server.sendHeader("Cache-Control", "no-store");
    server.sendHeader("Connection", "close"); server.send_P(200, "text/html; charset=utf-8", PORTAL); });
  server.on("/save", []() {
    String s = server.arg("ssid"), p = server.arg("pass");
    prefs.begin("servo", false); prefs.putString("ssid", s); prefs.putString("pass", p); prefs.end();
    server.send(200, "text/html; charset=utf-8",
                "<meta charset='utf-8'><body style='background:#111;color:#4ade80;font-family:sans-serif;padding:30px'><h2>已保存，正在重启…</h2></body>");
    delay(1000); ESP.restart();
  });
  server.begin();
}

void startControl() {
  WiFi.setSleep(false);
  Serial.print("[wifi] IP: "); Serial.println(WiFi.localIP());
  Serial.printf("[wifi] sleep=%d rssi=%d\n", (int)WiFi.getSleep(), WiFi.RSSI());
  if (MDNS.begin("servo")) Serial.println("[mdns] servo.local");

  server.on("/", []() { server.sendHeader("Cache-Control", "no-store");
    server.sendHeader("Connection", "close"); server.send_P(200, "text/html; charset=utf-8", PAGE); });

  server.on("/ui", []() { server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Connection", "close"); server.send_P(200, "text/html; charset=utf-8", PAGE); });

server.on("/cfg", []() { server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Connection", "close"); server.send_P(200, "text/html; charset=utf-8", PAGECFG); });

server.on("/savewifi", []() {
  String ss = server.hasArg("ssid") ? server.arg("ssid") : "";
  String pw = server.hasArg("pass") ? server.arg("pass") : "";
  if (ss.length() == 0) { server.send(400, "text/plain", "ssid required"); return; }
  prefs.begin("servo", false);
  prefs.putString("ssid", ss);
  prefs.putString("pass", pw);
  prefs.putInt("wfail", 0);
  prefs.end();
  server.send(200, "text/html; charset=utf-8",
    "<meta charset='utf-8'><body style='background:#0b0f14;color:#7ef0a8;font-family:sans-serif;padding:30px'><h2>已保存，重启中…</h2></body>");
  delay(800);
  ESP.restart();
});

server.on("/update", HTTP_GET, []() { server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Connection", "close"); server.send_P(200, "text/html; charset=utf-8", PAGEOTA); });

server.on("/status", []() {
    server.sendHeader("Cache-Control", "no-store");
    server.sendHeader("Connection", "close");
    server.send(200, "application/json; charset=utf-8", statusJson());
  });

  server.on("/cmd", []() {
    String what = server.hasArg("do") ? server.arg("do") : "";
    int ch = constrain(server.hasArg("ch") ? server.arg("ch").toInt() : 0, 0, SERVO_COUNT - 1);
    int deg = server.hasArg("deg") ? server.arg("deg").toInt() : stepDeg;

    if (what == "step") {
      dirArr[ch] = 0;
      tgtAngle[ch] = constrain(tgtAngle[ch] + deg, axMin(ch), axMax(ch));
    } else if (what == "hold") {
      // 只在没到限位时才允许启动
      if (!(deg >= 0 && tgtAngle[ch] >= axMax(ch)) && !(deg < 0 && tgtAngle[ch] <= axMin(ch)))
        dirArr[ch] = (deg >= 0) ? 1 : -1;
      lastHoldMs[ch] = millis();
    } else if (what == "stop") {
      dirArr[ch] = 0;
    } else if (what == "home") {
      dirArr[ch] = 0; tgtAngle[ch] = ANGLE_HOME;
    } else if (what == "cfg") {
      if (server.hasArg("step")) stepDeg = constrain(server.arg("step").toInt(), 1, 45);
      if (server.hasArg("speed")) holdDegPerSec = constrain(server.arg("speed").toInt(), 5, 180);
      if (server.hasArg("slew")) {
        slewDps = constrain(server.arg("slew").toInt(), 10, 300);
        prefs.begin("servo", false); prefs.putInt("slew", slewDps); prefs.end();
      }
    } else if (what == "speed") {
      if (server.hasArg("speed")) holdDegPerSec = constrain(server.arg("speed").toInt(), 5, 180);
    }
    server.sendHeader("Cache-Control", "no-store");
    server.sendHeader("Connection", "close");
    server.send(200, "application/json; charset=utf-8", statusJson());
  });

  // ===== OTA 升级：POST /update（multipart 或原始 bin 都行）=====
  server.on("/update", HTTP_POST, []() {
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", Update.hasError() ? "FAIL" : "OK");
    if (!Update.hasError()) { delay(400); ESP.restart(); }
  }, []() {
    HTTPUpload &up = server.upload();
    if (up.status == UPLOAD_FILE_START) {
      Serial.printf("[ota] 开始: %s\n", up.filename.c_str());
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
    } else if (up.status == UPLOAD_FILE_WRITE) {
      if (Update.write(up.buf, up.currentSize) != up.currentSize) Update.printError(Serial);
    } else if (up.status == UPLOAD_FILE_END) {
      if (Update.end(true)) Serial.printf("[ota] 完成 %u 字节\n", up.totalSize);
      else Update.printError(Serial);
    }
  });

  server.on("/version", []() {
    server.send(200, "application/json; charset=utf-8",
                "{\"fw\":\"v8-hardened\",\"size\":" + String(ESP.getSketchSize()) + "}");
  });

  ArduinoOTA.setHostname("servo");
  ArduinoOTA.onStart([]() { Serial.println("[ota] arduino ota start"); });
  ArduinoOTA.onEnd([]() { Serial.println("[ota] arduino ota end"); });
  ArduinoOTA.begin();

  server.begin();
  tcp.begin();
  tcp.setNoDelay(true);
  Serial.println("[tcp] listening on 8266");
  Serial.println("[web] 控制页已就绪（同步 HTTP，行程 10-170，OTA 已开）");

  /* 上电：从上次记录位置起步，再以 60°/s 缓慢回中（不猛甩） */
  prefs.begin("servo", true);
  slewDps = prefs.getInt("slew", slewDps);
  int la0 = prefs.getInt("a0", ANGLE_HOME);
  int la1 = prefs.getInt("a1", ANGLE_HOME);
  prefs.end();
  int lastPos[2] = { (int)constrain(la0, axMin(0), axMax(0)),
                     (int)constrain(la1, axMin(1), axMax(1)) };
  for (int i = 0; i < SERVO_COUNT; i++) {
    bool ok = ledcAttach(SERVO_PIN[i], 50, 16);
    Serial.printf("[ledc] GPIO%d 50Hz/16bit %s\n", SERVO_PIN[i], ok ? "OK" : "FAIL");
    curAngle[i] = lastPos[i];
    tgtAngle[i] = lastPos[i];          /* 上电保持原位：不甩、不回中 */
    servoWrite(i);
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("[boot] servo-test-web v8 (dual, http, DHCP, OTA, hardened)");

  for (int i = 0; i < SERVO_COUNT; i++) { pinMode(SERVO_PIN[i], OUTPUT); digitalWrite(SERVO_PIN[i], LOW); }

  prefs.begin("servo", true);
  String ssid = prefs.getString("ssid", "");
  String pass = prefs.getString("pass", "");
  prefs.end();
  if (ssid.length() == 0) { ssid = DEF_SSID; pass = DEF_PASS; }

  /* ==== 技术规范 §1.2 联网时序 ==== */
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                     /* §四：关省电 */

  prefs.begin("servo", true);
  int failCnt = prefs.getInt("wfail", 0);
  prefs.end();
  if (failCnt >= 3) {                       /* §1.4 a：连续 3 次失败进配网 */
    Serial.println("[wifi] fail x3 -> portal");
    prefs.begin("servo", false); prefs.putInt("wfail", 0); prefs.end();
    startPortal();
    return;
  }

  Serial.println("[wifi] scanning...");
  int nScan = WiFi.scanNetworks();          /* ② 只扫一次 */
  Serial.printf("[wifi] found %d\n", nScan);

  auto addCred = [&](const String &ss, const String &pp) {
    if (!ss.length() || wifiCount >= 5) return;
    for (int i = 0; i < wifiCount; i++) if (ss == wifiList[i].ssid) return;
    bool seen = false;
    for (int k = 0; k < nScan; k++) if (WiFi.SSID(k) == ss) { seen = true; break; }
    if (!seen) return;                      /* ③ 只连扫得到的 */
    ss.toCharArray(wifiList[wifiCount].ssid, 33);
    pp.toCharArray(wifiList[wifiCount].pass, 65);
    wifiCount++;
  };
  addCred(ssid, pass);
  addCred(String(DEF_SSID), String(DEF_PASS));
  WiFi.scanDelete();

  if (wifiCount == 0) {
    Serial.println("[wifi] none nearby -> offline");
    wifiDone = true;                        /* §1.3 不等超时 */
  } else {
    Serial.printf("[wifi] try %s\n", wifiList[0].ssid);
    WiFi.begin(wifiList[0].ssid, wifiList[0].pass);   /* 不等待 */
    wifiTryMs = millis();
  }
  startControl();                           /* 服务先起，不等联网 */

  lastMoveMs = millis();
  for (int i = 0; i < SERVO_COUNT; i++) lastHoldMs[i] = millis();
}

/* 联网状态机：不阻塞主循环（§1.2 ④⑤） */
void wifiService() {
  if (!wifiDone) {
    if (WiFi.status() == WL_CONNECTED) {
      wifiUp = true; wifiDone = true;
      WiFi.setSleep(false);
      prefs.begin("servo", false); prefs.putInt("wfail", 0); prefs.end();
      Serial.printf("[wifi] up %s ip=%s rssi=%d t=%lums\n",
                    WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(),
                    WiFi.RSSI(), (unsigned long)millis());
      if (MDNS.begin("servo")) Serial.println("[mdns] servo.local");
      return;
    }
    if (millis() - wifiTryMs > 5000) {      /* ④ 每个候选最多 5 秒 */
      wifiIdx++;
      if (wifiIdx >= wifiCount) {
        wifiDone = true;                    /* ⑤ 直接运行，不开 AP */
        Serial.println("[wifi] exhausted -> offline");
        prefs.begin("servo", false);
        prefs.putInt("wfail", prefs.getInt("wfail", 0) + 1);
        prefs.end();
      } else {
        Serial.printf("[wifi] next %s\n", wifiList[wifiIdx].ssid);
        WiFi.disconnect();
        WiFi.begin(wifiList[wifiIdx].ssid, wifiList[wifiIdx].pass);
        wifiTryMs = millis();
      }
    }
    return;
  }
  static unsigned long lastOk = 0, lastTry = 0;
  if (WiFi.status() == WL_CONNECTED) { lastOk = millis(); wifiUp = true; }
  else if (wifiUp) {
    if (millis() - lastOk > 8000 && millis() - lastTry > 5000) { WiFi.reconnect(); lastTry = millis(); }
    if (millis() - lastOk > 60000) ESP.restart();
  }
}

void loop() {
  updateMotion();
  tcpTask();
  if (server.client().connected()) {
    server.client().setNoDelay(true);
    server.client().setTimeout(1);      /* 1 秒读超时。半开连接不再卡死 loop */
  }

  /* 半开连接清理：当前 HTTP 客户端 5 秒没数据就强制关掉
     （同步 WebServer 只有一个槽位，残留连接会把后续请求堵成几秒延迟） */
  {
    static unsigned long lastData = 0;
    if (server.client().connected()) {
      if (server.client().available()) lastData = millis();
      else if (lastData && millis() - lastData > 5000) {
        server.client().stop();
        lastData = 0;
      }
    } else {
      lastData = millis();
    }
  }
  server.handleClient();
  ArduinoOTA.handle();

  wifiService();
  delay(1);
}
