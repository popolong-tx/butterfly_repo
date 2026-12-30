#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <ArduinoJson.h>
#include <math.h>     // sinf, atan2, PI, TWO_PI, radians(), fmax, fmin
#include <cmath>      // 确保 fmax/fmin 等浮点函数
// =====================
#define TWO_PI  (2.0f * PI)

// ==================== 引脚配置（适配 S3 Super Mini） ====================
#define SDA_PIN 9
#define SCL_PIN 8
#define LEFT_SERVO_PIN 4
#define RIGHT_SERVO_PIN 5
#define BATTERY_PIN 1

// ==================== 舵机参数 ====================
#define SERVO_MID 1520
#define SERVO_MIN 500
#define SERVO_MAX 2500
#define SERVO_HZ 50

// ==================== 控制参数 ====================
const float ROLL_STAB_GAIN = 60.0f;   // 姿态稳定增益 (第九轮整定)
const float ROLL_D_GAIN = 18.0f;
const float ROLL_STICK_GAIN = 1.0f;
const float ROLL_DIFF_LIMIT = 0.64f;  // 第十轮: 0.32→0.64, 压坡权威度±0.93°→±5.6° (约束已验证)
const int ROLL_TRIM = 0;

// ==================== 电池参数 ====================
const float VOLTAGE_DIVIDER = 3.40f;
// 2S 电池组电压阈值 (readBatteryVoltage 返回组电压 6.0~8.4V)
// 修复: 原值 3.40/3.20 为单芯值, 与组电压比较永不触发 — 保护形同虚设
const float LOW_VOLTAGE = 6.80f;       // 每芯 3.40V
const float CRITICAL_VOLTAGE = 6.40f;  // 每芯 3.20V

const char* AP_SSID = "ButterflyDrone";
const char* AP_PASS = "12345678";

WebServer server(80);
Adafruit_MPU6050 mpu;

enum FlightMode { MODE_STOP, MODE_FLY };

struct ControlState {
  FlightMode mode = MODE_STOP;
  float flapPhase = 0.0f;
  float throttle = 0.03f;
  int maxAmplitudeDeg = 120;
  float rightPhaseOffsetDeg = 0.0f;
  int trimBias = 0;
  float rollSetDeg = 0.0f;   // 压坡转弯设定点(第十轮): /setbank?deg=, 0=平飞
  // ===== 自主任务 (第十一轮: 无气压计 → 时间基准阶段 + 下滑率控制) =====
  int mission = 0;            // Mission枚举 (0=IDLE)
  float missionT = 0.0f;      // 当前阶段累计时间 (s)
  float vz = 0.0f;            // 垂直速度估计 (m/s, 上为正)
  float lastRoll = 0.0f;
  float lastPitch = 0.0f;
  float lastRollError = 0.0f;
  int lastLeftUs = SERVO_MID;
  int lastRightUs = SERVO_MID;
  // 左右舵机独立初始上翘位置（微秒）
  int leftServoUs = SERVO_MID;
  int rightServoUs = SERVO_MID;
  bool running = false;
  unsigned long lastFlapTime = 0;
  unsigned long lastImuTime = 0;
  float batteryVoltage = 0.0f;
  bool lowVoltageWarning = false;
} state;

bool mpuInitialized = false;
bool reverseLeft = false;
bool reverseRight = false;

// MPU6050 I2C 地址
const int MPU_ADDR = 0x68; 

// ====================== 电压读取 ======================
float readBatteryVoltage() {
  int raw = analogRead(BATTERY_PIN);
  return (raw / 4095.0f) * 3.3f * VOLTAGE_DIVIDER;
}

// ====================== 控制页面 ======================
String htmlPage() {
  return R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>扑翼蝴蝶控制器</title>
<style>
body { font-family: Arial, "Microsoft YaHei", sans-serif; margin:18px; background:#101418; color:#f2f2f2; }
.card { background:#1c232b; padding:16px; margin:12px 0; border-radius:12px; box-shadow:0 2px 10px rgba(0,0,0,.25); }
button { font-size:16px; padding:10px 16px; margin:5px; border:0; border-radius:8px; cursor:pointer; }
.on { background:#37c871; color:#07140b; font-weight:bold; }
.off { background:#ff6767; color:#210303; font-weight:bold; }
.btn-trim { background:#5596ff; color:white; }
.value { color:#78dce8; font-weight:bold; }
.warning { color:#ffaa00; animation: blink 1s infinite; }
.critical { color:#ff4444; animation: blink 0.6s infinite; }
input[type=range] { width: 100%; margin: 10px 0 20px 0; }
.label-group { display: flex; justify-content: space-between; align-items: center; }
.checkbox-label { display: flex; align-items: center; font-size: 14px; color: #ff7b7b; }
.checkbox-label input { margin-left: 4px; width: auto; }
@keyframes blink { 50% { opacity: 0.4; } }
</style>
</head>
<body>
<h2>扑翼蝴蝶 WiFi 控制台</h2>
<div class="card">
  <p>运行状态：<span id="mode" class="value">-</span></p>
  <p>俯仰角：<span id="pitch" class="value">-</span>° 横滚角：<span id="roll" class="value">-</span>°</p>
  <p>左翼PWM：<span id="left" class="value">-</span> 右翼PWM：<span id="right" class="value">-</span></p>
  <p>当前速度：<span id="throttle" class="value">-</span> 横滚配平：<span id="trim" class="value">0</span> 压坡指令：<span id="bankcur" class="value">0</span>°</p>
  <p>任务：<span id="mission" class="value">-</span> 垂直速度：<span id="vz" class="value">-</span> m/s</p>
  <p>电池电压：<span id="voltage" class="value">-</span>V <span id="vstatus"></span></p>
</div>
<div class="card" style="text-align:center;">
  <button class="on" onclick="cmd('/start')">启 动</button>
  <button class="off" onclick="cmd('/stop')">停 止</button>
</div>
<div class="card">
  <h3>● 姿态手动机械配平 (微调左右倾)</h3>
  <button class="btn-trim" onclick="nudge('left')">◀ 微调左倾</button>
  <button class="btn-trim" onclick="nudge('right')">微调右倾 ▶</button>
  <button class="btn-trim" onclick="nudge('center')">配平回中</button>
</div>
<div class="card">
  <h3>● 转弯指令 (压坡设定: 正=左倾 / 负=右倾)</h3>
  <div class="label-group">
    <label><b>压坡角：</b><span id="bankv" class="value">0</span>°</label>
    <button class="btn-trim" onclick="setBank(0)">回中</button>
  </div>
  <input id="bank" type="range" min="-45" max="45" value="0" oninput="bankv.innerText=this.value" onchange="setBank(this.value)">
</div>
<div class="card">
  <h3>● 自主任务 (无气压计: 时间基准 + 下滑率闭环)</h3>
  <button class="on" onclick="mission('takeoff')">起飞</button>
  <button class="btn-trim" onclick="mission('orbit')">盘旋</button>
  <button class="btn-trim" onclick="mission('descend')">下降</button>
  <button class="off" onclick="mission('land')">降落</button>
  <button onclick="mission('idle')">取消</button>
</div>
<div class="card">
  <h3>● 左舵机初始上翘</h3>
  <div class="label-group">
    <label><b>左侧上翘 (us)：</b><span id="servoL_val" class="value">1580</span></label>
    <label class="checkbox-label">舵机反向<input type="checkbox" id="revL" onchange="applyServos()"></label>
  </div>
  <input id="servoL" type="range" min="500" max="2500" value="1580" list="servo-scale" oninput="servoL_val.innerText=this.value" onchange="applyServos()">
  <div style="display:flex; justify-content:space-between; font-size:12px; color:#888;">
    <span>500 (下偏)</span>
    <span>1000</span>
    <span style="color:#78dce8;">| 1520 (中线/水平)</span>
    <span>2000</span>
    <span>2500 (上翘)</span>
  </div>
</div>
<div class="card">
  <h3>● 右舵机初始上翘</h3>
  <div class="label-group">
    <label><b>右侧上翘 (us)：</b><span id="servoR_val" class="value">1580</span></label>
    <label class="checkbox-label">舵机反向<input type="checkbox" id="revR" checked onchange="applyServos()"></label>
  </div>
  <input id="servoR" type="range" min="500" max="2500" value="1580" list="servo-scale" oninput="servoR_val.innerText=this.value" onchange="applyServos()">
  <div style="display:flex; justify-content:space-between; font-size:12px; color:#888;">
    <span>500 (下偏)</span>
    <span>1000</span>
    <span style="color:#78dce8;">| 1520 (中线/水平)</span>
    <span>2000</span>
    <span>2500 (上翘)</span>
  </div>
</div>
<div class="card">
  <div class="label-group">
    <label><b>扑翼角度上限：</b><span id="ampv" class="value">120</span>°</label>
  </div>
  <input id="amp" type="range" min="60" max="130" value="120" oninput="ampv.innerText=this.value" onchange="apply()">
  <div class="label-group">
    <label><b>扑翼速度：</b><span id="speedv" class="value">0.030</span></label>
  </div>
  <input id="speed" type="range" min="0" max="60" value="30" oninput="speedv.innerText=(this.value/1000).toFixed(3)" onchange="apply()">
</div>

<datalist id="servo-scale">
  <option value="500"></option>
  <option value="1000"></option>
  <option id="mid-line" value="1520" label="中线"></option>
  <option value="2000"></option>
  <option value="2500"></option>
</datalist>

<script>
function cmd(path){ fetch(path).then(update); }
function nudge(a){ fetch('/nudge?action='+a).then(update); }
function setBank(d){ fetch('/setbank?deg='+d).then(update); }
function mission(m){ fetch('/mission?mode='+m).then(update); }
function apply(){
  fetch('/set?amp='+document.getElementById('amp').value+
        '&speed='+(document.getElementById('speed').value/1000).toFixed(3)).then(update);
}
function applyServos(){
  fetch('/set_servo?l='+document.getElementById('servoL').value + 
        '&r='+document.getElementById('servoR').value +
        '&revL='+(document.getElementById('revL').checked ? 1 : 0) +
        '&revR='+(document.getElementById('revR').checked ? 1 : 0));
}
function update(){
  fetch('/status').then(r=>r.json()).then(s=>{
    document.getElementById('mode').innerText = s.running ? "运行中" : "已停止";
    document.getElementById('pitch').innerText = s.pitch.toFixed(1);
    document.getElementById('roll').innerText = s.roll.toFixed(1);
    document.getElementById('left').innerText = s.left;
    document.getElementById('right').innerText = s.right;
    document.getElementById('throttle').innerText = s.throttle.toFixed(3);
    document.getElementById('bankcur').innerText = (s.bank===undefined?0:s.bank).toFixed(0);
    var mn = ['待命','起飞','盘旋','下降','降落'];
    document.getElementById('mission').innerText = mn[s.mission]||'待命';
    document.getElementById('vz').innerText = (s.vz===undefined?0:s.vz).toFixed(2);
    document.getElementById('trim').innerText = s.trim;
    let v = s.voltage.toFixed(2);
    let vspan = document.getElementById('voltage');
    vspan.innerText = v;
    let status = document.getElementById('vstatus');
    if(s.critical){
      vspan.className = "critical";
      status.innerHTML = " <b>严重低压！</b>";
    } else if(s.lowWarning){
      vspan.className = "warning";
      status.innerHTML = " <b>低压警告</b>";
    } else {
      vspan.className = "value";
      status.innerHTML = "";
    }
  });
}
setInterval(update, 500);
update();
</script>
</body>
</html>
)rawliteral";
}

// ====================== 多段映射 ======================
float multiStageMap(float t, const float s[], const float v[], int n) {
  for(int i=0; i<n-1; i++) 
    if(t >= s[i] && t <= s[i+1])
      return v[i] + (v[i+1]-v[i])*(t-s[i])/(s[i+1]-s[i]);
  return v[n-1];
}

// ====================== 舵机输出（原生 LEDC 10位精度） ======================
void writeServos(int l, int r) {
  // 限制脉冲宽度在 500μs ~ 2500μs 之间
  l = constrain(l, SERVO_MIN, SERVO_MAX);
  r = constrain(r, SERVO_MIN, SERVO_MAX);

  if(reverseLeft)  l = SERVO_MIN + SERVO_MAX - l;
  if(reverseRight) r = SERVO_MIN + SERVO_MAX - r;

  state.lastLeftUs = l;
  state.lastRightUs = r;

  // 16位分辨率: 周期20000µs → 0.3µs/格 (原10位为19.5µs/格)
  uint32_t dutyL = (l * 65536UL) / 20000;   // 16位: 0.3µs/格 (原 1024UL=19.5µs/格)
  uint32_t dutyR = (r * 65536UL) / 20000;

  ledcWrite(LEFT_SERVO_PIN, dutyL);
  ledcWrite(RIGHT_SERVO_PIN, dutyR);
}

// ====================== 自主任务状态机 (第十一轮) ======================
// 无气压计方案: 阶段切换用时间基准; 下滑率用 IMU 加速度积分的 vz 闭环。
// 盘旋用点动压坡(开4s/停2s): 转向中横向加速度污染加速度计参考(第十轮实测
// 长hold估计误差5-13°), 必须间歇回中让估计器恢复。
enum Mission { MI_IDLE = 0, MI_TAKEOFF, MI_ORBIT, MI_DESCEND, MI_LAND };
const float MI_TAKEOFF_T  = 3.0f;     // 起飞爬升时长
const float MI_ORBIT_T    = 20.0f;    // 盘旋总时长
const float MI_DESCEND_T  = 6.0f;     // 下滑阶段时长
const float MI_LAND_T     = 2.0f;     // 降落收油门时长
const float ORBIT_BANK    = 15.0f;    // 压坡角 (实测 roll 跟到 ~±10°)
const float ORBIT_CYCLE   = 6.0f;     // 点动周期: 开4s + 停2s
const float ORBIT_ON_T    = 4.0f;
const float VZ_SET_DESC   = -0.6f;    // 下滑率设定 (m/s)
const float THR_TAKEOFF   = 0.055f;   // 起飞油门 (第十二轮无尾翼植物: vz≈+0.75 爬升)
const float THR_ORBIT     = 0.040f;   // 盘旋油门 (第十二轮: 0.040→幅度顶86°保滚转
                                      //  权威(验收2 roll+6.3°), 牺牲~+0.45m/s小爬升;
                                      //  0.033悬停点差动权威不足仅+1.1° FAIL)
const float THR_DESC_BASE = 0.030f;   // 下滑基准油门 (第十二轮: thr0.030→vz≈-0.55,
                                      //  落目标带-0.6±0.25; 旧0.0525按有尾翼弱升力
                                      //  植物调, 新植物该油门已爬升+0.7)
const float KP_VZ         = 0.005f;   // 下滑率环增益 (油门/m/s)

void missionUpdate(float dt) {
  if (state.mission == MI_IDLE) return;
  state.missionT += dt;
  // 安全: 临界电压 → 立即下降; 任务总时长上限 → 降落
  if (state.batteryVoltage < CRITICAL_VOLTAGE &&
      state.mission != MI_DESCEND && state.mission != MI_LAND) {
    state.mission = MI_DESCEND; state.missionT = 0.0f;
  }
  if (state.missionT > 60.0f && state.mission != MI_LAND) {
    state.mission = MI_LAND; state.missionT = 0.0f;
  }
  switch (state.mission) {
    case MI_TAKEOFF:
      state.running = true;
      state.throttle = THR_TAKEOFF;
      state.rollSetDeg = 0.0f;
      if (state.missionT >= MI_TAKEOFF_T) { state.mission = MI_ORBIT; state.missionT = 0.0f; }
      break;
    case MI_ORBIT: {
      state.running = true;
      state.throttle = THR_ORBIT;
      float ph = fmodf(state.missionT, ORBIT_CYCLE);
      state.rollSetDeg = (ph < ORBIT_ON_T) ? ORBIT_BANK : 0.0f;
      if (state.missionT >= MI_ORBIT_T) {
        state.mission = MI_DESCEND; state.missionT = 0.0f; state.rollSetDeg = 0.0f;
      }
      break; }
    case MI_DESCEND: {
      state.running = true;
      state.rollSetDeg = 0.0f;
      state.throttle = constrain(THR_DESC_BASE + KP_VZ * (VZ_SET_DESC - state.vz),
                                 0.030f, 0.060f);
      if (state.missionT >= MI_DESCEND_T) { state.mission = MI_LAND; state.missionT = 0.0f; }
      break; }
    case MI_LAND:
      state.rollSetDeg = 0.0f;
      state.throttle = fmax(0.0f, THR_DESC_BASE * (1.0f - state.missionT / MI_LAND_T));
      if (state.missionT >= MI_LAND_T) {
        state.mission = MI_IDLE; state.missionT = 0.0f;
        state.running = false; state.throttle = 0.0f;
      }
      break;
    default: break;
  }
}

// ====================== 控制任务 ======================
void controlTask(void *pv) {
  const float stages[] = {0.0, 0.25, 0.5, 0.8, 1.0};
  const float freqs[] = {3.969, 8.826, 4.156, 3.002, 4.084}; // 第十二轮7.4V优化
  const float amps[] = {78.32, 56.049, 52.306, 117.838, 69.078}; // 第十二轮7.4V优化
  // effective=52.3° @UI默认 (t=0.5→amps[2]; floor7.21不绑; sim cap86不绑)
  
  state.leftServoUs = 1580;
  state.rightServoUs = 1460;  // 与UI滑块默认/仿真一致 (复验发现: 原1580)
  reverseRight = true;
  Serial.println("=== 控制任务已启动 ===");

  while(true) {
    float roll = 0.0f;
    float pitch = 0.0f;
    if (mpuInitialized) {
      sensors_event_t a, g, temp;
      mpu.getEvent(&a, &g, &temp);
      unsigned long now_us = micros();
      float dt_imu = (now_us - state.lastImuTime) * 1e-6f;
      state.lastImuTime = now_us;
      if (dt_imu <= 0 || dt_imu > 0.1f) dt_imu = 0.01f;

      // ===== 姿态滤波 (第九轮移植, sim已验证结构; 回放corr=1.000) =====
      // 1) 加速度低通 τ=0.3s: 扑动振动污染原始acc, 旧0.04权重直接注入
      //    → 随机游走 (回放实测 roll漂移45° vs sim 4.3°)
      // 2) 权重 0.998/0.002: 陀螺积分为主 (MPU零漂小), acc只做慢速锚定
      // 3) 欧拉角速率耦合项: roll≠0 时三轴陀螺混叠, naive 积分在大角度失明
      //    (合成±150°轨迹: 旧 pitch RMS 42° → 新 4.3°)
      // 4) 递推域修复: 原 pitch=-pitch 在递推内且 lastPitch 存翻转值 →
      //    P←-0.96P 符号交替 → 输出收敛到 accAngle 的~2% (俯仰反馈实际失效);
      //    现 lastPitch 存内部值, 无翻转 (回放验证 +1 与 sim 相关1.000;
      //    若真机台架发现俯仰显示方向相反, 把 PITCH_SIGN 改为 -1)
      static float accLpX = 0.0f, accLpY = 0.0f, accLpZ = 0.0f;
      float accAlpha = dt_imu / (0.30f + dt_imu);
      accLpX += accAlpha * (a.acceleration.x - accLpX);
      accLpY += accAlpha * (a.acceleration.y - accLpY);
      accLpZ += accAlpha * (a.acceleration.z - accLpZ);

      float accAngleX = atan2(accLpY, accLpZ) * 180.0 / PI;
      float accAngleY = atan2(-accLpX, sqrt(accLpY * accLpY + accLpZ * accLpZ)) * 180.0 / PI;

      float gyroRateX = g.gyro.x * 180.0 / PI;
      float gyroRateY = g.gyro.y * 180.0 / PI;
      float gyroRateZ = g.gyro.z * 180.0 / PI;

      float phi = state.lastRoll * DEG_TO_RAD;
      float theta = state.lastPitch * DEG_TO_RAD;
      float sp = sinf(phi), cp = cosf(phi);
      float stt = sinf(theta), ctt = cosf(theta);
      if (ctt >= 0.0f && ctt < 0.2f) ctt = 0.2f;       // 防 tan 在±78°附近爆炸
      else if (ctt < 0.0f && ctt > -0.2f) ctt = -0.2f;
      float rollRate  = gyroRateX + (gyroRateY * sp + gyroRateZ * cp) * (stt / ctt);
      float pitchRate = gyroRateY * cp - gyroRateZ * sp;

      const float PITCH_SIGN = 1.0f;   // 台架验证: 抬机头应显示俯仰角增大
      roll  = 0.998f * (state.lastRoll  + rollRate  * dt_imu) + 0.002f * accAngleX;
      float pitchRaw = 0.998f * (state.lastPitch + pitchRate * dt_imu) + 0.002f * accAngleY;
      // 递推域与输出域分离: lastPitch 永远存内部值 (不带 PITCH_SIGN),
      // 否则改 -1 会重引入符号交替递推 (原 pitch=-pitch 的bug)
      state.lastRoll = roll;
      state.lastPitch = pitchRaw;
      pitch = PITCH_SIGN * pitchRaw;   // 输出域: 控制(pitchCorr)与UI显示

      // ===== 垂直速度估计 (第十一轮, 无气压计): 倾角补偿加速度积分+泄漏 =====
      // az_world = R(roll,pitch)·a 的z分量 (yaw 不影响重力方向), 减重力后积分;
      // 泄漏 τ=2.5s 抑制零偏/姿态误差漂移 → 定位是"下滑率控制"而非绝对定高
      // (无气压计的原理边界; 静止校验: a=(0,0,9.81) → azW-9.81=0 ✓)
      float sE = sinf(pitch * DEG_TO_RAD), cE = cosf(pitch * DEG_TO_RAD);
      float sR = sinf(roll  * DEG_TO_RAD), cR = cosf(roll  * DEG_TO_RAD);
      float azW = -accLpX * sE + accLpY * cE * sR + accLpZ * cE * cR;
      state.vz += (azW - 9.80665f) * dt_imu;
      state.vz *= (1.0f - dt_imu / 5.0f);  // τ5s: 2.5s时持续下沉est被拉向0→环路加速(实测+1.0m/s偏)
    } else {
      state.lastRoll = roll;
      state.lastPitch = pitch;
    }
    state.batteryVoltage = readBatteryVoltage();
    state.lowVoltageWarning = state.batteryVoltage < LOW_VOLTAGE;
    bool critical = state.batteryVoltage < CRITICAL_VOLTAGE;

    float dt = (micros() - state.lastFlapTime) * 1e-6f;
    state.lastFlapTime = micros();
    if(dt <= 0 || dt > 0.1f) dt = 0.01f;

    missionUpdate(dt);   // 自主任务状态机 (写 state.throttle/rollSetDeg; IDLE空转)

    float effectiveThrottle = state.throttle;
    if(critical) effectiveThrottle = fmin(effectiveThrottle, 0.02f);
    else if(state.lowVoltageWarning) effectiveThrottle = fmin(effectiveThrottle, 0.04f);

    static unsigned long rampStartMs = 0;  // 软启动计时 (第九轮)
    if(!state.running || effectiveThrottle < 0.001f) {
      writeServos(state.leftServoUs, state.rightServoUs);
      state.flapPhase = 0;
      rampStartMs = 0;
      vTaskDelay(7);  // MuJoCo优化控制周期 (原12ms)
      continue;
    }

    float t = constrain(effectiveThrottle / 0.06f, 0.0f, 1.0f);
    float freq = multiStageMap(t, stages, freqs, 5);
    freq = fmax(freq, 2.896f);         // 第十二轮7.4V优化 floor

    float ampDeg = min(multiStageMap(t, stages, amps, 5), (float)state.maxAmplitudeDeg);
    ampDeg = fmax(ampDeg, 7.21f);      // 第十二轮7.4V优化 floor (原100→31.4→7.21)

    // 软启动0.5s: 幅度线性斜坡 + 频率40%起步 (第九轮整定: 消除D0启动俯仰激励;
    // 首拍推力∝(f·A)² 缩~16倍, 差动扰动同步缩小)
    if (rampStartMs == 0) rampStartMs = millis();
    float ramp = constrain((millis() - rampStartMs) / 500.0f, 0.0f, 1.0f);
    ampDeg *= ramp;
    freq *= (0.4f + 0.6f * ramp);

    float ampUs = (ampDeg * 0.5f) * (2000.0f / 180.0f);
    state.rightPhaseOffsetDeg = 0.0f;  // 第十轮: 相位差污染加速度计参考(估计-8.7°), 0全指标更优 // 第九轮MuJoCo优化

    state.flapPhase += freq * dt;
    if(state.flapPhase >= 1.0f) state.flapPhase -= 1.0f;

    float P = 0.0f, D = 0.0f;
    float rollErr = roll - state.rollSetDeg;   // 第十轮: 压坡设定点 (0=平飞, 与sim roll_set一致)
    if (mpuInitialized) {
      P = rollErr * ROLL_STAB_GAIN;
      D = (rollErr - state.lastRollError) * ROLL_D_GAIN;
    }
    float pitchCorr = pitch * 12.0f;
    float trimManual = state.trimBias / 15.0f;
    float total = trimManual * ROLL_STICK_GAIN + (P + D + pitchCorr) / 100.0f;
    float diff = constrain(total, -ROLL_DIFF_LIMIT, ROLL_DIFF_LIMIT);
    state.lastRollError = rollErr;

    // MuJoCo优化: 二次谐波使扑动波形非对称 (原为纯正弦)
    const float WAVE_H2 = 0.103;
    const float WAVE_PHI2 = 3.945;  // rad (第十二轮7.4V优化)
    float thL = state.flapPhase * TWO_PI;
    float thR = thL + radians(state.rightPhaseOffsetDeg);
    float waveL = sinf(thL) + WAVE_H2 * sinf(2.0f * thL + WAVE_PHI2);
    float waveR = sinf(thR) + WAVE_H2 * sinf(2.0f * thR + WAVE_PHI2);

    int pwmL = SERVO_MID + ROLL_TRIM + (int)(waveL * ampUs * (1.0f + diff));
    int pwmR = SERVO_MID - ROLL_TRIM - (int)(waveR * ampUs * (1.0f - diff));

    pwmL = constrain(pwmL + (state.leftServoUs - SERVO_MID), SERVO_MIN, SERVO_MAX);
    pwmR = constrain(pwmR + (state.rightServoUs - SERVO_MID), SERVO_MIN, SERVO_MAX);

    writeServos(pwmL, pwmR);
    vTaskDelay(6); // 第十二轮7.4V优化控制周期 (sim 6.444ms, 整数ms取整)
  }
}
// ====================== WebServer ======================
void setupServer() {
  server.on("/", [](){ server.send(200, "text/html", htmlPage()); });
  server.on("/status", [](){
    StaticJsonDocument<512> doc;
    doc["running"] = state.running;
    doc["pitch"] = state.lastPitch; // 返回俯仰角
    doc["roll"] = state.lastRoll;
    doc["left"] = state.lastLeftUs;
    doc["right"] = state.lastRightUs;
    doc["throttle"] = state.throttle;
    doc["trim"] = state.trimBias;
    doc["bank"] = state.rollSetDeg;
    doc["mission"] = state.mission;
    doc["vz"] = state.vz;
    doc["voltage"] = state.batteryVoltage;
    doc["lowWarning"] = state.lowVoltageWarning;
    doc["critical"] = (state.batteryVoltage < CRITICAL_VOLTAGE);
    String json; serializeJson(doc, json);
    server.send(200, "application/json", json);
  });

  server.on("/start", [](){ state.running = true; server.send(200,"text/plain", "OK"); });
  server.on("/stop", [](){ state.running = false; server.send(200,"text/plain", "OK"); });

  server.on("/set", [](){
    if(server.hasArg("amp")) state.maxAmplitudeDeg = constrain(server.arg("amp").toInt(), 60, 130);
    if(server.hasArg("speed")) state.throttle = constrain(server.arg("speed").toFloat(), 0.0f, 0.06f);
    server.send(200, "text/plain", "OK");
  });

  // 动态接收独立初始上翘角度及反向设置接口
  server.on("/set_servo", [](){
    if(server.hasArg("l")) state.leftServoUs = constrain(server.arg("l").toInt(), SERVO_MIN, SERVO_MAX);
    if(server.hasArg("r")) state.rightServoUs = constrain(server.arg("r").toInt(), SERVO_MIN, SERVO_MAX);
    if(server.hasArg("revL")) reverseLeft = server.arg("revL").toInt() == 1;
    if(server.hasArg("revR")) reverseRight = server.arg("revR").toInt() == 1;
    
    // 未启动扑翼时，立即驱动舵机转到设定角度
    if (!state.running) {
      writeServos(state.leftServoUs, state.rightServoUs);
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/nudge", [](){
    String a = server.arg("action");
    if(a=="left") state.trimBias = constrain(state.trimBias-1, -15, 15); 
    else if(a=="right") state.trimBias = constrain(state.trimBias+1, -15, 15);
    else if(a=="center") state.trimBias = 0;
    server.send(200,"text/plain", "OK");
  });

  server.on("/setbank", [](){
    if(server.hasArg("deg")) state.rollSetDeg = constrain(server.arg("deg").toFloat(), -45.0f, 45.0f);
    if(server.hasArg("center")) state.rollSetDeg = 0.0f;
    server.send(200,"text/plain", "OK");
  });

  server.on("/mission", [](){
    String m = server.arg("mode");
    if (m == "idle")         { state.mission = MI_IDLE;    state.missionT = 0.0f; state.rollSetDeg = 0.0f; }
    else if (m == "takeoff") { state.mission = MI_TAKEOFF; state.missionT = 0.0f; }
    else if (m == "orbit")   { state.mission = MI_ORBIT;   state.missionT = 0.0f; }
    else if (m == "descend") { state.mission = MI_DESCEND; state.missionT = 0.0f; }
    else if (m == "land")    { state.mission = MI_LAND;    state.missionT = 0.0f; }
    server.send(200, "text/plain", "OK");
  });

  server.on("/reverse", [](){ 
    if(server.hasArg("left")) reverseLeft = server.arg("left").toInt() == 1;
    if(server.hasArg("right")) reverseRight = server.arg("right").toInt() == 1;
    server.send(200, "text/plain", "OK");
  });

  server.begin();
}

// ====================== Setup ======================
void setup() {
  Serial.begin(115200);
  
  Serial.println("\n=== 扑翼蝴蝶系统启动 ===");

  pinMode(BATTERY_PIN, INPUT);

  // I2C 采用引脚 9 (SDA) 和 8 (SCL)
  Wire.end();
  delay(100);
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  delay(500);

  // ==================== MPU6050 初始化（直连底层） ====================
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1 寄存器
  Wire.write(0);    // 设为 0 以唤醒模块
  byte initError = Wire.endTransmission();
  
  if (initError != 0) {
    Serial.println("无法与 MPU6050 通信，请检查接线！继续运行（无姿态稳定）");
    mpuInitialized = false;
  } else {
    Serial.println("MPU6050 唤醒成功！");
    mpu.begin(MPU_ADDR, &Wire);
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    mpuInitialized = true;
  }

  // ==================== 舵机初始化（原生 LEDC 16位绑定） ====================
  // 16位PWM (修复: 原10位=19.5µs/格=舵机1.76°台阶, 网页µs级微调被量化吃掉)
  // 16位=0.3µs/格 (0.26°), 分辨率提升64倍
  if (!ledcAttach(LEFT_SERVO_PIN, 50, 16) || !ledcAttach(RIGHT_SERVO_PIN, 50, 16)) {
    Serial.println("LEDC 绑定舵机引脚失败！");
  }
  
  // 上电后直接让舵机处于初始上翘角
  writeServos(state.leftServoUs, state.rightServoUs);
  Serial.println("舵机上翘初始化完成");
  
  // WiFi
  WiFi.mode(WIFI_AP);
  bool apStarted = WiFi.softAP(AP_SSID, AP_PASS);
  if (apStarted) {
    Serial.print("WiFi AP 启动成功！SSID: ");
    Serial.println(AP_SSID);
    Serial.print("IP: ");
    Serial.println(WiFi.softAPIP());
  }

  setupServer();
  xTaskCreatePinnedToCore(controlTask, "FlapCtrl", 8192, NULL, 3, NULL, 1);

  Serial.println("系统启动完成！请连接 WiFi 并打开网页控制");
}

void loop() {
  server.handleClient();
  vTaskDelay(5);
}
