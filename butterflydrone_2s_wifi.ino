#include <WiFi.h>
// WebServer 已移除 — 改为 TCP/NDJSON 直连 APP (端口8080, 见文件后部 serviceTcp)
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

// ==================== APP 直连 (TCP NDJSON, 端口8080, 取代原 WebServer:80) ====================
WiFiServer tcpServer(8080);
WiFiClient tcpClient;
char rxLine[256];
int rxLen = 0;
unsigned long lastTelMs = 0;
int telHz = 20;   // 遥测频率, APP 可用 {"c":"cfg","telHz":N} 改 (5..100)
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

  // ===== 遥测扩展 (尽量多状态 + 舵机指令信号 -> APP 保存) =====
  float ax = 0.0f, ay = 0.0f, az = 0.0f;   // 加速度计原始 (m/s^2)
  float gx = 0.0f, gy = 0.0f, gz = 0.0f;   // 陀螺仪原始 (rad/s)
  float pOut = 0.0f, dOut = 0.0f;          // 横滚 P/D 控制项
  float pcorr = 0.0f;                      // 俯仰修正项
  float diffOut = 0.0f;                    // 横滚差动最终输出
  float freqCmd = 0.0f;                    // 扑翼频率指令 (Hz)
  float ampCmdDeg = 0.0f;                  // 实际幅度指令 (deg, 含软启动)
  float rampVal = 0.0f;                    // 软启动斜坡 0..1
  float thrEff = 0.0f;                     // 实际生效速度 (含电池降额)
  int lMin = SERVO_MID, lMax = SERVO_MID;  // 周期内左舵机指令包络 (us)
  int rMin = SERVO_MID, rMax = SERVO_MID;  // 周期内右舵机指令包络 (us)
  float loopHz = 0.0f;                     // 控制环频率 (Hz)
  float imuHz = 0.0f;                      // IMU 更新率 (Hz)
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

// (原 htmlPage() Web 控制页已移除 — 改为 Android APP 直连, 协议见 app/BUILD.md)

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
  // 周期内舵机指令包络 (扑翼波形上下限, 供 APP 保存)
  if (l < state.lMin) state.lMin = l;
  if (l > state.lMax) state.lMax = l;
  if (r < state.rMin) state.rMin = r;
  if (r > state.rMax) state.rMax = r;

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
      state.ax = a.acceleration.x; state.ay = a.acceleration.y; state.az = a.acceleration.z;
      state.gx = g.gyro.x; state.gy = g.gyro.y; state.gz = g.gyro.z;
      float imuF = 1.0f / dt_imu;   // IMU 更新率 (EMA)
      state.imuHz = (state.imuHz <= 0.0f) ? imuF : (0.9f * state.imuHz + 0.1f * imuF);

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
    state.pOut = P; state.dOut = D; state.pcorr = pitchCorr; state.diffOut = diff;
    state.freqCmd = freq; state.ampCmdDeg = ampDeg;
    state.rampVal = ramp; state.thrEff = effectiveThrottle;
    float loopF = 1.0f / dt;   // 控制环频率 (EMA)
    state.loopHz = (state.loopHz <= 0.0f) ? loopF : (0.9f * state.loopHz + 0.1f * loopF);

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
// ====================== APP 直连 (TCP NDJSON, 端口8080, 取代原 Web 界面) ======================
// 帧格式: 每行一个 JSON, '\n' 结尾, UTF-8. 协议表见 app/BUILD.md
// 上行 APP->机: {"c":"start"} {"c":"stop"} {"c":"set","amp":120,"speed":0.03}
//   {"c":"servo","l":1520,"r":1520,"revL":0,"revR":0}   (字段均可省)
//   {"c":"nudge","d":-1|0|1}  {"c":"bank","deg":10.0} / {"c":"bank","center":1}
//   {"c":"mission","mode":"idle|takeoff|orbit|descend|land"}
//   {"c":"rev","left":0,"right":1}  {"c":"cfg","telHz":10}  {"c":"ping"}
// 下行 机->APP: hello(连上即发) / tel(周期) / ack / err / pong

void sendLine(const char* s) {
  if (tcpClient && tcpClient.connected()) {
    tcpClient.print(s);
    tcpClient.print('\n');
  }
}

void sendAck(const char* c) {
  char b[96];
  snprintf(b, sizeof(b), "{\"t\":\"ack\",\"c\":\"%s\",\"ok\":1}", c);
  sendLine(b);
}

void sendErr(const char* m) {
  char b[96];
  snprintf(b, sizeof(b), "{\"t\":\"err\",\"msg\":\"%s\"}", m);
  sendLine(b);
}

void sendHello() {
  char b[64];
  snprintf(b, sizeof(b), "{\"t\":\"hello\",\"fw\":\"1.5\",\"telHz\":%d}", telHz);
  sendLine(b);
}

// 遥测: 默认10Hz, 字段单位见协议表 (roll/pitch 度, L/R 舵机PWM µs, vbat V, vz m/s)
void sendTel() {
  char b[1024];
  snprintf(b, sizeof(b),
    "{\"t\":\"tel\",\"ms\":%lu,\"run\":%d,"
    "\"roll\":%.2f,\"pitch\":%.2f,"
    "\"L\":%d,\"R\":%d,\"lmin\":%d,\"lmax\":%d,\"rmin\":%d,\"rmax\":%d,"
    "\"thr\":%.3f,\"thrx\":%.3f,\"trim\":%d,\"bank\":%.1f,"
    "\"amp\":%d,\"ampd\":%.1f,\"phs\":%.1f,\"ramp\":%.2f,\"freq\":%.2f,"
    "\"diff\":%.3f,\"p\":%.3f,\"d\":%.3f,\"pcorr\":%.3f,"
    "\"mission\":%d,\"mt\":%.2f,\"vz\":%.2f,"
    "\"vbat\":%.2f,\"low\":%d,\"crit\":%d,"
    "\"sl\":%d,\"sr\":%d,\"rl\":%d,\"rr\":%d,"
    "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"gx\":%.4f,\"gy\":%.4f,\"gz\":%.4f,"
    "\"mpu\":%d,\"loophz\":%.1f,\"imuhz\":%.1f}",
    (unsigned long)millis(), state.running ? 1 : 0,
    (double)state.lastRoll, (double)state.lastPitch,
    state.lastLeftUs, state.lastRightUs,
    state.lMin, state.lMax, state.rMin, state.rMax,
    (double)state.throttle, (double)state.thrEff,
    state.trimBias, (double)state.rollSetDeg,
    state.maxAmplitudeDeg, (double)state.ampCmdDeg,
    (double)state.rightPhaseOffsetDeg, (double)state.rampVal, (double)state.freqCmd,
    (double)state.diffOut, (double)state.pOut, (double)state.dOut, (double)state.pcorr,
    state.mission, (double)state.missionT, (double)state.vz,
    (double)state.batteryVoltage, state.lowVoltageWarning ? 1 : 0,
    (state.batteryVoltage < CRITICAL_VOLTAGE) ? 1 : 0,
    state.leftServoUs, state.rightServoUs, reverseLeft ? 1 : 0, reverseRight ? 1 : 0,
    (double)state.ax, (double)state.ay, (double)state.az,
    (double)state.gx, (double)state.gy, (double)state.gz,
    mpuInitialized ? 1 : 0, (double)state.loopHz, (double)state.imuHz);
  sendLine(b);
  // 包络复位: 下一个遥测区间从当前指令重新起算
  state.lMin = state.lMax = state.lastLeftUs;
  state.rMin = state.rMax = state.lastRightUs;
}

void handleLine(char* line) {
  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, line)) { sendErr("json"); return; }
  const char* c = doc["c"];
  if (!c) { sendErr("no_c"); return; }

  if (!strcmp(c, "ping")) {
    char b[48];
    snprintf(b, sizeof(b), "{\"t\":\"pong\",\"ms\":%lu}", (unsigned long)millis());
    sendLine(b);
    return;
  }
  if (!strcmp(c, "start")) { state.running = true;  sendAck(c); return; }
  if (!strcmp(c, "stop"))  { state.running = false; sendAck(c); return; }

  if (!strcmp(c, "set")) {
    if (doc.containsKey("amp"))   state.maxAmplitudeDeg = constrain(doc["amp"].as<int>(), 60, 130);
    if (doc.containsKey("speed")) state.throttle = constrain(doc["speed"].as<float>(), 0.0f, 0.06f);
    sendAck(c); return;
  }
  if (!strcmp(c, "servo")) {
    if (doc.containsKey("l"))    state.leftServoUs   = constrain(doc["l"].as<int>(), SERVO_MIN, SERVO_MAX);
    if (doc.containsKey("r"))    state.rightServoUs  = constrain(doc["r"].as<int>(), SERVO_MIN, SERVO_MAX);
    if (doc.containsKey("revL")) reverseLeft  = doc["revL"].as<int>() == 1;
    if (doc.containsKey("revR")) reverseRight = doc["revR"].as<int>() == 1;
    if (!state.running) writeServos(state.leftServoUs, state.rightServoUs);  // 未扑翼时立即到位
    sendAck(c); return;
  }
  if (!strcmp(c, "nudge")) {
    int d = doc["d"] | 0;
    if (d < 0)      state.trimBias = constrain(state.trimBias - 1, -15, 15);
    else if (d > 0) state.trimBias = constrain(state.trimBias + 1, -15, 15);
    else            state.trimBias = 0;
    sendAck(c); return;
  }
  if (!strcmp(c, "bank")) {
    if (doc.containsKey("deg"))         state.rollSetDeg = constrain(doc["deg"].as<float>(), -45.0f, 45.0f);
    else if (doc.containsKey("center")) state.rollSetDeg = 0.0f;
    sendAck(c); return;
  }
  if (!strcmp(c, "mission")) {
    const char* m = doc["mode"] | "idle";
     if (!strcmp(m, "idle"))    { state.mission = MI_IDLE;    state.missionT = 0.0f; state.rollSetDeg = 0.0f; }
    else if (!strcmp(m, "takeoff")) { state.mission = MI_TAKEOFF; state.missionT = 0.0f; }
    else if (!strcmp(m, "orbit"))   { state.mission = MI_ORBIT;   state.missionT = 0.0f; }
    else if (!strcmp(m, "descend")) { state.mission = MI_DESCEND; state.missionT = 0.0f; }
    else if (!strcmp(m, "land"))    { state.mission = MI_LAND;    state.missionT = 0.0f; }
    else { sendErr("mode"); return; }
    sendAck(c); return;
  }
  if (!strcmp(c, "rev")) {
    if (doc.containsKey("left"))  reverseLeft  = doc["left"].as<int>() == 1;
    if (doc.containsKey("right")) reverseRight = doc["right"].as<int>() == 1;
    sendAck(c); return;
  }
  if (!strcmp(c, "cfg")) {
    if (doc.containsKey("telHz")) telHz = constrain(doc["telHz"].as<int>(), 5, 100);
    sendAck(c); return;
  }
  sendErr("unknown");
}

void setupTcp() {
  tcpServer.begin();
  Serial.println("APP 直连 TCP 就绪: 端口 8080 (NDJSON), 等待 APP 连接...");
}

// 每个 loop() 周期调用: 收命令 + 发周期遥测. 单客户端, 新连接顶掉旧连接.
// 链路丢失时保持最后指令 (与原网页版语义一致), APP 重连后可继续控制.
void serviceTcp() {
  if (tcpServer.hasClient()) {
    WiFiClient nc = tcpServer.available();
    if (nc) {
      if (tcpClient) tcpClient.stop();
      tcpClient = nc;
      tcpClient.setNoDelay(true);
      rxLen = 0;
      lastTelMs = 0;
      sendHello();
      Serial.println("APP 已连接");
    }
  }
  if (!tcpClient) return;
  if (!tcpClient.connected()) {
    tcpClient.stop();
    rxLen = 0;
    Serial.println("APP 断开");
    return;
  }
  while (tcpClient.available()) {
    char ch = (char)tcpClient.read();
    if (ch == '\n' || ch == '\r') {
      if (rxLen > 0) { rxLine[rxLen] = '\0'; handleLine(rxLine); rxLen = 0; }
    } else if (rxLen < (int)sizeof(rxLine) - 1) {
      rxLine[rxLen++] = ch;
    } else {
      rxLen = 0;
      sendErr("line_too_long");
    }
  }
  unsigned long now = millis();
  if (now - lastTelMs >= (unsigned long)(1000 / telHz)) {
    lastTelMs = now;
    sendTel();
  }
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

  setupTcp();
  xTaskCreatePinnedToCore(controlTask, "FlapCtrl", 8192, NULL, 3, NULL, 1);

  Serial.println("系统启动完成！请连接 WiFi (ButterflyDrone) 并启动 APP");
}

void loop() {
  serviceTcp();
  vTaskDelay(5);
}
