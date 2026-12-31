package com.butterfly.flyctrl;

import org.json.JSONObject;

/**
 * 一条遥测帧 {"t":"tel",...} 的模型 —— 42 个数据字段，
 * 与固件 butterflydrone_2s_wifi.ino 的 sendTel() 逐字段一致。
 * 解析全部用 opt*（缺字段回退默认值），旧固件固件也能正常记录。
 */
public class Telemetry {
    public long ms;          // 运行毫秒
    public int run;          // 扑翼运行 0/1
    public double roll;      // 横滚 度
    public double pitch;     // 俯仰 度
    public int l, r;         // 舵机实时指令 µs（含反向后的实际脉宽）
    public int lmin, lmax;   // 本遥测区间左舵机指令包络 µs
    public int rmin, rmax;   // 本遥测区间右舵机指令包络 µs
    public double thr;       // 速度参数（命令值 0..0.06）
    public double thrx;      // 实际生效速度（含电池降额）
    public int trim;         // 横滚配平 -15..15
    public double bank;      // 压坡设定 度
    public int amp;          // 幅度上限命令 度
    public double ampd;      // 实际幅度指令 度（含软启动斜坡）
    public double phs;       // 左右相位差命令 度
    public double ramp;      // 软启动斜坡 0..1
    public double freq;      // 扑翼频率指令 Hz
    public double diff;      // 横滚差动最终输出（控制律核心量）
    public double p, d;      // 横滚 P/D 控制项
    public double pcorr;     // 俯仰修正项
    public int mission;      // 任务枚举 0..4
    public double mt;        // 当前任务阶段累计时间 s
    public double vz;        // 垂直速度 m/s（上为正）
    public double vbat;      // 电池 V
    public int low, crit;    // 低压 / 临界标志
    public int sl, sr;       // 舵机初始/配平位置 µs
    public int rl, rr;       // 舵机反向标志
    public double ax, ay, az;// 加速度计原始 m/s²
    public double gx, gy, gz;// 陀螺仪原始 rad/s
    public int mpu;          // IMU 就绪 0/1
    public double loophz;    // 控制环频率 Hz
    public double imuhz;     // IMU 更新率 Hz

    public static Telemetry fromJson(JSONObject o) {
        Telemetry t = new Telemetry();
        t.ms = o.optLong("ms", 0);
        t.run = o.optInt("run", 0);
        t.roll = o.optDouble("roll", 0);
        t.pitch = o.optDouble("pitch", 0);
        t.l = o.optInt("L", 0);
        t.r = o.optInt("R", 0);
        t.lmin = o.optInt("lmin", t.l);
        t.lmax = o.optInt("lmax", t.l);
        t.rmin = o.optInt("rmin", t.r);
        t.rmax = o.optInt("rmax", t.r);
        t.thr = o.optDouble("thr", 0);
        t.thrx = o.optDouble("thrx", t.thr);
        t.trim = o.optInt("trim", 0);
        t.bank = o.optDouble("bank", 0);
        t.amp = o.optInt("amp", 0);
        t.ampd = o.optDouble("ampd", 0);
        t.phs = o.optDouble("phs", 0);
        t.ramp = o.optDouble("ramp", 0);
        t.freq = o.optDouble("freq", 0);
        t.diff = o.optDouble("diff", 0);
        t.p = o.optDouble("p", 0);
        t.d = o.optDouble("d", 0);
        t.pcorr = o.optDouble("pcorr", 0);
        t.mission = o.optInt("mission", 0);
        t.mt = o.optDouble("mt", 0);
        t.vz = o.optDouble("vz", 0);
        t.vbat = o.optDouble("vbat", 0);
        t.low = o.optInt("low", 0);
        t.crit = o.optInt("crit", 0);
        t.sl = o.optInt("sl", 0);
        t.sr = o.optInt("sr", 0);
        t.rl = o.optInt("rl", 0);
        t.rr = o.optInt("rr", 0);
        t.ax = o.optDouble("ax", 0);
        t.ay = o.optDouble("ay", 0);
        t.az = o.optDouble("az", 0);
        t.gx = o.optDouble("gx", 0);
        t.gy = o.optDouble("gy", 0);
        t.gz = o.optDouble("gz", 0);
        t.mpu = o.optInt("mpu", 0);
        t.loophz = o.optDouble("loophz", 0);
        t.imuhz = o.optDouble("imuhz", 0);
        return t;
    }

    public static String missionName(int m) {
        switch (m) {
            case 0: return "idle";
            case 1: return "takeoff";
            case 2: return "orbit";
            case 3: return "descend";
            case 4: return "land";
            default: return "?" + m;
        }
    }

    /** CSV 一行，列顺序与 FlightRecorder.CSV_HEADER 逐列一致（43列，不含换行）。 */
    public String toCsvRow(String wallTime) {
        return ms + "," + wallTime + "," + run + "," + roll + "," + pitch + ","
                + l + "," + r + "," + thr + "," + trim + "," + bank + ","
                + mission + "," + vz + "," + vbat + "," + low + "," + crit + ","
                + lmin + "," + lmax + "," + rmin + "," + rmax + "," + thrx + ","
                + amp + "," + ampd + "," + phs + "," + ramp + "," + freq + ","
                + diff + "," + p + "," + d + "," + pcorr + "," + mt + ","
                + sl + "," + sr + "," + rl + "," + rr + ","
                + ax + "," + ay + "," + az + "," + gx + "," + gy + "," + gz + ","
                + mpu + "," + loophz + "," + imuhz;
    }
}
