package com.butterfly.flyctrl;

import org.json.JSONObject;

/**
 * 一条遥测帧 {"t":"tel",...} 的模型。
 * 协议字段与固件 butterflydrone_2s_wifi.ino 保持一致。
 */
public class Telemetry {
    public long ms;        // 运行毫秒
    public int run;        // 扑翼运行 0/1
    public double roll;    // 度
    public double pitch;   // 度
    public int l;          // 左舵机 PWM µs
    public int r;          // 右舵机 PWM µs
    public double thr;     // 速度参数
    public int trim;       // 横滚配平
    public double bank;    // 压坡设定度
    public int mission;    // 任务枚举 0..4
    public double vz;      // 垂直速度 m/s
    public double vbat;    // 电池 V
    public int low;        // 低压标志
    public int crit;       // 临界标志

    public static Telemetry fromJson(JSONObject o) {
        Telemetry t = new Telemetry();
        t.ms = o.optLong("ms", 0);
        t.run = o.optInt("run", 0);
        t.roll = o.optDouble("roll", 0);
        t.pitch = o.optDouble("pitch", 0);
        t.l = o.optInt("L", 0);
        t.r = o.optInt("R", 0);
        t.thr = o.optDouble("thr", 0);
        t.trim = o.optInt("trim", 0);
        t.bank = o.optDouble("bank", 0);
        t.mission = o.optInt("mission", 0);
        t.vz = o.optDouble("vz", 0);
        t.vbat = o.optDouble("vbat", 0);
        t.low = o.optInt("low", 0);
        t.crit = o.optInt("crit", 0);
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

    /** CSV 一行，列顺序与表头一致（不含换行）。 */
    public String toCsvRow(String wallTime) {
        return ms + "," + wallTime + "," + run + "," + roll + "," + pitch + ","
                + l + "," + r + "," + thr + "," + trim + "," + bank + ","
                + mission + "," + vz + "," + vbat + "," + low + "," + crit;
    }
}
