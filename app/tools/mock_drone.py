#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mock_drone.py — 扑翼蝴蝶固件的 TCP/NDJSON 模拟器 (测试用)

协议与 butterflydrone_2s_wifi.ino 的 serviceTcp() 完全一致:
  下行: {"t":"hello",...} / {"t":"tel",...}(10Hz) / {"t":"ack",...} / {"t":"err",...} / {"t":"pong",...}
  上行: start/stop/set/servo/nudge/bank/mission/rev/cfg/ping

用法:  python mock_drone.py [端口=8080]
接入:  模拟器里 APP 的 IP 填 10.0.2.2 (QEMU 用户态 NAT 指向宿主机), 端口 8080
"""
import json, math, random, socket, sys, threading, time

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8080

# ---- 模拟的飞控状态 (字段与固件 ControlState 对应) ----
S = {
    "run": 0, "amp": 95, "speed": 0.030, "trim": 0, "bank": 0.0,
    "mission": 0, "revL": 0, "revR": 0, "telHz": 10,
    "servoL": 1520, "servoR": 1520,
}
T0 = time.time()
LOG = []
LOG_LOCK = threading.Lock()


def tel_line(ms):
    """按固件字段生成一条逼真遥测: 起飞后小幅姿态振荡 + 电池缓降 + 间歇爬升"""
    t = ms / 1000.0
    flying = S["run"] == 1
    amp = 1.0 if flying else 0.12
    roll = amp * (2.2 * math.sin(2 * math.pi * 0.73 * t) + random.gauss(0, 0.18))
    pitch = amp * (1.1 * math.sin(2 * math.pi * 0.51 * t + 1.0) + random.gauss(0, 0.12))
    # 任务态: orbit 时压坡摆动, takeoff 时上升
    bank = S["bank"]
    if S["mission"] == 2:  # orbit
        bank += 18.0 * math.sin(2 * math.pi * 0.15 * t)
    vz = 0.0
    if flying:
        if S["mission"] == 1:      # takeoff
            vz = 0.45 + random.gauss(0, 0.05)
        elif S["mission"] == 3:    # descend
            vz = -0.35 + random.gauss(0, 0.05)
        else:
            vz = 0.05 * math.sin(2 * math.pi * 0.2 * t) + random.gauss(0, 0.03)
    vbat = max(6.4, 8.05 - 0.0016 * t - (0.004 * t if flying else 0))
    pwmL = S["servoL"] + int(117 * math.sin(2 * math.pi * 4.1 * t)) if flying else S["servoL"]
    pwmR = S["servoR"] + int(117 * math.sin(2 * math.pi * 4.1 * t + 0.3)) if flying else S["servoR"]
    # 慢变控制量 (20Hz 采样足够)
    ampd = 52.3 if flying else 0.0
    ramp = 1.0 if flying else 0.0
    freq = 4.10 if flying else 0.0
    thrx = S["speed"] if flying else 0.0
    diff = 0.05 * math.sin(2 * math.pi * 0.73 * t) if flying else 0.0
    p_out = roll * 0.06 if flying else 0.0
    d_out = -0.02 * math.cos(2 * math.pi * 0.73 * t) if flying else 0.0
    pcorr = pitch * 0.012 if flying else 0.0
    return {
        "t": "tel", "ms": ms, "run": S["run"],
        "roll": round(roll, 2), "pitch": round(pitch, 2),
        "L": pwmL, "R": pwmR,
        "lmin": S["servoL"] - 117 if flying else pwmL,
        "lmax": S["servoL"] + 117 if flying else pwmL,
        "rmin": S["servoR"] - 117 if flying else pwmR,
        "rmax": S["servoR"] + 117 if flying else pwmR,
        "thr": S["speed"], "thrx": round(thrx, 3), "trim": S["trim"], "bank": round(bank, 1),
        "amp": S["amp"], "ampd": ampd, "phs": 0.0, "ramp": ramp, "freq": freq,
        "diff": round(diff, 3), "p": round(p_out, 3), "d": round(d_out, 3), "pcorr": round(pcorr, 3),
        "mission": S["mission"], "mt": round(t if S["mission"] else 0.0, 2), "vz": round(vz, 2),
        "vbat": round(vbat, 2),
        "low": 1 if vbat < 6.80 else 0, "crit": 1 if vbat < 6.40 else 0,
        "sl": S["servoL"], "sr": S["servoR"], "rl": S["revL"], "rr": S["revR"],
        "ax": round(random.gauss(0, 0.05), 3), "ay": round(random.gauss(0, 0.05), 3),
        "az": round(9.81 + random.gauss(0, 0.08), 3),
        "gx": round(random.gauss(0, 0.01), 4), "gy": round(random.gauss(0, 0.01), 4),
        "gz": round(random.gauss(0, 0.01), 4),
        "mpu": 1, "loophz": 166.0, "imuhz": 98.0,
    }


def handle(cmd):
    """执行一条上行命令, 返回应答 dict (与固件 handleLine 一致)"""
    c = cmd.get("c")
    if c == "ping":
        return {"t": "pong", "ms": int((time.time() - T0) * 1000)}
    if c == "start":
        S["run"] = 1
    elif c == "stop":
        S["run"] = 0
    elif c == "set":
        if "amp" in cmd:
            S["amp"] = max(60, min(130, int(cmd["amp"])))
        if "speed" in cmd:
            S["speed"] = max(0.0, min(0.06, float(cmd["speed"])))
    elif c == "servo":
        if "l" in cmd:
            S["servoL"] = max(500, min(2500, int(cmd["l"])))
        if "r" in cmd:
            S["servoR"] = max(500, min(2500, int(cmd["r"])))
        if "revL" in cmd:
            S["revL"] = 1 if cmd["revL"] else 0
        if "revR" in cmd:
            S["revR"] = 1 if cmd["revR"] else 0
    elif c == "nudge":
        d = int(cmd.get("d", 0))
        S["trim"] = max(-15, min(15, S["trim"] + (1 if d > 0 else -1 if d < 0 else -S["trim"])))
    elif c == "bank":
        if "deg" in cmd:
            S["bank"] = max(-45.0, min(45.0, float(cmd["deg"])))
        elif cmd.get("center"):
            S["bank"] = 0.0
    elif c == "mission":
        order = ["idle", "takeoff", "orbit", "descend", "land"]
        m = str(cmd.get("mode", "idle"))
        if m not in order:
            return {"t": "err", "msg": "mode"}
        S["mission"] = order.index(m)
    elif c == "rev":
        if "left" in cmd:
            S["revL"] = 1 if cmd["left"] else 0
        if "right" in cmd:
            S["revR"] = 1 if cmd["right"] else 0
    elif c == "cfg":
        if "telHz" in cmd:
            S["telHz"] = max(5, min(50, int(cmd["telHz"])))
    else:
        return {"t": "err", "msg": "unknown"}
    return {"t": "ack", "c": c, "ok": 1}


def client_thread(conn, addr):
    print(f"[+] 客户端连接 {addr}", flush=True)
    conn.sendall((json.dumps(
        {"t": "hello", "fw": "1.5-mock", "telHz": S["telHz"]}) + "\n").encode())
    conn.settimeout(0.05)
    buf = ""
    last_tel = 0.0
    t0 = time.time()
    try:
        while True:
            # 收命令
            try:
                data = conn.recv(4096)
                if not data:
                    break
                buf += data.decode("utf-8", "replace")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        cmd = json.loads(line)
                    except Exception:
                        resp = {"t": "err", "msg": "json"}
                        print(f"[<] 非法JSON: {line[:80]}", flush=True)
                    else:
                        resp = handle(cmd)
                        with LOG_LOCK:
                            LOG.append((time.strftime("%H:%M:%S"), cmd))
                        print(f"[<] {json.dumps(cmd, ensure_ascii=False)}", flush=True)
                    conn.sendall((json.dumps(resp) + "\n").encode())
            except socket.timeout:
                pass
            # 发周期遥测
            now = time.time()
            if now - last_tel >= 1.0 / S["telHz"]:
                last_tel = now
                ms = int((now - t0) * 1000)
                conn.sendall((json.dumps(tel_line(ms)) + "\n").encode())
    except (BrokenPipeError, ConnectionResetError):
        pass
    finally:
        print(f"[-] 客户端断开 {addr}", flush=True)
        conn.close()


def main():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", PORT))
    srv.listen(1)
    print(f"mock_drone 监听 0.0.0.0:{PORT} (模拟器里填 10.0.2.2:{PORT})", flush=True)
    while True:
        conn, addr = srv.accept()
        threading.Thread(target=client_thread, args=(conn, addr), daemon=True).start()


if __name__ == "__main__":
    main()
