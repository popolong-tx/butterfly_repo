package com.butterfly.flyctrl;

import android.os.SystemClock;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * 飞行记录：每收到一条遥测写一行 CSV 到 logs/flight_yyyyMMdd_HHmmss.csv。
 * BufferedWriter，每 50 行或 1 秒 flush 一次；stop() 时 flush+close。
 * 所有方法 synchronized，可从读线程写入、UI 线程启停。
 */
public class FlightRecorder {

    public static final String CSV_HEADER =
            "elapsed_ms,wall_time,run,roll,pitch,pwm_l,pwm_r,throttle,trim,bank,mission,vz,vbat,low,crit"
            + ",lmin,lmax,rmin,rmax,thrx,amp_lim,amp_deg,phs_deg,ramp,freq_hz"
            + ",diff,p,d,pcorr,mt_s,servo_l_cfg,servo_r_cfg,rev_l,rev_r"
            + ",ax,ay,az,gx,gy,gz,mpu,loophz,imuhz";

    private static final int FLUSH_ROWS = 50;
    private static final long FLUSH_MS = 1000;

    private BufferedWriter writer;
    private File file;
    private int rowsSinceFlush;
    private long lastFlushAt;
    private final SimpleDateFormat wallFormat =
            new SimpleDateFormat("yyyy-MM-dd HH:mm:ss.SSS", Locale.US);
    private final SimpleDateFormat nameFormat =
            new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US);

    public synchronized boolean isRecording() {
        return writer != null;
    }

    public synchronized File getCurrentFile() {
        return file;
    }

    /** logsDir = getExternalFilesDir(null)/logs，不存在会创建。 */
    public synchronized File start(File logsDir) throws IOException {
        stop();
        if (!logsDir.exists() && !logsDir.mkdirs()) {
            throw new IOException("无法创建目录 " + logsDir);
        }
        File f = new File(logsDir, "flight_" + nameFormat.format(new Date()) + ".csv");
        FileWriter fw = new FileWriter(f, false);
        writer = new BufferedWriter(fw, 8192);
        writer.write(CSV_HEADER);
        writer.newLine();
        writer.flush();
        file = f;
        rowsSinceFlush = 0;
        lastFlushAt = SystemClock.elapsedRealtime();
        return f;
    }

    public synchronized void onTelemetry(Telemetry t) {
        BufferedWriter w = writer;
        if (w == null) return;
        try {
            w.write(t.toCsvRow(wallFormat.format(new Date())));
            w.newLine();
            rowsSinceFlush++;
            long now = SystemClock.elapsedRealtime();
            if (rowsSinceFlush >= FLUSH_ROWS || now - lastFlushAt >= FLUSH_MS) {
                w.flush();
                rowsSinceFlush = 0;
                lastFlushAt = now;
            }
        } catch (IOException e) {
            // 写失败：停止记录，避免反复报错
            stop();
        }
    }

    public synchronized void stop() {
        BufferedWriter w = writer;
        writer = null;
        if (w != null) {
            try {
                w.flush();
                w.close();
            } catch (IOException ignored) {
            }
        }
        file = null;
        rowsSinceFlush = 0;
    }
}
