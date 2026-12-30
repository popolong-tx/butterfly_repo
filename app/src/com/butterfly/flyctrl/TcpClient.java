package com.butterfly.flyctrl;

import android.net.Network;
import android.os.Handler;
import android.os.Looper;

import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.nio.charset.Charset;
import java.util.concurrent.LinkedBlockingQueue;

/**
 * NDJSON over TCP 客户端：
 *  - 读：后台线程 BufferedReader.readLine()，逐行解析 JSON
 *  - 写：独立发送队列 + 带锁的 OutputStream（每个线程写入都串行化）
 *  - 保活：连接后每秒发一次 {"c":"ping"}
 *
 * 所有 Listener 回调在“读线程”上触发，UI 更新需要自行 post 到主线程。
 */
public class TcpClient {

    public static final String DRONE_IP_DEFAULT = "192.168.4.1";
    public static final int DRONE_PORT_DEFAULT = 8080;

    public interface Listener {
        void onHello(String fw, int telHz);
        void onTelemetry(Telemetry t);
        void onAck(String cmd, boolean ok);
        void onErr(String msg);
        void onPong(long ms);
        /** connected=false 表示断开。 */
        void onStateChanged(boolean connected, String detail);
    }

    private final Listener listener;
    private final Handler mainHandler = new Handler(Looper.getMainLooper());

    private volatile Socket socket;
    private volatile OutputStream out;
    private volatile boolean running;
    private Thread readerThread;
    private Thread senderThread;
    private Thread pingThread;
    private final LinkedBlockingQueue<String> queue = new LinkedBlockingQueue<String>();

    public TcpClient(Listener l) {
        this.listener = l;
    }

    public boolean isConnected() {
        Socket s = socket;
        return s != null && s.isConnected() && !s.isClosed();
    }

    /**
     * 建立 TCP 连接；boundNetwork 非空时把 socket 绑到指定网络
     * （API 29+ WifiNetworkSpecifier 场景必须绑定）。
     */
    public synchronized boolean connect(String ip, int port, Network boundNetwork) throws IOException {
        disconnectInternal(false);
        Socket s = new Socket();
        if (boundNetwork != null) {
            boundNetwork.bindSocket(s);
        }
        s.setTcpNoDelay(true);
        s.connect(new InetSocketAddress(ip, port), 4000);
        socket = s;
        out = s.getOutputStream();
        running = true;

        senderThread = new Thread(new Runnable() {
            @Override public void run() {
                byte[] buf;
                while (running) {
                    try {
                        String line = queue.take();
                        OutputStream o = out;
                        if (o == null) break;
                        buf = (line + "\n").getBytes(Charset.forName("UTF-8"));
                        synchronized (TcpClient.this) {
                            o.write(buf);
                            o.flush();
                        }
                    } catch (InterruptedException ie) {
                        break;
                    } catch (IOException e) {
                        break;
                    }
                }
            }
        }, "tcp-sender");
        senderThread.start();

        pingThread = new Thread(new Runnable() {
            @Override public void run() {
                while (running) {
                    try {
                        Thread.sleep(1000);
                    } catch (InterruptedException e) {
                        break;
                    }
                    if (running) {
                        send("{\"c\":\"ping\"}");
                    }
                }
            }
        }, "tcp-ping");
        pingThread.start();

        readerThread = new Thread(new Runnable() {
            @Override public void run() {
                readLoop();
            }
        }, "tcp-reader");
        readerThread.start();

        notifyState(true, "已连接 " + ip + ":" + port);
        return true;
    }

    /** 入队一行（不含换行）。 */
    public void send(String line) {
        if (!running) return;
        try {
            queue.put(line);
        } catch (InterruptedException ignored) {
        }
    }

    /** 带锁直接写（用于不希望排队的场景）；失败返回 false。 */
    public synchronized boolean sendNow(String line) {
        OutputStream o = out;
        if (o == null || !running) return false;
        try {
            o.write((line + "\n").getBytes(Charset.forName("UTF-8")));
            o.flush();
            return true;
        } catch (IOException e) {
            return false;
        }
    }

    private void readLoop() {
        try {
            BufferedReader r = new BufferedReader(
                    new InputStreamReader(socket.getInputStream(), Charset.forName("UTF-8")));
            String line;
            while (running && (line = r.readLine()) != null) {
                line = line.trim();
                if (line.isEmpty()) continue;
                JSONObject o;
                try {
                    o = new JSONObject(line);
                } catch (Exception parse) {
                    continue;
                }
                String t = o.optString("t", "");
                if ("hello".equals(t)) {
                    listener.onHello(o.optString("fw", "?"), o.optInt("telHz", 10));
                } else if ("tel".equals(t)) {
                    listener.onTelemetry(Telemetry.fromJson(o));
                } else if ("ack".equals(t)) {
                    listener.onAck(o.optString("c", ""), o.optInt("ok", 0) == 1);
                } else if ("err".equals(t)) {
                    listener.onErr(o.optString("msg", ""));
                } else if ("pong".equals(t)) {
                    listener.onPong(o.optLong("ms", 0));
                }
            }
        } catch (IOException e) {
            // 落到下面的断开通知
        } finally {
            boolean wasRunning = running;
            disconnectInternal(false);
            if (wasRunning) {
                notifyState(false, "连接已断开");
            }
        }
    }

    public synchronized void disconnect() {
        if (running || socket != null) {
            disconnectInternal(true);
            notifyState(false, "已断开");
        }
    }

    private synchronized void disconnectInternal(boolean fromCaller) {
        running = false;
        queue.clear();
        Socket s = socket;
        socket = null;
        OutputStream o = out;
        out = null;
        if (s != null) {
            try { s.close(); } catch (IOException ignored) {}
        }
        Thread t = readerThread;
        if (t != null && t != Thread.currentThread()) t.interrupt();
        Thread st = senderThread;
        if (st != null) st.interrupt();
        Thread pt = pingThread;
        if (pt != null) pt.interrupt();
        readerThread = null;
        senderThread = null;
        pingThread = null;
    }

    private void notifyState(final boolean connected, final String detail) {
        mainHandler.post(new Runnable() {
            @Override public void run() {
                listener.onStateChanged(connected, detail);
            }
        });
    }
}
