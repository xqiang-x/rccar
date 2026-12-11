package com.rccar.tuner;

import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.security.SecureRandom;
import java.util.Base64;

/**
 * 极简 WebSocket 客户端（RFC6455 客户端帧掩码），与板端 core/comms/ws_codec 同协议。
 * 纯 Java 无 Android 依赖，可在 JVM 上对仿真器冒烟测试。
 */
public class WsClient {
    public interface Listener {
        void onOpen();
        void onMessage(String text);
        void onClosed(String reason);
    }

    private Socket sock;
    private InputStream in;
    private OutputStream out;
    private Thread reader;
    private volatile boolean open;
    private final SecureRandom rnd = new SecureRandom();

    public boolean isOpen() {
        return open;
    }

    public void connect(String host, int port, Listener listener) throws IOException {
        connect(host, port, 4000, listener);
    }

    public void connect(String host, int port, int timeoutMs, Listener listener) throws IOException {
        sock = new Socket();
        sock.connect(new java.net.InetSocketAddress(host, port), timeoutMs);
        sock.setSoTimeout(timeoutMs);
        in = sock.getInputStream();
        out = sock.getOutputStream();

        byte[] keyBytes = new byte[16];
        rnd.nextBytes(keyBytes);
        String key = Base64.getEncoder().encodeToString(keyBytes);
        String req = "GET /ws HTTP/1.1\r\nHost: " + host + ":" + port + "\r\n"
                + "Upgrade: websocket\r\nConnection: Upgrade\r\n"
                + "Sec-WebSocket-Key: " + key + "\r\nSec-WebSocket-Version: 13\r\n\r\n";
        out.write(req.getBytes(StandardCharsets.UTF_8));
        out.flush();

        StringBuilder hdr = new StringBuilder();
        try {
            int c;
            while ((c = in.read()) >= 0) {
                hdr.append((char) c);
                if (hdr.length() >= 4 && hdr.substring(hdr.length() - 4).equals("\r\n\r\n")) break;
            }
            if (!hdr.toString().startsWith("HTTP/1.1 101")) {
                throw new IOException("handshake failed: " + hdr);
            }
        } catch (IOException e) {
            sock.close();
            throw e;
        }
        sock.setSoTimeout(0);
        open = true;
        listener.onOpen();
        reader = new Thread(() -> readLoop(listener), "ws-reader");
        reader.setDaemon(true);
        reader.start();
    }

    private void readLoop(Listener listener) {
        try {
            while (open) {
                int b0 = in.read();
                int b1 = in.read();
                if (b0 < 0 || b1 < 0) break;
                long len = b1 & 0x7F;
                if (len == 126) {
                    len = ((in.read() & 0xFF) << 8) | (in.read() & 0xFF);
                } else if (len == 127) {
                    len = 0;
                    for (int i = 0; i < 8; i++) len = (len << 8) | (in.read() & 0xFF);
                }
                byte[] payload = new byte[(int) len];
                int off = 0;
                while (off < len) {
                    int n = in.read(payload, off, (int) len - off);
                    if (n < 0) throw new IOException("eof");
                    off += n;
                }
                int op = b0 & 0x0F;
                if (op == 0x1) {
                    listener.onMessage(new String(payload, StandardCharsets.UTF_8));
                } else if (op == 0x9) {
                    sendFrame(0xA, payload);
                } else if (op == 0x8) {
                    break;
                }
            }
        } catch (IOException e) {
            // fall through to close
        }
        open = false;
        listener.onClosed("link lost");
    }

    public synchronized void send(String text) throws IOException {
        if (!open) throw new IOException("not connected");
        sendFrame(0x1, text.getBytes(StandardCharsets.UTF_8));
    }

    private void sendFrame(int opcode, byte[] payload) throws IOException {
        byte[] mask = new byte[4];
        rnd.nextBytes(mask);
        int n = payload.length;
        java.io.ByteArrayOutputStream f = new java.io.ByteArrayOutputStream();
        f.write(0x80 | opcode);
        if (n < 126) {
            f.write(0x80 | n);
        } else if (n < 65536) {
            f.write(0x80 | 126);
            f.write(n >> 8);
            f.write(n & 0xFF);
        } else {
            f.write(0x80 | 127);
            for (int i = 7; i >= 0; i--) f.write((int) ((long) n >> (i * 8)) & 0xFF);
        }
        f.write(mask);
        for (int i = 0; i < n; i++) f.write(payload[i] ^ mask[i % 4]);
        out.write(f.toByteArray());
        out.flush();
    }

    public void close() {
        open = false;
        try {
            if (sock != null) sock.close();
        } catch (IOException ignored) {
        }
    }
}