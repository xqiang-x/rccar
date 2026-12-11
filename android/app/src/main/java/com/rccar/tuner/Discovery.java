package com.rccar.tuner;

import android.content.Context;
import android.net.ConnectivityManager;
import android.net.LinkProperties;
import android.net.Network;
import android.net.NetworkCapabilities;
import android.net.RouteInfo;

import org.json.JSONObject;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.SocketTimeoutException;
import java.nio.charset.StandardCharsets;

/**
 * 板子自动探测：
 * 1) WiFi 网关 —— 手机连 RCCAR 热点时板子就是网关，直连即可；
 * 2) UDP 广播 —— 向 8899 端口发 RCCAR_DISCOVER，板子回 {name,ip,port}（STA 场景也能找到）。
 * 注意热点无互联网时系统默认网络可能是蜂窝，故必须枚举 WiFi Network 并 bindSocket。
 */
public class Discovery {
    public static final int DISC_PORT = 8899;

    public static Network wifiNetwork(Context ctx) {
        ConnectivityManager cm =
                (ConnectivityManager) ctx.getSystemService(Context.CONNECTIVITY_SERVICE);
        for (Network n : cm.getAllNetworks()) {
            NetworkCapabilities caps = cm.getNetworkCapabilities(n);
            if (caps != null && caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)) return n;
        }
        return null;
    }

    public static String gateway(Context ctx) {
        Network n = wifiNetwork(ctx);
        if (n == null) return null;
        ConnectivityManager cm =
                (ConnectivityManager) ctx.getSystemService(Context.CONNECTIVITY_SERVICE);
        LinkProperties lp = cm.getLinkProperties(n);
        if (lp == null) return null;
        for (RouteInfo r : lp.getRoutes()) {
            InetAddress g = r.getGateway();
            if (r.isDefaultRoute() && g != null && !g.isAnyLocalAddress()
                    && g.getAddress().length == 4) {
                return g.getHostAddress();
            }
        }
        return null;
    }

    /** 返回 {ip, port}；timeoutMs 内无应答返回 null。 */
    public static String[] broadcast(Context ctx, int timeoutMs) {
        try (DatagramSocket s = new DatagramSocket()) {
            Network n = wifiNetwork(ctx);
            if (n != null) n.bindSocket(s);
            s.setBroadcast(true);
            byte[] req = "RCCAR_DISCOVER".getBytes(StandardCharsets.UTF_8);
            s.send(new DatagramPacket(req, req.length,
                    InetAddress.getByName("255.255.255.255"), DISC_PORT));
            String gw = gateway(ctx);
            if (gw != null && gw.matches("\\d+\\.\\d+\\.\\d+\\.\\d+")) {
                String bcast = gw.substring(0, gw.lastIndexOf('.') + 1) + "255";
                s.send(new DatagramPacket(req, req.length,
                        InetAddress.getByName(bcast), DISC_PORT));
            }
            long deadline = System.currentTimeMillis() + timeoutMs;
            byte[] buf = new byte[512];
            while (System.currentTimeMillis() < deadline) {
                s.setSoTimeout((int) Math.max(1, deadline - System.currentTimeMillis()));
                DatagramPacket p = new DatagramPacket(buf, buf.length);
                try {
                    s.receive(p);
                } catch (SocketTimeoutException e) {
                    break;
                }
                try {
                    JSONObject j = new JSONObject(
                            new String(p.getData(), 0, p.getLength(), StandardCharsets.UTF_8));
                    if ("rccar".equals(j.optString("name"))) {
                        String ip = j.optString("ip", p.getAddress().getHostAddress());
                        return new String[]{ip, String.valueOf(j.optInt("port", 80))};
                    }
                } catch (Exception ignored) {
                    // 非 JSON 应答，继续等
                }
            }
        } catch (Exception ignored) {
        }
        return null;
    }
}