import com.rccar.tuner.WsClient;

/** JVM 冒烟：WsClient 对仿真器 serve 模式收发（java -cp ... WsSmoke [port]） */
public class WsSmoke {
    public static void main(String[] args) throws Exception {
        int port = args.length > 0 ? Integer.parseInt(args[0]) : 8765;
        WsClient ws = new WsClient();
        final int[] got = {0};
        ws.connect("127.0.0.1", port, new WsClient.Listener() {
            @Override
            public void onOpen() {
                System.out.println("OPEN");
            }

            @Override
            public void onMessage(String t) {
                System.out.println("RECV " + t.substring(0, Math.min(100, t.length())));
                got[0]++;
            }

            @Override
            public void onClosed(String r) {
                System.out.println("CLOSED " + r);
            }
        });
        ws.send("{\"cmd\":\"ping\",\"seq\":1}");
        ws.send("{\"cmd\":\"param.set\",\"seq\":2,\"data\":{\"name\":\"cruise_throttle\",\"value\":0.35}}");
        ws.send("{\"cmd\":\"param.get\",\"seq\":3,\"data\":{\"name\":\"cruise_throttle\"}}");
        long t0 = System.currentTimeMillis();
        while (got[0] < 4 && System.currentTimeMillis() - t0 < 5000) Thread.sleep(50);
        ws.close();
        System.out.println(got[0] >= 4 ? "SMOKE PASS" : "SMOKE FAIL");
        System.exit(got[0] >= 4 ? 0 : 1);
    }
}