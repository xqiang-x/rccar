package com.rccar.tuner;

import android.app.Activity;
import android.app.AlertDialog;
import android.Manifest;
import android.content.ClipData;
import android.content.ClipboardManager;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.location.Location;
import android.location.LocationListener;
import android.location.LocationManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.text.InputType;
import android.view.View;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ProgressBar;
import android.widget.SeekBar;
import android.widget.TextView;
import android.widget.ViewFlipper;

import org.json.JSONArray;
import org.json.JSONObject;

import com.amap.api.maps.model.LatLng;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

public class MainActivity extends Activity {
    private WsClient ws;
    private final ExecutorService io = Executors.newSingleThreadExecutor();
    private final Handler ui = new Handler(Looper.getMainLooper());
    private int seq;

    private TextView connStatus, logView, tMode, tPos, tHeading, tSpeed, tPwm, tGps, tBatt,
            tEsc, tSafety, tWifi;
    private int wifiModeVal = 0;
    private Button btnMagCal;
    private Button btnArm;
    private TextView tvPx4State;
    private Button btnArmCtl;
    private TextView tvPx4StateCtl;
    private Button btnBle;
    private TextView tBleState;
    private Button btnPhoneTakeover;
    private boolean phoneTakeover;
    private Button btnAssist;
    private TextView tvAssistCtl, tvAssistMon, tvSteerCal, tvImuStatus;
    private boolean assistOn;
    private TextView tvEscCtl;
    private SeekBar sbThrScale;
    private TextView tvThrScale;
    private boolean thrScaleDragging;
    private SeekBar sbThrLimit;
    private TextView tvThrLimit;
    private boolean thrLimitDragging;
    private final Map<String, EditText> paramFields = new HashMap<>();
    private boolean bleEnabled = true;
    private boolean bleKnown = false;
    private ProgressBar pbMagCal;
    private TextView tvMagCal;
    private LinearLayout paramList;
    private ViewFlipper flipper;
    private JSONObject lastTele;
    private MapController mapCtl;

    private JSONObject curParams;
    private SharedPreferences presets;
    private boolean recording;
    private volatile BufferedWriter tripWriter;
    private volatile String tripName;
    private int tripPoints;
    private TextView tTrip;
    private Button btnRecord;
    private Button btnTrip;

    private volatile float jSteer, jThr;
    private volatile boolean jActive;
    private boolean lightF, lightR;
    private Button btnLightF, btnLightR;
    private boolean following = false;
    private boolean pendingFollow = false;
    private boolean pendingLocate = false;
    private LocationManager locMgr;
    private Button btnFollow;
    private final Map<String, Button> trickBtns = new HashMap<>();
    private final LocationListener followLoc = new LocationListener() {
        @Override
        public void onLocationChanged(Location l) {
            if (!following) return;
            JSONObject d = new JSONObject();
            try {
                d.put("lat", l.getLatitude());
                d.put("lon", l.getLongitude());
                d.put("coordinate", "wgs84");
            } catch (Exception ignored) {
            }
            send("follow.pos", d);
        }

        @Override
        public void onStatusChanged(String provider, int status, Bundle extras) {
        }

        @Override
        public void onProviderEnabled(String provider) {
        }

        @Override
        public void onProviderDisabled(String provider) {
        }
    };
    private final LocationListener locateLoc = new LocationListener() {
        @Override
        public void onLocationChanged(Location l) {
            locMgr.removeUpdates(this);
            mapCtl.centerOnPhone(l.getLatitude(), l.getLongitude());
            log("已定位到手机位置");
        }

        @Override
        public void onStatusChanged(String provider, int status, Bundle extras) {
        }

        @Override
        public void onProviderEnabled(String provider) {
        }

        @Override
        public void onProviderDisabled(String provider) {
        }
    };
    private final Runnable joyTick = new Runnable() {
        @Override
        public void run() {
            if (!jActive) return;
            JSONObject d = new JSONObject();
            try {
                d.put("throttle", jThr);
                d.put("steer", jSteer);
            } catch (Exception ignored) {
            }
            send("drive.manual", d);
            ui.postDelayed(this, 100);
        }
    };

    private static final Map<String, String> LABELS = new HashMap<>();
    static {
        LABELS.put("wheelbase_mm", "轴距(mm)");
        LABELS.put("pwm_steer_mid", "舵机中位");
        LABELS.put("pwm_steer_min", "舵机左限");
        LABELS.put("pwm_steer_max", "舵机右限");
        LABELS.put("pwm_esc_mid", "电调中位");
        LABELS.put("pwm_esc_min", "电调下限");
        LABELS.put("pwm_esc_max", "电调上限");
        LABELS.put("speed_nogps_pwm_min", "无GPS油门下限");
        LABELS.put("speed_nogps_pwm_max", "无GPS油门上限");
        LABELS.put("speed_gps_pwm_min", "有GPS油门下限");
        LABELS.put("speed_gps_pwm_max", "有GPS油门上限");
        LABELS.put("steer_pid_kp", "转向Kp");
        LABELS.put("steer_pid_ki", "转向Ki");
        LABELS.put("steer_pid_kd", "转向Kd");
        LABELS.put("pursuit_lookahead_m", "前视距离(m)");
        LABELS.put("waypoint_radius_m", "到点半径(m)");
        LABELS.put("max_steer_deg", "最大转角(°)");
        LABELS.put("cruise_throttle", "巡航油门");
        LABELS.put("thr_scale", "油门比例(0~1)");
        LABELS.put("thr_limit_us", "油门上限(µs)");
        LABELS.put("str_scale", "转向比例(0.5~3)");
        LABELS.put("tof_stop_mm", "防撞刹停(mm)");
        LABELS.put("tof_slow_mm", "防撞减速(mm)");
        LABELS.put("rc_timeout_ms", "遥控超时(ms)");
        LABELS.put("failsafe_gps_timeout_ms", "GPS丢失容忍(ms)");
        LABELS.put("rth_mode", "返航方式(0原路1直线)");
        LABELS.put("assist_enable", "直线辅助开关");
        LABELS.put("assist_deadband_us", "辅助死区(µs)");
        LABELS.put("assist_kp", "辅助Kp");
        LABELS.put("assist_ki", "辅助Ki");
        LABELS.put("assist_kd", "辅助Kd");
        LABELS.put("assist_max_trim_us", "辅助修正限幅(µs)");
        LABELS.put("assist_min_speed", "辅助最低车速(m/s)");
        LABELS.put("assist_min_thr_us", "辅助油门门槛(µs)");
        LABELS.put("assist_dir", "辅助方向(1/-1)");
        LABELS.put("assist_imu_fallback", "IMU航向回退");
        LABELS.put("steer_cl_enable", "转向角环开关");
        LABELS.put("steer_cl_kp", "角度环Kp(µs/°)");
        LABELS.put("steer_cl_deadband_deg", "角度环死区(°)");
        LABELS.put("steer_cl_max_trim_us", "角度环限幅(µs)");
        LABELS.put("as5600_enable", "AS5600开关(重启)");
        LABELS.put("imu_enable", "SGPM61开关(重启)");
        LABELS.put("imu_yaw_sign", "IMU航向方向(1/-1)");
        LABELS.put("imu_type", "IMU选型0/1/2(重启生效)");
        LABELS.put("mag_swap_xy", "磁轴交换XY");
        LABELS.put("mag_neg_x", "磁轴X反向");
        LABELS.put("mag_neg_y", "磁轴Y反向");
        LABELS.put("mag_off_x", "磁硬铁偏移X");
        LABELS.put("mag_off_y", "磁硬铁偏移Y");
        LABELS.put("mag_scale_x", "磁软铁缩放X");
        LABELS.put("mag_scale_y", "磁软铁缩放Y");
        LABELS.put("brake_decel_mps2", "刹车减速度(m/s²)");
        LABELS.put("react_delay_s", "反应延迟(s)");
        LABELS.put("gimbal_enable", "云台开关");
        LABELS.put("gimbal_pan_mid", "云台水平中位");
        LABELS.put("gimbal_pan_min", "云台水平左限");
        LABELS.put("gimbal_pan_max", "云台水平右限");
        LABELS.put("gimbal_tilt_mid", "云台俯仰中位");
        LABELS.put("gimbal_tilt_min", "云台俯仰下限");
        LABELS.put("gimbal_tilt_max", "云台俯仰上限");
        LABELS.put("gimbal_slew_us_per_s", "云台限速(µs/s,0不限)");
        LABELS.put("light_brake_enable", "刹车灯自动点亮");
        LABELS.put("turn_enable", "转向灯联动/双闪");
        LABELS.put("turn_threshold_us", "转向灯触发偏差(µs)");
        LABELS.put("batt_enable", "电池采样开关(接线后开)");
        LABELS.put("batt_divider", "电池分压比");
        LABELS.put("batt_cells", "锂电芯数");
        LABELS.put("batt_low_cell_v", "单体低压告警(V)");
        LABELS.put("batt_crit_cell_v", "单体临界断油(V)");
        LABELS.put("fence_enable", "电子围栏开关");
        LABELS.put("fence_radius_m", "围栏半径(m)");
        LABELS.put("stall_enable", "堵转保护开关");
        LABELS.put("stall_speed_mps", "堵转判定速度(m/s)");
        LABELS.put("stall_ms", "堵转判定时间(ms)");
        LABELS.put("stall_thr_us", "堵转油门阈值(µs)");
        LABELS.put("roll_enable", "翻车保护开关");
        LABELS.put("roll_angle_deg", "翻车判定倾角(°)");
        LABELS.put("follow_dist_m", "跟随保持距离(m)");
        LABELS.put("trick_throttle", "玩法总速度");
        LABELS.put("trick_speed_mps", "玩法标称车速(m/s)");
        LABELS.put("RA_WHEEL_BASE", "PX4轴距(m)");
        LABELS.put("RA_MAX_STR_ANG", "PX4最大转角(rad)");
        LABELS.put("RA_STR_RATE_LIM", "PX4转向速率(rad/s)");
        LABELS.put("NAV_ACC_RAD", "PX4航点半径(m)");
        LABELS.put("RC_MAP_ROLL", "PX4转向通道");
        LABELS.put("RC_MAP_THROTTLE", "PX4油门通道");
        LABELS.put("COM_RC_IN_MODE", "PX4遥控输入模式");
        LABELS.put("EKF2_MAG_TYPE", "PX4罗盘融合模式");
        LABELS.put("NAV_RCL_ACT", "PX4遥控丢失动作");
    }

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_main);
        connStatus = findViewById(R.id.connStatus);
        logView = findViewById(R.id.logView);
        tMode = findViewById(R.id.tMode);
        tPos = findViewById(R.id.tPos);
        tHeading = findViewById(R.id.tHeading);
        tSpeed = findViewById(R.id.tSpeed);
        tPwm = findViewById(R.id.tPwm);
        tGps = findViewById(R.id.tGps);
        tBatt = findViewById(R.id.tBatt);
        tSafety = findViewById(R.id.tSafety);
        tWifi = findViewById(R.id.tWifi);
        tWifi.setOnClickListener(v -> send("wifi.get", null));
        Button btnWifiMode = findViewById(R.id.btnWifiMode);
        btnWifiMode.setOnClickListener(v -> {
            wifiModeVal = 1 - wifiModeVal;
            btnWifiMode.setText(wifiModeVal == 1 ? "模式:热点+路由器" : "模式:仅热点");
        });
        findViewById(R.id.btnWifiSave).setOnClickListener(v -> {
            JSONObject d = new JSONObject();
            try {
                d.put("ssid", ((EditText) findViewById(R.id.wifiSsid)).getText().toString().trim());
                d.put("pass", ((EditText) findViewById(R.id.wifiPass)).getText().toString());
                d.put("mode", wifiModeVal);
            } catch (Exception ignored) {
            }
            send("wifi.set", d);
            send("wifi.get", null);
        });
        paramList = findViewById(R.id.paramList);
        flipper = findViewById(R.id.flipper);

        findViewById(R.id.tabParams).setOnClickListener(v -> selectTab(0));
        findViewById(R.id.tabMonitor).setOnClickListener(v -> selectTab(1));
        findViewById(R.id.tabControl).setOnClickListener(v -> selectTab(2));
        findViewById(R.id.tabMap).setOnClickListener(v -> selectTab(3));
        selectTab(0);

        mapCtl = new MapController(this, findViewById(R.id.mapView), savedInstanceState);
        btnMagCal = findViewById(R.id.btnMagCal);
        pbMagCal = findViewById(R.id.pbMagCal);
        tvMagCal = findViewById(R.id.tvMagCal);
        btnMagCal.setOnClickListener(v -> {
            boolean running = lastTele != null && lastTele.optDouble("mag_cal", -1) >= 0;
            send(running ? "mag.cal.stop" : "mag.cal.start", null);
        });
        btnArm = findViewById(R.id.btnArm);
        tvPx4State = findViewById(R.id.tvPx4State);
        btnArmCtl = findViewById(R.id.btnArmCtl);
        tvPx4StateCtl = findViewById(R.id.tvPx4StateCtl);
        btnArm.setOnClickListener(v -> toggleArm());
        btnArmCtl.setOnClickListener(v -> toggleArm());
        btnPhoneTakeover = findViewById(R.id.btnPhoneTakeover);
        btnPhoneTakeover.setOnClickListener(v -> {
            boolean on = !phoneTakeover;
            JSONObject d = new JSONObject();
            try {
                d.put("on", on);
            } catch (Exception ignored) {
            }
            send("rc.takeover", d);
            log(on ? "请求手机接管（屏蔽物理遥控）…" : "请求交还物理遥控…");
        });
        updatePhoneTakeoverUi();
        btnAssist = findViewById(R.id.btnAssist);
        tvAssistCtl = findViewById(R.id.tvAssistCtl);
        tvAssistMon = findViewById(R.id.tvAssistMon);
        tvSteerCal = findViewById(R.id.tvSteerCal);
        tvImuStatus = findViewById(R.id.tvImuStatus);
        btnAssist.setOnClickListener(v -> {
            boolean on = !assistOn;
            JSONObject d = new JSONObject();
            try {
                d.put("name", "assist_enable");
                d.put("value", on ? 1 : 0);
            } catch (Exception ignored) {
            }
            send("param.set", d);
            btnAssist.setText(on ? "直线辅助:开" : "直线辅助:关");
            log(on ? "直线辅助总开关：开" : "直线辅助总开关：关");
        });
        findViewById(R.id.btnSteerCalStart).setOnClickListener(v ->
                new AlertDialog.Builder(this)
                        .setTitle("进入转向角标定？")
                        .setMessage("请架空车轮、油门中位；标定期间直线辅助与角度环暂停。"
                                + "用遥控把方向打到中位/左限/右限，分别点“中位/左限/右限”捕获。")
                        .setPositiveButton("进入", (d, w) -> send("steer.cal.start", null))
                        .setNegativeButton("取消", null)
                        .show());
        findViewById(R.id.btnSteerCalCenter).setOnClickListener(v -> captureSteerPoint("center"));
        findViewById(R.id.btnSteerCalLeft).setOnClickListener(v -> captureSteerPoint("left"));
        findViewById(R.id.btnSteerCalRight).setOnClickListener(v -> captureSteerPoint("right"));
        findViewById(R.id.btnSteerCalSave).setOnClickListener(v ->
                new AlertDialog.Builder(this)
                        .setTitle("保存转向标定？")
                        .setMessage("保存后写入 S3 NVS 并自动开启角度环。请确认三点分别在中位、左限、右限捕获。")
                        .setPositiveButton("保存", (d, w) -> send("steer.cal.save", null))
                        .setNegativeButton("取消", null)
                        .show());
        findViewById(R.id.btnSteerCalCancel).setOnClickListener(v -> send("steer.cal.cancel", null));
        findViewById(R.id.btnSteerCalClear).setOnClickListener(v ->
                new AlertDialog.Builder(this)
                        .setTitle("清除转向标定？")
                        .setMessage("将删除 S3 内的转向标定并关闭角度环；直线辅助不受影响。")
                        .setPositiveButton("清除", (d, w) -> send("steer.cal.clear", null))
                        .setNegativeButton("取消", null)
                        .show());
        findViewById(R.id.btnImuProbe).setOnClickListener(v -> {
            log("IMU 波特率探测中（约 1s，分 9600/115200/230400/460800）…");
            send("imu.probe", null);
        });
        findViewById(R.id.btnImuCapture).setOnClickListener(v -> send("imu.capture", null));
        findViewById(R.id.btnImuCal).setOnClickListener(v -> send("imu.cal.start", null));
        tEsc = findViewById(R.id.tEsc);
        tvEscCtl = findViewById(R.id.tvEscCtl);
        sbThrScale = findViewById(R.id.sbThrScale);
        tvThrScale = findViewById(R.id.tvThrScale);
        sbThrScale.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            @Override
            public void onProgressChanged(SeekBar seekBar, int progress, boolean fromUser) {
                if (fromUser) {
                    tvThrScale.setText(String.format("油门比例 %d%%", progress + 30));
                }
            }

            @Override
            public void onStartTrackingTouch(SeekBar seekBar) {
                thrScaleDragging = true;
            }

            @Override
            public void onStopTrackingTouch(SeekBar seekBar) {
                thrScaleDragging = false;
                applyThrScale((seekBar.getProgress() + 30) / 100.0);
            }
        });
        sbThrLimit = findViewById(R.id.sbThrLimit);
        tvThrLimit = findViewById(R.id.tvThrLimit);
        sbThrLimit.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            @Override
            public void onProgressChanged(SeekBar seekBar, int progress, boolean fromUser) {
                if (fromUser) {
                    tvThrLimit.setText(String.format("油门上限 %dµs", 50 + progress * 10));
                }
            }

            @Override
            public void onStartTrackingTouch(SeekBar seekBar) {
                thrLimitDragging = true;
            }

            @Override
            public void onStopTrackingTouch(SeekBar seekBar) {
                thrLimitDragging = false;
                applyThrLimit(50 + seekBar.getProgress() * 10);
            }
        });
        btnBle = findViewById(R.id.btnBle);
        tBleState = findViewById(R.id.tBleState);
        btnBle.setOnClickListener(v -> {
            if (bleEnabled) {
                new AlertDialog.Builder(this)
                        .setTitle("关闭电调蓝牙？")
                        .setMessage("关闭后本 App 与电调断开，SNAIL ESC App 才能连接；需要时在此重新开启。")
                        .setPositiveButton("关闭", (d, w) -> send("ble.set", bleData(false)))
                        .setNegativeButton("取消", null)
                        .show();
            } else {
                send("ble.set", bleData(true));
            }
        });
        tBleState.setOnClickListener(v -> send("ble.get", null));
        findViewById(R.id.btnUndo).setOnClickListener(v -> mapCtl.undo());
        findViewById(R.id.btnLocate).setOnClickListener(v -> locatePhone());
        findViewById(R.id.btnClear).setOnClickListener(v -> mapCtl.clear());
        findViewById(R.id.btnFollow).setOnClickListener(v -> {
            mapCtl.setFollow(!mapCtl.follow());
            ((Button) v).setText(mapCtl.follow() ? "跟车:开" : "跟车:关");
        });
        findViewById(R.id.btnUpload).setOnClickListener(v -> mapCtl.upload(list -> {
            try {
                if (list.size() < 2) {
                    log("地图路线至少需要 2 个点");
                    return;
                }
                JSONArray pts = new JSONArray();
                for (double[] p : list) {
                    JSONObject jp = new JSONObject();
                    jp.put("lat", p[0]);
                    jp.put("lon", p[1]);
                    pts.put(jp);
                }
                JSONObject d = new JSONObject();
                d.put("coordinate", "gcj02");
                d.put("points", pts);
                d.put("auto_start", true);
                send("route.upload", d);
                log("地图路线上传 " + list.size() + " 点，ACK 后自动开始");
            } catch (Exception e) {
                log("upload error: " + e.getMessage());
            }
        }));
        findViewById(R.id.btnConnect).setOnClickListener(v -> connect());
        findViewById(R.id.btnDiscover).setOnClickListener(v -> autoConnect());
        findViewById(R.id.btnRefresh).setOnClickListener(v -> send("param.get", null));
        findViewById(R.id.btnRth).setOnClickListener(v -> send("rth.start", null));
        findViewById(R.id.btnStop).setOnClickListener(v -> {
            send("route.stop", null);   // 先停车（AUTO_LOITER）
            send("px4.manual", null);   // 再交还手动，避免遥控/摇杆无响应
            log("已停止任务并切手动");
        });
        findViewById(R.id.btnRect).setOnClickListener(v -> rectRun());
        wireTrick(R.id.btnTrickUturn, "uturn");
        wireTrick(R.id.btnTrickWiggle, "wiggle");
        wireTrick(R.id.btnTrickRock, "rock");
        wireTrick(R.id.btnTrickDonut, "donut");
        findViewById(R.id.btnTrickStop).setOnClickListener(v -> {
            send("trick.stop", null);
            log("玩法停止");
        });

        presets = getSharedPreferences("presets", MODE_PRIVATE);
        int[] pids = {R.id.btnPreset1, R.id.btnPreset2, R.id.btnPreset3};
        for (int i = 0; i < pids.length; i++) {
            final int slot = i + 1;
            findViewById(pids[i]).setOnClickListener(v -> presetDialog(slot));
        }
        findViewById(R.id.btnExport).setOnClickListener(v -> exportParams());
        findViewById(R.id.btnImport).setOnClickListener(v -> importParams());
        tTrip = findViewById(R.id.tTrip);
        btnRecord = findViewById(R.id.btnRecord);
        btnRecord.setOnClickListener(v -> {
            if (recording) stopRecording();
            else startRecording();
        });
        btnTrip = findViewById(R.id.btnTrip);
        btnTrip.setOnClickListener(v -> {
            if (mapCtl.trackShown()) {
                mapCtl.clearTrack();
                btnTrip.setText("轨迹");
            } else {
                loadTrack();
            }
        });

        JoystickView joy = findViewById(R.id.joystick);
        joy.setOnMove((steer, throttle) -> {
            jSteer = steer;
            jThr = throttle;
            if (steer != 0 || throttle != 0) {
                if (!jActive) {
                    jActive = true;
                    ui.post(joyTick);
                }
            } else {
                jActive = false;
                ui.removeCallbacks(joyTick);
                JSONObject d = new JSONObject();
                try {
                    d.put("throttle", 0);
                    d.put("steer", 0);
                } catch (Exception ignored) {
                }
                send("drive.manual", d);
            }
        });

        JoystickView joyGimbal = findViewById(R.id.joyGimbal);
        joyGimbal.setSpringBack(false);
        joyGimbal.setOnMove((pan, tilt) -> {
            JSONObject d = new JSONObject();
            try {
                d.put("pan", pan);
                d.put("tilt", tilt);
            } catch (Exception ignored) {
            }
            send("gimbal.set", d);
        });
        findViewById(R.id.btnGimbalCenter).setOnClickListener(v -> {
            send("gimbal.center", null);
            joyGimbal.reset();
        });
        btnLightF = findViewById(R.id.btnLightF);
        btnLightR = findViewById(R.id.btnLightR);
        btnLightF.setOnClickListener(v -> {
            lightF = !lightF;
            sendLights();
        });
        btnLightR.setOnClickListener(v -> {
            lightR = !lightR;
            sendLights();
        });
        locMgr = (LocationManager) getSystemService(LOCATION_SERVICE);
        btnFollow = findViewById(R.id.btnFollowMe);
        btnFollow.setOnClickListener(v -> {
            if (following) {
                stopFollow();
                return;
            }
            if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION)
                    != PackageManager.PERMISSION_GRANTED) {
                pendingFollow = true;
                requestPermissions(new String[]{Manifest.permission.ACCESS_FINE_LOCATION}, 1);
                return;
            }
            startFollow();
        });
        autoConnect();
    }

    private void startFollow() {
        following = true;
        btnFollow.setText("跟随:开");
        btnFollow.setTextColor(getColor(R.color.accent));
        send("follow.start", null);
        try {
            locMgr.requestLocationUpdates(LocationManager.GPS_PROVIDER, 1000, 0,
                    followLoc, Looper.getMainLooper());
            locMgr.requestLocationUpdates(LocationManager.NETWORK_PROVIDER, 1000, 0,
                    followLoc, Looper.getMainLooper());
        } catch (SecurityException | IllegalArgumentException e) {
            log("定位不可用: " + e.getMessage());
        }
        log("跟随开始：车将开到离你约2m处停住");
    }

    private void stopFollow() {
        if (!following) return;
        following = false;
        btnFollow.setText("跟随:关");
        btnFollow.setTextColor(getColor(R.color.text_secondary));
        locMgr.removeUpdates(followLoc);
        send("follow.stop", null);
    }

    private void wireTrick(int btnId, String id) {
        Button b = findViewById(btnId);
        trickBtns.put(id, b);
        b.setOnClickListener(v -> playTrick(id));
    }

    private void playTrick(String id) {
        JSONObject d = new JSONObject();
        try {
            d.put("id", id);
        } catch (Exception ignored) {
        }
        send("trick.play", d);
        log("一键玩法: " + id);
    }

    private void updateTrickHighlight() {
        String t = lastTele != null ? lastTele.optString("trick") : "";
        boolean any = !t.isEmpty();
        for (Map.Entry<String, Button> e : trickBtns.entrySet()) {
            boolean on = e.getKey().equals(t);
            e.getValue().setTextColor(getColor(!any || on
                    ? R.color.accent : R.color.text_secondary));
        }
    }

    private void locatePhone() {
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION)
                != PackageManager.PERMISSION_GRANTED) {
            pendingLocate = true;
            requestPermissions(new String[]{Manifest.permission.ACCESS_FINE_LOCATION}, 2);
            return;
        }
        Location best = null;
        try {
            for (String prov : new String[]{LocationManager.GPS_PROVIDER,
                    LocationManager.NETWORK_PROVIDER}) {
                if (!locMgr.isProviderEnabled(prov)) continue;
                Location l = locMgr.getLastKnownLocation(prov);
                if (l != null && (best == null || l.getTime() > best.getTime())) best = l;
            }
        } catch (SecurityException e) {
            log("定位权限异常: " + e.getMessage());
            return;
        }
        if (best != null) {
            mapCtl.centerOnPhone(best.getLatitude(), best.getLongitude());
            log("已定位到手机位置");
            return;
        }
        boolean any = false;
        try {
            for (String prov : new String[]{LocationManager.GPS_PROVIDER,
                    LocationManager.NETWORK_PROVIDER}) {
                if (locMgr.isProviderEnabled(prov)) {
                    locMgr.requestLocationUpdates(prov, 0, 0, locateLoc, Looper.getMainLooper());
                    any = true;
                }
            }
        } catch (SecurityException | IllegalArgumentException e) {
            log("定位不可用: " + e.getMessage());
            return;
        }
        if (any) log("正在获取手机位置…（到室外或开GPS更快）");
        else log("手机定位不可用：请开启GPS或位置服务");
    }

    @Override
    public void onRequestPermissionsResult(int req, String[] perms, int[] results) {
        if (req == 1 && pendingFollow) {
            pendingFollow = false;
            if (results.length > 0 && results[0] == PackageManager.PERMISSION_GRANTED) {
                startFollow();
            } else {
                log("需要定位权限才能跟随");
            }
        } else if (req == 2 && pendingLocate) {
            pendingLocate = false;
            if (results.length > 0 && results[0] == PackageManager.PERMISSION_GRANTED) {
                locatePhone();
            } else {
                log("需要定位权限才能定位手机位置");
            }
        }
    }

    private void sendLights() {
        JSONObject d = new JSONObject();
        try {
            d.put("front", lightF);
            d.put("rear", lightR);
        } catch (Exception ignored) {
        }
        send("lights.set", d);
        btnLightF.setText(lightF ? "前灯:开" : "前灯:关");
        btnLightR.setText(lightR ? "后灯:开" : "后灯:关");
        btnLightF.setTextColor(getColor(lightF ? R.color.accent : R.color.text_secondary));
        btnLightR.setTextColor(getColor(lightR ? R.color.accent : R.color.text_secondary));
    }

    private void selectTab(int i) {
        flipper.setDisplayedChild(i);
        int[] ids = {R.id.tabParams, R.id.tabMonitor, R.id.tabControl, R.id.tabMap};
        for (int j = 0; j < ids.length; j++) {
            Button b = findViewById(ids[j]);
            b.setBackgroundResource(j == i ? R.drawable.bg_tab_active : R.drawable.bg_card);
            b.setTextColor(getColor(j == i ? R.color.accent : R.color.text_secondary));
        }
    }

    private void connect() {
        String host = ((EditText) findViewById(R.id.host)).getText().toString().trim();
        int port;
        try {
            port = Integer.parseInt(((EditText) findViewById(R.id.port)).getText().toString().trim());
        } catch (NumberFormatException e) {
            port = 80;
        }
        connStatus.setText("连接中…");
        int p = port;
        io.execute(() -> {
            String err = openWs(host, p, 4000);
            if (err != null) ui.post(() -> {
                connStatus.setText("失败");
                connStatus.setTextColor(getColor(R.color.danger));
                log("connect error: " + err);
            });
        });
    }

    /** io 线程调用；null=成功（onOpen 会更新 UI），否则返回错误信息。 */
    private String openWs(String host, int p, int timeoutMs) {
        if (ws != null) ws.close();
        ws = new WsClient();
        try {
            ws.connect(host, p, timeoutMs, new WsClient.Listener() {
                @Override
                public void onOpen() {
                    ui.post(() -> {
                        connStatus.setText("已连接");
                        connStatus.setTextColor(getColor(R.color.accent));
                        log("connected " + host + ":" + p);
                        send("param.get", null);
                        send("wifi.get", null);
                        send("ble.get", null);
                    });
                }

                @Override
                public void onMessage(String text) {
                    ui.post(() -> handle(text));
                }

                @Override
                public void onClosed(String reason) {
                    ui.post(() -> {
                        connStatus.setText("断开");
                        connStatus.setTextColor(getColor(R.color.danger));
                        jActive = false;
                        ui.removeCallbacks(joyTick);
                        stopFollow();
                        log("closed: " + reason);
                    });
                }
            });
            return null;
        } catch (Exception e) {
            return e.getMessage() == null ? e.toString() : e.getMessage();
        }
    }

    private void setAddr(String host, String port) {
        ((EditText) findViewById(R.id.host)).setText(host);
        ((EditText) findViewById(R.id.port)).setText(port);
    }

    private void autoConnect() {
        connStatus.setText("探测中…");
        connStatus.setTextColor(getColor(R.color.text_secondary));
        io.execute(() -> {
            String gw = Discovery.gateway(this);
            if (gw != null && openWs(gw, 80, 1500) == null) {
                ui.post(() -> {
                    setAddr(gw, "80");
                    log("网关直连 " + gw);
                });
                return;
            }
            String[] hp = Discovery.broadcast(this, 1500);
            if (hp != null && openWs(hp[0], Integer.parseInt(hp[1]), 2000) == null) {
                ui.post(() -> {
                    setAddr(hp[0], hp[1]);
                    log("广播发现 " + hp[0] + ":" + hp[1]);
                });
                return;
            }
            ui.post(() -> {
                connStatus.setText("未找到");
                connStatus.setTextColor(getColor(R.color.danger));
                log("未发现设备：连上板子 WiFi 后点\"探测\"，或手动输 IP");
            });
        });
    }

    private void send(String cmd, JSONObject data) {
        JSONObject msg = new JSONObject();
        try {
            msg.put("cmd", cmd);
            msg.put("seq", ++seq);
            if (data != null) msg.put("data", data);
        } catch (Exception ignored) {
        }
        String text = msg.toString();
        io.execute(() -> {
            try {
                if (ws != null && ws.isOpen()) ws.send(text);
            } catch (Exception e) {
                ui.post(() -> log("send error: " + e.getMessage()));
            }
        });
    }

    private void captureSteerPoint(String point) {
        JSONObject d = new JSONObject();
        try {
            d.put("point", point);
        } catch (Exception ignored) {
        }
        send("steer.cal.capture", d);
        log("捕获转向点: " + point);
    }

    private void toggleArm() {
        boolean armed = lastTele != null && lastTele.optBoolean("armed");
        send(armed ? "px4.disarm" : "px4.arm", null);
    }

    private void applyThrScale(double scale) {
        JSONObject d = new JSONObject();
        try {
            d.put("name", "thr_scale");
            d.put("value", scale);
        } catch (Exception ignored) {
        }
        send("param.set", d);
        tvThrScale.setText(String.format("油门比例 %d%%", Math.round(scale * 100)));
        EditText f = paramFields.get("thr_scale");
        if (f != null && !f.hasFocus()) f.setText(String.valueOf(scale));
        if (curParams != null) {
            try {
                curParams.put("thr_scale", scale);
            } catch (Exception ignored) {
            }
        }
    }

    private void applyThrLimit(int us) {
        JSONObject d = new JSONObject();
        try {
            d.put("name", "thr_limit_us");
            d.put("value", us);
        } catch (Exception ignored) {
        }
        send("param.set", d);
        tvThrLimit.setText(String.format("油门上限 %dµs", us));
        EditText f = paramFields.get("thr_limit_us");
        if (f != null && !f.hasFocus()) f.setText(String.valueOf(us));
        if (curParams != null) {
            try {
                curParams.put("thr_limit_us", us);
            } catch (Exception ignored) {
            }
        }
    }

    private JSONObject bleData(boolean on) {
        JSONObject d = new JSONObject();
        try {
            d.put("enabled", on);
        } catch (Exception ignored) {
        }
        return d;
    }

    private void handle(String text) {
        try {
            JSONObject m = new JSONObject(text);
            if ("telemetry".equals(m.optString("cmd"))) {
                lastTele = m.optJSONObject("data");
                updateMonitor();
                return;
            }
            if (m.has("event")) {
                String ev = m.optString("event");
                if ("mag.cal".equals(ev)) {
                    JSONObject d = m.optJSONObject("data");
                    String msg = "磁力校准完成 off=" + (d != null ? d.optJSONArray("off") : null)
                            + " scale=" + (d != null ? d.optJSONArray("scale") : null);
                    log(msg);
                    tvMagCal.setText("完成✓");
                    pbMagCal.setProgress(100);
                } else if ("batt".equals(ev)) {
                    JSONObject d = m.optJSONObject("data");
                    log("电池告警: " + (d != null ? d.optString("state") : "?")
                            + " " + (d != null ? d.optDouble("volts") : 0) + "V");
                } else if ("safety".equals(ev)) {
                    JSONObject d = m.optJSONObject("data");
                    if (d != null) {
                        StringBuilder sb = new StringBuilder("安全事件:");
                        if (d.optBoolean("fence")) sb.append(" 围栏越界");
                        if (d.optBoolean("stall")) sb.append(" 堵转");
                        if (d.optBoolean("roll")) sb.append(" 翻车");
                        if (sb.length() == 5) sb.append(" 全部解除");
                        log(sb.toString());
                    }
                } else if ("trick.done".equals(ev)) {
                    JSONObject d = m.optJSONObject("data");
                    String reason = d != null ? d.optString("reason") : "";
                    String why = "obstacle".equals(reason) ? "（遇到障碍）"
                            : "rc".equals(reason) ? "（遥控接管）"
                            : "px4_lost".equals(reason) ? "（PX4 断链）"
                            : "disarmed".equals(reason) ? "（已上锁）" : "";
                    log("玩法完成: " + (d != null ? d.optString("id") : "") + why);
                } else if ("px4.log".equals(ev)) {
                    JSONObject d = m.optJSONObject("data");
                    int sev = d != null ? d.optInt("severity") : 0;
                    String txt = d != null ? d.optString("text") : "";
                    log("PX4[" + sev + "]: " + txt);
                } else if ("arm.result".equals(ev)) {
                    JSONObject d = m.optJSONObject("data");
                    boolean aok = d != null && d.optBoolean("ok");
                    int res = d != null ? d.optInt("result", -1) : -1;
                    log(aok ? "解锁成功" : "解锁失败 result=" + res + "（见 PX4 日志）");
                } else if ("route.upload".equals(ev)) {
                    JSONObject d = m.optJSONObject("data");
                    boolean rok = d != null && d.optBoolean("ok");
                    boolean auto = d != null && d.optBoolean("auto");
                    if (rok) {
                        log("航点上传完成" + (auto ? "，等待 PX4 加载后自动开始" : ""));
                    } else {
                        log("航点上传被拒 type=" + (d != null ? d.optInt("type", -1) : -1));
                    }
                } else if ("route.start".equals(ev)) {
                    JSONObject d = m.optJSONObject("data");
                    boolean sok = d != null && d.optBoolean("ok");
                    log(sok ? "任务已启动" : "任务启动失败 result="
                            + (d != null ? d.optInt("result", -1) : -1));
                } else {
                    log("事件: " + ev);
                }
                return;
            }
            String cmd = m.optString("cmd");
            boolean ok = m.optBoolean("ok");
            JSONObject d = m.optJSONObject("data");
            if ("param.get".equals(cmd) && ok && d != null) {
                buildParamRows(d.optJSONObject("params"));
            } else if ("param.set".equals(cmd)) {
                log((ok ? "保存成功 " : "保存失败 ") + (d != null ? d.optString("name") : ""));
                if (ok && d != null && "thr_scale".equals(d.optString("name"))
                        && !thrScaleDragging && sbThrScale != null) {
                    double ts = Math.max(0.30, Math.min(1.0, d.optDouble("value", 1.0)));
                    sbThrScale.setProgress((int) Math.round(ts * 100 - 30));
                    tvThrScale.setText(String.format("油门比例 %d%%", Math.round(ts * 100)));
                }
                if (ok && d != null && "thr_limit_us".equals(d.optString("name"))
                        && !thrLimitDragging && sbThrLimit != null) {
                    int lim = (int) Math.round(d.optDouble("value", 100));
                    lim = Math.max(50, Math.min(300, lim));
                    int prog = (int) Math.round((lim - 50) / 10.0);
                    sbThrLimit.setProgress(prog);
                    tvThrLimit.setText(String.format("油门上限 %dµs", 50 + prog * 10));
                }
            } else if ("wifi.get".equals(cmd) && ok && d != null) {
                wifiModeVal = d.optInt("mode", 0);
                ((Button) findViewById(R.id.btnWifiMode)).setText(
                        wifiModeVal == 1 ? "模式:热点+路由器" : "模式:仅热点");
                ((EditText) findViewById(R.id.wifiSsid)).setText(d.optString("ssid"));
                boolean sta = d.optBoolean("sta");
                tWifi.setText("状态: " + (wifiModeVal == 0 ? "仅热点"
                        : sta ? "已连路由器 " + d.optString("ip")
                                + " (" + d.optInt("rssi") + "dBm)" : "路由器连接中…")
                        + "（点击刷新）");
                tWifi.setTextColor(getColor(wifiModeVal == 1 && !sta
                        ? R.color.warning : R.color.text_primary));
            } else if ("ble.get".equals(cmd) && ok && d != null) {
                bleEnabled = d.optBoolean("enabled", true);
                bleKnown = true;
                updateBleUi(d.optBoolean("connected"));
            } else if ("ble.set".equals(cmd)) {
                if (ok && d != null) {
                    bleEnabled = d.optBoolean("enabled", bleEnabled);
                    bleKnown = true;
                }
                log((ok ? "电调蓝牙: " : "电调蓝牙设置失败: ") + (bleEnabled ? "开启" : "关闭"));
                send("ble.get", null);
            } else if ("rc.takeover".equals(cmd)) {
                if (ok && d != null) {
                    phoneTakeover = d.optBoolean("on", phoneTakeover);
                    updatePhoneTakeoverUi();
                    log(phoneTakeover ? "手机接管已开启：物理遥控已屏蔽" : "已交还物理遥控");
                } else {
                    log("手机接管设置失败: " + m.optString("error"));
                }
            } else if (cmd.startsWith("steer.cal.")) {
                if (!ok) {
                    log("转向标定失败: " + m.optString("error"));
                } else if (d != null) {
                    if (d.optBoolean("cleared")) {
                        tvSteerCal.setText("标定: 已清除");
                    } else if (d.optBoolean("valid")) {
                        tvSteerCal.setText(String.format("标定: 已保存 dir=%d raw=%d/%d/%d",
                                d.optInt("dir"), d.optInt("center_raw"),
                                d.optInt("left_raw"), d.optInt("right_raw")));
                    } else if (d.has("raw")) {
                        tvSteerCal.setText(String.format("标定: %s raw=%d us=%d",
                                d.optString("point", "进入标定"),
                                d.optInt("raw"), d.optInt("us")));
                    } else if ("steer.cal.cancel".equals(cmd)) {
                        tvSteerCal.setText("标定: 已取消");
                    }
                }
            } else if ("imu.probe".equals(cmd)) {
                if (!ok) {
                    log("IMU 探测失败: " + m.optString("error"));
                } else if (d != null) {
                    StringBuilder sb = new StringBuilder("IMU 探测 proto=")
                            .append(d.optInt("proto")).append(" rx=").append(d.optInt("rx"));
                    JSONArray arr = d.optJSONArray("results");
                    if (arr != null) {
                        for (int i = 0; i < arr.length(); i++) {
                            JSONObject o = arr.optJSONObject(i);
                            if (o == null) continue;
                            sb.append("\n  ").append(o.optLong("baud")).append("Hz ")
                                    .append(o.optInt("bytes")).append("B head=")
                                    .append(o.optString("head"));
                        }
                    }
                    log(sb.toString());
                }
            } else if ("imu.capture".equals(cmd)) {
                log(ok && d != null ? "IMU HEX: " + d.optString("hex") : "IMU 抓包失败");
            } else if (cmd.startsWith("imu.cal.")) {
                if (ok && d != null) {
                    log("IMU 零偏: state=" + d.optInt("state") + " proto=" + d.optInt("proto"));
                } else {
                    log("IMU 零偏失败: " + m.optString("error")
                            + "（协议未知时仅使用 PX4 航向）");
                }
            } else if (!ok) {
                log("命令失败: " + cmd + " " + m.optString("error"));
            }
        } catch (Exception e) {
            log("bad msg: " + e.getMessage());
        }
    }

    private void buildParamRows(JSONObject params) {
        if (params == null) return;
        curParams = params;
        paramList.removeAllViews();
        paramFields.clear();
        Map<String, Object> sorted = new TreeMap<>();
        for (Iterator<String> it = params.keys(); it.hasNext(); ) {
            String k = it.next();
            sorted.put(k, params.opt(k));
        }
        for (Map.Entry<String, Object> e : sorted.entrySet()) {
            String key = e.getKey();
            LinearLayout row = new LinearLayout(this);
            row.setOrientation(LinearLayout.HORIZONTAL);
            row.setBackgroundResource(R.drawable.bg_card);
            row.setPadding(dp(10), dp(8), dp(10), dp(8));
            LinearLayout.LayoutParams rowLp = new LinearLayout.LayoutParams(
                    LinearLayout.LayoutParams.MATCH_PARENT,
                    LinearLayout.LayoutParams.WRAP_CONTENT);
            rowLp.bottomMargin = dp(6);
            row.setLayoutParams(rowLp);
            row.setGravity(android.view.Gravity.CENTER_VERTICAL);

            LinearLayout labels = new LinearLayout(this);
            labels.setOrientation(LinearLayout.VERTICAL);
            labels.setLayoutParams(new LinearLayout.LayoutParams(0,
                    LinearLayout.LayoutParams.WRAP_CONTENT, 1));
            String cn = LABELS.get(key);
            if (cn != null) {
                TextView cnView = new TextView(this);
                cnView.setText(cn);
                cnView.setTextColor(getColor(R.color.text_primary));
                cnView.setTextSize(13);
                labels.addView(cnView);
            }
            TextView keyView = new TextView(this);
            keyView.setText(key);
            keyView.setTextColor(getColor(R.color.text_secondary));
            keyView.setTextSize(11);
            labels.addView(keyView);

            EditText val = new EditText(this);
            val.setText(String.valueOf(e.getValue()));
            val.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL
                    | InputType.TYPE_NUMBER_FLAG_SIGNED);
            val.setBackgroundResource(R.drawable.bg_edit);
            val.setPadding(dp(10), 0, dp(10), 0);
            val.setTextSize(14);
            val.setLayoutParams(new LinearLayout.LayoutParams(dp(96), dp(42)));
            paramFields.put(key, val);
            Button save = new Button(this);
            save.setText("保存");
            save.setBackgroundResource(R.drawable.btn_outline);
            save.setTextColor(getColor(R.color.accent));
            save.setTextSize(13);
            save.setStateListAnimator(null);
            LinearLayout.LayoutParams saveLp = new LinearLayout.LayoutParams(dp(72), dp(42));
            saveLp.leftMargin = dp(8);
            save.setLayoutParams(saveLp);
            save.setOnClickListener(v -> {
                try {
                    double x = Double.parseDouble(val.getText().toString());
                    JSONObject d = new JSONObject();
                    d.put("name", key);
                    d.put("value", x);
                    send("param.set", d);
                } catch (Exception ex) {
                    log("数值非法: " + key);
                }
            });
            row.addView(labels);
            row.addView(val);
            row.addView(save);
            paramList.addView(row);
        }
        if (sbThrScale != null && !thrScaleDragging) {
            double ts = Math.max(0.30, Math.min(1.0, params.optDouble("thr_scale", 1.0)));
            sbThrScale.setProgress((int) Math.round(ts * 100 - 30));
            tvThrScale.setText(String.format("油门比例 %d%%", Math.round(ts * 100)));
        }
        if (sbThrLimit != null && !thrLimitDragging) {
            int lim = (int) Math.round(params.optDouble("thr_limit_us", 100));
            lim = Math.max(50, Math.min(300, lim));
            int prog = (int) Math.round((lim - 50) / 10.0);
            sbThrLimit.setProgress(prog);
            tvThrLimit.setText(String.format("油门上限 %dµs", 50 + prog * 10));
        }
        log("参数已加载 " + sorted.size() + " 项");
    }

    private void updatePhoneTakeoverUi() {
        if (btnPhoneTakeover == null) return;
        btnPhoneTakeover.setText(phoneTakeover ? "手机接管:开" : "手机接管:关");
        btnPhoneTakeover.setBackgroundResource(phoneTakeover
                ? R.drawable.btn_warning : R.drawable.btn_outline);
        btnPhoneTakeover.setTextColor(getColor(phoneTakeover
                ? R.color.warning : R.color.accent));
    }

    private void updateMonitor() {
        if (lastTele == null) return;
        boolean takeover = lastTele.optBoolean("rc_takeover", phoneTakeover);
        if (takeover != phoneTakeover) {
            phoneTakeover = takeover;
            updatePhoneTakeoverUi();
        }
        String trick = lastTele.optString("trick");
        boolean armed = lastTele.optBoolean("armed");
        tMode.setText("模式: " + lastTele.optString("mode")
                + (armed ? " [已解锁]" : " [未解锁]")
                + (phoneTakeover ? " [手机接管]" : "")
                + (lastTele.optBoolean("follow") ? " (跟随)" : "")
                + (!trick.isEmpty() ? " (玩法:" + trick + ")" : ""));
        btnArm.setText(armed ? "上锁" : "解锁");
        btnArmCtl.setText(armed ? "上锁" : "解锁");
        int pxState = lastTele.optInt("px4_state", 0);
        String pxStateStr = pxState == 3 ? "待机" : pxState == 4 ? "运行"
                : pxState == 5 ? "临界" : pxState == 6 ? "紧急" : pxState == 0 ? "初始化" : "状态" + pxState;
        String px4s = "PX4: " + pxStateStr + " 传感器0x"
                + Integer.toHexString(lastTele.optInt("px4_sensors", 0));
        tvPx4State.setText(px4s);
        tvPx4StateCtl.setText(px4s);
        updateTrickHighlight();
        tPos.setText(String.format("位置: %.6f, %.6f",
                lastTele.optDouble("lat"), lastTele.optDouble("lon")));
        tHeading.setText(String.format("航向: %.1f°", lastTele.optDouble("heading_deg")));
        tSpeed.setText(String.format("速度: %.2f m/s", lastTele.optDouble("speed")));
        tPwm.setText("PWM: 电调 " + lastTele.optInt("esc_us")
                + " / 舵机 " + lastTele.optInt("steer_us")
                + " / 云台 " + lastTele.optInt("pan_us") + "/" + lastTele.optInt("tilt_us")
                + "  灯:" + (lastTele.optBoolean("light_f") ? "前" : "-")
                + (lastTele.optBoolean("light_r") ? "后" : "-"));
        tGps.setText("GPS: " + (lastTele.optBoolean("gps_valid") ? "有效" : "无定位")
                + " 卫星 " + lastTele.optInt("sats"));
        int bs = lastTele.optInt("batt", -1);
        tBatt.setText(String.format("电池: %.2fV %s", lastTele.optDouble("batt_v"),
                bs == 2 ? "临界断油!" : bs == 1 ? "低压告警" : bs == 0 ? "正常" : "未接采样"));
        tBatt.setTextColor(getColor(bs == 2 ? R.color.danger
                : bs == 1 ? R.color.warning : R.color.text_primary));
        boolean escOk = lastTele.optBoolean("esc_ok");
        String escText;
        if (escOk) {
            double t1 = lastTele.optDouble("esc_temp"), t2 = lastTele.optDouble("esc_temp2");
            String temp = (t1 > 0 || t2 > 0) ? String.format(" · %.0f/%.0f°C", t1, t2) : "";
            escText = String.format("电调: %.1fV · %d eRPM%s",
                    lastTele.optDouble("esc_v"), lastTele.optInt("esc_erpm"), temp);
            tEsc.setTextColor(getColor(R.color.accent));
        } else {
            escText = !bleKnown || bleEnabled
                    ? "电调: 无数据（搜索/连接中…）" : "电调: 蓝牙已关闭";
            tEsc.setTextColor(getColor(R.color.text_secondary));
        }
        tEsc.setText(escText);
        tvEscCtl.setText(escText);
        updateBleUi(escOk);
        boolean fence = lastTele.optBoolean("fence");
        boolean stall = lastTele.optBoolean("stall");
        boolean roll = lastTele.optBoolean("roll");
        double hm = lastTele.optDouble("home_m", -1);
        tSafety.setText(String.format("安全: 距home %s 倾角%.0f° %s%s%s",
                hm < 0 ? "--" : String.format("%.0fm", hm),
                lastTele.optDouble("tilt_deg"),
                fence ? "越界!" : "围栏OK",
                stall ? " 堵转!" : "", roll ? " 翻车!" : ""));
        tSafety.setTextColor(getColor(fence || stall || roll
                ? R.color.danger : R.color.text_primary));
        if (mapCtl != null) {
            mapCtl.onTelemetry(lastTele.optDouble("lat"), lastTele.optDouble("lon"),
                    lastTele.optDouble("heading_deg"));
        }
        if (recording) recordPoint(lastTele);
        double mc = lastTele.optDouble("mag_cal", -1);
        if (mc >= 0) {
            pbMagCal.setProgress((int) (mc * 100));
            tvMagCal.setText("旋转中 " + (int) (mc * 100) + "%");
            btnMagCal.setText("取消校准");
        } else {
            btnMagCal.setText("磁力校准");
            if (!tvMagCal.getText().toString().startsWith("完成")) {
                pbMagCal.setProgress(0);
                tvMagCal.setText("待机");
            }
        }
        updateAssistUi();
    }

    private void updateAssistUi() {
        if (btnAssist == null || lastTele == null) return;
        if (!lastTele.has("steer_raw")) {
            btnAssist.setText("直线辅助:--");
            tvAssistCtl.setText("辅助: 固件未升级");
            tvAssistMon.setText("辅助: --");
            tvSteerCal.setText("标定: --");
            tvImuStatus.setText("IMU: --");
            return;
        }
        assistOn = lastTele.optBoolean("assist_on", assistOn);
        boolean active = lastTele.optBoolean("assist_active");
        int src = lastTele.optInt("assist_src", 0);
        String srcName = src == 1 ? "PX4" : src == 2 ? "IMU" : "无航向";
        int atrim = (int) Math.round(lastTele.optDouble("assist_trim", 0));
        double ah = lastTele.optDouble("assist_heading_deg", 0);
        double ar = lastTele.optDouble("assist_rate", 0);
        boolean angOk = lastTele.optBoolean("steer_angle_valid");
        double ang = lastTele.optDouble("steer_angle_deg", 0);
        int raw = lastTele.optInt("steer_raw");
        boolean calValid = lastTele.optBoolean("steer_cal_valid");
        boolean calMode = lastTele.optBoolean("steer_cal_mode");
        boolean clOn = lastTele.optBoolean("steer_cl_enable");
        boolean clActive = lastTele.optBoolean("steer_cl_active");
        int clTrim = (int) Math.round(lastTele.optDouble("steer_cl_trim", 0));
        boolean asOk = lastTele.optBoolean("as5600_ok");
        boolean asMl = lastTele.optBoolean("as5600_ml");
        boolean asMh = lastTele.optBoolean("as5600_mh");
        long asErr = lastTele.optLong("as5600_err", 0);
        boolean imuOk = lastTele.optBoolean("imu_ok");
        int proto = lastTele.optInt("imu_proto", 0);
        long imuRx = lastTele.optLong("imu_rx", 0);
        long imuErr = lastTele.optLong("imu_err", 0);
        double imuYaw = lastTele.optDouble("imu_yaw_deg", 0);
        boolean attOk = lastTele.optBoolean("px4_att_ok");

        btnAssist.setText(assistOn ? "直线辅助:开" : "直线辅助:关");
        btnAssist.setTextColor(getColor(assistOn
                ? R.color.accent : R.color.text_secondary));

        String state = !assistOn ? "关" : active ? "修正中" : src == 0 ? "无航向" : "待机";
        tvAssistCtl.setText(String.format("辅助:%s%s%s", state,
                active ? String.format(" %+dµs", atrim) : "",
                angOk ? String.format(" 角%.0f°", ang) : " 角--"));
        String head = src == 0 ? "--" : String.format("%.1f°", ah);
        String rate = src == 0 ? "--" : String.format("%.1f°/s", ar);
        tvAssistMon.setText(String.format("辅助: %s · 源%s · 修正%+dµs · 航向%s · %s%s",
                state, srcName, active ? atrim : 0, head, rate,
                !assistOn ? "（总开关关）" : ""));

        String asState = !asOk ? "无效" : asMl ? "磁弱" : asMh ? "磁强" : "OK";
        tvSteerCal.setText(String.format("标定:%s · 角度%s · 环%s%s · AS5600 %s raw=%d err%d",
                calMode ? "进行中" : calValid ? "有效" : "未标定",
                angOk ? String.format("%.1f°", ang) : "--",
                clOn ? "开" : "关",
                clActive ? String.format(" %+dµs", clTrim) : "",
                asState, raw, asErr));
        tvImuStatus.setText(String.format("IMU:%s 协议%d%s rx%d err%d%s · PX4姿态%s",
                imuOk ? "OK" : "--", proto, proto == 0 ? "(未识别)" : "",
                imuRx, imuErr, imuOk ? String.format(" yaw%.1f°", imuYaw) : "",
                attOk ? "OK" : "--"));
    }

    private void updateBleUi(boolean connected) {
        btnBle.setText(bleEnabled ? "电调蓝牙: 开" : "电调蓝牙: 关");
        if (!bleKnown) {
            tBleState.setText("蓝牙: 点击刷新状态");
        } else if (!bleEnabled) {
            tBleState.setText("蓝牙: 已关闭（点击刷新）");
        } else if (connected) {
            tBleState.setText(String.format("蓝牙: 已开启 · 已连接 %.1fV %d eRPM（点击刷新）",
                    lastTele != null ? lastTele.optDouble("esc_v") : 0,
                    lastTele != null ? lastTele.optInt("esc_erpm") : 0));
        } else {
            tBleState.setText("蓝牙: 已开启 · 搜索/连接中（点击刷新）");
        }
        tBleState.setTextColor(getColor(bleKnown && !bleEnabled
                ? R.color.warning : R.color.text_secondary));
    }

    private void rectRun() {
        if (lastTele == null) {
            log("尚无遥测位置");
            return;
        }
        if (!lastTele.optBoolean("gps_valid", false)) {
            log("GPS 无 3D 定位，矩形试跑已取消");
            return;
        }
        double lat = lastTele.optDouble("lat"), lon = lastTele.optDouble("lon");
        if (Math.abs(lat) < 1e-7 && Math.abs(lon) < 1e-7) {
            log("GPS 坐标无效，矩形试跑已取消");
            return;
        }
        double size;
        try {
            size = Double.parseDouble(((EditText) findViewById(R.id.rectSize)).getText().toString());
        } catch (NumberFormatException e) {
            size = 10;
        }
        double dlat = size / 111320.0;
        double dlon = size / (111320.0 * Math.cos(Math.toRadians(lat)));
        double[][] corners = {{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}, {-0.5, -0.5}};
        try {
            JSONArray pts = new JSONArray();
            for (double[] c : corners) {
                JSONObject p = new JSONObject();
                p.put("lat", lat + c[1] * dlat);
                p.put("lon", lon + c[0] * dlon);
                pts.put(p);
            }
            JSONObject d = new JSONObject();
            d.put("coordinate", "wgs84");
            d.put("points", pts);
            d.put("auto_start", true);
            send("route.upload", d);
            log("矩形试跑 " + size + "m @当前位置，上传 ACK 后自动开始");
        } catch (Exception e) {
            log("rect error: " + e.getMessage());
        }
    }

    private void presetDialog(int slot) {
        String key = "slot" + slot;
        boolean has = presets.contains(key);
        new AlertDialog.Builder(this)
                .setTitle("预设 " + slot + (has ? "" : "（空）"))
                .setItems(new String[]{"保存当前参数到此预设", "加载此预设到车上", "删除此预设"},
                        (d, w) -> {
                            if (w == 0) {
                                if (curParams == null) {
                                    log("先读取参数再保存预设");
                                    return;
                                }
                                presets.edit().putString(key, curParams.toString()).apply();
                                log("预设" + slot + " 已保存 " + curParams.length() + " 项");
                            } else if (w == 1) {
                                String s = presets.getString(key, null);
                                if (s == null) {
                                    log("预设" + slot + " 为空");
                                    return;
                                }
                                try {
                                    applyParams(new JSONObject(s));
                                } catch (Exception e) {
                                    log("预设损坏: " + e.getMessage());
                                }
                            } else {
                                presets.edit().remove(key).apply();
                                log("预设" + slot + " 已删除");
                            }
                        })
                .show();
    }

    private void applyParams(JSONObject p) {
        int n = 0;
        for (Iterator<String> it = p.keys(); it.hasNext(); ) {
            String k = it.next();
            Object v = p.opt(k);
            if (!(v instanceof Number)) continue;
            JSONObject d = new JSONObject();
            try {
                d.put("name", k);
                d.put("value", ((Number) v).doubleValue());
            } catch (Exception ignored) {
                continue;
            }
            send("param.set", d);
            n++;
        }
        send("param.get", null);
        log("应用参数 " + n + " 项");
    }

    private void exportParams() {
        if (curParams == null) {
            log("先读取参数再导出");
            return;
        }
        ClipboardManager cm = (ClipboardManager) getSystemService(CLIPBOARD_SERVICE);
        cm.setPrimaryClip(ClipData.newPlainText("rccar-params", curParams.toString()));
        log("参数已复制到剪贴板（" + curParams.length() + " 项），可粘贴到笔记保存");
    }

    private void importParams() {
        ClipboardManager cm = (ClipboardManager) getSystemService(CLIPBOARD_SERVICE);
        if (cm.getPrimaryClip() == null || cm.getPrimaryClip().getItemCount() == 0) {
            log("剪贴板为空");
            return;
        }
        CharSequence cs = cm.getPrimaryClip().getItemAt(0).getText();
        if (cs == null) {
            log("剪贴板无文本");
            return;
        }
        try {
            applyParams(new JSONObject(cs.toString()));
        } catch (Exception e) {
            log("导入失败，需参数JSON: " + e.getMessage());
        }
    }

    private File tripsDir() {
        File root = getExternalFilesDir(null);
        if (root == null) return null;
        File dir = new File(root, "trips");
        if (!dir.exists() && !dir.mkdirs()) return null;
        return dir;
    }

    private void startRecording() {
        File dir = tripsDir();
        if (dir == null) {
            log("存储不可用，无法记录");
            return;
        }
        tripName = "trip-" + new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US)
                .format(new Date()) + ".csv";
        tripPoints = 0;
        recording = true;
        btnRecord.setText("停止记录");
        btnRecord.setTextColor(getColor(R.color.accent));
        File f = new File(dir, tripName);
        io.execute(() -> {
            try {
                BufferedWriter w = new BufferedWriter(new FileWriter(f));
                w.write("t_ms,lat,lon,heading_deg,speed_mps,mode,esc_us,steer_us\n");
                tripWriter = w;
            } catch (Exception e) {
                ui.post(() -> {
                    recording = false;
                    btnRecord.setText("记录行程");
                    btnRecord.setTextColor(getColor(R.color.text_secondary));
                    log("行程文件创建失败: " + e.getMessage());
                });
            }
        });
        tTrip.setText("记录中… " + tripName);
        log("开始记录行程 → " + f.getAbsolutePath());
    }

    private void stopRecording() {
        if (!recording) return;
        recording = false;
        btnRecord.setText("记录行程");
        btnRecord.setTextColor(getColor(R.color.text_secondary));
        String name = tripName;
        int n = tripPoints;
        io.execute(() -> {
            BufferedWriter w = tripWriter;
            tripWriter = null;
            if (w != null) {
                try {
                    w.close();
                } catch (Exception ignored) {
                }
            }
        });
        tTrip.setText("已存 " + name + "（" + n + "点）");
        log("行程已保存 " + name + " " + n + " 点，地图页\"轨迹\"可回放");
    }

    private void recordPoint(JSONObject t) {
        double lat = t.optDouble("lat"), lon = t.optDouble("lon");
        if (lat == 0 && lon == 0) return;
        tripPoints++;
        String line = System.currentTimeMillis() + ","
                + String.format(Locale.US, "%.6f,%.6f,%.1f,%.2f,", lat, lon,
                        t.optDouble("heading_deg"), t.optDouble("speed"))
                + t.optString("mode") + "," + t.optInt("esc_us") + "," + t.optInt("steer_us") + "\n";
        int n = tripPoints;
        io.execute(() -> {
            BufferedWriter w = tripWriter;
            if (w == null) return;
            try {
                w.write(line);
                w.flush();
            } catch (Exception ignored) {
            }
        });
        if (n % 10 == 0) tTrip.setText("记录中 " + n + " 点…");
    }

    private void loadTrack() {
        io.execute(() -> {
            File dir = tripsDir();
            File best = null;
            if (dir != null) {
                File[] fs = dir.listFiles((d, name) -> name.endsWith(".csv"));
                if (fs != null) {
                    for (File f : fs) {
                        if (best == null || f.lastModified() > best.lastModified()) best = f;
                    }
                }
            }
            if (best == null) {
                ui.post(() -> log("暂无行程文件，先在监控页\"记录行程\""));
                return;
            }
            List<LatLng> pts = new ArrayList<>();
            try (BufferedReader r = new BufferedReader(new FileReader(best))) {
                String line;
                while ((line = r.readLine()) != null) {
                    String[] c = line.split(",");
                    if (c.length < 3 || "t_ms".equals(c[0])) continue;
                    try {
                        double[] g = Coords.wgsToGcj(Double.parseDouble(c[1]),
                                Double.parseDouble(c[2]));
                        pts.add(new LatLng(g[0], g[1]));
                    } catch (NumberFormatException ignored) {
                    }
                }
            } catch (Exception e) {
                ui.post(() -> log("读取行程失败: " + e.getMessage()));
                return;
            }
            String name = best.getName();
            ui.post(() -> {
                if (mapCtl.showTrack(pts)) {
                    btnTrip.setText("清除轨迹");
                    log("回放 " + name + " " + pts.size() + " 点");
                } else {
                    log("行程点数不足，无法回放");
                }
            });
        });
    }

    private void log(String s) {
        logView.append(s + "\n");
        String t = logView.getText().toString();
        if (t.length() > 4000) logView.setText(t.substring(t.length() - 4000));
    }

    private int dp(int v) {
        return (int) (v * getResources().getDisplayMetrics().density);
    }

    @Override
    protected void onResume() {
        super.onResume();
        if (mapCtl != null) mapCtl.onResume();
    }

    @Override
    protected void onPause() {
        super.onPause();
        if (mapCtl != null) mapCtl.onPause();
    }

    @Override
    protected void onSaveInstanceState(Bundle b) {
        super.onSaveInstanceState(b);
        if (mapCtl != null) mapCtl.onSaveInstanceState(b);
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        jActive = false;
        stopRecording();
        if (locMgr != null) locMgr.removeUpdates(locateLoc);
        if (mapCtl != null) mapCtl.onDestroy();
        if (ws != null) ws.close();
        io.shutdownNow();
    }
}