# ESP32-CAM 摄像头跑通记录

> 状态：**已跑通（WiFi MJPEG 推流）**。本文档记录硬件、固件、烧录、查看方式与踩坑，供后续开发。
> 最后更新：2026-12-03

## 1. 硬件与连接

- 模块：**Ai-Thinker ESP32-CAM-MB**（ESP32 经典款 + OV2640 摄像头 + 4MB PSRAM + 4MB flash，CH340 底板）。
  - 注意是 **ESP32（xtensa 双核）**，不是项目主控用的 ESP32-S3。
  - 启动日志确认：ESP-IDF v4.1-dirty bootloader、chip rev 1、SPI flash 4MB DIO 40MHz、PSRAM OK。
- 物理连接：ESP32-CAM 插在 **香橙派 Zero 2（`ssh zero2`）的 USB** 上，经 **CH340 → `/dev/ttyUSB0`**。
  - CH340 提供串口（烧录 + 调试），**不提供 USB 视频**。
  - CH340 自动复位可用：DTR→GPIO0、RTS→EN，esptool 能直接烧录。
- Zero 2：Debian 12，aarch64，1GB RAM，IP `192.168.50.218`（连 5G `wudihome_5G`）。
  - 无免密 sudo、无 pip；有 python3 + pyserial + tmux + screen + ffmpeg。

## 2. 网络

- **ESP32 只支持 2.4GHz**。Zero 2 连的是 5G（`wudihome_5G`），ESP32 连不了 5G。
- 家用路由同时有 2.4GHz：**SSID `wudihome`，密码 `wudiaiwq`**（已写死在固件里）。
- ESP32-CAM 以 STA 加入 `wudihome`，DHCP 拿到 **`192.168.50.145`**（可能随重启变化）。
- 2.4G 与 5G 同属一个局域网（`192.168.50.x`），所以 Zero 2（5G）和手机/电脑都能访问 ESP32-CAM。
- 普通用户无权 `nmcli device wifi rescan`（polkit 拒绝），也读不到 WiFi 密码（需 sudo）——排查时注意。

## 3. 固件（当前 = WiFi MJPEG）

源码：`tmp/esp32cam/`（独立 PlatformIO 工程，`board = esp32cam`，`lib_deps = espressif/esp32-camera@^2.0.4`）。

- `src/main.cpp`：**WiFi MJPEG 推流**（当前烧录的版本）
  - 连 `wudihome`，`WiFi.setSleep(false)` 关省电降延迟。
  - OV2640：`FRAMESIZE_VGA`（640×480）、`PIXFORMAT_JPEG`、`jpeg_quality=10`、`fb_count=2`、PSRAM、`GRAB_LATEST`。
  - `esp_http_server` 起 HTTP **:80**：
    - `GET /` → MJPEG 实时流（`multipart/x-mixed-replace`）。
    - `GET /capture` → 单帧 JPEG。
  - 串口 **115200** 打印调试：`CAM-READY` / `CAM-IP:<ip>` / `HTTP-READY` / `WIFI-FAIL`。
- `serial_main.cpp.bak`：**串口 JPEG 推流**（备用方案，不在 src/ 内，不参与编译）
  - 不依赖 WiFi：OV2640 拍 JPEG 经 CH340 串口发给 Zero 2，帧格式 `AA 55 AA 55 + uint32 LE 长度 + JPEG`。
  - 波特率 **460800**（921600 会丢字节，见坑①）。配套接收器 `tmp/cam_rx.py`。

### 查看画面（浏览器，同局域网）
- 实时视频：`http://192.168.50.145/`
- 单帧快照：`http://192.168.50.145/capture`
- IP 变了就从串口日志（115200）看 `CAM-IP:` 行，或路由器里查。

## 4. 烧录方法

esptool 在 Zero 2 上：`~/esptool/esptool`（**v5.7.0 aarch64 自包含二进制**）。
固件 bin 在 Zero 2：`~/esptool/cam/{bootloader,partitions,firmware}.bin`。

```bash
# 主机编译
cd /media/ubuntu/linux/rccar/tmp/esp32cam && pio run -e esp32cam
# 传 app bin 到 zero2（只需重刷 app 时）
scp .pio/build/esp32cam/firmware.bin zero2:esptool/cam/firmware.bin
# zero2 上烧录（ESP32 经典款 bootloader 在 0x1000，不是 0x0）
ssh zero2
cd ~/esptool
./esptool --chip esp32 --port /dev/ttyUSB0 --baud 460800 \
  write_flash 0x1000 cam/bootloader.bin 0x8000 cam/partitions.bin 0x10000 cam/firmware.bin
# 只更新 app：
./esptool --chip esp32 --port /dev/ttyUSB0 --baud 460800 write_flash 0x10000 cam/firmware.bin
```

- 烧录前若串口被占用（如 cam_rx.py 在跑），先停掉接收器。
- 烧录后 esptool 会 RTS 硬复位；抓启动日志需手动复位脉冲（见坑③）。

## 5. 关键坑（务必记住）

1. **CH340 高波特率丢字节**：921600 下约 30% 丢字节，JPEG 帧帧损坏（FFD9 跑到帧中段）。**降到 460800 后 0 损坏**。串口方案用 460800。
2. **GitHub Release 直连下载在国内网络反复截断**（~1MB 处断）：esptool aarch64 包 72MB 直连下不全。
   **解决：用 xg 服务器中转**（`ssh xg` = 47.242.197.52，海外节点带宽好）：
   xg 下载完整 → `scp -3 xg:<file> zero2:<dest>` 经主机中转到 zero2。
   pypi（files.pythonhosted.org）直连正常，纯 Python 包可直下。
3. **CH340 复位态**：esptool 烧录后 / pyserial 默认打开端口会把 ESP32 停在复位态，收不到数据。
   需复位脉冲释放：`setDTR(False); setRTS(True); sleep(0.12); setRTS(False); setDTR(False)`。
4. **后台进程串口读停摆**：接收器用 `setsid` 或 `tmux` 脱离会话后，串口读约 807 字节就停（新建无控制终端会话所致）。
   **`nohup python3 … & disown`（留在原会话）才持久正常**。前台 SSH 通道开着也正常。
   （WiFi 方案无此问题——推流在 ESP32 上，zero2 无需任何进程。）
5. **暗光 = 低帧率 + 黑画面**：环境几乎无光时 OV2640 自动曝光拉长曝光时间，帧率掉到 ~2fps 甚至更低、画面黑。
   强行拉高增益（`set_gainceiling 8X`/`set_aec2`）画面会亮但曝光更长、帧率掉到 1fps。
   **保留默认自动曝光最均衡；要亮且流畅必须给环境补光**。这是物理限制，非固件 bug。
6. **esp32-camera 库版本**：pio registry 最新是 **2.0.4**（不是 2.0.15）；用 `pin_sccb_sda/scl` 字段名。
7. **主机 esptool 是 x86-64 二进制**（`~/.platformio/packages/tool-esptool/esptool`，v5.4.0），不能拷到 aarch64 的 zero2 用；zero2 需单独的 aarch64 版。

## 6. 文件位置

| 路径 | 说明 |
|---|---|
| `tmp/esp32cam/platformio.ini` | 固件工程配置（board esp32cam） |
| `tmp/esp32cam/src/main.cpp` | WiFi MJPEG 固件（当前） |
| `tmp/esp32cam/serial_main.cpp.bak` | 串口 JPEG 固件（备用） |
| `tmp/cam_rx.py` | 串口方案接收器（MJPEG HTTP :8080），已传 `zero2:~/cam_rx.py` |
| `zero2:~/esptool/esptool` | aarch64 esptool v5.7.0 |
| `zero2:~/esptool/cam/*.bin` | 固件烧录镜像 |

## 7. 后续开发方向

- **补光**：装车后给摄像头前方补光（LED），解决暗光低帧率/黑画面。
- **分辨率/帧率可调**：把 `frame_size`/`jpeg_quality` 做成串口或 HTTP 命令可调（参考 CameraWebServer 的 sensor 控制）。
- **静态 IP / DHCP 保留**：免得 ESP32-CAM 地址变（路由器侧绑定 MAC，或固件设静态 IP）。
- **接入主线**：当前摄像头独立推流，与 PX4+S3 主控架构无耦合。后续若要做避障/感知，
  可在 Zero 2 上拉 `http://192.168.50.145/capture` 取帧做处理（用户已明确暂不做激光雷达/感知，"RC 车简单点"）。
- **串口备用方案**：无 WiFi 环境可用 `serial_main.cpp.bak` + `cam_rx.py`（460800，nohup+disown 启动）。