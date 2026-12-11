#pragma once
#include <cstdint>

namespace rc {
namespace s3hal {

// SNAIL 电调 BLE 遥测（老/新协议自动识别）。独立后台任务扫描/连接/握手/120ms 轮询，
// latest() 返回最近快照，不阻塞控制环；调用方用 valid 判断数据是否新鲜。
struct EscTelemetry {
  bool connected = false;
  bool valid = false;  // 已连接且 2s 内收到过有效遥测帧
  uint8_t proto = 0;   // 0=旧协议(mjxFOC) 1=新协议(mjx_esc)
  float volts = 0.0f;
  int32_t erpm = 0;  // 旧协议为有符号 32 位：倒车为负
  float duty = 0.0f;  // 旧协议方向值/10；新协议无此字段
  float temp1 = 0.0f;
  float temp2 = 0.0f;
  uint32_t frames = 0;  // 本次连接收到的有效遥测帧数
  uint32_t fail = 0;    // 本次连接写失败 + CRC/校验失败次数
  uint32_t last_ms = 0;
};

class EscBle {
 public:
  void begin(bool enabled = true);  // 初始化 NimBLE 并创建后台任务，仅 setup 调一次
  EscTelemetry latest() const;
  // 关闭=断开电调并停止扫描（BLE 栈保持初始化），释放电调供手机 App 连接；
  // 实际断开由后台任务在 ≤200ms 内执行，可随时再开启。
  void setEnabled(bool on);
  bool enabled() const;
};

}  // namespace s3hal
}  // namespace rc