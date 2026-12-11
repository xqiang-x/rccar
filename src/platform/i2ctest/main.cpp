// 极简 I2C 专用测试固件：只测 ICM20948 总线，无 WiFi/PWM/看门狗/控制循环
// 烧录：pio run -e esp32s3_i2ctest -t upload
// 看输出：串口 ttyACM0 @115200
#include <Arduino.h>

#include "driver/i2c_master.h"

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t dev68;

static bool wr(uint8_t reg, uint8_t val) {
  uint8_t b[2] = {reg, val};
  return i2c_master_transmit(dev68, b, 2, 50) == ESP_OK;
}
static bool rd(uint8_t reg, uint8_t* buf, size_t n) {
  return i2c_master_transmit_receive(dev68, &reg, 1, buf, n, 50) == ESP_OK;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== ICM20948 I2C TEST ===");

  // 总线解锁：若 SDA 被从机拉低锁死，手动打 9 个 SCL 时钟 + STOP 释放
  pinMode(8, OUTPUT_OPEN_DRAIN);
  pinMode(9, OUTPUT_OPEN_DRAIN);
  digitalWrite(8, HIGH);
  digitalWrite(9, HIGH);
  delayMicroseconds(10);
  for (int i = 0; i < 9; i++) {
    digitalWrite(9, LOW);
    delayMicroseconds(5);
    digitalWrite(9, HIGH);
    delayMicroseconds(5);
  }
  // STOP: SDA 低→高 while SCL 高
  digitalWrite(8, LOW);
  delayMicroseconds(5);
  digitalWrite(9, HIGH);
  delayMicroseconds(5);
  digitalWrite(8, HIGH);
  delayMicroseconds(5);
  // 开内部上拉再读空闲电平：若仍为0=线被拉低/短路；若为1=上拉有效(但可能太弱)
  pinMode(8, INPUT_PULLUP);
  pinMode(9, INPUT_PULLUP);
  delayMicroseconds(50);
  Serial.printf("idle(pullup) SDA=%d SCL=%d (应都为1)\n", digitalRead(8), digitalRead(9));
  Serial.flush();

  i2c_master_bus_config_t bc = {};
  bc.i2c_port = I2C_NUM_0;
  bc.sda_io_num = GPIO_NUM_8;
  bc.scl_io_num = GPIO_NUM_9;
  bc.clk_source = I2C_CLK_SRC_DEFAULT;
  bc.glitch_ignore_cnt = 7;
  bc.flags.enable_internal_pullup = 1;
  Serial.printf("new_bus=%d\n", i2c_new_master_bus(&bc, &bus));

  i2c_device_config_t dc = {};
  dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  dc.device_address = 0x68;
  dc.scl_speed_hz = 100000;
  dc.scl_wait_us = 1000000;
  Serial.printf("add_dev=%d\n", i2c_master_bus_add_device(bus, &dc, &dev68));

  Serial.print("scan:");
  for (uint8_t a = 1; a < 127; a++)
    if (i2c_master_probe(bus, a, 20) == ESP_OK) Serial.printf(" %02X", a);
  Serial.println();
  Serial.flush();
}

void loop() {
  // 1) 100 次 WHO_AM_I 读，间隔 20ms
  int ok = 0, ea = 0;
  for (int i = 0; i < 100; i++) {
    uint8_t w = 0;
    if (rd(0x00, &w, 1)) {
      ok++;
      if (w == 0xEA) ea++;
    }
    delay(20);
  }
  Serial.printf("[read] ok=%d/100 EA=%d/100\n", ok, ea);
  Serial.flush();

  // 2) 唤醒测试：写 PWR_MGMT_1=0x01，回读 + 读加速度 az
  int wok = 0, awake = 0;
  for (int i = 0; i < 20; i++) {
    bool w = wr(0x06, 0x01);
    if (w) wok++;
    delay(10);
    uint8_t p1 = 0xFF;
    rd(0x06, &p1, 1);
    uint8_t b[6] = {0};
    rd(0x2D, b, 6);
    int16_t az = (b[4] << 8) | b[5];
    bool up = !(p1 & 0x40) && az != 0;
    if (up) awake++;
    Serial.printf("  wake%d wr=%d PWR1=%02X az=%d%s\n", i, w, p1, az, up ? " UP" : "");
    Serial.flush();
    if (up) break;
  }
  Serial.printf("[wake] wr_ok=%d/20 awake=%d\n", wok, awake);
  Serial.flush();
  delay(2000);
}