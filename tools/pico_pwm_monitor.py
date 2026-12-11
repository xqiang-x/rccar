# Raspberry Pi Pico (MicroPython) PWM 输入监视器。
# 用途：把 PX4 的油门/转向 PWM 输出接到 Pico，测脉宽验证控制链路。
# 同时监听 GPIO20/21（GPIO 编号）与 GPIO15/16（对应 Pico 物理引脚 20/21），
# 以兼容两种"20、21 口"的叫法；哪几路有信号看 count 列即可。
# 每 100ms 输出一行 CSV：
#   t_ms, <last,min,max,count> × 4 路（顺序 20,21,15,16）
# last=最近一次有效脉宽(us)，min/max=本窗口内极值，count=本窗口脉冲数（50Hz→约5）
from machine import Pin
import time

GPIO_PINS = (20, 21, 15, 16)
MIN_US, MAX_US = 500, 2500


class Channel:
    __slots__ = ("pin", "rise", "last", "mn", "mx", "n")

    def __init__(self, gpio):
        self.rise = 0
        self.last = 0
        self.mn = 0
        self.mx = 0
        self.n = 0
        self.pin = Pin(gpio, Pin.IN)
        self.pin.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=self._isr)

    def _isr(self, p):
        t = time.ticks_us()
        if p.value():
            self.rise = t
            return
        if self.rise == 0:
            return
        w = time.ticks_diff(t, self.rise)
        if MIN_US <= w <= MAX_US:
            self.last = w
            if self.n == 0:
                self.mn = w
                self.mx = w
            else:
                if w < self.mn:
                    self.mn = w
                if w > self.mx:
                    self.mx = w
            self.n += 1


chans = [Channel(g) for g in GPIO_PINS]
print("PICO_PWM_READY pins=20,21,15,16")

while True:
    time.sleep_ms(100)
    cols = [time.ticks_ms()]
    for c in chans:
        cols.append(c.last)
        cols.append(c.mn if c.n else 0)
        cols.append(c.mx if c.n else 0)
        cols.append(c.n)
        c.mn = 0
        c.mx = 0
        c.n = 0
    print(",".join(str(v) for v in cols))