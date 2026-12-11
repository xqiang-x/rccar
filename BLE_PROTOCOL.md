# SNAIL ESC 蓝牙 (BLE) 协议解析

> 逆向自 `SNAIL_ESCv5.4.apk`（包名 `com.snail.regulation`，代码位于 `com.example.regulation`）。
> 关键源码：`Service/BleService.java`（GATT 层）、`AppActivity.java`（协议核心）、
> `Layout/FirstLayout.java`、`Layout/FirstSetLayout.java`、`Layout/FirstSetLayout2.java`（收发调度）、
> `defpackage/gb.java`（广播过滤）。
> 本文档中所有 CRC/校验和均已用代码中的真实帧逐字节验证。

---

## 1. 总览

该 App 支持 **两代协议**，通过 BLE 广播内容自动区分（`AppActivity.Y` 标志）：

| 协议 | 广播特征 | 帧风格 | 适用设备 |
|---|---|---|---|
| **新协议** | 广播含 ASCII `mjx_esc` | `0x45('E')` 开头 + 累加和校验 | SNAIL E45/E60/E80/E100/E120 系列（`E` 开头命名的设备） |
| **旧协议** | 广播含 ASCII `mjxFOC` | `0x02(STX)...0x03(ETX)` + CRC-16 | 12Y 系列 FOC 电调 |

`Y = true`（广播含 `mjxFOC`，见 `gb.g()`）→ 走旧协议；否则走新协议。

---

## 2. BLE GATT 层（`BleService.java`）

| 项目 | UUID / 值 |
|---|---|
| Service | `0000ae3a-0000-1000-8000-00805f9b34fb` |
| **写特征**（App→ESC，Write） | `0000ae3b-0000-1000-8000-00805f9b34fb` |
| **通知特征**（ESC→App，Notify） | `0000ae3c-0000-1000-8000-00805f9b34fb` |
| MTU | 连接成功后 `requestMtu(517)`，`onMtuChanged` 成功后才 `discoverServices()` |
| 通知使能 | 对 `ae3c` 的**所有描述符**写入 `ENABLE_NOTIFICATION_VALUE` |
| 传输层 | `connectGatt(..., TRANSPORT_LE)` |

> ae3a/ae3b/ae3c 是典型国产 BLE 透传串口模块的 UUID 方案（HM-10 衍生），
> 整个协议就是"透传串口字节流"，一次 notify 对应一个完整帧。

**扫描过滤**（`BleService$a.onLeScan` + `gb` 类）：
- 设备名以 `"E"` 开头（`g30.U4 = "E"`）；
- 广播原始数据中含厂商序列 `FF 6D 6A 78`（`0xFF 'm' 'j' 'x'`，子序列匹配）；
- 广播含 `6D 6A 78 46 4F 43`（`mjxFOC`）→ 旧协议设备；
- 广播含 `6D 6A 78 5F 65 73 63`（`mjx_esc`）→ 新协议设备；
- 扫描窗口 15 s（`e82.y = 15000`）。

**连接后握手**（`AppActivity.m2()` → 20 次 × 200 ms）：
- 旧协议：发 `02 01 00 00 00 03`（cmd1/sub0）
- 新协议：发 `45 05 04 01`（'E' cmd=1 设备信息请求）

**稳态遥测轮询**（`FirstLayout$w` 线程，周期 120 ms）：
- 旧协议：`02 01 04 40 84 03`（cmd1/sub4 读遥测）
- 新协议：`45 04 04 00`（'E' cmd=0 读遥测）

---

## 3. 新协议 —— `0x45 ('E')` 帧

### 3.1 帧结构与校验和（`AppActivity.t2()`）

```
偏移   0     1        2      3      4..N
     ┌────┬────────┬──────┬──────┬─────────┐
     │0x45│Checksum│ Len  │ Cmd  │ Payload │
     └────┴────────┴──────┴──────┴─────────┘
```

- `Len`：整帧总长度（含头 4 字节）
- `Checksum` = **帧内 [2..末尾] 所有字节的算术和 & 0xFF**，存放在偏移 1
- 无帧尾

验证：`{45 05 04 01}` → sum(04+01)=05 ✓；`{45 04 04 00}` → 4 ✓；
`{45 A9 04 A5}` → 04+A5=A9 ✓；`{45 FE 04 FA}` → 04+FA=FE ✓。

### 3.2 命令表

| Cmd | 方向 | 含义 | 帧示例（hex） |
|---|---|---|---|
| `0x00` | App→ESC | 请求遥测 | `45 04 04 00` |
| `0x00` | ESC→App | 遥测响应（§3.3） | — |
| `0x01` | App→ESC | 请求设备信息 | `45 05 04 01` |
| `0x01` | ESC→App | 设备信息响应（§3.4）；升级模式下 `[4]==0xFF` = bootloader 就绪 | — |
| `0x02` | App→ESC | 写运行参数（§3.5） | `45 sum len 02 <位域...>` |
| `0x02` | ESC→App | 写参数应答，`[4]==1` 成功 | — |
| `0x03` | App→ESC | 电机测试：payload `{n}`，n=0 停止 / n≥1 转动 | `45 sum 05 03 n` |
| `0x03` | ESC→App | 电机测试应答（触发 UI 弹窗） | — |
| `0xA5` | App→ESC | 保存设置（"savesucc"） | `45 A9 04 A5` |
| `0xCA` | App→ESC | 固件传输（.esc 原始文件，§3.6） | — |
| `0xCB` | App→ESC | 升级模式控制 / 固件分块（.hex→bin，§3.6） | `45 sum 05 CB 01`（进升级）`...CB 02`（退出） |
| `0xFA` | App→ESC | 电机转动检测设置 | `45 FE 04 FA` |
| `0xFA` | ESC→App | 应答，`[4]==0` 设置成功 | — |
| `0xFF` | App→ESC | 断开/复位（退出页面前发送） | `45 03 04 FF` |

### 3.3 遥测响应（cmd=0x00，`AppActivity.W0()`，长度 ≥15）

| 偏移 | 类型 | 含义 |
|---|---|---|
| [4] bit0-1 | u8 | 运行状态：0=停止 1=正转 2=反转 |
| [5] | u8 | 油门 0~250（% = 值/250×100） |
| [6..7] | **LE** u16 | 转速基数：eRPM = 值×10；机械 RPM = 值×20/极数 |
| [8..9] | **LE** u16 | 电压，单位 0.01 V |
| [10] | u8 | 温度1 = 值−30（℃） |
| [11] | u8 | 温度2 = 值−30（℃） |
| [12..13] | **LE** u16 | X0（UI 弹窗显示，疑似电流/容量） |
| [14] bit0/1/2 | u8 | 状态标志 Y0 / Z0 / a1（a1=电机转动检测触发） |

极数 `F0` 由用户在 UI 选择：`{"2","4","6","8","10","12","14"}`，默认 4。

### 3.4 设备信息响应（cmd=0x01，`AppActivity.V0()`，长度 20~27）

| 偏移 | 含义 |
|---|---|
| [4] | 主版本号 ASCII 字符（实际版本 = 值−0x30；0xFF=N/A） |
| [5] | 次版本号 ASCII 字符（同上） |
| [6..18] | 设备名 ASCII（0 结尾，如 `E120SDH`）；名字中第一个数字 = 电流规格(A) |
| [19] | devFwTypeBit（固件类型位） |
| [20] | bit0-1: v1(运行模式) · bit2: w1 · bit4: u1 · bit5-7: y1 |
| [21] | bit0-2: r1(拖刹档位) · bit3: D1 · bit4-5: z1 · bit6-7: x1 |
| [22] | bit0-2: t1 · bit3-5: B1 · bit6-7: A1 |
| [23] | bit0-2: s1+1 · bit3-5: C1（devFountBit） |
| [24] | （SDMF 机型扩展）bit0-2: k1 · bit3-5: l1 · bit6-7: m1 |
| [25] | （SDMF 机型扩展）bit0-2: n1 |
| [26] | （新拖刹机型）r1×5 直接值 |

对应 UI 设置项（strings.xml）：拖刹力度 Drag Brake、低压保护 Cutoff Voltage、
启动模式 Throttle Rate/Punch、BEC 电压、最大刹车/倒车力度、初始刹车力度、
油门中立点宽度、进角 Turbo Timing、锂电节数 Lipo Cells、运行模式、电机方向。

### 3.5 写参数帧（cmd=0x02，`AppActivity.X0()`，长度 11/13/14）

把 §3.4 解析出的位域原样回写：

```
[4]  = v1 | (w1<<2) | 0x08 | (u1<<4) | (y1<<5)
[5]  = (r1&7) | (x1==4 ? 0 : 8) | (z1<<4) | (x1<<6)
[6]  = t1 | (B1<<3) | (A1<<6)
[7]  = (s1+1) | (C1<<3)
[8]  = 0x02                       (固定)
[9..10] = 3100 (LE u16, 固定)     (疑似"应用/保存"魔数 0x0C1C)
[11] = k1 | (l1<<3) | (m1<<6)     (长度>12 时；x1() 设备 l1 写 0)
[12] = n1 & 7                     (长度>12 时)
[13] = r1×5                       (长度>13 时，新拖刹机型)
```

长度规则：普通设备 11；SDMF 设备（名字匹配 `^E\d+SDMF.*$` 且信息帧长>25）13；
新拖刹设备（信息帧长>26）14。

### 3.6 固件升级（新协议）

`.esc` 固件是**加密的二进制**（内容非明文 ARM 代码，由 ESC 端解密），整文件原样传输。

**流程 A —— `.esc` 文件（cmd 0xCA，64 字节/块，停等式）**

1. `A2(true)`：`45 sum 05 CB 01` 进入升级模式（每 500 ms 重发）；
2. 收到 `45 .. .. 01 FF ...`（cmd=1 且 [4]==0xFF，bootloader 就绪）；
3. 发送固件头（每 50 ms 重发直到有响应，`AppActivity.G0()`）：

```
45 sum len CA type FF sizeL sizeH verL verH devMaj devMin name[13]
   type   = 0xFE(.esc) / 0xFF(.bin)
   size   = 固件文件总字节数 (LE u16)
   verL/H = 文件名中的版本 ID（如 E100SL_08_8FC4.esc → "8FC4" → [8]=0xC4,[9]=0x8F）
   devMaj/devMin = 设备信息帧的 [4],[5]（版本 ASCII 回显）
   name[13]      = 设备信息帧的 [6..18]（设备名 13 字节）
```

4. 设备回 `cmd=0xCA` 且 len<8：`[4..5]` = **LE u16 期望的下一块地址**；
5. App 发数据块（`e1()`，每 50 ms 一块，地址完全由设备 ACK 驱动）：
   `45 sum len CA addrL addrH data[64]`
6. 设备回 `cmd=0xCA` 且 **len≥8** → 升级完成（提示 fwUpdateOk）。

**流程 B —— `.hex` 打包块（cmd 0xCB）**

1. Intel HEX 从基址 `0x08000000`（`AppActivity.y2`）过滤记录，按 64 B（`A2`）打包成块，0xFF 填充；
2. `z2(addr, chunk)`：`45 sum len CB addrL addrH data[64]`，每 70 ms 一块；
3. 设备回 `cmd=0xCB` len>5：`[4..5]` LE = 续传地址 → 下一块序号 = addr/块长 + 1；
4. 设备回 `45 .. 05 CB 01`（len==5 且 [4]==1）→ 完成；
5. `A2(false)`：`45 sum 05 CB 02` 退出升级/重启。

---

## 4. 旧协议 —— `0x02 STX` 帧（12Y/mjxFOC 设备）

### 4.1 帧结构与 CRC（`AppActivity.K1()` + 表 `U`）

```
偏移   0     1     2       3..N-4      N-3   N-2    N-1
     ┌─────┬─────┬───────┬───────────┬──────┬──────┬─────┐
     │0x02 │ Cmd │ Sub   │ Payload   │CRC_H │CRC_L │0x03 │
     │ STX │     │       │           │ (BE) │      │ ETX │
     └─────┴─────┴───────┴───────────┴──────┴──────┴─────┘
```

- **CRC = CRC-16/XMODEM**（poly `0x1021`，init `0x0000`，不反转，无最终异或），
  即代码中的查表算法 `crc = (crc<<8) ^ U[((crc>>8) ^ b) & 0xFF]`，`U` 就是标准 0x1021 MSB-first 表；
- **计算范围 = 帧内 [2 .. len−4]**（Sub + Payload，**不含** STX/Cmd/CRC/ETX）；
- 大端序写入 [len−3]、[len−2]。

已验证的实例（均与 APK 内硬编码帧一致）：

| 帧 | CRC 区域 | CRC |
|---|---|---|
| `02 01 00 00 00 03` | `00` | `0000` ✓ |
| `02 01 04 40 84 03` | `04` | `4084` ✓ |
| `02 01 0E E1 CE 03` | `0E` | `E1CE` ✓ |
| `02 01 11 02 10 03` | `11` | `0210` ✓ |
| `02 01 1F E3 DE 03` | `1F` | `E3DE` ✓ |

### 4.2 命令表（Cmd=[1]，Sub=[2]）

| Cmd/Sub | 帧（hex） | 含义 |
|---|---|---|
| 1 / 0 | `02 01 00 00 00 03` | 连接握手（20×200ms） |
| 1 / 4 | `02 01 04 40 84 03` | 读遥测（120ms 轮询）→ 响应 [2]==4（§4.3） |
| 1 / 14 (0x0E) | `02 01 0E E1 CE 03` | 读参数块 E6 → 响应为 `03 01 E6 0E ...` 大帧（§4.5） |
| 1 / 17 (0x11) | `02 01 11 02 10 03` | 读参数块 EE → 响应 `xx 01 EE 11 ...`（§4.6） |
| 1 / 31 (0x1F) | `02 01 1F E3 DE 03`（连发2次） | 读设备信息/版本 → 响应 [2]==0 且 [3]==6（§4.4） |
| 6 / 63 (0x3F) | `02 06 3F 01 00 02 BF 20 04 EF 03` | 启动油门校准；1 s 后发 0x16/0x3A 数据帧 |
| 6 / 63 (0x3F) | `02 06 3F 01 00 00 00 00 40 DE 03` | 校准相关（变体，未见于调用点） |
| 22 (0x16) / 58 (0x3A) | `02 16 3A 00 00 02 22 E0 00×9 15 5C C0 00 3D 09 00 74 0A 03`（27B） | 油门校准数据 → 响应 [2]==0x3A 且 len==8 |
| 5 / 2 | `02 05 02 00 07 FF F8 AC FB 03` | 进入固件写入模式（升级按钮触发） |
| 1 / 1 | `02 01 01 10 21 03` | 固件写入完成 → 校验/重启（弹 UpdateSuccDialog） |

### 4.3 遥测响应（[2]==4，`AppActivity.R0()`）

| 偏移 | 类型 | 含义 |
|---|---|---|
| [3..4] | **BE** u16 /10 | 温度1（0.1℃） |
| [5..6] | **BE** u16 /10 | 温度2（0.1℃） |
| [23..24] | **BE** i16 /10 | 带符号量：>0 正转 / <0 反转 / =0 停止 |
| [25..28] | **BE** u32 | eRPM；机械 RPM = 值×2/极数 |
| [29..30] | **BE** u16 /10 | 电压（0.1 V） |

### 4.4 设备信息响应（[2]==0 && [3]==6，`AppActivity$g()`）

- **len ≥ 38**（如 12Y 系列）：`[5..]` 为 ASCII 名称串，直到 `0x2F('/')`，
  例如 `"12Y_2_1 100A/"`；从 `_数字_数字` 解析版本号；从 ` (\d+)A` 解析电流规格（默认 80A）；
  `[斜杠位置+17]` = 标志字节 h2；
- **len < 38**（E80SDMF 老固件）：`[21]` = 版本号（2/3），`[23]==1` → H 变体；
  映射为 `E80SDMF_2_3` / `E80SDMF_H_2.3` / `E80SDMF_3_7`。

### 4.5 参数块 E6（电压/刹车类参数，`AppActivity.T0()` 解析 / `l1()` 回写）

独立大帧（**不是** STX 帧），总长约 500 B：

```
[0]=0x03 [1]=0x01 [2]=0xE6 [3]=0x0E(读响应)/0x0D(写入)
[4..len-4] 参数区
[len-3..len-2] CRC-16/XMODEM，BE，计算范围 [3..len-4]   ← 注意：从 [3] 开始
[len-1]=0x03
```

| 偏移 | 类型 | 含义（→ 档位） |
|---|---|---|
| @58 | float **BE** | 低压保护阈值：3.0/3.2/3.4 V（→ 档位 0/1/2） |
| @62 | float **BE** | 关联值：2.8/3.1/3.2 |
| @350 | u16 **BE** /10000 | 0/0.5/0.8/1.0（→ 档位 0..3；写入时换算回 0/5000/8000/10000） |
| @428 | u8 | 参数 I1（UI 档位回写） |
| @447 | u8 | 参数 H1（UI 档位回写） |
| @469 | u8 | 0→档0, 2→档1, 3→档2, 4→档3, 6→档4（写入反向映射 0/2/3） |
| @491 | u8 | 写入时置 3 |

恢复出厂：App 内置了一份完整的默认 E6 块硬编码 hex（`AppActivity.o1()`，
以 `03 01 E6 0E 41 BC AD A8 ...` 开头，尾部 `E3 CC 03`）。

### 4.6 参数块 EE（油门/启动类参数，`AppActivity.U0()` 解析 / `n1()` 回写）

总长 500 B，帧头 `[?][01][EE][11(读)/10(写)]`，CRC 规则同 E6（范围 [3..len−4]，写入 [len−3..len−2]，[499]=0x03）：

| 偏移 | 类型 | 含义（取值 → 档位） |
|---|---|---|
| @38 | u8 | 电机方向：6=CW(档0), 7=CCW(档1) |
| @43 | float BE | 启动功率：0.06~0.16（步进 0.01 → 档 0..10） |
| @47 | float BE | 油门校准 **最小值**，默认 1.0 ms |
| @51 | float BE | 油门校准 **最大值**，默认 2.0 ms |
| @55 | float BE | 油门校准 **中位值**，默认 1.5 ms |
| @61 | float BE | 1.25~5.0（存储值/5 = 0.25~1.0 → 档 0..6） |
| @65 | float BE | 同上（第二组） |
| @70 | float BE | 0.7~0.2（步进 0.05 → 档 0..10，进角/加速类） |
| @74 | float BE | 1.0~0.5（步进 0.1 → 档 0..5，拖刹类） |
| @84 | u16 BE | 默认 7 |
| @86 | float BE | 0~1.0（步进 0.05 → 档 0..20） |
| @90 | float BE | 0.1~1.0（步进 0.05 → 档 0..18） |
| @499 | u8 | 0x03（写入前置位） |

校准复位默认值即 `1.0/2.0/1.5 ms`（IEEE754 BE：`3F 80 00 00` / `40 00 00 00` / `3F C0 00 00`）。

### 4.7 固件写入（旧协议，`AppActivity.k1()`）

Intel HEX（`.hex` 明文，STM32）→ 过滤出 **基址 0x08080000**（`k2`；SDMF2 系列为
0x0800E000=`z2`）之后的数据记录 → 打包成 **384 B** 块（`p01.b`），0xFF 填充 → 逐块发送（150 ms/块）：

```
总长 395 B：
[0]=0x03 [1]=0x01 [2]=0x85 [3]=0x03
[4..7]   = 目标地址（BE u32，取低 32 位）
[8..391] = 384 字节数据
[392..393] = CRC-16/XMODEM BE，计算范围 [3..391]   ← 从 [3] 开始
[394]=0x03
```

流程：`02 05 02 00 07 FF F8 AC FB 03`（进写入模式）→ 384B 块循环 →
`02 01 01 10 21 03`（完成/重启）。

---

## 5. 固件文件格式（assets/）

| 文件 | 格式 | 说明 |
|---|---|---|
| `E100SL_08_8FC4.esc` 等 4 个 | **加密二进制** | 文件名 = 型号_版本_密钥ID；`_08_` → 版本 0.8；`8FC4` 随头包发给 bootloader；内容疑似简单加密的 STM32 代码，由 ESC 端解密 |
| `E45SDMF*.hex` `E60SDMF*.hex` `E80SDMF2*.hex`（157 KB） | Intel HEX | 基址 `0x08000000`，App 区从 `0x0800E000` 开始 |
| `E80SDMF_4_6.hex` `E80SDMF_4_9.hex`（2.5 MB） | Intel HEX | 大容量 STM32，App 区 `0x08080000`（`:020000040808EA` 扩展地址记录） |

---

## 6. 数据编码约定汇总

- 新协议 16 位整数一律 **小端**（`v2()` 写入 / ACK 解析）；
- 旧协议 STX 帧内 16/32 位整数一律 **大端**；
- 浮点均为 **大端 IEEE754**（`A1()` 读 / `S0()` 写）；
- 'E' 帧校验 = 算术和（mod 256）；STX 帧与参数块 = CRC-16/XMODEM 大端；
- 温度：新协议偏移 −30 ℃；旧协议 0.1 ℃ 分辨率；
- 转速：设备上报 eRPM，机械 RPM = eRPM × 2 / 电机极数（用户可选 2~14，默认 4）。

---

## 7. Python 参考实现

```python
# ---------- 新协议 'E' 帧 ----------
def e_frame(cmd: int, payload: bytes = b"") -> bytes:
    body = bytes([(payload.__len__() + 4) & 0xFF, cmd]) + payload
    chk = sum(body) & 0xFF          # 覆盖 len、cmd、payload
    return b"E" + bytes([chk]) + body

def e_parse(frame: bytes):
    assert frame[0] == 0x45
    assert frame[1] == (sum(frame[2:]) & 0xFF), "checksum error"
    return frame[3], frame[4:]      # cmd, payload

# ---------- 旧协议 CRC-16/XMODEM ----------
def crc16_xmodem(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def stx_frame(cmd: int, sub_and_payload: bytes) -> bytes:
    crc = crc16_xmodem(sub_and_payload)          # 范围 = [2..len-4]
    return bytes([0x02, cmd]) + sub_and_payload + bytes([crc >> 8, crc & 0xFF, 0x03])

# 例：
assert stx_frame(1, b"\x04") == bytes([2,1,4,0x40,0x84,3])   # 读遥测
assert stx_frame(1, b"\x0e") == bytes([2,1,14,0xe1,0xce,3])  # 读参数块E6
assert stx_frame(1, b"\x1f") == bytes([2,1,31,0xe3,0xde,3])  # 读版本

# ---------- 旧协议固件块 (0x85) ----------
def fw_block(addr: int, data384: bytes) -> bytes:
    assert len(data384) == 384
    f = bytearray([0x03, 0x01, 0x85, 0x03])
    f += addr.to_bytes(4, "big") + data384
    crc = crc16_xmodem(bytes(f[3:]))             # 范围 = [3..391]
    f += bytes([crc >> 8, crc & 0xFF, 0x03])
    return bytes(f)                              # 共 395 字节

# ---------- 大端 float ----------
import struct
be_float = lambda b: struct.unpack(">f", bytes(b))[0]
```

---

## 8. 源码位置索引

| 功能 | 位置 |
|---|---|
| GATT/UUID/MTU/扫描过滤 | `Service/BleService.java`、`defpackage/gb.java` |
| 'E' 帧校验和 | `AppActivity.t2()` |
| CRC-16 表与算法 | `AppActivity.U`（表）、`AppActivity.K1()`、`i2()`（写入） |
| 遥测解析（新/旧） | `AppActivity.W0()` / `R0()` |
| 设备信息解析（新/旧） | `AppActivity.V0()` / `AppActivity$g()`（响应分发 `g(byte[])`） |
| 参数块解析/回写 | `AppActivity.T0()`+`l1()`（E6）、`U0()`+`n1()`（EE） |
| 参数写入帧（新） | `AppActivity.X0()` |
| 固件升级（新） | `AppActivity.A2/G0/e1/z2/V1/q2`、`FirstSetLayout` 内部类 u/w/x/y/z/i0 |
| 固件升级（旧） | `AppActivity.k1/o1/o2/p2`、`AppActivity$k`、`FirstSetLayout2` 内部类 a0/r |
| Intel HEX 解析 | `AppActivity$o2/p2`、`AppActivity$k.e()` |
| 轮询/握手 | `AppActivity.L1/m2/P0/Q0`、`FirstLayout$w`（120ms） |
