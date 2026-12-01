# Roam Edge plusV2 测试软件改动说明

对应硬件：`hardware` 仓库 `Roam_Edge_plusV2` 分支（roam_edge_xl）。
基线：`orange_edge_RoamTem` 分支（orange_compact）+ 本仓库原测试软件。
状态：仅修改工作区，**未提交**。DUT 与治具固件已用 ESP-IDF v5.0.3 编译通过，GUI 已离线跑通模拟数据。

## 1. 硬件差异（PCB 网表逐 pin 比对得出）

| 信号 | 旧 GPIO | plusV2 GPIO | 说明 |
|---|---|---|---|
| Modem_EN (U3 4V0 buck EN) | IO16 | IO9 | |
| 3V3_LDO_EN | IO17 | IO10 | |
| PWRKEY | IO18 | IO16 | |
| MODEM_TX_3V3 / MODEM_RX_3V3 | IO11 / IO12 | IO18 / IO17 | ESP TX=IO17, RX=IO18 |
| IM_OUT_3V3 | IO36 | **IO0** | 与 BOOT/SW2/TP6 共用，低电平点亮光耦 |
| T6_SIG | – | IO36 | 高边开关，T6_OUT≈V_EXT(12V) |
| W25Q128 CS/MOSI/CLK/MISO | – | IO1/IO11/IO12/IO13 | 新增外置 Flash |
| LID_OPEN_DET (S1) | – | IO3 | 新增 |
| MCU_TAMPER_CONN | – | IO8 | J8.9，100k 上拉 |
| EBL | IO1 | 删除 | TP7 也删除 |
| RS485 RX/TX | IO9/IO10 | **MCU 侧断开** | U2/IC4 仍贴装但无 MCU 连接 |

TP 落针位置与网络：除 TP7(EBL) 删除、TP6 网络更名为 IM_OUT_3V3（仍是 IO0）外全部相同，针床可沿用。

线束改接 **J8 (18pin)**：
| 治具 J7 | 信号 | DUT J8 |
|---|---|---|
| 17 | 12V | 1 V_EXT |
| 16/7 | GND | 18 GND |
| 12 / 13 | C_H / C_L | 2 / 3 |
| 8 | IGN | 7 |
| 9 | IM | 6 IM_OUT |
| – | T6_OUT | 5（**不要接到治具 IO**，见第 4 节） |
| – | TAMPER | 9（未接，仅显示电平） |

## 2. DUT 固件（pe_board/main）
- `hardware_config.h`：按上表重新映射；`ADC1_CHANNEL` 改为 IO2，IO1 不再配置为 ADC；去掉 RS_EN(IO7=RTS)、LED_PIN_EN_GPS(IO5=DCD) 的错误驱动；新增 `ENABLE_RS485=0`。
- `gpio_module.c`：IO0 作为 IM 输出（启动后，初始高=光耦灭，每 100ms 翻转）；T6_SIG 强制低；LID/TAMPER 输入上拉；新增 `lid_get_level()` / `tamper_get_level()`。
- 新增 `ext_flash.c/.h`：W25Q128 读 JEDEC（期望 EF xx 18）+ 末扇区 0xFFF000 擦/写/读校验，测试后擦回 FF。
- `eg915_selftest.c`：删除 RS485、EBL 测试；新增 Flash、LID/TAMPER（仅信息）、T6（未测）；IBL 自行初始化 ADC。
- 判定：EG915 / Motion / CAN / GNSS / EXT Flash / IBL(2.2–2.5V) / IGN 全部 PASS。
- `SELFTEST SUMMARY` JSON：
```json
{ "eg915_ok": true, "eg915_imei": "...", "eg915_iccid": "...", "hw": "plusV2",
  "motion": {"ok": true, "mag": 0.998},
  "can": {"inited": true, "started": true, "state": 1, "pass": true},
  "gnss": {"uart_ok": true, "bytes": 64},
  "flash": {"pass": true, "jedec": "EF4018", "id_ok": true, "rw_ok": true},
  "ibl": {"pass": true, "mv": 2364},
  "ign": {"tested": true, "pass": true},
  "lid": {"level": 0}, "tamper": {"level": 1}, "t6": {"tested": false} }
```

## 3. 治具固件（tools/test_jig_firmware）
- 版本 `V20261106-plusV2`。
- DUT_EN(IO4) / DUT_IO0(IO5) 改为**开漏**：写 1 = 释放。避免 RUN 之后治具推挽高电平与 DUT 的 IO0(IM) 输出对冲。
- `!GUI_REQUEST_DATA` 时先释放 IO0，再发 CAN、做 IM 检测、读 K10。
- RS485 发送关闭（`JIG_ENABLE_RS485=0`）。新增 `!RELEASE` 命令。
- CAN 仍为 250 kbit/s（DUT 与治具一致，改 500k 需两边同时改）。

## 4. GUI（tools/factory_gui/factory_gui.py）
- 删除 RS485、EBL；新增 EXT Flash（含 JEDEC）、LID / TAMPER（info）、T6_OUT（NOT TESTED）。
- OVERALL = DUT 自测 PASS 且 7 路电压 OK 且 **IM Opto PASS**（旧版 IM 不参与判定）。
- CSV 写到 `test_results_plusV2.csv`（列定义变化，不与旧表混写）。

## 5. 硬件遗留事项
1. **T6_OUT 严禁接到治具 J7.9 或任何 ESP32 IO**：治具 IM 线是直连 IO12 + 3V3 稳压管，没有串阻；T6 打开会给到 12V。要测 T6 需治具加分压（例：10k/2.7k 到 DevKit 空闲 IO），之后再打开 DUT 的 T6 翻转。
2. RS485 在 plusV2 上 MCU 侧未连接 —— 若产品还需 RS485，属于硬件问题。
3. 治具 J2-3 (EBL) 的探针在 plusV2 上已无对应 TP（原 TP7 位置），K10 也未使用这一路，建议拆除该探针，避免压到阻焊或附近走线。
4. TAMPER 若要做功能测试，需治具加一路开漏输出到 J8.9。
5. 治具上的 RS485 收发器 (IC1) 在 plusV2 测试中不再使用。
