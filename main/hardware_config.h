#ifndef HARDWARE_CONFIG_H
#define HARDWARE_CONFIG_H

// =====================================================================
// 硬件引脚定义 —— Roam Edge plusV2 (roam_edge_xl, branch Roam_Edge_plusV2)
// 对照 orange_edge_RoamTem 版本的引脚变化：
//   Modem_EN    IO16 -> IO9      3V3_LDO_EN IO17 -> IO10     PWRKEY IO18 -> IO16
//   MODEM_TX_3V3 IO11 -> IO18    MODEM_RX_3V3 IO12 -> IO17
//   IM_OUT_3V3  IO36 -> IO0 (与 BOOT 脚 / SW2 / TP6 共用，仅在启动后驱动)
//   T6_SIG      新增 IO36 (Q7/Q9 高边开关 -> T6_OUT = V_EXT)
//   W25Q128     新增 CS IO1 / MOSI IO11 / CLK IO12 / MISO IO13
//   LID_OPEN_DET 新增 IO3 (S1 -> GND)；MCU_TAMPER_CONN 新增 IO8 (J8.9, 100k 上拉)
//   EBL (IO1) 已删除；RS485 (IO9/IO10) MCU 侧已断开
// =====================================================================
#ifndef LED_PIN_EN_GNSS
#define LED_PIN_EN_GNSS 46  // IO46（同时作为 GNSS 使能脚）
#endif
#ifndef LED_PIN_RST_GNSS
#define LED_PIN_RST_GNSS 47  // IO47 -> 通过三极管反相驱动 RESET_N
#endif
#ifndef QT_POWER_PIN
#define QT_POWER_PIN 16      // EG915U PWRKEY 控制脚 (plusV2: IO16, 旧版 IO18)
#endif

#ifndef LED_PIN_1
// 注意：GPIO1 被用于 ADC1_CHANNEL_0（电池采样），避免冲突。
// 这里将 IO2 (GPIO2) 保留给 IBL (internal battery/load) 的 ADC 读取用途，
// 名称中仍保留 `LED_PIN_1` 以兼容现有代码，但语义上它是 IBL 输入引脚，
// 如果用于 ADC 请勿在运行时驱动该引脚（应配置为浮空输入）。
#define LED_PIN_1 2
#ifndef IBL_PIN
// 别名：更清晰地表明 IO2 在设计中用于 IBL 测量
#define IBL_PIN LED_PIN_1
#endif
#endif
#ifndef LED_PIN_3
#define LED_PIN_3 (-1)       // plusV2: IO3 改为 LID_OPEN_DET 输入，不再有 AUX_LED
#endif
#ifndef BUTTON_PIN
#define BUTTON_PIN 0         // SW2 仍在 IO0，但 IO0 在自测模式下被用作 IM 输出
#endif
#ifndef POWER_EN_4V
#define POWER_EN_4V 9        // Modem_EN -> U3 TPS566242 EN (4V0)  (plusV2: IO9, 旧版 IO16)
#endif
#ifndef LED_PIN_EN_GPS
#define LED_PIN_EN_GPS (-1)  // 旧代码驱动 IO5，但 IO5 实际是 DCD_3V3(模组输出)，plusV2 不再驱动
#endif
#ifndef LED_PIN_EN_3V3_LDO
#define LED_PIN_EN_3V3_LDO 10  // 3V3_LDO_EN (plusV2: IO10, 旧版 IO17)
#endif
// RS_EN 已删除：IO7 实际是 RTS_3V3，且 plusV2 不再有 RS485

// IGN 光耦检测引脚配置
#ifndef IGN_IN_PIN
#define IGN_IN_PIN 35  // IGN_IN 输入引脚，检测光耦输出电平变化
#endif

// Immobilizer 光耦输出引脚配置
// plusV2: IM_OUT_3V3 = IO0（低电平点亮 U19 光耦 LED -> J8.6 IM_OUT 拉低）
// 注意 IO0 是 BOOT strapping 脚，同时连到 SW2 和 TP6（治具 IO0 探针），只能在启动后驱动
#ifndef IM_OUT_PIN
#define IM_OUT_PIN 0   // IM_OUT 输出引脚，每100ms切换电平供治具检测
#endif

// T6 高边输出 (plusV2 新增)：IO36 高 -> Q7 导通 -> Q9(AO4407A) 导通 -> T6_OUT = V_EXT_P (~12V)
// 自测固件中每 100ms 翻转（治具 IO6 经 33k/10k 分压 + 3V3 稳压管检测）；正常固件保持低电平
#ifndef T6_SIG_PIN
#define T6_SIG_PIN 36
#endif

// 防拆/开盖检测 (plusV2 新增)，自测只读电平做信息显示
#ifndef LID_OPEN_DET_PIN
#define LID_OPEN_DET_PIN 3   // S1 -> GND，内部上拉
#endif
#ifndef TAMPER_PIN
#define TAMPER_PIN 8         // MCU_TAMPER_CONN，经 1k 接 J8.9 TAMPER_CONN（100k 上拉到 3V3_ALWAYS_ON）
#endif

// 外置 SPI NOR Flash W25Q128JVP (plusV2 新增)
#ifndef EXT_FLASH_CS_PIN
#define EXT_FLASH_CS_PIN   1
#endif
#ifndef EXT_FLASH_MOSI_PIN
#define EXT_FLASH_MOSI_PIN 11
#endif
#ifndef EXT_FLASH_CLK_PIN
#define EXT_FLASH_CLK_PIN  12
#endif
#ifndef EXT_FLASH_MISO_PIN
#define EXT_FLASH_MISO_PIN 13
#endif

// 运动传感器引脚配置 (LIS2DH12TR)
#ifndef MOTION_SENSOR_SDA_PIN
#define MOTION_SENSOR_SDA_PIN 14    // I2C SDA
#endif
#ifndef MOTION_SENSOR_SCL_PIN
#define MOTION_SENSOR_SCL_PIN 15    // I2C SCL
#endif

// UART 配置
#ifndef EX_UART_NUM
#define EX_UART_NUM UART_NUM_2   // GNSS 使用 UART2
#endif
#ifndef BUF_SIZE
#define BUF_SIZE 1024
#endif

#ifndef UART_EG915U_NUM
#define UART_EG915U_NUM UART_NUM_1 // EG915U模组 UART (plusV2: IO17, IO18)
#endif
// 按网络名定义（与旧版保持同一约定）：mqtt_init() 调用 uart_set_pin(.., EG915U_RX_PIN, EG915U_TX_PIN)
//   -> ESP TX = MODEM_RX_3V3 = IO17，ESP RX = MODEM_TX_3V3 = IO18
#ifndef EG915U_TX_PIN
#define EG915U_TX_PIN 18  // 网络 MODEM_TX_3V3 (旧版 IO11)
#endif
#ifndef EG915U_RX_PIN
#define EG915U_RX_PIN 17  // 网络 MODEM_RX_3V3 (旧版 IO12)
#endif
#ifndef EG915U_POWER
#define EG915U_POWER 48   // IO48 读取 EG915U 上电状态
#endif

// GNSS UART 配置
#define GNSS_UART_NUM EX_UART_NUM
#define GNSS_BAUD 115200
#define GNSS_UART_TX 42  // ESP32 TX 输出到 GNSS RXD (IO42)
#define GNSS_UART_RX 45  // ESP32 RX 接 GNSS TXD (IO45)
#define GNSS_EN_PIN LED_PIN_EN_GNSS
#define GNSS_RST_PIN LED_PIN_RST_GNSS

// ADC 配置
// plusV2: IO1 已改为 FLASH_CS，不能再配置为 ADC；EBL 已删除，电池电压统一走 IBL (IO2 = ADC1_CHANNEL_1)
#define ADC1_CHANNEL ADC1_CHANNEL_1
#define NO_OF_SAMPLES 64  // 采样数

// 电池电压分压比 (硬件无分压器,直接测量)
#ifndef VBAT_DIVIDER_RATIO
#define VBAT_DIVIDER_RATIO 1.0f  // 无分压电路,直接测量实际电压
#endif

// 功能开关
#ifndef ENABLE_RS485
#define ENABLE_RS485 0   // plusV2 硬件无 MCU<->RS485 连接
#endif
#ifndef ENABLE_MQTT
#define ENABLE_MQTT 1
#endif

#ifndef ENABLE_GNSS_LP
#define ENABLE_GNSS_LP 0              // 关闭旧的低功耗循环，改用周期上报任务
#endif

// EG915 AT 自测开关：置为 1 时仅运行握手自测任务，便于独立验证串口与模组联通
#ifndef SELFTEST
#define SELFTEST 1
#endif

// 通用 UNUSED_ATTR，避免静态函数/变量未用告警
#ifndef UNUSED_ATTR
#define UNUSED_ATTR __attribute__((unused, used))
#endif

// GNSS 调试配置
#ifndef GNSS_RAW_LOG_ENABLED
#define GNSS_RAW_LOG_ENABLED 0
#endif

#ifndef GNSS_UBX_LOG_ENABLED
#define GNSS_UBX_LOG_ENABLED 0
#endif

// GNSS 解析日志控制 (控制RMC/GGA/GSA解析结果输出)
#ifndef GNSS_PARSE_LOG_ENABLED
#define GNSS_PARSE_LOG_ENABLED 0  // 默认关闭，减少日志输出
#endif

#if GNSS_RAW_LOG_ENABLED
#define GNSS_RAW_LOG(fmt, ...) ESP_LOGI("GNSS_RAW", fmt, ##__VA_ARGS__)
#else
#define GNSS_RAW_LOG(...) do { } while (0)
#endif

#if GNSS_UBX_LOG_ENABLED
#define GNSS_UBX_LOG(fmt, ...) ESP_LOGI("GNSS_UBX", fmt, ##__VA_ARGS__)
#else
#define GNSS_UBX_LOG(...) do { } while (0)
#endif

#if GNSS_PARSE_LOG_ENABLED
#define GNSS_PARSE_LOG(fmt, ...) ESP_LOGI("GNSS", fmt, ##__VA_ARGS__)
#else
#define GNSS_PARSE_LOG(...) do { } while (0)
#endif

// 低功耗测试参数
#ifndef GNSS_LP_OFF_SEC
#define GNSS_LP_OFF_SEC 60            // 关断时长（秒）
#endif
#ifndef GNSS_TTFF_TIMEOUT_SEC
#define GNSS_TTFF_TIMEOUT_SEC 120     // TTFF 超时（秒）
#endif
#ifndef GNSS_LP_ON_HOLD_SEC
#define GNSS_LP_ON_HOLD_SEC 15        // Fix 后继续保持运行时间（秒）
#endif
#ifndef GNSS_LP_METHOD
#define GNSS_LP_METHOD 2
#endif

// GPS 上报周期参数
#ifndef GPS_CYCLE_SLEEP_MIN
#define GPS_CYCLE_SLEEP_MIN 6              // 睡眠 6 分钟
#endif
#ifndef GPS_FIX_TIMEOUT_SEC
#define GPS_FIX_TIMEOUT_SEC 300            // 5 分钟定位超时
#endif
#ifndef MQTT_SEND_MAX_RETRY
#define MQTT_SEND_MAX_RETRY 3              // MQTT 发布最多重试 3 次
#endif

// MQTT 主题定义
#ifndef MQTT_TOPIC_GPS
#define MQTT_TOPIC_GPS "fleet/PE-001/gps"
#endif
#ifndef MQTT_TOPIC_BATTERY
#define MQTT_TOPIC_BATTERY "fleet/PE-001/battery"
#endif

// RS485: plusV2 上 MCU 侧已断开（IO9/IO10 改为 Modem_EN/3V3_LDO_EN），自测不再包含 RS485。
// rs485_module.c 仍保留在工程中但不再编译。

// 工厂治具对接：保留 UART0 的默认引脚用于量产烧录与结果输出
// ESP32-S3 缺省 U0TXD/U0RXD 建议接至治具：U0TXD=GPIO43, U0RXD=GPIO44
#ifndef U0TXD_PIN
#define U0TXD_PIN 43
#endif
#ifndef U0RXD_PIN
#define U0RXD_PIN 44
#endif

#ifndef CAN_TX_PIN
#define CAN_TX_PIN 40               // ESP32 TX -> TJA1051 TXD
#endif
#ifndef CAN_RX_PIN
#define CAN_RX_PIN 39               // ESP32 RX <- TJA1051 RXD
#endif
#ifndef CAN_EN_PIN
#define CAN_EN_PIN 41               // TJA1051 Silent/Standby 控制脚（低电平启用）
#endif

#endif // HARDWARE_CONFIG_H