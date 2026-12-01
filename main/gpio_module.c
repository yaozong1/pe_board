#include "gpio_module.h"
#include "hardware_config.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "GPIO";

void gpio_init(void)
{
    // GPIO 初始化
    // IO2 在此设计上用于 IBL (ADC) 采样，不应被当作 LED 驱动。
    // 仅将其内部上/下拉关闭以避免影响 ADC 读数（不要改变引脚复用为输出）。
    gpio_set_pull_mode(IBL_PIN, GPIO_FLOATING);
#if LED_PIN_3 >= 0
    gpio_set_direction(LED_PIN_3, GPIO_MODE_OUTPUT);
#endif
    // plusV2: IO0 (BUTTON_PIN/SW2) 在自测中作为 IM 输出，这里不再配置为按键输入

    // T6_SIG (IO36) 初始输出低 -> T6_OUT 关闭。
    // 自测模式下由 t6_test_toggle_task() 每 100ms 翻转，治具经 33k/10k 分压 + 3V3 稳压管在 IO6 检测。
    gpio_reset_pin(T6_SIG_PIN);
    gpio_set_direction(T6_SIG_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(T6_SIG_PIN, 0);

    // LID_OPEN_DET (IO3) / MCU_TAMPER_CONN (IO8) 输入，内部上拉
    gpio_reset_pin(LID_OPEN_DET_PIN);
    gpio_set_direction(LID_OPEN_DET_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(LID_OPEN_DET_PIN, GPIO_PULLUP_ONLY);
    gpio_reset_pin(TAMPER_PIN);
    gpio_set_direction(TAMPER_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(TAMPER_PIN, GPIO_PULLUP_ONLY);

    gpio_set_direction(QT_POWER_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(QT_POWER_PIN, 0);

    // plusV2: IO9/IO10 上电默认可能残留 UART/JTAG 复用，先复位再设为输出
    gpio_reset_pin(POWER_EN_4V);
    gpio_reset_pin(LED_PIN_EN_3V3_LDO);
    gpio_set_direction(POWER_EN_4V, GPIO_MODE_OUTPUT);
#if LED_PIN_EN_GPS >= 0
    gpio_set_direction(LED_PIN_EN_GPS, GPIO_MODE_OUTPUT);
#endif
    gpio_set_direction(LED_PIN_EN_3V3_LDO, GPIO_MODE_OUTPUT);
    gpio_set_direction(LED_PIN_EN_GNSS, GPIO_MODE_OUTPUT);
    gpio_set_direction(LED_PIN_RST_GNSS, GPIO_MODE_OUTPUT);

    gpio_set_direction(EG915U_POWER, GPIO_MODE_INPUT);
    
    // IGN_IN (IO35) 光耦检测输入引脚配置
    gpio_set_direction(IGN_IN_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(IGN_IN_PIN, GPIO_PULLDOWN_ONLY);
    
    // IM_OUT_3V3 (plusV2: IO0) Immobilizer光耦输出引脚配置
    // IO0 是 strapping 脚：此时芯片已启动，可以安全改为输出。
    // 初始为高电平 = 光耦 LED 熄灭（LED 阳极接 3V3_LDO，阴极经 R61 到 IO0）
    gpio_reset_pin(IM_OUT_PIN);  // 先复位引脚，清除可能的冲突配置
    gpio_set_direction(IM_OUT_PIN, GPIO_MODE_OUTPUT);
    gpio_set_drive_capability(IM_OUT_PIN, GPIO_DRIVE_CAP_3);  // 光耦 LED 电流约 15mA
    gpio_set_level(IM_OUT_PIN, 1);
    ESP_LOGI(TAG, "IM_OUT_PIN (IO%d) configured as output", IM_OUT_PIN);
    
    // CAN_EN_PIN (IO41) CAN收发器使能引脚配置 - 强制拉低启用CAN
    gpio_reset_pin(CAN_EN_PIN);
    gpio_set_direction(CAN_EN_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(CAN_EN_PIN, 0);  // 低电平=CAN收发器启用(TJA1051 active-low)
    ESP_LOGI(TAG, "CAN_EN_PIN (IO%d) locked to LOW (CAN transceiver enabled)", CAN_EN_PIN);
    
    // 初始化电源控制引脚状�?
    power_control_init();

    ESP_LOGI(TAG, "GPIO initialized");
}

void power_control_init(void)
{
    gpio_set_level(POWER_EN_4V, 1);
#if LED_PIN_EN_GPS >= 0
    gpio_set_level(LED_PIN_EN_GPS, 1);
#endif
    gpio_set_level(LED_PIN_EN_3V3_LDO, 1);
    gpio_set_level(LED_PIN_EN_GNSS, 1);
    gpio_set_level(LED_PIN_RST_GNSS, 0);
    
    ESP_LOGI(TAG, "Power control pins initialized");
}

void led_set(int led_pin, bool state)
{
    // 如果传入的 LED 引脚是 IBL_PIN（IO2，作为 ADC 使用），则跳过驱动以避免干扰外设。
    if (led_pin < 0) {
        return;  // 该版本硬件没有此 LED
    }
    if (led_pin == IBL_PIN) {
        ESP_LOGD(TAG, "led_set: skipping drive for IBL_PIN (IO%d)", IBL_PIN);
        return;
    }
    gpio_set_level(led_pin, state ? 1 : 0);
}

bool button_is_pressed(void)
{
    return gpio_get_level(BUTTON_PIN) == 0;
}

void led1_on(void)
{
    // led1 对应物理引脚现在语义为 IBL；保持向后兼容但传入 IBL_PIN
    led_set(IBL_PIN, true);
}

void led1_off(void)
{
    led_set(IBL_PIN, false);
}

void led3_on(void)
{
    led_set(LED_PIN_3, true);
}

void led3_off(void)
{
    led_set(LED_PIN_3, false);
}

// IGN光耦测试：检测IGN_IN引脚电平变化
// 返回true表示检测到�?>�?>高的完整转换，说明光耦工作正�?
bool ign_test_detect_transition(uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
    
    // 状态机�?=等待初始高电�? 1=检测到高电平等待低电平, 2=检测到低电平等待高电平
    int state = 0;
    int initial_level = gpio_get_level(IGN_IN_PIN);
    
    ESP_LOGI(TAG, "IGN test: initial level=%d", initial_level);
    
    while ((xTaskGetTickCount() - start) < timeout_ticks) {
        int level = gpio_get_level(IGN_IN_PIN);
        
        switch (state) {
            case 0:  // 等待初始高电�?
                if (level == 1) {
                    state = 1;
                    ESP_LOGI(TAG, "IGN test: detected HIGH");
                }
                break;
            case 1:  // 等待低电�?
                if (level == 0) {
                    state = 2;
                    ESP_LOGI(TAG, "IGN test: detected transition HIGH->LOW");
                }
                break;
            case 2:  // 等待再次高电�?
                if (level == 1) {
                    ESP_LOGI(TAG, "IGN test: detected transition LOW->HIGH, PASS!");
                    return true;
                }
                break;
        }
        
        vTaskDelay(pdMS_TO_TICKS(10));  // 10ms轮询间隔
    }
    
    ESP_LOGW(TAG, "IGN test: timeout, state=%d", state);
    return false;
}

// plusV2: 开盖检测 / 防拆环路电平
int lid_get_level(void)
{
    return gpio_get_level(LID_OPEN_DET_PIN);
}

int tamper_get_level(void)
{
    return gpio_get_level(TAMPER_PIN);
}

// 读取IGN_IN当前电平
int ign_get_level(void)
{
    return gpio_get_level(IGN_IN_PIN);
}

// IM光耦测试任务：持续每100ms翻转IO36供治具检测
void im_test_toggle_task(void *pv)
{
    (void)pv;
    ESP_LOGI(TAG, "IM toggle task started on IO%d", IM_OUT_PIN);
    
    int level = 0;
    while (1) {
        gpio_set_level(IM_OUT_PIN, level);
        level = !level;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// plusV2: TAMPER 环路测试
// 治具 IO7 -> 2N7002 每 100ms 将 J8.9 (TAMPER_CONN) 接地/释放，
// DUT 在 IO8 上应同时看到 0 和 1（至少一次 1->0 和一次 0->1 翻转）
bool tamper_test_detect_toggle(uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
    int last = gpio_get_level(TAMPER_PIN);
    int rise = 0, fall = 0;
    ESP_LOGI(TAG, "TAMPER test: initial level=%d", last);
    while ((xTaskGetTickCount() - start) < timeout_ticks) {
        int level = gpio_get_level(TAMPER_PIN);
        if (level != last) {
            if (level) rise++; else fall++;
            last = level;
            if (rise >= 1 && fall >= 1) {
                ESP_LOGI(TAG, "TAMPER test: rise=%d fall=%d, PASS", rise, fall);
                return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    ESP_LOGW(TAG, "TAMPER test: timeout, rise=%d fall=%d, FAIL", rise, fall);
    return false;
}

// plusV2: T6 高边输出测试任务（仅自测固件）
// 每 100ms 翻转 T6_SIG (IO36)，T6_OUT 在 0 / V_EXT 之间切换，治具 IO6 计数翻转
void t6_test_toggle_task(void *pv)
{
    (void)pv;
    ESP_LOGI(TAG, "T6 toggle task started on IO%d", T6_SIG_PIN);
    int level = 0;
    while (1) {
        gpio_set_level(T6_SIG_PIN, level);
        level = !level;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
