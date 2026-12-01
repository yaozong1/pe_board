#ifndef GPIO_MODULE_H
#define GPIO_MODULE_H

#include <stdint.h>
#include <stdbool.h>

// GPIO控制函数
void gpio_init(void);
void led_set(int led_pin, bool state);
bool button_is_pressed(void);
void power_control_init(void);

// LED控制函数
void led1_on(void);
void led1_off(void);
void led3_on(void);
void led3_off(void);

// IGN光耦测试函数
bool ign_test_detect_transition(uint32_t timeout_ms);
int ign_get_level(void);

// plusV2 新增输入
int lid_get_level(void);     // IO3 LID_OPEN_DET (S1 按下 = 0)
int tamper_get_level(void);  // IO8 MCU_TAMPER_CONN (J8.9 开路 = 1)

// IM光耦测试任务
void im_test_toggle_task(void *pv);

// plusV2: TAMPER 环路测试（治具 IO7 翻转，DUT IO8 检测）
bool tamper_test_detect_toggle(uint32_t timeout_ms);
// plusV2: T6 高边输出测试任务（DUT IO36 翻转，治具 IO6 检测）
void t6_test_toggle_task(void *pv);

#endif // GPIO_MODULE_H