#ifndef EXT_FLASH_H
#define EXT_FLASH_H

#include <stdint.h>
#include <stdbool.h>

// plusV2: 外置 W25Q128JVP (16 MiB SPI NOR) 自测
typedef struct {
    bool     inited;
    uint8_t  jedec[3];      // 厂商 / 类型 / 容量，W25Q128JV = EF 40 18 (IQ) 或 EF 70 18 (IM)
    bool     id_ok;         // 厂商 0xEF 且容量 0x18
    bool     rw_ok;         // 末扇区 擦除-写-读回 校验通过
    bool     pass;          // id_ok && rw_ok
} ext_flash_result_t;

// 运行一次完整自测：初始化 SPI2 -> 读 JEDEC ID -> 末扇区擦写校验 -> 释放 SPI 总线
void ext_flash_selftest(ext_flash_result_t *r);

#endif // EXT_FLASH_H
