// plusV2: W25Q128JVP 外置 SPI NOR Flash 自测
// 引脚：CS IO1 / MOSI IO11 / CLK IO12 / MISO IO13 （WP/HOLD 经 R55 上拉到 3V3_ALWAYS_ON）
#include "ext_flash.h"
#include "hardware_config.h"

#include <string.h>
#include "driver/spi_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "EXTFLASH";

#define EXT_FLASH_HOST        SPI2_HOST
#define EXT_FLASH_CLK_HZ      (10 * 1000 * 1000)
#define EXT_FLASH_TEST_ADDR   0x00FFF000u   // 16 MiB 的最后一个 4 KiB 扇区
#define EXT_FLASH_TEST_LEN    32

#define CMD_WRITE_ENABLE      0x06
#define CMD_READ_STATUS1      0x05
#define CMD_PAGE_PROGRAM      0x02
#define CMD_SECTOR_ERASE      0x20
#define CMD_READ_DATA         0x03
#define CMD_JEDEC_ID          0x9F
#define CMD_RELEASE_PD        0xAB

static spi_device_handle_t s_dev;

// 一次事务：发送 tx[0..tx_len)，随后读 rx_len 字节（半双工方式用全双工模拟）
static esp_err_t xfer(const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len)
{
    uint8_t buf_tx[4 + 4 + EXT_FLASH_TEST_LEN] = {0};
    uint8_t buf_rx[sizeof(buf_tx)] = {0};
    size_t total = tx_len + rx_len;
    if (total > sizeof(buf_tx)) return ESP_ERR_INVALID_SIZE;
    memcpy(buf_tx, tx, tx_len);
    spi_transaction_t t = {
        .length = total * 8,
        .tx_buffer = buf_tx,
        .rx_buffer = buf_rx,
    };
    esp_err_t err = spi_device_polling_transmit(s_dev, &t);
    if (err == ESP_OK && rx && rx_len) memcpy(rx, buf_rx + tx_len, rx_len);
    return err;
}

static esp_err_t cmd(uint8_t c)
{
    return xfer(&c, 1, NULL, 0);
}

static bool wait_ready(uint32_t timeout_ms)
{
    TickType_t t0 = xTaskGetTickCount();
    do {
        uint8_t c = CMD_READ_STATUS1, sr = 0xFF;
        if (xfer(&c, 1, &sr, 1) != ESP_OK) return false;
        if ((sr & 0x01) == 0) return true;   // BUSY=0
        vTaskDelay(pdMS_TO_TICKS(2));
    } while ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(timeout_ms));
    return false;
}

static bool addr_cmd(uint8_t c, uint32_t addr, const uint8_t *data, size_t len, uint8_t *rx, size_t rx_len)
{
    uint8_t tx[4 + EXT_FLASH_TEST_LEN];
    tx[0] = c;
    tx[1] = (addr >> 16) & 0xFF;
    tx[2] = (addr >> 8) & 0xFF;
    tx[3] = addr & 0xFF;
    if (len > EXT_FLASH_TEST_LEN) return false;
    if (data && len) memcpy(tx + 4, data, len);
    return xfer(tx, 4 + len, rx, rx_len) == ESP_OK;
}

void ext_flash_selftest(ext_flash_result_t *r)
{
    memset(r, 0, sizeof(*r));

    spi_bus_config_t bus = {
        .mosi_io_num = EXT_FLASH_MOSI_PIN,
        .miso_io_num = EXT_FLASH_MISO_PIN,
        .sclk_io_num = EXT_FLASH_CLK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 64,
    };
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = EXT_FLASH_CLK_HZ,
        .mode = 0,
        .spics_io_num = EXT_FLASH_CS_PIN,
        .queue_size = 1,
    };
    if (spi_bus_initialize(EXT_FLASH_HOST, &bus, SPI_DMA_DISABLED) != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed");
        return;
    }
    if (spi_bus_add_device(EXT_FLASH_HOST, &devcfg, &s_dev) != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device failed");
        spi_bus_free(EXT_FLASH_HOST);
        return;
    }
    r->inited = true;

    // 唤醒（若处于 power-down），然后读 JEDEC ID
    cmd(CMD_RELEASE_PD);
    vTaskDelay(pdMS_TO_TICKS(1));
    uint8_t c = CMD_JEDEC_ID;
    xfer(&c, 1, r->jedec, 3);
    r->id_ok = (r->jedec[0] == 0xEF) && (r->jedec[2] == 0x18);
    ESP_LOGI(TAG, "JEDEC ID = %02X %02X %02X (%s)", r->jedec[0], r->jedec[1], r->jedec[2],
             r->id_ok ? "W25Q128 OK" : "UNEXPECTED");

    if (r->id_ok) {
        uint8_t patt[EXT_FLASH_TEST_LEN], rd[EXT_FLASH_TEST_LEN];
        for (int i = 0; i < EXT_FLASH_TEST_LEN; i++) patt[i] = (uint8_t)(0xA5 ^ (i * 37));

        bool ok = (cmd(CMD_WRITE_ENABLE) == ESP_OK)
               && addr_cmd(CMD_SECTOR_ERASE, EXT_FLASH_TEST_ADDR, NULL, 0, NULL, 0)
               && wait_ready(500);                          // 扇区擦除最大 400ms
        if (ok) {
            ok = addr_cmd(CMD_READ_DATA, EXT_FLASH_TEST_ADDR, NULL, 0, rd, EXT_FLASH_TEST_LEN);
            for (int i = 0; ok && i < EXT_FLASH_TEST_LEN; i++) ok = (rd[i] == 0xFF);
            if (!ok) ESP_LOGW(TAG, "erase verify failed");
        }
        if (ok) {
            ok = (cmd(CMD_WRITE_ENABLE) == ESP_OK)
              && addr_cmd(CMD_PAGE_PROGRAM, EXT_FLASH_TEST_ADDR, patt, EXT_FLASH_TEST_LEN, NULL, 0)
              && wait_ready(10);                            // 页编程最大 3ms
        }
        if (ok) {
            memset(rd, 0, sizeof(rd));
            ok = addr_cmd(CMD_READ_DATA, EXT_FLASH_TEST_ADDR, NULL, 0, rd, EXT_FLASH_TEST_LEN)
              && memcmp(rd, patt, EXT_FLASH_TEST_LEN) == 0;
            if (!ok) ESP_LOGW(TAG, "program verify failed");
        }
        // 清理测试扇区，出厂保持全 FF
        if (cmd(CMD_WRITE_ENABLE) == ESP_OK) {
            addr_cmd(CMD_SECTOR_ERASE, EXT_FLASH_TEST_ADDR, NULL, 0, NULL, 0);
            wait_ready(500);
        }
        r->rw_ok = ok;
        ESP_LOGI(TAG, "Erase/Program/Read @0x%06lX: %s", (unsigned long)EXT_FLASH_TEST_ADDR, ok ? "PASS" : "FAIL");
    }

    r->pass = r->id_ok && r->rw_ok;

    spi_bus_remove_device(s_dev);
    spi_bus_free(EXT_FLASH_HOST);
}
