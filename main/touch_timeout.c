// Puts a time limit on every touch-chip (GT911) I2C read.
//
// The Waveshare BSP creates the touch chip's I2C link inside
// bsp_display_start_with_config() and leaves transaction_timeout_ms at 0,
// which ESP-IDF treats as "wait forever". On 2026-12-24 (coredump 0021, at
// 2700 rpm) the I2C bus stayed busy, so the LVGL task waited inside the touch
// read until the health check restarted the module after 3.2 s.
//
// With a limit, a stuck bus costs one missed touch sample (the read returns
// an error and LVGL tries again on its next poll) instead of a restart.
//
// How: the linker option --wrap=esp_lcd_new_panel_io_i2c_v2 (main/CMakeLists.txt)
// sends the BSP's call here first. The touch chip is the only device that
// uses an esp_lcd I2C link on this board (the ES8311 codec uses its own
// driver). Done this way so a BSP update in managed_components/ can't undo it.

#include "esp_lcd_io_i2c.h"
#include "esp_log.h"

#define TOUCH_I2C_TIMEOUT_MS 50

esp_err_t __real_esp_lcd_new_panel_io_i2c_v2(i2c_master_bus_handle_t bus,
                                             const esp_lcd_panel_io_i2c_config_t *io_config,
                                             esp_lcd_panel_io_handle_t *ret_io);

esp_err_t __wrap_esp_lcd_new_panel_io_i2c_v2(i2c_master_bus_handle_t bus,
                                             const esp_lcd_panel_io_i2c_config_t *io_config,
                                             esp_lcd_panel_io_handle_t *ret_io)
{
    if (io_config == NULL) {
        return __real_esp_lcd_new_panel_io_i2c_v2(bus, io_config, ret_io);
    }
    esp_lcd_panel_io_i2c_config_t cfg = *io_config;
    if (cfg.transaction_timeout_ms <= 0) {   // 0 or -1 = wait forever
        cfg.transaction_timeout_ms = TOUCH_I2C_TIMEOUT_MS;
    }
    ESP_LOGI("TOUCH", "I2C device 0x%02x: transfer time limit %d ms",
             (unsigned)cfg.dev_addr, cfg.transaction_timeout_ms);
    return __real_esp_lcd_new_panel_io_i2c_v2(bus, &cfg, ret_io);
}
