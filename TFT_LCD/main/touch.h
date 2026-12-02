#ifndef TFT_LCD_TOUCH_H
#define TFT_LCD_TOUCH_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

// 一次采样的结果。pressed 表示有手指按下，此时 x、y 才是有效坐标。
typedef struct {
    bool pressed;
    uint16_t x;
    uint16_t y;
} touch_point_t;

// 初始化 FT6336 和 I2C。返回 ESP_OK 表示触摸芯片已应答。
esp_err_t touch_init(void);

// 通过 point 返回第一个触点。正常松手也返回 ESP_OK，此时 pressed 为 false。
// 返回其他值表示通信或数据有问题，调用者应丢弃这次采样。
esp_err_t touch_read(touch_point_t *point);

#endif
