#include "touch.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/*
 * FT6336 电容触摸接口。显示用 SPI，触摸坐标走另一组 I2C。
 * 这里的脚号指 40002 转接板的排针编号，GPIO 编号指 ESP32-S3。
 * 第 13 脚是 NC，留空。第 14 脚是 INT，当前程序定时查询，可以留空。
 */
#define TOUCH_SCL GPIO_NUM_9   // 第 10 脚 SCL，I2C 时钟
#define TOUCH_RST GPIO_NUM_47  // 第 11 脚 RST，触摸芯片的低电平复位输入
#define TOUCH_SDA GPIO_NUM_8   // 第 12 脚 SDA，I2C 数据

enum {
    // ESP-IDF 要填 7 位地址。厂商例程的 0x70 和 0x71 是加了读写位后的地址字节。
    FT6336_ADDRESS = 0x38,
    I2C_CLOCK_HZ = 100000,    // 标准速率 100 kHz
    I2C_TIMEOUT_MS = 50,

    // 从 0x02 开始连续读 5 字节。第 1 字节是触点数，后 4 字节是第一个点的坐标。
    REG_TOUCH_STATUS = 0x02,
    FRAME_BYTES = 5,
    MAX_TOUCH_POINTS = 2,   // FT6336 最多报告两个点，本测试使用第一个
    EVENT_PRESS_DOWN = 0,
    EVENT_CONTACT = 2,
};

static const char *TAG = "FT6336";

// 句柄是 ESP-IDF 用来找到这个 I2C 设备的凭据，后续用它向 0x38 发读写请求。
static i2c_master_dev_handle_t touch_device;

esp_err_t touch_init(void)
{
    if (touch_device != NULL) {
        return ESP_OK;
    }

    // RST 拉低约 20 ms，再拉高释放复位，给芯片约 300 ms 启动。
    const gpio_config_t reset_config = {
        .pin_bit_mask = 1ULL << TOUCH_RST,
        .mode = GPIO_MODE_OUTPUT,
    };
    esp_err_t err = gpio_config(&reset_config);
    if (err != ESP_OK) {
        return err;
    }
    gpio_set_level(TOUCH_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(TOUCH_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(300));

    // I2C 的 SDA 和 SCL 都需要上拉到 3.3 V。这里启用内部弱上拉辅助短线调试。
    // 总线电平或波形异常时，检查转接板有没有外部上拉。
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = TOUCH_SDA,
        .scl_io_num = TOUCH_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    err = i2c_new_master_bus(&bus_config, &bus);
    if (err != ESP_OK) {
        return err;
    }

    // 先检查芯片会不会回应地址。没有 ACK 时，串口会显示触摸初始化失败。
    err = i2c_master_probe(bus, FT6336_ADDRESS, I2C_TIMEOUT_MS);
    if (err == ESP_OK) {
        const i2c_device_config_t device_config = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = FT6336_ADDRESS,
            .scl_speed_hz = I2C_CLOCK_HZ,
        };
        err = i2c_master_bus_add_device(bus, &device_config, &touch_device);
    }
    if (err != ESP_OK) {
        i2c_del_master_bus(bus);
        return err;
    }

    ESP_LOGI(TAG, "FT6336 responded at I2C address 0x%02X", (unsigned)FT6336_ADDRESS);
    return ESP_OK;
}

esp_err_t touch_read(touch_point_t *point)
{
    if (point == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *point = (touch_point_t){0};
    if (touch_device == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    // 先写寄存器编号，再直接读数据，两步之间由硬件产生重复起始信号。
    // 这样触点数和第一个点的坐标可以在同一次 I2C 传输中取回。
    const uint8_t start_register = REG_TOUCH_STATUS;
    uint8_t frame[FRAME_BYTES];
    const esp_err_t err = i2c_master_transmit_receive(
        touch_device, &start_register, 1, frame, sizeof(frame), I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }

    // & 0x0F 只取低四位。触点数为 0 是正常的松手状态。
    const uint8_t count = frame[0] & 0x0F;
    if (count == 0) {
        return ESP_OK;
    }
    if (count > MAX_TOUCH_POINTS) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    // X 高字节的最高两位是事件类型。只处理刚按下和持续接触这两种情况。
    const uint8_t event = frame[1] >> 6;
    if (event != EVENT_PRESS_DOWN && event != EVENT_CONTACT) {
        return ESP_OK;
    }

    // X、Y 各有 12 位。把高字节的低四位左移八位，再用 | 拼上低字节。
    // 这里沿用厂商竖屏例程的原始轴方向，由显示层检查坐标是否在屏幕范围内。
    point->x = ((uint16_t)(frame[1] & 0x0F) << 8) | frame[2];
    point->y = ((uint16_t)(frame[3] & 0x0F) << 8) | frame[4];
    point->pressed = true;
    return ESP_OK;
}
