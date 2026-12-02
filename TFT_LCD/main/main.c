#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "touch.h"

/*
 * 本文件负责 ILI9488 显示、背光和整个测试流程。touch.c 负责读取触摸坐标。
 * 程序启动后从 app_main() 开始。第一次阅读可以先看文件底部的 app_main()。
 *
 * 下列脚号是 40002 SPI 转接板的排针编号。第 1 脚接 3.3 V，第 2 脚接 GND。
 * 第 8 脚由 GPIO42 驱动。若以前接了 3.3 V 常亮跳线，先断电拆掉该跳线。
 */
#define LCD_CS    GPIO_NUM_16  // 第 3 脚 CS，拉低时选中 LCD
#define LCD_RST   GPIO_NUM_15  // 第 4 脚 RESET，拉低时复位 LCD
#define LCD_DC    GPIO_NUM_10  // 第 5 脚 DC，低电平是命令，高电平是参数或像素
#define LCD_MOSI  GPIO_NUM_17  // 第 6 脚 SDI，ESP32-S3 向 LCD 发送数据
#define LCD_SCK   GPIO_NUM_18  // 第 7 脚 SCK，SPI 时钟
#define LCD_BL    GPIO_NUM_42  // 第 8 脚 LED，高电平点亮背光
#define LCD_MISO  GPIO_NUM_40  // 第 9 脚 SDO，ESP32-S3 从 LCD 读回数据

enum {
    // 竖屏坐标原点在左上角，x 向右增加，y 向下增加。
    LCD_WIDTH = 320,
    LCD_HEIGHT = 480,
    PIXEL_BYTES = 3,  // 每个像素按红、绿、蓝发送三个字节。
    BUFFER_ROWS = 8,  // 内存里只准备八行，刷大区域时重复使用。
    LCD_SPI_HZ = 2 * 1000 * 1000,  // 沿用实机跑通时的 2 MHz。
    TOUCH_POLL_MS = 20,
    TOUCH_LOG_MS = 100,
    TOUCH_MARK_SIZE = 5,
};

// rgb_t 把红、绿、蓝三个分量放在一起，调用画图函数时可直接传入一种颜色。
// uint8_t 是 8 位无符号整数。ILI9488 每个分量读取字节的高六位，0xFC 表示最亮。
typedef struct {
    uint8_t red;
    uint8_t green;
    uint8_t blue;
} rgb_t;

static const rgb_t red   = {0xFC, 0, 0};
static const rgb_t green = {0, 0xFC, 0};
static const rgb_t blue  = {0, 0, 0xFC};
static const rgb_t white = {0xFC, 0xFC, 0xFC};
static const rgb_t black = {0, 0, 0};
static const char *TAG = "ILI9488";
// lcd 是本设备的 SPI 句柄。DMA 可直接从 pixel_buffer 读取像素数据。
static spi_device_handle_t lcd;
static DMA_ATTR uint8_t pixel_buffer[LCD_WIDTH * BUFFER_ROWS * PIXEL_BYTES];

// 这张表沿用 CL40BC299-40A 的 STM32 例程。每项依次是命令号、参数个数和参数。
// 例如 {0xC1, 1, {0x41}} 表示先发命令 0xC1，再发一个参数 0x41。
// 不同屏幕的电源和伽马参数可能不同，下面是这块面板使用的参数。
static const struct {
    uint8_t command;
    uint8_t count;
    uint8_t data[15];
} panel_settings[] = {
    {0xF7, 4, {0xA9, 0x51, 0x2C, 0x82}},
    {0xEC, 4, {0x00, 0x02, 0x03, 0x7A}},
    {0xC0, 2, {0x13, 0x13}},
    {0xC1, 1, {0x41}},
    {0xC5, 3, {0x00, 0x28, 0x80}},
    {0xB0, 1, {0x00}},
    {0xB1, 2, {0xB0, 0x11}},
    {0xB4, 1, {0x02}},
    {0xB6, 2, {0x02, 0x22}},
    {0xB7, 1, {0xC6}},
    {0xBE, 2, {0x00, 0x04}},
    {0xE9, 1, {0x00}},
    {0xF4, 3, {0x00, 0x00, 0x0F}},
    {0xE0, 15, {0x00, 0x04, 0x0E, 0x08, 0x17, 0x0A, 0x40, 0x79,
                 0x4D, 0x07, 0x0E, 0x0A, 0x1A, 0x1D, 0x0F}},
    {0xE1, 15, {0x00, 0x1B, 0x1F, 0x02, 0x10, 0x05, 0x32, 0x34,
                 0x43, 0x02, 0x0A, 0x09, 0x33, 0x37, 0x0F}},
    {0xF4, 3, {0x00, 0x00, 0x0F}},
    {0x36, 1, {0x08}},  // 设置竖屏和面板的 BGR 子像素排列。
    {0x3A, 1, {0x66}},  // 设置 18 位颜色，SPI 仍按每像素三个字节发送。
    {0x21, 0, {0}},     // 打开这块 IPS 面板使用的反转模式。
};

// 发送 length 个字节。SPI 驱动的 length 字段使用位数，所以这里乘 8。
// polling_transmit 会等到这一段发完。返回之后才可以改变 CS 或 DC。
static void spi_write(const void *bytes, size_t length)
{
    spi_transaction_t transaction = {
        .length = length * 8,
        .tx_buffer = bytes,
    };
    ESP_ERROR_CHECK(spi_device_polling_transmit(lcd, &transaction));
}

// 先用 DC=0 发送命令字节。若命令有参数，再用 DC=1 单独发送参数。
// 每个阶段开始时选中 LCD，结束时释放 LCD，沿用调通的片选时序。
static void send_register(uint8_t command, const uint8_t *params, size_t count)
{
    gpio_set_level(LCD_DC, 0);
    gpio_set_level(LCD_CS, 0);
    spi_write(&command, 1);
    gpio_set_level(LCD_CS, 1);
    if (count != 0) {
        gpio_set_level(LCD_DC, 1);
        gpio_set_level(LCD_CS, 0);
        spi_write(params, count);
        gpio_set_level(LCD_CS, 1);
    }
}

static void init_lcd(void)
{
    // pin_bit_mask 的第 n 位对应 GPIOn，把各位用 | 合在一起可同时配置这些脚。
    // SPI 的三根数据和时钟线由 SPI 驱动配置，下面四根线由代码直接控制。
    const gpio_config_t outputs = {
        .pin_bit_mask = (1ULL << LCD_DC) | (1ULL << LCD_RST) |
                        (1ULL << LCD_CS) | (1ULL << LCD_BL),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&outputs));
    gpio_set_level(LCD_BL, 0);
    gpio_set_level(LCD_CS, 1);
    gpio_set_level(LCD_RST, 0);

    // 总线配置决定信号走哪些 GPIO。-1 表示不用这个扩展数据脚。
    const spi_bus_config_t bus = {
        .mosi_io_num = LCD_MOSI,
        .miso_io_num = LCD_MISO,
        .sclk_io_num = LCD_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .data4_io_num = -1,
        .data5_io_num = -1,
        .data6_io_num = -1,
        .data7_io_num = -1,
        .max_transfer_sz = sizeof(pixel_buffer),
    };
    const spi_device_interface_config_t device = {
        .mode = 3,  // 空闲时 SCK 为高电平，在上升沿采样。
        .clock_speed_hz = LCD_SPI_HZ,
        .spics_io_num = -1,  // CS 由 send_register() 和画图代码控制。
        .flags = SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_NO_DUMMY,
        .queue_size = 1,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &device, &lcd));

    // FreeRTOS 的延时单位是节拍，pdMS_TO_TICKS 把毫秒换算成节拍。
    // 给 LCD 一个低电平复位脉冲，释放后等待控制器准备好再发命令。
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(150));

    // 总字节数除以一项的字节数，可以得到数组里有多少项。
    for (size_t i = 0; i < sizeof(panel_settings) / sizeof(panel_settings[0]); i++) {
        send_register(panel_settings[i].command, panel_settings[i].data, panel_settings[i].count);
    }
    send_register(0x11, NULL, 0);  // 退出休眠，NULL 和 0 表示没有参数。
    vTaskDelay(pdMS_TO_TICKS(150));
    send_register(0x29, NULL, 0);  // 打开 LCD 显示输出。背光仍由 LCD_BL 单独控制。
    vTaskDelay(pdMS_TO_TICKS(50));
}

static uint8_t read_id_byte(uint8_t index)
{
    // 按厂商例程，先用 0xFB 选中要读取的字节，再发 0xD3，最后从 MISO 读。
    send_register(0xFB, &index, 1);
    send_register(0xD3, NULL, 0);

    spi_transaction_t read = {
        .flags = SPI_TRANS_USE_RXDATA,
        .rxlength = 8,
    };
    gpio_set_level(LCD_DC, 1);
    gpio_set_level(LCD_CS, 0);
    const esp_err_t result = spi_device_polling_transmit(lcd, &read);
    gpio_set_level(LCD_CS, 1);
    ESP_ERROR_CHECK(result);
    return read.rx_data[0];
}

static void print_lcd_id(void)
{
    // 顺序读出四个字节。ILI9488 期望末两字节是 0x94、0x88。
    // 读回值不符只在串口提示，因为读 ID 和向 LCD 写图案可分别排查。
    uint8_t id[4];
    for (size_t i = 0; i < sizeof(id); i++) {
        id[i] = read_id_byte(0x80 + i);
    }
    const uint8_t clear_index = 0;
    send_register(0xFB, &clear_index, 1);

    ESP_LOGI(TAG, "Indexed LCD ID: %02X %02X %02X %02X (expected last two: 94 88)",
             id[0], id[1], id[2], id[3]);
    if (id[2] != 0x94 || id[3] != 0x88) {
        ESP_LOGW(TAG, "LCD ID not confirmed. Continuing with the display test.");
    }
}

// 在左上角 (x, y) 处画纯色矩形。调用者保证宽高大于 0，且整个矩形在屏幕内。
static void fill_rect(uint16_t x, uint16_t y, uint16_t width, uint16_t height, rgb_t color)
{
    // LCD 的起止坐标都包含在矩形内。跨度为 width 时，末列就是 x + width - 1。
    // 16 位坐标拆成高、低两个字节，先发送高字节。
    const uint16_t x_end = x + width - 1;
    const uint16_t y_end = y + height - 1;
    const uint8_t columns[] = {x >> 8, x & 0xFF, x_end >> 8, x_end & 0xFF};
    const uint8_t rows[] = {y >> 8, y & 0xFF, y_end >> 8, y_end & 0xFF};
    const size_t row_bytes = width * PIXEL_BYTES;

    // 先把重复的 RGB 数据写进八行缓冲区。填整屏时，每次重发同样的数据。
    for (size_t i = 0; i < row_bytes * BUFFER_ROWS; i += PIXEL_BYTES) {
        pixel_buffer[i]     = color.red;
        pixel_buffer[i + 1] = color.green;
        pixel_buffer[i + 2] = color.blue;
    }

    send_register(0x2A, columns, sizeof(columns));  // 设置起止列。
    send_register(0x2B, rows, sizeof(rows));         // 设置起止行。
    send_register(0x2C, NULL, 0);                    // 接下来发送的是像素。
    gpio_set_level(LCD_DC, 1);
    gpio_set_level(LCD_CS, 0);
    for (uint16_t row = 0; row < height; row += BUFFER_ROWS) {
        // 最后一段可能不足八行，只发送剩余行，避免多写像素。
        const uint16_t remaining = height - row;
        const uint16_t count = remaining < BUFFER_ROWS ? remaining : BUFFER_ROWS;
        spi_write(pixel_buffer, row_bytes * count);
    }
    gpio_set_level(LCD_CS, 1);
}

static void run_touch_test(void)
{
    // 触摸板拔掉或 I2C 接线有误时，保留已经画好的显示测试图案。
    esp_err_t err = touch_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Touch init failed: %s. Check I2C 0x38, SDA, SCL and RST.",
                 esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "Touch test ready. Drag one finger to draw blue dots.");
    touch_point_t previous = {0};
    TickType_t last_log_tick = 0;
    bool read_failed = false;

    for (;;) {
        // 定时读坐标。vTaskDelay 等待期间，FreeRTOS 可以安排其他任务运行。
        touch_point_t point;
        err = touch_read(&point);
        if (err != ESP_OK) {
            // 持续通信失败时只报一次，恢复后再打印一行，避免刷满串口。
            if (!read_failed) {
                ESP_LOGW(TAG, "Touch read failed: %s", esp_err_to_name(err));
                read_failed = true;
            }
        } else {
            if (read_failed) {
                ESP_LOGI(TAG, "Touch I2C communication recovered");
                read_failed = false;
            }
            if (point.pressed) {
                const TickType_t now = xTaskGetTickCount();
                if (!previous.pressed || now - last_log_tick >= pdMS_TO_TICKS(TOUCH_LOG_MS)) {
                    ESP_LOGI(TAG, "Touch x=%u y=%u", (unsigned)point.x, (unsigned)point.y);
                    last_log_tick = now;
                }

                // 先检查坐标，再在新位置画一个 5×5 方点。手指静止时无需重复刷。
                if (point.x < LCD_WIDTH && point.y < LCD_HEIGHT &&
                    (!previous.pressed || point.x != previous.x || point.y != previous.y)) {
                    uint16_t left = point.x > TOUCH_MARK_SIZE / 2 ? point.x - TOUCH_MARK_SIZE / 2 : 0;
                    uint16_t top = point.y > TOUCH_MARK_SIZE / 2 ? point.y - TOUCH_MARK_SIZE / 2 : 0;
                    // 将方点限制在屏幕内部，四角和边缘也能用来测试。
                    if (left > LCD_WIDTH - TOUCH_MARK_SIZE) {
                        left = LCD_WIDTH - TOUCH_MARK_SIZE;
                    }
                    if (top > LCD_HEIGHT - TOUCH_MARK_SIZE) {
                        top = LCD_HEIGHT - TOUCH_MARK_SIZE;
                    }
                    fill_rect(left, top, TOUCH_MARK_SIZE, TOUCH_MARK_SIZE, blue);
                }
            } else if (previous.pressed) {
                ESP_LOGI(TAG, "Touch released");
            }
            previous = point;
        }
        vTaskDelay(pdMS_TO_TICKS(TOUCH_POLL_MS));
    }
}

// app_main() 是 ESP-IDF 应用入口。调用顺序就是上电后看到的测试顺序。
void app_main(void)
{
    ESP_LOGI(TAG, "LCD test, SPI mode 3 at %d Hz", LCD_SPI_HZ);
    init_lcd();
    print_lcd_id();

    // 先写好黑底，再打开背光。把这个顺序调换可能会看到初始化阶段的杂色。
    fill_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, black);
    gpio_set_level(LCD_BL, 1);

    // 练习修改程序时，可以把下面的 600 改为 1200，观察纯色的停留时间。
    const rgb_t colors[] = {red, green, blue, white, black};
    for (size_t i = 0; i < sizeof(colors) / sizeof(colors[0]); i++) {
        fill_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, colors[i]);
        vTaskDelay(pdMS_TO_TICKS(600));
    }

    // 白边框用来核对屏幕范围，红绿蓝色条用来核对颜色顺序。
    fill_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, white);
    fill_rect(4, 4, LCD_WIDTH - 8, LCD_HEIGHT - 8, black);
    fill_rect(16, 40, 96, 160, red);
    fill_rect(112, 40, 96, 160, green);
    fill_rect(208, 40, 96, 160, blue);

    // 背光关约 0.8 秒再打开。图案存于 LCD，背光重新点亮后会再次看到它。
    vTaskDelay(pdMS_TO_TICKS(1000));
    gpio_set_level(LCD_BL, 0);
    vTaskDelay(pdMS_TO_TICKS(800));
    gpio_set_level(LCD_BL, 1);
    ESP_LOGI(TAG, "Display and backlight sequence complete");
    run_touch_test();
}
