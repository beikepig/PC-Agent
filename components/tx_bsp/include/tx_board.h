#ifndef TX_BOARD_H
#define TX_BOARD_H

// 发射器（TX）板级引脚与常量定义。
//
// 唯一权威来源：esp32-1.85b-hardware-io-and-clock.md（V1.13）§5.1「板级 IO 总表」
// 与 §6「共享 I2C 设备与地址口径」。本文件不得凭记忆或网页简化表改写；
// 任何引脚变更都必须先改硬件文档、再改本文件。
//
// 注意：GPIO26～GPIO32 为 SPI Flash/PSRAM 专用区域，GPIO33～GPIO37 在 Rev1.1
// IO 表中标为 Internal occupancy，均不在此处出现，也不得分配给业务。

#include "driver/gpio.h"
#include "soc/gpio_num.h"

#ifdef __cplusplus
extern "C" {
#endif

// --- 用户输入 ---------------------------------------------------------------
// BOOT 键：上拉、按下为低；同时是下载 Strapping 引脚，复位时必须保留下载功能。
// 低功耗文档 §9.2 要求：从 Deep-sleep 用 BOOT 唤醒时，若唤醒复位瞬间仍按住，
// 有进入 ROM 下载模式的风险，因此 GPIO0 的 Deep-sleep 唤醒能力在实板验证前
// 不得作为默认可用路径（§9.1 建议 Light-sleep 优先）。
#define TX_GPIO_BOOT            GPIO_NUM_0
// 触摸中断：CST816S INT。属 RTC GPIO 范围（GPIO0～GPIO21），可用于 ext0/ext1
// 深睡唤醒；但待机扫描能力、IRQ 极性与休眠功耗按低功耗文档 §4.3 仍待实测。
#define TX_GPIO_TP_INT          GPIO_NUM_4
// 触摸复位：CST816S RST，低有效。
#define TX_GPIO_TP_RST          GPIO_NUM_1
// QMI8658 INT1：经 R51 0Ω 从 EXT 区域引出。空中鼠标首版只用 I2C 定时采样，
// INT1 保持关闭；运动中断/唤醒仅在复用核对与实测后启用（硬件文档 §5.2 末条）。
#define TX_GPIO_IMU_INT1        GPIO_NUM_8
// PCF85063 RTC 中断：首版业务未使用，保留、不注册中断。
#define TX_GPIO_RTC_INT         GPIO_NUM_6

// --- 显示（ST77916，QSPI 接口）---------------------------------------------
#define TX_GPIO_LCD_RST         GPIO_NUM_3   // 兼具 Strapping 属性，不得随意翻转
#define TX_GPIO_LCD_CS          GPIO_NUM_21
#define TX_GPIO_LCD_SCK         GPIO_NUM_40  // LCD_PCLK
#define TX_GPIO_LCD_D0          GPIO_NUM_46  // 兼具 Strapping 属性
#define TX_GPIO_LCD_D1          GPIO_NUM_45  // 兼具 Strapping 属性
#define TX_GPIO_LCD_D2          GPIO_NUM_42
#define TX_GPIO_LCD_D3          GPIO_NUM_41
#define TX_GPIO_LCD_TE          GPIO_NUM_18  // Tearing Effect，首版不使用
// 背光：LEDC PWM。频率与分辨率取官方 BSP 口径 5 kHz / 10-bit（低功耗文档 §10.1
// 只规定「息屏时完全关闭」「黑色画面不能替代关背光」，未给亮度档位映射，
// 故映射表由本文件的 TX_BACKLIGHT_* 常量承载，属可调参数而非文档冻结值）。
#define TX_GPIO_LCD_BL          GPIO_NUM_5
#define TX_BACKLIGHT_PWM_HZ     5000
#define TX_BACKLIGHT_PWM_BITS   10
#define TX_BACKLIGHT_DUTY_MAX   ((1u << TX_BACKLIGHT_PWM_BITS) - 1u)
// 背光极性。硬件文档 §5.1 规定 GPIO5「安全默认低电平 = 背光关闭」，即高电平点亮
// （高有效），故默认 0。若实板实测与文档相反（低电平点亮），只需把本宏改成 1，
// tx_bsp_display.c 的换算逻辑不变；极性属板级事实，必须由实测确认后再定稿。
#define TX_BACKLIGHT_ACTIVE_LOW 0

// --- 音频（ES7210 录音 / ES8311 播放，I2S 总线）----------------------------
#define TX_GPIO_I2S_MCLK        GPIO_NUM_2
#define TX_GPIO_I2S_BCLK        GPIO_NUM_48
#define TX_GPIO_I2S_LRCK        GPIO_NUM_38
#define TX_GPIO_I2S_DIN         GPIO_NUM_39  // MIC_SD，接收 ES7210 PCM
#define TX_GPIO_I2S_DOUT        GPIO_NUM_47  // ES8311 播放，首版未启用
// 功放使能：NS4150B PA_CTRL。首版不播放，安全默认低电平（硬件文档 §5.1、
// 低功耗文档 §10.4）。
#define TX_GPIO_PA_CTRL         GPIO_NUM_9

// --- 共享 I2C 总线 ----------------------------------------------------------
#define TX_GPIO_I2C_SCL         GPIO_NUM_10
#define TX_GPIO_I2C_SDA         GPIO_NUM_11
#define TX_I2C_PORT             I2C_NUM_0
#define TX_I2C_FREQ_HZ          400000  // 官方 BSP 默认 400 kHz

// I2C 器件 7-bit 地址（硬件文档 §6 统一口径；括号内为对应 8-bit 写地址）。
#define TX_I2C_ADDR_CST816S     0x15    // 0x2A 触摸
#define TX_I2C_ADDR_ES8311      0x18    // 0x30 播放 Codec（首版不启用）
#define TX_I2C_ADDR_ES7210      0x40    // 0x80 录音 Codec
#define TX_I2C_ADDR_PCF85063    0x51    // 0xA2 RTC（首版不启用）
#define TX_I2C_ADDR_BQ27220     0x55    // 0xAA 电量计
#define TX_I2C_ADDR_QMI8658     0x6B    // 0xD6 六轴 IMU

// --- TF 卡：首版不挂载、不轮询、不输出 SD 时钟 ------------------------------
// GPIO12(SD_D2) GPIO13(SD_D3) GPIO14(SD_CMD) GPIO15(SD_CLK)
// GPIO16(SD_D0) GPIO17(SD_D1) 一律保留，不改作普通 IO。

// --- 调试串口 ---------------------------------------------------------------
#define TX_GPIO_U0TXD           GPIO_NUM_43  // Debug 构建日志 TX
#define TX_GPIO_U0RXD           GPIO_NUM_44
// GPIO19/GPIO20 为 Type-C 原生 USB（TX 侧仅作烧录与日志，业务不占用）。

// --- 音频链路参数（低功耗文档 §12：PTT 流为 16 kHz / S16LE / 单声道）--------
#define TX_AUDIO_SAMPLE_RATE    16000
#define TX_AUDIO_BITS           16
#define TX_AUDIO_CHANNELS       1
// 每帧 5 ms = 80 samples = 160 B PCM；空中音频负载 164 B（含 4 B 头）。
#define TX_AUDIO_FRAME_MS       5
#define TX_AUDIO_FRAME_SAMPLES  (TX_AUDIO_SAMPLE_RATE * TX_AUDIO_FRAME_MS / 1000)
#define TX_AUDIO_FRAME_BYTES    (TX_AUDIO_FRAME_SAMPLES * TX_AUDIO_BITS / 8)

// --- 无线参数（低功耗文档 §4.2）--------------------------------------------
#define TX_HEARTBEAT_PERIOD_MS      500   // TX 发送心跳周期，首版固定、不动态协商
#define RX_HEARTBEAT_PERIOD_MS      1000  // RX→TX 方向独立参数
#define TX_LINK_LOSS_TIMEOUT_MS     3000  // TX 判 RX 失联
#define TX_PTT_AUDIO_WATCHDOG_MS    800   // PTT 音频看门狗

#ifdef __cplusplus
}
#endif

#endif  // TX_BOARD_H
