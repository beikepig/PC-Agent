/*
 * TX 发射器主程序：ESP-NOW 业务链路 + 触摸/空中鼠标 + PTT 音频 + 低功耗。
 *
 * 分工（详设 V2.7 §4.1）：
 *   纯 C 组件 tx_core（tx_link / tx_pair / tx_bond / tx_input / tx_audio /
 *   tx_power / tx_common）承载全部协议与业务状态机，可在主机侧测试；
 *   本文件是 glue，只负责 ESP-IDF 侧的 Wi-Fi/ESP-NOW、I2C、GPIO、NVS、
 *   esp_pm/esp_sleep，并把纯 C 模块产出的副作用计划落到硬件。
 *
 * 安全默认：上电即把 PA_CTRL 置低、背光关闭，链路未 READY 前不发业务包。
 */

#include "tx_board.h"
#include "tx_bsp_audio.h"
#include "tx_bsp_display.h"
#include "tx_ui_simple.h"
#include "tx_common.h"
#include "tx_bond.h"
#include "tx_link.h"
#include "tx_pair.h"
#include "tx_input.h"
#include "tx_audio.h"
#include "tx_power.h"
#include "boot_gesture.h"
#include "poc_diag.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

#define TX_TICK_PERIOD_MS 5u
#define TX_FIRMWARE_VERSION 0x00010000u
#define TX_NVS_NAMESPACE "tx_bond"
#define TX_NVS_KEY_RECORD0 "rec0"
#define TX_NVS_KEY_RECORD1 "rec1"
#define TX_NVS_KEY_JOURNAL "jrnl"
/* §CRC-R3：safe_recovery 是**独立 NV 键**的持久化标志，不得与 Bond 记录或
 * journal 同键存放；重启、超时、心跳恢复一律不得清零，唯一清除路径是
 * 上位机 CDC PAIR 的显式重新配对授权。 */
#define TX_NVS_KEY_SAFE_RECOVERY "srec"

/* 大对象一律静态分配，避免 app_main 启动栈溢出。 */
static tx_bond_t s_bond;
static tx_link_t s_link;
static tx_pair_t s_pair;
static tx_input_t s_input;
static tx_audio_t s_audio;
static bool s_ptt_accepted_logged;
static tx_power_t s_power;
static tx_outbox_t s_outbox;
static boot_gesture_t s_boot_gesture;

/* 换绑请求遇 TX 两个 Bond 槽位均被占用（active + 待 J3 清理的 backup）时，
 * 暂存请求：T_TX_PURGE_DELAY 到期 J3 释放槽位后自动开始配对，避免用户在
 * 刚配对成功后 9 s 内再次点 PAIR 直接报 ERR:16（NVS_FAIL）。 */
static bool s_pair_deferred;
static uint32_t s_pair_deferred_ms;
/* 已向 RX 下发 set_target_app 的 link_session_id：新会话（重连/配对/对端重启）
 * 必须重发一次，才能让 RX 的 HID 目标应用策略与 PTT 语音快捷键保持生效。 */
static uint32_t s_target_app_session;
/* 首版默认目标应用为 WorkBuddy、平台 Windows（左 Alt 长按开始/松开结束）。 */
#define TX_DEFAULT_TARGET_APP AGENT_TARGET_WORKBUDDY
#define TX_DEFAULT_TARGET_PLATFORM AGENT_PLATFORM_WINDOWS
/* 等待 J3 清理备份槽位的上界：T_TX_PURGE_DELAY(9 s) + 余量；超时后按
 * 普通路径启动配对，由状态机给出真实失败原因而不是无限等待。 */
#define TX_PAIR_DEFER_TIMEOUT_MS 15000u

/*
 * tx_core 产出的副作用计划（NVS / esp_now peer / 信道）。
 * 纯逻辑模块只写这个结构，所有 ESP-IDF 副作用一律由 tx_apply_op_plan() 执行。
 * 旧实现把它整个省掉、给 tx_pair_tick / tx_link_tick / tx_pair_handle_* 全传
 * NULL，等于把 T3 写 PENDING、T4 确定性换钥、T7 兜底、T9 回滚的全部落盘与
 * peer 副作用静默丢弃 —— 配对流程在实板上根本不可能成功。
 */
static tx_op_plan_t s_plan;

/* apply_ops_result 可能再产出下一段计划（PEER_RECOVERY / 重启无线栈 / 回滚），
 * 用有界循环串起来；上界只用于防御互相触发，正常事务链最多 3 段。 */
#define TX_OP_APPLY_DEPTH 8

/* 源 MAC 信任门丢弃计数（观测用，不进任何日志正文）。 */
static uint32_t s_untrusted_drop_count;

static void tx_apply_op_plan(tx_op_plan_t *plan);

static uint8_t s_self_mac[AGENT_PROTOCOL_MAC_SIZE];
static bool s_wireless_ready = false;
static bool s_wifi_mutex_held = false; /* bond_journal_mutex 的 glue 对等物 */

/* ---------------- 时间与随机源（tx_hooks_t） ---------------- */

static uint32_t tx_hook_now_ms(void *user)
{
    (void)user;
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static uint32_t tx_diag_age_ms(uint32_t now_ms, uint32_t since_ms)
{
    uint32_t age = tx_elapsed_ms(now_ms, since_ms);
    /* 收包回调可能晚于主循环 now 取样；诊断也不能把该竞争打印成超大年龄。 */
    return age < UINT32_MAX / 2u ? age : 0u;
}

static uint32_t tx_hook_random32(void *user)
{
    (void)user;
    return esp_random();
}

static void tx_hook_fill_random(void *user, uint8_t *buffer, size_t size)
{
    (void)user;
    if (buffer == NULL) {
        return;
    }
    esp_fill_random(buffer, size);
}

static const tx_hooks_t s_hooks = {
    .now_ms = tx_hook_now_ms,
    .random32 = tx_hook_random32,
    .fill_random = tx_hook_fill_random,
    .user = NULL,
};

/* ---------------- 安全默认 GPIO ---------------- */

static void tx_safe_gpio_init(void)
{
    /* BOOT 键：上拉、按下为低。GPIO0 同时是下载 Strapping 引脚，
     * 复位时必须保留下载功能，因此只配为输入上拉，不做输出。 */
    gpio_config_t input_config = {
        .pin_bit_mask = 1ULL << TX_GPIO_BOOT,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&input_config));

    /* 功放使能：首版不播放，安全默认低电平。背光同理先关闭。 */
    gpio_config_t output_config = {
        .pin_bit_mask = (1ULL << TX_GPIO_PA_CTRL) | (1ULL << TX_GPIO_LCD_BL),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&output_config));
    ESP_ERROR_CHECK(gpio_set_level(TX_GPIO_PA_CTRL, 0));
    ESP_ERROR_CHECK(gpio_set_level(TX_GPIO_LCD_BL, 0));

    /* 触摸复位：与同板正常 esp_lcd_touch_cst816s 驱动完全一致，低/高各
     * 保持 200 ms。旧 5/50 ms 虽然能让 I2C 应答，但未覆盖官方初始化时序，
     * 不能把“probe OK”当作触摸检测已经完成初始化。 */
    gpio_set_direction(TX_GPIO_TP_RST, GPIO_MODE_OUTPUT);
    ESP_ERROR_CHECK(gpio_set_level(TX_GPIO_TP_RST, 0));
    vTaskDelay(pdMS_TO_TICKS(200));
    ESP_ERROR_CHECK(gpio_set_level(TX_GPIO_TP_RST, 1));
    vTaskDelay(pdMS_TO_TICKS(200));

    /* 轮询模式不注册 ISR，但把 INT 配为输入以便观测真实触摸活动；
     * 与正常驱动一致不额外启用内部上下拉。 */
    gpio_config_t touch_int_config = {
        .pin_bit_mask = 1ULL << TX_GPIO_TP_INT,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&touch_int_config));
}

/* ---------------- I2C 与触摸 ---------------- */

/*
 * I2C 使用 ESP-IDF v5.5 的新版 i2c_master 总线 API。
 * 旧版 driver/i2c.h（i2c_param_config / i2c_driver_install /
 * i2c_master_write_read_device）在 v5.5.3 中已随 legacy 驱动移除，
 * 这里不得再引用。设备句柄在总线建立后按 7-bit 地址逐个注册。
 */
static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_touch_dev = NULL;

#define TX_TOUCH_DATA_START_REG 0x02u
#define TX_TOUCH_CHIP_ID_REG 0xA7u
/* esp_lcd_touch_cst816s 的 data_t 恰好为 5 字节；坐标只使用这五字节，
 * 不多读未定义的第六字节。 */
#define TX_TOUCH_DATA_SIZE 5u

static esp_err_t tx_i2c_read(i2c_master_dev_handle_t dev, uint8_t reg,
                             uint8_t *data, size_t size);

/* 导出给 tx_bsp_display 里的触摸轮询复用同一条 I2C 总线。 */
i2c_master_bus_handle_t tx_i2c_bus_handle(void)
{
    return s_i2c_bus;
}

/* CST816S 空闲约 2 s 后可进入自动休眠并 NACK 轮询。与同板正常 BSP
 * 一致，唤醒后写 0xFE=0x07 禁止自动休眠；失败只影响触摸，不阻断主程序。 */
static esp_err_t tx_touch_disable_auto_sleep(void)
{
    const uint8_t command[] = {0xFEu, 0x07u};
    if (s_touch_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return i2c_master_transmit(s_touch_dev, command, sizeof(command), 100);
}

static void tx_i2c_init(void)
{
    i2c_master_bus_config_t bus_config;
    memset(&bus_config, 0, sizeof(bus_config));
    bus_config.i2c_port = TX_I2C_PORT;
    bus_config.sda_io_num = TX_GPIO_I2C_SDA;
    bus_config.scl_io_num = TX_GPIO_I2C_SCL;
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.flags.enable_internal_pullup = true;
    if (i2c_new_master_bus(&bus_config, &s_i2c_bus) != ESP_OK) {
        ESP_LOGE("tx_i2c", "new master bus failed");
        return;
    }

    i2c_device_config_t touch_config;
    memset(&touch_config, 0, sizeof(touch_config));
    touch_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    touch_config.device_address = TX_I2C_ADDR_CST816S;
    touch_config.scl_speed_hz = TX_I2C_FREQ_HZ;
    if (i2c_master_bus_add_device(s_i2c_bus, &touch_config, &s_touch_dev) !=
        ESP_OK) {
        ESP_LOGE("tx_i2c", "add CST816S failed");
        return;
    }

    /* 与参考 esp_lcd_touch_cst816s 初始化顺序一致：复位后先读 ChipID，
     * 再禁用自动休眠。部分兼容器件不支持 ID 读取，因此失败只记录证据，
     * 不据此中止整个触摸初始化，更不能用 probe OK 代替 ChipID 结果。 */
    uint8_t chip_id = 0u;
    esp_err_t chip_id_err =
        tx_i2c_read(s_touch_dev, TX_TOUCH_CHIP_ID_REG, &chip_id, 1u);
    if (chip_id_err == ESP_OK) {
        ESP_LOGI("tx_touch", "CST816S ChipID(0xA7)=0x%02X (%u)", chip_id,
                 (unsigned)chip_id);
    } else {
        ESP_LOGW("tx_touch", "read ChipID(0xA7) failed: %s",
                 esp_err_to_name(chip_id_err));
    }

    esp_err_t touch_sleep_err = tx_touch_disable_auto_sleep();
    if (touch_sleep_err == ESP_OK) {
        ESP_LOGI("tx_touch", "CST816S auto-sleep disabled");
    } else {
        ESP_LOGW("tx_touch", "disable auto-sleep failed: %s",
                 esp_err_to_name(touch_sleep_err));
    }
    ESP_LOGI("tx_i2c", "bus ready scl=%d sda=%d", TX_GPIO_I2C_SCL,
             TX_GPIO_I2C_SDA);

    /* 上电扫描共享 I2C 总线上的全部已登记器件，确认哪些实际在位。
     * 这一步是实板 POC 的必要证据：文档只给了地址口径，未给在位实测值。 */
    static const struct {
        uint8_t addr;
        const char *name;
    } devices[] = {
        {TX_I2C_ADDR_CST816S, "CST816S"},
        {TX_I2C_ADDR_ES8311, "ES8311"},
        {TX_I2C_ADDR_ES7210, "ES7210"},
        {TX_I2C_ADDR_PCF85063, "PCF85063"},
        {TX_I2C_ADDR_BQ27220, "BQ27220"},
        {TX_I2C_ADDR_QMI8658, "QMI8658"},
    };
    for (size_t i = 0; i < sizeof(devices) / sizeof(devices[0]); ++i) {
        esp_err_t probe = i2c_master_probe(s_i2c_bus, devices[i].addr, 50);
        ESP_LOGI("tx_i2c", "probe %s(0x%02X): %s", devices[i].name,
                 devices[i].addr, esp_err_to_name(probe));
    }
}

static esp_err_t tx_i2c_read(i2c_master_dev_handle_t dev, uint8_t reg,
                             uint8_t *data, size_t size)
{
    if (dev == NULL || data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    /* 与同板正常 BSP 一致使用 100 ms 有限超时；20 ms 在本机总线上
     * 已实测出现周期性 transaction timeout。绝不允许 -1 无限等待。 */
    return i2c_master_transmit_receive(dev, &reg, 1, data, size, 100);
}

/*
 * 读 CST816S 触摸坐标。寄存器 0x02 起：手指数量、X 高 4 位/事件、X 低 8 位、
 * Y 高 4 位、Y 低 8 位。触摸几何归一化（360×360）由 tx_input 负责，
 * 这里只做原始坐标读取与面板范围限幅。
 */
/* 触摸读取失败退避：I2C 事务超时最坏阻塞 100 ms，若每个 5 ms tick 都读，
 * 主循环会被拖垮并刷爆日志（详设 §7.1 的实时性要求）。因此失败后
 * 静默退避，不再逐次报错。 */
static uint32_t s_touch_backoff_until_ms = 0u;
static bool s_touch_fault_logged = false;
static uint8_t s_touch_last_td_status = 0xFFu;
static uint8_t s_touch_last_event = 0xFFu;
static int s_touch_last_int_level = -1;
static uint32_t s_touch_read_ok_count = 0u;
static uint32_t s_touch_read_fail_count = 0u;

static bool tx_touch_read(int16_t *x, int16_t *y, bool *pressed)
{
    uint8_t buffer[TX_TOUCH_DATA_SIZE];
    if (x == NULL || y == NULL || pressed == NULL) {
        return false;
    }
    uint32_t now = tx_hook_now_ms(NULL);
    if (s_touch_backoff_until_ms != 0u &&
        tx_elapsed_ms(now, s_touch_backoff_until_ms) >= UINT32_MAX / 2u) {
        return false; /* 仍在退避窗口内 */
    }
    esp_err_t read_err = tx_i2c_read(s_touch_dev, TX_TOUCH_DATA_START_REG,
                                     buffer, sizeof(buffer));
    if (read_err != ESP_OK) {
        /* 失败：退避 1000 ms 后再试，只记一次日志，但保留首个具体错误。 */
        s_touch_read_fail_count++;
        s_touch_backoff_until_ms = now + 1000u;
        if (!s_touch_fault_logged) {
            ESP_LOGW("tx_touch", "CST816S read failed: %s; backing off",
                     esp_err_to_name(read_err));
            s_touch_fault_logged = true;
        }
        return false;
    }
    s_touch_read_ok_count++;
    if (s_touch_fault_logged) {
        esp_err_t sleep_err = tx_touch_disable_auto_sleep();
        ESP_LOGI("tx_touch", "CST816S recovered; auto-sleep disable: %s",
                 esp_err_to_name(sleep_err));
        s_touch_fault_logged = false;
    }
    s_touch_backoff_until_ms = 0u;
    uint8_t fingers = buffer[0] & 0x0Fu;
    *pressed = (fingers != 0u);
    int32_t raw_x = (int32_t)(((buffer[1] & 0x0Fu) << 8) | buffer[2]);
    int32_t raw_y = (int32_t)(((buffer[3] & 0x0Fu) << 8) | buffer[4]);

    /* 只在 TD_STATUS、触摸事件或 INT 电平变化时记录，既不刷日志，又能区分
     * “I2C 一直无触摸上报”和“已上报但 UI 未命中”。坐标不属于敏感负载。 */
    uint8_t touch_event = buffer[1] & 0xF0u;
    int int_level = gpio_get_level(TX_GPIO_TP_INT);
    if (buffer[0] != s_touch_last_td_status ||
        touch_event != s_touch_last_event || int_level != s_touch_last_int_level) {
        ESP_LOGI("tx_touch",
                 "raw td=0x%02X event=0x%02X int=%d x=%ld y=%ld",
                 buffer[0], touch_event, int_level, (long)raw_x, (long)raw_y);
        s_touch_last_td_status = buffer[0];
        s_touch_last_event = touch_event;
        s_touch_last_int_level = int_level;
    }
    /* CST816S 原生分辨率与 360×360 面板的映射按官方 BSP 为等比缩放；
     * 这里直接按 360 面板坐标限幅，超出面板视为非功能区。 */
    if (raw_x < 0) {
        raw_x = 0;
    }
    if (raw_y < 0) {
        raw_y = 0;
    }
    if (raw_x > 359) {
        raw_x = 359;
    }
    if (raw_y > 359) {
        raw_y = 359;
    }
    *x = (int16_t)raw_x;
    *y = (int16_t)raw_y;
    return true;
}

/* ---------------- NVS：Bond 记录与 journal 落盘 ---------------- */

static nvs_handle_t s_nvs = 0;

/* 写单个 Bond 记录 blob。**必须**把错误返回给调用方：旧实现只打日志就吞掉，
 * 于是 blob 写失败时计划仍报 all_ok，journal 与记录在 NVS 里彻底分叉，
 * 而 §6.9.1 要求「首失败即停 + 如实回报」。 */
static esp_err_t tx_nvs_save_record(const char *key,
                                    const tx_bond_record_t *record)
{
    if (s_nvs == 0 || key == NULL || record == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = nvs_set_blob(s_nvs, key, record, sizeof(*record));
    if (err != ESP_OK) {
        ESP_LOGE("tx_nvs", "write %s failed: %s", key, esp_err_to_name(err));
    }
    return err;
}

/* 从 NVS 读回 Bond 记录与 journal，供 tx_bond_load() 做 §CRC-R 恢复。 */
static void tx_nvs_load_all(void)
{
    size_t size;
    if (s_nvs == 0) {
        return;
    }
    size = sizeof(tx_bond_record_t);
    if (nvs_get_blob(s_nvs, TX_NVS_KEY_RECORD0, &s_bond.slots[0], &size) == ESP_OK) {
        s_bond.slots[0].present = true;
    }
    size = sizeof(tx_bond_record_t);
    if (nvs_get_blob(s_nvs, TX_NVS_KEY_RECORD1, &s_bond.slots[1], &size) == ESP_OK) {
        s_bond.slots[1].present = true;
    }
    size = sizeof(tx_bond_journal_t);
    if (nvs_get_blob(s_nvs, TX_NVS_KEY_JOURNAL, &s_bond.journal, &size) != ESP_OK) {
        memset(&s_bond.journal, 0, sizeof(s_bond.journal));
    }
    /* safe_recovery 独立读回：tx_bond_load() 明写「不得在此清零」，
     * 由本函数从独立键恢复，之后只允许 CDC PAIR 显式授权清除。 */
    uint8_t safe_recovery = 0u;
    if (nvs_get_u8(s_nvs, TX_NVS_KEY_SAFE_RECOVERY, &safe_recovery) == ESP_OK) {
        s_bond.safe_recovery = (safe_recovery != 0u);
    }
}

/*
 * 按世代定位槽位及其 NVS 键。
 * tx_bond 的槽位分配是「首个空槽，或当前 CANDIDATE/PENDING 槽」，索引随记录
 * 生命周期变化，因此 glue **不得**写死 slots[0]/slots[1] —— 旧实现把
 * WRITE_PENDING 恒写 rec0、MARK_DELETE_PENDING/ERASE_BACKUP 恒写 rec1，
 * 换绑场景下会把 PENDING 记录覆盖到 active 槽、把 active 槽误标待删。
 */
static tx_bond_record_t *tx_slot_by_generation(uint32_t generation)
{
    if (generation == 0u) {
        return NULL;
    }
    for (size_t i = 0; i < TX_BOND_SLOTS; ++i) {
        if (s_bond.slots[i].generation == generation) {
            return &s_bond.slots[i];
        }
    }
    return NULL;
}

static const char *tx_slot_key(const tx_bond_record_t *slot)
{
    if (slot == &s_bond.slots[0]) {
        return TX_NVS_KEY_RECORD0;
    }
    if (slot == &s_bond.slots[1]) {
        return TX_NVS_KEY_RECORD1;
    }
    return NULL;
}

/* 落盘单个槽位。记录级 CRC 与 erase_state/role 的封装一律由 tx_bond 负责，
 * glue 只搬运字节，避免两处各自拼 CRC 顺序造成分叉。 */
static esp_err_t tx_slot_save_by_generation(uint32_t generation)
{
    tx_bond_record_t *slot = tx_slot_by_generation(generation);
    const char *key;
    if (slot == NULL) {
        return ESP_OK; /* 该世代无槽位（已被回收）：无副作用可落盘 */
    }
    key = tx_slot_key(slot);
    if (key == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return tx_nvs_save_record(key, slot);
}

/* 落盘全部在用槽位（指针迁移后两个槽位的 role 都可能变化）。 */
static esp_err_t tx_slot_save_all(void)
{
    for (size_t i = 0; i < TX_BOND_SLOTS; ++i) {
        if (s_bond.slots[i].present) {
            esp_err_t err = tx_nvs_save_record(
                (i == 0u) ? TX_NVS_KEY_RECORD0 : TX_NVS_KEY_RECORD1,
                &s_bond.slots[i]);
            if (err != ESP_OK) {
                return err;
            }
        }
    }
    return ESP_OK;
}

/*
 * 物理回收槽位（§6.9.3.2 的删除步骤 ③）。
 * 先把 tx_bond 已置好 erase_state = ERASED 的记录落盘（步骤 ②，令 §6.9.1.6
 * 行 15 / P5 的「ERASED 但槽位仍残留可解析内容」在掉电后可判定），
 * 再擦除 NVS 键并清空内存槽位。nvs_erase_key() 对不存在的键返回
 * ESP_ERR_NVS_NOT_FOUND，那不是失败，必须吞掉，否则整个计划被判失败
 * 并触发 PEER_RECOVERY。
 */
static esp_err_t tx_slot_reclaim(uint32_t generation)
{
    tx_bond_record_t *slot = tx_slot_by_generation(generation);
    const char *key;
    esp_err_t err;

    if (slot == NULL) {
        return ESP_OK;
    }
    key = tx_slot_key(slot);
    if (key == NULL) {
        return ESP_OK;
    }
    err = tx_nvs_save_record(key, slot);
    if (err != ESP_OK) {
        return err; /* 步骤 ② 未落盘：不得继续回收，否则 ERASED 证据丢失 */
    }
    err = nvs_erase_key(s_nvs, key);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    }
    memset(slot, 0, sizeof(*slot));
    return err;
}

/* ---------------- ESP-NOW ---------------- */

/* 实板配对诊断只输出公共头、显式安全字段和状态名，绝不转储负载或 LMK。 */
static const char *tx_trace_pair_state_name(tx_pair_state_t state)
{
    switch (state) {
    case TX_PAIR_STATE_IDLE: return "IDLE";
    case TX_PAIR_STATE_REBIND_REQUEST: return "REBIND_REQUEST";
    case TX_PAIR_STATE_SCAN: return "SCAN";
    case TX_PAIR_STATE_AWAIT_CONFIRM: return "AWAIT_CONFIRM";
    case TX_PAIR_STATE_PREPARING_PEER: return "PREPARING_PEER";
    case TX_PAIR_STATE_REQUEST_SENT: return "REQUEST_SENT";
    case TX_PAIR_STATE_RESPONSE_OK: return "RESPONSE_OK";
    case TX_PAIR_STATE_COMMITTING: return "COMMITTING";
    case TX_PAIR_STATE_PEER_RECOVERY: return "PEER_RECOVERY";
    case TX_PAIR_STATE_PRECOMMIT_RECOVERY: return "PRECOMMIT_RECOVERY";
    case TX_PAIR_STATE_CONFIRMING: return "CONFIRMING";
    case TX_PAIR_STATE_WAIT_ACK: return "WAIT_ACK";
    case TX_PAIR_STATE_VERIFYING: return "VERIFYING";
    case TX_PAIR_STATE_FALLBACK_LINK: return "FALLBACK_LINK";
    case TX_PAIR_STATE_ROLLBACK: return "ROLLBACK";
    case TX_PAIR_STATE_ROLLBACK_RETRY: return "ROLLBACK_RETRY";
    case TX_PAIR_STATE_VERIFIED: return "VERIFIED";
    case TX_PAIR_STATE_FAILED: return "FAILED";
    case TX_PAIR_STATE_SAFE_RECOVERY: return "SAFE_RECOVERY";
    default: return "UNKNOWN";
    }
}

static bool tx_trace_message(uint8_t type)
{
    return type == AGENT_MSG_PAIR_ADVERTISE ||
           type == AGENT_MSG_PAIR_REQUEST ||
           type == AGENT_MSG_PAIR_RESPONSE ||
           type == AGENT_MSG_PAIR_CONFIRM ||
           type == AGENT_MSG_REBIND_REQUEST ||
           type == AGENT_MSG_LINK_REQUEST ||
           type == AGENT_MSG_LINK_ACK || type == AGENT_MSG_ACK;
}

static const char *tx_trace_message_name(uint8_t type)
{
    switch (type) {
    case AGENT_MSG_PAIR_ADVERTISE: return "PAIR_ADVERTISE";
    case AGENT_MSG_PAIR_REQUEST: return "PAIR_REQUEST";
    case AGENT_MSG_PAIR_RESPONSE: return "PAIR_RESPONSE";
    case AGENT_MSG_PAIR_CONFIRM: return "PAIR_CONFIRM";
    case AGENT_MSG_REBIND_REQUEST: return "REBIND_REQUEST";
    case AGENT_MSG_LINK_REQUEST: return "LINK_REQUEST";
    case AGENT_MSG_LINK_ACK: return "LINK_ACK";
    case AGENT_MSG_ACK: return "ACK";
    default: return "OTHER";
    }
}

static void tx_trace_packet(bool send, const uint8_t *data, size_t size,
                            esp_err_t send_err)
{
    agent_packet_header_t header;
    agent_payload_view_t view;
    if (agent_protocol_decode(data, size, &header, &view) != AGENT_PROTOCOL_OK) {
        ESP_LOGW("tx_trace", "%s decode_error len=%u", send ? "TX" : "RX",
                 (unsigned)size);
        return;
    }
    if (!tx_trace_message(header.message_type)) {
        return;
    }
    if (send) {
        ESP_LOGI("tx_trace", "TX %s seq=%lu ack=%lu flags=0x%04X session=%08lX len=%u rc=%s",
                 tx_trace_message_name(header.message_type),
                 (unsigned long)header.sequence, (unsigned long)header.ack,
                 (unsigned)header.flags, (unsigned long)header.session,
                 (unsigned)size, esp_err_to_name(send_err));
    } else {
        ESP_LOGI("tx_trace", "RX %s seq=%lu ack=%lu flags=0x%04X session=%08lX len=%u",
                 tx_trace_message_name(header.message_type),
                 (unsigned long)header.sequence, (unsigned long)header.ack,
                 (unsigned)header.flags, (unsigned long)header.session,
                 (unsigned)size);
    }

    /* 只解出诊断需要的非密钥字段；pair_response.lmk 永不打印。 */
    if (header.message_type == AGENT_MSG_PAIR_RESPONSE) {
        agent_pair_response_payload_t response;
        if (agent_protocol_decode_pair_response(view.data, view.length,
                                                &response) == AGENT_PROTOCOL_OK) {
            ESP_LOGI("tx_trace", "  response result=%u gen=%u channel=%u link_session=%08lX",
                     (unsigned)response.result, (unsigned)response.bond_generation,
                     (unsigned)response.channel,
                     (unsigned long)response.link_session_id);
        }
    } else if (header.message_type == AGENT_MSG_LINK_REQUEST) {
        agent_link_request_payload_t request;
        if (agent_protocol_decode_link_request(view.data, view.length,
                                               &request) == AGENT_PROTOCOL_OK) {
            ESP_LOGI("tx_trace", "  link_req gen=%u channel=%u link_session=%08lX",
                     (unsigned)request.bond_generation, (unsigned)request.channel,
                     (unsigned long)request.link_session_id);
        }
    } else if (header.message_type == AGENT_MSG_LINK_ACK) {
        agent_link_ack_payload_t ack;
        if (agent_protocol_decode_link_ack(view.data, view.length, &ack) ==
            AGENT_PROTOCOL_OK) {
            ESP_LOGI("tx_trace", "  link_ack result=%u gen=%u channel=%u link_session=%08lX",
                     (unsigned)ack.result, (unsigned)ack.bond_generation,
                     (unsigned)ack.channel, (unsigned long)ack.link_session_id);
        }
    } else if (header.message_type == AGENT_MSG_ACK) {
        agent_ack_payload_t ack;
        if (agent_protocol_decode_ack(view.data, view.length, &ack) ==
            AGENT_PROTOCOL_OK) {
            ESP_LOGI("tx_trace", "  ack original=%s original_seq=%lu result=%u gen=%u",
                     tx_trace_message_name(ack.original_message_type),
                     (unsigned long)ack.original_sequence, (unsigned)ack.result,
                     (unsigned)ack.generation);
        }
    }
}

static void tx_espnow_recv_cb(const esp_now_recv_info_t *info,
                              const uint8_t *data, int len)
{
    agent_packet_header_t header;
    agent_payload_view_t view;

    if (info == NULL || data == NULL || len <= 0) {
        return;
    }
    if (agent_protocol_decode(data, (size_t)len, &header, &view) !=
        AGENT_PROTOCOL_OK) {
        ESP_LOGW("tx_trace", "RX decode_error len=%d", len);
        return;
    }
    tx_trace_packet(false, data, (size_t)len, ESP_OK);
    poc_tx_on_recv_cb(info->src_addr, data, len, esp_log_timestamp());
#if CONFIG_APP_POC_DIAG
    /* POC-8 D_RB 故障注入：DROPACK ON 时丢弃 pair_confirm 的 ACK 与 LINK_ACK。 */
    if (poc_tx_should_drop_packet(data, (size_t)len)) {
        ESP_LOGW("poc_tx", "diag drop type=0x%02X seq=%lu",
                 (unsigned)header.message_type,
                 (unsigned long)header.sequence);
        return;
    }
#endif
    /* 各命令的负载按小端线序解到本地结构体，不能直接强转 payload 指针
     * （协议结构体含对齐填充，强转在 Xtensa 上不安全）。 */

    const uint8_t *src = info->src_addr;
    const uint8_t *active_mac = tx_bond_active_mac(&s_bond);
    /*
     * H10 源 MAC 信任门（协议 §4.2 / §6.9.1.3）。
     * 旧实现算完 trusted 就 (void)trusted 丢掉，等于门形同虚设：任何能发到
     * 本信道的设备都能驱动链路状态机、伪造 link_ack(ACCEPT) 提前置
     * bond_verified，甚至用 pair_response 把 Bond 指向攻击者。
     *
     * 判据：① 源 MAC == active_gen 记录的 MAC（已绑定对端，无条件可信）；
     *      ② 或正处于配对事务中且源 MAC == 本次事务锁定的 rx_mac（候选对端）。
     * 事务外一律不认候选 MAC，避免配对结束后旧候选继续可发言。
     * pair_advertise / pair_response 是配对**入口**，此刻对端 MAC 尚未锁定，
     * 不受本门约束；pair_response 另由 T1 ①（首个有效响应即锁定 rx_mac）
     * 与 tx_nonce 校验把关。
     */
    bool in_txn = (s_pair.state != TX_PAIR_STATE_IDLE &&
                   s_pair.state != TX_PAIR_STATE_FAILED &&
                   s_pair.state != TX_PAIR_STATE_SAFE_RECOVERY);
    bool trusted =
        (active_mac != NULL &&
         tx_secure_equal(src, active_mac, AGENT_PROTOCOL_MAC_SIZE)) ||
        (in_txn && s_pair.rx_mac_valid &&
         tx_secure_equal(src, s_pair.rx_mac, AGENT_PROTOCOL_MAC_SIZE));

    switch (header.message_type) {
    case AGENT_MSG_LINK_ACK: {
        agent_link_ack_payload_t ack;
        if (!trusted) {
            s_untrusted_drop_count++;
            break;
        }
        if (agent_protocol_decode_link_ack(view.data, view.length, &ack) !=
            AGENT_PROTOCOL_OK) {
            break;
        }
        /*
         * H11：link_ack 必须**先**交 tx_pair（T7 兜底、T8 验证、T9 回滚的世代
         * 判定全在那里），再交 tx_link 推进链路状态机。旧实现用 if/else 二选一：
         * 配对态下 tx_link 收不到 ack，链路永远停在 LINK_REQUEST 重发；
         * 非配对态下 tx_pair 收不到 ack，T8 的 bond_verified 永远置不上。
         * 二者不是互斥关系。只有当 tx_pair 把状态推进到回滚/失败/安全恢复时
         * 才不再喂 tx_link —— 那说明这个 ack 是世代不符的坏消息，
         * 不得再被当成建链成功去推 READY。
         */
        s_plan.count = 0u;
        tx_pair_handle_link_ack(&s_pair, &s_bond, &s_link, &header, &ack,
                                &s_outbox, &s_plan);
        tx_apply_op_plan(&s_plan);
        bool ack_restores_old_link =
            s_pair.state == TX_PAIR_STATE_FAILED &&
            ack.result == AGENT_RESULT_ACCEPT &&
            tx_bond_active_generation(&s_bond) != 0u &&
            ack.bond_generation == tx_bond_active_generation(&s_bond);
        if (s_pair.state != TX_PAIR_STATE_ROLLBACK &&
            s_pair.state != TX_PAIR_STATE_SAFE_RECOVERY &&
            (s_pair.state != TX_PAIR_STATE_FAILED || ack_restores_old_link)) {
            s_plan.count = 0u;
            tx_link_handle_link_ack(&s_link, &header, &ack, &s_outbox, &s_plan);
            tx_apply_op_plan(&s_plan);
        }
        break;
    }

    case AGENT_MSG_ACK: {
        agent_ack_payload_t ack;
        if (!trusted) {
            s_untrusted_drop_count++;
            break;
        }
        if (agent_protocol_decode_ack(view.data, view.length, &ack) !=
            AGENT_PROTOCOL_OK) {
            break;
        }
        s_plan.count = 0u;
        tx_pair_handle_ack(&s_pair, &s_bond, &s_link, &header, &ack, &s_outbox,
                           &s_plan);
        tx_apply_op_plan(&s_plan);
        tx_link_handle_ack(&s_link, &header, &ack);
        /* 空中鼠标 ACTIVATE 的接受 ACK 才开放 epoch 门控。 */
        if (ack.original_message_type == AGENT_MSG_AIR_MOTION_CONTROL) {
            tx_input_notify_activate_ack(&s_input, ack.original_sequence,
                                         ack.result == AGENT_RESULT_ACCEPT);
        }
        break;
    }

    case AGENT_MSG_PAIR_ADVERTISE: {
        agent_pair_advertise_payload_t adv;
        if (agent_protocol_decode_pair_advertise(view.data, view.length, &adv) !=
            AGENT_PROTOCOL_OK) {
            break;
        }
        s_plan.count = 0u;
        tx_pair_handle_advertise(&s_pair, &s_bond, &s_link, &header, &adv,
                                 &s_outbox);
        tx_apply_op_plan(&s_plan);
        break;
    }

    case AGENT_MSG_PAIR_RESPONSE: {
        agent_pair_response_payload_t response;
        if (agent_protocol_decode_pair_response(view.data, view.length,
                                                &response) != AGENT_PROTOCOL_OK) {
            break;
        }
        s_plan.count = 0u;
        tx_pair_handle_response(&s_pair, &s_bond, &s_link, &header, &response,
                                src, &s_outbox, &s_plan);
        tx_apply_op_plan(&s_plan);
        break;
    }

    case AGENT_MSG_HEARTBEAT: {
        agent_heartbeat_payload_t hb;
        if (!trusted) {
            s_untrusted_drop_count++;
            break;
        }
        if (agent_protocol_decode_heartbeat(view.data, view.length, &hb) !=
            AGENT_PROTOCOL_OK) {
            break;
        }
        tx_link_handle_heartbeat(&s_link, &header, &hb);
        break;
    }

    case AGENT_MSG_STATUS: {
        agent_status_payload_t status;
        if (!trusted) {
            s_untrusted_drop_count++;
            break;
        }
        if (agent_protocol_decode_status(view.data, view.length, &status) !=
            AGENT_PROTOCOL_OK) {
            break;
        }
        tx_link_handle_status(&s_link, &header, &status);
        break;
    }

    default:
        break;
    }
}

static void tx_espnow_send_cb(const esp_now_send_info_t *info,
                              esp_now_send_status_t status)
{
    (void)info;
    if (status != ESP_NOW_SEND_SUCCESS) {
        s_link.tx_fail_count++;
    }
    poc_tx_on_send_cb(status == ESP_NOW_SEND_SUCCESS, esp_log_timestamp());
}

static bool tx_espnow_send(const tx_outbox_entry_t *entry)
{
    const uint8_t *peer;
    bool pair_target = false;

    if (entry == NULL || entry->size == 0u) {
        return false;
    }

    switch (s_pair.state) {
    case TX_PAIR_STATE_REQUEST_SENT:
    case TX_PAIR_STATE_RESPONSE_OK:
    case TX_PAIR_STATE_COMMITTING:
    case TX_PAIR_STATE_PEER_RECOVERY:
    case TX_PAIR_STATE_CONFIRMING:
    case TX_PAIR_STATE_WAIT_ACK:
    case TX_PAIR_STATE_VERIFYING:
    case TX_PAIR_STATE_FALLBACK_LINK:
        pair_target = s_pair.rx_mac_valid;
        break;
    default:
        break;
    }

    if (entry->message_type == AGENT_MSG_PAIR_REQUEST) {
        /* 明文 peer 只能由 PREPARING_PEER 的有序计划安装。这里绝不自动
         * 添加 peer，更不允许旧 active LMK 隐式加密 PAIR_REQUEST。 */
        if (!s_pair.rx_mac_valid) {
            return false;
        }
        peer = s_pair.rx_mac;
        esp_now_peer_info_t current;
        memset(&current, 0, sizeof(current));
        if (esp_now_get_peer(peer, &current) != ESP_OK || current.encrypt) {
            ESP_LOGE("tx_pair", "PAIR_REQUEST blocked: plaintext peer required");
            return false;
        }
    } else if (pair_target) {
        /* 换到不同 MAC 的候选时，PAIR_CONFIRM/首次验证也必须发候选，
         * 不能默认退回旧 active MAC。候选 peer 同样只由 op 计划管理。 */
        peer = s_pair.rx_mac;
        if (!esp_now_is_peer_exist(peer)) {
            return false;
        }
    } else {
        peer = tx_bond_active_mac(&s_bond);
        if (peer == NULL) {
            static const uint8_t broadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF,
                                                 0xFF, 0xFF};
            peer = broadcast;
        }
        if (!esp_now_is_peer_exist(peer)) {
            esp_now_peer_info_t info;
            memset(&info, 0, sizeof(info));
            memcpy(info.peer_addr, peer, AGENT_PROTOCOL_MAC_SIZE);
            info.channel = s_link.channel;
            info.ifidx = WIFI_IF_STA;
            const uint8_t *lmk = tx_bond_active_lmk(&s_bond);
            if (lmk != NULL &&
                !tx_secure_equal(peer,
                                 (const uint8_t *)"\xFF\xFF\xFF\xFF\xFF\xFF",
                                 AGENT_PROTOCOL_MAC_SIZE)) {
                info.encrypt = true;
                memcpy(info.lmk, lmk, AGENT_PROTOCOL_LMK_SIZE);
            }
            if (esp_now_add_peer(&info) != ESP_OK) {
                return false;
            }
        }
    }
    esp_err_t send_err = esp_now_send(peer, entry->packet, entry->size);
    tx_trace_packet(true, entry->packet, entry->size, send_err);
    return send_err == ESP_OK;
}

/*
 * 执行 tx_core 产出的副作用计划（NVS / esp_now peer / 信道）。
 * 顺序执行、**首失败即停**、不回滚已成功的副作用（协议 §6.9.1），随后无条件
 * 回报 tx_op_result_t；回报可能再产出下一段计划（PEER_RECOVERY / 重启无线栈 /
 * J2·J4 回滚），故用有界循环串起来。
 *
 * 注意：调用方**不得**在推进 tx_core 之前忘记清 s_plan.count ——
 * tx_link_start() 只追加不清空（同一事务的多步计划必须在一次调用里累积），
 * 残留计数会让下一轮 tick 的计划溢出 TX_MAX_OPS。
 */
static void tx_apply_op_plan(tx_op_plan_t *plan)
{
    if (plan == NULL) {
        return;
    }

    for (int depth = 0; depth < TX_OP_APPLY_DEPTH; ++depth) {
        bool all_ok = true;
        tx_op_t failed_op = TX_OP_NONE;
        int failed_err = 0;

        for (size_t i = 0; i < plan->count; ++i) {
            const tx_op_plan_entry_t *op = &plan->entries[i];
            esp_err_t err = ESP_OK;
            uint64_t poc_t0 = esp_timer_get_time();

            switch (op->op) {
            case TX_OP_NVS_WRITE_PENDING:
                err = tx_slot_save_by_generation(op->generation);
                break;
            case TX_OP_NVS_WRITE_JOURNAL:
                err = nvs_set_blob(s_nvs, TX_NVS_KEY_JOURNAL, &s_bond.journal,
                                   sizeof(s_bond.journal));
                break;
            case TX_OP_NVS_COMMIT:
                err = nvs_commit(s_nvs);
                break;
            case TX_OP_NVS_CLEAR_JOURNAL:
                /* 只清内存 journal 并写入空 blob；本步**不得单独 commit**，
                 * 必须靠紧随其后的 TX_OP_NVS_COMMIT 与槽位推进原子落盘
                 * （协议 V2.2 裁定 1 / V2.3 裁定 1）。 */
                memset(&s_bond.journal, 0, sizeof(s_bond.journal));
                err = nvs_set_blob(s_nvs, TX_NVS_KEY_JOURNAL, &s_bond.journal,
                                   sizeof(s_bond.journal));
                break;
            case TX_OP_NVS_PROMOTE_ACTIVE:
                /* 指针迁移会同时改写两个槽位的 role（新代升 ACTIVE_UNVERIFIED、
                 * 旧代降 ROLLBACK_BACKUP），因此两个槽位都要落盘。 */
                err = tx_slot_save_all();
                break;
            case TX_OP_NVS_MARK_DELETE_PENDING:
                /*
                 * I7 第一阶段：erase_state → DELETE_PENDING 的内存改写与 CRC
                 * 重新封装已由 tx_bond 在 txn_begin(J3) 里完成，glue 只落盘。
                 * **不得**在此物理擦除 —— 那是 S3 的 TX_OP_NVS_ERASE_BACKUP。
                 * 旧实现把两步折叠成同一个 nvs_erase_key()，等于跳过了
                 * 「唯一可用的记录级硬证据」，掉电后 §6.9.1.6 行 11/ST-6
                 * 再也无法判定，且 nvs_erase_key() 对不存在的键返回
                 * ESP_ERR_NVS_NOT_FOUND，会把整个计划判成失败。
                 */
                err = tx_slot_save_by_generation(op->generation);
                break;
            case TX_OP_NVS_ERASE_BACKUP:
                /* I7 第二阶段（J2 S5 / J3 S3 / J4 S3）：擦除 source_gen 记录并
                 * 物理回收槽位。tx_bond 已置好 erase_state = ERASED 与重算的
                 * 记录级 CRC，tx_slot_reclaim() 先把它落盘再擦键。 */
                err = tx_slot_reclaim(op->generation);
                break;
            case TX_OP_ESPNOW_DEL_PEER:
                if (esp_now_is_peer_exist(op->mac)) {
                    err = esp_now_del_peer(op->mac);
                }
                break;
            case TX_OP_ESPNOW_ADD_PEER: {
                esp_now_peer_info_t info;
                memset(&info, 0, sizeof(info));
                memcpy(info.peer_addr, op->mac, AGENT_PROTOCOL_MAC_SIZE);
                info.channel = op->channel;
                info.ifidx = WIFI_IF_STA;
                if (op->lmk != NULL) {
                    info.encrypt = true;
                    memcpy(info.lmk, op->lmk, AGENT_PROTOCOL_LMK_SIZE);
                }
                /* T4 换钥要求「先删后加」；若 peer 仍在（上一步 DEL 被跳过或
                 * 恢复路径重复进入），add 会返回 ESP_ERR_ESPNOW_EXIST，
                 * 这里幂等地先删一次，避免换钥停在「peer 仍持旧 LMK」。 */
                if (esp_now_is_peer_exist(info.peer_addr)) {
                    (void)esp_now_del_peer(info.peer_addr);
                }
                err = esp_now_add_peer(&info);
                break;
            }
            case TX_OP_ESPNOW_SET_CHANNEL:
                /* 信道切换必须在无待发帧时执行；本模块由 glue 在 outbox 排空后调用。 */
                err = esp_wifi_set_channel(op->channel, WIFI_SECOND_CHAN_NONE);
                s_link.channel = op->channel;
                break;
            case TX_OP_ESPNOW_RESTART_STACK:
                (void)esp_now_deinit();
                err = esp_now_init();
                if (err == ESP_OK) {
                    err = esp_now_register_recv_cb(tx_espnow_recv_cb);
                }
                if (err == ESP_OK) {
                    err = esp_now_register_send_cb(tx_espnow_send_cb);
                }
                break;
            case TX_OP_NVS_SET_SAFE_RECOVERY:
                /* §CRC-R3 第 1 条：置全局持久化标志，由 glue **单次 commit** 完成。
                 * 计划里没有配套的 TX_OP_NVS_COMMIT（恢复路径不再推进事务），
                 * 因此必须在此自行落盘，否则重启后标志丢失、设备反复进入恢复。 */
                s_bond.safe_recovery = true;
                err = nvs_set_u8(s_nvs, TX_NVS_KEY_SAFE_RECOVERY, 1u);
                if (err == ESP_OK) {
                    err = nvs_commit(s_nvs);
                }
                break;
            case TX_OP_NONE:
            default:
                break;
            }

            poc_tx_on_op_timing((int)op->op, poc_t0, esp_timer_get_time(), err);
            if (err == ESP_OK) {
                ESP_LOGI("tx_trace", "op=%d gen=%u ok", (int)op->op,
                         (unsigned)op->generation);
            }
            if (err != ESP_OK) {
                ESP_LOGE("tx_ops", "op %d failed: %s", (int)op->op,
                         esp_err_to_name(err));
                all_ok = false;
                failed_op = op->op;
                failed_err = (int)err;
                break;
            }
        }

        tx_op_result_t result;
        memset(&result, 0, sizeof(result));
        result.all_ok = all_ok;
        result.failed_op = failed_op;
        result.error_code = failed_err;
        /* apply_ops_result 会先清空 next_plan，再按需填入下一段计划。 */
        tx_pair_apply_ops_result(&s_pair, &s_bond, &s_link, &s_outbox,
                                 &result, plan);
        if (plan->count == 0u) {
            return;
        }
    }
    ESP_LOGE("tx_ops", "op 计划链超过 %d 段，放弃后续副作用", TX_OP_APPLY_DEPTH);
}

/*
 * §6.9.1.6 行 8/9/10：J2/J3/J4 掉电中断一律前滚至终态。
 * tx_bond_load() 在 journal 可信且 txn_step 未到终态时返回 *_RESUME 并置
 * txn_phase_in = true；这里按 6.9.3.2 的步骤序列逐步推进、逐步落盘。
 * J3 另有一条「记录级硬证据」入口（journal 已清但存在 ROLLBACK_BACKUP +
 * DELETE_PENDING，R2 序 1）：tx_bond_txn_begin(PURGE_BACKUP) 幂等重建 intent
 * 后再前滚。
 */
static void tx_resume_bond_txn(tx_crc_r_result_t recovery)
{
    if (recovery != TX_CRC_R_J2_RESUME &&
        recovery != TX_CRC_R_J3_RESUME &&
        recovery != TX_CRC_R_J4_RESUME) {
        return;
    }
    ESP_LOGW("tx_bond",
             "resume txn recovery=%d kind=%d step=%d source=%u target=%u",
             (int)recovery, (int)s_bond.journal.txn_kind,
             (int)s_bond.journal.txn_step,
             (unsigned)s_bond.journal.source_gen,
             (unsigned)s_bond.journal.target_gen);
    if (!s_bond.txn_phase_in) {
        if (recovery == TX_CRC_R_J3_RESUME && s_bond.backup_gen != 0u) {
            s_plan.count = 0u;
            if (!tx_bond_txn_begin(&s_bond, TX_TXN_PURGE_BACKUP, 0u, 0u,
                                   &s_plan)) {
                ESP_LOGE("tx_bond", "J3 resume begin failed");
                return;
            }
            tx_apply_op_plan(&s_plan);
        } else {
            ESP_LOGE("tx_bond", "resume without journal intent recovery=%d",
                     (int)recovery);
            return;
        }
    }
    for (int step = 0; step < TX_OP_APPLY_DEPTH && s_bond.txn_phase_in; ++step) {
        tx_txn_step_t next = tx_bond_txn_next_step(&s_bond);
        if (next == TX_TXN_S0_IDLE) {
            break;
        }
        s_plan.count = 0u;
        if (!tx_bond_txn_advance(&s_bond, next, &s_plan)) {
            ESP_LOGE("tx_bond", "resume advance failed step=%d", (int)next);
            return;
        }
        tx_apply_op_plan(&s_plan);
    }
    ESP_LOGI("tx_bond",
             "resume done active_gen=%u backup_gen=%u bonded=%d phase=%d",
             (unsigned)tx_bond_active_generation(&s_bond),
             (unsigned)s_bond.backup_gen, (int)tx_bond_is_bonded(&s_bond),
             (int)s_bond.txn_phase_in);
}

/*
 * J3 PURGE_BACKUP 调度：active 已验证且距 verified_at 满 T_TX_PURGE_DELAY
 * (9000 ms)、仍有旧备份时清理旧备份并回收槽位（I6 第三处 backup_gen ← 0，
 * active_gen 不变）。仅在配对状态机空闲且没有进行中事务时执行；每一步各自
 * commit 落盘，终态清零 journal。
 */
static void tx_maybe_purge_backup(uint32_t now)
{
    const char *reason = NULL;

    if (s_bond.txn_phase_in || tx_pair_is_busy(&s_pair)) {
        return;
    }
    if (!tx_bond_purge_allowed(&s_bond, now, TX_T_TX_PURGE_DELAY_MS, &reason)) {
        return;
    }
    s_plan.count = 0u;
    if (!tx_bond_txn_begin(&s_bond, TX_TXN_PURGE_BACKUP, 0u, 0u, &s_plan)) {
        ESP_LOGE("tx_bond", "J3 begin failed");
        return;
    }
    ESP_LOGI("tx_bond", "J3 PURGE_BACKUP start source_gen=%u active_gen=%u",
             (unsigned)s_bond.journal.source_gen,
             (unsigned)tx_bond_active_generation(&s_bond));
    tx_apply_op_plan(&s_plan);
    for (int step = 0; step < TX_OP_APPLY_DEPTH &&
                       s_bond.txn_phase_in &&
                       s_bond.journal.txn_kind == TX_TXN_PURGE_BACKUP; ++step) {
        tx_txn_step_t next = tx_bond_txn_next_step(&s_bond);
        if (next == TX_TXN_S0_IDLE) {
            break;
        }
        s_plan.count = 0u;
        if (!tx_bond_txn_advance(&s_bond, next, &s_plan)) {
            ESP_LOGE("tx_bond", "J3 advance failed step=%d", (int)next);
            break;
        }
        tx_apply_op_plan(&s_plan);
    }
    ESP_LOGI("tx_bond", "J3 PURGE_BACKUP done active_gen=%u backup_gen=%u phase=%d",
             (unsigned)tx_bond_active_generation(&s_bond),
             (unsigned)s_bond.backup_gen, (int)s_bond.txn_phase_in);
    tx_ui_request_redraw();
}

static void tx_wireless_init(void)
{
    wifi_init_config_t wifi_config = WIFI_INIT_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_config));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(TX_CHANNEL_PC_DEFAULT,
                                         WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(tx_espnow_recv_cb));
    ESP_ERROR_CHECK(esp_now_register_send_cb(tx_espnow_send_cb));
    ESP_ERROR_CHECK(esp_read_mac(s_self_mac, ESP_MAC_WIFI_STA));
    s_wireless_ready = true;
    ESP_LOGI("tx_app", "self mac %02X:%02X:%02X:%02X:%02X:%02X channel=%u",
             s_self_mac[0], s_self_mac[1], s_self_mac[2], s_self_mac[3],
             s_self_mac[4], s_self_mac[5], TX_CHANNEL_PC_DEFAULT);
}

/* ---------------- PTT 音频硬件接入 ----------------
 * ES7210 + I2S 的数据面在 tx_bsp_audio.c，业务面在 tx_audio.c。
 * 本回调只做搬运：把 DMA 给出的双通道原始帧交给 tx_audio 混合与打包。
 * mic_a_is_left 按 ES7210 的 I2S 槽位：左槽 = MIC1。 */
static void tx_on_audio_frame(const int16_t *interleaved,
                              uint32_t samples_per_channel, void *user)
{
    (void)user;
    uint32_t now = tx_hook_now_ms(NULL);
    (void)tx_audio_feed_stereo(&s_audio, interleaved, samples_per_channel, true,
                               now);
}

/* PTT 启动：硬件先就绪，再通知业务层进入 RUNNING。
 * 任何一步失败都必须回报 hw_failed，不得让业务层以为已经在采集。 */
static bool tx_ptt_hw_start(void)
{
    esp_err_t err = tx_bsp_audio_init(s_i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE("tx_ptt", "audio init failed: %s", esp_err_to_name(err));
        return false;
    }
    err = tx_bsp_audio_start(tx_on_audio_frame, NULL);
    if (err != ESP_OK) {
        ESP_LOGE("tx_ptt", "audio start failed: %s", esp_err_to_name(err));
        return false;
    }
    /* 首版上电必须验证数据面确实在流动（100 ms 内 ≥ 20 帧）。
     * 自检不过说明时钟关系或寄存器序列有误，此时不得启用 PTT。 */
    if (!tx_bsp_audio_selftest(200u)) {
        ESP_LOGE("tx_ptt", "audio selftest failed (no frames)");
        (void)tx_bsp_audio_stop();
        return false;
    }
    return true;
}

static void tx_ptt_hw_stop(void)
{
    (void)tx_bsp_audio_stop();
}

/* ---------------- 低功耗 ---------------- */

/*
 * Light-sleep / Deep-sleep 唤醒源。
 *
 * 实板事实（硬件 V1.13 §5.1）：TP_INT = GPIO4、IMU INT1 = GPIO8、
 * BOOT = GPIO0 都在 RTC GPIO 范围 GPIO0～GPIO21 内，ext0/ext1 深睡唤醒可行。
 * 首版只用触摸 IRQ 与 BOOT；IMU INT1 保持关闭。
 *
 * BOOT(GPIO0) 兼下载 Strapping：若唤醒复位瞬间仍按住有进 ROM 下载模式的风险，
 * 因此 Deep-sleep 的默认唤醒源只用触摸 IRQ，BOOT 仅在 Light-sleep 下启用。
 */
static void tx_enter_light_sleep(void)
{
    ESP_ERROR_CHECK(esp_sleep_enable_ext0_wakeup(TX_GPIO_TP_INT, 0));
    esp_light_sleep_start();
    /* 唤醒后第一件事：通知状态机，第一次触摸仅作唤醒事件。 */
    tx_power_notify_wake(&s_power, TX_WAKE_SOURCE_TOUCH, tx_hook_now_ms(NULL));
    tx_input_notify_wake(&s_input);
}

static void tx_enter_deep_sleep(void)
{
    /* 三项清除必须在 esp_deep_sleep_start() 之前完成。 */
    tx_link_clear_for_sleep(&s_link);
    tx_input_prepare_sleep(&s_input, &s_link, &s_outbox);
    tx_audio_prepare_sleep(&s_audio, &s_link, tx_hook_now_ms(NULL), &s_outbox);
    ESP_ERROR_CHECK(esp_sleep_enable_ext0_wakeup(TX_GPIO_TP_INT, 0));
    esp_deep_sleep_start(); /* 不返回 */
}

/* ---------------- 主流程 ---------------- */

static void tx_process_power_actions(void)
{
    tx_power_action_t action;
    while ((action = tx_power_take_action(&s_power)) != TX_POWER_ACTION_NONE) {
        switch (action) {
        case TX_POWER_ACTION_STOP_MODULES:
            /* GPIO5 已路由到 LEDC，关背光必须修改占空比，不能写 GPIO_OUT。 */
            tx_bsp_display_set_backlight(0);
            tx_audio_prepare_sleep(&s_audio, &s_link, tx_hook_now_ms(NULL),
                                   &s_outbox);
            tx_ptt_hw_stop();
            tx_audio_notify_hw_stopped(&s_audio, tx_hook_now_ms(NULL));
            tx_power_lock_release(&s_power, TX_POWER_LOCK_AUDIO);
            tx_input_cancel_gesture(&s_input, &s_link, tx_hook_now_ms(NULL),
                                    &s_outbox);
            tx_power_notify_action_result(&s_power, action, true);
            break;
        case TX_POWER_ACTION_ENTER_LIGHT_SLEEP:
            tx_power_notify_action_result(&s_power, action, true);
            tx_enter_light_sleep();
            break;
        case TX_POWER_ACTION_ENTER_DEEP_SLEEP:
            tx_power_notify_action_result(&s_power, action, true);
            tx_enter_deep_sleep();
            break;
        case TX_POWER_ACTION_RESTORE_MODULES:
            tx_bsp_display_set_backlight(TX_BACKLIGHT_DUTY_MAX);
            tx_ui_request_redraw();
            tx_power_notify_action_result(&s_power, action, true);
            break;
        case TX_POWER_ACTION_REQUEST_LINK:
            /* 唤醒后首发 link_request：session = 0、新 tx_nonce、新 session。
             * tx_link_start 可能追加 SET_CHANNEL 等 op，必须接上计划执行器。 */
            s_plan.count = 0u;
            tx_link_start(&s_link, 0u, TX_LINK_REQ_ATTEMPTS_L1, &s_outbox,
                          &s_plan);
            tx_apply_op_plan(&s_plan);
            tx_power_notify_action_result(&s_power, action, true);
            break;
        case TX_POWER_ACTION_ARM_RTC_WAKE:
        case TX_POWER_ACTION_RELEASE_PM_LOCK:
        case TX_POWER_ACTION_NOTIFY_UI:
        case TX_POWER_ACTION_NONE:
        default:
            tx_power_notify_action_result(&s_power, action, true);
            break;
        }
    }
}

/* PC 模式（默认选中）且尚未配对时自动进入配对页并开始监听广播。
 * 已配对、非 PC 模式或配对事务进行中都不重复触发；进入配对后由
 * tx_pair 的唯一候选观察窗（TX_PAIR_UNIQUE_WINDOW_MS）自动 confirm。 */
static bool tx_auto_pair_if_pc_unbonded(void)
{
    uint32_t now;

    if (tx_ui_get_mode() != TX_UI_MODE_PC) {
        return false;
    }
    if (tx_bond_is_bonded(&s_bond) || tx_pair_is_busy(&s_pair)) {
        return false;
    }
    if (tx_audio_is_active(&s_audio)) {
        now = tx_hook_now_ms(NULL);
        (void)tx_audio_stop(&s_audio, TX_AUDIO_STOP_USER_RELEASE, &s_link,
                            now, &s_outbox);
        tx_ptt_hw_stop();
        tx_audio_notify_hw_stopped(&s_audio, now);
        tx_power_lock_release(&s_power, TX_POWER_LOCK_AUDIO);
    }
    tx_pair_start(&s_pair, &s_bond, &s_link, &s_outbox);
    tx_ui_show_pair_page();
    ESP_LOGI("tx_app",
             "pc mode and not bonded, auto enter pairing state=%d",
             (int)s_pair.state);
    return true;
}

/* TX 只有 2 个 Bond 槽位：空槽、CRC 可信的 CANDIDATE/PENDING 槽或已被
 * 擦除的 NONE 槽可复用（与 tx_bond_write_pending() 的选槽规则一致）。 */
static bool tx_bond_has_free_slot(void)
{
    for (uint32_t i = 0; i < TX_BOND_SLOTS; ++i) {
        const tx_bond_record_t *r = &s_bond.slots[i];
        if (!r->present || r->role == TX_BOND_ROLE_NONE) {
            return true;
        }
    }
    return false;
}

/* 用户明确进入配对：先安全结束本地 PTT，再启动配对状态机。 */
static void tx_prepare_pair_start(uint32_t now)
{
    if (tx_audio_is_active(&s_audio)) {
        (void)tx_audio_stop(&s_audio, TX_AUDIO_STOP_USER_RELEASE, &s_link,
                            now, &s_outbox);
        tx_ptt_hw_stop();
        tx_audio_notify_hw_stopped(&s_audio, now);
        tx_power_lock_release(&s_power, TX_POWER_LOCK_AUDIO);
    }
    tx_pair_start(&s_pair, &s_bond, &s_link, &s_outbox);
}

/* 链路 READY 后向 RX 下发目标应用策略（set_target_app）。没有这一步 RX 的
 * HID 目标策略停在 MIC_ONLY，BOOT 长按只送音频、不会输出 WorkBuddy 语音
 * 快捷键（左 Alt/Option 按住开始、松开结束）。 */
static void tx_sync_target_app(void)
{
    uint32_t session;

    if (!tx_link_is_ready(&s_link)) {
        return;
    }
    session = tx_link_session(&s_link);
    if (session == 0u || session == s_target_app_session) {
        return;
    }
    if (tx_link_send_set_target_app(&s_link, TX_DEFAULT_TARGET_APP,
                                    TX_DEFAULT_TARGET_PLATFORM, true,
                                    &s_outbox)) {
        s_target_app_session = session;
        ESP_LOGI("tx_app",
                 "set_target_app target=%d platform=%d session=%08lX",
                 (int)TX_DEFAULT_TARGET_APP, (int)TX_DEFAULT_TARGET_PLATFORM,
                 (unsigned long)session);
    }
}

/* 延后配对的落点：J3 释放备份槽位后自动开始，避免 9 s 保护窗内再次
 * 点 PAIR 触发 ERR:16（NVS_FAIL）。仅在配对空闲且槽位可用时启动。 */
static void tx_maybe_start_deferred_pair(uint32_t now)
{
    if (!s_pair_deferred) {
        return;
    }
    if (tx_pair_is_busy(&s_pair)) {
        s_pair_deferred = false;
        tx_ui_set_pair_pending(false);
        return;
    }
    /* 注意：主循环顶部的 now 可能比 tx_handle_ui_action 内取的 tx_hook_now_ms()
     * 早若干毫秒，直接强转 uint32_t 会下溢成 ~4e9 而立刻越过超时判定，
     * 延后配对在同一轮就被放行（槽位仍满 → ERR:16）。必须用有符号差。 */
    if (!tx_bond_has_free_slot() && s_bond.backup_gen != 0u &&
        (int32_t)(now - s_pair_deferred_ms) <
            (int32_t)TX_PAIR_DEFER_TIMEOUT_MS) {
        return;
    }
    s_pair_deferred = false;
    tx_ui_set_pair_pending(false);
    tx_prepare_pair_start(now);
    tx_ui_show_pair_page();
    ESP_LOGI("tx_pair", "deferred pairing started backup_gen=%u state=%d",
             (unsigned)s_bond.backup_gen, (int)s_pair.state);
}

static void tx_handle_ui_action(tx_ui_action_t action)
{
    uint32_t now;

    if (action == TX_UI_ACTION_NONE) {
        return;
    }
    now = tx_hook_now_ms(NULL);
    ESP_LOGI("tx_ui", "action=%d pair_state=%d", (int)action,
             (int)s_pair.state);
    switch (action) {
    case TX_UI_ACTION_PAIR_OPEN:
        if (tx_pair_is_busy(&s_pair)) {
            tx_ui_show_pair_page();
            break;
        }
        /* 已绑定且 TX 两槽均被占用（active + 受 T_TX_PURGE_DELAY 门控尚未
         * 清理的 backup）：此时写 PENDING 必然失败，不能放宽 9 s 硬门控，
         * 先挂起请求，等 J3 完成 backup_gen == 0 后自动开始。 */
        if (tx_bond_is_bonded(&s_bond) && s_bond.backup_gen != 0u &&
            !tx_bond_has_free_slot()) {
            s_pair_deferred = true;
            s_pair_deferred_ms = now;
            tx_ui_show_pair_page();
            tx_ui_set_pair_pending(true);
            ESP_LOGI("tx_pair",
                     "pairing deferred until J3 purge completes backup_gen=%u active_gen=%u",
                     (unsigned)s_bond.backup_gen,
                     (unsigned)tx_bond_active_generation(&s_bond));
            break;
        }
        tx_prepare_pair_start(now);
        ESP_LOGI("tx_pair", "user authorized pairing state=%d", (int)s_pair.state);
        break;
    case TX_UI_ACTION_PAIR_CONFIRM: {
        s_plan.count = 0u;
        bool accepted = tx_pair_confirm_target(&s_pair, &s_bond, &s_link,
                                               &s_outbox, &s_plan);
        ESP_LOGI("tx_pair", "user target confirmation accepted=%d state=%d",
                 (int)accepted, (int)s_pair.state);
        tx_apply_op_plan(&s_plan);
        break;
    }
    case TX_UI_ACTION_PAIR_CANCEL:
        s_pair_deferred = false;
        tx_ui_set_pair_pending(false);
        s_plan.count = 0u;
        tx_pair_cancel(&s_pair, &s_bond, &s_link, &s_outbox, &s_plan);
        tx_apply_op_plan(&s_plan);
        break;
    case TX_UI_ACTION_NONE:
    default:
        break;
    }
}

void app_main(void)
{
    ESP_LOGI("tx_app", "boot reset_reason=%d", (int)esp_reset_reason());
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(nvs_err);
    }
    ESP_ERROR_CHECK(nvs_open(TX_NVS_NAMESPACE, NVS_READWRITE, &s_nvs));

    tx_safe_gpio_init();
    tx_i2c_init();

    /* LCD + 背光 + 触摸。首帧直接绘制正式 UI，避免先整屏红色再切换造成闪烁。 */
    {
        ESP_LOGI("tx_app", "display init");
        if (tx_bsp_display_init()) {
            uint16_t *fb = tx_bsp_display_framebuffer();
            if (fb != NULL) {
                (void)tx_ui_tick(fb, NULL, 0u, false);
                tx_bsp_display_flush();
                ESP_LOGI("tx_app", "initial UI frame flushed");
            } else {
                ESP_LOGE("tx_app", "framebuffer is NULL after display init");
            }
            /*
             * 点亮背光。这里原本是一段无出口的 A/B/C 极性调试 while(1)，会让
             * app_main 永远走不到 tx_bond/tx_link/tx_pair/tx_ui，已删除。
             * 同设备正常工程已证明 GPIO5 背光高有效，不再靠翻转极性试错。
             */
            tx_bsp_display_set_backlight(TX_BACKLIGHT_DUTY_MAX);
            ESP_LOGI("tx_app", "backlight on duty=%u (max=%u)",
                     (unsigned)tx_bsp_display_get_backlight(),
                     (unsigned)TX_BACKLIGHT_DUTY_MAX);
        } else {
            ESP_LOGE("tx_app", "display init failed — QSPI / PSRAM ?");
        }
    }

    tx_bond_init(&s_bond, &s_hooks);
    tx_nvs_load_all();
    tx_crc_r_result_t recovery = tx_bond_load(&s_bond);
    ESP_LOGI("tx_bond", "recovery=%d active_gen=%u backup_gen=%u bonded=%d",
             (int)recovery, tx_bond_active_generation(&s_bond), s_bond.backup_gen,
             (int)tx_bond_is_bonded(&s_bond));

    tx_link_init(&s_link, &s_hooks);
    tx_pair_init(&s_pair, &s_hooks);
    tx_pair_set_auto_single_candidate(&s_pair, true);
    tx_input_init(&s_input, &s_hooks);
    tx_audio_init(&s_audio, &s_hooks);
    tx_power_init(&s_power, &s_hooks);
    tx_outbox_init(&s_outbox);
    boot_gesture_init(&s_boot_gesture);

    tx_link_config_t config;
    memset(&config, 0, sizeof(config));
    tx_wireless_init();
    /* 先完成 J2/J3/J4 掉电中断的前滚，再按恢复后的 active_gen 配置链路：
     * J2 前滚后 active_gen 回到旧代；J4 前滚后 active_gen=0（未绑定）。 */
    tx_resume_bond_txn(recovery);
    memcpy(config.self_mac, s_self_mac, AGENT_PROTOCOL_MAC_SIZE);
    config.channel_pc = TX_CHANNEL_PC_DEFAULT;
    config.firmware_version = TX_FIRMWARE_VERSION;
    config.capability_bitmap = AGENT_CAP_AIR_MOUSE_EPOCH_V1 |
                               AGENT_CAP_UNIFIED_ACK_V1 |
                               AGENT_CAP_AUDIO_PCM_16K_5MS |
                               AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_STATUS_V1;
    config.audio_format = AGENT_AUDIO_FORMAT_PCM_16K_S16LE_MONO_5MS;
    /* 已绑定重启不经过 TX-PAIR 的候选提交分支，必须在首个 tx_link_start()
     * 前同时恢复 active MAC 与 active 世代，避免线上 LINK_REQUEST 携带 gen=0。 */
    config.bond_generation = tx_bond_active_generation(&s_bond);
    const uint8_t *active_mac = tx_bond_active_mac(&s_bond);
    if (active_mac != NULL) {
        memcpy(config.peer_mac, active_mac, AGENT_PROTOCOL_MAC_SIZE);
        config.peer_mac_valid = true;
    }
    tx_link_configure(&s_link, &config);

#if CONFIG_APP_POC_DIAG
    {
        const uint8_t *diag_lmk = tx_bond_active_lmk(&s_bond);
        uint8_t empty_lmk[AGENT_PROTOCOL_LMK_SIZE] = {0};
        uint8_t empty_mac[AGENT_PROTOCOL_MAC_SIZE] = {0};
        poc_tx_init(config.peer_mac_valid ? config.peer_mac : empty_mac,
                    diag_lmk != NULL ? diag_lmk : empty_lmk,
                    TX_CHANNEL_PC_DEFAULT);
        xTaskCreate(poc_tx_task, "poc_tx", 4096, NULL, 2, NULL);
    }
#endif

    uint32_t now = tx_hook_now_ms(NULL);
    tx_power_notify_activity(&s_power, TX_ACTIVITY_BOOT, now);
    tx_input_set_mode(&s_input, TX_INPUT_MODE_PC);
    /* 空中鼠标默认开启，离合由中央触摸区控制。 */
    tx_input_air_enable(&s_input, &s_link, true, &s_outbox);

    if (tx_bond_is_bonded(&s_bond)) {
        /* 已配对：直接建链。 */
        s_plan.count = 0u;
        tx_link_start(&s_link, 0u, TX_LINK_REQ_ATTEMPTS_L1, &s_outbox, &s_plan);
        tx_apply_op_plan(&s_plan);
        ESP_LOGI("tx_app", "bonded, start link request");
    } else if (tx_ui_get_mode() == TX_UI_MODE_PC) {
        /* 默认 PC 模式且未配对：自动进入配对页并监听广播；唯一候选
         * 观察窗满后自动 confirm，无需用户点击。 */
        (void)tx_auto_pair_if_pc_unbonded();
    } else {
        ESP_LOGI("tx_app", "not bonded, ui mode=%d not auto pairing",
                 (int)tx_ui_get_mode());
    }

    bool last_pressed = false;
    tx_ui_mode_t last_ui_mode = tx_ui_get_mode();
    bool ui_touch_capture = false;
    uint32_t last_diag_ms = 0u;
    tx_pair_state_t trace_pair_state = tx_pair_state(&s_pair);
    tx_link_state_t trace_link_state = tx_link_state(&s_link);
    bool trace_bonded = tx_bond_is_bonded(&s_bond);
    uint32_t trace_generation = tx_bond_active_generation(&s_bond);
    bool trace_ready = tx_link_is_ready(&s_link);
    uint32_t trace_session = tx_link_session(&s_link);
    ESP_LOGI("tx_trace", "state pair=%s link=%s bonded=%d gen=%u ready=%d session=%08lX",
             tx_trace_pair_state_name(trace_pair_state),
             tx_link_state_name(trace_link_state), (int)trace_bonded,
             (unsigned)trace_generation, (int)trace_ready,
             (unsigned long)trace_session);

    /* CONFIG_FREERTOS_HZ=100 时 pdMS_TO_TICKS(5)==0；vTaskDelay(0) 只会让出
     * 同优先级任务，不能形成 5 ms 周期，实测会把 CST816S 轮询推到约 3 kHz。
     * 不改变全局 tick，只保证主循环至少休眠一个真实 tick（当前 10 ms）。 */
    const TickType_t loop_delay_ticks =
        (pdMS_TO_TICKS(TX_TICK_PERIOD_MS) > 0u)
            ? pdMS_TO_TICKS(TX_TICK_PERIOD_MS)
            : (TickType_t)1;
    ESP_LOGI("tx_app", "main loop delay=%u ticks, tick_hz=%u",
             (unsigned)loop_delay_ticks, (unsigned)configTICK_RATE_HZ);

    while (true) {
        now = tx_hook_now_ms(NULL);

        /* BOOT 键手势（PTT 是 BOOT 长按，不是独立按键）。 */
        boot_gesture_event_t event = boot_gesture_feed(
            &s_boot_gesture, gpio_get_level(TX_GPIO_BOOT) == 0, now);
        if (event != BOOT_GESTURE_EVENT_NONE) {
            tx_power_notify_activity(&s_power, TX_ACTIVITY_BOOT, now);
            if (event == BOOT_GESTURE_EVENT_PTT_START) {
                /* owner 由 UI mode 决定：PC→TX_AUDIO_OWNER_PC，
                 * AUDIO→TX_AUDIO_OWNER_AI。tx_audio_start() 内部先发 ptt_start。 */
                tx_audio_owner_t owner = (tx_ui_get_mode() == TX_UI_MODE_AUDIO)
                                             ? TX_AUDIO_OWNER_AI
                                             : TX_AUDIO_OWNER_PC;
                if (tx_audio_start(&s_audio, owner, &s_link, now, &s_outbox)) {
                    (void)tx_power_lock_acquire(&s_power, TX_POWER_LOCK_AUDIO,
                                                now, 0u);
                    /* 硬件未就绪前业务层停在 STARTING，不得直接置 RUNNING。 */
                    if (tx_ptt_hw_start()) {
                        tx_audio_notify_hw_ready(&s_audio, now);
                        s_ptt_accepted_logged = false;
                        ESP_LOGI("tx_ptt", "start stream=%lu state=%d",
                                 (unsigned long)s_audio.stream_id,
                                 (int)s_audio.state);
                    } else {
                        tx_audio_notify_hw_failed(&s_audio,
                                                  AGENT_AIR_ERR_AUDIO_UNDERRUN);
                        tx_power_lock_release(&s_power, TX_POWER_LOCK_AUDIO);
                        ESP_LOGE("tx_ptt", "start aborted by hardware");
                    }
                }
            } else if (event == BOOT_GESTURE_EVENT_PTT_STOP) {
                bool had_accepted = s_audio.ptt_accepted;
                uint32_t had_stream = s_audio.stream_id;
                (void)tx_audio_stop(&s_audio, TX_AUDIO_STOP_USER_RELEASE, &s_link,
                                    now, &s_outbox);
                tx_ptt_hw_stop();
                tx_audio_notify_hw_stopped(&s_audio, now);
                tx_power_lock_release(&s_power, TX_POWER_LOCK_AUDIO);
                ESP_LOGI("tx_ptt",
                         "stop accepted=%d stream=%lu frames_sent=%lu dropped=%lu",
                         (int)had_accepted, (unsigned long)had_stream,
                         (unsigned long)s_audio.frames_sent,
                         (unsigned long)s_audio.frames_dropped);
            } else if (event == BOOT_GESTURE_EVENT_ENTER) {
                /* Enter 仅保留业务确认语义；配对入口唯一属于圆屏 PAIR 页。 */
                ESP_LOGD("tx_input", "BOOT Enter");
            }
        }

        /* 触摸由本次按下时的页面独占，直到松开；配对页触摸不得同时发 HID。 */
        int16_t touch_x = 0;
        int16_t touch_y = 0;
        bool pressed = false;
        tx_touch_event_t ui_evt = {0};
        bool ui_evt_valid = false;
        if (tx_touch_read(&touch_x, &touch_y, &pressed)) {
            if (pressed && !last_pressed) {
                ui_touch_capture = tx_ui_touch_owns(touch_x, touch_y);
                ESP_LOGI("tx_touch", "down x=%d y=%d ui=%d", (int)touch_x,
                         (int)touch_y, (int)ui_touch_capture);
            }
            bool in_ui_area = ui_touch_capture ||
                              tx_ui_touch_owns(touch_x, touch_y);
            if (in_ui_area) {
                ui_evt.x = (uint16_t)touch_x;
                ui_evt.y = (uint16_t)touch_y;
                ui_evt.pressed = pressed;
                ui_evt.just_pressed = pressed && !last_pressed;
                ui_evt.just_released = !pressed && last_pressed;
                ui_evt_valid = true;
            } else if (tx_ui_get_mode() == TX_UI_MODE_PC) {
                /* 非 UI 区域：PC Agent 模式下发空中鼠标事件。 */
                if (pressed != last_pressed || pressed) {
                    bool effective = tx_input_handle_touch(&s_input, &s_link,
                                                           touch_x, touch_y,
                                                           pressed, now,
                                                           &s_outbox);
                    if (effective) {
                        tx_power_notify_activity(&s_power, TX_ACTIVITY_BUSINESS,
                                                 now);
                    }
                }
            }
            if (pressed && !last_pressed) {
                tx_power_notify_activity(&s_power, TX_ACTIVITY_TOUCH, now);
            }
            if (!pressed) {
                ui_touch_capture = false;
            }
            last_pressed = pressed;
        }

        /* 无论触摸读取是否成功，都处理待重绘请求；仅内容改变时才整屏刷新。 */
        tx_ui_set_pair_status(tx_pair_state(&s_pair),
                              s_pair.rx_mac_valid ? s_pair.rx_mac : NULL,
                              tx_pair_last_error(&s_pair));
        tx_ui_set_bond_status(tx_bond_is_bonded(&s_bond),
                              tx_bond_active_generation(&s_bond),
                              tx_link_is_ready(&s_link));
        bool ui_redrawn = tx_ui_tick(tx_bsp_display_framebuffer(),
                                     ui_evt_valid ? &ui_evt : NULL, now,
                                     s_audio.state == TX_AUDIO_STATE_RUNNING);
        if (ui_redrawn) {
            tx_bsp_display_flush();
        }
        tx_handle_ui_action(tx_ui_take_action());

        /* 从 AUDIO 切回 PC 且仍未配对：同样自动进入配对（用户主动
         * CANCEL 后停留在当前页不会重复触发，直到下次模式切换）。 */
        tx_ui_mode_t ui_mode_now = tx_ui_get_mode();
        if (ui_mode_now != last_ui_mode) {
            ESP_LOGI("tx_ui", "mode %d->%d", (int)last_ui_mode,
                     (int)ui_mode_now);
            last_ui_mode = ui_mode_now;
            if (ui_mode_now == TX_UI_MODE_PC) {
                (void)tx_auto_pair_if_pc_unbonded();
            }
        }

        /* 状态机推进。tx_pair_tick 与 tx_link_tick 各自可能产出计划，
         * 必须分别清零、分别执行：合并成一段会让 tx_pair 的回滚 op 与
         * tx_link 的 SET_CHANNEL op 互相挤占 TX_MAX_OPS。 */
        s_plan.count = 0u;
        uint32_t previous_auto_confirms = s_pair.pair_auto_confirm_count;
        tx_pair_tick(&s_pair, &s_bond, &s_link, &s_outbox, &s_plan);
        if (s_pair.pair_auto_confirm_count != previous_auto_confirms) {
            ESP_LOGI("tx_pair",
                     "unique candidate auto-confirmed after %u ms; state=%d",
                     (unsigned)TX_PAIR_UNIQUE_WINDOW_MS, (int)s_pair.state);
        }
        tx_apply_op_plan(&s_plan);

        s_plan.count = 0u;
        tx_link_tick_result_t tick = tx_link_tick(&s_link, &s_outbox, &s_plan);
        tx_apply_op_plan(&s_plan);
        tx_input_tick(&s_input, &s_link, now, &s_outbox);
        uint32_t audio_wd_before = s_audio.watchdog_timeout_count;
        tx_audio_tick(&s_audio, &s_link, now, &s_outbox);
        if (s_audio.watchdog_timeout_count != audio_wd_before) {
            ESP_LOGW("tx_ptt", "audio watchdog stop count=%lu state=%d",
                     (unsigned long)s_audio.watchdog_timeout_count,
                     (int)s_audio.state);
        }
        if (!s_ptt_accepted_logged && s_audio.ptt_accepted) {
            s_ptt_accepted_logged = true;
            ESP_LOGI("tx_ptt", "accepted stream=%lu state=%d",
                     (unsigned long)s_audio.stream_id, (int)s_audio.state);
        }
        tx_maybe_purge_backup(now);
        tx_maybe_start_deferred_pair(now);
        tx_sync_target_app();

        if (tx_link_take_link_ready_notify(&s_link)) {
            ESP_LOGI("tx_link", "READY session=%08lX",
                     (unsigned long)tx_link_session(&s_link));
            tx_power_notify_link_restored(&s_power, now);
        }
        if (tx_link_take_link_lost_notify(&s_link)) {
            ESP_LOGW("tx_link",
                     "LINK_LOST now=%lu last_rx=%lu age=%lu hb_rx=%lu status_rx=%lu inversions=%lu",
                     (unsigned long)s_link.last_loss_now_ms,
                     (unsigned long)s_link.last_loss_rx_ms,
                     (unsigned long)s_link.last_loss_rx_age_ms,
                     (unsigned long)s_link.last_loss_heartbeat_rx_ms,
                     (unsigned long)s_link.last_loss_status_rx_ms,
                     (unsigned long)s_link.rx_time_inversion_count);
            tx_input_notify_link_lost(&s_input, &s_link, &s_outbox);
            /* 链路失效后下一次 READY 必定是新会话，必须重发目标应用策略。 */
            s_target_app_session = 0u;
            if (tx_audio_is_active(&s_audio)) {
                (void)tx_audio_stop(&s_audio, TX_AUDIO_STOP_LINK_LOST, &s_link,
                                    now, &s_outbox);
                tx_ptt_hw_stop();
                tx_audio_notify_hw_stopped(&s_audio, now);
                tx_power_lock_release(&s_power, TX_POWER_LOCK_AUDIO);
            }

            /* 协议 S6：普通已绑定链路失联后回 S1 重建。先停业务，再清旧
             * session/序号/ACK/AIR/实时队列；Bond 与 peer 配置保持不变。
             * 配对事务进行中由 TX-PAIR 自己的 T7/T8/T9 处理，不在此抢跑。
             * FAILED（候选提交前失败并已丢弃 PENDING、恢复旧 active peer）
             * 同样属于“旧链路仍有效”的稳态：若此时旧链路失联（例如 RX 重启），
             * 必须允许用旧代 LMK 自动重连，否则会永远停在 LINK_LOST。 */
            tx_pair_state_t pair_state = tx_pair_state(&s_pair);
            bool normal_bonded_link =
                tx_bond_is_bonded(&s_bond) && s_link.config.peer_mac_valid &&
                (pair_state == TX_PAIR_STATE_IDLE ||
                 pair_state == TX_PAIR_STATE_VERIFIED ||
                 pair_state == TX_PAIR_STATE_FAILED);
            if (normal_bonded_link) {
                s_plan.count = 0u;
                tx_link_reset_for_reconnect(&s_link, &s_outbox);
                tx_link_start(&s_link, 0u, TX_LINK_REQ_ATTEMPTS_L1,
                              &s_outbox, &s_plan);
                tx_apply_op_plan(&s_plan);
                ESP_LOGI("tx_link", "reconnect started count=%lu",
                         (unsigned long)s_link.reconnect_count);
            } else {
                ESP_LOGW("tx_link",
                         "automatic reconnect deferred pair_state=%d bonded=%d peer=%d",
                         (int)pair_state, (int)tx_bond_is_bonded(&s_bond),
                         (int)s_link.config.peer_mac_valid);
            }
        }
        if (tx_pair_take_success_notify(&s_pair)) {
            /* tx_pair 已在同代 LINK_ACK(ACCEPT) 处设置 verified；这里只记录
             * 结果，不得在 T6 或 glue 中重复提前设置。 */
            ESP_LOGI("tx_pair", "pairing verified gen=%u", s_pair.gen_candidate);
            tx_ui_request_redraw();
        }
        if (tx_pair_take_failure_notify(&s_pair)) {
            ESP_LOGE("tx_pair", "pairing failed err=%u", tx_pair_last_error(&s_pair));
        }
        (void)tick;

        tx_pair_state_t current_pair_state = tx_pair_state(&s_pair);
        tx_link_state_t current_link_state = tx_link_state(&s_link);
        bool current_bonded = tx_bond_is_bonded(&s_bond);
        uint32_t current_generation = tx_bond_active_generation(&s_bond);
        bool current_ready = tx_link_is_ready(&s_link);
        uint32_t current_session = tx_link_session(&s_link);
        if (current_pair_state != trace_pair_state ||
            current_link_state != trace_link_state ||
            current_bonded != trace_bonded ||
            current_generation != trace_generation ||
            current_ready != trace_ready || current_session != trace_session) {
            ESP_LOGI("tx_trace",
                     "state %s->%s link %s->%s bonded=%d gen=%u ready=%d session=%08lX pair_err=%u link_err=%u",
                     tx_trace_pair_state_name(trace_pair_state),
                     tx_trace_pair_state_name(current_pair_state),
                     tx_link_state_name(trace_link_state),
                     tx_link_state_name(current_link_state), (int)current_bonded,
                     (unsigned)current_generation, (int)current_ready,
                     (unsigned long)current_session,
                     (unsigned)tx_pair_last_error(&s_pair),
                     (unsigned)tx_link_last_error(&s_link));
            trace_pair_state = current_pair_state;
            trace_link_state = current_link_state;
            trace_bonded = current_bonded;
            trace_generation = current_generation;
            trace_ready = current_ready;
            trace_session = current_session;
        }

        /* 出站队列发送：CRITICAL 优先于普通流量。 */
        const tx_outbox_entry_t *entry;
        while ((entry = tx_outbox_peek(&s_outbox)) != NULL) {
            tx_outbox_entry_t copy = *entry; /* 发送期间回调可能改写队列 */
            tx_outbox_pop(&s_outbox);
            if (!tx_espnow_send(&copy)) {
                s_link.tx_fail_count++;
                /* 发送失败：CRITICAL 项回队头，其余丢弃并计数。 */
                if (copy.priority == TX_PRIORITY_CRITICAL) {
                    tx_outbox_requeue_front(&s_outbox, &copy);
                    break;
                }
            }
        }

        /* 低功耗。 */
        if (tx_input_last_activity_ms(&s_input) != 0u) {
            s_power.last_business_ms = tx_input_last_activity_ms(&s_input);
        }
        (void)tx_power_tick(&s_power, now);
        tx_process_power_actions();

        /* 黑屏定位：若屏幕熄灭时本日志仍每 5 秒出现，则主控未复位/休眠，
         * 继续核对 LEDC、GPIO5 和 LCD flush；若日志中断，则优先查主控状态。 */
        if ((uint32_t)(now - last_diag_ms) >= 5000u) {
            uint32_t diag_now = tx_hook_now_ms(NULL);
            uint32_t rx_age = (current_session != 0u)
                                  ? tx_diag_age_ms(diag_now, s_link.last_rx_ms)
                                  : 0u;
            uint32_t hb_age = (s_link.last_heartbeat_rx_ms != 0u)
                                  ? tx_diag_age_ms(diag_now,
                                                   s_link.last_heartbeat_rx_ms)
                                  : 0u;
            uint32_t status_age = (s_link.last_status_rx_ms != 0u)
                                      ? tx_diag_age_ms(diag_now,
                                                       s_link.last_status_rx_ms)
                                      : 0u;
            last_diag_ms = now;
            ESP_LOGI("tx_app", "alive now=%u power=%s", (unsigned)diag_now,
                     tx_power_state_name(tx_power_state(&s_power)));
            ESP_LOGI("tx_trace",
                     "snapshot pair=%s link=%s bonded=%d gen=%u ready=%d session=%08lX starts=%lu success=%lu fail=%lu req=%lu confirms=%lu late=%lu reject=%lu hb_tx=%lu hb_rx=%lu status_rx=%lu tx_fail=%lu rx_age=%lu hb_age=%lu status_age=%lu reconn=%lu inv=%lu",
                     tx_trace_pair_state_name(tx_pair_state(&s_pair)),
                     tx_link_state_name(tx_link_state(&s_link)),
                     (int)tx_bond_is_bonded(&s_bond),
                     (unsigned)tx_bond_active_generation(&s_bond),
                     (int)tx_link_is_ready(&s_link),
                     (unsigned long)tx_link_session(&s_link),
                     (unsigned long)s_pair.pair_start_count,
                     (unsigned long)s_pair.pair_success_count,
                     (unsigned long)s_pair.pair_fail_count,
                     (unsigned long)s_link.link_request_count,
                     (unsigned long)s_pair.pair_confirm_timeout_count,
                     (unsigned long)s_pair.pair_late_response_count,
                     (unsigned long)s_pair.pair_reject_count,
                     (unsigned long)s_link.heartbeat_tx_count,
                     (unsigned long)s_link.heartbeat_rx_count,
                     (unsigned long)s_link.status_rx_count,
                     (unsigned long)s_link.tx_fail_count,
                     (unsigned long)rx_age, (unsigned long)hb_age,
                     (unsigned long)status_age,
                     (unsigned long)s_link.reconnect_count,
                     (unsigned long)s_link.rx_time_inversion_count);
            ESP_LOGI("tx_touch",
                     "stats read_ok=%lu read_fail=%lu last_td=0x%02X last_event=0x%02X last_int=%d",
                     (unsigned long)s_touch_read_ok_count,
                     (unsigned long)s_touch_read_fail_count,
                     s_touch_last_td_status, s_touch_last_event,
                     s_touch_last_int_level);
            tx_bsp_display_log_runtime();
        }

        vTaskDelay(loop_delay_ticks);
    }
    (void)s_wireless_ready;
    (void)s_wifi_mutex_held;
}
