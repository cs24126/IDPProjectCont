/**
 * @file bno080.c
 * @brief High-Performance ESP-IDF Driver for BNO080 IMU.
 */

#include "bno080.h"
#include "sh2_rotation.h"
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "BNO080";

static bno080_config_t s_cfg;
static uint8_t s_command_sequence;
static uint8_t s_sequence_number[6] = {0};
static uint8_t s_active_i2c_addr = BNO080_DEFAULT_I2C_ADDR_A;
static TaskHandle_t s_bno_task = NULL;
static uint16_t s_local_sample_counter = 0;

static volatile int64_t s_irq_time;
static unsigned s_irq_edges;
static unsigned s_reset_reports;

/* Read by the acquisition task after servicing incoming packets. */
unsigned bno080_reset_reports(void)
{
    return s_reset_reports;
}
static unsigned s_packets, s_poll_packets, s_bus_errors;
static int64_t s_retry_after_us;
static uint32_t s_confirmed_interval;
static esp_err_t s_last_bus_error;
static portMUX_TYPE s_irq_lock = portMUX_INITIALIZER_UNLOCKED;

static void IRAM_ATTR bno080_gpio_isr_handler(void *arg)
{
    portENTER_CRITICAL_ISR(&s_irq_lock);
    s_irq_time = esp_timer_get_time();
    ++s_irq_edges;
    portEXIT_CRITICAL_ISR(&s_irq_lock);
    BaseType_t high_task_wakeup = pdFALSE;
    if (s_bno_task) {
        vTaskNotifyGiveFromISR(s_bno_task, &high_task_wakeup);
        portYIELD_FROM_ISR(high_task_wakeup);
    }
}

unsigned bno080_irq_edges(void)
{
    portENTER_CRITICAL(&s_irq_lock);
    unsigned count = s_irq_edges;
    portEXIT_CRITICAL(&s_irq_lock);
    return count;
}

static esp_err_t bno080_probe_address(uint8_t addr)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(s_cfg.i2c_port, cmd, pdMS_TO_TICKS(50));
    i2c_cmd_link_delete(cmd);
    return ret;
}

esp_err_t bno080_hardware_reset(void)
{
    if (s_cfg.rst_pin != GPIO_NUM_NC) {
        gpio_set_level(s_cfg.rst_pin, 0);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(s_cfg.rst_pin, 1);
        vTaskDelay(pdMS_TO_TICKS(100)); // Sensor boot time
        ESP_LOGI(TAG, "Hardware reset pulse applied.");
    }
    return ESP_OK;
}

bool bno080_data_available(void)
{
    return (gpio_get_level(s_cfg.int_pin) == 0);
}

static esp_err_t shtp_send_packet(uint8_t channel, const uint8_t *payload, uint16_t length)
{
    // All outbound SH-2 commands used here have at most 17 payload bytes.
    uint8_t packet[4 + 17];
    if (length > sizeof(packet) - 4 || !payload || channel >= sizeof(s_sequence_number))
        return ESP_ERR_INVALID_ARG;
    packet[0] = length + 4;
    packet[1] = 0;
    packet[2] = channel;
    packet[3] = s_sequence_number[channel];
    memcpy(packet + 4, payload, length);
    esp_err_t ret = i2c_master_write_to_device(s_cfg.i2c_port, s_active_i2c_addr, packet,
                                               length + 4, pdMS_TO_TICKS(50));
    if (ret == ESP_OK) s_sequence_number[channel]++;
    return ret;
}

static esp_err_t shtp_receive_packet(uint8_t *channel, uint8_t *payload, uint16_t max_payload_len, uint16_t *actual_len)
{
    uint8_t header[4];

    // Read 4-byte SHTP header
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (s_active_i2c_addr << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, header, 4, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(s_cfg.i2c_port, cmd, pdMS_TO_TICKS(50));
    i2c_cmd_link_delete(cmd);

    if (ret != ESP_OK) {
        return ret;
    }

    uint16_t packet_len = (header[1] << 8) | header[0];
    packet_len &= ~0x8000; // Clear MSB continuation flag

    if (!packet_len) return ESP_ERR_NOT_FOUND;
    if (packet_len < 4) {
        return ESP_ERR_INVALID_SIZE;
    }

    *channel = header[2];
    uint16_t body_len = packet_len - 4;

    if (body_len == 0) {
        if (actual_len) *actual_len = 0;
        return ESP_OK;
    }

    // Every I2C read starts with a four-byte header. Subsequent transfers
    // carry a continuation flag and the remaining length including that header.
    bool discard=body_len>max_payload_len || (header[1]&0x80);
    uint8_t scratch[128];
    uint16_t offset=0;
    while (offset<body_len) {
        uint16_t remaining=body_len-offset;
        uint16_t n=remaining>sizeof(scratch) ? sizeof(scratch) : remaining;
        uint8_t repeated[4];
        cmd=i2c_cmd_link_create();
        if (!cmd) return ESP_ERR_NO_MEM;
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd,(s_active_i2c_addr<<1)|I2C_MASTER_READ,true);
        i2c_master_read(cmd,repeated,4,I2C_MASTER_ACK);
        i2c_master_read(cmd,discard ? scratch : payload+offset,n,I2C_MASTER_LAST_NACK);
        i2c_master_stop(cmd);
        ret=i2c_master_cmd_begin(s_cfg.i2c_port,cmd,pdMS_TO_TICKS(50));
        i2c_cmd_link_delete(cmd);
        if (ret!=ESP_OK) return ret;
        uint16_t size=((repeated[1]&0x7f)<<8)|repeated[0];
        if (size!=remaining+4 || repeated[2]!=header[2]) return ESP_ERR_INVALID_SIZE;
        offset+=n;
    }
    if (discard) return ESP_ERR_INVALID_SIZE;
    if (actual_len) *actual_len=body_len;
    return ret;
}

esp_err_t bno080_init(const bno080_config_t *config)
{
    memcpy(&s_cfg, config, sizeof(bno080_config_t));
    s_bno_task = config->notification_task;

    // Configure I2C Master
    i2c_config_t i2c_conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = s_cfg.sda_pin,
        .scl_io_num = s_cfg.scl_pin,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = s_cfg.i2c_freq_hz ? s_cfg.i2c_freq_hz : 400000,
    };
    esp_err_t ret = i2c_param_config(s_cfg.i2c_port, &i2c_conf);
    if (ret != ESP_OK) return ret;

    ret = i2c_driver_install(s_cfg.i2c_port, i2c_conf.mode, 0, 0, 0);
    if (ret != ESP_OK) return ret;

    // C6 encodes the SCL stretch limit as a clock exponent. Allow the
    // BNO08x to stretch across its processing cycle; each API call is still bounded.
    ret = i2c_set_timeout(s_cfg.i2c_port, 20);
    if (ret != ESP_OK) return ret;

    // Configure Reset Pin if present
    if (s_cfg.rst_pin != GPIO_NUM_NC) {
        gpio_config_t rst_io_conf = {
            .pin_bit_mask = (1ULL << s_cfg.rst_pin),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        ret = gpio_config(&rst_io_conf);
        if (ret != ESP_OK) return ret;
        gpio_set_level(s_cfg.rst_pin, 1);
    }

    // Configure INT pin with falling edge interrupt
    gpio_config_t int_io_conf = {
        .pin_bit_mask = (1ULL << s_cfg.int_pin),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE
    };
    ret = gpio_config(&int_io_conf);
    if (ret != ESP_OK) return ret;

    esp_err_t irq_rc=gpio_install_isr_service(0);
    if (irq_rc!=ESP_OK && irq_rc!=ESP_ERR_INVALID_STATE) return irq_rc;
    ret=gpio_isr_handler_add(s_cfg.int_pin,bno080_gpio_isr_handler,NULL);
    if (ret!=ESP_OK) return ret;
    bno080_hardware_reset();

    // Probe I2C address
    if (bno080_probe_address(s_cfg.i2c_addr) == ESP_OK) {
        s_active_i2c_addr = s_cfg.i2c_addr;
        ESP_LOGI(TAG, "Detected BNO080 at configured address 0x%02X", s_active_i2c_addr);
    } else if (bno080_probe_address(BNO080_DEFAULT_I2C_ADDR_A) == ESP_OK) {
        s_active_i2c_addr = BNO080_DEFAULT_I2C_ADDR_A;
        ESP_LOGI(TAG, "Detected BNO080 at fallback address 0x4A");
    } else if (bno080_probe_address(BNO080_DEFAULT_I2C_ADDR_B) == ESP_OK) {
        s_active_i2c_addr = BNO080_DEFAULT_I2C_ADDR_B;
        ESP_LOGI(TAG, "Detected BNO080 at fallback address 0x4B");
    } else {
        ESP_LOGE(TAG, "Failed to communicate with BNO080 on I2C bus!");
        return ESP_ERR_NOT_FOUND;
    }



    ESP_LOGI(TAG, "BNO080 initialized successfully.");
    return ESP_OK;
}

static uint8_t orientation_report;
static uint32_t orientation_interval;
static int64_t feature_query_at;
static bool have_report_sequence;
static uint8_t previous_report_sequence;

static esp_err_t configure_orientation(uint8_t report, uint32_t interval)
{
    uint8_t payload[17]={0xfd,report};
    payload[5]=interval;
    payload[6]=interval>>8;
    payload[7]=interval>>16;
    payload[8]=interval>>24;
    s_retry_after_us = esp_timer_get_time() + 3000000;
    orientation_report=report;
    orientation_interval=interval;
    esp_err_t rc=shtp_send_packet(SHTP_CHAN_CONTROL,payload,sizeof(payload));
    // Service incoming packets between Set Feature and its readback.
    feature_query_at = rc == ESP_OK ? esp_timer_get_time() + 250000 : 0;
    ESP_LOGI(TAG, "Set Feature id=%u requested_us=%lu write=%s", report,
             (unsigned long)interval, esp_err_to_name(rc));
    return rc;
}

esp_err_t bno080_enable_rotation_vector(uint32_t interval)
{
    return configure_orientation(SENSOR_REPORT_ROTATION_VECTOR,interval);
}
esp_err_t bno080_enable_game_rotation_vector(uint32_t interval)
{
    return configure_orientation(SENSOR_REPORT_GAME_ROTATION_VECTOR,interval);
}

esp_err_t bno080_read_sample(imu_sample_raw_t *out, int64_t *time_us, TickType_t timeout)
{
    static uint8_t payload[512];
    static uint16_t pos, length;
    static int64_t base;
    if (pos >= length) {
        // A lost or unwired H_INTN must not prevent all SHTP reads. Wait at
        // most one report period before a bounded I2C read (the hub may stretch SCL).
        bool asserted = bno080_data_available();
        ulTaskNotifyTake(pdTRUE, asserted ? 0 : timeout);
        int64_t now = esp_timer_get_time();
        static unsigned consumed_edges;
        portENTER_CRITICAL(&s_irq_lock);
        unsigned edges = s_irq_edges;
        int64_t irq_time = s_irq_time;
        portEXIT_CRITICAL(&s_irq_lock);
        bool new_edge = edges != consumed_edges;
        consumed_edges = edges;
        bool polling = !new_edge && !bno080_data_available();
        base = new_edge ? irq_time : now;

        if (now >= s_retry_after_us) {
            ESP_LOGW(TAG, "No orientation for 3 s: addr=0x%02x INT_GPIO=%d INT_level=%d "
                     "irq_edges=%u packets=%u polled_packets=%u bus_errors=%u last_bus=%s "
                     "feature_us=%lu; requesting report again",
                     s_active_i2c_addr, s_cfg.int_pin, gpio_get_level(s_cfg.int_pin),
                     edges, s_packets, s_poll_packets, s_bus_errors, esp_err_to_name(s_last_bus_error),
                     (unsigned long)s_confirmed_interval);
            esp_err_t retry = configure_orientation(orientation_report, orientation_interval);
            if (retry != ESP_OK) ESP_LOGW(TAG, "Feature retry failed: %s", esp_err_to_name(retry));
        }
        if (feature_query_at && now >= feature_query_at) {
            const uint8_t query[] = {0xfe, orientation_report};
            feature_query_at = 0;
            esp_err_t query_rc = shtp_send_packet(SHTP_CHAN_CONTROL, query, sizeof(query));
            if (query_rc != ESP_OK) ESP_LOGW(TAG, "Feature readback request: %s", esp_err_to_name(query_rc));
        }
        uint8_t channel;
        pos = length = 0;
        esp_err_t rc = shtp_receive_packet(&channel, payload, sizeof(payload), &length);
        if (rc != ESP_OK) {
            length = 0;
            if (rc != ESP_ERR_NOT_FOUND && rc != ESP_ERR_INVALID_SIZE) {
                ++s_bus_errors;
                s_last_bus_error = rc;
            }
            return rc;
        }
        ++s_packets;
        if (polling) {
            if (++s_poll_packets == 1)
                ESP_LOGW(TAG, "SHTP data available without H_INTN; check GPIO%d. Using host read time.", s_cfg.int_pin);
        }
        if (channel==SHTP_CHAN_EXECUTABLE && length==1 && payload[0]==1) {
            ++s_reset_reports;
            length=0;
            have_report_sequence=false;
            s_confirmed_interval=0;
            rc=configure_orientation(orientation_report,orientation_interval);
            return rc==ESP_OK ? ESP_ERR_NOT_FOUND : rc;
        }
        if (channel==SHTP_CHAN_CONTROL && length>=17 && payload[0]==0xfc) {
            uint32_t interval=le16(payload+5)|((uint32_t)le16(payload+7)<<16);
            if (payload[1] == orientation_report) s_confirmed_interval = interval;
            ESP_LOGI(TAG,"SH-2 feature %u interval %lu us",payload[1],(unsigned long)interval);
        }
        if (channel != SHTP_CHAN_REPORTS || length < 5 || payload[0] != 0xfb) {
            length = 0;
            return ESP_ERR_NOT_FOUND;
        }
        int32_t delta = (int32_t)((uint32_t)le16(payload+1) | ((uint32_t)le16(payload+3) << 16));
        base -= (int64_t)delta * 100;
        pos = 5;
    }
    while (length-pos>=5 && payload[pos]==0xfa) {
        int32_t delta=(int32_t)((uint32_t)le16(payload+pos+1) | ((uint32_t)le16(payload+pos+3)<<16));
        base+=(int64_t)delta*100;
        pos+=5;
    }
    unsigned size=sh2_rotation(payload+pos,length-pos,base,s_local_sample_counter,out,time_us);
    if (!size) { pos=length; return ESP_ERR_INVALID_SIZE; }
    uint8_t seq=payload[pos+1];
    pos+=size;
    if (have_report_sequence) {
        uint8_t step=seq-previous_report_sequence;
        if (!step) return ESP_ERR_NOT_FOUND;
        s_local_sample_counter+=step;
    } else {
        s_local_sample_counter++;
        have_report_sequence=true;
    }
    s_retry_after_us = esp_timer_get_time() + 3000000;
    previous_report_sequence=seq;
    out->seq_num=s_local_sample_counter;
    return ESP_OK;
}

esp_err_t bno080_sleep(void)
{
    const uint8_t sleep_command=3;
    return shtp_send_packet(SHTP_CHAN_EXECUTABLE,&sleep_command,1);
}

esp_err_t bno080_start_calibration(bool cal_accel, bool cal_gyro, bool cal_mag)
{
    // ME-Calibration Command (0x07) via SHTP Control channel
    uint8_t payload[12];
    memset(payload, 0, sizeof(payload));

    payload[0] = SENSOR_REPORT_COMMAND_REQUEST; // 0xF2
    payload[1] = s_command_sequence++;
    payload[2] = SH2_CMD_ME_CALIBRATE; // 0x07
    payload[3] = cal_accel ? 1 : 0;
    payload[4] = cal_gyro ? 1 : 0;
    payload[5] = cal_mag ? 1 : 0;
    payload[6] = 0; // Planar accel

    ESP_LOGI(TAG, "Sending ME Calibration command (Accel: %d, Gyro: %d, Mag: %d)",
             cal_accel, cal_gyro, cal_mag);
    return shtp_send_packet(SHTP_CHAN_CONTROL, payload, sizeof(payload));
}

esp_err_t bno080_save_dcd(void)
{
    uint8_t payload[12]={0};
    payload[0] = SENSOR_REPORT_COMMAND_REQUEST;
    payload[1] = s_command_sequence++;
    payload[2] = SH2_CMD_SAVE_DCD; // 0x06
    payload[3] = 0;

    ESP_LOGI(TAG, "Sending Save Dynamic Calibration Data (DCD) command");
    return shtp_send_packet(SHTP_CHAN_CONTROL, payload, sizeof(payload));
}
