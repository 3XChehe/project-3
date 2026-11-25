// MTF-01 MicoLink Protocol Driver
// Giao thuc: MicoLink (goi 0x51 chua ca ToF + Optical Flow trong 1 frame).
// Chi dung telemetry / log; chua tham gia vao vong dieu khien bay kin.
#include <Arduino.h>
#include <HardwareSerial.h>
#include <esp_timer.h>

#ifndef PIN_MTF_RX
#define PIN_MTF_RX 4 
#endif
#ifndef PIN_MTF_TX
#define PIN_MTF_TX 13 
#endif

#define MTF_BAUDRATE 115200
#define MTF_TIMEOUT_MS 200
#define MTF_PARTIAL_TIMEOUT_MS 50
#define MTF_MAX_BYTES_PER_UPDATE 512

// MicoLink protocol defines
// Frame: [0xEF][dev_id][sys_id][msg_id][seq][len][payload...][checksum]
// Header: 6 bytes, payload: len bytes, checksum: 1 byte (sum of all preceding bytes)
#define MTF_MICOLINK_START 0xEF
#define MTF_MICOLINK_HEADER_SIZE 6
#define MTF_MICOLINK_DATA_MSG 0x51 // Combined ToF + Optical Flow data message

#define MTF_MAX_PAYLOAD 64
#define MTF_BUF_SIZE 512

HardwareSerial mtf_uart(1);

static uint8_t mtf_buf[MTF_BUF_SIZE];
static uint16_t mtf_buf_len = 0;
static uint32_t mtf_partial_last_ms = 0;
static uint32_t mtf_distance_mm = 0;
static uint32_t mtf_sample_ms = 0; // Sensor's time_ms from MicoLink payload
static uint8_t mtf_dist_strength = 0;
static uint8_t mtf_precision = 0;
static uint8_t mtf_tof_status = 0;
static int16_t mtf_flow_x = 0;     // int16_t theo chuan MicoLink (pixel displacement/frame)
static int16_t mtf_flow_y = 0;     // int16_t theo chuan MicoLink (pixel displacement/frame)
static uint8_t mtf_flow_qual = 0;
static uint8_t mtf_flow_status = 0;
static uint32_t mtf_last_frame_ms = 0;
static uint32_t mtf_last_range_ms = 0;
static uint32_t mtf_last_flow_ms = 0;
static uint64_t mtf_last_range_us = 0;
static uint64_t mtf_last_flow_us = 0;
static float mtf_flow_dt_sec = 0.02f;   // dt giua 2 frame flow (giay)
static bool mtf_flow_dt_warning = false; // Canh bao dt bat thuong (<0.005s hoac >0.1s)
static bool mtf_new_range = false;       // Co mau moi ToF (trong goi MicoLink 0x51)
static bool mtf_new_flow = false;        // Co mau moi Optical Flow (trong goi MicoLink 0x51)
static bool mtf_has_frame = false;
static uint32_t mtf_frame_count = 0;
static uint32_t mtf_range_frame_count = 0;
static uint32_t mtf_flow_frame_count = 0;
static uint32_t mtf_error_count = 0;
static bool mtf_connected = false;       // Trang thai ket noi MicoLink

#ifdef CALIBRATE_MTF
struct MtfCalibration {
    bool collecting, gap, invalid_range;
    uint32_t count, first_ms, last_ms;
    double sum_x, sum_y, sum_x2, sum_y2, sum_distance;
    int16_t min_x, max_x, min_y, max_y;
    uint32_t min_distance, max_distance;
};
static MtfCalibration mtf_cal = {};

static void mtf_calibration_sample(uint32_t now)
{
    if (!mtf_cal.collecting) return;
    if (mtf_cal.count == 0) {
        mtf_cal.first_ms = now;
        mtf_cal.min_x = mtf_cal.max_x = mtf_flow_x;
        mtf_cal.min_y = mtf_cal.max_y = mtf_flow_y;
        mtf_cal.min_distance = mtf_cal.max_distance = mtf_distance_mm;
    } else {
        if ((uint32_t)(now - mtf_cal.last_ms) > MTF_TIMEOUT_MS) mtf_cal.gap = true;
        if (mtf_flow_x < mtf_cal.min_x) mtf_cal.min_x = mtf_flow_x;
        if (mtf_flow_x > mtf_cal.max_x) mtf_cal.max_x = mtf_flow_x;
        if (mtf_flow_y < mtf_cal.min_y) mtf_cal.min_y = mtf_flow_y;
        if (mtf_flow_y > mtf_cal.max_y) mtf_cal.max_y = mtf_flow_y;
        if (mtf_distance_mm < mtf_cal.min_distance) mtf_cal.min_distance = mtf_distance_mm;
        if (mtf_distance_mm > mtf_cal.max_distance) mtf_cal.max_distance = mtf_distance_mm;
    }
    if (mtf_distance_mm < 10 || mtf_distance_mm > 8000) mtf_cal.invalid_range = true;
    mtf_cal.last_ms = now;
    ++mtf_cal.count;
    mtf_cal.sum_x += mtf_flow_x;
    mtf_cal.sum_y += mtf_flow_y;
    mtf_cal.sum_x2 += (double)mtf_flow_x * mtf_flow_x;
    mtf_cal.sum_y2 += (double)mtf_flow_y * mtf_flow_y;
    mtf_cal.sum_distance += mtf_distance_mm;
}
#endif

// Helpers: doc so little-endian tu buffer
static uint16_t mtf_read_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t mtf_read_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// Retain the suffix after an invalid candidate.
static void mtf_discard_prefix(uint16_t count)
{
    if (count >= mtf_buf_len) {
        mtf_buf_len = 0;
        return;
    }
    mtf_buf_len -= count;
    memmove(mtf_buf, mtf_buf + count, mtf_buf_len);
}

static bool mtf_parse_buffer(uint32_t now, bool expired)
{
    bool got_frame = false;

    while (mtf_buf_len > 0)
    {
        // ====================================================================
        // GIAO THUC MicoLink — Preamble: 0xEF
        // Frame: [0xEF][dev_id][sys_id][msg_id][seq][len][payload...][checksum]
        // Checksum = sum of all bytes from 0xEF to end of payload (inclusive)
        // Goi 0x51: Payload 20 bytes chua dong thoi ToF + Optical Flow
        // ====================================================================
        if (mtf_buf[0] == MTF_MICOLINK_START)
        {
            if (mtf_buf_len < MTF_MICOLINK_HEADER_SIZE)
            {
                if (!expired) break;
                mtf_discard_prefix(1);
                continue;
            }

            const uint8_t payload_len = mtf_buf[5];
            if (payload_len > MTF_MAX_PAYLOAD ||
                (mtf_buf[3] == MTF_MICOLINK_DATA_MSG && payload_len < 20))
            {
                ++mtf_error_count;
                mtf_discard_prefix(1);
                continue;
            }

            const uint8_t frame_len = MTF_MICOLINK_HEADER_SIZE + payload_len + 1;
            if (mtf_buf_len < frame_len)
            {
                if (!expired) break;
                mtf_discard_prefix(1);
                continue;
            }

            uint8_t sum = 0;
            for (uint8_t i = 0; i < frame_len - 1; ++i)
                sum += mtf_buf[i];
            if (sum != mtf_buf[frame_len - 1])
            {
                ++mtf_error_count;
                mtf_discard_prefix(1);
                continue;
            }

            if (!mtf_connected) {
                mtf_connected = true;
                Serial.println(F("[MTF] Phat hien va ket noi thanh cong giao thuc MicoLink!"));
            }

            if (mtf_buf[3] == MTF_MICOLINK_DATA_MSG)
            {
                uint64_t now_us = esp_timer_get_time();
                const uint8_t *p = mtf_buf + MTF_MICOLINK_HEADER_SIZE;
                // MicoLink 0x51 payload layout (20 bytes):
                //   [0..3]  time_ms     (uint32_t) Sensor timestamp (ms)
                //   [4..7]  distance_mm (uint32_t) ToF distance (mm, 0=invalid)
                //   [8]     strength    (uint8_t)  ToF signal strength / quality
                //   [9]     precision   (uint8_t)  ToF precision indicator
                //   [10]    tof_status  (uint8_t)  ToF status (1=valid, 0=invalid)
                //   [11]    reserved    (uint8_t)
                //   [12..13] flow_vel_x (int16_t)  Optical flow velocity X (cm/s @ 1m)
                //   [14..15] flow_vel_y (int16_t)  Optical flow velocity Y (cm/s @ 1m)
                //   [16]    flow_qual   (uint8_t)  Optical flow quality (0-255)
                //   [17]    flow_status (uint8_t)  Optical flow status (1=valid, 0=invalid)
                //   [18..19] reserved
                mtf_sample_ms = mtf_read_u32(p);
                mtf_distance_mm = mtf_read_u32(p + 4);
                mtf_dist_strength = p[8];
                mtf_precision = p[9];
                mtf_tof_status = p[10];
                mtf_flow_x = (int16_t)mtf_read_u16(p + 12);
                mtf_flow_y = (int16_t)mtf_read_u16(p + 14);
                mtf_flow_qual = p[16];
                mtf_flow_status = p[17];
                mtf_last_frame_ms = now;
                mtf_last_range_ms = now;
                mtf_last_flow_ms = now;
                mtf_last_range_us = now_us;

                // Tinh dt_flow bang microsecond voi esp_timer_get_time()
                float dt = 0.0f;
                if (mtf_last_flow_us > 0) {
                    dt = (float)(now_us - mtf_last_flow_us) * 1e-6f;
                }
                bool dt_warn = false;
                // Loc bao ve thoi gian: dt < 0.003s (>300Hz, frame lap) hoac dt > 0.1s (>100ms)
                if (mtf_last_flow_us == 0 || dt < 0.003f || dt > 0.1f) {
                    dt_warn = (mtf_last_flow_us != 0);
                    dt = 0.01f; // Gia tri danh dinh chuan 100Hz cua MicoLink MTF-01 (10ms)
                }
                mtf_flow_dt_sec = dt;
                mtf_flow_dt_warning = dt_warn;
                mtf_last_flow_us = now_us;

                mtf_new_range = true;
                mtf_new_flow = true;
                mtf_has_frame = true;
                ++mtf_range_frame_count;
                ++mtf_flow_frame_count;
                ++mtf_frame_count;
#ifdef CALIBRATE_MTF
                mtf_calibration_sample(now);
#endif
                got_frame = true;
            }
            mtf_discard_prefix(frame_len);
            continue;
        }

        // Byte khong phai mo dau MicoLink (0xEF), loai bo
        mtf_discard_prefix(1);
    }
    return got_frame;
}

static bool mtf_process_byte(uint8_t b, uint32_t now)
{
    if (mtf_buf_len == 0 && b != MTF_MICOLINK_START) return false;
    if (mtf_buf_len >= sizeof(mtf_buf)) {
        mtf_discard_prefix(1);
    }
    mtf_buf[mtf_buf_len++] = b;
    mtf_partial_last_ms = now;
    return mtf_parse_buffer(now, false);
}

void mtf_init()
{
    mtf_uart.setRxBufferSize(512);
    mtf_uart.begin(MTF_BAUDRATE, SERIAL_8N1, PIN_MTF_RX, PIN_MTF_TX);
    for (unsigned int i = 0; i < MTF_MAX_BYTES_PER_UPDATE && mtf_uart.available() > 0; ++i)
        mtf_uart.read();
    mtf_buf_len = 0;
    mtf_partial_last_ms = 0;
    mtf_distance_mm = 0;
    mtf_sample_ms = 0;
    mtf_dist_strength = 0;
    mtf_precision = 0;
    mtf_tof_status = 0;
    mtf_flow_x = 0;
    mtf_flow_y = 0;
    mtf_flow_qual = 0;
    mtf_flow_status = 0;
    mtf_last_frame_ms = 0;
    mtf_last_range_ms = 0;
    mtf_last_flow_ms = 0;
    mtf_last_range_us = 0;
    mtf_last_flow_us = 0;
    mtf_flow_dt_sec = 0.02f;
    mtf_flow_dt_warning = false;
    mtf_new_range = false;
    mtf_new_flow = false;
    mtf_has_frame = false;
    mtf_frame_count = 0;
    mtf_range_frame_count = 0;
    mtf_flow_frame_count = 0;
    mtf_error_count = 0;
    mtf_connected = false;
}

bool mtf_update()
{
    bool got_frame = false;
    uint32_t now = millis();
    if (mtf_buf_len && (uint32_t)(now - mtf_partial_last_ms) > MTF_PARTIAL_TIMEOUT_MS)
    {
        ++mtf_error_count;
        got_frame = mtf_parse_buffer(mtf_partial_last_ms, true);
    }
    for (unsigned int i = 0; i < MTF_MAX_BYTES_PER_UPDATE && mtf_uart.available() > 0; ++i)
    {
        int value = mtf_uart.read();
        if (value < 0)
            break;
        if (mtf_process_byte((uint8_t)value, millis()))
            got_frame = true;
    }
    return got_frame;
}

float mtf_get_distance_m() { return (float)mtf_distance_mm / 1000.0f; }
float mtf_get_distance_cm() { return (float)mtf_distance_mm / 10.0f; }
uint8_t mtf_get_distance_strength() { return mtf_dist_strength; }
int16_t mtf_get_flow_x_raw() { return mtf_flow_x; }
int16_t mtf_get_flow_y_raw() { return mtf_flow_y; }
uint8_t mtf_get_flow_quality() { return mtf_flow_qual; }
uint8_t mtf_get_precision() { return mtf_precision; }
uint8_t mtf_get_tof_status() { return mtf_tof_status; }
uint8_t mtf_get_flow_status() { return mtf_flow_status; }
uint32_t mtf_get_sample_ms() { return mtf_sample_ms; }
uint32_t mtf_get_receive_ms() { return mtf_last_frame_ms; }
uint64_t mtf_get_last_range_us() { return mtf_last_range_us; }
uint64_t mtf_get_last_flow_us() { return mtf_last_flow_us; }
float mtf_get_flow_dt_sec() { return mtf_flow_dt_sec; }
bool mtf_get_flow_dt_warning() { return mtf_flow_dt_warning; }

bool mtf_has_new_range() { return mtf_new_range; }
void mtf_clear_new_range() { mtf_new_range = false; }
bool mtf_has_new_flow() { return mtf_new_flow; }
void mtf_clear_new_flow() { mtf_new_flow = false; }

uint32_t mtf_get_range_frame_count() { return mtf_range_frame_count; }
uint32_t mtf_get_flow_frame_count() { return mtf_flow_frame_count; }

bool mtf_is_distance_valid()
{
    return mtf_has_frame &&
           (uint32_t)(millis() - mtf_last_range_ms) <= MTF_TIMEOUT_MS &&
           mtf_distance_mm >= 10 && mtf_distance_mm <= 8000 &&
           mtf_tof_status != 0;
}

bool mtf_is_flow_valid()
{
    return mtf_has_frame &&
           (uint32_t)(millis() - mtf_last_flow_ms) <= MTF_TIMEOUT_MS &&
           mtf_flow_status != 0 &&
           mtf_flow_qual > 0;
}

bool mtf_is_connected() { return mtf_connected; }
uint32_t mtf_get_frame_count() { return mtf_frame_count; }
uint32_t mtf_get_error_count() { return mtf_error_count; }

#ifdef CALIBRATE_MTF
void mtf_calibrate()
{
    Serial.println("[MTF CAL] Thao canh, ngat nguon ESC neu co the; giu drone va be mat dung yen.");
    Serial.println("[MTF CAL] Cam bien huong xuong be mat co hoa tiet; khong co task bay.");
    Serial.printf("[MTF CAL] Khoang cach chuan: %d mm (0 = khong do offset ToF).\n", MTF_REFERENCE_MM);
    if (MTF_REFERENCE_MM != 0 && (MTF_REFERENCE_MM < 10 || MTF_REFERENCE_MM > 8000)) {
        Serial.println("[MTF CAL] THAT BAI: khoang cach chuan phai la 0 hoac 10..8000 mm.");
        return;
    }

    for (int i = 5; i > 0; --i) {
        Serial.printf("[MTF CAL] Bat dau sau %d giay\n", i);
        uint32_t second_start = millis();
        while ((uint32_t)(millis() - second_start) < 1000U) {
            mtf_update();
            delay(1);
        }
    }
    mtf_cal = {};
    uint32_t errors_start = mtf_error_count;
    uint32_t start = millis();
    mtf_cal.collecting = true;
    while ((uint32_t)(millis() - start) < 15000U) {
        mtf_update();
        if (mtf_cal.count >= 200 && (uint32_t)(mtf_cal.last_ms - mtf_cal.first_ms) >= 5000U) break;
        delay(1);
    }
    mtf_cal.collecting = false;
    uint32_t now = millis();
    uint32_t errors = mtf_error_count - errors_start;
    Serial.printf("[MTF CAL] frames:%lu duration_ms:%lu errors:%lu gap:%d range_invalid:%d\n",
                  (unsigned long)mtf_cal.count,
                  (unsigned long)(mtf_cal.count ? mtf_cal.last_ms - mtf_cal.first_ms : 0),
                  (unsigned long)errors, mtf_cal.gap, mtf_cal.invalid_range);
    if (mtf_cal.count < 200 || (uint32_t)(mtf_cal.last_ms - mtf_cal.first_ms) < 5000U ||
        (uint32_t)(now - mtf_cal.last_ms) > MTF_TIMEOUT_MS ||
        mtf_cal.gap || mtf_cal.invalid_range || errors != 0) {
        Serial.println("[MTF CAL] THAT BAI: du lieu khong du, gian doan, ngoai dai hoac loi parser.");
        return;
    }
    double x = mtf_cal.sum_x / mtf_cal.count, y = mtf_cal.sum_y / mtf_cal.count;
    double var_x = mtf_cal.sum_x2 / mtf_cal.count - x * x;
    double var_y = mtf_cal.sum_y2 / mtf_cal.count - y * y;
    double distance = mtf_cal.sum_distance / mtf_cal.count;
    Serial.printf("[MTF CAL] flow X mean:%.3f std:%.3f min:%ld max:%ld | Y mean:%.3f std:%.3f min:%ld max:%ld\n",
                  x, sqrt(var_x > 0 ? var_x : 0), (long)mtf_cal.min_x, (long)mtf_cal.max_x,
                  y, sqrt(var_y > 0 ? var_y : 0), (long)mtf_cal.min_y, (long)mtf_cal.max_y);
    Serial.printf("[MTF CAL] ToF mean:%.2f mm min:%lu max:%lu | quality:%u flow_status:%u strength:%u precision:%u tof_status:%u\n",
                  distance, (unsigned long)mtf_cal.min_distance, (unsigned long)mtf_cal.max_distance,
                  mtf_flow_qual, mtf_flow_status, mtf_dist_strength, mtf_precision, mtf_tof_status);
    Serial.println("[MTF CAL] Uoc luong chua xac minh do dung yen, don vi flow hay do moi frame; lap lai truoc khi su dung.");
    Serial.printf("#define MTF_FLOW_BIAS_X_RAW %.3ff \r\n#define MTF_FLOW_BIAS_Y_RAW %.3ff \r\n", x, y);
    if (MTF_REFERENCE_MM != 0)
        Serial.printf("#define MTF_TOF_OFFSET_MM %.3ff\n", (double)MTF_REFERENCE_MM - distance);
    else
        Serial.println("[MTF CAL] Chua nhap khoang cach chuan: khong tinh offset ToF.");
    Serial.println("[MTF CAL] Tat CALIBRATE_MTF va nap lai de tro ve firmware thuong.");
}
#endif
