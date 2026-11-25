// ============================================================================
//  esc_telemetry.ino — Đọc Telemetry từ chân T của ESC BLHeli_32 (GOKU G55M)
//
//  Giao thức: KISS / BLHeli_32 ESC Telemetry Protocol
//  Tốc độ: 115200 baud, 8N1, gói tin 10 bytes.
//  Thực hiện qua SoftwareSerial trên Core 0, priority 1 (thấp nhất) để:
//    - Không gây ảnh hưởng đến control_task (Core 1, 500Hz).
//    - Không chèn ép hay làm trễ ngắt của rc_task (Core 0, 500Hz).
// ============================================================================

#include <SoftwareSerial.h>

#ifdef ENABLE_ESC_TELEMETRY

static SoftwareSerial esc_serial;
SemaphoreHandle_t mtx_esc_telem = NULL;
EscTelemetryData shared_esc_telem = {0};

static volatile uint32_t rx_byte_count = 0;
static volatile uint32_t ok_frame_count = 0;
static volatile uint32_t crc_err_count = 0;
static volatile uint8_t  last_rx_byte = 0;
static volatile uint8_t  raw_frame_buf[10] = {0};

// ---- Bảng tính CRC-8 chuẩn BLHeli_32 / KISS (đa thức 0x07) -----------------
static uint8_t esc_telem_update_crc8(uint8_t crc, uint8_t crc_seed) {
  uint8_t crc_u = crc ^ crc_seed;
  for (int i = 0; i < 8; i++) {
    crc_u = (crc_u & 0x80) ? (crc_u << 1) ^ 0x07 : (crc_u << 1);
  }
  return crc_u;
}

static uint8_t esc_telem_calc_crc8(const uint8_t *buf, uint8_t len) {
  uint8_t crc = 0;
  for (int i = 0; i < len; i++) {
    crc = esc_telem_update_crc8(buf[i], crc);
  }
  return crc;
}

// ---- Task đọc Telemetry từ ESC (Core 0, Priority 1) ------------------------
static void esc_telemetry_task(void *pvParameters) {
  esc_serial.begin(115200, SWSERIAL_8N1, PIN_ESC_TELEM_RX, -1, false, 128);
  esc_serial.enableIntTx(false); // Tối ưu timing ngắt cho tốc độ 115200 baud
  // Bật pull-up cho chân RX sau khi begin để đảm bảo mức logic 3.3V nếu chân T là open-drain
  pinMode(PIN_ESC_TELEM_RX, INPUT_PULLUP);

  uint8_t telem_buf[10];
  uint8_t telem_pos = 0;

  for (;;) {
    // Đọc non-blocking từng byte bằng sliding window (tương tự INAV / Betaflight)
    while (esc_serial.available() > 0) {
      uint8_t c = (uint8_t)esc_serial.read();
      rx_byte_count++;
      last_rx_byte = c;

      if (telem_pos < 10) {
        telem_buf[telem_pos++] = c;
      }

      // Khi gom đủ 10 byte thì kiểm tra CRC-8
      if (telem_pos >= 10) {
        for (int i = 0; i < 10; i++) raw_frame_buf[i] = telem_buf[i];

        uint8_t crc = esc_telem_calc_crc8(telem_buf, 9);
        if (crc == telem_buf[9]) {
          // KIỂM TRA TÍNH HỢP LỆ VẬT LÝ:
          // Pin 3S đang cắm thì Volt phải > 5V. 
          // Nếu tất cả các byte đều bằng 0x00 (CRC của chuỗi 0 cũng bằng 0), 
          // đây là hiện tượng chân RX bị kéo xuống 0V hoặc ESC trả toàn 0!
          if (telem_buf[0] == 0 && telem_buf[1] == 0 && telem_buf[2] == 0) {
            telem_pos = 0;
            continue;
          }

          // Gói tin chuẩn thật sự từ ESC!
          if (xSemaphoreTake(mtx_esc_telem, pdMS_TO_TICKS(2)) == pdTRUE) {
            shared_esc_telem.temperature_c   = (int8_t)telem_buf[0];
            shared_esc_telem.voltage_v       = ((telem_buf[1] << 8) | telem_buf[2]) / 100.0f;
            shared_esc_telem.current_a       = ((telem_buf[3] << 8) | telem_buf[4]) / 100.0f;
            shared_esc_telem.consumption_mah = (telem_buf[5] << 8) | telem_buf[6];
            shared_esc_telem.erpm            = ((telem_buf[7] << 8) | telem_buf[8]) * 100;
            shared_esc_telem.rpm             = shared_esc_telem.erpm / 7; // RS2205 có 7 cặp cực
            shared_esc_telem.last_update_ms   = millis();
            shared_esc_telem.valid           = true;
            xSemaphoreGive(mtx_esc_telem);
          }
          ok_frame_count++;
          telem_pos = 0; // Đón frame mới
        } else {
          // Sai CRC: Dịch mảng 1 byte để tìm lại mốc gói tin tiếp theo (sliding window)
          for (int i = 0; i < 9; i++) {
            telem_buf[i] = telem_buf[i + 1];
          }
          telem_pos = 9;
          crc_err_count++;
        }
      }
    }

    // Tần số lấy mẫu ~50Hz (nghỉ 20ms)
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void esc_telemetry_init() {
  mtx_esc_telem = xSemaphoreCreateMutex();
  if (mtx_esc_telem == NULL) {
    Serial.println("Lỗi: Không tạo được Mutex ESC Telemetry!");
    return;
  }

  // Khởi tạo task ở Core 0, Priority 1 (thấp nhất)
  xTaskCreatePinnedToCore(
    esc_telemetry_task,
    "ESC_TLM",
    3072,
    NULL,
    1,
    NULL,
    0
  );
  Serial.printf("ESC Telemetry initialized trên GPIO %d (Core 0, Priority 1)\n", PIN_ESC_TELEM_RX);
}

// Lấy bản sao dữ liệu an toàn từ các task khác
bool esc_telemetry_get(EscTelemetryData *out) {
  if (!out || !mtx_esc_telem) return false;
  if (xSemaphoreTake(mtx_esc_telem, 0) == pdTRUE) {
    *out = shared_esc_telem;
    xSemaphoreGive(mtx_esc_telem);
    return out->valid && (millis() - out->last_update_ms < 1500);
  }
  return false;
}

uint32_t esc_telem_get_rx_bytes() { return rx_byte_count; }
uint32_t esc_telem_get_ok_frames() { return ok_frame_count; }
uint32_t esc_telem_get_crc_errs() { return crc_err_count; }
uint8_t  esc_telem_get_last_byte() { return last_rx_byte; }
void     esc_telem_get_raw(uint8_t out[10]) {
  for (int i = 0; i < 10; i++) out[i] = raw_frame_buf[i];
}

#else

void esc_telemetry_init() {}
bool esc_telemetry_get(EscTelemetryData *out) { return false; }
uint32_t esc_telem_get_rx_bytes() { return 0; }
uint32_t esc_telem_get_ok_frames() { return 0; }
uint32_t esc_telem_get_crc_errs() { return 0; }
uint8_t  esc_telem_get_last_byte() { return 0; }
void     esc_telem_get_raw(uint8_t out[10]) { for (int i = 0; i < 10; i++) out[i] = 0; }

#endif
