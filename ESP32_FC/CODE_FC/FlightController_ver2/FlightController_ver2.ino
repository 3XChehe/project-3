#include <Arduino.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

#include "config.h"
#include "foundation.h"

static SystemSnapshot snapshot;
static SemaphoreHandle_t snapshot_mutex = nullptr;

// Không chạy task nếu chu kỳ bị làm tròn hoặc nhỏ hơn một tick FreeRTOS.
static bool period_supported(uint32_t period_ms) {
  const TickType_t ticks = pdMS_TO_TICKS(period_ms);
  return ticks > 0 && static_cast<uint64_t>(ticks) * 1000 ==
                          static_cast<uint64_t>(period_ms) * configTICK_RATE_HZ;
}

// Task hiện chỉ đo timing; không đọc cảm biến, điều khiển PID hay xuất ESC.
static void control_task(void *) {
  TimingStats timing;
  const TickType_t delay_ticks = pdMS_TO_TICKS(config::control_period_ms);
  TickType_t wake_tick = xTaskGetTickCount();
  bool scheduled_release = false;
#ifdef DEBUG_FOUNDATION
  uint32_t stack_sample_countdown = 0;
#endif
  for (;;) {
    const TickType_t release_tick = wake_tick;
    const uint64_t start = static_cast<uint64_t>(esp_timer_get_time());
    timing_start(timing, start);
#ifdef DEBUG_FOUNDATION
    if (stack_sample_countdown == 0) {
      timing.stack_remaining_bytes = uxTaskGetStackHighWaterMark(nullptr);
      stack_sample_countdown = config::stack_sample_cycles;
    }
    --stack_sample_countdown;
#endif
    // Snapshot chứa kết quả hoàn tất của vòng trước.
    if (xSemaphoreTake(snapshot_mutex, 0) == pdTRUE) {
      snapshot.control = timing;
      xSemaphoreGive(snapshot_mutex);
    } else {
      ++timing.publish_drops;
    }
    const TickType_t now_tick = xTaskGetTickCount();
    if (static_cast<TickType_t>(now_tick - wake_tick) >= delay_ticks) {
      wake_tick = now_tick;
      ++timing.schedule_resets;
    }
    const TickType_t completion_tick = xTaskGetTickCount();
    timing_finish(timing, static_cast<uint64_t>(esp_timer_get_time()),
                  static_cast<uint64_t>(config::control_period_ms) * 1000);
    if (scheduled_release) timing_deadline(timing, release_tick, completion_tick, delay_ticks);
    scheduled_release = true;
    vTaskDelayUntil(&wake_tick, delay_ticks);
  }
}

// Hai task này là khung chờ, chưa kết nối CRSF hoặc cảm biến.
static void rc_task(void *) {
  const TickType_t delay_ticks = pdMS_TO_TICKS(config::rc_period_ms);
  for (;;) vTaskDelay(delay_ticks);
}

static void sensor_task(void *) {
  const TickType_t delay_ticks = pdMS_TO_TICKS(config::sensor_period_ms);
  for (;;) vTaskDelay(delay_ticks);
}

#ifdef DEBUG_FOUNDATION
static void diagnostics_task(void *) {
  const TickType_t delay_ticks = pdMS_TO_TICKS(config::diagnostics_period_ms);
  for (;;) {
    SystemSnapshot local;
    // Sao chép nhanh rồi nhả mutex trước khi ghi Serial để không giữ khóa khi in.
    if (xSemaphoreTake(snapshot_mutex, 0) == pdTRUE) {
      local = snapshot;
      xSemaphoreGive(snapshot_mutex);
      const TimingStats &t = local.control;
      // Khi thử trên board: tháo cánh, ưu tiên ngắt nguồn ESC; Serial Monitor 500000 baud.
      // Kỳ vọng: armed=NO, flight_state=0 và hai giá trị pos_hold=0.
      Serial.printf("\n[FOUNDATION] armed=%s flight_state=%u (0=unknown) pos_hold_requested=%d pos_hold_active=%d\n",
                    local.armed ? "YES" : "NO", static_cast<unsigned int>(local.flight_state),
                    local.position_hold_requested, local.position_hold_active);
      // Core 2.0.17 kỳ vọng tick_hz=1000, target_us=2000; cycles tăng liên tục.
      Serial.printf("tick_hz=%lu target_us=%lu cycles=%lu\n",
                    static_cast<unsigned long>(configTICK_RATE_HZ),
                    static_cast<unsigned long>(config::control_period_ms * 1000),
                    static_cast<unsigned long>(t.cycles));
      // Kỳ vọng period_us gần 2000; min/max cho thấy jitter, không bảo đảm đúng 2 ms.
      Serial.printf("period_us current=%llu min=%llu max=%llu\n",
                    static_cast<unsigned long long>(t.period_us),
                    static_cast<unsigned long long>(t.min_period_us),
                    static_cast<unsigned long long>(t.max_period_us));
      // Không gồm cập nhật cuối và delay; deadline có độ phân giải tick.
      Serial.printf("work_us measured=%llu max=%llu overruns=%lu deadline_late=%lu deadline_boundary=%lu schedule_resets=%lu snapshot_drops=%lu\n",
                    static_cast<unsigned long long>(t.work_us),
                    static_cast<unsigned long long>(t.max_work_us),
                    static_cast<unsigned long>(t.work_overruns),
                    static_cast<unsigned long>(t.deadline_misses),
                    static_cast<unsigned long>(t.deadline_boundary),
                    static_cast<unsigned long>(t.schedule_resets),
                    static_cast<unsigned long>(t.publish_drops));
      // Theo dõi heap và stack còn trống; chưa có ngưỡng an toàn xác nhận cho firmware hoàn chỉnh.
      Serial.printf("heap_free_bytes=%lu heap_min_bytes=%lu control_stack_min_free_bytes=%lu\n",
                    static_cast<unsigned long>(ESP.getFreeHeap()),
                    static_cast<unsigned long>(ESP.getMinFreeHeap()),
                    static_cast<unsigned long>(t.stack_remaining_bytes));
      Serial.println("IMU/baro/MTF/RC: not initialized; ESC: not initialized; watchdog: not tested");
    }
    vTaskDelay(delay_ticks);
  }
}
#endif

// Chưa khởi tạo chân ESC/RMT; GPIO im lặng không chứng minh ESC đã an toàn.
void setup() {
  Serial.begin(config::serial_baud);
  if (!period_supported(config::control_period_ms) ||
      !period_supported(config::rc_period_ms) ||
      !period_supported(config::sensor_period_ms) ||
      !period_supported(config::diagnostics_period_ms)) {
    Serial.println("INIT ERROR: RTOS tick cannot represent configured periods; DISARMED");
    return;
  }
  snapshot_mutex = xSemaphoreCreateMutex();
  if (snapshot_mutex == nullptr) {
    Serial.println("INIT ERROR: snapshot mutex; DISARMED");
    return;
  }
  TaskHandle_t control_handle = nullptr;
  TaskHandle_t rc_handle = nullptr;
  TaskHandle_t sensor_handle = nullptr;
  TaskHandle_t diagnostics_handle = nullptr;
  bool task_error = xTaskCreate(control_task, "CTRL", 4096, nullptr, 5, &control_handle) != pdPASS ||
                    xTaskCreate(rc_task, "RC", 2048, nullptr, 4, &rc_handle) != pdPASS ||
                    xTaskCreate(sensor_task, "SENSOR", 2048, nullptr, 2, &sensor_handle) != pdPASS;
#ifdef DEBUG_FOUNDATION
  if (!task_error) {
    task_error = xTaskCreate(diagnostics_task, "DIAG", 4096, nullptr, 1, &diagnostics_handle) != pdPASS;
  }
#endif
  if (task_error) {
    // Dừng các task đã tạo nếu quá trình khởi tạo chỉ thành công một phần.
    if (control_handle != nullptr) vTaskDelete(control_handle);
    if (rc_handle != nullptr) vTaskDelete(rc_handle);
    if (sensor_handle != nullptr) vTaskDelete(sensor_handle);
    if (diagnostics_handle != nullptr) vTaskDelete(diagnostics_handle);
    Serial.println("INIT ERROR: task creation; DISARMED");
    return;
  }
  Serial.println("Foundation initialized; DISARMED; ESC outputs not initialized");
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000) > 0 ? pdMS_TO_TICKS(1000) : 1);
}
