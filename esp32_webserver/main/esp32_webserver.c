#include "driver/uart.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_private/brownout.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "ROBOT_CORE";

// --- ĐỊNH NGHĨA CHÂN UART NỐI SANG STM32 ---
#define UART_PORT UART_NUM_1
#define TXD_PIN 17
#define RXD_PIN 18

// Thời gian tối đa chờ gói tin mới trước khi tự động phanh (250ms = 250.000 us)
#define FAILSAFE_TIMEOUT_US 250000

// --- NHÚNG FILE INDEX.HTML TỪ FLASH ---
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[] asm("_binary_index_html_end");

static esp_timer_handle_t failsafe_timer = NULL;

// --- KHỐI 1: GIAO THỨC ĐÓNG GÓI NHỊ PHÂN (10 BYTES) BẮN SANG STM32 ---
typedef struct __attribute__((packed)) {
  int16_t speed;
  int16_t steer;
  uint8_t enable;
} RobotControlData_t;

uint8_t calculate_checksum(const uint8_t *data, uint8_t length) {
  uint8_t checksum = 0;
  for (uint8_t i = 0; i < length; i++) {
    checksum ^= data[i];
  }
  return checksum;
}

void send_robot_command(int16_t speed, int16_t steer, uint8_t enable) {
  uint8_t tx_buffer[16];
  uint8_t idx = 0;

  tx_buffer[idx++] = 0xAA; // Byte 0: Header 1
  tx_buffer[idx++] = 0x55; // Byte 1: Header 2
  tx_buffer[idx++] = 0x01; // Byte 2: Cmd (0x01 = Điều khiển)
  tx_buffer[idx++] = sizeof(RobotControlData_t); // Byte 3: Len (5 bytes)

  RobotControlData_t data = {.speed = speed, .steer = steer, .enable = enable};
  memcpy(&tx_buffer[idx], &data, sizeof(RobotControlData_t));
  idx += sizeof(RobotControlData_t); // Byte 4..8: Payload (5 bytes)

  // Byte 9: Checksum XOR từ byte Cmd tới hết Payload
  tx_buffer[idx] = calculate_checksum(&tx_buffer[2], idx - 2);
  idx++;

  // Bắn gói tin 10 bytes ra chân TX (GPIO 17) sang STM32
  uart_write_bytes(UART_PORT, (const char *)tx_buffer, idx);
}

// Hàm tự động kích hoạt khi mất tín hiệu từ điện thoại quá 250ms
static void failsafe_timer_callback(void *arg) {
  send_robot_command(0, 0, 0);
  ESP_LOGW(TAG, "[FAILSAFE] Qua 250ms khong nhan du lieu -> Tu dong DUNG XE!");
}

// --- KHỐI 2: XỬ LÝ WEBSOCKET HỨNG TỌA ĐỘ TỪ JOYSTICK ---
static esp_err_t ws_handler(httpd_req_t *req) {
  if (req->method == HTTP_GET) {
    ESP_LOGI(TAG, "-> Dien thoai da bat tay WebSocket thanh cong!");
    return ESP_OK;
  }

  httpd_ws_frame_t ws_pkt;
  uint8_t buf[64] = {0};
  memset(&ws_pkt, 0, sizeof(httpd_ws_frame_t));
  ws_pkt.payload = buf;

  // Đọc frame từ WebSocket
  esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, sizeof(buf) - 1);
  if (ret != ESP_OK) {
    return ret;
  }

  // Nếu điện thoại chủ động đóng tab web -> Dừng xe và tắt timer
  if (ws_pkt.type == HTTPD_WS_TYPE_CLOSE) {
    esp_timer_stop(failsafe_timer);
    send_robot_command(0, 0, 0);
    ESP_LOGW(TAG, "WebSocket dong ket noi -> Da gui lenh DUNG KHAN CAP!");
    return ESP_OK;
  }

  if (ws_pkt.type == HTTPD_WS_TYPE_TEXT && ws_pkt.len > 0) {
    buf[ws_pkt.len] = '\0';
    int speed = 0, steer = 0;

    if (sscanf((char *)buf, "%d,%d", &speed, &steer) == 2) {
      // Giới hạn biên độ an toàn (-100 đến 100) trước khi ép kiểu
      if (speed > 100)
        speed = 100;
      if (speed < -100)
        speed = -100;
      if (steer > 100)
        steer = 100;
      if (steer < -100)
        steer = -100;

      // 1. Bắn UART sang STM32 ngay lập tức
      send_robot_command((int16_t)speed, (int16_t)steer, 1);

      // 2. Gia hạn bộ đếm an toàn (Nếu đang di chuyển thì bật hẹn giờ phanh)
      esp_timer_stop(failsafe_timer);
      if (speed != 0 || steer != 0) {
        esp_timer_start_once(failsafe_timer, FAILSAFE_TIMEOUT_US);
      }

      // 3. Giảm tải log: Chỉ in ra màn hình mỗi 10 gói tin (300ms/lần) hoặc khi
      // về 0
      static uint8_t log_div = 0;
      if ((++log_div >= 10) || (speed == 0 && steer == 0)) {
        ESP_LOGI(TAG, "[JOYSTICK]: Speed = %3d | Steer = %3d", speed, steer);
        log_div = 0;
      }
    }
  }
  return ESP_OK;
}

// Phục vụ trang web index.html khi điện thoại truy cập 192.168.4.1
static esp_err_t index_html_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  size_t html_len = index_html_end - index_html_start;
  // Loại bỏ byte NULL ở cuối file nhúng (nếu có) để tránh lỗi hiển thị trên
  // trình duyệt
  if (html_len > 0 && index_html_start[html_len - 1] == '\0') {
    html_len--;
  }
  httpd_resp_send(req, (const char *)index_html_start, html_len);
  return ESP_OK;
}

void start_webserver(void) {
  httpd_handle_t server = NULL;
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.lru_purge_enable =
      true; // Tự động thu hồi socket cũ khi refresh trang nhiều lần

  if (httpd_start(&server, &config) == ESP_OK) {
    httpd_uri_t uri_index = {.uri = "/",
                             .method = HTTP_GET,
                             .handler = index_html_handler,
                             .user_ctx = NULL};
    httpd_register_uri_handler(server, &uri_index);

    httpd_uri_t uri_ws = {.uri = "/ws",
                          .method = HTTP_GET,
                          .handler = ws_handler,
                          .user_ctx = NULL,
                          .is_websocket = true};
    httpd_register_uri_handler(server, &uri_ws);

    ESP_LOGI(TAG, "Web Server & WebSocket da san sang tai http://192.168.4.1");
  }
}

// --- KHỐI 3: KHỞI TẠO HỆ THỐNG ---
void init_hardware(void) {
  // 1. Khởi tạo bộ hẹn giờ Fail-safe Watchdog
  const esp_timer_create_args_t timer_args = {
      .callback = &failsafe_timer_callback, .name = "failsafe_wdg"};
  ESP_ERROR_CHECK(esp_timer_create(&timer_args, &failsafe_timer));

  // 2. Bật UART1 (TX=17, RX=18, Baud 115200)
  uart_config_t uart_config = {
      .baud_rate = 115200,
      .data_bits = UART_DATA_8_BITS,
      .parity = UART_PARITY_DISABLE,
      .stop_bits = UART_STOP_BITS_1,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
      .source_clk = UART_SCLK_DEFAULT,
  };
  ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_config));
  ESP_ERROR_CHECK(uart_set_pin(UART_PORT, TXD_PIN, RXD_PIN, UART_PIN_NO_CHANGE,
                               UART_PIN_NO_CHANGE));
  ESP_ERROR_CHECK(uart_driver_install(UART_PORT, 256, 0, 0, NULL, 0));

  // 3. Bật Wi-Fi SoftAP
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_ap();

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));

  wifi_config_t wifi_config = {
      .ap =
          {
              .ssid = "ROBOT_BALANCING",
              .ssid_len = strlen("ROBOT_BALANCING"),
              .channel = 1,
              .password = "login=dog",
              .max_connection = 4,
              .authmode = WIFI_AUTH_WPA2_PSK,
          },
  };
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
  ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(40));
}

void app_main(void) {
  
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
      ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);

  init_hardware();
  start_webserver();
  ESP_LOGI(TAG, "=== HE THONG ROBOT ESP32-S3 HOAN TAT! ===");
}