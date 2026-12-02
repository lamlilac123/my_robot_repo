/*
- Phiên bản firmware này là khi tác giả đã đọc blog về Action Chunking trong Imitation Learning. Từ đó biết về ý tưởng vòng lặp mở và chỉnh sửa tần số điều khiển để phù hợp thực tế hơn.

- Sau khi củng cố kiến thức lại thì tác giả biết về tần suất như sau:
+ tầng lập kế hoạch (VLA, lập kế hoạch dài hạn): 0.1Hz - 5Hz -> chưa học và ứng dụng tới
+ tầng hành động (xuất ra action, như góc và tốc độ): 15Hz - 50Hz -> chính là tầng inference_AI xuất ra góc, hoặc tầng gửi lệnh esp-now
+ tầng điều khiển cấp thấp (truyền PWM mới, như 1000Hz ở motor DC): 500Hz - 20kHz -> tần suất tín hiệu PWM, servo MG996R là ngoại lệ

-> Cần thay đổi:
1. Sửa tần số gửi esp_now bên control_chip từ 50Hz về 20Hz => DONE

2. Cho task General_control chạy tần suất cao với motor DC ~200Hz - 150Hz(5ms - 6.5ms) => phần này PWM_timer đã handle
-> ta chỉ cần handle nó theo tín hiệu thay vì chỉnh tốc độ

3. Gọi hàm change_servo_angle ở tần suất > 20Hz vì đặc trưng phần cứng nhận tính hiệu (nên lồng vào vòng đọc AI_mode) => DONE
-> có độ trễ phản ứng từ 1 - 19ms vì ko dùng interupt -> số từ 50Hz - 25Hz (thỏa cả điều kiện servo lẫn tầng action)
*/

// nếu bị đứng bánh xe thì thử tăng min_speed

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Khai báo chân kết nối
#define PWMA GPIO_NUM_21
#define AIN2 GPIO_NUM_19
#define AIN1 GPIO_NUM_18
#define STBY GPIO_NUM_5
#define BIN1 GPIO_NUM_17
#define BIN2 GPIO_NUM_16
#define PWMB GPIO_NUM_4
#define VCC GPIO_NUM_23

#define PAN GPIO_NUM_25
#define TILT GPIO_NUM_26

//
// biến cho wifi
const char *WIFI_SSID = "CEEC_Tenda";
const char *WIFI_PASS = "1denmuoi1";
const uint16_t UDP_PORT = 4210;
WiFiUDP udp;

//
// biến điều khiển
const uint32_t MAX_DUTY_MOTOR = 255;
const uint32_t MAX_DUTY_SERVO = 16383;
const int64_t CONTROL_PERIOD_US = 20000; // 20ms = 20,000 us

const float AI_BASE = 0.40f; // tốc độ khi vật nằm giữa
const float AI_MAX = 0.60f;  // nâng trần để bánh ngoài chạy nhanh hơn
const float AI_MIN = 0.25f;  // hạ sàn để bánh trong chậm hơn
const float AI_KP = 0.40f;   // gấp đôi độ nhạy bẻ lái

volatile uint8_t pan_angle = 0;
volatile uint8_t tilt_angle = 98;

volatile uint8_t steering = 90;
volatile uint8_t speed = 90;
volatile bool last_direction_is_forward = true;

volatile int64_t last_control_time = 0;

//
// biến cho task
volatile bool is_ai_mode = false;
volatile bool changing_mode = false;
volatile bool wheel_pins_coasting = true;
TaskHandle_t General_control_task_handler = NULL;

void setup_gpio(gpio_num_t out_gpio)
{
  const gpio_config_t io_conf_out = {
      .pin_bit_mask = (1ULL << out_gpio), // GPIO
      .mode = GPIO_MODE_OUTPUT,
      .pull_up_en = GPIO_PULLUP_DISABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_DISABLE // INTERUPT
  };
  gpio_config(&io_conf_out);
}

void setup_pwm_motor(gpio_num_t pwm_A, gpio_num_t pwm_B)
{
  const ledc_timer_config_t ledc_timer = {
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .duty_resolution = LEDC_TIMER_8_BIT, // RESOLUTION 0-255
      .timer_num = LEDC_TIMER_0,           // TIMER
      .freq_hz = 1000,                     // Hz
      .clk_cfg = LEDC_AUTO_CLK};
  ledc_timer_config(&ledc_timer);

  const ledc_channel_config_t ledc_channel_A = {
      .gpio_num = pwm_A, // GPIO
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .channel = LEDC_CHANNEL_0,      // CHANNEL
      .intr_type = LEDC_INTR_DISABLE, // INTERUPT
      .timer_sel = LEDC_TIMER_0,      // TIMER
      .duty = 0,                      // OVERFLOW VALUE
      .hpoint = 0};
  ledc_channel_config(&ledc_channel_A);

  const ledc_channel_config_t ledc_channel_B = {
      .gpio_num = pwm_B, // GPIO
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .channel = LEDC_CHANNEL_1,      // CHANNEL
      .intr_type = LEDC_INTR_DISABLE, // INTERUPT
      .timer_sel = LEDC_TIMER_0,      // TIMER
      .duty = 0,                      // OVERFLOW VALUE
      .hpoint = 0};
  ledc_channel_config(&ledc_channel_B);
}

void setup_pwm_servo(gpio_num_t pwm_PAN, gpio_num_t pwm_TILT)
{
  const ledc_timer_config_t ledc_timer = {
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .duty_resolution = LEDC_TIMER_14_BIT, // RESOLUTION max=16385
      .timer_num = LEDC_TIMER_1,            // TIMER
      .freq_hz = 50,                        // Hz
      .clk_cfg = LEDC_AUTO_CLK};
  ledc_timer_config(&ledc_timer);

  const ledc_channel_config_t ledc_channel_pan = {
      .gpio_num = pwm_PAN, // GPIO
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .channel = LEDC_CHANNEL_2,      // CHANNEL
      .intr_type = LEDC_INTR_DISABLE, // INTERUPT
      .timer_sel = LEDC_TIMER_1,      // TIMER
      .duty = 1229,                   // OVERFLOW VALUE
      .hpoint = 0};
  ledc_channel_config(&ledc_channel_pan);

  const ledc_channel_config_t ledc_channel_tilt = {
      .gpio_num = pwm_TILT, // GPIO
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .channel = LEDC_CHANNEL_3,      // CHANNEL
      .intr_type = LEDC_INTR_DISABLE, // INTERUPT
      .timer_sel = LEDC_TIMER_1,      // TIMER
      .duty = 1229,                   // OVERFLOW VALUE
      .hpoint = 0};
  ledc_channel_config(&ledc_channel_tilt);
}

void setup_wifi()
{
  IPAddress ip(192, 168, 0, 245); // đây là IP tĩnh tự chọn trong UIT Public
  IPAddress gw(192, 168, 0, 1);
  IPAddress mask(255, 255, 255, 0);

  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  WiFi.config(ip, gw, mask);

  if (WIFI_PASS != nullptr && WIFI_PASS[0] != '\0')
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  else
    WiFi.begin(WIFI_SSID);

  delay(50);
  if (WiFi.status() != WL_CONNECTED)
    Serial.print("Không kết nối được wifi");

  Serial.println();
  Serial.print("ESP32 IP: ");
  Serial.println(WiFi.localIP());

  udp.begin(UDP_PORT);
}

///
///
///
///

void setup_wheel_direction(float motor_speed)
{
  if (motor_speed == 0.0)
  {
    gpio_set_level(AIN1, last_direction_is_forward);
    gpio_set_level(AIN2, not(last_direction_is_forward));
    gpio_set_level(BIN1, last_direction_is_forward);
    gpio_set_level(BIN2, not(last_direction_is_forward));
    wheel_pins_coasting = false;
    return;
  }

  bool is_going_forward = motor_speed > 0;
  if (is_going_forward != last_direction_is_forward || wheel_pins_coasting)
  {
    gpio_set_level(AIN1, is_going_forward);
    gpio_set_level(AIN2, not(is_going_forward));
    gpio_set_level(BIN1, is_going_forward);
    gpio_set_level(BIN2, not(is_going_forward));
    last_direction_is_forward = is_going_forward;
    wheel_pins_coasting = false;
  }
}

void setup_wheel_coasting()
{
  gpio_set_level(AIN1, 0);
  gpio_set_level(AIN2, 0);
  gpio_set_level(BIN1, 0);
  gpio_set_level(BIN2, 0);
  wheel_pins_coasting = true;
}

void change_motor_speed()
{
  float pan_loss_normalized, speed_a, speed_b;

  if (not is_ai_mode)
  {
    pan_loss_normalized = ((180 - steering) - 90.0) / 90.0;
    pan_loss_normalized = constrain(pan_loss_normalized, -1.0f, 1.0f);
    float motor_speed = (speed - 90.0) / 90.0;

    if ((pan_loss_normalized != 0.0) or (motor_speed != 0))
    {
      setup_wheel_direction(motor_speed);

      if (motor_speed < 0)
        motor_speed = -1.0 * motor_speed;

      if (motor_speed == 0.0)
      {
        speed_a = constrain(1 - pan_loss_normalized, 0.2f, 0.6f);
        speed_b = constrain(1 + pan_loss_normalized, 0.2f, 0.6f);
      }
      else
      {
        speed_a = constrain(0.4 * (1 - pan_loss_normalized), 0.2f, 0.6f);
        speed_b = constrain(0.4 * (1 + pan_loss_normalized), 0.2f, 0.6f);
      }
    }
    else
    {
      setup_wheel_coasting();
      speed_a = 0.0;
      speed_b = 0.0;
    }
  }
  else
  {
    setup_wheel_direction(1.0); // AI mode chỉ đi tiến, ko đi lùi
    // âm -> vật lệch trái, dương -> vật lệch phải
    pan_loss_normalized = (pan_angle - 90.0) / 90.0;
    pan_loss_normalized = constrain(pan_loss_normalized, -1.0f, 1.0f);

    speed_a = constrain(AI_BASE - AI_KP * pan_loss_normalized, AI_MIN, AI_MAX);
    speed_b = constrain(AI_BASE + AI_KP * pan_loss_normalized, AI_MIN, AI_MAX);
  }

  uint32_t duty_a = uint32_t(speed_a * MAX_DUTY_MOTOR);
  uint32_t duty_b = uint32_t(speed_b * MAX_DUTY_MOTOR);

  ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty_a);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

  ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty_b);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

void change_servor_angle()
{
  // servo MG996R góc 0-(0.5ms), 90-(1.5ms), 180-(2.5ms) -> duty = duty_per_ms * pulse_witdh
  float duty_per_ms = MAX_DUTY_SERVO / 20.0;
  float pan_pulse_witdh = (pan_angle / 90.0) + 0.5;
  float tilt_pulse_witdh = (tilt_angle / 90.0) + 0.5;

  uint32_t pan_duty_val = duty_per_ms * pan_pulse_witdh;
  uint32_t tilt_duty_val = duty_per_ms * tilt_pulse_witdh;

  ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, pan_duty_val);
  ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, tilt_duty_val);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3);
}

///
///
///
///

void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len)
{
  static bool last_require = true; // true: AI mode, false: Control mode
  if (len == 5 && incomingData[0] == 0xAA)
  {
    uint8_t checksum = incomingData[0] ^ incomingData[1] ^ incomingData[2] ^ incomingData[3];

    if (incomingData[4] == checksum)
    {
      steering = incomingData[1];
      speed = incomingData[2];
      bool selected_mode = incomingData[3];

      if (last_require != selected_mode)
      {
        is_ai_mode = selected_mode;

        pan_angle = 90;
        tilt_angle = 98;
        steering = 90;
        speed = 90;

        last_require = selected_mode;
        changing_mode = true;
      }
    }
  }
}

void General_control_task(void *pvParameters)
{
  // nếu là AI mode thì đọc data từ UDP, nếu là Control mode thì đọc data từ esp-now. Chỉ cần thay đổi biến global và đổi mode
  while (1)
  {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (changing_mode)
    {
      change_servor_angle();  // chỉnh servo về 90-90
      setup_wheel_coasting(); // chỉnh motor về 0-0
      ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
      ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
      ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
      ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
      changing_mode = false;
      delay(450); // delay 450ms để cho servo về vị trí ổn định -> giảm tải và ngốn dòng
    }

    int64_t current_time = esp_timer_get_time();
    if (is_ai_mode)
    {
      if ((current_time - last_control_time >= CONTROL_PERIOD_US) && (udp.parsePacket() >= 4))
      {
        last_control_time = current_time;

        uint8_t buf[4];
        int n = udp.read(buf, 4);
        if (n == 4 && buf[0] == 0xAA && buf[3] == (uint8_t)(buf[0] ^ buf[1] ^ buf[2]))
        {
          uint8_t new_pan_angle = buf[1];
          uint8_t new_tilt_angle = buf[2];
          int diff_pan = (int)new_pan_angle - (int)pan_angle;
          int diff_tilt = (int)new_tilt_angle - (int)tilt_angle;
          pan_angle = constrain((int)pan_angle + constrain(diff_pan, -8, 8), 0, 180);
          tilt_angle = constrain((int)tilt_angle + constrain(diff_tilt, -8, 8), 0, 180);
          change_servor_angle(); // chung tần số với inference
          change_motor_speed();  // chuyển qua chạy 20ms luôn vì lý thuyết 1kHz đã dc PWM_timer handless
        }
      }
    }
    else
    {
      if (current_time - last_control_time >= CONTROL_PERIOD_US)
      {
        last_control_time = current_time;
        change_motor_speed();
      }
    }
  }
}

void setup()
{
  // thiết lập các kết nối Serial - Wifi - esp_now
  Serial.begin(115200);
  setup_wifi();
  if (esp_now_init() != ESP_OK)
  {
    Serial.println("Lỗi khởi tạo ESP-NOW");
    return;
  }

  // MOTOR
  setup_gpio(AIN2);
  setup_gpio(AIN1);
  setup_gpio(STBY);
  setup_gpio(BIN1);
  setup_gpio(BIN2);
  setup_gpio(VCC);

  // Kích hoạt driver, chỗ này phải cần cấp nguồn cho chân VCC
  gpio_set_level(STBY, 1);
  gpio_set_level(VCC, 1);

  // setup PWM_motor, dùng timer_0, channel_0/1
  setup_pwm_motor(PWMA, PWMB);

  // set tốc độ mặc định ban đầu là 0
  ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
  ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);

  // setup PWM_servo, dùng timer_1, channel_2/3
  setup_pwm_servo(PAN, TILT);

  // set hướng xoay bánh cố định vì xe chỉ đi tiến nhanh chậm. có thể chỉnh base_speed
  setup_wheel_direction(1.0);
  change_servor_angle();
  delay(450); // delay 450ms để servo về vị trí ổn định -> giảm tải và ngốn dòng

  // tạo task
  xTaskCreate(General_control_task, "General control task", 4096, NULL, 4, &General_control_task_handler);

  // đăng kí callback của esp-now, sau tạo task vì có thể lệnh đến trước
  esp_now_register_recv_cb(OnDataRecv);
}

void loop()
{
  if (General_control_task_handler != NULL)
    xTaskNotifyGive(General_control_task_handler);

  vTaskDelay(pdMS_TO_TICKS(1)); // tránh watchdog reset, delay 1ms để task khác chạy
}

// quy ước: A là bánh trái và ngược lại
// quy ước: Pan là trục ngang - Tilt là trục dọc
// quy ước: xe lúc này chỉ đi thẳng nhanh hoặc chậm, muốn chậm hơn có thể giới hạn scale lại (đã add giới hạn 50% speed, có thêm Kp để chỉnh)
// quy ước: motor A-B -> channel_0/1, servo pan-tilt -> channel_2/3