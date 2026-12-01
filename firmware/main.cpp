#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <WiFiUdp.h>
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

#define PAN GPIO_NUM_25
#define TILT GPIO_NUM_26

//
// biến cho wifi
const char *WIFI_SSID = "CEEC_Tenda";
const char *WIFI_PASS = "1denmuoi1";
const uint16_t UDP_PORT = 4210;
WiFiUDP udp;
uint8_t rx_buf[256];
size_t rx_len = 0;
size_t rx_idx = 0;

//
// biến điều khiển
const uint32_t MAX_DUTY_MOTOR = 255;
const uint32_t MAX_DUTY_SERVO = 16383;

volatile uint8_t pan_angle = 90;
volatile uint8_t tilt_angle = 90;

volatile uint8_t steering = 90;
volatile uint8_t speed = 90;
volatile bool last_direction_is_forward = true;

//
// biến cho task
volatile bool is_ai_mode = false;
TaskHandle_t AI_task_handler = NULL;
TaskHandle_t Control_task_handler = NULL;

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

void setup_wheel_direction(float motor_speed)
{
  if (motor_speed == 0.0)
  {
    gpio_set_level(AIN1, last_direction_is_forward);
    gpio_set_level(AIN2, not(last_direction_is_forward));
    gpio_set_level(BIN1, last_direction_is_forward);
    gpio_set_level(BIN2, not(last_direction_is_forward));
    return;
  }

  bool is_going_forward = motor_speed > 0;
  if (is_going_forward != last_direction_is_forward)
  {
    gpio_set_level(AIN1, is_going_forward);
    gpio_set_level(AIN2, not(is_going_forward));
    gpio_set_level(BIN1, is_going_forward);
    gpio_set_level(BIN2, not(is_going_forward));
  }

  last_direction_is_forward = is_going_forward;
}

void setup_wheel_coasting()
{
  gpio_set_level(AIN1, 0);
  gpio_set_level(AIN2, 0);
  gpio_set_level(BIN1, 0);
  gpio_set_level(BIN2, 0);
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

      motor_speed = constrain(motor_speed, 0.4f, 1.0f);
      speed_a = constrain(motor_speed * (1 - pan_loss_normalized), 0.4f, 0.75f);
      speed_b = constrain(motor_speed * (1 + pan_loss_normalized), 0.4f, 0.75f);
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
    // scale lại để dùng tính duty, âm -> vật lệch trái, dương -> vật lệch phải
    pan_loss_normalized = (pan_angle - 90.0) / 90.0;
    pan_loss_normalized = constrain(pan_loss_normalized, -1.0f, 1.0f);

    // công thức thay đổi speed theo loss
    speed_a = constrain(0.35 * (1 - pan_loss_normalized), 0.35f, 0.65f);
    speed_b = constrain(0.35 * (1 + pan_loss_normalized), 0.35f, 0.65f);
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
        tilt_angle = 90;
        steering = 90;
        speed = 90;

        if (is_ai_mode)
        {
          xTaskNotifyGive(AI_task_handler);
        }
        else
        {
          xTaskNotifyGive(Control_task_handler);
        }
      }
      last_require = selected_mode;
    }
  }
}

void AI_task(void *pvParameters)
{
  while (1)
  {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    change_servor_angle();
    setup_wheel_direction(1.0);
    delay(450);
    while (is_ai_mode)
    {
      if (udp.parsePacket() >= 4)
      {
        uint8_t buf[4];
        int n = udp.read(buf, 4);
        if (n == 4 && buf[0] == 0xAA && buf[3] == (uint8_t)(buf[0] ^ buf[1] ^ buf[2]))
        {
          uint8_t new_pan_angle = buf[1];
          uint8_t new_tilt_angle = buf[2];
          int diff_pan = (int)new_pan_angle - (int)pan_angle;
          int diff_tilt = (int)new_tilt_angle - (int)tilt_angle;
          pan_angle = constrain((int)pan_angle + constrain(diff_pan, -4, 4), 0, 180);
          tilt_angle = constrain((int)tilt_angle + constrain(diff_tilt, -4, 4), 0, 180);
          change_servor_angle();
          change_motor_speed();
        }
      }
      vTaskDelay(pdMS_TO_TICKS(1));
      // tránh watchdog vì task sẽ chay liên tục khi bật mode
    }
  }
}

void Control_task(void *pvParameters)
{
  while (1)
  {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    change_servor_angle();
    delay(450);
    while (not is_ai_mode)
    {
      change_motor_speed();
      vTaskDelay(pdMS_TO_TICKS(5));
      // tránh watchdog vì task sẽ chay liên tục khi bật mode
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
  setup_gpio(PWMA);
  setup_gpio(AIN2);
  setup_gpio(AIN1);
  setup_gpio(STBY);
  setup_gpio(BIN1);
  setup_gpio(BIN2);
  setup_gpio(PWMB);

  // SERVO
  setup_gpio(PAN);
  setup_gpio(TILT);

  // Kích hoạt driver, chỗ này phải cần cấp nguồn cho chân VCC (trải nghiệm)
  gpio_set_level(STBY, 1);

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

  // tạo task
  xTaskCreate(AI_task, "AI mode", 4096, NULL, 3, &AI_task_handler);
  xTaskCreate(Control_task, "Control mode", 4096, NULL, 3, &Control_task_handler);

  // đăng kí callback của esp-now, sau tạo task vì có thể lệnh đến trước
  esp_now_register_recv_cb(OnDataRecv);
}

void loop()
{
  vTaskDelay(pdMS_TO_TICKS(1000));
}

// quy ước: A là bánh trái và ngược lại
// quy ước: Pan là trục ngang - Tilt là trục dọc
// quy ước: xe lúc này chỉ đi thẳng nhanh hoặc chậm, muốn chậm hơn có thể giới hạn scale lại (đã add giới hạn 50% speed, có thêm Kp để chỉnh)
// quy ước: motor A-B -> channel_0/1, servo pan-tilt -> channel_2/3