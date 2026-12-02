#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFi.h>
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"

uint8_t receiverMac[] = {0xB4, 0xBF, 0xE9, 0xFB, 0x5A, 0x14};

// Khai báo chân kết nối
#define BUTTON GPIO_NUM_23
#define JOY_X_CH ADC_CHANNEL_7 // GPIO 35 -> nối vào 34
#define JOY_Y_CH ADC_CHANNEL_6 // GPIO 34 -> nối và0 35

adc_oneshot_unit_handle_t adc1_handle = NULL;

// Biến dùng cho joystick
const int DEAD_ZONE = 200;
int x_CENTER = 2048, y_CENTER = 2048;
volatile bool require_mode_changing = false;
volatile bool last_require_mode_changing = false;
bool last_btn_state = 1;

// Biến dùng cho esp-now
uint8_t currentChannel = 1;
volatile bool isPaired = false;
uint8_t myControllerMsg[5];

volatile int64_t last_isr_time = 0;
volatile int64_t last_control_time = 0;
const int64_t DEBOUNCE_TIME_US = 200000; // 200ms = 200,000 us
const int64_t CONTROL_TIME_US = 50000;   // 50ms = 50,000 us

void IRAM_ATTR button_interupt_handler(void *arg)
{
  int64_t current_time = esp_timer_get_time();

  if (current_time - last_isr_time > DEBOUNCE_TIME_US)
  {
    require_mode_changing = not require_mode_changing;
    last_isr_time = current_time;
  }
}

void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status)
{
  if (status == ESP_NOW_SEND_SUCCESS)
  {
    isPaired = true; // Đã tìm đúng kênh của xe!
  }
  else
  {
    isPaired = false; // Sai kênh hoặc mất kết nối -> quét lại
  }
}

void setup_button(gpio_num_t btn_gpio)
{
  const gpio_config_t io_conf_in = {
      .pin_bit_mask = (1ULL << btn_gpio),
      .mode = GPIO_MODE_INPUT,
      .pull_up_en = GPIO_PULLUP_ENABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_NEGEDGE};
  gpio_config(&io_conf_in);
}

void setup_esp_now()
{
  WiFi.mode(WIFI_STA);
  esp_now_init();

  esp_now_register_send_cb(OnDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverMac, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);
}

int get_joy_stick_center(adc_channel_t channel)
{
  int sum = 0, val = 0;
  for (int i = 0; i < 16; i++)
  {
    adc_oneshot_read(adc1_handle, channel, &val);
    sum += val;
    esp_rom_delay_us(200);
  }
  return sum / 16;
}

void setup_adc_35x_34y()
{
  const adc_oneshot_unit_init_cfg_t init_config = {
      .unit_id = ADC_UNIT_1,
      .ulp_mode = ADC_ULP_MODE_DISABLE,
  };
  ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc1_handle));

  const adc_oneshot_chan_cfg_t config = {
      .atten = ADC_ATTEN_DB_12,
      .bitwidth = ADC_BITWIDTH_12,
  };
  ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, JOY_X_CH, &config));
  ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, JOY_Y_CH, &config));

  x_CENTER = get_joy_stick_center(JOY_X_CH);
  y_CENTER = get_joy_stick_center(JOY_Y_CH);
}

void autoSyncChannel()
{
  if (!isPaired)
  {
    currentChannel++;
    if (currentChannel > 13)
      currentChannel = 1;
    esp_wifi_set_channel(currentChannel, WIFI_SECOND_CHAN_NONE);
    delay(20);
  }
}

int from_raw_to_angle(int raw, int center)
{
  int error = raw - center;
  float loss = float(error) / center;
  if (error > DEAD_ZONE or error < -DEAD_ZONE)
  {
    if (loss > 1.0f)
      loss = 1.0f;
    if (loss < -1.0f)
      loss = -1.0f;
    return uint8_t(90 + 90 * loss);
  }
  return uint8_t(90);
}

void setup()
{
  Serial.begin(115200);

  setup_button(BUTTON);
  gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
  gpio_isr_handler_add(BUTTON, button_interupt_handler, NULL);

  setup_adc_35x_34y();
  setup_esp_now();
}

void loop()
{
  autoSyncChannel();

  int raw_x = 0, raw_y = 0;
  adc_oneshot_read(adc1_handle, JOY_X_CH, &raw_x); // GPIO 34
  adc_oneshot_read(adc1_handle, JOY_Y_CH, &raw_y); // GPIO 35

  uint8_t steering = from_raw_to_angle(raw_x, x_CENTER);
  uint8_t speed = from_raw_to_angle(-raw_y, -y_CENTER);

  myControllerMsg[0] = 0xAA;
  myControllerMsg[1] = steering;
  myControllerMsg[2] = speed;
  myControllerMsg[3] = require_mode_changing;
  myControllerMsg[4] = myControllerMsg[0] ^ myControllerMsg[1] ^ myControllerMsg[2] ^ myControllerMsg[3];

  // 4. Gửi đi
  /*
  Serial.printf("steering: %d | speed: %d\n", steering, speed);
  Serial.printf("mode change: %d\n", int(require_mode_changing));
  Serial.println();
  */

  int64_t current_time = esp_timer_get_time();

  if (current_time - last_control_time > CONTROL_TIME_US)
  {
    esp_now_send(receiverMac, myControllerMsg, sizeof(myControllerMsg));
    last_control_time = current_time;
  }
}