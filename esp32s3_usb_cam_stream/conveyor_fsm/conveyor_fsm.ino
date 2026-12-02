#include "esp_camera.h"
#include "driver/ledc.h"
#include "esp_system.h"
#include "img_converters.h"

#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM   4
#define SIOC_GPIO_NUM   5
#define Y2_GPIO_NUM    11
#define Y3_GPIO_NUM     9
#define Y4_GPIO_NUM     8
#define Y5_GPIO_NUM    10
#define Y6_GPIO_NUM    12
#define Y7_GPIO_NUM    18
#define Y8_GPIO_NUM    17
#define Y9_GPIO_NUM    16
#define VSYNC_GPIO_NUM  6
#define HREF_GPIO_NUM   7
#define PCLK_GPIO_NUM  13

#define WB_MODE     1
#define AEC_VALUE   300
#define AGC_GAIN    0

const int MOTOR_PIN  = 42;
const int POT_PIN    = 1;
const int BUTTON_PIN = 14;
const bool TOGGLE_SWITCH = true;
const int POT_THRESHOLD = 8;
const int BLACK_LEVEL = 25;
const unsigned long SORT_TIME_MS = 2000;
static const uint8_t MAGIC[4] = {'F', 'R', 'A', 'M'};

enum State { IDLE, WAITING, SORTING };
State state = IDLE;

int lastReading = HIGH;
int stableLevel = HIGH;
int prevStable = HIGH;
unsigned long lastChange = 0;
int currentDuty = 0;
int newDuty = 0;
bool cameraReady = false;
bool capturing = false;
int frameBrightness = -1;
int blackBrightness = 0;
bool blackArmed = false;
uint8_t smallFrame[100 * 75 * 2];
unsigned long sortStartTime = 0;
const char *sortDoneReason = "";

const char *stateName(State s) {
  switch (s) {
    case IDLE: return "IDLE";
    case WAITING: return "WAITING";
    case SORTING: return "SORTING";
  }
  return "UNKNOWN";
}

void printTransition(State from, State to, const char *event, const char *action) {
  Serial.println("----------------------------------------");
  Serial.printf("STATE: %s -> %s\n", stateName(from), stateName(to));
  Serial.printf("  event:  %s\n", event);
  Serial.printf("  action: %s\n", action);
}

void motorInit() {
  ledc_timer_config_t t = {};
  t.speed_mode = LEDC_LOW_SPEED_MODE;
  t.duty_resolution = LEDC_TIMER_8_BIT;
  t.timer_num = LEDC_TIMER_1;
  t.freq_hz = 1000;
  t.clk_cfg = LEDC_AUTO_CLK;
  ledc_timer_config(&t);

  ledc_channel_config_t c = {};
  c.gpio_num = MOTOR_PIN;
  c.speed_mode = LEDC_LOW_SPEED_MODE;
  c.channel = LEDC_CHANNEL_1;
  c.timer_sel = LEDC_TIMER_1;
  c.duty = 0;
  c.hpoint = 0;
  ledc_channel_config(&c);
}

void setMotor(int duty) {
  ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

int readPot() {
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(POT_PIN);
  return map(sum / 16, 0, 4095, 0, 255);
}

int toPercent(int duty) {
  return duty * 100 / 255;
}

bool cameraOn() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk  = XCLK_GPIO_NUM;
  config.pin_pclk  = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href  = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn  = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = FRAMESIZE_VGA;
  config.jpeg_quality = 8;
  config.fb_count     = 2;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  if (esp_camera_init(&config) != ESP_OK) return false;

  sensor_t *s = esp_camera_sensor_get();
  s->set_vflip(s, 1);
  s->set_wb_mode(s, WB_MODE);
  s->set_exposure_ctrl(s, 0);
  s->set_aec_value(s, AEC_VALUE);
  s->set_gain_ctrl(s, 0);
  s->set_agc_gain(s, AGC_GAIN);
  return true;
}

void cameraOff() {
  capturing = false;
}

void updateSwitch() {
  int r = digitalRead(BUTTON_PIN);
  if (r != lastReading) {
    lastReading = r;
    lastChange = millis();
  }
  if (millis() - lastChange > 30) stableLevel = r;
}

bool pressEdge() {
  bool edge = (stableLevel == LOW && prevStable == HIGH);
  prevStable = stableLevel;
  return edge;
}

bool checkSwitchOn() {
  updateSwitch();
  if (TOGGLE_SWITCH) return stableLevel == LOW;
  return pressEdge();
}

bool checkSwitchOff() {
  updateSwitch();
  if (TOGGLE_SWITCH) return stableLevel == HIGH;
  return pressEdge();
}

bool checkPotChange() {
  int duty = readPot();
  if (abs(duty - currentDuty) > POT_THRESHOLD) {
    newDuty = duty;
    return true;
  }
  return false;
}

int measureBrightness(camera_fb_t *fb) {
  int w = (fb->width + 7) / 8;
  int h = (fb->height + 7) / 8;
  if (w * h * 2 > (int)sizeof(smallFrame)) return -1;
  if (!jpg2rgb565(fb->buf, fb->len, smallFrame, JPG_SCALE_8X)) return -1;
  long sum = 0;
  for (int i = 0; i < w * h; i++) {
    uint16_t p = (smallFrame[2 * i] << 8) | smallFrame[2 * i + 1];
    int r = ((p >> 11) & 0x1F) << 3;
    int g = ((p >> 5) & 0x3F) << 2;
    int b = (p & 0x1F) << 3;
    sum += (r * 77 + g * 150 + b * 29) >> 8;
  }
  return sum / (w * h);
}

bool checkResistorDetected() {
  if (frameBrightness < 0) return false;
  int b = frameBrightness;
  frameBrightness = -1;
  if (b >= BLACK_LEVEL) {
    blackArmed = true;
    return false;
  }
  if (!blackArmed) return false;
  blackBrightness = b;
  return true;
}

bool checkSortDone() {
  if (frameBrightness >= BLACK_LEVEL) {
    frameBrightness = -1;
    sortDoneReason = "resistor exited camera view";
    return true;
  }
  frameBrightness = -1;
  if (millis() - sortStartTime > SORT_TIME_MS) {
    sortDoneReason = "resistor classified";
    return true;
  }
  return false;
}

void startConveyor() {
  currentDuty = readPot();
  setMotor(currentDuty);
  capturing = cameraReady;
  blackArmed = false;
  frameBrightness = -1;
  char action[96];
  snprintf(action, sizeof(action), "belt motor starts at %d%%, %s",
           toPercent(currentDuty), capturing ? "camera turns on" : "camera not available");
  printTransition(IDLE, WAITING, "switch flipped on", action);
}

void stopConveyor(State from) {
  setMotor(0);
  cameraOff();
  printTransition(from, IDLE, "switch flipped off", "belt motor stops, camera turns off");
}

void updateSpeed() {
  currentDuty = newDuty;
  setMotor(currentDuty);
  char action[64];
  snprintf(action, sizeof(action), "motor PWM changed, belt speed %d%%", toPercent(currentDuty));
  printTransition(WAITING, WAITING, "potentiometer turned", action);
}

void startSorting() {
  sortStartTime = millis();
  blackArmed = false;
  char event[64];
  snprintf(event, sizeof(event), "camera detects resistor (brightness %d)", blackBrightness);
  printTransition(WAITING, SORTING, event, "model begins classifying resistor (placeholder)");
}

void finishSorting() {
  blackArmed = false;
  frameBrightness = -1;
  printTransition(SORTING, WAITING, sortDoneReason,
                  "classification sent to stepper, turntable turns to correct bin (placeholder)");
}

void captureFrame() {
  if (!capturing) return;
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return;
  frameBrightness = measureBrightness(fb);
  uint32_t len = fb->len;
  Serial.write(MAGIC, 4);
  Serial.write((const uint8_t *)&len, 4);
  Serial.write(fb->buf, fb->len);
  esp_camera_fb_return(fb);
}

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  delay(1000);
  Serial.printf("SETUP: reset reason %d (1 power-on, 4 crash, 9 brownout)\n", (int)esp_reset_reason());
  cameraReady = cameraOn();
  Serial.println(cameraReady ? "SETUP: camera initialized" : "SETUP: camera init failed");
  motorInit();
  setMotor(0);
  Serial.println("----------------------------------------");
  Serial.println("STATE: IDLE");
  Serial.println("  action: machine off, waiting for switch");
}

void loop() {
  switch (state) {
    case IDLE:
      if (checkSwitchOn()) {
        startConveyor();
        state = WAITING;
      }
      break;

    case WAITING:
      if (checkSwitchOff()) {
        stopConveyor(WAITING);
        state = IDLE;
      } else if (checkResistorDetected()) {
        startSorting();
        state = SORTING;
      } else if (checkPotChange()) {
        updateSpeed();
      } else {
        captureFrame();
      }
      break;

    case SORTING:
      if (checkSwitchOff()) {
        stopConveyor(SORTING);
        state = IDLE;
      } else if (checkSortDone()) {
        finishSorting();
        state = WAITING;
      } else {
        captureFrame();
      }
      break;
  }
}
