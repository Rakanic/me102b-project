// VisionController (ESP32-S3-CAM)
//  - Conveyor: PI speed control, pot sets speed, switch turns belt + camera on/off
//  - Resistor recognition runs entirely on this board (no computer needed):
//    every frame is read with the colour-band reader (ResistorVision.h, colours from
//    calibration in palette.h). A resistor is followed while the belt carries it
//    through the image; when it leaves, its readings are voted on and the bin for
//    that value (SortValues.h) is sent over ESP-NOW to the motor board.
//  - Serial commands for testing (see printHelp)
//
// Board settings: ESP32S3 Dev Module, USB CDC On Boot: Enabled, PSRAM: OPI PSRAM,
// Core Debug Level: None. Keep ESPNowConfig.h, ResistorVision.h, palette.h and
// SortValues.h in this folder.

#include <Arduino.h>
#include <Preferences.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "ESPNowConfig.h"
#include "hal/usb_serial_jtag_ll.h"
#include "esp_rom_sys.h"
#include "ResistorVision.h"
#include "SortValues.h"

// Pins ------------------------------------------------
#define AIN1  41   // DRV8833 AIN1 (PWM)
#define AIN2  42   // DRV8833 AIN2
#define ENC_A 47   // encoder phase A
#define POT   1    // speed pot wiper (ADC1, works with Wi-Fi on)
#define SW    44   // on/off switch to GND

// Camera pins for this board (identical to CAMERA_MODEL_ESP32S3_EYE)
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM  4
#define SIOC_GPIO_NUM  5
#define Y9_GPIO_NUM    16
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    18
#define Y6_GPIO_NUM    12
#define Y5_GPIO_NUM    10
#define Y4_GPIO_NUM    8
#define Y3_GPIO_NUM    9
#define Y2_GPIO_NUM    11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM  7
#define PCLK_GPIO_NUM  13

// Motor (turntable) board station MAC
uint8_t motorMAC[] = {0x28, 0x84, 0x85, 0x5A, 0xDB, 0x30};

// Conveyor settings -------------------------------------
#define DEBUG_PLOT 0          // 1 = print target/speed
const int   PWM_FREQ = 20000; // 20 kHz, inaudible
const int   PWM_RES  = 8;
const int   PWM_CH   = 2;     // channel 0/timer 0 are left for the camera clock
const float MAX_CPS  = 1000;  // counts/sec at full speed (your calibrated value)
const float KP = 0.5;
const float KI = 2.0;
const int   DT_MS = 20;
const int   DEBOUNCE_MS = 30;

// Camera settings (locked so colours stay stable) ------
#define LOCK_CAMERA 1
#define WB_MODE     1    // 1 sunny, 2 cloudy, 3 office, 4 home
// Exposure and gain start from these defaults and can be changed over serial
// ("s aec <0-1200>", "s gain <0-30>"); the values are saved in flash with the params.
#define AEC_VALUE   450  // exposure, 0-1200 (the palette was calibrated at 450)
#define AGC_GAIN    0    // analog gain, 0-30

// Vision settings ---------------------------------------
// The resistor lies roughly horizontal (across the belt) and is carried through the image.
#define NUM_CLASSES   6     // turntable bins 0-5
static_assert(NUM_CLASSES == NUM_BINS, "bin count differs from ESPNowConfig.h");
#define FRAME_W       320   // QVGA
#define FRAME_H       240
#define SWAP_RGB565   0     // set to 1 if colours look wrong
const int   TRACK_END_FRAMES = 3;   // body gone this many frames in a row = the resistor has left
const int   TRACK_JUMP_PX    = 80;  // body this far from where it was = a different resistor
// Decision when a resistor leaves: frames that read a value count for that value's bin.
// The bin with the most such frames wins if it has more of them than the frames that
// could not be read, more than any other bin, and at least MIN_VOTES.
const int   MIN_VOTES        = 2;
const int   MIN_FULL_VIEWS   = 3;   // fewer full views and nothing read: ignore (edge flicker)

// Settings changed over serial ("s"), saved in flash
struct Params {
  int16_t aec;   // camera exposure (0-1200), applied live
  int16_t gain;  // camera analog gain (0-30), applied live
};
const Params DEFAULT_PARAMS = {AEC_VALUE, AGC_GAIN};
const int PARAMS_VERSION = 3;
Params P = DEFAULT_PARAMS;

// Shared state ------------------------------------------
volatile long count = 0;
volatile bool switchChanged = false;
volatile bool wantCamera = false;      // set by state machine, acted on by camera task
volatile bool benchCamera = false;     // "o" command: camera on without the belt, for calibration
volatile int benchBelt = 0;            // "m" command: belt speed in % without the switch (0 = off)
volatile float beltCps = 0;            // measured belt speed (encoder counts/s)
volatile bool sendDone = false;        // set by ESP-NOW send callback
volatile bool sendOk = false;

// Motor link: one bin at a time. A bin is sent, then nothing else is sent until the
// motor board reports DONE (or the command times out / fails).
const unsigned long START_TIMEOUT_MS = 1000;   // no STARTED this long after sending: resend
const unsigned long MOVE_TIMEOUT_MS  = 15000;  // no DONE this long after STARTED: give up
const unsigned long BUSY_RETRY_MS    = 500;    // motor said BUSY: resend after this
const int MAX_RESENDS = 3;
QueueHandle_t statusQueue;             // SortStatus from the motor board (receive callback -> loop)
QueueHandle_t testQueue;               // bins from the w<k> command (camera task -> loop)
bool motorBusy = false;                // a command is out and not DONE yet
SortCommand pending;                   // the command that is out
uint32_t nextSeq = 1;
unsigned long sentAtMs = 0, startedAtMs = 0, retryAtMs = 0;
bool motorStarted = false;
int resends = 0;

QueueHandle_t resultQueue;             // recognised classes: camera task -> loop
QueueHandle_t cmdQueue;                // serial command lines: loop -> camera task
struct CmdLine { char s[48]; };
bool espNowReady = false;
Preferences prefs;

long lastCount = 0;
unsigned long lastTime = 0;
float integral = 0;
int state = 1;                         // 1 = OFF, 2 = RUNNING

// Vision data (only touched by the camera task, after setup)
rv::Reader reader;                     // the colour-band reader
rv::Lab8 *labLut = nullptr;            // RGB565 -> Lab table, 64K entries (PSRAM)

// Serial output -------------------------------------------
// The Arduino USB serial driver (HWCDC) in core 3.0.7 loses bytes and can stall
// for good when a lot of data goes out. So after setup, all output (text and
// snapshots) bypasses it and is written straight into the USB-serial hardware's
// 64-byte transmit FIFO, one packet at a time, only when the FIFO has room.
// Text lines are queued by say() (never blocks, any core) and written only by the
// camera task, so they can't land inside a snapshot and the motor loop never waits.
// Without a computer reading the port (power-only USB, or no serial monitor open), the
// first write waits 500 ms, then output is dropped at once until the host reads again,
// so running standalone never slows the camera.
bool serialWriteAll(const uint8_t *p, size_t n) {  // gives up if the host stops reading
  static bool noHost = false;
  unsigned long lastProgress = millis();
  int spins = 0;
  while (n) {
    if (!usb_serial_jtag_ll_txfifo_writable()) {
      if (noHost || millis() - lastProgress > 500) { noHost = true; return false; }  // no viewer reading
      if (++spins < 200) esp_rom_delay_us(10);            // packet leaves in well under 1 ms
      else { spins = 0; vTaskDelay(1); }                  // let other tasks run
      continue;
    }
    noHost = false;
    uint32_t w = usb_serial_jtag_ll_write_txfifo(p, min(n, (size_t)64));
    usb_serial_jtag_ll_txfifo_flush();
    p += w;
    n -= w;
    lastProgress = millis();
  }
  return true;
}

struct LogLine { char s[160]; };
QueueHandle_t logQueue = nullptr;

void say(const char *fmt, ...) {
  LogLine l;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(l.s, sizeof(l.s), fmt, ap);
  va_end(ap);
  if (logQueue) xQueueSend(logQueue, &l, 0);  // full queue: line dropped, never blocks
}

void flushLog() {  // camera task only
  LogLine l;
  while (xQueueReceive(logQueue, &l, 0) == pdTRUE) serialWriteAll((const uint8_t *)l.s, strlen(l.s));
}


// Interrupts / events -----------------------------------
void IRAM_ATTR onEncoder() { count = count + 1; }
void IRAM_ATTR onSwitch()  { switchChanged = true; }

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
#else
void OnDataSent(const uint8_t *mac, esp_now_send_status_t status) {
#endif
  sendOk = (status == ESP_NOW_SEND_SUCCESS);  // success = motor board acknowledged
  sendDone = true;
}

// Status from the motor board (Wi-Fi task: no prints, just queue it)
void OnDataReceived(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (memcmp(info->src_addr, motorMAC, 6) != 0 || len != sizeof(SortStatus)) return;
  SortStatus st;
  memcpy(&st, data, sizeof(st));
  xQueueSend(statusQueue, &st, 0);
}

// Setup ------------------------------------------------
void setup() {
  logQueue = xQueueCreate(48, sizeof(LogLine));
  Serial.begin(115200);
  delay(1500);

  pinMode(SW, INPUT_PULLUP);
  attachInterrupt(SW, onSwitch, CHANGE);

  pinMode(AIN2, OUTPUT);
  digitalWrite(AIN2, LOW);
  ledcAttachChannel(AIN1, PWM_FREQ, PWM_RES, PWM_CH);

  pinMode(ENC_A, INPUT_PULLUP);
  attachInterrupt(ENC_A, onEncoder, CHANGE);

  resultQueue = xQueueCreate(4, sizeof(int32_t));
  statusQueue = xQueueCreate(8, sizeof(SortStatus));
  testQueue = xQueueCreate(8, sizeof(int32_t));
  nextSeq = esp_random() | 1;  // fresh start after a reboot, so the motor board never sees an old seq as a resend
  cmdQueue = xQueueCreate(4, sizeof(CmdLine));

  espNowReady = ESPNowInit(motorMAC) &&
                CheckESP(esp_now_register_send_cb(OnDataSent), "Register send callback") &&
                CheckESP(esp_now_register_recv_cb(OnDataReceived), "Register receive callback");
  if (!espNowReady) say("ESP-NOW unavailable: recognition runs, nothing is sent\n");

  prefs.begin("sorter", false);
  loadParams();
  labLut = (rv::Lab8 *)ps_malloc(65536 * sizeof(rv::Lab8));
  if (!labLut) {
    say("No PSRAM: colour table not allocated, recognition off\n");
  } else {
    reader.begin(labLut);  // builds the colour table (~1 s)
    uint32_t ohms[NUM_SORT_VALUES];
    for (int i = 0; i < NUM_SORT_VALUES; i++) ohms[i] = SORT_VALUES[i].ohms;
    if (!reader.setValues(ohms, NUM_SORT_VALUES)) say("Warning: a sort value needs a colour that isn't calibrated\n");
  }
  printParams();
  printHelp();

  // Camera + recognition run on core 0 so they never block the motor loop (core 1)
  xTaskCreatePinnedToCore(cameraTask, "camera", 8192, NULL, 1, NULL, 0);

  motor_off();
  camera_off();
}

// Main state machine ------------------------------------
void loop() {
  CheckSerialCommands();
  CheckForSendResult();
  CheckForMotorStatus();
  CheckMotorTimeouts();
  if (!motorBusy) {  // only one command out at a time; the next waits for DONE
    int32_t bin;
    if (xQueueReceive(testQueue, &bin, 0) == pdTRUE) SendBinCommand(bin);
  }

  switch (state) {
    case 1:  // OFF (the "m" command can still run the belt for testing)
      if (CheckForSwitchOn()) {
        benchBelt = 0;
        camera_on();
        motor_on();
        say("System ON\n");
        state = 2;
      } else {
        int32_t cls;
        if (benchBelt > 0 && !motorBusy && CheckForResistor(cls)) SendBinCommand(cls);
        RunBenchBelt();
      }
      break;

    case 2:  // RUNNING
      if (CheckForSwitchOff()) {
        motor_off();
        camera_off();
        say("System OFF\n");
        state = 1;
      } else {
        int32_t cls;
        if (!motorBusy && CheckForResistor(cls)) SendBinCommand(cls);  // others wait in resultQueue
        run_motor_control();
      }
      break;
  }
}

// Belt without the switch ("m<pct>"): resistors are read and their bins sent, as when running
void RunBenchBelt() {
  static bool running = false;
  if (benchBelt > 0) {
    if (!running) { motor_on(); running = true; }
    run_motor_control();
  } else if (running) {
    motor_off();
    running = false;
    beltCps = 0;
  }
}

// Events ------------------------------------------------
bool CheckForResistor(int32_t &cls) {
  return xQueueReceive(resultQueue, &cls, 0) == pdTRUE;
}

// Radio-level result of the last send (the motor board's radio received it, or not)
void CheckForSendResult() {
  if (!sendDone) return;
  sendDone = false;
  if (sendOk || !motorBusy) return;
  if (resends < MAX_RESENDS) {
    resends++;
    say("Not received by motor board, resending bin %ld (try %d)\n", (long)pending.bin, resends + 1);
    TransmitPending();
  } else {
    say("Motor FAILED: bin %ld not received after %d tries, dropped\n", (long)pending.bin, resends + 1);
    motorBusy = false;
  }
}

void TransmitPending() {
  esp_now_send(motorMAC, reinterpret_cast<const uint8_t *>(&pending), sizeof(pending));
  sentAtMs = millis();
}

bool SendBinCommand(int32_t bin) {
  if (!espNowReady || motorBusy || bin < 0 || bin >= NUM_CLASSES) return false;
  pending = {nextSeq++, bin};
  motorBusy = true;
  motorStarted = false;
  resends = 0;
  retryAtMs = 0;
  TransmitPending();
  say("Sent: bin %ld (seq %lu)\n", (long)bin, (unsigned long)pending.seq);
  return true;
}

// Replies from the motor board
void CheckForMotorStatus() {
  SortStatus st;
  while (xQueueReceive(statusQueue, &st, 0) == pdTRUE) {
    if (!motorBusy || st.seq != pending.seq) continue;  // late reply to an old command
    unsigned long now = millis();
    switch (st.state) {
      case SORT_STARTED:
        if (!motorStarted) say("Motor STARTED bin %ld (%lu ms after send)\n", (long)st.bin, now - sentAtMs);
        motorStarted = true;
        startedAtMs = now;
        break;
      case SORT_DONE:
        say("Motor DONE: bin %ld (move %lu ms, total %lu ms)\n", (long)st.bin,
            motorStarted ? now - startedAtMs : 0, now - sentAtMs);
        motorBusy = false;
        break;
      case SORT_BUSY:
        say("Motor BUSY, resending bin %ld in %lu ms\n", (long)st.bin, BUSY_RETRY_MS);
        retryAtMs = now + BUSY_RETRY_MS;
        break;
      case SORT_INVALID:
        say("Motor rejected bin %ld (invalid)\n", (long)st.bin);
        motorBusy = false;
        break;
      case SORT_NOT_READY:
        say("Motor NOT READY (zero + auto on the motor board, or move stopped): bin %ld dropped\n", (long)st.bin);
        motorBusy = false;
        break;
    }
  }
}

// Lost packets/replies: resend the same seq (the motor board won't move twice for it)
void CheckMotorTimeouts() {
  if (!motorBusy) return;
  unsigned long now = millis();
  if (retryAtMs && (long)(now - retryAtMs) >= 0) {  // after BUSY
    retryAtMs = 0;
    TransmitPending();
  } else if (!motorStarted && now - sentAtMs > START_TIMEOUT_MS) {
    if (resends < MAX_RESENDS) {
      resends++;
      say("No reply from motor board, resending bin %ld (try %d)\n", (long)pending.bin, resends + 1);
      TransmitPending();
    } else {
      say("Motor FAILED: no reply for bin %ld, dropped\n", (long)pending.bin);
      motorBusy = false;
    }
  } else if (motorStarted && now - startedAtMs > MOVE_TIMEOUT_MS) {
    say("Motor TIMEOUT: bin %ld started but not DONE after %lu s\n", (long)pending.bin, MOVE_TIMEOUT_MS / 1000);
    motorBusy = false;
  }
}

// Serial input: lines are handed to the camera task ----
void CheckSerialCommands() {
  static CmdLine line;
  static int n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch != '\n') {
      if (n < (int)sizeof(line.s) - 1) line.s[n++] = ch;
      continue;
    }
    line.s[n] = 0;
    n = 0;
    if (xQueueSend(cmdQueue, &line, 0) != pdTRUE) say("Busy, command dropped\n");
  }
}

// Switch (debounced) ------------------------------------
bool switchState() {
  static bool stable = false;
  static unsigned long changedAt = 0;
  if (switchChanged) {
    switchChanged = false;
    changedAt = millis();
  }
  if (millis() - changedAt > DEBOUNCE_MS) {
    stable = (digitalRead(SW) == LOW);  // closed switch pulls pin to GND = ON
  }
  return stable;
}

bool CheckForSwitchOn()  { return switchState() == true; }
bool CheckForSwitchOff() { return switchState() == false; }

// Motor -------------------------------------------------
void motor_on() {
  integral = 0;
  lastCount = count;
  lastTime = millis();
}

void motor_off() {
  ledcWrite(AIN1, 0);
  integral = 0;
}

void run_motor_control() {
  unsigned long now = millis();
  if (now - lastTime < DT_MS) return;
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  long c = count;
  float speed = (c - lastCount) / dt;
  lastCount = c;

  beltCps = speed;
  float target = state == 1 ? benchBelt / 100.0f : analogRead(POT) / 4095.0f;  // "m" sets it when the switch is off
  float err = target - speed / MAX_CPS;
  float u = target + KP * err + KI * integral;

  if (target < 0.02) {          // pot near zero: stop
    u = 0;
    integral = 0;
  } else if (target > 0.98) {   // pot near max: full PWM
    u = 1;
    integral = 0;
  } else if (u > 0 && u < 1) {  // anti-windup
    integral += err * dt;
  }
  u = constrain(u, 0.0, 1.0);
  ledcWrite(AIN1, (int)(u * 255));

#if DEBUG_PLOT
  say("target:%.0f,speed:%.0f\n", target * MAX_CPS, speed);
#endif
}

// Camera ------------------------------------------------
void camera_on()  { wantCamera = true; }
void camera_off() { wantCamera = false; xQueueReset(resultQueue); }

bool startCamera() {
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
  config.pixel_format = PIXFORMAT_RGB565;  // raw pixels for on-board processing
  config.frame_size   = FRAMESIZE_QVGA;    // 320x240
  config.fb_count     = 2;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  // The camera driver logs from its own small-stack task (cam_task); on core 3.3.0 that
  // write overflows the task's stack and reboots the board. Keep the driver quiet.
  // (Build with core 3.0.7: on 3.3.0 no frames arrive at all. See tools/flash.sh.)
  esp_log_level_set("cam_hal", ESP_LOG_NONE);
  esp_log_level_set("camera", ESP_LOG_NONE);
  if (esp_camera_init(&config) != ESP_OK) return false;

  // Sensor settings are lost on deinit, so reapply them on every start
  sensor_t *s = esp_camera_sensor_get();
  s->set_vflip(s, 1);  // set to 0 if the image comes out upside down

#if LOCK_CAMERA
  s->set_wb_mode(s, WB_MODE);     // fixed white-balance preset instead of auto
  s->set_exposure_ctrl(s, 0);     // auto exposure off
  s->set_aec_value(s, P.aec);
  s->set_gain_ctrl(s, 0);         // auto gain off
  s->set_agc_gain(s, P.gain);
#endif
  return true;
}

// Vision: pixels ----------------------------------------
inline void getPixel(const camera_fb_t *fb, int x, int y, int &r, int &g, int &b) {
  const uint8_t *q = fb->buf + 2 * (y * fb->width + x);
  uint16_t p = SWAP_RGB565 ? (q[1] << 8) | q[0] : (q[0] << 8) | q[1];
  r = (p >> 11) << 3;
  g = ((p >> 5) & 0x3F) << 2;
  b = (p & 0x1F) << 3;
}

inline void setPixel(camera_fb_t *fb, int x, int y, int r, int g, int b) {
  if (x < 0 || y < 0 || x >= (int)fb->width || y >= (int)fb->height) return;
  uint8_t *q = fb->buf + 2 * (y * fb->width + x);
  uint16_t p = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
  if (SWAP_RGB565) { q[0] = p & 0xFF; q[1] = p >> 8; }
  else             { q[0] = p >> 8;   q[1] = p & 0xFF; }
}

void drawRect(camera_fb_t *fb, int x0, int y0, int x1, int y1, int r, int g, int b) {
  for (int x = x0; x <= x1; x++) { setPixel(fb, x, y0, r, g, b); setPixel(fb, x, y1, r, g, b); }
  for (int y = y0; y <= y1; y++) { setPixel(fb, x0, y, r, g, b); setPixel(fb, x1, y, r, g, b); }
}

// Persistent storage ------------------------------------
void saveParams() {
  prefs.putInt("pver", PARAMS_VERSION);
  prefs.putBytes("params", &P, sizeof(P));
}

void loadParams() {
  if (prefs.getInt("pver", 0) == PARAMS_VERSION && prefs.getBytesLength("params") == sizeof(P)) {
    prefs.getBytes("params", &P, sizeof(P));
  }
}

const char *fmtOhms(uint32_t ohms, char *buf, size_t n) {
  if (ohms >= 1000000) snprintf(buf, n, "%gM", ohms / 1e6);
  else if (ohms >= 1000) snprintf(buf, n, "%gk", ohms / 1e3);
  else snprintf(buf, n, "%lu", (unsigned long)ohms);
  return buf;
}

int valueIndex(uint32_t ohms) {
  for (int i = 0; i < NUM_SORT_VALUES; i++) if (SORT_VALUES[i].ohms == ohms) return i;
  return -1;
}

void printParams() {
  say("Settings: aec %d | gain %d | values -> bins:", P.aec, P.gain);
  char b[12];
  for (int i = 0; i < NUM_SORT_VALUES; i++) say(" %s:%d", fmtOhms(SORT_VALUES[i].ohms, b, sizeof(b)), SORT_VALUES[i].bin);
  if (UNKNOWN_BIN >= 0) say(" | unknown:%d\n", UNKNOWN_BIN);
  else say(" | unknown: nothing sent\n");
}

// Commands (handled in the camera task) -----------------
void printHelp() {
  say("Commands (Serial Monitor, line ending Newline):\n");
  say("  k     read the resistor in view now: bands, colours, value\n");
  say("  v     verbose on/off: print every frame's reading while a resistor passes\n");
  say("  f     snapshot: JPEG frame with the body (green) and bands (red used, blue ignored)\n");
  say("  f<q>  clean snapshot, no marks, JPEG quality q (e.g. f95, for colour checks)\n");
  say("  o     bench camera on/off, o1/o0 (camera without switch or belt; readings printed, nothing sent)\n");
  say("  m<p>  run the belt at p %% without the switch, camera on (m0 stops; bins are sent) | m: speed\n");
  say("  w<k>  wireless test: send bin k (0-5) to the motor board; waits for DONE before the next\n");
  say("  p     print settings | s aec <0-1200> | s gain <0-30> | s defaults\n");
  say("        (the colour palette was calibrated at aec 450, gain 0)\n");
}

// Requests that need the next camera frame
struct FrameRequests { bool read = false, snap = false; int snapQ = 0; };
FrameRequests req;
volatile bool verbose = false;

// Exposure/gain take effect on the running camera. The palette was calibrated at one
// exposure (aec 450, gain 0): colours shift if these change.
void applyExposure() {
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_aec_value(s, P.aec);
    s->set_agc_gain(s, P.gain);
  }
}

bool setParam(const char *args) {
  char name[12];
  int a;
  if (sscanf(args, "%11s", name) != 1) return false;
  const char *v = args + strlen(name);
  while (*v == ' ') v++;

  if (!strcmp(name, "defaults")) { P = DEFAULT_PARAMS; applyExposure(); }
  else if (!strcmp(name, "aec") && sscanf(v, "%d", &a) == 1 && a >= 0 && a <= 1200) {
    P.aec = a;
    applyExposure();
  }
  else if (!strcmp(name, "gain") && sscanf(v, "%d", &a) == 1 && a >= 0 && a <= 30) {
    P.gain = a;
    applyExposure();
  }
  else return false;

  saveParams();
  printParams();
  return true;
}

void handleCommand(const char *s, bool cameraReady) {
  const char *a = s + 1;
  while (*a == ' ') a++;
  int k = isdigit((unsigned char)*a) ? atoi(a) : -1;
  bool needsCamera = s[0] && strchr("kf", s[0]);
  if (needsCamera && !cameraReady) {
    say("Camera is off: turn the switch on (or o for the bench camera) first\n");
    return;
  }

  switch (s[0]) {
    case 'k': req.read = true; break;
    case 'v':
      verbose = !verbose;
      say("Verbose %s\n", verbose ? "ON: every frame's reading is printed" : "OFF");
      break;
    case 'f': req.snap = true; req.snapQ = constrain(k, 0, 100); break;  // f = marks, f<q> = clean
    case 'o':
      benchCamera = k < 0 ? !benchCamera : k > 0;  // o toggles, o1 on, o0 off
      say("%s\n", benchCamera ? "Bench camera ON (belt stays off, readings printed, nothing sent)" : "Bench camera OFF");
      break;
    case 'w':  // wireless test: send bin k to the motor board now (no switch or camera needed)
      if (k < 0 || k >= NUM_CLASSES) say("Use w0 to w5\n");
      else if (!espNowReady) say("ESP-NOW unavailable, nothing sent\n");
      else if (xQueueSend(testQueue, &k, 0) != pdTRUE) say("Test queue full, w%d dropped\n", k);
      break;
    case 'm':
      if (k >= 0) {
        benchBelt = constrain(k, 0, 100);
        if (benchBelt > 0) benchCamera = true;
        say("Belt %s\n", benchBelt > 0 ? "running (switch off; bins are sent to the motor board)" : "stopped");
      }
      say("Belt target %d %%, speed %.0f counts/s (%.0f %% of max)\n", (int)benchBelt, beltCps, 100 * beltCps / MAX_CPS);
      break;
    case 'p': printParams(); break;
    case 's': if (!setParam(a)) say("Bad set command, see help\n"); break;
    default:  printHelp();
  }
}

// Vision: one resistor passing through the image -------
// A resistor is followed from the frame it appears until it has been gone for
// TRACK_END_FRAMES frames. Every frame with the whole body in view is read; when it
// leaves, the values read are voted on and the winner's bin is sent.
struct Track {
  bool active = false;
  int frames = 0;           // frames with the body (partly) in view
  int complete = 0;         // frames with the whole body in view (read)
  int unread = 0;           // ... of which no value could be read
  int missing = 0;          // frames in a row without the body
  int votes[NUM_SORT_VALUES] = {0};
  float firstY = 0, lastY = 0;
  unsigned long startMs = 0, lastMs = 0;
  const char *lastWhy = "";
};
Track track;

void finishTrack(bool running) {
  if (!track.active) return;
  int best = -1, valid = 0;
  int binVotes[NUM_CLASSES] = {0};
  for (int i = 0; i < NUM_SORT_VALUES; i++) {
    valid += track.votes[i];
    if (SORT_VALUES[i].bin >= 0 && SORT_VALUES[i].bin < NUM_CLASSES) binVotes[SORT_VALUES[i].bin] += track.votes[i];
    if (best < 0 || track.votes[i] > track.votes[best]) best = i;  // most-read value (for the printout)
  }
  if (valid == 0 && track.complete < MIN_FULL_VIEWS) {  // a few frames at an edge: not a resistor pass
    if (verbose) say("  (ignored: %d full views, nothing read)\n", track.complete);
    track = Track();
    return;
  }
  int bestBin = 0, otherMax = 0;
  for (int k = 1; k < NUM_CLASSES; k++) if (binVotes[k] > binVotes[bestBin]) bestBin = k;
  for (int k = 0; k < NUM_CLASSES; k++) if (k != bestBin && binVotes[k] > otherMax) otherMax = binVotes[k];
  int v = binVotes[bestBin];
  bool ok = v >= MIN_VOTES && v > track.unread && v > otherMax;

  char b[12], line[150];
  int n = 0;
  for (int i = 0; i < NUM_SORT_VALUES; i++)
    if (track.votes[i]) n += snprintf(line + n, sizeof(line) - n, " %s:%d", fmtOhms(SORT_VALUES[i].ohms, b, sizeof(b)), track.votes[i]);
  if (!n) snprintf(line, sizeof(line), " none");
  say("Resistor %s | votes%s | %d unreadable of %d full views | y %.0f->%.0f in %lu ms, %d frames\n",
      ok ? fmtOhms(SORT_VALUES[best].ohms, b, sizeof(b)) : "UNKNOWN", line, track.unread, track.complete,
      track.firstY, track.lastY, track.lastMs - track.startMs, track.frames);
  if (!ok && track.complete == 0) say("  never fully in view\n");
  else if (!ok && valid == 0) say("  no frame could be read (last reason: %s)\n", track.lastWhy);
  else if (!ok) say("  not enough: %d frames for bin %d vs %d unreadable, %d for other bins\n", v, bestBin, track.unread, otherMax);

  int32_t bin = ok ? bestBin : UNKNOWN_BIN;
  if (bin < 0) say("  -> nothing sent\n");
  else if (!running) say("  -> bin %ld (bench camera: not sent)\n", (long)bin);
  else if (xQueueSend(resultQueue, &bin, 0) == pdTRUE) say("  -> bin %ld\n", (long)bin);
  else say("  -> Sort queue full (turntable still busy), bin %ld not sent\n", (long)bin);
  track = Track();
}

void trackFrame(const rv::Reading &r, bool running) {
  unsigned long now = millis();
  if (!r.found) {
    if (track.active && ++track.missing >= TRACK_END_FRAMES) finishTrack(running);
    return;
  }
  if (track.active && fabsf(r.yc - track.lastY) > TRACK_JUMP_PX) finishTrack(running);  // a different resistor
  if (!track.active) {
    track.active = true;
    track.firstY = r.yc;
    track.startMs = now;
  }
  track.missing = 0;
  track.frames++;
  track.lastY = r.yc;
  track.lastMs = now;
  if (r.complete) {
    track.complete++;
    int i = r.ohms ? valueIndex(r.ohms) : -1;
    if (i >= 0) track.votes[i]++;
    else { track.unread++; track.lastWhy = r.why; }
  }
  if (verbose) {
    char b[12];
    say("  y %3.0f: %s\n", r.yc, r.ohms ? fmtOhms(r.ohms, b, sizeof(b)) : r.why);
  }
}

// Vision: per-frame processing --------------------------
unsigned long readUs = 0;  // time of the last read

void printReading(const rv::Reading &r) {
  if (!r.found) { say("Read: no resistor (%s) [%lu us]\n", r.why, readUs); return; }
  say("Read: body x%d-%d y%d-%d centre y %.0f tilt %+.2f, body Lab %.0f %.0f %.0f [%lu us]\n",
      r.x0, r.x1, r.yTop, r.yBot, r.yc, r.slope, r.body[0], r.body[1], r.body[2], readUs);
  for (int i = 0; i < r.nBands; i++) {
    const rv::Band &B = r.bands[i];
    bool used = false;
    for (int t = 0; t < rv::NUM_BANDS; t++) used |= r.ohms && r.used[t] == i;
    say("  %c x%3d-%3d %-6s dist %4.1f (next +%4.1f) contrast %4.1f  Lab %.0f %.0f %.0f\n", used ? '*' : ' ',
        B.x0, B.x1, rv::Reader::colourName(B.colour), B.dist, B.margin, B.contrast, B.lab[0], B.lab[1], B.lab[2]);
  }
  char b[12];
  if (r.ohms) say("  -> %s (fit %.0f, next value %.0f worse)\n", fmtOhms(r.ohms, b, sizeof(b)), r.cost, r.valueMargin);
  else say("  -> not readable: %s\n", r.why);
}

void sendSnapshot(camera_fb_t *fb, const rv::Reading &r, int quality) {
  bool marks = quality <= 0;
  if (marks && r.found) {
    drawRect(fb, r.x0, r.yTop, r.x1, r.yBot, 0, 255, 0);
    for (int i = 0; i < r.nBands; i++) {
      bool used = false;
      for (int t = 0; t < rv::NUM_BANDS; t++) used |= r.ohms && r.used[t] == i;
      int y = (int)(r.yc + r.slope * ((r.bands[i].x0 + r.bands[i].x1) / 2.0f - r.xc));
      drawRect(fb, r.bands[i].x0, y - 4, r.bands[i].x1, y + 4, used ? 255 : 0, 0, used ? 0 : 255);
    }
  }
  uint8_t *jpg = nullptr;
  size_t len = 0;
  if (!frame2jpg(fb, marks ? 70 : quality, &jpg, &len)) { say("Snapshot encode failed\n"); return; }

  // "FRAM" + len + JPEG
  flushLog();  // pending lines first, so none land inside the frame
  uint8_t hdr[8] = {'F', 'R', 'A', 'M'};
  uint32_t n = len;
  memcpy(hdr + 4, &n, 4);
  if (serialWriteAll(hdr, 8) && serialWriteAll(jpg, len)) serialWriteAll((const uint8_t *)"\r\n", 2);
  free(jpg);
}

void processFrame(camera_fb_t *fb) {
  static rv::Reading r;
  if (!labLut || fb->format != PIXFORMAT_RGB565) return;
  unsigned long t0 = micros();
  reader.read(fb->buf, fb->width, fb->height, r);
  readUs = micros() - t0;

  trackFrame(r, wantCamera || benchBelt > 0);  // bins are sent when the belt runs; bench camera only prints

  if (req.read) {
    req.read = false;
    printReading(r);
  }
  if (req.snap) {  // last, because it draws on the frame
    req.snap = false;
    sendSnapshot(fb, r, req.snapQ);
  }
}

void cameraTask(void *arg) {
  bool cameraReady = false;
  unsigned long fpsT0 = millis();
  int fpsFrames = 0;

  for (;;) {
    CmdLine line;
    while (xQueueReceive(cmdQueue, &line, 0) == pdTRUE) handleCommand(line.s, cameraReady);

    bool want = wantCamera || benchCamera;
    if (want && !cameraReady) {
      cameraReady = startCamera();
      if (!cameraReady) {
        say("Camera init failed, retrying\n");
        flushLog();
        vTaskDelay(pdMS_TO_TICKS(1000));
        continue;
      }
      req = FrameRequests();
      track = Track();
      fpsT0 = millis();
      fpsFrames = 0;
    } else if (!want && cameraReady) {
      esp_camera_deinit();
      cameraReady = false;
      req = FrameRequests();
      track = Track();  // switched off mid-resistor: drop it
    }

    if (cameraReady) {
      camera_fb_t *fb = esp_camera_fb_get();
      if (fb) {
        processFrame(fb);
        esp_camera_fb_return(fb);
        fpsFrames++;
      }
      if (verbose && millis() - fpsT0 >= 5000) {
        say("Camera %.1f fps, read %lu us, belt %.0f counts/s\n", fpsFrames * 1000.0f / (millis() - fpsT0), readUs, beltCps);
        fpsT0 = millis();
        fpsFrames = 0;
      }
    }
    flushLog();
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
