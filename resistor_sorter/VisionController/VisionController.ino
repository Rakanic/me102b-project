#include <Arduino.h>
#include <Preferences.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "ESPNowConfig.h"
#include "hal/usb_serial_jtag_ll.h"
#include "esp_rom_sys.h"
#include "ResistorVision.h"
#include "SortValues.h"

#define AIN1  41
#define AIN2  42
#define ENC_A 47
#define POT   1
#define SW    44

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

uint8_t motorMAC[] = {0x28, 0x84, 0x85, 0x5A, 0xDB, 0x30};

const int   PWM_FREQ = 20000;
const int   PWM_RES  = 8;
const int   PWM_CH   = 2;
const float MAX_CPS  = 1000;
const float KP = 0.5;
const float KI = 2.0;
const int   DT_MS = 20;
const int   DEBOUNCE_MS = 30;

#define WB_MODE   1
#define AEC_VALUE 450
#define AGC_GAIN  0

#define NUM_CLASSES 6
static_assert(NUM_CLASSES == NUM_BINS, "bin count differs from ESPNowConfig.h");
const int TRACK_END_FRAMES = 3;
const int TRACK_JUMP_PX    = 80;
const int MIN_VOTES        = 2;
const int MIN_FULL_VIEWS   = 3;

const unsigned long START_TIMEOUT_MS = 1000;
const unsigned long MOVE_TIMEOUT_MS  = 15000;
const unsigned long BUSY_RETRY_MS    = 500;
const int MAX_RESENDS = 3;

struct Params {
  int16_t aec;
  int16_t gain;
};
const Params DEFAULT_PARAMS = {AEC_VALUE, AGC_GAIN};
const int PARAMS_VERSION = 3;
Params P = DEFAULT_PARAMS;

enum SystemState { OFF, BENCH, RUNNING };
enum LinkState { LINK_IDLE, LINK_SENT, LINK_MOVING };
enum CameraState { CAM_OFF, CAM_ON };

SystemState systemState = OFF;
LinkState linkState = LINK_IDLE;
CameraState cameraState = CAM_OFF;

volatile long count = 0;
volatile bool switchChanged = false;
volatile bool controlTick = false;
volatile bool sendDone = false;
volatile bool sendOk = false;

volatile bool wantCamera = false;
volatile bool benchCamera = false;
volatile int benchBelt = 0;
volatile float beltCps = 0;
volatile bool verbose = false;

hw_timer_t *controlTimer = nullptr;

QueueHandle_t statusQueue;
QueueHandle_t testQueue;
QueueHandle_t resultQueue;
QueueHandle_t cmdQueue;
QueueHandle_t logQueue = nullptr;

struct CmdLine { char s[48]; };
struct LogLine { char s[160]; };

SortCommand pending;
SortStatus reply;
bool haveReply = false;
bool sendFailed = false;
int32_t binToSend = 0;
uint32_t nextSeq = 1;
unsigned long sentAtMs = 0, startedAtMs = 0, retryAtMs = 0;
int resends = 0;
bool espNowReady = false;

Preferences prefs;

long lastCount = 0;
unsigned long lastUs = 0;
float integral = 0;

rv::Reader reader;
rv::Lab8 *labLut = nullptr;

struct FrameRequests { bool read = false, snap = false; int snapQ = 0; };
FrameRequests req;
unsigned long readUs = 0;

camera_fb_t *frame = nullptr;
unsigned long fpsT0 = 0;
int fpsFrames = 0;

struct Track {
  bool active = false;
  int frames = 0;
  int complete = 0;
  int unread = 0;
  int missing = 0;
  int votes[NUM_SORT_VALUES] = {0};
  float firstY = 0, lastY = 0;
  unsigned long startMs = 0, lastMs = 0;
  const char *lastWhy = "";
};
Track track;

void IRAM_ATTR onEncoder() { count = count + 1; }
void IRAM_ATTR onSwitch() { switchChanged = true; }
void IRAM_ATTR onControlTimer() { controlTick = true; }

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
#else
void OnDataSent(const uint8_t *mac, esp_now_send_status_t status) {
#endif
  sendOk = (status == ESP_NOW_SEND_SUCCESS);
  sendDone = true;
}

void OnDataReceived(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (memcmp(info->src_addr, motorMAC, 6) != 0 || len != sizeof(SortStatus)) return;
  SortStatus st;
  memcpy(&st, data, sizeof(st));
  xQueueSend(statusQueue, &st, 0);
}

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
  cmdQueue = xQueueCreate(4, sizeof(CmdLine));
  nextSeq = esp_random() | 1;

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
    reader.begin(labLut);
    uint32_t ohms[NUM_SORT_VALUES];
    for (int i = 0; i < NUM_SORT_VALUES; i++) ohms[i] = SORT_VALUES[i].ohms;
    if (!reader.setValues(ohms, NUM_SORT_VALUES)) say("Warning: a sort value needs a colour that isn't calibrated\n");
  }
  printParams();
  printHelp();

  xTaskCreatePinnedToCore(cameraTask, "camera", 8192, NULL, 1, NULL, 0);

  motor_off();
  camera_off();

  controlTimer = timerBegin(1000000);
  timerAttachInterrupt(controlTimer, &onControlTimer);
  timerAlarm(controlTimer, DT_MS * 1000, true, 0);
}

void loop() {
  if (CheckForSerialInput()) ServiceSerialInput();

  switch (systemState) {
    case OFF:
      if (CheckForSwitchOn()) {
        ServiceSwitchOn();
        systemState = RUNNING;
      } else if (CheckForBenchStart()) {
        ServiceBenchStart();
        systemState = BENCH;
      }
      break;

    case BENCH:
      if (CheckForSwitchOn()) {
        ServiceSwitchOn();
        systemState = RUNNING;
      } else if (CheckForBenchStop()) {
        ServiceBenchStop();
        systemState = OFF;
      } else if (CheckForControlTick()) {
        ServiceMotorControl();
      }
      break;

    case RUNNING:
      if (CheckForSwitchOff()) {
        ServiceSwitchOff();
        systemState = OFF;
      } else if (CheckForControlTick()) {
        ServiceMotorControl();
      }
      break;
  }

  switch (linkState) {
    case LINK_IDLE:
      if (CheckForBinToSend()) {
        ServiceSendBin();
        linkState = LINK_SENT;
      }
      break;

    case LINK_SENT:
      if (CheckForReply(SORT_STARTED)) {
        ServiceMotorStarted();
        linkState = LINK_MOVING;
      } else if (CheckForReply(SORT_DONE)) {
        ServiceMotorDone();
        linkState = LINK_IDLE;
      } else if (CheckForReply(SORT_INVALID)) {
        ServiceMotorInvalid();
        linkState = LINK_IDLE;
      } else if (CheckForReply(SORT_NOT_READY)) {
        ServiceMotorNotReady();
        linkState = LINK_IDLE;
      } else if (CheckForReply(SORT_BUSY)) {
        ServiceMotorBusy();
      } else if (CheckForRetryTime()) {
        ServiceRetry();
      } else if (CheckForLostPacket()) {
        if (CheckForResendsLeft()) {
          ServiceResendLost();
        } else {
          ServiceDropLost();
          linkState = LINK_IDLE;
        }
      } else if (CheckForStartTimeout()) {
        if (CheckForResendsLeft()) {
          ServiceResendNoReply();
        } else {
          ServiceDropNoReply();
          linkState = LINK_IDLE;
        }
      }
      break;

    case LINK_MOVING:
      if (CheckForReply(SORT_STARTED)) {
        ServiceMotorStarted();
      } else if (CheckForReply(SORT_DONE)) {
        ServiceMotorDone();
        linkState = LINK_IDLE;
      } else if (CheckForReply(SORT_INVALID)) {
        ServiceMotorInvalid();
        linkState = LINK_IDLE;
      } else if (CheckForReply(SORT_NOT_READY)) {
        ServiceMotorNotReady();
        linkState = LINK_IDLE;
      } else if (CheckForReply(SORT_BUSY)) {
        ServiceMotorBusy();
      } else if (CheckForRetryTime()) {
        ServiceRetry();
      } else if (CheckForLostPacket()) {
        if (CheckForResendsLeft()) {
          ServiceResendLost();
        } else {
          ServiceDropLost();
          linkState = LINK_IDLE;
        }
      } else if (CheckForMoveTimeout()) {
        ServiceMoveTimeout();
        linkState = LINK_IDLE;
      }
      break;
  }
}

bool switchState() {
  static bool stable = false;
  static unsigned long changedAt = 0;
  if (switchChanged) {
    switchChanged = false;
    changedAt = millis();
  }
  if (millis() - changedAt > DEBOUNCE_MS) stable = (digitalRead(SW) == LOW);
  return stable;
}

bool CheckForSerialInput() { return Serial.available() > 0; }
bool CheckForSwitchOn() { return switchState(); }
bool CheckForSwitchOff() { return !switchState(); }
bool CheckForBenchStart() { return benchBelt > 0; }
bool CheckForBenchStop() { return benchBelt == 0; }

bool CheckForControlTick() {
  if (!controlTick) return false;
  controlTick = false;
  return true;
}

bool CheckForBinToSend() {
  bool got = xQueueReceive(testQueue, &binToSend, 0) == pdTRUE ||
             (systemState != OFF && xQueueReceive(resultQueue, &binToSend, 0) == pdTRUE);
  return got && espNowReady && binToSend >= 0 && binToSend < NUM_CLASSES;
}

bool CheckForReply(SortState s) {
  while (!haveReply && xQueueReceive(statusQueue, &reply, 0) == pdTRUE)
    haveReply = reply.seq == pending.seq && reply.state >= SORT_STARTED && reply.state <= SORT_NOT_READY;
  if (!haveReply || reply.state != s) return false;
  haveReply = false;
  return true;
}

bool CheckForRetryTime() { return retryAtMs && (long)(millis() - retryAtMs) >= 0; }

bool CheckForLostPacket() {
  if (sendDone) {
    sendDone = false;
    if (!sendOk) sendFailed = true;
  }
  return sendFailed;
}

bool CheckForResendsLeft() { return resends < MAX_RESENDS; }
bool CheckForStartTimeout() { return millis() - sentAtMs > START_TIMEOUT_MS; }
bool CheckForMoveTimeout() { return millis() - startedAtMs > MOVE_TIMEOUT_MS; }

void ServiceSerialInput() {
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

void ServiceSwitchOn() {
  benchBelt = 0;
  camera_on();
  motor_on();
  say("System ON\n");
}

void ServiceSwitchOff() {
  motor_off();
  camera_off();
  say("System OFF\n");
}

void ServiceBenchStart() { motor_on(); }

void ServiceBenchStop() {
  motor_off();
  beltCps = 0;
}

void ServiceMotorControl() {
  unsigned long now = micros();
  if (now - lastUs < DT_MS * 500UL) return;
  float dt = (now - lastUs) / 1000000.0f;
  lastUs = now;

  long c = count;
  float speed = (c - lastCount) / dt;
  lastCount = c;
  beltCps = speed;

  float target = systemState == BENCH ? benchBelt / 100.0f : analogRead(POT) / 4095.0f;
  float err = target - speed / MAX_CPS;
  float u = target + KP * err + KI * integral;

  if (target < 0.02) {
    u = 0;
    integral = 0;
  } else if (target > 0.98) {
    u = 1;
    integral = 0;
  } else if (u > 0 && u < 1) {
    integral += err * dt;
  }
  u = constrain(u, 0.0, 1.0);
  ledcWrite(AIN1, (int)(u * 255));
}

void ServiceSendBin() {
  pending = {nextSeq++, binToSend};
  resends = 0;
  retryAtMs = 0;
  haveReply = false;
  xQueueReset(statusQueue);
  TransmitPending();
  say("Sent: bin %ld (seq %lu)\n", (long)pending.bin, (unsigned long)pending.seq);
}

void ServiceMotorStarted() {
  unsigned long now = millis();
  if (linkState == LINK_SENT) say("Motor STARTED bin %ld (%lu ms after send)\n", (long)reply.bin, now - sentAtMs);
  startedAtMs = now;
}

void ServiceMotorDone() {
  unsigned long now = millis();
  say("Motor DONE: bin %ld (move %lu ms, total %lu ms)\n", (long)reply.bin,
      linkState == LINK_MOVING ? now - startedAtMs : 0, now - sentAtMs);
}

void ServiceMotorInvalid() { say("Motor rejected bin %ld (invalid)\n", (long)reply.bin); }

void ServiceMotorNotReady() {
  say("Motor NOT READY (zero + auto on the motor board, or move stopped): bin %ld dropped\n", (long)reply.bin);
}

void ServiceMotorBusy() {
  say("Motor BUSY, resending bin %ld in %lu ms\n", (long)reply.bin, BUSY_RETRY_MS);
  retryAtMs = millis() + BUSY_RETRY_MS;
}

void ServiceRetry() {
  retryAtMs = 0;
  TransmitPending();
}

void ServiceResendLost() {
  resends++;
  say("Not received by motor board, resending bin %ld (try %d)\n", (long)pending.bin, resends + 1);
  TransmitPending();
}

void ServiceDropLost() {
  say("Motor FAILED: bin %ld not received after %d tries, dropped\n", (long)pending.bin, resends + 1);
  sendFailed = false;
}

void ServiceResendNoReply() {
  resends++;
  say("No reply from motor board, resending bin %ld (try %d)\n", (long)pending.bin, resends + 1);
  TransmitPending();
}

void ServiceDropNoReply() { say("Motor FAILED: no reply for bin %ld, dropped\n", (long)pending.bin); }

void ServiceMoveTimeout() {
  say("Motor TIMEOUT: bin %ld started but not DONE after %lu s\n", (long)pending.bin, MOVE_TIMEOUT_MS / 1000);
}

void TransmitPending() {
  sendDone = false;
  sendFailed = false;
  esp_now_send(motorMAC, reinterpret_cast<const uint8_t *>(&pending), sizeof(pending));
  sentAtMs = millis();
}

void motor_on() {
  integral = 0;
  lastCount = count;
  lastUs = micros();
  controlTick = false;
}

void motor_off() {
  ledcWrite(AIN1, 0);
  integral = 0;
}

void camera_on() { wantCamera = true; }

void camera_off() {
  wantCamera = false;
  xQueueReset(resultQueue);
}

void cameraTask(void *arg) {
  for (;;) {
    CmdLine line;
    while (CheckForCommand(line)) ServiceCommand(line.s);

    switch (cameraState) {
      case CAM_OFF:
        if (CheckForCameraWanted()) {
          if (ServiceCameraStart()) cameraState = CAM_ON;
        }
        break;

      case CAM_ON:
        if (CheckForCameraUnwanted()) {
          ServiceCameraStop();
          cameraState = CAM_OFF;
        } else {
          if (CheckForFrame()) ServiceFrame();
          if (CheckForFpsReport()) ServiceFpsReport();
        }
        break;
    }

    flushLog();
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

bool CheckForCommand(CmdLine &line) { return xQueueReceive(cmdQueue, &line, 0) == pdTRUE; }
bool CheckForCameraWanted() { return wantCamera || benchCamera; }
bool CheckForCameraUnwanted() { return !wantCamera && !benchCamera; }
bool CheckForFrame() { return (frame = esp_camera_fb_get()) != nullptr; }
bool CheckForFpsReport() { return verbose && millis() - fpsT0 >= 5000; }

bool ServiceCameraStart() {
  if (!startCamera()) {
    say("Camera init failed, retrying\n");
    flushLog();
    vTaskDelay(pdMS_TO_TICKS(1000));
    return false;
  }
  req = FrameRequests();
  track = Track();
  fpsT0 = millis();
  fpsFrames = 0;
  return true;
}

void ServiceCameraStop() {
  esp_camera_deinit();
  req = FrameRequests();
  track = Track();
}

void ServiceFrame() {
  processFrame(frame);
  esp_camera_fb_return(frame);
  frame = nullptr;
  fpsFrames++;
}

void ServiceFpsReport() {
  say("Camera %.1f fps, read %lu us, belt %.0f counts/s\n", fpsFrames * 1000.0f / (millis() - fpsT0), readUs, beltCps);
  fpsT0 = millis();
  fpsFrames = 0;
}

void ServiceCommand(const char *s) {
  const char *a = s + 1;
  while (*a == ' ') a++;
  int k = isdigit((unsigned char)*a) ? atoi(a) : -1;
  if (s[0] && strchr("kf", s[0]) && cameraState != CAM_ON) {
    say("Camera is off: turn the switch on (or o for the bench camera) first\n");
    return;
  }

  switch (s[0]) {
    case 'k':
      req.read = true;
      break;
    case 'v':
      verbose = !verbose;
      say("Verbose %s\n", verbose ? "ON: every frame's reading is printed" : "OFF");
      break;
    case 'f':
      req.snap = true;
      req.snapQ = constrain(k, 0, 100);
      break;
    case 'o':
      benchCamera = k < 0 ? !benchCamera : k > 0;
      say("%s\n", benchCamera ? "Bench camera ON (belt stays off, readings printed, nothing sent)" : "Bench camera OFF");
      break;
    case 'w':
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
    case 'p':
      printParams();
      break;
    case 's':
      if (!setParam(a)) say("Bad set command, see help\n");
      break;
    default:
      printHelp();
  }
}

void processFrame(camera_fb_t *fb) {
  static rv::Reading r;
  if (!labLut || fb->format != PIXFORMAT_RGB565) return;
  unsigned long t0 = micros();
  reader.read(fb->buf, fb->width, fb->height, r);
  readUs = micros() - t0;

  trackFrame(r, wantCamera || benchBelt > 0);

  if (req.read) {
    req.read = false;
    printReading(r);
  }
  if (req.snap) {
    req.snap = false;
    sendSnapshot(fb, r, req.snapQ);
  }
}

void trackFrame(const rv::Reading &r, bool running) {
  unsigned long now = millis();
  if (!r.found) {
    if (track.active && ++track.missing >= TRACK_END_FRAMES) finishTrack(running);
    return;
  }
  if (track.active && fabsf(r.yc - track.lastY) > TRACK_JUMP_PX) finishTrack(running);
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
    if (i >= 0) {
      track.votes[i]++;
    } else {
      track.unread++;
      track.lastWhy = r.why;
    }
  }
  if (verbose) {
    char b[12];
    say("  y %3.0f: %s\n", r.yc, r.ohms ? fmtOhms(r.ohms, b, sizeof(b)) : r.why);
  }
}

void finishTrack(bool running) {
  if (!track.active) return;
  int best = -1, valid = 0;
  int binVotes[NUM_CLASSES] = {0};
  for (int i = 0; i < NUM_SORT_VALUES; i++) {
    valid += track.votes[i];
    if (SORT_VALUES[i].bin >= 0 && SORT_VALUES[i].bin < NUM_CLASSES) binVotes[SORT_VALUES[i].bin] += track.votes[i];
    if (best < 0 || track.votes[i] > track.votes[best]) best = i;
  }
  if (valid == 0 && track.complete < MIN_FULL_VIEWS) {
    if (verbose) say("  (ignored: %d full views, nothing read)\n", track.complete);
    track = Track();
    return;
  }

  int bestBin = 0, otherMax = 0;
  for (int k = 1; k < NUM_CLASSES; k++)
    if (binVotes[k] > binVotes[bestBin]) bestBin = k;
  for (int k = 0; k < NUM_CLASSES; k++)
    if (k != bestBin && binVotes[k] > otherMax) otherMax = binVotes[k];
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

bool bandUsed(const rv::Reading &r, int i) {
  for (int t = 0; t < rv::NUM_BANDS; t++)
    if (r.ohms && r.used[t] == i) return true;
  return false;
}

void printReading(const rv::Reading &r) {
  if (!r.found) {
    say("Read: no resistor (%s) [%lu us]\n", r.why, readUs);
    return;
  }
  say("Read: body x%d-%d y%d-%d centre y %.0f tilt %+.2f, body Lab %.0f %.0f %.0f [%lu us]\n",
      r.x0, r.x1, r.yTop, r.yBot, r.yc, r.slope, r.body[0], r.body[1], r.body[2], readUs);
  for (int i = 0; i < r.nBands; i++) {
    const rv::Band &B = r.bands[i];
    say("  %c x%3d-%3d %-6s dist %4.1f (next +%4.1f) contrast %4.1f  Lab %.0f %.0f %.0f\n", bandUsed(r, i) ? '*' : ' ',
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
      bool used = bandUsed(r, i);
      int y = (int)(r.yc + r.slope * ((r.bands[i].x0 + r.bands[i].x1) / 2.0f - r.xc));
      drawRect(fb, r.bands[i].x0, y - 4, r.bands[i].x1, y + 4, used ? 255 : 0, 0, used ? 0 : 255);
    }
  }
  uint8_t *jpg = nullptr;
  size_t len = 0;
  if (!frame2jpg(fb, marks ? 70 : quality, &jpg, &len)) {
    say("Snapshot encode failed\n");
    return;
  }

  flushLog();
  uint8_t hdr[8] = {'F', 'R', 'A', 'M'};
  uint32_t n = len;
  memcpy(hdr + 4, &n, 4);
  if (serialWriteAll(hdr, 8) && serialWriteAll(jpg, len)) serialWriteAll((const uint8_t *)"\r\n", 2);
  free(jpg);
}

bool startCamera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size = FRAMESIZE_QVGA;
  config.fb_count = 2;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;

  esp_log_level_set("cam_hal", ESP_LOG_NONE);
  esp_log_level_set("camera", ESP_LOG_NONE);
  if (esp_camera_init(&config) != ESP_OK) return false;

  sensor_t *s = esp_camera_sensor_get();
  s->set_vflip(s, 1);
  s->set_wb_mode(s, WB_MODE);
  s->set_exposure_ctrl(s, 0);
  s->set_aec_value(s, P.aec);
  s->set_gain_ctrl(s, 0);
  s->set_agc_gain(s, P.gain);
  return true;
}

void applyExposure() {
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_aec_value(s, P.aec);
    s->set_agc_gain(s, P.gain);
  }
}

void setPixel(camera_fb_t *fb, int x, int y, int r, int g, int b) {
  if (x < 0 || y < 0 || x >= (int)fb->width || y >= (int)fb->height) return;
  uint8_t *q = fb->buf + 2 * (y * fb->width + x);
  uint16_t p = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
  q[0] = p >> 8;
  q[1] = p & 0xFF;
}

void drawRect(camera_fb_t *fb, int x0, int y0, int x1, int y1, int r, int g, int b) {
  for (int x = x0; x <= x1; x++) {
    setPixel(fb, x, y0, r, g, b);
    setPixel(fb, x, y1, r, g, b);
  }
  for (int y = y0; y <= y1; y++) {
    setPixel(fb, x0, y, r, g, b);
    setPixel(fb, x1, y, r, g, b);
  }
}

void saveParams() {
  prefs.putInt("pver", PARAMS_VERSION);
  prefs.putBytes("params", &P, sizeof(P));
}

void loadParams() {
  if (prefs.getInt("pver", 0) == PARAMS_VERSION && prefs.getBytesLength("params") == sizeof(P)) {
    prefs.getBytes("params", &P, sizeof(P));
  }
}

bool setParam(const char *args) {
  char name[12];
  int a;
  if (sscanf(args, "%11s", name) != 1) return false;
  const char *v = args + strlen(name);
  while (*v == ' ') v++;

  if (!strcmp(name, "defaults")) {
    P = DEFAULT_PARAMS;
  } else if (!strcmp(name, "aec") && sscanf(v, "%d", &a) == 1 && a >= 0 && a <= 1200) {
    P.aec = a;
  } else if (!strcmp(name, "gain") && sscanf(v, "%d", &a) == 1 && a >= 0 && a <= 30) {
    P.gain = a;
  } else {
    return false;
  }
  applyExposure();
  saveParams();
  printParams();
  return true;
}

const char *fmtOhms(uint32_t ohms, char *buf, size_t n) {
  if (ohms >= 1000000) snprintf(buf, n, "%gM", ohms / 1e6);
  else if (ohms >= 1000) snprintf(buf, n, "%gk", ohms / 1e3);
  else snprintf(buf, n, "%lu", (unsigned long)ohms);
  return buf;
}

int valueIndex(uint32_t ohms) {
  for (int i = 0; i < NUM_SORT_VALUES; i++)
    if (SORT_VALUES[i].ohms == ohms) return i;
  return -1;
}

void printParams() {
  say("Settings: aec %d | gain %d | values -> bins:", P.aec, P.gain);
  char b[12];
  for (int i = 0; i < NUM_SORT_VALUES; i++) say(" %s:%d", fmtOhms(SORT_VALUES[i].ohms, b, sizeof(b)), SORT_VALUES[i].bin);
  if (UNKNOWN_BIN >= 0) say(" | unknown:%d\n", UNKNOWN_BIN);
  else say(" | unknown: nothing sent\n");
}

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

bool serialWriteAll(const uint8_t *p, size_t n) {
  static bool noHost = false;
  unsigned long lastProgress = millis();
  int spins = 0;
  while (n) {
    if (!usb_serial_jtag_ll_txfifo_writable()) {
      if (noHost || millis() - lastProgress > 500) {
        noHost = true;
        return false;
      }
      if (++spins < 200) {
        esp_rom_delay_us(10);
      } else {
        spins = 0;
        vTaskDelay(1);
      }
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

void say(const char *fmt, ...) {
  LogLine l;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(l.s, sizeof(l.s), fmt, ap);
  va_end(ap);
  if (logQueue) xQueueSend(logQueue, &l, 0);
}

void flushLog() {
  LogLine l;
  while (xQueueReceive(logQueue, &l, 0) == pdTRUE) serialWriteAll((const uint8_t *)l.s, strlen(l.s));
}
