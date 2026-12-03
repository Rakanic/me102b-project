#include <Arduino.h>
#include <AccelStepper.h>
#include <math.h>
#include <stdlib.h>
#include "ESPNowConfig.h"

const int STEP_PIN = 42;
const int DIR_PIN = 41;
const long MOTOR_STEPS = 200;
const long MICROSTEPS = 1;
const double GEAR_RATIO = 5.375;
const long STEPS_PER_REV = lround(MOTOR_STEPS * MICROSTEPS * GEAR_RATIO);
const float MAX_SPEED = 400.0 * MICROSTEPS;
const float ACCELERATION = 800.0 * MICROSTEPS;

const uint8_t visionMAC[] = {0x28, 0x84, 0x85, 0x5A, 0xDE, 0xEC};

enum State { CALIBRATING, MANUAL_MOVE, MANUAL_STOP, AUTOMATIC, WIRELESS_MOVE, WIRELESS_STOP };

enum CommandType { CMD_NONE, CMD_HELP, CMD_POS, CMD_MODE, CMD_CAL, CMD_STOP, CMD_AUTO, CMD_ZERO,
                   CMD_JOG, CMD_BIN, CMD_BAD_JOG, CMD_INVALID };

enum BinEvent { BIN_NONE, BIN_INVALID, BIN_DONE, BIN_ACTIVE, BIN_NEW };

struct Command {
  CommandType type;
  long value;
};

State state = CALIBRATING;

AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);
String serialBuffer;
bool discardLine = false;
bool calibrated = false;
bool wirelessReady = false;
QueueHandle_t commandQueue = NULL;
SortCommand incoming = {0, 0};
SortCommand activeCommand = {0, 0};
uint32_t lastDoneSeq = 0;
int32_t lastDoneBin = -1;

void OnDataReceived(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (memcmp(info->src_addr, visionMAC, 6) != 0 || len != sizeof(SortCommand)) return;
  SortCommand c;
  memcpy(&c, data, sizeof(c));
  xQueueSend(commandQueue, &c, 0);
}

void setup() {
  Serial.begin(115200);
  MotorInit();
  serialBuffer.reserve(48);
  delay(500);
  wirelessReady = WirelessInit();
  Serial.println("Motor calibration mode -- wireless movement disabled");
  Serial.printf("Nominal steps per turntable revolution: %ld\n", STEPS_PER_REV);
  Serial.println("Startup position is provisional bin 0; align and zero before testing.");
  PrintHelp();
}

void loop() {
  stepper.run();
  Command cmd;

  switch (state) {
    case CALIBRATING:
      if (CheckForSerialCommand(cmd)) {
        switch (cmd.type) {
          case CMD_AUTO:
            if (ServiceAuto()) state = AUTOMATIC;
            break;
          case CMD_JOG:
            ServiceJog(cmd.value);
            state = MANUAL_MOVE;
            break;
          case CMD_BIN:
            ServiceManualBin(cmd.value);
            state = MANUAL_MOVE;
            break;
          default:
            ServiceCalibrationCommand(cmd);
            break;
        }
      }
      switch (CheckForBinCommand()) {
        case BIN_INVALID: ServiceBinInvalid(); break;
        case BIN_DONE: ServiceBinAlreadyDone(); break;
        case BIN_ACTIVE:
        case BIN_NEW: ServiceBinNotReady(); break;
        default: break;
      }
      break;

    case MANUAL_MOVE:
      if (CheckForMovementComplete()) {
        ServiceManualDone();
        state = CALIBRATING;
        break;
      }
      if (CheckForSerialCommand(cmd)) {
        switch (cmd.type) {
          case CMD_STOP:
            ServiceStop();
            state = MANUAL_STOP;
            break;
          default:
            ServiceBusyCommand(cmd);
            break;
        }
      }
      switch (CheckForBinCommand()) {
        case BIN_INVALID: ServiceBinInvalid(); break;
        case BIN_DONE: ServiceBinAlreadyDone(); break;
        case BIN_ACTIVE:
        case BIN_NEW: ServiceBinNotReady(); break;
        default: break;
      }
      break;

    case MANUAL_STOP:
      if (CheckForMovementComplete()) {
        ServiceManualAborted();
        state = CALIBRATING;
        break;
      }
      if (CheckForSerialCommand(cmd)) {
        switch (cmd.type) {
          case CMD_STOP:
            ServiceStop();
            break;
          default:
            ServiceBusyCommand(cmd);
            break;
        }
      }
      switch (CheckForBinCommand()) {
        case BIN_INVALID: ServiceBinInvalid(); break;
        case BIN_DONE: ServiceBinAlreadyDone(); break;
        case BIN_ACTIVE:
        case BIN_NEW: ServiceBinNotReady(); break;
        default: break;
      }
      break;

    case AUTOMATIC:
      if (CheckForSerialCommand(cmd)) {
        switch (cmd.type) {
          case CMD_CAL:
            ServiceCalibrationMessage();
            state = CALIBRATING;
            break;
          case CMD_STOP:
            state = CALIBRATING;
            break;
          case CMD_AUTO:
            ServiceAuto();
            break;
          default:
            ServiceAutomaticCommand(cmd);
            break;
        }
      }
      switch (CheckForBinCommand()) {
        case BIN_INVALID: ServiceBinInvalid(); break;
        case BIN_DONE: ServiceBinAlreadyDone(); break;
        case BIN_ACTIVE:
        case BIN_NEW:
          ServiceWirelessStart();
          state = WIRELESS_MOVE;
          break;
        default: break;
      }
      break;

    case WIRELESS_MOVE:
      if (CheckForMovementComplete()) {
        ServiceWirelessDone();
        state = AUTOMATIC;
        break;
      }
      if (CheckForSerialCommand(cmd)) {
        switch (cmd.type) {
          case CMD_CAL:
            ServiceCalibrationMessage();
            ServiceAbort();
            state = WIRELESS_STOP;
            break;
          case CMD_STOP:
            ServiceStop();
            state = WIRELESS_STOP;
            break;
          default:
            ServiceBusyCommand(cmd);
            break;
        }
      }
      switch (CheckForBinCommand()) {
        case BIN_INVALID: ServiceBinInvalid(); break;
        case BIN_DONE: ServiceBinAlreadyDone(); break;
        case BIN_ACTIVE: ServiceBinStillMoving(); break;
        case BIN_NEW: ServiceBinBusy(); break;
        default: break;
      }
      break;

    case WIRELESS_STOP:
      if (CheckForMovementComplete()) {
        ServiceWirelessAborted();
        state = CALIBRATING;
        break;
      }
      if (CheckForSerialCommand(cmd)) {
        switch (cmd.type) {
          case CMD_CAL:
            ServiceCalibrationMessage();
            ServiceAbort();
            break;
          case CMD_STOP:
            ServiceStop();
            break;
          default:
            ServiceBusyCommand(cmd);
            break;
        }
      }
      switch (CheckForBinCommand()) {
        case BIN_INVALID: ServiceBinInvalid(); break;
        case BIN_DONE: ServiceBinAlreadyDone(); break;
        case BIN_ACTIVE: ServiceBinStillMoving(); break;
        case BIN_NEW: ServiceBinNotReady(); break;
        default: break;
      }
      break;
  }
}

bool CheckForMovementComplete() {
  return stepper.distanceToGo() == 0 && stepper.speed() == 0;
}

BinEvent CheckForBinCommand() {
  if (!wirelessReady || xQueueReceive(commandQueue, &incoming, 0) != pdTRUE) return BIN_NONE;
  if (incoming.bin < 0 || incoming.bin >= NUM_BINS) return BIN_INVALID;
  if (incoming.seq == lastDoneSeq) return BIN_DONE;
  if (incoming.seq == activeCommand.seq) return BIN_ACTIVE;
  return BIN_NEW;
}

bool CheckForSerialCommand(Command &cmd) {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (discardLine) {
        discardLine = false;
        serialBuffer = "";
        Serial.println("Input too long");
      } else if (serialBuffer.length() > 0) {
        cmd = ParseCommand(serialBuffer);
        serialBuffer = "";
        if (cmd.type != CMD_NONE) return true;
      }
    } else if (!discardLine) {
      if (serialBuffer.length() < 48) serialBuffer += c;
      else {
        discardLine = true;
        serialBuffer = "";
      }
    }
  }
  return false;
}

Command ParseCommand(String text) {
  text.trim();
  text.toLowerCase();
  if (text.length() == 0) return {CMD_NONE, 0};
  if (text == "help") return {CMD_HELP, 0};
  if (text == "pos") return {CMD_POS, 0};
  if (text == "mode") return {CMD_MODE, 0};
  if (text == "cal") return {CMD_CAL, 0};
  if (text == "stop") return {CMD_STOP, 0};
  if (text == "auto") return {CMD_AUTO, 0};
  if (text == "zero") return {CMD_ZERO, 0};
  if (text == "+") return {CMD_JOG, 1};
  if (text == "-") return {CMD_JOG, -1};
  if (text == "rev") return {CMD_JOG, STEPS_PER_REV};
  if (text.startsWith("j ")) {
    const char* start = text.c_str() + 2;
    char* end;
    long steps = strtol(start, &end, 10);
    if (end == start || *end != '\0' || steps < -STEPS_PER_REV || steps > STEPS_PER_REV) return {CMD_BAD_JOG, 0};
    return {CMD_JOG, steps};
  }
  if (text.length() == 1 && text[0] >= '0' && text[0] < '0' + NUM_BINS) return {CMD_BIN, text[0] - '0'};
  return {CMD_INVALID, 0};
}

bool ServiceInfoCommand(const Command &cmd) {
  switch (cmd.type) {
    case CMD_HELP:
      PrintHelp();
      return true;
    case CMD_POS:
      PrintPosition();
      return true;
    case CMD_MODE:
      Serial.println(state == AUTOMATIC || state == WIRELESS_MOVE ? "AUTOMATIC" : "CALIBRATION");
      return true;
    default:
      return false;
  }
}

void ServiceCalibrationCommand(const Command &cmd) {
  if (ServiceInfoCommand(cmd)) return;
  switch (cmd.type) {
    case CMD_CAL:
      ServiceCalibrationMessage();
      break;
    case CMD_STOP:
      break;
    case CMD_ZERO:
      calibrated = true;
      stepper.setCurrentPosition(0);
      Serial.println("Current physical position set to bin 0");
      break;
    case CMD_BAD_JOG:
      Serial.println("Enter j N, with magnitude no more than one nominal revolution");
      break;
    default:
      Serial.println("Invalid command. Enter help.");
      break;
  }
}

void ServiceAutomaticCommand(const Command &cmd) {
  if (ServiceInfoCommand(cmd)) return;
  Serial.println("Enter cal before manual movement");
}

void ServiceBusyCommand(const Command &cmd) {
  if (ServiceInfoCommand(cmd)) return;
  if (cmd.type == CMD_CAL) ServiceCalibrationMessage();
  else Serial.println("Motor busy; wait for completion or enter stop");
}

void ServiceCalibrationMessage() {
  Serial.println("Calibration mode; wireless movement disabled");
}

bool ServiceAuto() {
  if (!calibrated || !wirelessReady) {
    Serial.println("Align bin 0 and enter zero; ESP-NOW must also be ready");
    return false;
  }
  xQueueReset(commandQueue);
  Serial.printf("Automatic mode; accepting wireless bins 0-%d\n", NUM_BINS - 1);
  return true;
}

void ServiceJog(long steps) {
  stepper.move(steps);
  Serial.printf("Moving %ld steps\n", steps);
}

void ServiceManualBin(long bin) { MoveToBin(bin); }

void ServiceStop() {
  stepper.stop();
  Serial.println("Stopping...");
}

void ServiceAbort() { stepper.stop(); }

void ServiceManualDone() {
  Serial.println("Movement complete (commanded steps executed)");
  PrintPosition();
}

void ServiceManualAborted() {
  Serial.println("Movement aborted");
  PrintPosition();
}

void ServiceWirelessStart() {
  activeCommand = incoming;
  Serial.printf("Wireless bin received: %d\n", (int)incoming.bin);
  MoveToBin(incoming.bin);
  SendStatus(incoming.seq, incoming.bin, SORT_STARTED);
}

void ServiceWirelessDone() {
  Serial.println("Movement complete (commanded steps executed)");
  lastDoneSeq = activeCommand.seq;
  lastDoneBin = activeCommand.bin;
  SendStatus(activeCommand.seq, activeCommand.bin, SORT_DONE);
  Serial.printf("DONE sent: bin %d\n", (int)activeCommand.bin);
  PrintPosition();
}

void ServiceWirelessAborted() {
  Serial.println("Movement aborted");
  SendStatus(activeCommand.seq, activeCommand.bin, SORT_NOT_READY);
  PrintPosition();
}

void ServiceBinInvalid() {
  Serial.printf("Wireless bin %d invalid\n", (int)incoming.bin);
  SendStatus(incoming.seq, incoming.bin, SORT_INVALID);
}

void ServiceBinAlreadyDone() { SendStatus(incoming.seq, lastDoneBin, SORT_DONE); }

void ServiceBinStillMoving() { SendStatus(incoming.seq, incoming.bin, SORT_STARTED); }

void ServiceBinNotReady() {
  Serial.printf("Wireless bin %d ignored: calibration mode (enter zero, then auto)\n", (int)incoming.bin);
  SendStatus(incoming.seq, incoming.bin, SORT_NOT_READY);
}

void ServiceBinBusy() {
  Serial.printf("Wireless bin %d: motor busy\n", (int)incoming.bin);
  SendStatus(incoming.seq, incoming.bin, SORT_BUSY);
}

bool WirelessInit() {
  commandQueue = xQueueCreate(8, sizeof(SortCommand));
  if (!commandQueue) return false;
  if (!ESPNowInit(visionMAC)) return false;
  return CheckESP(esp_now_register_recv_cb(OnDataReceived), "Receive callback");
}

void MotorInit() {
  stepper.setMaxSpeed(MAX_SPEED);
  stepper.setAcceleration(ACCELERATION);
  stepper.setMinPulseWidth(5);
  stepper.setCurrentPosition(0);
}

long BinToPosition(int bin) {
  return lround((double)bin * STEPS_PER_REV / NUM_BINS);
}

long GetWrappedPosition() {
  long current = stepper.currentPosition();
  return ((current % STEPS_PER_REV) + STEPS_PER_REV) % STEPS_PER_REV;
}

void MoveToBin(int bin) {
  long diff = BinToPosition(bin) - GetWrappedPosition();
  if (diff > STEPS_PER_REV / 2) diff -= STEPS_PER_REV;
  if (diff < -STEPS_PER_REV / 2) diff += STEPS_PER_REV;
  stepper.move(diff);
  Serial.printf("Moving to bin %d (%d deg), delta = %ld steps\n", bin, bin * 360 / NUM_BINS, diff);
}

void PrintPosition() {
  Serial.printf("Position: %ld steps; wrapped: %ld / %ld; angle: %.2f deg\n",
                stepper.currentPosition(), GetWrappedPosition(), STEPS_PER_REV,
                360.0 * GetWrappedPosition() / STEPS_PER_REV);
}

void PrintHelp() {
  Serial.println("0-5: move to bin | + / -: jog one step");
  Serial.println("j N: jog signed N steps | rev: one forward turntable revolution");
  Serial.println("zero: set current position to bin 0 | pos: show position");
  Serial.println("stop: decelerate | help: show commands");
  Serial.println("auto: enable wireless movement | cal: manual calibration | mode: show mode");
}

void SendStatus(uint32_t seq, int32_t bin, SortState status) {
  SortStatus s = {seq, bin, status};
  CheckESP(esp_now_send(visionMAC, reinterpret_cast<const uint8_t*>(&s), sizeof(s)), "Send status");
}
