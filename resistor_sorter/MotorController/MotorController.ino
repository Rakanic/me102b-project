// MotorController (ESP32-S3): turntable stepper. Receives bin commands from the vision
// board over ESP-NOW and replies with what happened to each one:
//   STARTED    move accepted, turntable moving
//   DONE       turntable is at the bin
//   BUSY       still moving for another command (the vision board resends shortly)
//   INVALID    bin out of range
//   NOT_READY  not zeroed / not in auto mode, or the move was stopped (vision drops the bin)
// The vision board sends one command at a time, waits for DONE, and resends the same
// seq if a reply is lost; a resent seq is answered again but never moves twice.
// Packets and bin count: ESPNowConfig.h (keep it identical on both boards).
//
// Use: align bin 0 under the chute, enter "zero", then "auto".

#include <Arduino.h>
#include <AccelStepper.h>
#include <math.h>
#include <stdlib.h>
#include "ESPNowConfig.h"  // WiFi/ESP-NOW includes, WIFI_CHANNEL, NUM_BINS, packets, CheckESP

// Define constants ------------------------------------
const int STEP_PIN = 42;
const int DIR_PIN = 41;
const long MOTOR_STEPS = 200;
const long MICROSTEPS = 1;
const double GEAR_RATIO = 5.375;  // Motor revolutions per turntable revolution
const long STEPS_PER_REV = lround(MOTOR_STEPS * MICROSTEPS * GEAR_RATIO);
const float MAX_SPEED = 400.0 * MICROSTEPS;
const float ACCELERATION = 800.0 * MICROSTEPS;

const uint8_t visionMAC[] = {0x28, 0x84, 0x85, 0x5A, 0xDE, 0xEC};

// Setup variables -------------------------------------
AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);
String serialBuffer;
bool discardLine = false;
bool movementActive = false;
bool automaticMode = false;
bool calibrated = false;
bool wirelessReady = false;
bool wirelessMove = false;
bool movementAborted = false;
QueueHandle_t commandQueue = NULL;
SortCommand incoming = {0, 0};
SortCommand activeCommand = {0, 0};  // the wireless move in progress
uint32_t lastDoneSeq = 0;            // last wireless move completed (answers resends)
int32_t lastDoneBin = -1;

// ESP-NOW callback ------------------------------------
// Runs in the Wi-Fi task: only checks and queues; loop() does the rest.
void OnDataReceived(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (memcmp(info->src_addr, visionMAC, 6) != 0 || len != sizeof(SortCommand)) return;
  SortCommand c;
  memcpy(&c, data, sizeof(c));
  xQueueSend(commandQueue, &c, 0);
}

// Initialization --------------------------------------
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
  // stepper.setPinsInverted(true, false, false);
  stepper.setCurrentPosition(0);
}

// Motor control ---------------------------------------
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
  movementActive = true;
  Serial.printf("Moving to bin %d (%d deg), delta = %ld steps\n",
                bin, bin * 360 / NUM_BINS, diff);
}

void JogMotor(long steps) {
  stepper.move(steps);
  movementActive = true;
  Serial.printf("Moving %ld steps\n", steps);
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

// Event checkers --------------------------------------
bool CheckForBinCommand() {
  return wirelessReady && xQueueReceive(commandQueue, &incoming, 0) == pdTRUE;
}

bool CheckForSerialCommand() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (discardLine) {
        discardLine = false;
        serialBuffer = "";
        Serial.println("Input too long");
      } else if (serialBuffer.length() > 0) {
        return true;
      }
    } else if (!discardLine) {
      if (serialBuffer.length() < 48) serialBuffer += c;
      else { discardLine = true; serialBuffer = ""; }
    }
  }
  return false;
}

bool CheckForMovementComplete() {
  return movementActive && stepper.distanceToGo() == 0 && stepper.speed() == 0;
}

// Wireless communication ------------------------------
// Reply to the vision board about command `seq`
void SendStatus(uint32_t seq, int32_t bin, SortState state) {
  SortStatus s = {seq, bin, state};
  CheckESP(esp_now_send(visionMAC, reinterpret_cast<const uint8_t*>(&s), sizeof(s)), "Send status");
}

// Event services --------------------------------------
void ServiceBinCommand() {
  const SortCommand& c = incoming;
  if (c.bin < 0 || c.bin >= NUM_BINS) {
    Serial.printf("Wireless bin %d invalid\n", (int)c.bin);
    SendStatus(c.seq, c.bin, SORT_INVALID);
  } else if (c.seq == lastDoneSeq) {  // resend: our DONE was lost, don't move again
    SendStatus(c.seq, lastDoneBin, SORT_DONE);
  } else if (wirelessMove && movementActive && c.seq == activeCommand.seq) {  // resend while moving
    SendStatus(c.seq, c.bin, SORT_STARTED);
  } else if (!automaticMode || !calibrated) {
    Serial.printf("Wireless bin %d ignored: calibration mode (enter zero, then auto)\n", (int)c.bin);
    SendStatus(c.seq, c.bin, SORT_NOT_READY);
  } else if (movementActive) {
    Serial.printf("Wireless bin %d: motor busy\n", (int)c.bin);
    SendStatus(c.seq, c.bin, SORT_BUSY);
  } else {
    wirelessMove = true;
    activeCommand = c;
    movementAborted = false;
    Serial.printf("Wireless bin received: %d\n", (int)c.bin);
    MoveToBin(c.bin);
    SendStatus(c.seq, c.bin, SORT_STARTED);
  }
}

void ServiceSerialCommand() {
  String command = serialBuffer;
  serialBuffer = "";
  command.trim();
  command.toLowerCase();
  if (command.length() == 0) return;

  if (command == "help") { PrintHelp(); return; }
  if (command == "pos") { PrintPosition(); return; }
  if (command == "mode") {
    Serial.println(automaticMode ? "AUTOMATIC" : "CALIBRATION");
    return;
  }
  if (command == "cal") {
    automaticMode = false;
    Serial.println("Calibration mode; wireless movement disabled");
    if (wirelessMove && movementActive) { movementAborted = true; stepper.stop(); }
    return;
  }
  if (command == "stop") {
    automaticMode = false;
    if (movementActive) {
      movementAborted = true;
      stepper.stop();
      Serial.println("Stopping...");
    }
    return;
  }

  // Do not interrupt an active calibration movement with another target.
  if (movementActive) {
    Serial.println("Motor busy; wait for completion or enter stop");
    return;
  }

  if (command == "auto") {
    if (!calibrated || !wirelessReady) {
      Serial.println("Align bin 0 and enter zero; ESP-NOW must also be ready");
      return;
    }
    xQueueReset(commandQueue);
    automaticMode = true;
    Serial.printf("Automatic mode; accepting wireless bins 0-%d\n", NUM_BINS - 1);
    return;
  }
  if (automaticMode) { Serial.println("Enter cal before manual movement"); return; }
  if (command == "zero") {
    calibrated = true;
    stepper.setCurrentPosition(0);
    Serial.println("Current physical position set to bin 0");
  } else if (command == "+") {
    JogMotor(1);
  } else if (command == "-") {
    JogMotor(-1);
  } else if (command == "rev") {
    JogMotor(STEPS_PER_REV);
  } else if (command.startsWith("j ")) {
    const char* start = command.c_str() + 2;
    char* end;
    long steps = strtol(start, &end, 10);
    if (end == start || *end != '\0' || steps < -STEPS_PER_REV || steps > STEPS_PER_REV) {
      Serial.println("Enter j N, with magnitude no more than one nominal revolution");
      return;
    }
    JogMotor(steps);
  } else if (command.length() == 1 && command[0] >= '0' && command[0] < '0' + NUM_BINS) {
    MoveToBin(command[0] - '0');
  } else {
    Serial.println("Invalid command. Enter help.");
  }
}

void ServiceMovementComplete() {
  movementActive = false;
  Serial.println(movementAborted ? "Movement aborted" : "Movement complete (commanded steps executed)");
  if (wirelessMove) {
    if (movementAborted) {
      SendStatus(activeCommand.seq, activeCommand.bin, SORT_NOT_READY);  // vision drops it
    } else {
      lastDoneSeq = activeCommand.seq;
      lastDoneBin = activeCommand.bin;
      SendStatus(activeCommand.seq, activeCommand.bin, SORT_DONE);
      Serial.printf("DONE sent: bin %d\n", (int)activeCommand.bin);
    }
  }
  wirelessMove = false;
  movementAborted = false;
  PrintPosition();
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

// Main loop -------------------------------------------
void loop() {
  stepper.run();
  if (CheckForMovementComplete()) ServiceMovementComplete();
  if (CheckForSerialCommand()) ServiceSerialCommand();
  if (CheckForBinCommand()) ServiceBinCommand();
}
