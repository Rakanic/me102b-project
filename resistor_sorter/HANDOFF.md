# Resistor sorter: handoff for Claude Code

Read this first. It describes the hardware, the code, how to build and flash, how to
talk to the boards over serial, and how to calibrate the vision.

## Goal

A class project (ME102B) that sorts resistors into 6 bins.

- A 3D-printed conveyor belt carries resistors under a camera.
- The **vision board** recognises each resistor on-board and sends its class (0–5) over ESP-NOW.
- The **motor board** receives the class and turns a stepper-driven turntable to that bin.

All recognition must run on the ESP32. The computer is only used for flashing, calibration and monitoring.

## Status

| Part | State |
|---|---|
| Conveyor PI speed control, pot, on/off switch | Working on hardware |
| Camera streaming (old JPEG stream sketch) | Worked on hardware; now replaced |
| On-board recognition (`VisionController.ino`) | Compiles on ESP32 core 3.3.0; **not yet tested on hardware or calibrated** |
| ESP-NOW link (`MotorController.ino`) | User's link-test sketch; `MoveToBin()` is **simulated** (prints only, no stepper code yet) |

The recognizer is new. It is template matching on a colour profile along the resistor body, taught by example. It is **not** a port of the user's earlier Python recognizer, which was never shared here. If the Python version turns up, compare the two approaches before replacing anything.

## Hardware

**Vision board:** ESP32-S3-CAM V1.2 (Nulllab), OV-series camera, native USB-C.

| Function | GPIO | Connects to |
|---|---|---|
| Motor PWM | 41 | DRV8833 AIN1 |
| Motor direction | 42 | DRV8833 AIN2 (held LOW = forward) |
| Encoder phase A | 47 | Encoder yellow (C1) |
| Encoder phase B | 48 | Encoder green (C2), wired but unused |
| Speed pot wiper | 1 | Pot middle leg (ends to 3V3/GND), ADC1 |
| On/off switch | 44 | Switch to GND, internal pull-up (closed = ON) |
| Camera | 4–18 | On-board (ESP32S3_EYE pin map) |

Power and motor connections:
- **Motor driver:** Pololu DRV8833 carrier (md17a). AOUT1 → motor red (M1), AOUT2 → motor white (M2).
- **Driver supply:** VIN = motor supply. The supply ground is tied to ESP32 GND. SLP, ISEN and FLT are left unconnected.
- **Encoder supply:** blue → 3V3, black → GND. Never use 5 V, because the ESP32 pins are 3.3 V only.
- **Voltage caveat:** The DRV8833 VIN maximum is 10.8 V, but the gear motor is a 12 V type. Keep the supply ≤ 10.8 V.

**Motor board:** a second ESP32-S3 running `MotorController.ino`. It will drive the turntable stepper, which isn't implemented yet.

**MAC addresses** (already in code): motor board `28:84:85:5A:DB:30`, vision board `28:84:85:5A:DE:EC`.

## Files

```
VisionController/VisionController.ino   vision board: conveyor + recognition + ESP-NOW sender
VisionController/ESPNowConfig.h         shared ESP-NOW setup + SortCommand packet (keep identical on both boards)
MotorController/MotorController.ino     motor board: ESP-NOW receiver, simulated MoveToBin()
MotorController/ESPNowConfig.h
tools/sorter_console.py                 serial console: text, commands, saves snapshot JPEGs
```

## Build and flash (arduino-cli)

Use ESP32 Arduino core **3.x**. The code uses `ledcAttachChannel` and the 3.x ESP-NOW callbacks.

```bash
arduino-cli core install esp32:esp32
FQBN="esp32:esp32:esp32s3:PSRAM=opi,CDCOnBoot=cdc,USBMode=hwcdc,DebugLevel=none"
arduino-cli compile -b "$FQBN" VisionController
arduino-cli upload  -b "$FQBN" -p <PORT> VisionController
```

- `arduino-cli board list` shows the ports. Both boards are native-USB S3s, so identify them by MAC: the sketches print `Local MAC:` at boot.
- If an upload fails, hold BOOT, tap RESET and retry.
- **Close the serial console before uploading.** Only one program can hold the port.

## Talking to the vision board

```bash
pip install pyserial
python tools/sorter_console.py <PORT> --cmd p --cmd l --wait 2      # scripted
python tools/sorter_console.py <PORT>                               # interactive
```

Snapshots from `f` are saved to `snapshots/*.jpg`. Open them to see what the camera sees: the green box is the region of interest, the red box is the detected resistor body.

**Commands** (one per line):

| Cmd | Needs switch ON | Action |
|---|---|---|
| `f` | yes | Snapshot JPEG with ROI and body boxes |
| `v` | yes | Diagnostic: changed cells, empty/found/ready, body grid box |
| `r` | yes | Read resistor in view: best class + rms distance to every class |
| `t<k>` | yes | Learn the resistor in view (or the next one) as class k (0–5) |
| `b` | yes | Recapture empty-belt background (belt must be empty) |
| `l` | no | Examples per class |
| `c` / `c<k>` | no | Clear all examples / class k |
| `p` | no | Print params |
| `s <name> <value>` | no | Set a param (saved in flash): `roi x0 x1 y0 y1`, `thr`, `body`, `len`, `empty`, `reject`; `s defaults` |

**Board output lines to watch:**
- `System ON/OFF`
- `Background captured`
- `Learned class k (n/4 examples)`
- `Recognised class k (rms x)`
- `Unknown resistor (best match rms x), nothing sent`
- `Sent: bin k`
- `Delivered to motor board` / `Delivery FAILED`

**Limits:**
- The physical switch is the master on/off. Serial cannot turn the belt or camera on, so ask the user to flip it.
- Belt speed is set only by the pot.

**Snapshot packet format:** `"FRAM"` + uint32 little-endian length + JPEG bytes, written in one `Serial.write` and followed by a newline. Everything else on the port is text.

## Calibration procedure

Start with the belt stopped: switch ON, pot at zero. The camera captures the empty-belt background at power-on.

1. **Aim and framing.**
   - Place a resistor under the camera and run `f`. The resistor should lie roughly horizontal, across the image.
   - Its body should be at least about 60 px long in the 320×240 frame. Move the camera closer if not.
   - If the image is upside down, change `set_vflip` to 0 in `startCamera()`.
2. **Exposure.** The camera uses locked exposure, gain and white balance (`AEC_VALUE`, `AGC_GAIN`, `WB_MODE` at the top of the sketch). Adjust them until the bands are clearly visible in `f` snapshots without blown-out highlights. Any change here requires re-teaching.
3. **Region of interest.** Remove the resistor and run `b`. Set the region to the strip where resistors pass, with margin: `s roi 0 320 60 180`. Changing the region recaptures the background automatically.
4. **Detection.** With the belt empty, `v` should show `empty=1`. With a resistor in view, it should show `found=1 ready=1`, and `f` should show a red box tight around the body, excluding the leads.
   - False detections on an empty belt: raise `thr` or `empty`.
   - Body not found: lower `thr`, or lower `body` (its minimum thickness).
   - Leads included in the box: raise `body`.
5. **Teach.** For each class k from 0 to 5, place the resistor and run `t<k>`. Repeat 3–4 times per class, flipping it end to end and shifting its position. Check counts with `l`.
6. **Check margins.**
   - Place each resistor and run `r`. The correct class should have a clearly lower rms than every other class.
   - Set `reject` between the typical correct rms and the closest wrong rms, e.g. `s reject 30`.
   - If two classes are too close, add examples, improve lighting or exposure, or increase the resistor's size in the image.
7. **Moving test.** Turn the pot up and run resistors through. Each should print exactly one `Recognised class k` line, then `Sent: bin k` and `Delivered to motor board`. If it triggers before the body is fully visible, or twice per resistor, adjust the region or thresholds.

## Next steps (likely)

- Implement `MoveToBin()` on the motor board: stepper driver, homing, bin angles. Optionally send an acknowledgment or "done" message back, which requires a second packet type in `ESPNowConfig.h` on both boards.
- Optionally pause or slow the belt while the turntable moves, if resistors arrive faster than it can index.
- Calibrate `MAX_CPS` for the conveyor: set the pot to max, use `DEBUG_PLOT 1`, read the top speed, set `MAX_CPS` to about 98% of it. Turn `DEBUG_PLOT` back off afterwards.

## Notes for Claude

- Ask before flashing either board, and confirm which port is which board.
- Changes to `SortCommand`, `NUM_BINS` or `WIFI_CHANNEL` must be made in **both** copies of `ESPNowConfig.h`.
- Keep the conveyor control loop non-blocking. Camera and vision run in a FreeRTOS task on core 0, and the motor loop runs on core 1.
- Don't add serial prints inside ISRs or ESP-NOW callbacks; set flags or queue items instead. This matches the user's event-driven style.
- Don't change locked camera settings after teaching without re-teaching.
