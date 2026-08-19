# FieldGuard Firmware — Design Spec

Date: 2026-08-19

## Purpose

FieldGuard is a wrist-worn safety wearable for field workers: it detects
heat-stress risk and falls/collapses, and autonomously sends an SOS (SMS with
GNSS location) over cellular — no paired smartphone required. This spec
covers the **firmware** for Phase 1 (off-the-shelf dev boards): ESP32-S3 MCU,
BMI270 IMU, SHT30 (ambient temp/humidity), TMP117 (skin temp), MAX30102
(PPG/HR), and a SimCom A7670E LTE Cat-1 + GNSS modem. No display; a single
status LED and SOS pushbutton are the only UI.

Hardware has not been purchased yet. The firmware must be developed and
verified as far as possible without physical parts, then bolted onto real
drivers once boards arrive.

## Non-goals

- Phase 2 custom PCB firmware (this spec is Phase 1 dev-kit firmware only;
  architecture should not need a rewrite for Phase 2, but PCB-specific pin
  mapping is out of scope here).
- Cloud dashboard / backend service — SOS is SMS-only per the approved
  design; no server component is built.
- On-device ML — fall/heat-stress detection uses tunable threshold rules.
- Mobile app — explicitly not needed (that's the point of the device).

## Architecture

Three layers, each independently testable:

1. **HAL (hardware abstraction layer)** — interfaces only, no logic:
   - `IImu` — accel/gyro reads (BMI270), fall/motion interrupt line
   - `ITempHumiditySensor` — ambient temp + RH (SHT30)
   - `ISkinTempSensor` — skin-contact temp (TMP117)
   - `IPpgSensor` — heart rate / SpO2 samples (MAX30102)
   - `ICellularModem` — network registration, GNSS fix, send SMS, voice call
     fallback (A7670E via AT commands over UART)
   - `IPowerSource` — battery voltage/percentage, low-battery signal
   - `ILed`, `IButton`, `IHapticFeedback` (buzzer + vibration motor)

   Each interface has a **real** driver (I2C/UART against the physical chip)
   and a **fake** driver (deterministic/scripted or randomized data) used for
   host-side testing. Swapping real/fake is a compile-time environment
   choice, not a runtime flag.

2. **Core logic** (pure C++, depends only on HAL interfaces, no Arduino/ESP-IDF
   calls) — this is where the actual safety-critical behavior lives:
   - `FallDetector` — accel-magnitude threshold + post-impact stillness +
     orientation-change heuristic from the design doc (`|acc| > ~2-3g` impact
     spike followed by near-zero motion and/or `>45°` tilt change). All
     thresholds are named constants in a `Config` struct, not magic numbers.
   - `HeatStressEstimator` — WBGT-style index from ambient temp (SHT30),
     humidity (SHT30), and skin temp (TMP117) as a core-temp proxy, plus HR
     deviation from a rolling baseline. Runs on averaged samples (30-60s
     window) to smooth thermal lag, per the design doc.
   - `SosController` — state machine: `NORMAL → SUSPECT → ALERT → SENDING →
     COOLDOWN → NORMAL`. `SUSPECT` debounces transient spikes before
     escalating to `ALERT`. `SENDING` owns modem power-up, GNSS fix
     acquisition (with timeout), SMS composition/send with retry+backoff,
     and voice-call fallback after N failed SMS attempts. `COOLDOWN` prevents
     alert-spam after a send.
   - `PowerScheduler` — decides sleep duration vs. wake reason (timer tick vs.
     IMU interrupt vs. SOS button press), and whether a given wake needs a
     full sensor read or just a fall-check.

3. **App layer** (board-specific) — owns `setup()`/`loop()`, wires real or
   fake HAL into the same core logic, drives deep-sleep entry/exit, handles
   the physical LED patterns and debounced button interrupt.

## Build targets (PlatformIO)

- **`native`** — compiles HAL fakes + all core logic on the host machine.
  Runs the Unity test suite. No hardware required. This is the primary
  development target until parts arrive.
- **`esp32-s3`** — Arduino-ESP32 core, real sensor drivers over I2C, A7670E
  AT-command driver over UART, ESP32 deep-sleep with timer + `ext0`/`ext1`
  wake on the BMI270 interrupt pin and the SOS button.

## Data flow (one duty cycle)

```
wake (timer | IMU interrupt | SOS button)
  -> read available sensors (batch; degrade individually on failure)
  -> FallDetector.evaluate(imu window)
  -> HeatStressEstimator.evaluate(temp/humidity/skin-temp/HR window)
  -> SosController.update(fall_flag, heat_flag, button_pressed)
       NORMAL: no event -> PowerScheduler picks next sleep duration
       ALERT/SENDING: power up modem -> acquire GNSS fix (timeout-bounded)
                      -> send SMS {event_type, lat, long, timestamp, battery%}
                      -> on repeated failure: voice-call fallback
                      -> LED/buzzer/vibration pattern during ALERT+SENDING
  -> enter deep sleep for PowerScheduler's chosen duration
```

Sample cadence and window sizes come from the design doc's power budget
(~0.2 Hz ambient/heat sampling, IMU polled faster or interrupt-driven for
fall detection) and are `Config` constants, tunable after real-world testing
— nothing is hardcoded inline in the algorithms.

## Configuration

A single `Config` struct (default values compiled in, later overridable via
NVS) holds: fall thresholds (g-force, tilt angle, stillness window), heat
thresholds (skin temp °C, HR bpm, WBGT threshold), sample intervals per
sensor, SOS contact number(s), SMS retry count/backoff, modem GNSS fix
timeout, and low-battery threshold.

## Error handling

- **Sensor read failure**: retry once, then mark that sensor "degraded" for
  the current cycle and proceed with remaining sensors — a single sensor
  fault must never block fall/heat evaluation or an SOS send.
- **Modem send failure**: exponential backoff retry up to `Config` limit;
  after limit reached, fall back to a voice call to the primary contact.
- **GNSS fix timeout**: send SMS without location rather than blocking
  indefinitely — a late or missing fix must not delay the alert.
- **Low battery**: send one low-battery status SMS, then drop sample rate to
  extend runtime; does not suppress SOS behavior.

## Testing strategy

- Unity tests on the `native` PlatformIO environment, no hardware:
  - `FallDetector`: synthetic accel/gyro waveforms for a real fall, a drop
    (no fall), a jog (no false positive), and edge-of-threshold cases.
  - `HeatStressEstimator`: synthetic temp/humidity/HR ramps crossing and
    staying under threshold; averaging-window behavior.
  - `SosController`: full state-machine transition coverage including
    debounce, retry/backoff, cooldown, and modem-failure fallback — driven
    entirely through fake HAL, no timing dependent on real hardware.
  - `PowerScheduler`: wake-reason → sleep-duration decisions.
- Hardware-in-the-loop testing (real boards, real motion/heat) happens once
  parts arrive, exercising the identical core logic through the real HAL
  drivers — the `esp32-s3` env is the same code, different HAL binding.

## Risks carried from the source design doc

Sensor accuracy (motion/sweat interference), antenna/SAR clearance, and
battery runtime are hardware/mechanical concerns tracked in the original
`FieldGuard Wearable: Overview and Recommendations` document, not resolved
by firmware architecture. The `Config`-driven threshold design here exists
specifically so those risks can be tuned in firmware once real-world data is
available, without a code rewrite.
