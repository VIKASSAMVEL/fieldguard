# FieldGuard Firmware

Firmware for FieldGuard, a wrist-worn safety wearable for field workers.
It watches for heat-stress risk and falls/collapses and autonomously sends
an SOS (SMS with GNSS location, voice-call fallback) over cellular — no
paired smartphone required. No display; a status LED and an SOS pushbutton
are the only UI.

Full background, hardware list, and rationale live in
[`docs/superpowers/specs/2026-08-19-fieldguard-firmware-design.md`](docs/superpowers/specs/2026-08-19-fieldguard-firmware-design.md).

## Hardware (Phase 1 dev-kit target)

| Role                  | Part      |
| --------------------- | --------- |
| MCU                   | ESP32-S3 (esp32-s3-devkitc-1) |
| IMU (fall detection)  | BMI270 |
| Ambient temp/humidity | SHT30 |
| Skin temperature      | TMP117 |
| Heart rate / SpO2     | MAX30102 |
| Cellular + GNSS       | SimCom A7670E (LTE Cat-1), AT commands over UART |

Pin assignments are placeholders in [`src/main.cpp`](src/main.cpp)
(`namespace pins`) until real hardware wiring is confirmed.

## Architecture

Three layers, each independently testable — see the design spec for the
full rationale:

1. **HAL** (`lib/hal`, `lib/hal_fake`, `lib/hal_hw`) — interfaces with a
   real I2C/UART driver and a fake/deterministic driver each. Swapping
   real vs. fake is a compile-time choice (which PlatformIO env you build),
   not a runtime flag.
2. **Core logic** (`lib/core`) — pure C++, no Arduino/ESP-IDF calls:
   `FallDetector`, `HeatStressEstimator`, `SosController`,
   `PowerScheduler`. This is where the safety-critical behavior and all
   tunable thresholds (via `Config`, see [`include/config.h`](include/config.h)) live.
3. **App layer** (`src/main.cpp`) — board-specific `setup()`/`loop()`,
   wires real or fake HAL into the same core logic, drives deep-sleep
   duty cycling.

### Surviving deep sleep

ESP32 deep sleep powers off ordinary RAM, so every core-logic object is
reconstructed from scratch on each wake. Each core class exposes
`getState()`/`setState()` (a plain-data snapshot); `main.cpp` copies these
into `RTC_DATA_ATTR` globals right before sleeping and restores them right
after waking, so fall/impact tracking, the heat-stress averaging window,
and SOS cooldown/debounce timers survive across cycles. Light sleep (used
only while actively confirming a suspected fall) keeps RAM intact and
needs no such save/restore.

```mermaid
flowchart TD
    subgraph App["App layer (src/main.cpp)"]
        Sleep["deep-sleep duty cycle\nwake -> read -> evaluate -> sleep"]
    end
    subgraph Core["Core logic (lib/core) — pure C++, HAL-only deps"]
        FD[FallDetector]
        HS[HeatStressEstimator]
        SC[SosController]
        PS[PowerScheduler]
    end
    subgraph HAL["HAL interfaces (lib/hal)"]
        direction LR
        HW["Real drivers\n(lib/hal_hw)"]
        Fake["Fake drivers\n(lib/hal_fake)"]
    end

    Sleep --> FD & HS & PS
    FD --> SC
    HS --> SC
    SC -->|"SMS / GNSS / voice"| HAL
    Core -->|"compile-time choice"| HW
    Core -.->|"native test env"| Fake
```

### Safety net

An ESP32 task watchdog (`watchdog_timeout_s` in `Config`) resets the chip
if a single `setup()` run hangs longer than the worst legitimate blocking
call (an SOS send's network-wait + GNSS-fix budget), so a wedged I2C bus
or a stuck modem exchange can't silently skip deep sleep and drain the
battery. Boot reason and per-cycle checkpoints (sensor degradation,
fall/heat events, SOS state, low battery, chosen sleep duration) are
printed over USB serial — the only field-debugging signal available with
no display or persistent log storage.

## Build targets (PlatformIO)

- **`native`** — compiles the HAL fakes and all core logic on the host
  machine and runs the Unity test suite. No hardware required; this is
  the primary development target.
- **`esp32-s3`** — Arduino-ESP32 core with the real sensor/modem drivers.

```sh
# Install PlatformIO (once)
pip install platformio

# Run the full native test suite
pio test -e native

# Build firmware for the ESP32-S3 dev board
pio run -e esp32-s3

# Flash + open the serial monitor (board connected over USB)
pio run -e esp32-s3 -t upload -t monitor
```

## Testing

- `test/test_fall_detector`, `test_heat_stress_estimator`,
  `test_sos_controller`, `test_power_scheduler`, `test_hal_fakes` — Unity
  tests on `native`, covering the state machines, threshold logic, and
  `getState()`/`setState()` persistence round-trips entirely through fake
  HAL. No timing dependent on real hardware.
- Hardware-in-the-loop testing (real boards, real motion/heat) happens on
  real hardware once available, exercising the identical core logic
  through the real HAL drivers — `esp32-s3` is the same code, different
  HAL binding.

## Continuous integration

Every push and PR runs (see [`.github/workflows/ci.yml`](.github/workflows/ci.yml)):

- the native Unity suite (`pio test -e native`)
- an `esp32-s3` build check (`pio run -e esp32-s3`)
- `clang-format --dry-run --Werror` against the style in
  [`.clang-format`](.clang-format) — run `clang-format -i` on changed
  files before committing to stay compliant
- `cppcheck` (warning/style/performance/portability) over the portable
  HAL/core/app layers

## Tuning

All fall/heat/SOS/battery/sampling thresholds are named fields on
`Config` (`include/config.h`) — no magic numbers in the algorithms. Adjust
defaults there once real-world sensor data is available; nothing requires
a code rewrite to retune.

## Contributing

- New behavior in `lib/core` gets a Unity test in the matching
  `test/test_*` folder — this project treats `pio test -e native` as the
  primary source of truth, not the `esp32-s3` build.
- Before committing: `pio test -e native`, `pio run -e esp32-s3`, and
  `clang-format -i` on any file you touched. CI re-checks all of this,
  plus `cppcheck`, on every push.
- Commit messages explain *why*, not just *what* — see `git log` for the
  house style.
- Design decisions worth preserving belong in
  `docs/superpowers/specs/`, not just in a commit message.
