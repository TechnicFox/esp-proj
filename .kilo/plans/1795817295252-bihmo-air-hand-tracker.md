# Plan: BIHMO-Air-Style Hand Tracking Controller (BLE-first, desktop app)

## 1. Goal

Build a hand-worn motion controller (BIHMO Air clone) that reads 6 IMUs (1 palm + 5 fingers), fuses them into hand pose, and streams the result to a desktop app over **BLE HID** (primary, production path) with serial as a debug/dev path. The desktop app runs on Arch Linux + niri (Wayland) and turns hand pose/gestures into mouse/keyboard/system control. Future: circular trackpad.

## 2. Target & hardware

**Target: ESP32-S3** (per user; `Cargo.toml`/`build.rs`/`.cargo/config.toml` already configured for `xtensa-esp32s3-none-elf` + `espflash` runner).

**Physical caveat:** The onboard LSM6DS3TR-C IMU exists only on the XIAO nRF52840 Sense, not ESP32-S3. On ESP32-S3 the palm sensor must be the external Adafruit LSM6DSO32 (I2C 0x6A/0x6B). All sensor drivers are `embedded-hal`-based, so an nRF52840 port can be added later via feature flags without rewriting sensor logic.

**Sensors & published libraries:**

| Role | Sensor | Bus | Address | Crate | Version |
|------|--------|-----|---------|-------|---------|
| Palm | LSM6DSO32 (external) | I2C direct | 0x6A/0x6B | `lsm6dso` | 0.2.1 |
| Finger x5 | MPU6050 (HW123) | TCA9548A ch 0–4 | 0x68 | `mpu6050-dmp` | 0.6.1 |
| Mux | TCA9548A | I2C | 0x70 | `xca9548a` | 1.0.0 |

- `mpu6050-dmp`: mature embedded-hal MPU6050 driver. DMP (on-chip quaternion/YPR) supported but NOT used by default — orientation computed on MCU via Madgwick AHRS.
- `xca9548a`: eldruin's TCA9548A driver, embedded-hal 1.0, 100% documented.
- `lsm6dso`: LSM6DSO-family driver, embedded-hal 1.0 optional.

**Wiring (ESP32-S3):** ESP32-S3 SDA GPIO8 / SCL GPIO9 → TCA9548A (0x70) + external LSM6DSO32 palm (0x6A/0x6B). TCA9548A channels 0–4 → one MPU6050 (0x68) each. Common GND, 3.3 V. Check TCA9548A module pull-ups; don't stack breakout pull-ups without verifying effective resistance. I2C 400 kHz.

## 3. Filter chain (industry-standard, no_std-friendly)

**MCU side — orientation:**
- **Madgwick filter (default):** AHRS gradient-descent orientation estimate using gyro + accelerometer (no magnetometer). Best drift rejection of the lightweight filters; fuses gyro integration with accelerometer gravity correction via gradient descent on a quaternion. Outputs roll/pitch/yaw. Drop-in via `madgwick`/`ahrs` crate.
  - Why default over complementary filter: Madgwick's gradient-descent correction actively minimizes error and holds orientation tighter under sustained motion; complementary filter's simple low-pass blend still lets roll/pitch drift. No magnetometer → yaw still drifts (documented limitation), but Madgwick minimizes it.
- **Complementary filter (alternative):** lighter on flash/RAM/CPU; simpler gyro/accel blend. Swap in only if Madgwick is too heavy for the MCU budget.
- **Mahony filter (alternative):** AHRS PI-controller, very lightweight, quaternion output.

**Desktop side — cursor/gesture signal:**
- **1-Euro filter:** adaptive smoothing — responsive during fast moves, stable when still; removes jitter without lag.
- **EMA (exponential smoothing):** `smooth = alpha * new + (1-alpha) * prev`.
- **Deadzone:** zero output below a threshold (kills still-hand drift).
- **Median filter:** drops single-sample spikes from raw IMU samples before filtering.

**Gyro bias calibration:** NOT in the default path (last resort). `mpu6050-dmp` exposes register-level offset fields; add later only if drift is unacceptable. Default ships uncalibrated.

## 4. Firmware architecture (ESP32-S3, embassy + esp-hal)

```
IMU raw counts → SI (g, dps) → Madgwick AHRS (attitude per sensor)
  → mounting alignment matrix → palm-relative finger transform
  → telemetry frame → output transport: BLE HID (primary) / serial UART (dev debug)
```

Poll rate: **200 Hz (5 ms)** default, **configurable** via settings/serial command — tight gyro integration reduces drift between Madgwick corrections.
Emit rate: **100 Hz** default, **configurable** (decimation relative to poll, e.g. decimation 2 = every 2nd poll) — latest frame sent, no stale data held back.
Serial baud: **921600** default, **configurable** — ESP32-S3 UART + desktop serialport support it; allows ~100 Hz emit of ~400-500 byte JSON frames (~50 KB/sec < 92 KB/sec theoretical). Debug/dev only; production uses BLE.

**Output transport abstraction:** `Transport` trait with `send(frame)` implemented for `BleHid` (BLE HID mouse report over GATT/HOGP via `esp-radio`/`trouble-host`) and `SerialUart` (newline JSON over UART). Same telemetry struct feeds both; BLE sends packed HID mouse reports, serial sends JSON.

**Modules:**
- `drivers/` — thin wrappers around `mpu6050-dmp`, `lsm6dso`, `xca9548a` producing the telemetry sample struct.
- `fusion/attitude.rs` — Madgwick AHRS filter (unit-tested).
- `fusion/alignment.rs` — per-sensor mounting orientation matrix + palm-relative finger transform.
- `telemetry.rs` — versioned telemetry struct (schema v:1, palm + 5 fingers, status ready/missing/error) shared via `shared/` crate; serializes to JSON for UART, packs to HID report for BLE.
- `transport.rs` — `Transport` trait + `BleHid` + `SerialUat` implementations.
- `ble/` — BLE HID mouse service over `esp-radio`/`trouble-host` (GATT/HOGP), advertising, connection management, HID report descriptor.
- `main.rs` — embassy loop: init I2C, probe sensors via mux, poll 200 Hz, fuse + align, send telemetry frame via active transport (BLE preferred, serial fallback).

**Build config:** keep existing `esp-hal`, `embassy-*`, `esp-radio`, `trouble-host`, `esp-alloc` scaffold. Add `mpu6050-dmp`, `lsm6dso`, `xca9548a`, `madgwick`/`ahrs`, `serde`, `serde_json`, `heapless`. `.cargo/config.toml`, `build.rs`, `rust-toolchain.toml` unchanged.

## 5. Serial telemetry format (debug/dev only; production uses BLE)

Newline-delimited JSON, schema v:1, baud **921600**.
Decimation: poll rate / emit rate ratio (default 200/100 = 2, every 2nd poll, send latest frame).
Status: ready/missing/error. No bias-calibration fields by default.

Example frame:
```json
{"v":1,"seq":0,"t_us":123456,"calibrated":false,
 "palm":{"status":"ready","attitude_rad":[r,p,y]},
 "fingers":[{"status":"ready","attitude_rad":[r,p,y]}, ... x5]}
```

**BLE HID (production):** GATT/HOGP mouse service over `esp-radio`/`trouble-host`. Packs palm attitude → HID mouse X/Y deltas; finger poses → HID button reports (left/right/middle click, scroll). Advertises as "BIHMO AIR" mouse. Pairing/bonding support for reconnect persistence.

## 6. Desktop app — technology decision

**Is Rust the best option for the desktop app?** Mixed verdict:
- **Rust backend:** YES — serial parsing, BLE GATT/HOGP client, JSON telemetry, and input-injection coordination are all systems-level work Rust excels at. Keeps consistency with firmware; can share `serde` types via a shared crate.
- **eframe/egui frontend:** NO — it's immediate-mode GUI; achieving the polished consumer look of BIHMO Options (left nav, right settings drawer, product view, connection/battery indicators) is disproportionately hard.
- **Recommended: Tauri** (Rust backend + HTML/CSS/JS frontend). LinuxMacro (Rust + Tauri) is proven on Wayland/Arch with ydotool for input injection. Web tech makes the consumer UI achievable; Rust backend handles serial/Bluetooth/input.

**BIHMO Options feature mapping (desktop app must replicate + extend):**

| BIHMO Options feature | Desktop app implementation |
|---|---|
| Device connection & setup | BLE device discovery + connect/disconnect (primary), serial port discovery (fallback), firmware status, device detection |
| Connection states | connected/disconnected/connecting/USB detected/Bluetooth connected/firmware active |
| Main product view + left nav + right settings drawer | Tauri HTML/CSS layout |
| Connection status, battery, Bluetooth indicators | Top bar / status indicators |
| Trackpad configuration (rotation, smoothing, threshold, dead zone, hold-to-drag) | Settings tab (trackpad section — future hardware) |
| Gesture trainer (calibrate positions, record movements, live sensor reading, diagnostics) | Gesture trainer tab |
| Action assignment (clicks/scroll/shortcuts/media/system/navigation/custom combos) | Action assignment tab |
| General settings (language, startup) | Settings tab |
| Multilanguage support | i18n via frontend (future) |

**Tabs:** Connection, Live view (hand preview + plots), Gesture trainer, Action assignment, Raw data, Settings.

**Framework:** `tauri` + `tauri-build` (Rust backend) + HTML/CSS/JS frontend (vanilla or lightweight framework). `serialport` + `serde_json` for UART debug; `bt-hci`/`trouble-host` or a Rust BLE client crate for GATT/HOGP connection to the device. Frontend: charting library for plots, CSS for layout.

**Input injection on Wayland/niri:** `ydotool` + `ydotoold` (/dev/uinput, needs input group/root) — proven on niri, used by LinuxMacro/deskbrid. Alternative: `wdotool-core` (Rust lib, libei/wlr-virtual-pointer) — compositor-friendly but experimental. `enigo-rs` has experimental Wayland support but is X11-primary.

**Control logic:** palm attitude → cursor delta (1-Euro + deadzone + sensitivity); finger poses/gestures → click/scroll/shortcut actions via ydotool CLI from Rust backend.

**Shared types:** `shared/` crate with `serde` telemetry structs used by both firmware (serialize) and desktop (deserialize), keeping the wire format in sync.

## 7. Limitations (documented, not in scope to fix)

- 6-axis IMUs: orientation only, no stable absolute position; yaw drifts without magnetometer; acceleration integration ≠ dependable hand translation.
- One sensor per finger = one segment, not full joint articulation; no contact force/flex sensing. Circular trackpad is future work.
- ESP32-S3 has one I2C bus; palm LSM6DSO32 + TCA9548A share it (no address collision: 0x6A/0x6B vs 0x70).
- `no_std` + `alloc` constrained heap (~128 KB); avoid large allocations in hot paths.
- BLE HID requires GATT/HOGP on both sides (firmware peripheral + desktop client); serial remains as debug/dev fallback.
- Onboard LSM6DS3TR-C (nRF52840 Sense) not available on ESP32-S3; external LSM6DSO32 used instead.
- Tauri desktop app requires Node.js/npm for frontend build and webkitgtk on Linux.

## 8. Task list

1. Add `mpu6050-dmp`, `lsm6dso`, `xca9548a`, `madgwick`/`ahrs`, `serde`, `serde_json`, `heapless` to `Cargo.toml` (keep existing esp-hal/embassy/esp-radio/trouble-host scaffold).
2. Create `shared/` crate with `serde` telemetry structs (used by both firmware and desktop).
3. Write `drivers/` wrappers adapting the three crates to esp-hal I2C + telemetry sample struct.
4. Add `fusion/attitude.rs` Madgwick AHRS filter (unit-tested).
5. Add `fusion/alignment.rs` mounting matrix + palm-relative finger transform.
6. Add `telemetry.rs` versioned telemetry struct + JSON serialization (uses `shared` types).
7. Add `transport.rs` — `Transport` trait + `BleHid` + `SerialUart` implementations.
8. Add `ble/` — BLE HID mouse service over `esp-radio`/`trouble-host` (GATT/HOGP, advertising, connection, HID report descriptor).
9. Rewrite `main.rs` embassy loop: probe, poll at configurable rate (default 200 Hz), fuse + align, send telemetry via active transport (BLE preferred, serial fallback).
10. Unit tests for attitude/alignment/telemetry (host `cargo test`).
11. Scaffold `desktop-app/` as Tauri project: `tauri` + `tauri-build` backend + HTML/CSS/JS frontend.
12. Add `serialport`, `serde_json`, `shared`, BLE client crate to desktop backend deps.
13. Write desktop app: connection tab (BLE discovery + connect, serial fallback), live hand preview, plots, gesture trainer, action assignment, raw data, settings (HTML/CSS/JS frontend + Rust backend commands).
14. Desktop input injection via `ydotool` CLI from Rust backend, gated on gesture/pose triggers.
15. `cargo check` firmware + desktop; `cargo test` both; `cargo tauri build`/`dev` desktop.
16. Phase 2: circular trackpad. Phase 3: gyro bias calibration (last resort).

## 9. Open questions

1. Wayland/niri input injection: confirm `ydotool`+`ydotoold` works under niri, or use `wdotool-core` (Rust lib).
2. BLE client crate for desktop: `bt-hci`/`trouble-host` (firmware side already in Cargo.toml) vs a dedicated Rust BLE GATT client crate for the Tauri backend.
3. `lsm6dso` crate version 0.2.1 has sparse docs (30% documented); verify register config matches LSM6DSO32, or substitute direct embedded-hal I2C reads.
4. Tauri frontend: vanilla HTML/CSS/JS vs lightweight framework (preact/vue) — keeps build simple either way.
5. Shared crate: publish as path dependency in workspace, or inline duplicate structs? (Path dep recommended to keep wire format in sync.)
