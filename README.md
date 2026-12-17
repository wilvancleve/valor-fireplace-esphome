# Valor G3.5 / Valor 10 (B6R-HAT / B6R-RAP) — ESPHome CC1101 Controller

Local, cloud-free Home Assistant control and live telemetry for **Valor G3.5** gas fireplaces using the **Valor 10 handset** (Mertik Maxitrol **B6R-HAT**, FCC ID `RTD-B6RHAT`) and **Mertik Maxitrol B6R-RAP receiver** at ~918 MHz, built for the **LilyGO T-Embed CC1101** (ESP32-S3) using native **ESPHome** (`2026.11+`).

The CC1101 stays in **continuous hardware-synced RX mode** so it overhears every button press, hold, and periodic thermostat beacon from your physical Valor 10 handset—keeping your RF packet counter, room temperature, and Home Assistant flame state automatically in sync without breaking the native handset.

> [!WARNING]
> **Gas Appliance Safety Notice:** This project controls a gas-burning appliance over RF. Use entirely at your own risk. Never rely on home automation for unattended ignition, keep your physical Valor 10 handset powered and within range so the fireplace's built-in thermostat / communication-loss failsafes remain active, and always test with visual supervision of the burner.
>
> **Firmware safety invariants:** The fireplace's mechanical thermocouple flame-failure interlock is completely untouched. `fan.fireplace` uses `restore_mode: NO_RESTORE` so reboots never transmit actuation commands; boot and 60 s background polls only send the benign `0x09` status poll; `0x08` power-toggle commands (cold ignition / full off) are gated on having received at least one confirmed B6R-RAP receiver ACK (`receiver_seen`); flame sliders bottom out at `10%` (Min Flame) and larger moves (`> 20%` or from Standby Pilot) home to the deterministic Max Flame end-stop (`0x17`) before stepping down so a level adjustment can never overshoot into Standby Pilot; and an absolute wall-clock TX watchdog (`3 s` for single commands, `9 s` for streamed holds/walks) prevents any TX burst from ever hanging mid-stream.

---

## Features

- **Native ESPHome + Home Assistant integration** (encrypted API, OTA updates, zero cloud or hub required).
- **Bidirectional RF control & confirmation:** Transmits bit-exact 918 MHz Wake-On-Radio frames and immediately switches back to RX (`< 1 ms`) to capture the B6R-RAP receiver's 21–23 ms ACK.
- **Full native Valor 10 coexistence:** Continuously listens for presses, holds, and periodic beacons from your real Valor 10 handset and updates Home Assistant immediately (`< 5 ms`).
- **Built-in 1.9" ST7789V status display & local dial controls:**
  - Live landscape status screen with color-coded state banner (`MAX FLAME`, `BURNING`, `MIN FLAME`, `STANDBY PILOT`, `IGNITING`, `SHUTTING DOWN`, `OFF`), flame level bar, room temperature (`°F`), pilot thermocouple heat, HA/Wi-Fi link indicator, RSSI, packet counter, and live battery icon + percentage (green `+` while charging).
  - **Rotary wheel (`GPIO4`/`GPIO5`):** Spin to adjust target flame level in 5% steps (`10%` Min Flame floor to `100%` Max Flame) with live yellow `SET FLAME` preview; commits a single RF command 600 ms after you stop turning.
  - **Center button (`GPIO0`):** Short press toggles Fireplace On/Off; long press (≥ 1.2 s) triggers a benign `0x09` status poll without changing the flame.
- **Home Assistant Entities (Voice-Ready):**
  - `fan.fireplace` — Unified voice-friendly Fireplace entity (`speed_count: 10` → `10%` Min Flame to `100%` Max Flame, `icon: mdi:fireplace`, `restore_mode: NO_RESTORE`). Handles *"Turn on fireplace"*, *"Turn off fireplace"*, and *"Set fireplace to 50%"* (automatically turning on from Standby Pilot or Cold Off and landing at the requested level) across HA Assist, Alexa, Google Assistant, and HomeKit without being affected by *"Turn off all the lights"*. Off walks directly to Standby Pilot by default (or extinguishes the pilot when `Turn Off Extinguishes Pilot` is enabled).
  - `number.flame_level` — `10–100%` fine slider (`10%` = Min Flame floor, `15–90%` = intermediate, `100%` = Max Flame; cannot accidentally walk down to Standby Pilot). Moves `> 20%` (or from Standby Pilot) automatically home via `0x17` (Max Flame) and step cleanly down from the deterministic Max end-stop; small nudges (`≤ 20%`) step directly.
  - `select.flame_preset` — `Off (Pilot Out)`, `Standby Pilot`, `Min Flame`, `Medium Flame`, `Max Flame`.
  - `light.display_backlight` — PWM brightness control for the built-in ST7789V display.
  - Direct buttons: `Max Flame`, `Min Flame`, `Flame Up`, `Flame Down`, `Standby Pilot`, `Turn On`, `Full Off (Extinguish Pilot)`, and diagnostic `Poll Status`.
  - Live telemetry sensors: `Fireplace State`, `Pilot Lit`, `Thermocouple Heat`, `Handset Room Temperature`, `Handset Setpoint`, `Handset Mode`, `Receiver Signal (dBm)`, `RF Packet Counter`, `Handset Synced`, plus internal `Battery Level (%)`, `Battery Voltage (V)`, and `Battery Current (A)` via the onboard BQ27220 fuel gauge.

---

## Hardware

- **Board:** [LilyGO T-Embed CC1101](https://lilygo.cc/products/t-embed-cc1101) (ESP32-S3-WROOM-1, 16 MB flash, integrated TI CC1101 sub-GHz transceiver + 868/915 MHz RF switch).
- **Fireplace:** Tested on a Valor G3.5 with **Valor 10 handset** (Mertik Maxitrol **B6R-HAT**, FCC ID `RTD-B6RHAT`) and **Mertik Maxitrol B6R-RAP receiver** (~918 MHz North America model). *(European 868 MHz Mertik Symax units may use a similar packet format on a different carrier frequency.)*

### LilyGO T-Embed CC1101 Pinout Used

| Function | GPIO | Notes |
|---|---|---|
| Peripheral Power Enable | `GPIO15` | Held `HIGH` (`ALWAYS_ON`) |
| RF Switch (`SW1`, `SW0`) | `GPIO47=0`, `GPIO48=1` | Selects 868/915 MHz path |
| SD Card CS | `GPIO13` | Held `HIGH` to keep SPI bus free |
| SPI (`CLK`, `MOSI`, `MISO`) | `GPIO11`, `GPIO9`, `GPIO10` | Shared SPI2 bus (CC1101 + ST7789V) |
| CC1101 `CS`, `GDO0` | `GPIO12`, `GPIO3` | Packet-mode FIFO interrupt on `GDO0` |
| ST7789V LCD (`CS`, `DC`, `BL`) | `GPIO41`, `GPIO16`, `GPIO21` | 1.9" 170×320 landscape status display + PWM backlight |
| I²C (`SDA`, `SCL`) | `GPIO8`, `GPIO18` | Onboard BQ27220 battery fuel gauge (`0x55`) |
| Rotary Wheel (`A`, `B`) | `GPIO4`, `GPIO5` | Adjusts flame level in 5% steps (600 ms settle debounce) |
| Rotary Encoder Button | `GPIO0` | Short press toggles On/Off; long press (≥ 1.2 s) polls `0x09` |

---

## Quick Start

### 1. Discover Your Fireplace's 16-Bit Pair Address

Each Valor 10 handset / B6R-RAP receiver pair shares a unique 16-bit address (~65,000 "electronics codes"). You can read yours cleanly with the included receive-only sniffer:

```bash
esphome run valor-sniffer.yaml --device /dev/cu.usbmodemXXXX
```

> **Tip (ESP32-S3 bootloader mode):** If your first USB-C flash reports `Wrong boot mode detected`, hold down the center rotary encoder button (`GPIO0`) while plugging in USB-C (or tapping the recessed Reset pinhole), release after 1 second, and run the upload again.

Press Flame Up or Down on your Valor 10 remote (or wait for a periodic beacon). You'll see hardware-CRC-validated lines like:

```text
[I][valor]: len=14 rssi=-78.0 foff=7935Hz | BEACON addr=ABCD cnt=0x84 temp?=18.50C | AB CD 09 00 84 ...
[I][valor]: len=14 rssi=-80.0 foff=9521Hz | FRAME  addr=ABCD type=09 sub=2D b4=00 | AB CD 09 2D 00 ...
```

Note your 4-hex-digit `addr=ABCD` (and optionally check `foff`—if your unit sits slightly higher or lower than `918.008MHz`, adjust `frequency:` in `fireplace-rf.yaml`).

### 2. Configure `secrets.yaml`

Copy the template and fill in your Wi-Fi credentials, ESPHome API key, and your discovered `valor_address`:

```bash
cp secrets.yaml.example secrets.yaml
```

Generate a 32-byte base64 API encryption key if you don't already have one:

```bash
python3 -c "import base64, os; print(base64.b64encode(os.urandom(32)).decode())"
```

### 3. Flash `fireplace-rf.yaml` & Add to Home Assistant

```bash
esphome run fireplace-rf.yaml --device /dev/cu.usbmodemXXXX
```

Once connected to Wi-Fi, Home Assistant will auto-discover **`Fireplace RF`** via the ESPHome integration (or add `fireplace-rf.local` manually with your `api_encryption_key`). After the initial USB-C flash, all future updates can be pushed over Wi-Fi OTA (`esphome run fireplace-rf.yaml`).

---

## Decoded RF Protocol Reference

### Physical & Link Layer

| Parameter | Value |
|---|---|
| Carrier Frequency | `918.008 MHz` (918.0 MHz nominal; tested `foff = 0 Hz` against B6R-RAP) |
| Modulation | GFSK (`32,000 bps`, `38 kHz` deviation) |
| Wake-On-Radio Preamble | Long alternating `0x55`/`0xAA` run (~16.75–24 ms; `valor_rf.h` sends 67 seamless bytes = `16.75 ms` using 24B HW preamble + 2B `0xAAAA` sync + 41B FIFO `0xAA` + 1-bit-shifted core) |
| Sync Word | 4 bytes: `02 01 01 A8` (not covered by CRC; RX locks on `sync1=0x01, sync0=0xA8`) |
| Framing | Variable-length packet mode; length byte `0x0E` (14 payload bytes) |
| Checksum | Standard TI CC1101 / IBM **CRC-16** (`poly=0x8005`, `init=0xFFFF`, `xorout=0x0000`, MSB-first) over `[0x0E, payload[0..13]]` — no cryptographic MAC |
| Handshake Cadence | Handset retries every `61–62 ms` (incrementing `cnt` each frame) until the B6R-RAP wakes and replies `~21–23 ms` later |

### Handset → Receiver Frame (`14 bytes`, `byte[3] = 0x00`)

| Offset | Name | Description |
|---|---|---|
| `0..1` | `ADDR` | 16-bit pair address (big-endian) |
| `2` | `CMD` | Command opcode (see table below) |
| `3` | `DIR` | `0x00` (Handset → Receiver) |
| `4` | `CNT` | 8-bit wrapping packet counter (`0x00–0xFF`, +1 per TX frame/retry) |
| `5` | `CONST` | `0x1D` |
| `6..7` | `TEMP` | Handset ambient temperature, little-endian `uint16` (`°C × 100`, `0.25 °C` steps) |
| `8..9` | `SETP` | Thermostat setpoint, little-endian `uint16` (`°C × 100`) |
| `10` | `MODE` | `0x01` = Manual ON, `0x02` = Thermostat ON, `0x10` = Off |
| `11..13` | `TAIL` | `00 90 FC` |

#### Command Opcodes (`byte[2]`)

| Opcode | Action | Notes |
|---|---|---|
| `0x04` | Flame Up (▲) | Single tap until ACK, or continuous `61 ms` stream while held |
| `0x3B` | Flame Down (▼) | Single tap until ACK, or continuous `61 ms` stream while held (~32–38 frames from Min Flame → Standby Pilot) |
| `0x17` | Max Flame | Double-click Up shortcut |
| `0x16` | Min Flame | Double-click Down shortcut |
| `0x08` | Power Toggle | Full OFF (pilot out) when lit; Cold Ignition when cold OFF (`MODE = 0x10`) |
| `0x09` | Status / Beacon | Periodic thermostat/status poll (benign; elicits receiver ACK without moving valve) |
| `0x10` | Pairing | Subtypes `0x01` / `0x07` observed during receiver reset + re-pair |

### Receiver (B6R-RAP) → Handset ACK (`14 bytes`, `~21–23 ms` after RX)

| Offset | Name | Description |
|---|---|---|
| `0..1` | `ADDR` | 16-bit pair address |
| `2` | `CMD` | Echoes the command opcode just received |
| `3` | `TC_HEAT` | Thermocouple / pilot heat reading (`~0x05–0x08` cold OFF, `0x1E` pilot warming, `0x2A–0x30` hot/running) |
| `4` | `ZERO` | `0x00` |
| `5` | `FLAGS` | Bit `0x40` = Pilot/Fireplace Lit (`0x40`/`0x42`/`0x48`/`0x4A`/`0x4C` when lit; `0x0A`/`0x0C` when cold OFF); bit `0x04` = Main burner closed (`0x4C` = Standby Pilot, `0x0C` = Cold OFF, `0x44` = Shutting Down; note `0x48` can also appear on Standby Pilot so `0x48` alone does not promote Pilot to burning); bit `0x02` = mechanical end-stop (`0x4A` = Lit + Max Flame stop) |
| `6` | `OP_STATE` | `0x00` = Idle, `0x01` = Igniting pilot (sparking), `0x08` = Shutting down to OFF |
| `7..13` | `TAIL` | `10 05 FC 00 00 00 1B` |

### Counter & Coexistence Notes

- Single commands (`0x09`, `0x16`, `0x17`, `0x08`) use `stop_on_ack` and return to RX after every frame to catch the B6R-RAP's 21–23 ms ACK, keeping counter drift minimal (typically 1–6 frames).
- On the tested B6R-RAP receiver, both arbitrary post-reboot counters and immediate physical Valor 10 handset presses following a streamed Standby Pilot walk (`45` frames of `0x3B` from Min Flame, or `110` from higher) were accepted without lag—suggesting `CNT` acts as duplicate-frame suppression rather than a strict forward-only rolling window. On other Mertik firmware revisions, long streamed holds could temporarily advance the receiver's counter ahead of the physical handset until the handset retries a few frames.

---

## Development & Host Unit Tests

Pure protocol functions (`crc16_cc1101` and `build_tx_frame`) can be verified directly on a desktop host without flashing hardware:

```bash
g++ -std=c++17 -Wall -Wextra -Werror tests/test_valor_rf.cpp -o /tmp/test_valor_rf && /tmp/test_valor_rf
```

---

## Repository Contents

- `fireplace-rf.yaml` — Main ESPHome Home Assistant controller configuration.
- `valor_rf.h` — Reusable C++ protocol implementation (CRC-16, 67-byte Wake-On-Radio TX, continuous RX tracking, non-blocking retry & Standby Pilot state machine, TX safety watchdog).
- `valor-sniffer.yaml` — Receive-only hardware-synced sniffer for discovering your fireplace address and calibrating frequency offset.
- `tests/test_valor_rf.cpp` — Host-side C++ unit tests for CRC-16 and 1-bit-shifted TX frame packing.
- `secrets.yaml.example` — Template for local Wi-Fi, API key, and fireplace pair address.

---

## License

MIT — see [LICENSE](LICENSE).
