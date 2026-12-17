#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#ifndef VALOR_RF_HOST_TEST
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/components/cc1101/cc1101.h"
#endif

namespace valor_rf {

static const char *const TAG = "valor_rf";

// Valor 10 (B6R-HAT / RTD-B6RHAT) -> Mertik B6R-RAP command opcodes (byte[2] of 14-byte payload)
static constexpr uint8_t CMD_FLAME_UP    = 0x04;
static constexpr uint8_t CMD_POWER_TOG   = 0x08;  // Full OFF when lit; Cold Ignite when OFF
static constexpr uint8_t CMD_POLL        = 0x09;  // Periodic status / thermostat beacon
static constexpr uint8_t CMD_FLAME_MIN   = 0x16;  // Double-click Down (min flame)
static constexpr uint8_t CMD_FLAME_MAX   = 0x17;  // Double-click Up (max flame)
static constexpr uint8_t CMD_FLAME_DOWN  = 0x3B;

// Handset mode values (byte[10] of 14-byte payload)
static constexpr uint8_t MODE_MANUAL     = 0x01;
static constexpr uint8_t MODE_THERMOSTAT = 0x02;
static constexpr uint8_t MODE_OFF        = 0x10;

// Receiver status flags (byte[5] of 14-byte B6R-RAP ACK)
static constexpr uint8_t RX_FLAG_LIT           = 0x40;  // Pilot / burner lit
static constexpr uint8_t RX_FLAG_POST_IGN      = 0x08;  // Set across lit states after ignition
static constexpr uint8_t RX_FLAG_BURNER_CLOSED = 0x04;  // Definitely closed when set (0x4C = Standby Pilot, 0x0C = Cold Off); note 0x48 (bit clear) can also appear on Standby Pilot
static constexpr uint8_t RX_FLAG_ENDSTOP       = 0x02;  // Mechanical end-stop reached (0x4A = Max Flame)
static constexpr uint8_t RX_MASK_MAX_STOP      = RX_FLAG_LIT | RX_FLAG_POST_IGN | RX_FLAG_ENDSTOP;

// Receiver operation state (byte[6] of 14-byte B6R-RAP ACK)
static constexpr uint8_t OP_IDLE         = 0x00;
static constexpr uint8_t OP_IGNITING     = 0x01;
static constexpr uint8_t OP_SHUTDOWN     = 0x08;

// TX frame layout (63-byte FIFO payload paired with 24B HW preamble + 2B 0xAAAA HW sync)
static constexpr size_t FIFO_PREAMBLE_LEN = 41;
static constexpr size_t TX_FRAME_LEN      = FIFO_PREAMBLE_LEN + 22;  // 63 bytes (<= 64-byte CC1101 TX FIFO)

// Calibration constants (derived from Valor G3.5 / Mertik GV60 captures at 61 ms/frame):
//    0% = Standby Pilot (or Off)
//   10% = Min Flame (0x16)  — lowest level reachable from the HA slider / voice percentage
//  100% = Max Flame (0x17)
// Min <-> Max full travel ~64 frames (~3.9s) -> 90% / 64 = 1.40625% per frame
// Min -> Standby Pilot ~32-38 frames (~2.0-2.3s)
static constexpr float MIN_FLAME_PCT            = 10.0f;
static constexpr uint8_t MAX_TO_MIN_FRAMES      = 64;
static constexpr float PCT_PER_FRAME            = (100.0f - MIN_FLAME_PCT) / static_cast<float>(MAX_TO_MIN_FRAMES);
static constexpr float HOMING_THRESHOLD_PCT     = 20.0f;  // Moves > 20% (or from Pilot) home to Max first
static constexpr uint8_t PILOT_WALK_FROM_MIN    = 45;     // ~2.7 s at 61 ms/frame (Min -> Standby Pilot)
static constexpr uint8_t PILOT_WALK_FULL        = 110;    // ~6.7 s at 61 ms/frame (Max -> Standby Pilot)

// Hard wall-clock safety bounds on any single TX burst
static constexpr uint32_t TX_WATCHDOG_ACK_MS    = 3000;  // stop_on_ack commands (max ~25 x 61 ms = 1.5 s)
static constexpr uint32_t TX_WATCHDOG_STREAM_MS = 9000;  // streamed holds/walks (max 110 x 61 ms = 6.7 s)

// CC1101 / IBM CRC-16: poly=0x8005, init=0xFFFF, xorout=0x0000, MSB-first
inline uint16_t crc16_cc1101(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; bit++) {
      if (crc & 0x8000) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x8005);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

// Pure frame builder (tested on host in tests/test_valor_rf.cpp).
// Produces the 63-byte CC1101 TX FIFO payload that follows 24B HW preamble (0xAA) + 2B HW sync (0xAAAA):
//   [41 x 0xAA] + [1-bit '1' || 02 01 01 A8 || 0E || payload[0..13] || CRC16-0x8005 || 7-bit '0']
// Total unbroken alternating preamble = 67 bytes (16.75 ms), transitioning seamlessly into 02 01 01 A8.
inline void build_tx_frame(const uint8_t payload[14], uint8_t out[TX_FRAME_LEN]) {
  uint8_t raw21[21];
  raw21[0] = 0x02;
  raw21[1] = 0x01;
  raw21[2] = 0x01;
  raw21[3] = 0xA8;
  raw21[4] = 0x0E;
  std::memcpy(&raw21[5], payload, 14);

  uint16_t crc = crc16_cc1101(&raw21[4], 15);
  raw21[19] = static_cast<uint8_t>((crc >> 8) & 0xFF);
  raw21[20] = static_cast<uint8_t>(crc & 0xFF);

  std::memset(out, 0xAA, FIFO_PREAMBLE_LEN);
  out[FIFO_PREAMBLE_LEN] = static_cast<uint8_t>(0x80 | (raw21[0] >> 1));
  for (size_t i = 1; i < 21; i++) {
    out[FIFO_PREAMBLE_LEN + i] = static_cast<uint8_t>(((raw21[i - 1] & 0x01) << 7) | (raw21[i] >> 1));
  }
  out[FIFO_PREAMBLE_LEN + 21] = static_cast<uint8_t>((raw21[20] & 0x01) << 7);
}

#ifndef VALOR_RF_HOST_TEST

// Multi-step non-blocking sequence state machine:
//   - While `seq_waiting_tx` is true, the sequence waits for the current TX burst to finish,
//     at which point `on_tx_finished_()` clears `seq_waiting_tx` and sets `seq_deadline_ms`.
//   - Once `seq_waiting_tx` is false and `(int32_t)(now - seq_deadline_ms) >= 0`, the next step runs.
enum class SeqMode : uint8_t {
  NONE = 0,
  IGNITE_FOLLOW_POLL,  // Polls every 5s after 0x08 (cold ignite or full off); applies pending_target_pct once lit
  MAX_THEN_WALK_DOWN,  // Sends 0x17 (Max Flame), waits for valve to hit Max end-stop, then walks down to homing_target_pct
  LEVEL_FOLLOW_POLL,   // Single 0x09 status poll 1.5s after a flame height move or Standby Pilot walk -> NONE
};

class ValorController {
 public:
  uint16_t address{0x0000};  // Set from secrets.yaml on boot (see valor-sniffer.yaml to discover yours)

  // Tracked state from native Valor 10 (B6R-HAT) handset (continuous RX)
  bool handset_synced{false};
  uint8_t last_cnt{0};
  uint16_t temp_raw{2000};     // 20.00 C default until heard
  uint16_t setpoint_raw{2000}; // 20.00 C default until heard
  uint8_t handset_mode{MODE_MANUAL};
  uint32_t last_handset_ms{0};

  // Overheard native handset hold-streak tracking
  uint8_t overheard_up_streak{0};
  uint8_t overheard_down_streak{0};
  float overheard_down_start_pct{0.0f};
  uint32_t last_overheard_up_ms{0};
  uint32_t last_overheard_down_ms{0};

  // Tracked state from Mertik B6R-RAP receiver ACKs
  bool receiver_seen{false};
  uint8_t last_ack_cmd{0};
  uint8_t tc_heat{0};
  uint8_t rx_flags{0};
  uint8_t op_state{0};
  float last_ack_rssi{0};
  uint32_t last_ack_ms{0};
  uint32_t ack_seq{0};

  // Dirty flags so ESPHome publishes entities immediately on change
  bool handset_dirty{false};
  bool receiver_dirty{false};
  bool level_dirty{false};

  // Non-blocking TX burst / hold state machine
  bool tx_active{false};
  uint8_t tx_cmd{0};
  uint8_t tx_mode_override{0};
  uint8_t tx_attempts_sent{0};
  uint8_t tx_max_attempts{25};
  bool tx_stop_on_ack{true};
  uint32_t tx_ack_seq_start{0};
  uint32_t tx_last_start_ms{0};
  uint32_t tx_last_frame_ms{0};
  uint32_t tx_start_ms{0};
  uint32_t tx_deadline_ms{0};  // Absolute wall-clock safety cap on tx_active
  bool tx_last_acked{false};

  // High-level multi-step sequence state (explicit wait-for-TX vs deadline)
  SeqMode seq_mode{SeqMode::NONE};
  bool seq_waiting_tx{false};
  uint32_t seq_deadline_ms{0};
  uint8_t seq_polls_left{0};

  // Stashed slider target when cmd_set_flame_level() initiates cold ignition (<0 = none)
  float pending_target_pct{-1.0f};

  // Max-then-Walk-Down homing state (for moves > HOMING_THRESHOLD_PCT or from Standby Pilot)
  float homing_target_pct{-1.0f};
  uint32_t homing_settle_ms{4200};

  // Open-loop estimated flame height (0% = Off/Pilot, 10% = Min, 100% = Max)
  // Updated from BOTH our own TX commands AND overheard native Valor 10 presses/holds.
  float flame_level_pct{0.0f};
  bool estimated_burner_on{false};
  bool state_restored{false};

  bool is_lit() const { return receiver_seen && ((rx_flags & RX_FLAG_LIT) != 0); }
  bool is_igniting() const { return receiver_seen && (op_state == OP_IGNITING); }
  bool is_shutting_down() const { return receiver_seen && (op_state == OP_SHUTDOWN); }
  float ambient_temp_c() const { return temp_raw / 100.0f; }
  float setpoint_c() const { return setpoint_raw / 100.0f; }

  // Rounded to nearest 5% for clean HA slider display
  float flame_level_rounded() const {
    float v = std::round(this->flame_level_pct / 5.0f) * 5.0f;
    return std::max(0.0f, std::min(100.0f, v));
  }

  const char *handset_mode_string() const {
    if (!handset_synced) return "Waiting for Handset";
    if (handset_mode == MODE_MANUAL) return "Manual";
    if (handset_mode == MODE_THERMOSTAT) return "Thermostat";
    if (handset_mode == MODE_OFF) return "Off";
    return "Other";
  }

  const char *state_string() const {
    if (!receiver_seen) return "Unknown";
    if (op_state == OP_IGNITING) return "Igniting";
    if (op_state == OP_SHUTDOWN) return "Shutting Down";
    if ((rx_flags & RX_FLAG_LIT) == 0) return "Off";
    if (!estimated_burner_on) return "Standby Pilot";
    if (flame_level_pct <= MIN_FLAME_PCT + 3.0f) return "Min Flame";
    if (flame_level_pct >= 95.0f) return "Max Flame";
    return "Burning";
  }

  const char *preset_string() const {
    if (!receiver_seen) return "Standby Pilot";
    if ((rx_flags & RX_FLAG_LIT) == 0 && op_state != OP_IGNITING) return "Off (Pilot Out)";
    if (!estimated_burner_on) return "Standby Pilot";
    if (flame_level_pct <= 20.0f) return "Min Flame";
    if (flame_level_pct >= 85.0f) return "Max Flame";
    return "Medium Flame";
  }

  void set_flame_level_internal_(float pct, bool burner_on) {
    float clamped = std::max(0.0f, std::min(100.0f, pct));
    if (std::fabs(clamped - this->flame_level_pct) > 0.1f || burner_on != this->estimated_burner_on) {
      this->flame_level_pct = clamped;
      this->estimated_burner_on = burner_on;
      this->level_dirty = true;
      this->receiver_dirty = true;
    }
  }

  // Configure CC1101 for high-sensitivity RX (no relative CS gating; hardware max length capped at 16).
  void configure_rx_registers(esphome::cc1101::CC1101Component *radio) {
    radio->set_idle();
    radio->set_num_preamble(2);
    radio->set_sync_mode(esphome::cc1101::SyncMode::SYNC_MODE_16_16);
    radio->set_carrier_sense_above_threshold(false);
    radio->set_sync1(0x01);
    radio->set_sync0(0xA8);
    radio->set_crc_enable(true);
    // Intentional register ordering for ESPHome's CC1101Component:
    // set_packet_length(0) switches LENGTH_CONFIG to VARIABLE without modifying PKTLEN (which was
    // left at 63 after TX). Writing 16 first sets PKTLEN=16, then 0 switches to VARIABLE so the
    // CC1101 hardware rejects any noise burst claiming a length > 16 bytes.
    radio->set_packet_length(16);
    radio->set_packet_length(0);
    radio->begin_rx();
    radio->loop();
  }

  void on_rx_packet(const std::vector<uint8_t> &x, float freq_offset, float rssi, uint8_t lqi) {
    if (x.size() != 14) return;
    uint16_t addr = (static_cast<uint16_t>(x[0]) << 8) | x[1];
    if (addr != this->address) return;

    uint32_t now = millis();
    if (x[3] == 0x00) {
      // --- Overheard Native Valor 10 (B6R-HAT) Handset -> Receiver frame ---
      this->handset_synced = true;
      this->last_cnt = x[4];
      this->temp_raw = static_cast<uint16_t>(x[6]) | (static_cast<uint16_t>(x[7]) << 8);
      this->setpoint_raw = static_cast<uint16_t>(x[8]) | (static_cast<uint16_t>(x[9]) << 8);
      this->handset_mode = x[10];
      this->last_handset_ms = now;
      this->handset_dirty = true;

      uint8_t cmd = x[2];
      // Cancel any in-progress homing if the user manually operates the physical Valor 10 handset
      if (cmd != CMD_POLL && this->seq_mode == SeqMode::MAX_THEN_WALK_DOWN) {
        this->seq_mode = SeqMode::NONE;
        this->seq_waiting_tx = false;
        this->homing_target_pct = -1.0f;
      }
      if (cmd == CMD_FLAME_MAX) {
        this->pending_target_pct = -1.0f;
        this->overheard_up_streak = 0;
        this->overheard_down_streak = 0;
        this->set_flame_level_internal_(100.0f, true);
      } else if (cmd == CMD_FLAME_MIN) {
        this->pending_target_pct = -1.0f;
        this->overheard_up_streak = 0;
        this->overheard_down_streak = 0;
        this->set_flame_level_internal_(MIN_FLAME_PCT, true);
      } else if (cmd == CMD_POWER_TOG) {
        this->pending_target_pct = -1.0f;
        this->overheard_up_streak = 0;
        this->overheard_down_streak = 0;
        if (x[10] == MODE_OFF) {
          this->set_flame_level_internal_(100.0f, true);
        } else {
          this->set_flame_level_internal_(0.0f, false);
        }
      } else if (cmd == CMD_FLAME_DOWN) {
        this->pending_target_pct = -1.0f;
        this->overheard_up_streak = 0;
        if (now - this->last_overheard_down_ms < 250) {
          if (this->overheard_down_streak < 255) this->overheard_down_streak++;
        } else {
          this->overheard_down_streak = 1;
          this->overheard_down_start_pct = this->flame_level_pct;
        }
        this->last_overheard_down_ms = now;

        // Ignore first 2 WoR retry frames, then track continuous step-down.
        // Only snap early to Standby Pilot on streak >= 26 if the hold began near Min Flame (<=20%);
        // holding Down from Max Flame (100%) walks smoothly down at ~1.41%/frame instead of jumping to 0%.
        if (this->overheard_down_streak >= 3) {
          float next_pct = std::max(0.0f, this->flame_level_pct - PCT_PER_FRAME);
          bool started_near_min = (this->overheard_down_start_pct <= MIN_FLAME_PCT + 10.0f);
          bool reached_pilot = (next_pct <= 2.5f) || (started_near_min && this->overheard_down_streak >= 26);
          if (reached_pilot) {
            if (this->estimated_burner_on) {
              ESP_LOGI(TAG, "Overheard Valor 10 hold-down (%u frames from %.0f%%) -> Standby Pilot",
                       this->overheard_down_streak, this->overheard_down_start_pct);
            }
            this->set_flame_level_internal_(0.0f, false);
          } else {
            this->set_flame_level_internal_(next_pct, true);
          }
        }
      } else if (cmd == CMD_FLAME_UP) {
        this->pending_target_pct = -1.0f;
        this->overheard_down_streak = 0;
        if (now - this->last_overheard_up_ms < 250) {
          if (this->overheard_up_streak < 255) this->overheard_up_streak++;
        } else {
          this->overheard_up_streak = 1;
        }
        this->last_overheard_up_ms = now;

        // Ignore first 2 WoR retry frames, then track continuous step-up
        if (this->overheard_up_streak >= 3) {
          float next_pct = std::min(100.0f, this->flame_level_pct + PCT_PER_FRAME);
          bool burner_on = this->estimated_burner_on || (this->overheard_up_streak >= 10) || (next_pct >= MIN_FLAME_PCT);
          if (burner_on && next_pct < MIN_FLAME_PCT) {
            next_pct = MIN_FLAME_PCT;
          }
          this->set_flame_level_internal_(next_pct, burner_on);
        }
      }

      ESP_LOGI(TAG, "RX HANDSET cmd=0x%02X cnt=0x%02X temp=%.2fC setp=%.2fC mode=0x%02X est=%.0f%% rssi=%.1f",
               x[2], x[4], this->ambient_temp_c(), this->setpoint_c(), x[10], this->flame_level_pct, rssi);
    } else {
      // --- Mertik B6R-RAP Receiver -> Handset ACK frame ---
      this->receiver_seen = true;
      this->last_ack_cmd = x[2];
      this->tc_heat = x[3];
      this->rx_flags = x[5];
      this->op_state = x[6];
      this->last_ack_rssi = rssi;
      this->last_ack_ms = now;
      this->ack_seq++;
      this->receiver_dirty = true;

      // Ground-truth cross-checks from receiver hardware flags & echoed command opcode.
      // Note: flags=0x48 (bit 0x04 clear) can be reported on Standby Pilot as well as Min/Mid Flame,
      // so an ambiguous 0x48 poll reply must NOT promote Standby Pilot into burning.
      if ((this->rx_flags & RX_FLAG_LIT) == 0 && this->op_state != OP_IGNITING) {
        // Hardware confirms pilot & burner are completely OFF
        this->set_flame_level_internal_(0.0f, false);
      } else if ((this->rx_flags & RX_FLAG_LIT) != 0) {
        if (this->seq_mode == SeqMode::MAX_THEN_WALK_DOWN) {
          // Keep UI cleanly at target level while homing via Max Flame (0x17)
        } else if (this->last_ack_cmd == CMD_FLAME_MAX) {
          this->set_flame_level_internal_(100.0f, true);
        } else if (this->last_ack_cmd == CMD_FLAME_MIN) {
          this->set_flame_level_internal_(MIN_FLAME_PCT, true);
        } else if (this->last_ack_cmd == CMD_FLAME_UP) {
          this->set_flame_level_internal_(std::max(this->flame_level_pct, MIN_FLAME_PCT), true);
        } else if ((this->rx_flags & RX_FLAG_BURNER_CLOSED) != 0 && this->op_state != OP_IGNITING) {
          // Hardware confirms Pilot Lit + Main Burner Closed (0x4C) -> Standby Pilot (0%)
          this->set_flame_level_internal_(0.0f, false);
        } else if ((this->rx_flags & RX_MASK_MAX_STOP) == RX_MASK_MAX_STOP) {
          // Hardware confirms Lit + Max Flame end-stop (0x4A) -> always self-correct to 100% ON
          this->set_flame_level_internal_(100.0f, true);
        }
      }

      ESP_LOGI(TAG, "RX B6R-ACK cmd=0x%02X tc=%u flags=0x%02X op=0x%02X (%s %.0f%%) rssi=%.1f foff=%.0fHz",
               x[2], x[3], x[5], x[6], this->state_string(), this->flame_level_pct, rssi, freq_offset);
      ESP_LOGI(TAG,
               "RX B6R-ACK raw: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
               x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8], x[9], x[10], x[11], x[12], x[13]);
    }
  }

  bool queue_command(uint8_t cmd, uint8_t max_attempts = 25, bool stop_on_ack = true, uint8_t mode_override = 0) {
    if (this->tx_active) {
      ESP_LOGW(TAG, "TX busy (cmd=0x%02X), ignoring cmd=0x%02X", this->tx_cmd, cmd);
      return false;
    }
    uint32_t now = millis();
    uint32_t watchdog_ms = stop_on_ack ? TX_WATCHDOG_ACK_MS : TX_WATCHDOG_STREAM_MS;

    this->tx_active = true;
    this->tx_cmd = cmd;
    this->tx_mode_override = mode_override;
    this->tx_attempts_sent = 0;
    this->tx_max_attempts = max_attempts;
    this->tx_stop_on_ack = stop_on_ack;
    this->tx_ack_seq_start = this->ack_seq;
    this->tx_last_start_ms = 0;
    this->tx_last_frame_ms = 0;
    this->tx_start_ms = now;
    this->tx_deadline_ms = now + watchdog_ms;
    this->tx_last_acked = false;
    ESP_LOGI(TAG, "TX QUEUED cmd=0x%02X (max=%u, stop_on_ack=%s, cnt=0x%02X)",
             cmd, max_attempts, stop_on_ack ? "yes" : "no", this->last_cnt);
    return true;
  }

  // --- High-level Fireplace Actions ---

  void cmd_poll() {
    this->queue_command(CMD_POLL, 25, true);
  }

  void cmd_max_flame() {
    this->pending_target_pct = -1.0f;
    this->homing_target_pct = -1.0f;
    this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
    this->seq_waiting_tx = true;
    this->set_flame_level_internal_(100.0f, true);
    this->queue_command(CMD_FLAME_MAX, 25, true, MODE_MANUAL);
  }

  void cmd_min_flame() {
    this->pending_target_pct = -1.0f;
    this->homing_target_pct = -1.0f;
    this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
    this->seq_waiting_tx = true;
    this->set_flame_level_internal_(MIN_FLAME_PCT, true);
    this->queue_command(CMD_FLAME_MIN, 25, true, MODE_MANUAL);
  }

  void cmd_flame_up_step() {
    this->pending_target_pct = -1.0f;
    this->homing_target_pct = -1.0f;
    this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
    this->seq_waiting_tx = true;
    float next_pct = this->estimated_burner_on ? std::min(100.0f, this->flame_level_pct + 10.0f) : MIN_FLAME_PCT;
    this->set_flame_level_internal_(next_pct, true);
    this->queue_command(CMD_FLAME_UP, 9, false, MODE_MANUAL);
  }

  void cmd_flame_down_step() {
    this->pending_target_pct = -1.0f;
    this->homing_target_pct = -1.0f;
    this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
    this->seq_waiting_tx = true;
    float next_pct = std::max(MIN_FLAME_PCT, this->flame_level_pct - 10.0f);
    this->set_flame_level_internal_(next_pct, true);
    this->queue_command(CMD_FLAME_DOWN, 9, false, MODE_MANUAL);
  }

  // Set target flame height (10% = Min Flame floor, 15-90% = intermediate, 95-100% = Max Flame).
  // Never walks down to Standby Pilot from a level change — use cmd_standby_pilot() / Off instead.
  // - If cold OFF: stashes target_pct, cold-ignites (0x08 -> Max Flame), then walks down once lit.
  // - For moves > HOMING_THRESHOLD_PCT (20%) or starting from Standby Pilot: homes to Max Flame (0x17)
  //   first so the stepper hits its deterministic mechanical end-stop, then walks cleanly down to target.
  // - For small nudges (<= 20%) while burning: steps directly with 0x04 / 0x3B (clamped above Min Flame).
  void cmd_set_flame_level(float target_pct) {
    target_pct = std::max(MIN_FLAME_PCT, std::min(100.0f, target_pct));
    ESP_LOGI(TAG, "Setting flame level: %.0f%% -> %.0f%% (burner_on=%s)",
             this->flame_level_pct, target_pct, this->estimated_burner_on ? "yes" : "no");

    // Safety gate: never cold-ignite blind before we have heard the receiver at least once
    if (!this->receiver_seen) {
      ESP_LOGW(TAG, "Receiver state unknown; polling status before changing flame level");
      this->cmd_poll();
      return;
    }

    // If fireplace is cold OFF, stash requested target and cold-ignite first (ignites to Max Flame)
    if (!this->is_lit() && !this->is_igniting()) {
      this->pending_target_pct = (target_pct < 95.0f) ? target_pct : -1.0f;
      if (this->pending_target_pct > 0.0f) {
        ESP_LOGI(TAG, "Stashing target %.0f%% to apply after cold ignition completes", this->pending_target_pct);
      }
      this->cmd_turn_on();
      return;
    }

    this->pending_target_pct = -1.0f;
    this->homing_target_pct = -1.0f;

    // 100% (Max Flame): direct 0x17 shortcut
    if (target_pct >= 95.0f) {
      this->cmd_max_flame();
      return;
    }

    // 10% (Min Flame): direct 0x16 shortcut if already burning; home via Max first if in Standby Pilot
    if (target_pct <= MIN_FLAME_PCT + 2.5f && this->estimated_burner_on) {
      this->cmd_min_flame();
      return;
    }

    // If hardware already confirms we are sitting at the Max Flame end-stop (0x4A), walk straight down!
    bool at_max_stop = this->estimated_burner_on && ((this->rx_flags & RX_MASK_MAX_STOP) == RX_MASK_MAX_STOP);
    if (at_max_stop) {
      this->walk_down_from_max_(target_pct);
      return;
    }

    // Big change (> 20%) or starting from Standby Pilot: home to Max Flame (0x17) first, then walk down
    float delta = target_pct - this->flame_level_pct;
    bool need_homing = (!this->estimated_burner_on) || (std::fabs(delta) > HOMING_THRESHOLD_PCT);
    if (need_homing) {
      if (!this->estimated_burner_on) {
        this->homing_settle_ms = 6000;  // Standby Pilot -> Max Flame (~2s pilot->min + ~3.9s min->max)
      } else {
        float travel_frac = std::max(0.0f, (100.0f - this->flame_level_pct) / (100.0f - MIN_FLAME_PCT));
        uint32_t est_ms = 800 + static_cast<uint32_t>(std::round(travel_frac * 3900.0f));
        this->homing_settle_ms = std::max<uint32_t>(1400, std::min<uint32_t>(4700, est_ms));
      }
      ESP_LOGI(TAG, "Homing via Max Flame (0x17), wait %lu ms, then walk down to %.0f%%",
               (unsigned long) this->homing_settle_ms, target_pct);
      this->homing_target_pct = target_pct;
      this->seq_mode = SeqMode::MAX_THEN_WALK_DOWN;
      this->seq_waiting_tx = true;
      this->set_flame_level_internal_(target_pct, true);
      this->queue_command(CMD_FLAME_MAX, 25, true, MODE_MANUAL);
      return;
    }

    // Small direct nudge (<= 20%) while already burning
    if (std::fabs(delta) < 3.0f) {
      this->set_flame_level_internal_(target_pct, true);
      return;
    }

    uint8_t cmd = (delta > 0.0f) ? CMD_FLAME_UP : CMD_FLAME_DOWN;
    int frames = 2 + static_cast<int>(std::round(std::fabs(delta) / PCT_PER_FRAME));
    if (cmd == CMD_FLAME_DOWN) {
      // Never allow a direct downward nudge to overshoot past Min Flame into Standby Pilot
      int max_safe_down = static_cast<int>(std::round(std::max(0.0f, this->flame_level_pct - MIN_FLAME_PCT) / PCT_PER_FRAME));
      frames = std::min(frames, std::max(4, max_safe_down));
    }
    frames = std::max(4, std::min(20, frames));

    this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
    this->seq_waiting_tx = true;
    this->set_flame_level_internal_(target_pct, true);
    this->queue_command(cmd, static_cast<uint8_t>(frames), false, MODE_MANUAL);
  }

  // Walk smoothly down to Standby Pilot by streaming 0x3B (Flame Down) directly — no 0x16 flare-up.
  void cmd_standby_pilot() {
    this->pending_target_pct = -1.0f;
    this->homing_target_pct = -1.0f;
    if (!this->is_lit() && this->receiver_seen) {
      ESP_LOGW(TAG, "Fireplace is OFF (pilot not lit); ignoring Standby Pilot request");
      this->set_flame_level_internal_(0.0f, false);
      return;
    }
    uint8_t frames = (this->flame_level_pct <= MIN_FLAME_PCT + 5.0f && this->state_restored)
                         ? PILOT_WALK_FROM_MIN
                         : PILOT_WALK_FULL;
    ESP_LOGI(TAG, "Walking directly to Standby Pilot (%ux 0x3B Flame Down from %.0f%%)",
             frames, this->flame_level_pct);
    this->set_flame_level_internal_(0.0f, false);
    this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
    this->seq_waiting_tx = true;
    this->queue_command(CMD_FLAME_DOWN, frames, false, MODE_MANUAL);
  }

  // Safe idempotent Turn ON:
  // - Requires receiver_seen == true so we never fire toggle opcode 0x08 blind before knowing state.
  // - If cold OFF: sends 0x08 (mode=0x10) to ignite pilot and polls status while igniting.
  // - If already lit (e.g. Standby Pilot or Min): sends 0x17 (Max Flame) to bring burner up.
  void cmd_turn_on() {
    if (!this->receiver_seen) {
      ESP_LOGW(TAG, "Refusing cold ignition while receiver state is unknown; polling status first");
      this->pending_target_pct = -1.0f;
      this->cmd_poll();
      return;
    }
    if (this->is_igniting()) {
      ESP_LOGI(TAG, "Already igniting");
      return;
    }
    if (this->is_shutting_down()) {
      ESP_LOGW(TAG, "Fireplace is currently shutting down (cooldown); wait ~30s before igniting");
      this->pending_target_pct = -1.0f;
      return;
    }
    if (!this->is_lit()) {
      ESP_LOGI(TAG, "Cold Ignition: sending 0x08 (mode=0x10)");
      this->set_flame_level_internal_(100.0f, true);
      this->seq_mode = SeqMode::IGNITE_FOLLOW_POLL;
      this->seq_waiting_tx = true;
      this->seq_polls_left = 10;  // up to ~50s of 5s follow-up polls
      this->queue_command(CMD_POWER_TOG, 25, true, MODE_OFF);
    } else {
      ESP_LOGI(TAG, "Pilot already lit -> raising to Max Flame (0x17)");
      this->cmd_max_flame();
    }
  }

  // Safe idempotent Full OFF (extinguishes pilot too):
  // Requires receiver_seen == true so 0x08 can never accidentally toggle a cold fireplace ON.
  void cmd_full_off() {
    this->pending_target_pct = -1.0f;
    this->homing_target_pct = -1.0f;
    this->seq_mode = SeqMode::NONE;
    this->seq_waiting_tx = false;
    if (!this->receiver_seen) {
      ESP_LOGW(TAG, "Refusing 0x08 Full Off while receiver state is unknown; polling status first");
      this->cmd_poll();
      return;
    }
    if (!this->is_lit() && !this->is_igniting()) {
      ESP_LOGI(TAG, "Already OFF (pilot out); skipping 0x08 toggle");
      this->set_flame_level_internal_(0.0f, false);
      return;
    }
    ESP_LOGI(TAG, "Full Power Off: sending 0x08");
    this->set_flame_level_internal_(0.0f, false);
    this->seq_mode = SeqMode::IGNITE_FOLLOW_POLL;
    this->seq_waiting_tx = true;
    this->seq_polls_left = 10;
    this->queue_command(CMD_POWER_TOG, 25, true, MODE_MANUAL);
  }

  // Must be called every 5 ms from ESPHome interval
  void tick(esphome::cc1101::CC1101Component *radio) {
    radio->loop();

    uint32_t now = millis();

    if (this->tx_active) {
      // Absolute wall-clock safety watchdog so tx_active can never strand the radio mid-burst
      if (static_cast<int32_t>(now - this->tx_deadline_ms) >= 0) {
        ESP_LOGW(TAG, "TX WATCHDOG tripped for cmd=0x%02X after %lu ms (%u frames); aborting TX",
                 this->tx_cmd, (unsigned long) (now - this->tx_start_ms), this->tx_attempts_sent);
        this->tx_active = false;
        this->configure_rx_registers(radio);
        this->on_tx_finished_(now);
        return;
      }

      if (this->ack_seq != this->tx_ack_seq_start && this->last_ack_cmd == this->tx_cmd) {
        if (!this->tx_last_acked) {
          this->tx_last_acked = true;
          ESP_LOGI(TAG, "TX ACKED! cmd=0x%02X after %u frame(s) (%lu ms) -> state=%s tc=%u",
                   this->tx_cmd, this->tx_attempts_sent,
                   (unsigned long) (now - this->tx_last_frame_ms),
                   this->state_string(), this->tc_heat);
        }
        if (this->tx_stop_on_ack) {
          this->tx_active = false;
          this->on_tx_finished_(now);
          return;
        }
      }

      if (this->tx_attempts_sent >= this->tx_max_attempts) {
        if (now - this->tx_last_frame_ms >= 80) {
          if (!this->tx_last_acked) {
            ESP_LOGW(TAG, "TX DONE (no ACK captured) cmd=0x%02X after %u frames",
                     this->tx_cmd, this->tx_attempts_sent);
          } else {
            ESP_LOGI(TAG, "TX STREAM DONE cmd=0x%02X (%u frames)",
                     this->tx_cmd, this->tx_attempts_sent);
          }
          this->tx_active = false;
          this->on_tx_finished_(now);
        }
        return;
      }

      if (this->tx_attempts_sent == 0 && this->last_handset_ms != 0 && (now - this->last_handset_ms) < 250) {
        return;
      }

      if (this->tx_attempts_sent > 0 && (now - this->tx_last_start_ms) < 61) {
        return;
      }

      this->tx_last_start_ms = now;
      this->last_cnt = static_cast<uint8_t>((this->last_cnt + 1) & 0xFF);
      this->handset_dirty = true;

      uint8_t payload[14];
      payload[0]  = static_cast<uint8_t>((this->address >> 8) & 0xFF);
      payload[1]  = static_cast<uint8_t>(this->address & 0xFF);
      payload[2]  = this->tx_cmd;
      payload[3]  = 0x00;
      payload[4]  = this->last_cnt;
      payload[5]  = 0x1D;
      payload[6]  = static_cast<uint8_t>(this->temp_raw & 0xFF);
      payload[7]  = static_cast<uint8_t>((this->temp_raw >> 8) & 0xFF);
      payload[8]  = static_cast<uint8_t>(this->setpoint_raw & 0xFF);
      payload[9]  = static_cast<uint8_t>((this->setpoint_raw >> 8) & 0xFF);
      payload[10] = (this->tx_mode_override != 0) ? this->tx_mode_override : this->handset_mode;
      payload[11] = 0x00;
      payload[12] = 0x90;
      payload[13] = 0xFC;

      esphome::cc1101::CC1101Error err = this->send_raw_frame_(radio, payload);
      this->tx_attempts_sent++;
      this->tx_last_frame_ms = millis();

      if (err != esphome::cc1101::CC1101Error::NONE) {
        ESP_LOGW(TAG, "TX frame #%u err=%d", this->tx_attempts_sent, static_cast<int>(err));
      } else {
        ESP_LOGD(TAG, "TX #%u/%u cmd=0x%02X cnt=0x%02X mode=0x%02X",
                 this->tx_attempts_sent, this->tx_max_attempts, this->tx_cmd, this->last_cnt, payload[10]);
      }
      return;
    }

    // Advance multi-step sequences only when TX is idle and any wait deadline has elapsed
    if (this->seq_mode == SeqMode::NONE || this->seq_waiting_tx) return;
    if (static_cast<int32_t>(now - this->seq_deadline_ms) < 0) return;

    if (this->seq_mode == SeqMode::MAX_THEN_WALK_DOWN) {
      float target = this->homing_target_pct;
      this->homing_target_pct = -1.0f;
      if (target >= MIN_FLAME_PCT && target < 95.0f) {
        this->walk_down_from_max_(target);
      } else {
        this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
        this->seq_deadline_ms = now + 1500;
      }
    } else if (this->seq_mode == SeqMode::LEVEL_FOLLOW_POLL) {
      this->seq_mode = SeqMode::NONE;
      this->queue_command(CMD_POLL, 20, true);
    } else if (this->seq_mode == SeqMode::IGNITE_FOLLOW_POLL) {
      // If a cold-ignition slider target was stashed and the fireplace is now lit & idle, apply it!
      if (this->pending_target_pct > 0.0f && this->is_lit() && !this->is_igniting()) {
        float target = this->pending_target_pct;
        this->pending_target_pct = -1.0f;
        this->seq_mode = SeqMode::NONE;
        ESP_LOGI(TAG, "Cold ignition complete -> walking down from Max Flame to %.0f%%", target);
        this->walk_down_from_max_(target);
        return;
      }

      if (this->seq_polls_left == 0) {
        this->seq_mode = SeqMode::NONE;
        this->pending_target_pct = -1.0f;
      } else {
        this->seq_polls_left--;
        this->seq_waiting_tx = true;
        this->queue_command(CMD_POLL, 15, true);
      }
    }
  }

 private:
  // Step cleanly down from the deterministic 100% Max Flame mechanical end-stop.
  // Bounded strictly to <= MAX_TO_MIN_FRAMES - 4 (60 frames), or 0x16 for 10% Min Flame,
  // so it can never overshoot past Min Flame into Standby Pilot.
  void walk_down_from_max_(float target_pct) {
    target_pct = std::max(MIN_FLAME_PCT, std::min(100.0f, target_pct));
    if (target_pct <= MIN_FLAME_PCT + 2.5f) {
      ESP_LOGI(TAG, "Max-stop reached -> dropping cleanly to Min Flame (0x16)");
      this->cmd_min_flame();
      return;
    }
    int frames = 2 + static_cast<int>(std::round((100.0f - target_pct) / PCT_PER_FRAME));
    frames = std::max(4, std::min<int>(MAX_TO_MIN_FRAMES - 4, frames));
    ESP_LOGI(TAG, "Max-stop reached -> walking down %d frames of 0x3B to %.0f%%", frames, target_pct);
    this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
    this->seq_waiting_tx = true;
    this->set_flame_level_internal_(target_pct, true);
    this->queue_command(CMD_FLAME_DOWN, static_cast<uint8_t>(frames), false, MODE_MANUAL);
  }

  void on_tx_finished_(uint32_t now) {
    this->seq_waiting_tx = false;
    if (this->seq_mode == SeqMode::MAX_THEN_WALK_DOWN) {
      this->seq_deadline_ms = now + this->homing_settle_ms;
    } else if (this->seq_mode == SeqMode::LEVEL_FOLLOW_POLL) {
      this->seq_deadline_ms = now + 1500;
    } else if (this->seq_mode == SeqMode::IGNITE_FOLLOW_POLL) {
      this->seq_deadline_ms = now + 5000;
    }
  }

  esphome::cc1101::CC1101Error send_raw_frame_(esphome::cc1101::CC1101Component *radio, const uint8_t payload[14]) {
    uint8_t buf[TX_FRAME_LEN];
    build_tx_frame(payload, buf);

    radio->set_idle();
    radio->set_num_preamble(7);  // 24 bytes of 0xAA HW preamble
    radio->set_sync_mode(esphome::cc1101::SyncMode::SYNC_MODE_16_16);
    radio->set_carrier_sense_above_threshold(true);
    radio->set_sync1(0xAA);
    radio->set_sync0(0xAA);
    radio->set_crc_enable(false);
    radio->set_packet_length(TX_FRAME_LEN);

    esphome::cc1101::CC1101Error err = radio->transmit_packet(buf, TX_FRAME_LEN);

    // Intentionally restored after every TX frame (not only at end of burst):
    // B6R-RAP ACKs arrive 21-23 ms after whichever Wake-On-Radio frame woke it, so RX must be
    // active during each ~38 ms inter-frame gap to catch the ACK and stop retrying immediately.
    this->configure_rx_registers(radio);
    return err;
  }
};

inline ValorController &controller() {
  static ValorController instance;
  return instance;
}

#endif  // VALOR_RF_HOST_TEST

}  // namespace valor_rf
