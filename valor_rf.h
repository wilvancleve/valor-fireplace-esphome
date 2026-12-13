#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/components/cc1101/cc1101.h"

namespace valor_rf {

static const char *const TAG = "valor_rf";

// Valor 10 / Mertik B6R-RAP command opcodes (byte[2] of 14-byte payload)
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

// Receiver status flags (byte[5] of 14-byte ACK)
static constexpr uint8_t RX_FLAG_LIT     = 0x40;  // Pilot / burner lit
static constexpr uint8_t RX_FLAG_PILOT   = 0x08;  // Low / pilot range
static constexpr uint8_t RX_FLAG_CLOSING = 0x04;  // Valve closing / closed
static constexpr uint8_t RX_FLAG_LOW     = 0x02;  // At low / pilot stop

// Receiver operation state (byte[6] of 14-byte ACK)
static constexpr uint8_t OP_IDLE         = 0x00;
static constexpr uint8_t OP_IGNITING     = 0x01;
static constexpr uint8_t OP_SHUTDOWN     = 0x08;

// Calibration constants (derived from Valor G3.5 / Mertik GV60 captures at 61 ms/frame):
//   0% = Standby Pilot (or Off)
//  20% = Min Flame (0x16)
// 100% = Max Flame (0x17)
// Min <-> Max full travel ~64 frames (~3.9s) -> 1.25% per frame
// Min -> Standby Pilot ~32-38 frames (~2.0-2.3s)
static constexpr float PCT_PER_FRAME      = 1.25f;
static constexpr float MIN_FLAME_PCT      = 20.0f;
static constexpr uint8_t PILOT_WALK_FRAMES = 38;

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

enum class SeqMode : uint8_t {
  NONE = 0,
  PILOT_STEP1_MIN,     // Sent 0x16 Min Flame, waiting for motor travel
  PILOT_STEP2_WALK,    // Streaming 38x 0x3B Flame Down to Standby Pilot
  PILOT_STEP3_POLL,    // Final 0x09 status poll after pilot walk
  IGNITE_FOLLOW_POLL,  // Periodic poll after cold ignition/shutdown to track state
  LEVEL_FOLLOW_POLL,   // Single poll 1s after a flame level move
};

class ValorController {
 public:
  uint16_t address{0x0000};  // Set from substitutions/secrets in YAML (see valor-sniffer.yaml to discover yours)

  // Tracked state from native handset (continuous RX)
  bool handset_synced{false};
  uint8_t last_cnt{0};
  uint16_t temp_raw{2000};     // 20.00 C default until heard
  uint16_t setpoint_raw{2000}; // 20.00 C default until heard
  uint8_t handset_mode{MODE_MANUAL};
  uint32_t last_handset_ms{0};

  // Overheard native handset hold-streak tracking
  uint8_t overheard_up_streak{0};
  uint8_t overheard_down_streak{0};
  uint32_t last_overheard_up_ms{0};
  uint32_t last_overheard_down_ms{0};

  // Tracked state from B6R-RAP receiver ACKs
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
  bool tx_last_acked{false};

  // High-level multi-step sequence state
  SeqMode seq_mode{SeqMode::NONE};
  uint32_t seq_timer_ms{0};
  uint8_t seq_polls_left{0};

  // Open-loop estimated flame height (0% = Off/Pilot, 20% = Min, 100% = Max)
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
    if (flame_level_pct <= 30.0f) return "Min Flame";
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

  // Configure CC1101 for high-sensitivity RX (no relative CS gating; PKTLEN capped at 16)
  void configure_rx_registers(esphome::cc1101::CC1101Component *radio) {
    radio->set_idle();
    radio->set_num_preamble(2);
    radio->set_sync_mode(esphome::cc1101::SyncMode::SYNC_MODE_16_16);
    radio->set_carrier_sense_above_threshold(false);
    radio->set_sync1(0x01);
    radio->set_sync0(0xA8);
    radio->set_crc_enable(true);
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
      // --- Overheard Native Valor 10 Handset -> Receiver frame ---
      this->handset_synced = true;
      this->last_cnt = x[4];
      this->temp_raw = static_cast<uint16_t>(x[6]) | (static_cast<uint16_t>(x[7]) << 8);
      this->setpoint_raw = static_cast<uint16_t>(x[8]) | (static_cast<uint16_t>(x[9]) << 8);
      this->handset_mode = x[10];
      this->last_handset_ms = now;
      this->handset_dirty = true;

      uint8_t cmd = x[2];
      if (cmd == CMD_FLAME_MAX) {
        this->overheard_up_streak = 0;
        this->overheard_down_streak = 0;
        this->set_flame_level_internal_(100.0f, true);
      } else if (cmd == CMD_FLAME_MIN) {
        this->overheard_up_streak = 0;
        this->overheard_down_streak = 0;
        this->set_flame_level_internal_(MIN_FLAME_PCT, true);
      } else if (cmd == CMD_POWER_TOG) {
        this->overheard_up_streak = 0;
        this->overheard_down_streak = 0;
        if (x[10] == MODE_OFF) {
          // Cold ignition from native handset
          this->set_flame_level_internal_(100.0f, true);
        } else {
          // Full Off from native handset
          this->set_flame_level_internal_(0.0f, false);
        }
      } else if (cmd == CMD_FLAME_DOWN) {
        this->overheard_up_streak = 0;
        if (now - this->last_overheard_down_ms < 250) {
          if (this->overheard_down_streak < 255) this->overheard_down_streak++;
        } else {
          this->overheard_down_streak = 1;
        }
        this->last_overheard_down_ms = now;

        // Ignore first 2 WoR retry frames, then track continuous step-down
        if (this->overheard_down_streak >= 3) {
          float next_pct = std::max(0.0f, this->flame_level_pct - PCT_PER_FRAME);
          // Sustained hold (>=22 frames = ~1.35s) or reaching 0% -> Standby Pilot
          bool reached_pilot = (this->overheard_down_streak >= 22) || (next_pct <= 2.5f);
          if (reached_pilot) {
            if (this->estimated_burner_on) {
              ESP_LOGI(TAG, "Overheard Valor 10 hold-down (%u frames) -> Standby Pilot",
                       this->overheard_down_streak);
            }
            this->set_flame_level_internal_(0.0f, false);
          } else {
            this->set_flame_level_internal_(next_pct, true);
          }
        }
      } else if (cmd == CMD_FLAME_UP) {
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
          // Stepping up from Standby Pilot turns main burner on after ~10 frames
          bool burner_on = this->estimated_burner_on || (this->overheard_up_streak >= 10) || (next_pct >= 12.0f);
          if (burner_on && next_pct < MIN_FLAME_PCT) {
            next_pct = MIN_FLAME_PCT;
          }
          this->set_flame_level_internal_(next_pct, burner_on);
        }
      }

      ESP_LOGI(TAG, "RX HANDSET cmd=0x%02X cnt=0x%02X temp=%.2fC setp=%.2fC mode=0x%02X est=%.0f%% rssi=%.1f",
               x[2], x[4], this->ambient_temp_c(), this->setpoint_c(), x[10], this->flame_level_pct, rssi);
    } else {
      // --- B6R-RAP Receiver -> Handset ACK frame ---
      bool first_seen = !this->receiver_seen;
      this->receiver_seen = true;
      this->last_ack_cmd = x[2];
      this->tc_heat = x[3];
      this->rx_flags = x[5];
      this->op_state = x[6];
      this->last_ack_rssi = rssi;
      this->last_ack_ms = now;
      this->ack_seq++;
      this->receiver_dirty = true;

      // Ground-truth cross-checks from receiver hardware flags & echoed command opcode
      if ((this->rx_flags & RX_FLAG_LIT) == 0 && this->op_state != OP_IGNITING) {
        // Hardware confirms pilot & burner are completely OFF
        this->set_flame_level_internal_(0.0f, false);
      } else if ((this->rx_flags & RX_FLAG_LIT) != 0) {
        if (this->last_ack_cmd == CMD_FLAME_MAX) {
          this->set_flame_level_internal_(100.0f, true);
        } else if (this->last_ack_cmd == CMD_FLAME_MIN && this->seq_mode != SeqMode::PILOT_STEP1_MIN) {
          this->set_flame_level_internal_(MIN_FLAME_PCT, true);
        } else if (this->last_ack_cmd == CMD_FLAME_UP) {
          this->set_flame_level_internal_(std::max(this->flame_level_pct, MIN_FLAME_PCT), true);
        } else if (this->rx_flags == 0x4A) {
          // Hardware confirms Lit + Max Flame stop -> always self-correct to 100% ON
          this->set_flame_level_internal_(100.0f, true);
        } else if (first_seen && !this->state_restored) {
          // Initial boot with fireplace already lit at non-max height
          this->set_flame_level_internal_(60.0f, true);
        }
      }

      ESP_LOGI(TAG, "RX B6R-ACK cmd=0x%02X tc=%u flags=0x%02X op=0x%02X (%s %.0f%%) rssi=%.1f foff=%.0fHz",
               x[2], x[3], x[5], x[6], this->state_string(), this->flame_level_pct, rssi, freq_offset);
    }
  }

  bool queue_command(uint8_t cmd, uint8_t max_attempts = 25, bool stop_on_ack = true, uint8_t mode_override = 0) {
    if (this->tx_active) {
      ESP_LOGW(TAG, "TX busy (cmd=0x%02X), ignoring cmd=0x%02X", this->tx_cmd, cmd);
      return false;
    }
    this->tx_active = true;
    this->tx_cmd = cmd;
    this->tx_mode_override = mode_override;
    this->tx_attempts_sent = 0;
    this->tx_max_attempts = max_attempts;
    this->tx_stop_on_ack = stop_on_ack;
    this->tx_ack_seq_start = this->ack_seq;
    this->tx_last_start_ms = 0;
    this->tx_last_frame_ms = 0;
    this->tx_start_ms = millis();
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
    this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
    this->seq_timer_ms = 0;
    this->set_flame_level_internal_(100.0f, true);
    this->queue_command(CMD_FLAME_MAX, 25, true, MODE_MANUAL);
  }

  void cmd_min_flame() {
    this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
    this->seq_timer_ms = 0;
    this->set_flame_level_internal_(MIN_FLAME_PCT, true);
    this->queue_command(CMD_FLAME_MIN, 25, true, MODE_MANUAL);
  }

  void cmd_flame_up_step() {
    this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
    this->seq_timer_ms = 0;
    float next_pct = this->estimated_burner_on ? std::min(100.0f, this->flame_level_pct + 10.0f) : MIN_FLAME_PCT;
    this->set_flame_level_internal_(next_pct, true);
    this->queue_command(CMD_FLAME_UP, 10, false, MODE_MANUAL);
  }

  void cmd_flame_down_step() {
    this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
    this->seq_timer_ms = 0;
    float next_pct = std::max(0.0f, this->flame_level_pct - 10.0f);
    bool burner_on = next_pct > 2.5f;
    this->set_flame_level_internal_(burner_on ? next_pct : 0.0f, burner_on);
    this->queue_command(CMD_FLAME_DOWN, 10, false, MODE_MANUAL);
  }

  // Set target flame height (0% = Standby Pilot, 20% = Min, 21-94% = proportional step, 95-100% = Max)
  void cmd_set_flame_level(float target_pct) {
    target_pct = std::max(0.0f, std::min(100.0f, target_pct));
    ESP_LOGI(TAG, "Setting flame level: %.0f%% -> %.0f%%", this->flame_level_pct, target_pct);

    if (target_pct <= 2.5f) {
      this->cmd_standby_pilot();
      return;
    }

    // If fireplace is cold OFF, ignite it first
    if (this->receiver_seen && !this->is_lit() && !this->is_igniting()) {
      this->cmd_turn_on();
      return;
    }

    if (target_pct >= 95.0f) {
      this->cmd_max_flame();
      return;
    }

    if (target_pct <= MIN_FLAME_PCT && this->estimated_burner_on) {
      this->cmd_min_flame();
      return;
    }

    // Intermediate level (or walking up from Standby Pilot)
    uint8_t cmd = CMD_FLAME_UP;
    int frames = 0;
    if (!this->estimated_burner_on) {
      // Starting from Standby Pilot (0%): ~34 frames to open burner to Min, + 0.8 frames per % above 20%
      cmd = CMD_FLAME_UP;
      float above_min = std::max(0.0f, target_pct - MIN_FLAME_PCT);
      frames = 34 + static_cast<int>(std::round(above_min / PCT_PER_FRAME));
    } else {
      float delta = target_pct - this->flame_level_pct;
      if (std::fabs(delta) < 3.0f) {
        this->set_flame_level_internal_(target_pct, true);
        return;
      }
      cmd = (delta > 0.0f) ? CMD_FLAME_UP : CMD_FLAME_DOWN;
      // Add 2 frames for initial WoR wake-up
      frames = 2 + static_cast<int>(std::round(std::fabs(delta) / PCT_PER_FRAME));
    }

    frames = std::max(4, std::min(80, frames));
    this->seq_mode = SeqMode::LEVEL_FOLLOW_POLL;
    this->seq_timer_ms = 0;
    this->set_flame_level_internal_(target_pct, true);
    this->queue_command(cmd, static_cast<uint8_t>(frames), false, MODE_MANUAL);
  }

  // Non-blocking sequence: Min Flame (0x16) -> wait 4.5s -> 38x Flame Down (0x3B) -> Poll (0x09)
  void cmd_standby_pilot() {
    if (!this->is_lit() && this->receiver_seen) {
      ESP_LOGW(TAG, "Fireplace is OFF (pilot not lit); ignoring Standby Pilot request");
      this->set_flame_level_internal_(0.0f, false);
      return;
    }
    ESP_LOGI(TAG, "Starting Standby Pilot sequence (0x16 -> 4.5s -> %ux 0x3B)", PILOT_WALK_FRAMES);
    this->set_flame_level_internal_(0.0f, false);
    this->seq_mode = SeqMode::PILOT_STEP1_MIN;
    this->seq_timer_ms = 0;
    this->queue_command(CMD_FLAME_MIN, 25, true, MODE_MANUAL);
  }

  // Safe idempotent Turn ON:
  // - If cold OFF: sends 0x08 (with mode=0x10) to ignite pilot and polls status while igniting.
  // - If already lit (e.g. Standby Pilot or Min): sends 0x17 (Max Flame) to bring burner up.
  void cmd_turn_on() {
    if (this->is_igniting()) {
      ESP_LOGI(TAG, "Already igniting");
      return;
    }
    if (this->is_shutting_down()) {
      ESP_LOGW(TAG, "Fireplace is currently shutting down (cooldown); wait ~30s before igniting");
      return;
    }
    if (!this->is_lit()) {
      ESP_LOGI(TAG, "Cold Ignition: sending 0x08 (mode=0x10)");
      this->set_flame_level_internal_(100.0f, true);
      this->seq_mode = SeqMode::IGNITE_FOLLOW_POLL;
      this->seq_polls_left = 8;
      this->seq_timer_ms = millis();
      this->queue_command(CMD_POWER_TOG, 25, true, MODE_OFF);
    } else {
      ESP_LOGI(TAG, "Pilot already lit -> raising to Max Flame (0x17)");
      this->cmd_max_flame();
    }
  }

  // Safe idempotent Full OFF (extinguishes pilot too):
  void cmd_full_off() {
    this->seq_mode = SeqMode::NONE;
    if (this->receiver_seen && !this->is_lit() && !this->is_igniting()) {
      ESP_LOGI(TAG, "Already OFF (pilot out); skipping 0x08 toggle");
      this->set_flame_level_internal_(0.0f, false);
      return;
    }
    ESP_LOGI(TAG, "Full Power Off: sending 0x08");
    this->set_flame_level_internal_(0.0f, false);
    this->seq_mode = SeqMode::IGNITE_FOLLOW_POLL;
    this->seq_polls_left = 8;
    this->seq_timer_ms = millis();
    this->queue_command(CMD_POWER_TOG, 25, true, MODE_MANUAL);
  }

  // Must be called every 5 ms from ESPHome interval
  void tick(esphome::cc1101::CC1101Component *radio) {
    radio->loop();

    uint32_t now = millis();

    if (this->tx_active) {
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

    // Advance multi-step sequences when TX is idle
    if (this->seq_mode == SeqMode::PILOT_STEP1_MIN) {
      if (this->seq_timer_ms != 0 && (now - this->seq_timer_ms) >= 4500) {
        ESP_LOGI(TAG, "Standby Pilot step 2: streaming %ux 0x3B Flame Down", PILOT_WALK_FRAMES);
        this->seq_mode = SeqMode::PILOT_STEP2_WALK;
        this->seq_timer_ms = 0;
        this->queue_command(CMD_FLAME_DOWN, PILOT_WALK_FRAMES, false, MODE_MANUAL);
      }
    } else if (this->seq_mode == SeqMode::PILOT_STEP2_WALK) {
      if (this->seq_timer_ms != 0 && (now - this->seq_timer_ms) >= 1000) {
        ESP_LOGI(TAG, "Standby Pilot step 3: polling status");
        this->seq_mode = SeqMode::PILOT_STEP3_POLL;
        this->seq_timer_ms = 0;
        this->queue_command(CMD_POLL, 25, true, MODE_MANUAL);
      }
    } else if (this->seq_mode == SeqMode::LEVEL_FOLLOW_POLL) {
      if (this->seq_timer_ms != 0 && (now - this->seq_timer_ms) >= 1500) {
        this->seq_mode = SeqMode::NONE;
        this->seq_timer_ms = 0;
        this->queue_command(CMD_POLL, 20, true);
      }
    } else if (this->seq_mode == SeqMode::IGNITE_FOLLOW_POLL) {
      if (this->seq_polls_left == 0) {
        this->seq_mode = SeqMode::NONE;
      } else if ((now - this->seq_timer_ms) >= 5000) {
        this->seq_polls_left--;
        this->seq_timer_ms = now;
        this->queue_command(CMD_POLL, 15, true);
      }
    }
  }

 private:
  void on_tx_finished_(uint32_t now) {
    if (this->seq_mode == SeqMode::PILOT_STEP1_MIN ||
        this->seq_mode == SeqMode::PILOT_STEP2_WALK ||
        this->seq_mode == SeqMode::LEVEL_FOLLOW_POLL) {
      this->seq_timer_ms = now;
    } else if (this->seq_mode == SeqMode::PILOT_STEP3_POLL) {
      this->seq_mode = SeqMode::NONE;
    }
  }

  esphome::cc1101::CC1101Error send_raw_frame_(esphome::cc1101::CC1101Component *radio, const uint8_t payload[14]) {
    static constexpr size_t FIFO_PREAMBLE_LEN = 41;
    static constexpr size_t FRAME_LEN = FIFO_PREAMBLE_LEN + 22;  // 63 bytes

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

    uint8_t buf[FRAME_LEN];
    std::memset(buf, 0xAA, FIFO_PREAMBLE_LEN);
    buf[FIFO_PREAMBLE_LEN] = static_cast<uint8_t>(0x80 | (raw21[0] >> 1));
    for (size_t i = 1; i < 21; i++) {
      buf[FIFO_PREAMBLE_LEN + i] = static_cast<uint8_t>(((raw21[i - 1] & 0x01) << 7) | (raw21[i] >> 1));
    }
    buf[FIFO_PREAMBLE_LEN + 21] = static_cast<uint8_t>((raw21[20] & 0x01) << 7);

    radio->set_idle();
    radio->set_num_preamble(7);
    radio->set_sync_mode(esphome::cc1101::SyncMode::SYNC_MODE_16_16);
    radio->set_carrier_sense_above_threshold(true);
    radio->set_sync1(0xAA);
    radio->set_sync0(0xAA);
    radio->set_crc_enable(false);
    radio->set_packet_length(FRAME_LEN);

    esphome::cc1101::CC1101Error err = radio->transmit_packet(buf, FRAME_LEN);

    this->configure_rx_registers(radio);
    return err;
  }
};

inline ValorController &controller() {
  static ValorController instance;
  return instance;
}

}  // namespace valor_rf
