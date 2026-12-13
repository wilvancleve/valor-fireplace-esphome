// Host-side unit tests for valor_rf::crc16_cc1101 and valor_rf::build_tx_frame.
// Build & run:
//   g++ -std=c++17 -Wall -Wextra -Werror tests/test_valor_rf.cpp -o /tmp/test_valor_rf && /tmp/test_valor_rf

#define VALOR_RF_HOST_TEST
#include "../valor_rf.h"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace valor_rf;

static std::string to_bits(const uint8_t *data, size_t len) {
  std::string bits;
  bits.reserve(len * 8);
  for (size_t i = 0; i < len; i++) {
    for (int b = 7; b >= 0; b--) {
      bits.push_back(((data[i] >> b) & 1) ? '1' : '0');
    }
  }
  return bits;
}

static uint8_t bits_to_byte(const std::string &bits, size_t offset) {
  uint8_t v = 0;
  for (int i = 0; i < 8; i++) {
    v = static_cast<uint8_t>((v << 1) | (bits[offset + i] == '1' ? 1 : 0));
  }
  return v;
}

static void test_crc16_standard_and_linearity() {
  // Standard CRC-16/CMS (TI CC1101 hardware CRC: poly=0x8005, init=0xFFFF, MSB-first, xorout=0x0000)
  // Check vector: ASCII "123456789" -> 0xAEE7
  const uint8_t check_vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  uint16_t check_crc = crc16_cc1101(check_vec, sizeof(check_vec));
  assert(check_crc == 0xAEE7);

  // Verify exact XOR linearity on byte[5] (payload[4] = counter) matching Valor 10 captures:
  //   delta 0x01 -> CRC XOR 0xE017
  //   delta 0x02 -> CRC XOR 0x402B
  //   ((0xE017 << 1) & 0xFFFF) ^ 0x402B == 0x8005
  uint8_t frame_a[15] = {0x0E, 0x12, 0x34, 0x09, 0x00, 0x6E, 0x1D, 0x3A, 0x07, 0x34, 0x08, 0x01, 0x00, 0x90, 0xFC};
  uint8_t frame_b[15];
  uint8_t frame_c[15];
  std::memcpy(frame_b, frame_a, 15);
  std::memcpy(frame_c, frame_a, 15);
  frame_b[5] = 0x6F;  // XOR 0x01
  frame_c[5] = 0x6C;  // XOR 0x02

  uint16_t crc_a = crc16_cc1101(frame_a, 15);
  uint16_t crc_b = crc16_cc1101(frame_b, 15);
  uint16_t crc_c = crc16_cc1101(frame_c, 15);

  assert((crc_a ^ crc_b) == 0xE017);
  assert((crc_a ^ crc_c) == 0x402B);
  assert((((0xE017u << 1) & 0xFFFFu) ^ 0x402Bu) == 0x8005u);

  // Changing length byte (index 0) must change CRC
  uint8_t frame_len_mod[15];
  std::memcpy(frame_len_mod, frame_a, 15);
  frame_len_mod[0] = 0x0D;
  assert(crc16_cc1101(frame_len_mod, 15) != crc_a);

  std::printf("[PASS] test_crc16_standard_and_linearity\n");
}

static void verify_tx_frame_roundtrip(const uint8_t payload[14], const char *label) {
  uint8_t fifo[TX_FRAME_LEN];
  build_tx_frame(payload, fifo);

  // Simulate full on-air bitstream emitted by CC1101:
  //   24 x 0xAA (HW preamble, num_preamble=7)
  // +  2 x 0xAA (HW sync1=0xAA, sync0=0xAA)
  // + 63 bytes  (FIFO buffer from build_tx_frame)
  std::vector<uint8_t> on_air;
  on_air.insert(on_air.end(), 24, 0xAA);
  on_air.insert(on_air.end(), 2, 0xAA);
  on_air.insert(on_air.end(), fifo, fifo + TX_FRAME_LEN);
  assert(on_air.size() == 89);

  std::string bits = to_bits(on_air.data(), on_air.size());
  assert(bits.size() == 89 * 8);

  // First 537 bits (67 bytes of 0xAA + 1 leading '1' bit = 537 bits) must strictly alternate 1,0,1,0...
  // ending with '1' right before sync word 0x02 (00000010), matching the Valor 10's ...01010101 preamble.
  const size_t preamble_bits = (24 + 2 + FIFO_PREAMBLE_LEN) * 8 + 1;  // 537 bits
  assert(preamble_bits == 537);
  for (size_t i = 0; i < preamble_bits; i++) {
    char expected = (i % 2 == 0) ? '1' : '0';
    assert(bits[i] == expected);
  }

  // Extract 21 core bytes starting at bit 537
  uint8_t unpacked[21];
  for (size_t i = 0; i < 21; i++) {
    unpacked[i] = bits_to_byte(bits, preamble_bits + i * 8);
  }

  // Verify 4-byte sync word + length byte
  assert(unpacked[0] == 0x02);
  assert(unpacked[1] == 0x01);
  assert(unpacked[2] == 0x01);
  assert(unpacked[3] == 0xA8);
  assert(unpacked[4] == 0x0E);

  // Verify exact 14-byte payload round-trip
  assert(std::memcmp(&unpacked[5], payload, 14) == 0);

  // Verify CRC-16 over [len=0x0E, payload[0..13]]
  uint16_t expected_crc = crc16_cc1101(&unpacked[4], 15);
  uint16_t got_crc = static_cast<uint16_t>((static_cast<uint16_t>(unpacked[19]) << 8) | unpacked[20]);
  assert(got_crc == expected_crc);

  // Verify final 7 padding bits after CRC are zero
  for (size_t i = preamble_bits + 21 * 8; i < bits.size(); i++) {
    assert(bits[i] == '0');
  }

  std::printf("[PASS] build_tx_frame round-trip: %s (crc=0x%04X)\n", label, got_crc);
}

static void test_build_tx_frame_cases() {
  const uint8_t beacon[14] = {0x12, 0x34, 0x09, 0x00, 0x42, 0x1D, 0xD0, 0x07, 0x34, 0x08, 0x01, 0x00, 0x90, 0xFC};
  const uint8_t max_cmd[14] = {0xAB, 0xCD, 0x17, 0x00, 0xFF, 0x1D, 0x1B, 0x08, 0xD0, 0x07, 0x01, 0x00, 0x90, 0xFC};
  const uint8_t all_zero[14] = {0};
  const uint8_t all_ones[14] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  const uint8_t alt_bits[14] = {0x55, 0xAA, 0x55, 0xAA, 0x55, 0xAA, 0x55, 0xAA, 0x55, 0xAA, 0x55, 0xAA, 0x55, 0xAA};

  verify_tx_frame_roundtrip(beacon, "beacon");
  verify_tx_frame_roundtrip(max_cmd, "max_flame_cnt_wrap");
  verify_tx_frame_roundtrip(all_zero, "all_zero");
  verify_tx_frame_roundtrip(all_ones, "all_ones");
  verify_tx_frame_roundtrip(alt_bits, "alternating_bits");
}

int main() {
  test_crc16_standard_and_linearity();
  test_build_tx_frame_cases();
  std::printf("All valor_rf host tests passed!\n");
  return 0;
}
