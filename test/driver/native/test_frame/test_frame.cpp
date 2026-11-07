/*
 * Unit tests for TMAG5170::check_rx_frame, TMAG5170::rx_data and TMAG5170::rx_set_count.
 */

/* Includes ------------------------------------------------------------*/
#include "TMAG5170.h"
#include "TMAG5170_Registers.h"

#include <unity.h>

using TMAG5170::Status;

/* Tests ---------------------------------------------------------------*/

static void test_check_rx_frame_valid_crc(void) {
  const uint8_t frame[4] = {0x0F, 0x00, 0x04, 0x07};
  TEST_ASSERT_EQUAL(Status::OK, TMAG5170::check_rx_frame(frame));
}

static void test_check_rx_frame_invalid_crc(void) {
  const uint8_t frame[4] = {0x0F, 0x00, 0x04, 0x06};
  TEST_ASSERT_EQUAL(Status::CRC_ERROR, TMAG5170::check_rx_frame(frame));
}

static void test_check_rx_frame_all_low_is_no_response(void) {
  const uint8_t frame[4] = {0x00, 0x00, 0x00, 0x00};
  TEST_ASSERT_EQUAL(Status::NO_RESPONSE, TMAG5170::check_rx_frame(frame));
}

static void test_check_rx_frame_all_high_is_no_response(void) {
  const uint8_t frame[4] = {0xFF, 0xFF, 0xFF, 0xFF};
  TEST_ASSERT_EQUAL(Status::NO_RESPONSE, TMAG5170::check_rx_frame(frame));
}

// NO_RESPONSE must never hide a valid frame: neither idle frame may carry a valid CRC
static void test_check_rx_frame_idle_frames_have_invalid_crc(void) {
  const uint8_t all_low[4]  = {0x00, 0x00, 0x00, 0x00};
  const uint8_t all_high[4] = {0xFF, 0xFF, 0xFF, 0xFF};
  TEST_ASSERT_NOT_EQUAL(0x0, TMAG5170::CRC4(all_low));
  TEST_ASSERT_NOT_EQUAL(0xF, TMAG5170::CRC4(all_high));
}

static void test_rx_data_is_middle_bytes(void) {
  const uint8_t frame[4] = {0xFF, 0x12, 0x34, 0xFF};
  TEST_ASSERT_EQUAL_HEX16(0x1234, TMAG5170::rx_data(frame));
}

// SET_COUNT is STAT[2:0], frame bits 6:4. Bit 7 (ERROR_STAT) and the CRC (bits 3:0) must not leak in.
static void test_rx_set_count_every_value(void) {
  for (uint8_t count = 0; count <= 0x7; ++count) {
    const uint8_t frame[4]       = {0x00, 0x00, 0x00, (uint8_t)(count << 4)};
    const uint8_t noisy_frame[4] = {0xFF, 0xFF, 0xFF, (uint8_t)(0x80 | (count << 4) | 0x0F)};
    TEST_ASSERT_EQUAL_UINT8(count, TMAG5170::rx_set_count(frame));
    TEST_ASSERT_EQUAL_UINT8(count, TMAG5170::rx_set_count(noisy_frame));
  }
}


/* Runner --------------------------------------------------------------*/

void setUp(void) {}
void tearDown(void) {}

int main(void) {
  UNITY_BEGIN();

  RUN_TEST(test_check_rx_frame_valid_crc);
  RUN_TEST(test_check_rx_frame_invalid_crc);
  RUN_TEST(test_check_rx_frame_all_low_is_no_response);
  RUN_TEST(test_check_rx_frame_all_high_is_no_response);
  RUN_TEST(test_check_rx_frame_idle_frames_have_invalid_crc);
  RUN_TEST(test_rx_data_is_middle_bytes);
  RUN_TEST(test_rx_set_count_every_value);

  return UNITY_END();
}
