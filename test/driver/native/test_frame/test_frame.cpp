/*
 * Unit tests for TMAG5170_CheckRxFrame.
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

  return UNITY_END();
}
