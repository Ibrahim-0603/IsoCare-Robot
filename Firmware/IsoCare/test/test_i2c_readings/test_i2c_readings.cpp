// Unit tests for lib/controller/i2c_readings (sensor unit conversions). Run with: pio test -e native
#include <unity.h>

#include "i2c_readings.h"

using namespace ctl;

void setUp() {}
void tearDown() {}

void test_gyro_raw_converts_at_65_5_lsb_per_dps() {
  TEST_ASSERT_EQUAL_INT16(0, mpu_raw_to_cdps(0));
  TEST_ASSERT_EQUAL_INT16(1000, mpu_raw_to_cdps(655));      // 10.00 deg/s
  TEST_ASSERT_EQUAL_INT16(-1000, mpu_raw_to_cdps(-655));
  TEST_ASSERT_EQUAL_INT16(10000, mpu_raw_to_cdps(6550));    // 100 deg/s
}

void test_gyro_conversion_rounds_to_nearest() {
  TEST_ASSERT_EQUAL_INT16(2, mpu_raw_to_cdps(1));           // 1.53 -> 2
  TEST_ASSERT_EQUAL_INT16(-2, mpu_raw_to_cdps(-1));
  TEST_ASSERT_EQUAL_INT16(5, mpu_raw_to_cdps(3));           // 4.58 -> 5
}

void test_gyro_conversion_is_limited_to_the_int16_the_protocol_carries() {
  TEST_ASSERT_EQUAL_INT16(32767, mpu_raw_to_cdps(32767));   // 500 deg/s does not fit in 0.01 deg/s as int16
  TEST_ASSERT_EQUAL_INT16(-32767, mpu_raw_to_cdps(-32768));
}

void test_battery_register_is_in_4_mv_steps() {
  bool valid = false;
  TEST_ASSERT_EQUAL_UINT16(12000, ina219_bus_to_mv(3000u << 3, valid));   // 3000 x 4 mV
  TEST_ASSERT_TRUE(valid);
  TEST_ASSERT_EQUAL_UINT16(12000, ina219_bus_to_mv((3000u << 3) | 0x2, valid));  // CNVR bit set (normal)
  TEST_ASSERT_TRUE(valid);
  TEST_ASSERT_EQUAL_UINT16(12600, ina219_bus_to_mv(3150u << 3, valid));   // a full 3S pack
}

void test_battery_overflow_flag_means_no_valid_reading() {
  bool valid = true;
  TEST_ASSERT_EQUAL_UINT16(0, ina219_bus_to_mv((3000u << 3) | 0x1, valid));
  TEST_ASSERT_FALSE(valid);
}

void test_battery_register_edge_values() {
  bool valid = false;
  TEST_ASSERT_EQUAL_UINT16(0, ina219_bus_to_mv(0, valid));
  TEST_ASSERT_TRUE(valid);
  TEST_ASSERT_EQUAL_UINT16(32764, ina219_bus_to_mv(0xFFF8, valid));   // top of the register (8191 x 4 mV), no flags
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_gyro_raw_converts_at_65_5_lsb_per_dps);
  RUN_TEST(test_gyro_conversion_rounds_to_nearest);
  RUN_TEST(test_gyro_conversion_is_limited_to_the_int16_the_protocol_carries);
  RUN_TEST(test_battery_register_is_in_4_mv_steps);
  RUN_TEST(test_battery_overflow_flag_means_no_valid_reading);
  RUN_TEST(test_battery_register_edge_values);
  return UNITY_END();
}
