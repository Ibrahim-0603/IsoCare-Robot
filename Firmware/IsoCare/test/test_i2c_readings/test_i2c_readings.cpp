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

// ------------------------------------------------------------------ MLX90614

void test_mlx_raw_converts_in_002_kelvin_steps() {
  bool valid = false;
  TEST_ASSERT_EQUAL_INT16(3425, mlx_raw_to_cdeg(0x3C0A, valid));   // 15370 x 0.02 K = 307.40 K = 34.25 C
  TEST_ASSERT_TRUE(valid);
  TEST_ASSERT_EQUAL_INT16(3169, mlx_raw_to_cdeg(0x3B8A, valid));   // 31.69 C
  TEST_ASSERT_TRUE(valid);
  TEST_ASSERT_EQUAL_INT16(3589, mlx_raw_to_cdeg(0x3C5C, valid));   // 35.89 C
  TEST_ASSERT_TRUE(valid);
}

void test_mlx_error_flag_means_invalid() {
  bool valid = true;
  TEST_ASSERT_EQUAL_INT16(0, mlx_raw_to_cdeg(0x8000 | 0x3C0A, valid));
  TEST_ASSERT_FALSE(valid);
  mlx_raw_to_cdeg(0xFFFF, valid);
  TEST_ASSERT_FALSE(valid);
}

void test_mlx_values_outside_a_believable_range_are_invalid() {
  bool valid = true;
  mlx_raw_to_cdeg(0, valid);                                       // 0 K
  TEST_ASSERT_FALSE(valid);
  mlx_raw_to_cdeg(11657, valid);                                   // -40.01 C
  TEST_ASSERT_FALSE(valid);
  TEST_ASSERT_EQUAL_INT16(-3999, mlx_raw_to_cdeg(11658, valid));   // -39.99 C
  TEST_ASSERT_TRUE(valid);
  TEST_ASSERT_EQUAL_INT16(11999, mlx_raw_to_cdeg(19657, valid));   // 119.99 C
  TEST_ASSERT_TRUE(valid);
  mlx_raw_to_cdeg(19658, valid);                                   // 120.01 C
  TEST_ASSERT_FALSE(valid);
}

// ----------------------------------------------------------------------- PEC

void test_pec_matches_the_standard_crc8_check_value() {
  const uint8_t digits[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  TEST_ASSERT_EQUAL_HEX8(0xF4, smbus_pec(digits, sizeof(digits)));  // the published check value of CRC-8 / poly 0x07
  TEST_ASSERT_EQUAL_HEX8(0x00, smbus_pec(digits, 0));
}

// Vectors computed independently in Python: address 0x5A, register 0x07, then the two data bytes.
void test_pec_of_an_mlx90614_read() {
  const uint8_t a[] = {0xB4, 0x07, 0xB5, 0x8A, 0x3B};
  TEST_ASSERT_EQUAL_HEX8(0x93, smbus_pec(a, sizeof(a)));
  const uint8_t b[] = {0xB4, 0x07, 0xB5, 0x0A, 0x3C};
  TEST_ASSERT_EQUAL_HEX8(0x30, smbus_pec(b, sizeof(b)));
  const uint8_t c[] = {0xB4, 0x07, 0xB5, 0x00, 0x00};
  TEST_ASSERT_EQUAL_HEX8(0x06, smbus_pec(c, sizeof(c)));
}

void test_pec_changes_when_a_bit_flips() {
  uint8_t a[] = {0xB4, 0x07, 0xB5, 0x8A, 0x3B};
  const uint8_t good = smbus_pec(a, sizeof(a));
  for (uint8_t i = 0; i < sizeof(a); ++i) {
    for (uint8_t bit = 0; bit < 8; ++bit) {
      a[i] ^= static_cast<uint8_t>(1u << bit);
      TEST_ASSERT_TRUE(smbus_pec(a, sizeof(a)) != good);
      a[i] ^= static_cast<uint8_t>(1u << bit);
    }
  }
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_gyro_raw_converts_at_65_5_lsb_per_dps);
  RUN_TEST(test_gyro_conversion_rounds_to_nearest);
  RUN_TEST(test_gyro_conversion_is_limited_to_the_int16_the_protocol_carries);
  RUN_TEST(test_battery_register_is_in_4_mv_steps);
  RUN_TEST(test_battery_overflow_flag_means_no_valid_reading);
  RUN_TEST(test_battery_register_edge_values);
  RUN_TEST(test_mlx_raw_converts_in_002_kelvin_steps);
  RUN_TEST(test_mlx_error_flag_means_invalid);
  RUN_TEST(test_mlx_values_outside_a_believable_range_are_invalid);
  RUN_TEST(test_pec_matches_the_standard_crc8_check_value);
  RUN_TEST(test_pec_of_an_mlx90614_read);
  RUN_TEST(test_pec_changes_when_a_bit_flips);
  return UNITY_END();
}
