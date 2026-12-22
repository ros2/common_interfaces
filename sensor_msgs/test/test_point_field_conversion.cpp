// Copyright 2026 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <limits>
#include <type_traits>

#include "sensor_msgs/msg/point_field.hpp"
#include "sensor_msgs/point_field_conversion.hpp"

using sensor_msgs::msg::PointField;

TEST(sensor_msgs, PointFieldTypeMappingInt64Uint64Bool)
{
  EXPECT_TRUE((std::is_same<sensor_msgs::pointFieldTypeAsType<PointField::INT64>::type,
    int64_t>::value));
  EXPECT_TRUE((std::is_same<sensor_msgs::pointFieldTypeAsType<PointField::UINT64>::type,
    uint64_t>::value));
  EXPECT_TRUE((std::is_same<sensor_msgs::pointFieldTypeAsType<PointField::BOOL>::type,
    bool>::value));

  // The values are copied, because EXPECT_EQ takes references and the members are not defined
  const uint8_t int64_type = sensor_msgs::typeAsPointFieldType<int64_t>::value;
  const uint8_t uint64_type = sensor_msgs::typeAsPointFieldType<uint64_t>::value;
  const uint8_t bool_type = sensor_msgs::typeAsPointFieldType<bool>::value;
  EXPECT_EQ(PointField::INT64, int64_type);
  EXPECT_EQ(PointField::UINT64, uint64_type);
  EXPECT_EQ(PointField::BOOL, bool_type);
}

TEST(sensor_msgs, ReadPointCloud2BufferValueInt64Uint64Bool)
{
  unsigned char buffer[8];

  const int64_t int64_value = std::numeric_limits<int64_t>::min();
  std::memcpy(buffer, &int64_value, sizeof(int64_value));
  EXPECT_EQ(int64_value, (sensor_msgs::readPointCloud2BufferValue<int64_t>(
      buffer, PointField::INT64)));
  EXPECT_EQ(int64_value, (sensor_msgs::readPointCloud2BufferValue<PointField::INT64, int64_t>(
      buffer)));
  EXPECT_DOUBLE_EQ(static_cast<double>(int64_value),
    sensor_msgs::readPointCloud2BufferValue<double>(buffer, PointField::INT64));

  const uint64_t uint64_value = std::numeric_limits<uint64_t>::max();
  std::memcpy(buffer, &uint64_value, sizeof(uint64_value));
  EXPECT_EQ(uint64_value, (sensor_msgs::readPointCloud2BufferValue<uint64_t>(
      buffer, PointField::UINT64)));
  EXPECT_EQ(uint64_value, (sensor_msgs::readPointCloud2BufferValue<PointField::UINT64, uint64_t>(
      buffer)));

  const uint64_t uint64_small = 123456789u;
  std::memcpy(buffer, &uint64_small, sizeof(uint64_small));
  EXPECT_DOUBLE_EQ(123456789.0,
    sensor_msgs::readPointCloud2BufferValue<double>(buffer, PointField::UINT64));

  const bool bool_values[] = {true, false};
  for (const bool bool_value : bool_values) {
    std::memcpy(buffer, &bool_value, sizeof(bool_value));
    EXPECT_EQ(bool_value, sensor_msgs::readPointCloud2BufferValue<bool>(buffer, PointField::BOOL));
    EXPECT_EQ(bool_value, (sensor_msgs::readPointCloud2BufferValue<PointField::BOOL, bool>(
        buffer)));
    EXPECT_EQ(bool_value ? 1 : 0,
      sensor_msgs::readPointCloud2BufferValue<int>(buffer, PointField::BOOL));
  }
}
