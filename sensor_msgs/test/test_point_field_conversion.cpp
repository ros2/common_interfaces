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

namespace
{

// Checks both type mappings for one datatype
template<int datatype, typename Type>
void expectTypeMapping()
{
  EXPECT_TRUE((std::is_same<typename sensor_msgs::pointFieldTypeAsType<datatype>::type,
    Type>::value)) << "datatype " << datatype;
  // The value is copied, because EXPECT_EQ takes references and the member is not defined
  const uint8_t type_value = sensor_msgs::typeAsPointFieldType<Type>::value;
  EXPECT_EQ(datatype, type_value);
}

// Reads the given value back from a buffer through both overloads of readPointCloud2BufferValue
template<int datatype, typename Type>
void expectRead(const Type value)
{
  // Odd offset, so the value is not aligned, as in a packed cloud
  unsigned char buffer[1 + sizeof(Type)] = {};
  std::memcpy(buffer + 1, &value, sizeof(Type));
  EXPECT_EQ(value, (sensor_msgs::readPointCloud2BufferValue<Type>(buffer + 1, datatype))) <<
    "datatype " << datatype;
  EXPECT_EQ(value, (sensor_msgs::readPointCloud2BufferValue<datatype, Type>(buffer + 1))) <<
    "datatype " << datatype;
  EXPECT_DOUBLE_EQ(static_cast<double>(value),
    sensor_msgs::readPointCloud2BufferValue<double>(buffer + 1, datatype)) <<
    "datatype " << datatype;
}

// Reads the smallest and largest values of the datatype
template<int datatype, typename Type>
void expectReadLimits()
{
  expectRead<datatype, Type>(std::numeric_limits<Type>::lowest());
  expectRead<datatype, Type>(std::numeric_limits<Type>::max());
}

}  // namespace

TEST(sensor_msgs, PointFieldTypeMapping)
{
  expectTypeMapping<PointField::INT8, int8_t>();
  expectTypeMapping<PointField::UINT8, uint8_t>();
  expectTypeMapping<PointField::INT16, int16_t>();
  expectTypeMapping<PointField::UINT16, uint16_t>();
  expectTypeMapping<PointField::INT32, int32_t>();
  expectTypeMapping<PointField::UINT32, uint32_t>();
  expectTypeMapping<PointField::FLOAT32, float>();
  expectTypeMapping<PointField::FLOAT64, double>();
  expectTypeMapping<PointField::INT64, int64_t>();
  expectTypeMapping<PointField::UINT64, uint64_t>();
  expectTypeMapping<PointField::BOOL, bool>();
}

TEST(sensor_msgs, ReadPointCloud2BufferValue)
{
  expectReadLimits<PointField::INT8, int8_t>();
  expectReadLimits<PointField::UINT8, uint8_t>();
  expectReadLimits<PointField::INT16, int16_t>();
  expectReadLimits<PointField::UINT16, uint16_t>();
  expectReadLimits<PointField::INT32, int32_t>();
  expectReadLimits<PointField::UINT32, uint32_t>();
  expectReadLimits<PointField::FLOAT32, float>();
  expectReadLimits<PointField::FLOAT64, double>();
  expectReadLimits<PointField::INT64, int64_t>();
  expectReadLimits<PointField::UINT64, uint64_t>();
  expectReadLimits<PointField::BOOL, bool>();

  // Values are converted to the requested type
  expectRead<PointField::UINT64, uint64_t>(123456789u);
  const float value = 2.5f;
  unsigned char buffer[sizeof(value)];
  std::memcpy(buffer, &value, sizeof(value));
  EXPECT_EQ(2, sensor_msgs::readPointCloud2BufferValue<int>(buffer, PointField::FLOAT32));
}

TEST(sensor_msgs, ReadPointCloud2BufferValueBoolNonZeroByte)
{
  // Producers may write any non-zero byte for true
  const unsigned char buffer[] = {0x00, 0x01, 0x02, 0xFF};
  EXPECT_FALSE(sensor_msgs::readPointCloud2BufferValue<bool>(buffer, PointField::BOOL));
  for (size_t i = 1; i < sizeof(buffer); ++i) {
    EXPECT_TRUE(sensor_msgs::readPointCloud2BufferValue<bool>(buffer + i, PointField::BOOL)) <<
      "byte " << static_cast<int>(buffer[i]);
    EXPECT_TRUE((sensor_msgs::readPointCloud2BufferValue<PointField::BOOL, bool>(buffer + i)));
    EXPECT_EQ(1, sensor_msgs::readPointCloud2BufferValue<int>(buffer + i, PointField::BOOL));
  }
}
