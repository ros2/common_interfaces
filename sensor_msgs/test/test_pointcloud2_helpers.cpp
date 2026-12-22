// Copyright 2026 Open Robotics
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

// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: Open Robotics

#include <gtest/gtest.h>

#include <span>

#include <cstdint>

#include <array>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_helpers.hpp>

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{

PointCloud2 makeCloud()
{
  PointCloud2 cloud;
  cloud.width = 2;
  cloud.height = 1;
  cloud.point_step = 20;
  cloud.row_step = 40;
  cloud.data.resize(40);
  cloud.fields = {
    PointField(),
  };
  cloud.fields.front().name = "values";
  cloud.fields.front().offset = 0;
  cloud.fields.front().datatype = PointField::UINT32;
  cloud.fields.front().count = 4;
  return cloud;
}

}  // namespace

TEST(PointCloud2HelpersTest, NumPointsHasFieldAndGetField) {
  const auto cloud = makeCloud();
  EXPECT_EQ(sensor_msgs::numPoints(cloud), 2u);
  EXPECT_TRUE(sensor_msgs::hasField(cloud, "values"));
  EXPECT_FALSE(sensor_msgs::hasField(cloud, "missing"));

  const auto * field = sensor_msgs::getField(cloud, "values");
  ASSERT_NE(field, nullptr);
  EXPECT_EQ(field->name, "values");
  EXPECT_EQ(sensor_msgs::getField(cloud, "missing"), nullptr);
}

TEST(PointCloud2HelpersTest, TestSizes) {
  const std::pair<uint8_t, uint32_t> cases[] = {
    {PointField::BOOL, 1},
    {PointField::INT8, 1},
    {PointField::UINT8, 1},
    {PointField::INT16, 2},
    {PointField::UINT16, 2},
    {PointField::INT32, 4},
    {PointField::UINT32, 4},
    {PointField::FLOAT32, 4},
    {PointField::INT64, 8},
    {PointField::UINT64, 8},
    {PointField::FLOAT64, 8},
  };
  for (const auto & [datatype, expected] : cases) {
    const auto size = sensor_msgs::sizeOfPointFieldType(datatype);
    ASSERT_TRUE(size.has_value()) << (size ? "" : size.error());
    EXPECT_EQ(*size, expected) << "Wrong size for datatype " << static_cast<int>(datatype);
  }
}

TEST(PointCloud2HelpersTest, SizeOfPointFieldType) {
  const auto datatype_size = sensor_msgs::sizeOfPointFieldType(PointField::FLOAT32);
  ASSERT_TRUE(datatype_size.has_value()) <<
    (datatype_size ? "" : datatype_size.error());
  EXPECT_EQ(*datatype_size, 4u);

  const auto field_size = sensor_msgs::sizeOfPointField(makeCloud().fields.front());
  ASSERT_TRUE(field_size.has_value()) << (field_size ? "" : field_size.error());
  EXPECT_EQ(*field_size, 16u);

  EXPECT_FALSE(sensor_msgs::sizeOfPointFieldType(255).has_value());
}
