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

#ifndef SENSOR_MSGS__IMPL__POINT_CLOUD2_HELPERS_HPP_
#define SENSOR_MSGS__IMPL__POINT_CLOUD2_HELPERS_HPP_

#include <algorithm>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace sensor_msgs
{

//! Copy cloud metadata between compatible PointCloud2-like messages.
template<typename PC1, typename PC2>
void copyCloudMetadata(PC1 & target, const PC2 & source)
{
  target.header = source.header;
  target.height = source.height;
  target.width = source.width;
  target.fields = source.fields;
  target.is_bigendian = source.is_bigendian;
  target.point_step = source.point_step;
  target.row_step = source.row_step;
  target.is_dense = source.is_dense;
  if (target.width == 0) {
    target.row_step = 0;
  }
}

//! Return the number of points declared by a cloud.
template<typename CloudT>
[[nodiscard]] constexpr size_t numPoints(const CloudT & cloud)
{
  return static_cast<size_t>(cloud.height) * static_cast<size_t>(cloud.width);
}

//! Return whether a cloud contains a field with the given name.
template<typename CloudT>
[[nodiscard]] bool hasField(const CloudT & cloud, const std::string & field_name)
{
  return std::any_of(
    cloud.fields.begin(), cloud.fields.end(),
    [&field_name](const sensor_msgs::msg::PointField & field) {
      return field.name == field_name;
    });
}

//! Return the field with the given name, or nullptr when it does not exist.
template<typename CloudT>
[[nodiscard]] sensor_msgs::msg::PointField * getField(
  CloudT & cloud, const std::string & field_name)
{
  auto & fields = cloud.fields;
  auto field_iter = std::find_if(
    fields.begin(), fields.end(),
    [&field_name](const sensor_msgs::msg::PointField & field) {
      return field.name == field_name;
    });
  return field_iter == fields.end() ? nullptr : &(*field_iter);
}

//! Return the field with the given name, or nullptr when it does not exist.
template<typename CloudT>
[[nodiscard]] const sensor_msgs::msg::PointField * getField(
  const CloudT & cloud, const std::string & field_name)
{
  const auto & fields = cloud.fields;
  auto field_iter = std::find_if(
    fields.begin(), fields.end(),
    [&field_name](const sensor_msgs::msg::PointField & field) {
      return field.name == field_name;
    });
  return field_iter == fields.end() ? nullptr : &(*field_iter);
}

}  // namespace sensor_msgs

#endif  // SENSOR_MSGS__IMPL__POINT_CLOUD2_HELPERS_HPP_
