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

#include <optional>
#include <string>
#include <vector>

#include <rcpputils/tl_expected/expected.hpp>
#include <sensor_msgs/point_cloud2_helpers.hpp>
#include <sensor_msgs/impl/expected.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace sensor_msgs
{

/**
 * \brief Compute the size of a point cloud field type.
 * \param[in] field_type Type of a point cloud field.
 * \return The byte size of the field type [bytes] (not taking field count into account).
 */
tl::expected<uint32_t, std::string>
sizeOfPointFieldType(const sensor_msgs::msg::PointField::_datatype_type field_type)
{
  switch (field_type) {
    case sensor_msgs::msg::PointField::BOOL:
      return 1U;
    case sensor_msgs::msg::PointField::INT8:
      return 1U;
    case sensor_msgs::msg::PointField::UINT8:
      return 1U;
    case sensor_msgs::msg::PointField::INT16:
      return 2U;
    case sensor_msgs::msg::PointField::UINT16:
      return 2U;
    case sensor_msgs::msg::PointField::INT32:
      return 4U;
    case sensor_msgs::msg::PointField::UINT32:
      return 4U;
    case sensor_msgs::msg::PointField::INT64:
      return 8U;
    case sensor_msgs::msg::PointField::UINT64:
      return 8U;
    case sensor_msgs::msg::PointField::FLOAT32:
      return 4U;
    case sensor_msgs::msg::PointField::FLOAT64:
      return 8U;
    default:
      return tl::make_unexpected("Field has an invalid data type.");
  }
}

//! Return the total size of a PointField in bytes, including its count.
tl::expected<uint32_t, std::string>
sizeOfPointField(const sensor_msgs::msg::PointField & field)
{
  const auto maybe_field_type_size = sizeOfPointFieldType(field.datatype);
  if (!maybe_field_type_size) {
    return tl::make_unexpected(maybe_field_type_size.error());
  }

  const uint32_t field_type_size = *maybe_field_type_size;
  const uint64_t size = static_cast<uint64_t>(field_type_size) * field.count;
  if (size > kDefaultMaxPointCloud2DataSize) {
    return tl::make_unexpected("Field size exceeds maximum representable size.");
  }
  return static_cast<uint32_t>(size);
}

//! Check that PointCloud2 layout metadata and an optional data buffer are consistent.
tl::expected<PointCloud2Layout, std::string>
validatePointCloud2Layout(
  const uint32_t width, const uint32_t height, const uint32_t point_step, const uint32_t row_step,
  const std::optional<uint64_t> & data_size)
{
  if (width == 0u || height == 0u) {
    if (data_size.has_value() && *data_size != 0u) {
      return tl::make_unexpected("The data buffer of an empty point cloud must be empty.");
    }
    return PointCloud2Layout{0u, 0u, 0u, 0u};
  }

  if (point_step == 0) {
    return tl::make_unexpected("Point step of a non-empty point cloud cannot be zero.");
  }
  if (row_step == 0) {
    return tl::make_unexpected("Row step of a non-empty point cloud cannot be zero.");
  }
  if (point_step > row_step) {
    return tl::make_unexpected("Point step cannot be larger than row step");
  }

  const uint64_t row_step_no_padding = static_cast<uint64_t>(width) * point_step;
  if (row_step_no_padding > kDefaultMaxPointCloud2DataSize) {
    return tl::make_unexpected("The points of a row are too large");
  }
  if (row_step_no_padding > row_step) {
    return tl::make_unexpected("The points of a row do not fit into the row step");
  }

  const uint64_t declared_bytes = static_cast<uint64_t>(height) * row_step;
  if (declared_bytes > kDefaultMaxPointCloud2DataSize) {
    return tl::make_unexpected("The declared point cloud is too large");
  }

  if (data_size.has_value()) {
    if (*data_size > kDefaultMaxPointCloud2DataSize) {
      return tl::make_unexpected("The point cloud data buffer is too large");
    }
    if (*data_size < declared_bytes) {
      return tl::make_unexpected(
        "The point cloud data buffer is smaller than the layout it declares (" +
        std::to_string(*data_size) + " < " + std::to_string(declared_bytes) + " bytes).");
    }
  }

  return PointCloud2Layout{
    static_cast<uint64_t>(width) * height,
    row_step_no_padding,
    declared_bytes,
    static_cast<uint64_t>(height) * row_step_no_padding,
  };
}

tl::expected<FieldSpan, std::string>
fieldSpan(const sensor_msgs::msg::PointField & field, const uint32_t point_step)
{
  const auto maybe_size = sizeOfPointField(field);
  if (!maybe_size) {
    return tl::make_unexpected(maybe_size.error());
  }

  const uint64_t size = *maybe_size;
  if (field.offset > point_step || size > point_step - field.offset) {
    return tl::make_unexpected("Field " + field.name + " does not fit into the point step.");
  }
  return FieldSpan{field.offset, size};
}

//! Check PointCloud2 metadata, fields, and an optional data buffer.
tl::expected<PointCloud2Layout, std::string>
validatePointCloud2(
  const uint32_t width, const uint32_t height, const uint32_t point_step, const uint32_t row_step,
  const std::vector<sensor_msgs::msg::PointField> & fields,
  const std::optional<uint64_t> & data_size)
{
  const auto layout = validatePointCloud2Layout(
    width, height, point_step, row_step, data_size);
  if (!layout) {
    return tl::make_unexpected(layout.error());
  }

  for (const auto & field : fields) {
    if (const auto span = fieldSpan(field, point_step); !span) {
      return tl::make_unexpected(span.error());
    }
  }
  return layout;
}

//! Check a PointCloud2 message, its fields, and its data buffer.
tl::expected<PointCloud2Layout, std::string>
validatePointCloud2(const sensor_msgs::msg::PointCloud2 & cloud)
{
  return validatePointCloud2(
    cloud.width, cloud.height, cloud.point_step, cloud.row_step,
    cloud.fields, cloud.data.size());
}

}  // namespace sensor_msgs
