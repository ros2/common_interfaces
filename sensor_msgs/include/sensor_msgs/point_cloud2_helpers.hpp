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

#ifndef SENSOR_MSGS__POINT_CLOUD2_HELPERS_HPP_
#define SENSOR_MSGS__POINT_CLOUD2_HELPERS_HPP_

#include <cstdint>

#include <limits>
#include <optional>
#include <span>  // NOLINT
#include <string>
#include <vector>

#include <sensor_msgs/visibility_control.h>  // NOLINT
#include <sensor_msgs/impl/expected.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace sensor_msgs
{

//! The largest PointCloud2 data buffer accepted by default. CDR limits this size to 32 bits.
constexpr auto kDefaultMaxPointCloud2DataSize =
  static_cast<uint64_t>(std::numeric_limits<uint32_t>::max());

/**
 * \brief Compute the size of a point cloud field type.
 * \param[in] field_type Type of a point cloud field.
 * \return The byte size of the field type [bytes] (not taking field count into account).
 */
SENSOR_MSGS_PUBLIC
tl::expected<uint32_t, std::string>
sizeOfPointFieldType(const sensor_msgs::msg::PointField::_datatype_type field_type);

//! Copy cloud metadata between compatible PointCloud2-like messages.
template<typename PC1, typename PC2>
void copyCloudMetadata(PC1 & target, const PC2 & source);

//! Return the number of points declared by a cloud.
template<typename CloudT>
[[nodiscard]] constexpr size_t numPoints(const CloudT & cloud);

//! Return whether a cloud contains a field with the given name.
template<typename CloudT>
[[nodiscard]] bool hasField(const CloudT & cloud, const std::string & field_name);

//! Return the field with the given name, or nullptr when it does not exist.
template<typename CloudT>
[[nodiscard]] sensor_msgs::msg::PointField * getField(
  CloudT & cloud, const std::string & field_name);

//! Return the field with the given name, or nullptr when it does not exist.
template<typename CloudT>
[[nodiscard]] const sensor_msgs::msg::PointField * getField(
  const CloudT & cloud, const std::string & field_name);

//! Return the total size of a PointField in bytes, including its count.
SENSOR_MSGS_PUBLIC
tl::expected<uint32_t, std::string>
sizeOfPointField(const sensor_msgs::msg::PointField & field);

//! The layout described by PointCloud2 metadata.
struct PointCloud2Layout
{
  uint64_t declared_points;  //!< width * height
  uint64_t unpadded_row_step;  //!< width * point_step
  uint64_t declared_bytes;  //!< height * row_step
  uint64_t unpadded_bytes;  //!< height * unpadded_row_step
};

//! Check that PointCloud2 layout metadata and an optional data buffer are consistent.
SENSOR_MSGS_PUBLIC
tl::expected<PointCloud2Layout, std::string>
validatePointCloud2Layout(
  uint32_t width, uint32_t height, uint32_t point_step, uint32_t row_step,
  const std::optional<uint64_t> & data_size);

//! The byte span occupied by one field inside a point.
struct FieldSpan
{
  uint32_t offset;  //!< Offset of the field inside the point.
  uint64_t size;  //!< Total number of bytes occupied by the field.
};

//! Check that a field fits into a point at its declared offset.
SENSOR_MSGS_PUBLIC
tl::expected<FieldSpan, std::string>
fieldSpan(const sensor_msgs::msg::PointField & field, uint32_t point_step);

//! Check PointCloud2 metadata, fields, and an optional data buffer.
SENSOR_MSGS_PUBLIC
tl::expected<PointCloud2Layout, std::string>
validatePointCloud2(
  uint32_t width, uint32_t height, uint32_t point_step, uint32_t row_step,
  const std::vector<sensor_msgs::msg::PointField> & fields,
  const std::optional<uint64_t> & data_size);

//! Check a PointCloud2 message, its fields, and its data buffer.
SENSOR_MSGS_PUBLIC
tl::expected<PointCloud2Layout, std::string>
validatePointCloud2(const sensor_msgs::msg::PointCloud2 & cloud);

}  // namespace sensor_msgs

#include <sensor_msgs/impl/point_cloud2_helpers.hpp> // NOLINT

#endif  // SENSOR_MSGS__POINT_CLOUD2_HELPERS_HPP_
