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

#ifndef SENSOR_MSGS__IMPL__EXPECTED_HPP_
#define SENSOR_MSGS__IMPL__EXPECTED_HPP_

// The dependency on tl::expected is not exported to avoid introducing a dependency on rcpputils
// to all packages that only want the message definitions. However, all users who want to use
// the library functions must make a suitable tl::expected implementation available on the
// include path.

// This approach is a workaround. Do not use this header directly in other packages.

// When the switch to C++23 happens, this can be simply removed (assuming all tl::expected
// references are replaced with std::expected).

#if __has_include(<rcpputils/tl_expected/expected.hpp>)
#include <rcpputils/tl_expected/expected.hpp>
#elif __has_include(<tl/expected.hpp>)
#include <tl/expected.hpp>
#else
#error "Could not find a suitable expected implementation. " \
  "Make sure either rcpputils or libexpected-dev are in the include path."
#endif

#endif  // SENSOR_MSGS__IMPL__EXPECTED_HPP_
