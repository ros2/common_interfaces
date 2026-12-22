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

#pragma once

#if defined _WIN32 || defined __CYGWIN__
  #ifdef SENSOR_MSGS_BUILDING_DLL
    #define SENSOR_MSGS_PUBLIC __declspec(dllexport)
  #else
    #define SENSOR_MSGS_PUBLIC __declspec(dllimport)
  #endif
#else
  #define SENSOR_MSGS_PUBLIC __attribute__((visibility("default")))
#endif
