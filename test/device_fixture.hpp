// Copyright 2026 mental2006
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

#ifndef DEVICE_FIXTURE_HPP_
#define DEVICE_FIXTURE_HPP_

#include <memory>

#include "fake_v4l2/fake_v4l2.hpp"
#include "resource_check.hpp"
#include "v4l2_camera/v4l2_camera_device.hpp"

/// Creates device objects for the fake device, with the resource checks of DeviceResourceTest
class V4l2CameraDeviceTest : public DeviceResourceTest
{
protected:
  /// Creates a device object for the fake device, without opening it
  static std::unique_ptr<v4l2_camera::V4l2CameraDevice> makeDevice()
  {
    return std::make_unique<v4l2_camera::V4l2CameraDevice>(
      fake_v4l2::kDevicePath, true, rclcpp::Duration::from_nanoseconds(0));
  }

  /// Opens the fake device, or returns null when that failed
  static std::unique_ptr<v4l2_camera::V4l2CameraDevice> openDevice()
  {
    auto device = makeDevice();
    if (!device->open()) {
      ADD_FAILURE() << "Opening the fake device failed";
      return nullptr;
    }
    return device;
  }
};

#endif  // DEVICE_FIXTURE_HPP_
