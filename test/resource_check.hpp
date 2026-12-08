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

#ifndef RESOURCE_CHECK_HPP_
#define RESOURCE_CHECK_HPP_

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "fake_v4l2/fake_v4l2.hpp"

/// Checks after every test that the code under test released the device resources
class DeviceResourceTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    fake_v4l2::reset();
    // The code under test logs every step
    rclcpp::get_logger("v4l2_camera").set_level(rclcpp::Logger::Level::Error);
    descriptors_ = fake_v4l2::openDescriptorCount();
    ASSERT_GE(descriptors_, 0);
  }

  void TearDown() override
  {
    // The devices and nodes went out of scope at the end of the test body
    auto const stats = fake_v4l2::stats();
    EXPECT_EQ(stats.open_count, stats.close_count) << "The device was not closed";
    EXPECT_EQ(stats.double_close_count, 0) << "The device was closed more than once";
    EXPECT_EQ(stats.mapped_count, 0) << "Device buffers are still mapped";
    EXPECT_EQ(stats.invalid_munmap_count, 0) << "A mapping was released incorrectly";
    EXPECT_EQ(fake_v4l2::openDescriptorCount(), descriptors_) << "File descriptors were leaked";
  }

  int descriptors_{0};
};

#endif  // RESOURCE_CHECK_HPP_
