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

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "fake_v4l2/fake_v4l2.hpp"
#include "resource_check.hpp"
#include "v4l2_camera/v4l2_camera.hpp"

namespace
{
using namespace std::chrono_literals;

constexpr auto kFramePeriod{10ms};

rclcpp::NodeOptions nodeOptions()
{
  auto options = rclcpp::NodeOptions{};
  options.append_parameter_override("video_device", std::string{fake_v4l2::kDevicePath});
  return options;
}

/// Waits until the node captured the given number of frames
bool waitForFrames(int count, std::chrono::milliseconds timeout = 5s)
{
  auto const deadline = std::chrono::steady_clock::now() + timeout;
  while (fake_v4l2::stats().dequeued_count < count) {
    if (std::chrono::steady_clock::now() > deadline) {
      return false;
    }
    std::this_thread::sleep_for(1ms);
  }
  return true;
}

/// Runs the node on the fake device
class V4L2CameraTest : public DeviceResourceTest
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
    // Creating the first node makes the middleware open descriptors that stay open until
    // shutdown, so have that happen before the tests count descriptors
    auto warmup_node = std::make_shared<rclcpp::Node>("v4l2_camera_test_warmup");
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    DeviceResourceTest::SetUp();
    fake_v4l2::setFramePeriod(kFramePeriod);
  }
};

TEST_F(V4L2CameraTest, destroyingTheNodeReleasesTheDevice)
{
  auto node = std::make_shared<v4l2_camera::V4L2Camera>(nodeOptions());
  EXPECT_TRUE(waitForFrames(5));
  node.reset();
  EXPECT_EQ(fake_v4l2::stats().close_count, 1);
  EXPECT_EQ(fake_v4l2::stats().mmap_count, fake_v4l2::stats().munmap_count);
}

TEST_F(V4L2CameraTest, recreatedNodeStreamsAgain)
{
  auto node = std::make_shared<v4l2_camera::V4L2Camera>(nodeOptions());
  EXPECT_TRUE(waitForFrames(5));
  node.reset();
  auto const frames_of_first_run = fake_v4l2::stats().dequeued_count;

  auto node_again = std::make_shared<v4l2_camera::V4L2Camera>(nodeOptions());
  EXPECT_TRUE(waitForFrames(frames_of_first_run + 5));
  node_again.reset();
  EXPECT_EQ(fake_v4l2::stats().close_count, 2);
}

TEST_F(V4L2CameraTest, destroyingTheNodeReleasesTheDeviceWhenTheStreamCouldNotBeStarted)
{
  fake_v4l2::failNext(VIDIOC_STREAMON, EIO);
  auto node = std::make_shared<v4l2_camera::V4L2Camera>(nodeOptions());
  std::this_thread::sleep_for(kFramePeriod);
  node.reset();
  EXPECT_EQ(fake_v4l2::stats().dequeued_count, 0);
  EXPECT_EQ(fake_v4l2::stats().close_count, 1);
}
}  // namespace
