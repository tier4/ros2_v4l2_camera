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

#include <type_traits>

#include "device_fixture.hpp"

namespace
{
// Copying a device would leave two owners of its descriptor and mappings
static_assert(
  !std::is_copy_constructible<v4l2_camera::V4l2CameraDevice>::value, "must not be copyable");
static_assert(
  !std::is_copy_assignable<v4l2_camera::V4l2CameraDevice>::value, "must not be copyable");
}

TEST_F(V4l2CameraDeviceTest, closeReleasesAllResources)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  ASSERT_TRUE(device->start());
  EXPECT_TRUE(device->close());
  EXPECT_EQ(fake_v4l2::stats().close_count, 1);
  EXPECT_EQ(fake_v4l2::allocatedBufferCount(), 0u);
  EXPECT_FALSE(fake_v4l2::isStreaming());
}

TEST_F(V4l2CameraDeviceTest, closeReleasesTheBuffersWhenTheStreamStopFails)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  ASSERT_TRUE(device->start());
  fake_v4l2::failNext(VIDIOC_STREAMOFF, EIO);
  EXPECT_FALSE(device->close());
  EXPECT_EQ(fake_v4l2::stats().reqbufs_release_count, 1);
  EXPECT_EQ(fake_v4l2::stats().close_count, 1);
}

TEST_F(V4l2CameraDeviceTest, closeCanBeRepeated)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  ASSERT_TRUE(device->close());
  EXPECT_TRUE(device->close());
  EXPECT_FALSE(device->start());
  EXPECT_EQ(fake_v4l2::stats().close_count, 1);
}

TEST_F(V4l2CameraDeviceTest, closeSucceedsWhenTheDeviceIsNotOpen)
{
  auto const device = makeDevice();
  EXPECT_TRUE(device->close());
}

TEST_F(V4l2CameraDeviceTest, deviceCanBeReopenedAfterClose)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  ASSERT_TRUE(device->start());
  ASSERT_TRUE(device->close());
  ASSERT_TRUE(device->open());
  ASSERT_TRUE(device->start());
  EXPECT_NE(std::get<0>(device->capture()), nullptr);
  ASSERT_TRUE(device->close());
}
