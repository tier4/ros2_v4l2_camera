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

#include <cerrno>
#include <cstddef>
#include <tuple>

#include "device_fixture.hpp"

namespace
{
/// Size of a frame in the default format of the fake device, 640x480 YUYV
constexpr std::size_t kFrameByteCount{640u * 480u * 2u};
}

TEST_F(V4l2CameraDeviceTest, openAndDestroyDoesNotLeakTheDevice)
{
  for (int i = 0; i < 100; ++i) {
    auto const device = openDevice();
    ASSERT_NE(device, nullptr);
  }
  EXPECT_EQ(fake_v4l2::stats().close_count, 100);
}

TEST_F(V4l2CameraDeviceTest, openingTwiceReleasesThePreviousDescriptor)
{
  auto const device = makeDevice();
  ASSERT_TRUE(device->open());
  ASSERT_TRUE(device->open());
  EXPECT_EQ(fake_v4l2::stats().open_count, 2);
}

TEST_F(V4l2CameraDeviceTest, startAndDestroyDoesNotLeakBuffers)
{
  for (int i = 0; i < 10; ++i) {
    auto const device = openDevice();
    ASSERT_NE(device, nullptr);
    ASSERT_TRUE(device->start());
  }
  EXPECT_EQ(fake_v4l2::stats().mmap_count, fake_v4l2::stats().munmap_count);
}

TEST_F(V4l2CameraDeviceTest, stopAndStartCanBeRepeated)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  for (int i = 0; i < 10; ++i) {
    ASSERT_TRUE(device->start());
    auto const result = device->capture();
    auto const & image = std::get<0>(result);
    ASSERT_NE(image, nullptr);
    EXPECT_EQ(image->data.size(), kFrameByteCount);
    EXPECT_EQ(std::get<2>(result), i);
    ASSERT_TRUE(device->stop());
    EXPECT_EQ(fake_v4l2::allocatedBufferCount(), 0u);
    EXPECT_FALSE(fake_v4l2::isStreaming());
  }
  EXPECT_EQ(fake_v4l2::stats().dequeued_count, 10);
}

TEST_F(V4l2CameraDeviceTest, failedBufferRequestIsNotIgnored)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  fake_v4l2::failNext(VIDIOC_REQBUFS, ENOMEM);
  EXPECT_FALSE(device->start());
  EXPECT_EQ(fake_v4l2::stats().mmap_count, 0);
}

TEST_F(V4l2CameraDeviceTest, failedBufferQueryRollsBackTheBuffers)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  fake_v4l2::failNext(VIDIOC_QUERYBUF, EINVAL, 2);
  EXPECT_FALSE(device->start());
  EXPECT_EQ(fake_v4l2::allocatedBufferCount(), 0u);
}

TEST_F(V4l2CameraDeviceTest, failedMappingRollsBackTheBuffers)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  fake_v4l2::failNextMmap(ENOMEM, 3);
  EXPECT_FALSE(device->start());
  EXPECT_EQ(fake_v4l2::allocatedBufferCount(), 0u);
}

TEST_F(V4l2CameraDeviceTest, failedBufferQueueingRollsBackTheBuffers)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  fake_v4l2::failNext(VIDIOC_QBUF, EIO, 2);
  EXPECT_FALSE(device->start());
  EXPECT_EQ(fake_v4l2::allocatedBufferCount(), 0u);
  EXPECT_FALSE(fake_v4l2::isStreaming());
}

TEST_F(V4l2CameraDeviceTest, failedStreamStartRollsBackTheBuffers)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  fake_v4l2::failNext(VIDIOC_STREAMON, EIO);
  EXPECT_FALSE(device->start());
  EXPECT_EQ(fake_v4l2::allocatedBufferCount(), 0u);
}

TEST_F(V4l2CameraDeviceTest, singleBufferIsReleasedWhenStartFails)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  fake_v4l2::setBufferLimit(1);
  EXPECT_FALSE(device->start());
  EXPECT_EQ(fake_v4l2::allocatedBufferCount(), 0u);
}

TEST_F(V4l2CameraDeviceTest, failedStreamStopStillReleasesTheBuffers)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  ASSERT_TRUE(device->start());
  fake_v4l2::failNext(VIDIOC_STREAMOFF, EIO);
  EXPECT_FALSE(device->stop());
  EXPECT_EQ(fake_v4l2::stats().reqbufs_release_count, 1);
}

TEST_F(V4l2CameraDeviceTest, streamCanBeStartedAgainAfterAFailedStart)
{
  auto const device = openDevice();
  ASSERT_NE(device, nullptr);
  fake_v4l2::failNext(VIDIOC_STREAMON, EIO);
  ASSERT_FALSE(device->start());
  ASSERT_TRUE(device->start());
  EXPECT_NE(std::get<0>(device->capture()), nullptr);
  EXPECT_TRUE(device->stop());
}

TEST_F(V4l2CameraDeviceTest, startFailsWhenTheDeviceIsNotOpen)
{
  auto const device = makeDevice();
  EXPECT_FALSE(device->start());
  EXPECT_TRUE(device->stop());
}

TEST_F(V4l2CameraDeviceTest, openFailsWhenTheDeviceCannotBeOpened)
{
  fake_v4l2::failOpen(EACCES);
  auto const device = makeDevice();
  EXPECT_FALSE(device->open());
}

TEST_F(V4l2CameraDeviceTest, openFailsWhenTheDeviceIsNotAVideoCaptureDevice)
{
  fake_v4l2::failNext(VIDIOC_QUERYCAP, ENOTTY);
  auto const device = makeDevice();
  EXPECT_FALSE(device->open());
  EXPECT_EQ(fake_v4l2::stats().close_count, 1);
}

TEST_F(V4l2CameraDeviceTest, openFailsWhenTheFormatCannotBeRead)
{
  fake_v4l2::failNext(VIDIOC_G_FMT, EINVAL);
  auto const device = makeDevice();
  EXPECT_FALSE(device->open());
  EXPECT_EQ(fake_v4l2::stats().close_count, 1);
}

TEST_F(V4l2CameraDeviceTest, deviceCanBeOpenedAgainAfterAFailedOpen)
{
  auto const device = makeDevice();
  fake_v4l2::failNext(VIDIOC_QUERYCAP, ENOTTY);
  ASSERT_FALSE(device->open());
  ASSERT_TRUE(device->open());
  ASSERT_TRUE(device->start());
}
