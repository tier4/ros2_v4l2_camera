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

#ifndef FAKE_V4L2__FAKE_V4L2_HPP_
#define FAKE_V4L2__FAKE_V4L2_HPP_

#include <linux/videodev2.h>

#include <chrono>
#include <cstdint>

/// Userspace stand-in for the kernel side of a V4L2 capture device, so that the device code can be
/// exercised without a camera.
///
/// The test executables are linked with `-Wl,--wrap` for the system calls that the device code
/// issues. Calls that refer to the fake device are emulated along the lines of videobuf2, which
/// keeps track of the requested, queued and mapped buffers; all other calls are passed through.
/// The device has a single stream that is shared by all opens of it, like drivers that allow only
/// one file handle to stream at a time.
namespace fake_v4l2
{
/// Type of the request number in the prototype of ioctl()
using IoctlRequest = unsigned long;  // NOLINT(runtime/int)

/// Path of the fake device; it does not need to exist
constexpr char kDevicePath[]{"/dev/fake-v4l2"};

/// Interval between two frames handed out by VIDIOC_DQBUF; zero (the default) for no limit.
/// A thread waiting for the next frame does not block the other functions of the fake device.
void setFramePeriod(std::chrono::nanoseconds period);

/// Limit the number of buffers that VIDIOC_REQBUFS hands out
void setBufferLimit(uint32_t limit);

/// Make opening the device fail with the error number
void failOpen(int error);

/// Make the nth call counted from now with the given request fail with the error number
void failNext(IoctlRequest request, int error, uint32_t nth = 1);

/// Make the nth mmap of a device buffer counted from now fail with the error number
void failNextMmap(int error, uint32_t nth = 1);

/// Counters of the fake device
struct Stats
{
  /// The device was opened / closed
  int open_count;
  int close_count;

  /// A descriptor was closed although it had been closed before
  int double_close_count;

  /// Device buffers were mmapped / munmapped in total
  int mmap_count;
  int munmap_count;

  /// Device buffers that are currently mmapped
  int mapped_count;

  /// A device mapping was munmapped with a different length, or a range that the fake device never
  /// mapped was munmapped
  int invalid_munmap_count;

  /// VIDIOC_REQBUFS asked for buffers / asked to release all buffers
  int reqbufs_count;
  int reqbufs_release_count;

  /// VIDIOC_STREAMON / VIDIOC_STREAMOFF
  int streamon_count;
  int streamoff_count;

  /// Frames handed out by VIDIOC_DQBUF
  int dequeued_count;
};

Stats stats();

/// Number of buffers that the fake driver currently has allocated
uint32_t allocatedBufferCount();

/// Whether the fake driver is streaming
bool isStreaming();

/// Forgets everything, including the bookkeeping of descriptors and mappings
void reset();

/// Number of file descriptors that this process has open
int openDescriptorCount();
}  // namespace fake_v4l2

#endif  // FAKE_V4L2__FAKE_V4L2_HPP_
