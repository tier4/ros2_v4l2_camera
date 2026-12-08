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

#include "fake_v4l2/fake_v4l2.hpp"

#include <dirent.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <iterator>
#include <map>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace fake_v4l2
{
extern "C" {
// The wrapped system calls, resolved by the linker when the test is linked with -Wl,--wrap
int __real_open(char const * path, int flags, ...);
// With _FORTIFY_SOURCE, a two-argument open() is redirected to __open_2()
int __real___open_2(char const * path, int flags);
int __real_close(int fd);
int __real_ioctl(int fd, IoctlRequest request, ...);
void * __real_mmap(
  void * address, size_t length, int protection, int flags, int fd, off_t offset);
int __real_munmap(void * address, size_t length);
}  // extern "C"

namespace
{
constexpr uint32_t kBufferCount{4};

struct Buffer
{
  size_t length;
  off_t offset;
  bool queued;
};

struct Control
{
  uint32_t id;
  char const * name;
  uint32_t type;
  int64_t minimum;
  int64_t maximum;
  int64_t default_value;
  /// Menu items by index; empty for the other control types
  std::vector<std::pair<int32_t, char const *>> menu;
};

/// Makes the nth call with a matching request fail; request 0 stands for mmap
struct Fault
{
  IoctlRequest request;
  int error;
  uint32_t remaining;
};

struct Format
{
  uint32_t fourcc;
  char const * description;
  uint32_t bytes_per_pixel;
};

struct FrameSize
{
  uint32_t width;
  uint32_t height;
};

Format const kFormats[] = {
  {V4L2_PIX_FMT_YUYV, "YUYV 4:2:2", 2},
  {V4L2_PIX_FMT_GREY, "8-bit Greyscale", 1},
};

FrameSize const kFrameSizes[] = {{640u, 480u}, {1280u, 720u}};

v4l2_fract const kFrameIntervals[] = {{1u, 30u}, {1u, 15u}};

std::vector<Control> const kControls = {
  {V4L2_CID_BRIGHTNESS, "Brightness", V4L2_CTRL_TYPE_INTEGER, -128, 127, 0, {}},
  {V4L2_CID_CONTRAST, "Contrast", V4L2_CTRL_TYPE_INTEGER, 0, 127, 32, {}},
  {V4L2_CID_AUTO_WHITE_BALANCE, "White Balance, Automatic", V4L2_CTRL_TYPE_BOOLEAN, 0, 1, 1, {}},
  {
    V4L2_CID_POWER_LINE_FREQUENCY, "Power Line Frequency", V4L2_CTRL_TYPE_MENU, 0, 3, 1,
    {{0, "Disabled"}, {1, "50 Hz"}, {2, "60 Hz"}, {3, "Automatic"}}
  },
};

v4l2_pix_format defaultFormat()
{
  auto format = v4l2_pix_format{};
  format.width = kFrameSizes[0].width;
  format.height = kFrameSizes[0].height;
  format.pixelformat = kFormats[0].fourcc;
  format.bytesperline = format.width * kFormats[0].bytes_per_pixel;
  format.sizeimage = format.bytesperline * format.height;
  format.field = V4L2_FIELD_NONE;
  format.colorspace = V4L2_COLORSPACE_SRGB;
  return format;
}

struct State
{
  std::chrono::nanoseconds frame_period{0};
  std::chrono::steady_clock::time_point next_frame;
  uint32_t buffer_limit{kBufferCount};
  int open_error{0};
  /// Descriptor of the open device, or -1
  int descriptor{-1};
  bool streaming{false};
  uint32_t sequence{0};
  v4l2_pix_format format{defaultFormat()};
  v4l2_fract time_per_frame{1, 30};
  std::vector<Buffer> buffers;
  std::map<uint32_t, int32_t> values;
  std::vector<Fault> faults;

  Stats counters{};
  std::map<unsigned char *, size_t> mappings;
};

std::mutex g_mutex;
State g_state;

size_t pageSize()
{
  static size_t const size = static_cast<size_t>(sysconf(_SC_PAGESIZE));
  return size;
}

size_t alignUp(size_t value, size_t alignment)
{
  return (value + alignment - 1) / alignment * alignment;
}

template<typename T, size_t N>
constexpr size_t countOf(T const (&)[N])
{
  return N;
}

template<typename T, size_t N>
void copyName(T (& destination)[N], char const * name)
{
  snprintf(reinterpret_cast<char *>(destination), N * sizeof(T), "%s", name);
}

Format const * findFormat(uint32_t fourcc)
{
  auto const format = std::find_if(
    std::begin(kFormats), std::end(kFormats),
    [fourcc](Format const & f) {return f.fourcc == fourcc;});
  return format == std::end(kFormats) ? nullptr : format;
}

Control const * findControl(uint32_t id)
{
  auto const control = std::find_if(
    kControls.begin(), kControls.end(),
    [id](Control const & c) {return c.id == id;});
  return control == kControls.end() ? nullptr : &*control;
}

/// The error number of the fault that applies to this call, or 0
int takeFault(IoctlRequest request)
{
  for (auto fault = g_state.faults.begin(); fault != g_state.faults.end(); ++fault) {
    if (fault->request == request && --fault->remaining == 0) {
      auto const error = fault->error;
      g_state.faults.erase(fault);
      return error;
    }
  }
  return 0;
}

// The emulation functions return 0 on success and the negated error number on failure

int queryCapability(void * arg)
{
  auto caps = static_cast<v4l2_capability *>(arg);
  *caps = v4l2_capability{};
  copyName(caps->driver, "fake_v4l2");
  copyName(caps->card, "Fake V4L2 Camera");
  copyName(caps->bus_info, "platform:fake_v4l2");
  caps->version = 0x00060100;
  caps->capabilities = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_READWRITE | V4L2_CAP_STREAMING |
    V4L2_CAP_DEVICE_CAPS;
  caps->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_READWRITE | V4L2_CAP_STREAMING;
  return 0;
}

int getFormat(State const & state, void * arg)
{
  auto format = static_cast<v4l2_format *>(arg);
  if (format->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) {
    return -EINVAL;
  }
  format->fmt.pix = state.format;
  return 0;
}

int setFormat(State & state, void * arg)
{
  auto format = static_cast<v4l2_format *>(arg);
  if (format->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) {
    return -EINVAL;
  }
  auto const supported = findFormat(format->fmt.pix.pixelformat);
  if (supported == nullptr) {
    return -EINVAL;
  }

  // Adjust to the smallest listed size that is at least as large, or to the largest one
  auto const & requested = format->fmt.pix;
  auto const is_large_enough = [&requested](FrameSize const & size) {
      return size.width >= requested.width && size.height >= requested.height;
    };
  auto const size = std::find_if(std::begin(kFrameSizes), std::end(kFrameSizes), is_large_enough);
  auto const index = size == std::end(kFrameSizes) ? countOf(kFrameSizes) - 1 :
    static_cast<size_t>(size - std::begin(kFrameSizes));
  auto const & chosen = kFrameSizes[index];

  auto & pix = format->fmt.pix;
  pix = v4l2_pix_format{};
  pix.width = chosen.width;
  pix.height = chosen.height;
  pix.pixelformat = supported->fourcc;
  pix.bytesperline = pix.width * supported->bytes_per_pixel;
  pix.sizeimage = pix.bytesperline * pix.height;
  pix.field = V4L2_FIELD_NONE;
  pix.colorspace = V4L2_COLORSPACE_SRGB;
  state.format = pix;
  return 0;
}

int getStreamParameters(State const & state, void * arg)
{
  auto parm = static_cast<v4l2_streamparm *>(arg);
  if (parm->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) {
    return -EINVAL;
  }
  *parm = v4l2_streamparm{};
  parm->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  parm->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
  parm->parm.capture.timeperframe = state.time_per_frame;
  parm->parm.capture.readbuffers = kBufferCount;
  return 0;
}

int setStreamParameters(State & state, void * arg)
{
  auto parm = static_cast<v4l2_streamparm *>(arg);
  if (parm->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) {
    return -EINVAL;
  }
  auto const time_per_frame = parm->parm.capture.timeperframe;
  if (time_per_frame.numerator == 0 || time_per_frame.denominator == 0) {
    return -EINVAL;
  }
  state.time_per_frame = time_per_frame;
  return getStreamParameters(state, arg);
}

int enumerateFormat(void * arg)
{
  auto desc = static_cast<v4l2_fmtdesc *>(arg);
  auto const index = desc->index;
  if (desc->type != V4L2_BUF_TYPE_VIDEO_CAPTURE || index >= countOf(kFormats)) {
    return -EINVAL;
  }
  *desc = v4l2_fmtdesc{};
  desc->index = index;
  desc->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  desc->flags = 0;
  copyName(desc->description, kFormats[index].description);
  desc->pixelformat = kFormats[index].fourcc;
  return 0;
}

int enumerateFrameSize(void * arg)
{
  auto size = static_cast<v4l2_frmsizeenum *>(arg);
  auto const index = size->index;
  auto const pixel_format = size->pixel_format;
  if (findFormat(pixel_format) == nullptr || index >= countOf(kFrameSizes)) {
    return -EINVAL;
  }
  *size = v4l2_frmsizeenum{};
  size->index = index;
  size->pixel_format = pixel_format;
  size->type = V4L2_FRMSIZE_TYPE_DISCRETE;
  size->discrete.width = kFrameSizes[index].width;
  size->discrete.height = kFrameSizes[index].height;
  return 0;
}

int enumerateFrameInterval(void * arg)
{
  auto interval = static_cast<v4l2_frmivalenum *>(arg);
  auto const index = interval->index;
  auto const pixel_format = interval->pixel_format;
  auto const width = interval->width;
  auto const height = interval->height;
  if (findFormat(pixel_format) == nullptr || index >= countOf(kFrameIntervals)) {
    return -EINVAL;
  }
  *interval = v4l2_frmivalenum{};
  interval->index = index;
  interval->pixel_format = pixel_format;
  interval->width = width;
  interval->height = height;
  interval->type = V4L2_FRMIVAL_TYPE_DISCRETE;
  interval->discrete = kFrameIntervals[index];
  return 0;
}

int queryControl(void * arg)
{
  auto query = static_cast<v4l2_query_ext_ctrl *>(arg);
  auto const id = query->id & static_cast<uint32_t>(V4L2_CTRL_ID_MASK);
  auto const next = (query->id & V4L2_CTRL_FLAG_NEXT_CTRL) != 0;

  auto const control = std::find_if(
    kControls.begin(), kControls.end(),
    [id, next](Control const & c) {return next ? c.id > id : c.id == id;});
  if (control == kControls.end()) {
    return -EINVAL;
  }

  *query = v4l2_query_ext_ctrl{};
  query->id = control->id;
  copyName(query->name, control->name);
  query->type = control->type;
  query->flags = 0;
  query->minimum = control->minimum;
  query->maximum = control->maximum;
  query->step = 1;
  query->default_value = control->default_value;
  return 0;
}

int queryMenu(void * arg)
{
  auto query = static_cast<v4l2_querymenu *>(arg);
  auto const control = findControl(static_cast<uint32_t>(query->id));
  if (control == nullptr || control->type != V4L2_CTRL_TYPE_MENU) {
    return -EINVAL;
  }
  auto const item = std::find_if(
    control->menu.begin(), control->menu.end(),
    [query](std::pair<int32_t, char const *> const & entry) {
      return entry.first == static_cast<int32_t>(query->index);
    });
  if (item == control->menu.end()) {
    return -EINVAL;
  }
  *query = v4l2_querymenu{};
  query->id = control->id;
  // v4l2_querymenu is packed, so its fields cannot be passed to copyName()
  snprintf(reinterpret_cast<char *>(query->name), sizeof(query->name), "%s", item->second);
  return 0;
}

int getControl(State const & state, void * arg)
{
  auto ctrl = static_cast<v4l2_control *>(arg);
  auto const control = findControl(ctrl->id);
  if (control == nullptr) {
    return -EINVAL;
  }
  auto const value = state.values.find(ctrl->id);
  ctrl->value = static_cast<int32_t>(
    value == state.values.end() ? control->default_value : value->second);
  return 0;
}

int setControl(State & state, void * arg)
{
  auto ctrl = static_cast<v4l2_control *>(arg);
  auto const control = findControl(ctrl->id);
  if (control == nullptr) {
    return -EINVAL;
  }
  auto value = ctrl->value;
  if (control->type == V4L2_CTRL_TYPE_BOOLEAN) {
    value = value ? 1 : 0;
  } else if (value < control->minimum || value > control->maximum) {
    return -ERANGE;
  }
  state.values[ctrl->id] = value;
  return 0;
}

int requestBuffers(State & state, void * arg)
{
  auto req = static_cast<v4l2_requestbuffers *>(arg);
  if (req->type != V4L2_BUF_TYPE_VIDEO_CAPTURE || req->memory != V4L2_MEMORY_MMAP) {
    return -EINVAL;
  }
  if (req->count == 0) {
    state.buffers.clear();
    ++state.counters.reqbufs_release_count;
    return 0;
  }
  if (state.streaming) {
    return -EBUSY;
  }

  // Buffers that are still mapped keep their memory until they are unmapped
  state.buffers.clear();
  auto const length = alignUp(state.format.sizeimage, pageSize());
  auto const count = std::min(req->count, state.buffer_limit);
  for (uint32_t i = 0; i < count; ++i) {
    state.buffers.push_back(
      Buffer{length, static_cast<off_t>(i) * static_cast<off_t>(length), false});
  }
  req->count = static_cast<uint32_t>(state.buffers.size());
  ++state.counters.reqbufs_count;
  return 0;
}

Buffer * findBuffer(State & state, uint32_t index)
{
  if (index >= state.buffers.size()) {
    return nullptr;
  }
  return &state.buffers[index];
}

bool isCaptureBuffer(v4l2_buffer const * buf)
{
  return buf->type == V4L2_BUF_TYPE_VIDEO_CAPTURE && buf->memory == V4L2_MEMORY_MMAP;
}

int queryBuffer(State & state, void * arg)
{
  auto buf = static_cast<v4l2_buffer *>(arg);
  auto const buffer = findBuffer(state, buf->index);
  if (buffer == nullptr || !isCaptureBuffer(buf)) {
    return -EINVAL;
  }
  buf->length = static_cast<uint32_t>(buffer->length);
  buf->m.offset = static_cast<uint32_t>(buffer->offset);
  buf->bytesused = 0;
  buf->flags = buffer->queued ? V4L2_BUF_FLAG_QUEUED : 0;
  return 0;
}

int queueBuffer(State & state, void * arg)
{
  auto buf = static_cast<v4l2_buffer *>(arg);
  auto const buffer = findBuffer(state, buf->index);
  if (buffer == nullptr || buffer->queued || !isCaptureBuffer(buf)) {
    return -EINVAL;
  }
  buffer->queued = true;
  buf->flags |= V4L2_BUF_FLAG_QUEUED;
  return 0;
}

int dequeueBuffer(State & state, void * arg)
{
  auto buf = static_cast<v4l2_buffer *>(arg);
  if (!isCaptureBuffer(buf)) {
    return -EINVAL;
  }
  if (!state.streaming) {
    return -EIO;
  }
  auto const buffer = std::find_if(
    state.buffers.begin(), state.buffers.end(), [](Buffer const & b) {return b.queued;});
  if (buffer == state.buffers.end()) {
    return -EAGAIN;
  }
  buffer->queued = false;

  *buf = v4l2_buffer{};
  buf->index = static_cast<uint32_t>(buffer - state.buffers.begin());
  buf->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buf->memory = V4L2_MEMORY_MMAP;
  buf->bytesused = state.format.sizeimage;
  buf->sequence = state.sequence++;
  buf->length = static_cast<uint32_t>(buffer->length);
  buf->m.offset = static_cast<uint32_t>(buffer->offset);

  timespec now{};
  clock_gettime(CLOCK_MONOTONIC, &now);
  buf->timestamp.tv_sec = now.tv_sec;
  buf->timestamp.tv_usec = now.tv_nsec / 1000;

  auto const steady_now = std::chrono::steady_clock::now();
  if (state.frame_period.count() > 0) {
    state.next_frame = std::max(state.next_frame + state.frame_period, steady_now);
  }
  ++state.counters.dequeued_count;
  return 0;
}

int startStreaming(State & state, void * arg)
{
  auto const type = *static_cast<unsigned *>(arg);
  if (type != V4L2_BUF_TYPE_VIDEO_CAPTURE) {
    return -EINVAL;
  }
  if (state.buffers.empty()) {
    return -EINVAL;
  }
  state.streaming = true;
  ++state.counters.streamon_count;
  return 0;
}

int stopStreaming(State & state, void * arg)
{
  auto const type = *static_cast<unsigned *>(arg);
  if (type != V4L2_BUF_TYPE_VIDEO_CAPTURE) {
    return -EINVAL;
  }
  // Like videobuf2, this also succeeds when not streaming, and hands all buffers back
  state.streaming = false;
  for (auto & buffer : state.buffers) {
    buffer.queued = false;
  }
  ++state.counters.streamoff_count;
  return 0;
}

int emulate(IoctlRequest request, State & state, void * arg)
{
  switch (request) {
    case VIDIOC_QUERYCAP: return queryCapability(arg);
    case VIDIOC_G_FMT: return getFormat(state, arg);
    case VIDIOC_S_FMT: return setFormat(state, arg);
    case VIDIOC_G_PARM: return getStreamParameters(state, arg);
    case VIDIOC_S_PARM: return setStreamParameters(state, arg);
    case VIDIOC_ENUM_FMT: return enumerateFormat(arg);
    case VIDIOC_ENUM_FRAMESIZES: return enumerateFrameSize(arg);
    case VIDIOC_ENUM_FRAMEINTERVALS: return enumerateFrameInterval(arg);
    case VIDIOC_QUERY_EXT_CTRL: return queryControl(arg);
    case VIDIOC_QUERYMENU: return queryMenu(arg);
    case VIDIOC_G_CTRL: return getControl(state, arg);
    case VIDIOC_S_CTRL: return setControl(state, arg);
    case VIDIOC_REQBUFS: return requestBuffers(state, arg);
    case VIDIOC_QUERYBUF: return queryBuffer(state, arg);
    case VIDIOC_QBUF: return queueBuffer(state, arg);
    case VIDIOC_DQBUF: return dequeueBuffer(state, arg);
    case VIDIOC_STREAMON: return startStreaming(state, arg);
    case VIDIOC_STREAMOFF: return stopStreaming(state, arg);
    default: return -ENOTTY;
  }
}

/// Returns whether the call refers to the fake device
bool isDeviceCall(int fd)
{
  return fd >= 0 && fd == g_state.descriptor;
}

int openDevice(char const * path, int flags, mode_t mode)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  if (std::strcmp(path, kDevicePath) != 0) {
    return __real_open(path, flags, mode);
  }
  if (g_state.open_error != 0) {
    errno = g_state.open_error;
    return -1;
  }
  // Any descriptor will do, as the ioctls on it are emulated
  int const descriptor = __real_open("/dev/null", O_RDWR | O_CLOEXEC);
  if (descriptor >= 0) {
    g_state.descriptor = descriptor;
    ++g_state.counters.open_count;
  }
  return descriptor;
}

/// Waits for the next frame when a frame period is set; called without holding the lock
void waitForFrame(int fd)
{
  std::chrono::steady_clock::time_point due;
  {
    std::lock_guard<std::mutex> lock(g_mutex);
    auto const queued = std::any_of(
      g_state.buffers.begin(), g_state.buffers.end(), [](Buffer const & b) {return b.queued;});
    if (g_state.frame_period.count() <= 0 || !g_state.streaming || !queued || !isDeviceCall(fd)) {
      return;
    }
    due = g_state.next_frame;
  }
  std::this_thread::sleep_until(due);
}
}  // namespace

void setFramePeriod(std::chrono::nanoseconds period)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  g_state.frame_period = period;
  g_state.next_frame = std::chrono::steady_clock::now();
}

void setBufferLimit(uint32_t limit)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  g_state.buffer_limit = std::min(limit, kBufferCount);
}

void failOpen(int error)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  g_state.open_error = error;
}

void failNext(IoctlRequest request, int error, uint32_t nth)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  g_state.faults.push_back(Fault{request, error, std::max(nth, 1u)});
}

void failNextMmap(int error, uint32_t nth)
{
  failNext(0, error, nth);
}

Stats stats()
{
  std::lock_guard<std::mutex> lock(g_mutex);
  auto counters = g_state.counters;
  counters.mapped_count = static_cast<int>(g_state.mappings.size());
  return counters;
}

uint32_t allocatedBufferCount()
{
  std::lock_guard<std::mutex> lock(g_mutex);
  return static_cast<uint32_t>(g_state.buffers.size());
}

bool isStreaming()
{
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_state.streaming;
}

void reset()
{
  std::lock_guard<std::mutex> lock(g_mutex);
  g_state = State{};
}

int openDescriptorCount()
{
  DIR * const directory = opendir("/proc/self/fd");
  if (directory == nullptr) {
    return -1;
  }
  int count = 0;
  while (readdir(directory) != nullptr) {
    ++count;
  }
  closedir(directory);
  return count;
}

extern "C" {
int __wrap_open(char const * path, int flags, ...)
{
  va_list args;
  va_start(args, flags);
  auto const mode = (flags & O_CREAT) != 0 ? static_cast<mode_t>(va_arg(args, int)) : mode_t{0};
  va_end(args);
  return openDevice(path, flags, mode);
}

int __wrap___open_2(char const * path, int flags)
{
  return openDevice(path, flags, 0);
}

int __wrap_close(int fd)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  if (isDeviceCall(fd)) {
    g_state.descriptor = -1;
    ++g_state.counters.close_count;
  }
  // Closing a descriptor a second time would close whatever was opened in its place meanwhile
  if (fcntl(fd, F_GETFD) == -1 && errno == EBADF) {
    ++g_state.counters.double_close_count;
    return -1;
  }
  return __real_close(fd);
}

int __wrap_ioctl(int fd, IoctlRequest request, ...)
{
  va_list args;
  va_start(args, request);
  auto arg = va_arg(args, void *);
  va_end(args);

  if (request == VIDIOC_DQBUF) {
    waitForFrame(fd);
  }

  std::lock_guard<std::mutex> lock(g_mutex);
  if (!isDeviceCall(fd)) {
    return __real_ioctl(fd, request, arg);
  }

  auto const fault = takeFault(request);
  if (fault != 0) {
    errno = fault;
    return -1;
  }
  auto const result = emulate(request, g_state, arg);
  if (result < 0) {
    errno = -result;
    return -1;
  }
  return 0;
}

void * __wrap_mmap(
  void * address, size_t length, int protection, int flags, int fd, off_t offset)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  if (!isDeviceCall(fd)) {
    return __real_mmap(address, length, protection, flags, fd, offset);
  }

  ++g_state.counters.mmap_count;
  auto const fault = takeFault(0);
  auto const buffer = std::find_if(
    g_state.buffers.begin(), g_state.buffers.end(),
    [offset](Buffer const & b) {return b.offset == offset;});
  if (fault != 0 || buffer == g_state.buffers.end()) {
    errno = fault != 0 ? fault : EINVAL;
    return MAP_FAILED;
  }

  // A guard page behind the buffer makes reads past its end fault instead of returning whatever
  // happens to be mapped next to it
  auto const mapped = static_cast<unsigned char *>(__real_mmap(
      nullptr, length + pageSize(), PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
  if (mapped == MAP_FAILED) {
    return MAP_FAILED;
  }
  mprotect(mapped + length, pageSize(), PROT_NONE);
  g_state.mappings[mapped] = length;
  return mapped;
}

int __wrap_munmap(void * address, size_t length)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  auto const mapping = g_state.mappings.find(static_cast<unsigned char *>(address));
  if (mapping == g_state.mappings.end()) {
    ++g_state.counters.invalid_munmap_count;
    return __real_munmap(address, length);
  }
  if (mapping->second != length) {
    ++g_state.counters.invalid_munmap_count;
  }
  __real_munmap(address, mapping->second + pageSize());
  g_state.mappings.erase(mapping);
  ++g_state.counters.munmap_count;
  return 0;
}
}  // extern "C"
}  // namespace fake_v4l2
