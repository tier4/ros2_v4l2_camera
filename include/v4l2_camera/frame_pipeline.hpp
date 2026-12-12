// Copyright 2026 TIER IV, Inc.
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

#ifndef V4L2_CAMERA__FRAME_PIPELINE_HPP_
#define V4L2_CAMERA__FRAME_PIPELINE_HPP_

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace v4l2_camera
{

/// A captured frame in driver memory (e.g. an mmap'ed V4L2 buffer). Not owned.
struct RawFrame
{
  const uint8_t * data{nullptr};
  uint32_t width{0};
  uint32_t height{0};
  uint32_t step{0};
  uint32_t fourcc{0};  // V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_UYVY or V4L2_PIX_FMT_GREY
};

enum class ColorConversion
{
  LEGACY,  // bit-exact with the original V4L2Camera::convert() coefficients
  BT601,   // OpenCV cvtColor (ITU-R BT.601)
};

enum class JpegSource
{
  RGB,  // encode the converted RGB image: same colours as the legacy image_transport path
  YUV,  // encode the camera's native YUV directly: no colour conversion, fastest
};

/// One additional, resized raw output (e.g. a DNN input stream)
struct ResizeSpec
{
  std::string name;
  std::string topic;            // relative topic name for the image; camera_info is next to it
  uint32_t width{0};
  uint32_t height{0};
  std::string encoding{"rgb8"};  // rgb8 | bgr8 | mono8
  int interpolation{1};          // cv::InterpolationFlags, default cv::INTER_LINEAR
  // Region of the full-resolution image to resize, {x, y, w, h}. w == 0 or h == 0: full image.
  int crop_x{0}, crop_y{0}, crop_w{0}, crop_h{0};
};

struct PipelineConfig
{
  bool publish_raw{true};
  std::string raw_encoding{"rgb8"};  // rgb8 | bgr8 | mono8 | yuv422 | yuv422_yuy2 (passthrough)
  ColorConversion color_conversion{ColorConversion::LEGACY};

  bool publish_jpeg{true};
  int jpeg_quality{95};
  JpegSource jpeg_source{JpegSource::RGB};
  bool jpeg_subsampling_422{false};  // false: 4:2:0 (same as OpenCV/libjpeg default)

  std::vector<ResizeSpec> resized;
};

struct PipelineOutputs
{
  sensor_msgs::msg::Image::UniquePtr raw;
  sensor_msgs::msg::CompressedImage::UniquePtr jpeg;
  std::vector<sensor_msgs::msg::Image::UniquePtr> resized;  // same order as PipelineConfig::resized
};

/** Converts one captured frame into all configured output messages.
 *
 * Everything is produced straight from the captured buffer:
 *  - no intermediate copy of the raw YUV frame,
 *  - the full-resolution RGB conversion is done at most once and shared by all outputs,
 *  - JPEG is encoded in-process with libjpeg-turbo (no image_transport / cv_bridge round trip),
 *  - resized DNN inputs are made from the raw frame, never by decoding the JPEG again.
 */
class FramePipeline
{
public:
  explicit FramePipeline(PipelineConfig config);
  ~FramePipeline();

  FramePipeline(FramePipeline const &) = delete;
  FramePipeline & operator=(FramePipeline const &) = delete;

  /** Produce all outputs for one frame. Header (stamp, frame_id) is left empty.
   *
   * on_resized_ready (optional) is called as soon as the resized outputs exist, before the raw
   * output is finished and before JPEG encoding, so latency-critical DNN inputs can be published
   * first. It may move messages out of outputs.resized.
   */
  PipelineOutputs process(
    RawFrame const & frame,
    std::function<void(PipelineOutputs &)> const & on_resized_ready = {});

  PipelineConfig const & config() const {return config_;}

  /// Camera info for a resized output, derived from the full-resolution camera info.
  static sensor_msgs::msg::CameraInfo scaleCameraInfo(
    sensor_msgs::msg::CameraInfo const & full, uint32_t full_width, uint32_t full_height,
    ResizeSpec const & spec);

  /// The ROS image encoding of a V4L2 fourcc, or "" if unsupported.
  static std::string encodingOf(uint32_t fourcc);

private:
  struct Impl;
  PipelineConfig config_;
  std::unique_ptr<Impl> impl_;
};

/// Reference (single-threaded) implementation of the legacy YUV422 -> RGB conversion, for tests.
void legacyYuv422ToRgbReference(RawFrame const & frame, uint8_t * rgb, uint32_t rgb_step);

}  // namespace v4l2_camera

#endif  // V4L2_CAMERA__FRAME_PIPELINE_HPP_
