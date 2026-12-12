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

#include <gtest/gtest.h>
#include <linux/videodev2.h>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cstdint>
#include <cstring>
#include <vector>

#include "v4l2_camera/frame_pipeline.hpp"

using v4l2_camera::ColorConversion;
using v4l2_camera::FramePipeline;
using v4l2_camera::JpegSource;
using v4l2_camera::PipelineConfig;
using v4l2_camera::RawFrame;
using v4l2_camera::ResizeSpec;

namespace
{
// Random YUV 4:2:2 with padded rows (step > width * 2) to exercise stride handling
struct TestFrame
{
  std::vector<uint8_t> buf;
  RawFrame frame;
  TestFrame(uint32_t w, uint32_t h, uint32_t fourcc, uint32_t pad = 64)
  {
    const uint32_t step = w * 2 + pad;
    buf.resize(static_cast<size_t>(step) * h);
    cv::Mat m(1, static_cast<int>(buf.size()), CV_8UC1, buf.data());
    cv::RNG(7).fill(m, cv::RNG::UNIFORM, 0, 256);
    frame = RawFrame{buf.data(), w, h, step, fourcc};
  }
};

double psnr(cv::Mat const & a, cv::Mat const & b) {return cv::PSNR(a, b);}
}  // namespace

class LegacyParity : public ::testing::TestWithParam<uint32_t> {};

TEST_P(LegacyParity, RawRgbIsBitExactWithOriginalConversion)
{
  TestFrame t(320, 240, GetParam());
  std::vector<uint8_t> ref(320 * 240 * 3);
  v4l2_camera::legacyYuv422ToRgbReference(t.frame, ref.data(), 320 * 3);

  PipelineConfig c;
  c.publish_jpeg = false;
  c.color_conversion = ColorConversion::LEGACY;
  FramePipeline p(c);
  auto out = p.process(t.frame);
  ASSERT_TRUE(out.raw);
  EXPECT_EQ(out.raw->encoding, "rgb8");
  EXPECT_EQ(out.raw->step, 320u * 3);
  EXPECT_EQ(out.raw->data, ref);
}

TEST_P(LegacyParity, Bgr8IsChannelSwappedRgb8)
{
  TestFrame t(64, 32, GetParam());
  PipelineConfig c;
  c.publish_jpeg = false;
  FramePipeline rgb(c);
  c.raw_encoding = "bgr8";
  FramePipeline bgr(c);
  auto a = rgb.process(t.frame);
  auto b = bgr.process(t.frame);
  cv::Mat ma(32, 64, CV_8UC3, a.raw->data.data()), mb(32, 64, CV_8UC3, b.raw->data.data());
  cv::Mat swapped;
  cv::cvtColor(ma, swapped, cv::COLOR_RGB2BGR);
  EXPECT_EQ(cv::norm(swapped, mb, cv::NORM_INF), 0.0);
}

INSTANTIATE_TEST_SUITE_P(
  Formats, LegacyParity, ::testing::Values(V4L2_PIX_FMT_UYVY, V4L2_PIX_FMT_YUYV));

TEST(FramePipeline, PassthroughRemovesRowPadding)
{
  TestFrame t(32, 8, V4L2_PIX_FMT_UYVY);
  PipelineConfig c;
  c.publish_jpeg = false;
  c.raw_encoding = "yuv422";
  FramePipeline p(c);
  auto out = p.process(t.frame);
  ASSERT_EQ(out.raw->step, 64u);
  for (uint32_t y = 0; y < 8; ++y) {
    EXPECT_EQ(0, std::memcmp(out.raw->data.data() + y * 64, t.buf.data() + y * t.frame.step, 64));
  }
}

TEST(FramePipeline, JpegDecodesCloseToRawForBothSources)
{
  // Smooth image so JPEG error is small and comparable
  const int w = 256, h = 128;
  std::vector<uint8_t> uyvy(w * h * 2);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; x += 2) {
      uint8_t * d = &uyvy[(y * w + x) * 2];
      d[0] = static_cast<uint8_t>(128 + (x - w / 2) / 4);
      d[1] = static_cast<uint8_t>(16 + x * 200 / w);
      d[2] = static_cast<uint8_t>(128 + (y - h / 2) / 2);
      d[3] = static_cast<uint8_t>(16 + (x + 1) * 200 / w);
    }
  }
  RawFrame f{uyvy.data(), w, h, w * 2, V4L2_PIX_FMT_UYVY};

  // RGB source: the JPEG must decode back to the published raw image
  {
    PipelineConfig c;
    c.jpeg_source = JpegSource::RGB;
    FramePipeline p(c);
    auto out = p.process(f);
    ASSERT_TRUE(out.jpeg);
    EXPECT_EQ(out.jpeg->format, "rgb8; jpeg compressed bgr8");
    cv::Mat dec = cv::imdecode(out.jpeg->data, cv::IMREAD_COLOR);
    ASSERT_EQ(dec.size(), cv::Size(w, h));
    cv::Mat raw_rgb(h, w, CV_8UC3, out.raw->data.data()), raw_bgr;
    cv::cvtColor(raw_rgb, raw_bgr, cv::COLOR_RGB2BGR);
    EXPECT_GT(psnr(dec, raw_bgr), 35.0);
  }

  // YUV source: the camera YUV is stored as-is, so a decoder interprets it as full-range
  // JFIF YCbCr. Reference: the same YUV converted with the (full-range) YCrCb transform.
  {
    PipelineConfig c;
    c.jpeg_source = JpegSource::YUV;
    c.publish_raw = false;
    FramePipeline p(c);
    auto out = p.process(f);
    ASSERT_TRUE(out.jpeg);
    cv::Mat dec = cv::imdecode(out.jpeg->data, cv::IMREAD_COLOR);
    ASSERT_EQ(dec.size(), cv::Size(w, h));
    cv::Mat ycrcb(h, w, CV_8UC3), ref;
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        const uint8_t * m = &uyvy[(y * w + (x & ~1)) * 2];
        ycrcb.at<cv::Vec3b>(y, x) = cv::Vec3b(m[(x & 1) ? 3 : 1], m[2], m[0]);
      }
    }
    cv::cvtColor(ycrcb, ref, cv::COLOR_YCrCb2BGR);
    EXPECT_GT(psnr(dec, ref), 35.0);
  }
}

TEST(FramePipeline, ResizedOutputsMatchResizeOfRaw)
{
  TestFrame t(640, 480, V4L2_PIX_FMT_UYVY);
  PipelineConfig c;
  c.publish_jpeg = false;
  ResizeSpec cd;
  cd.name = "cd"; cd.width = 320; cd.height = 180; cd.encoding = "bgr8";
  cd.interpolation = cv::INTER_AREA;
  ResizeSpec crop;
  crop.name = "crop"; crop.width = 100; crop.height = 50;  // default: INTER_LINEAR
  crop.crop_x = 40; crop.crop_y = 60; crop.crop_w = 400; crop.crop_h = 200;
  c.resized = {cd, crop};
  FramePipeline p(c);

  size_t early = 0;
  auto out = p.process(t.frame, [&](v4l2_camera::PipelineOutputs & o) {early = o.resized.size();});
  EXPECT_EQ(early, 2u);  // published before JPEG/raw finalisation
  ASSERT_EQ(out.resized.size(), 2u);

  cv::Mat raw(480, 640, CV_8UC3, out.raw->data.data());
  cv::Mat expect;
  cv::resize(raw, expect, cv::Size(320, 180), 0, 0, cv::INTER_AREA);
  cv::cvtColor(expect, expect, cv::COLOR_RGB2BGR);
  cv::Mat got(180, 320, CV_8UC3, out.resized[0]->data.data());
  EXPECT_EQ(out.resized[0]->encoding, "bgr8");
  EXPECT_EQ(cv::norm(expect, got, cv::NORM_INF), 0.0);

  cv::resize(raw(cv::Rect(40, 60, 400, 200)), expect, cv::Size(100, 50), 0, 0, cv::INTER_LINEAR);
  cv::Mat got2(50, 100, CV_8UC3, out.resized[1]->data.data());
  EXPECT_EQ(cv::norm(expect, got2, cv::NORM_INF), 0.0);
}

TEST(FramePipeline, NoRawStillProducesJpegAndResized)
{
  TestFrame t(320, 240, V4L2_PIX_FMT_YUYV);
  PipelineConfig c;
  c.publish_raw = false;
  c.jpeg_source = JpegSource::YUV;
  ResizeSpec s;
  s.name = "s"; s.width = 64; s.height = 48;
  c.resized = {s};
  FramePipeline p(c);
  auto out = p.process(t.frame);
  EXPECT_FALSE(out.raw);
  ASSERT_TRUE(out.jpeg);
  EXPECT_FALSE(cv::imdecode(out.jpeg->data, cv::IMREAD_COLOR).empty());
  ASSERT_EQ(out.resized.size(), 1u);
  EXPECT_EQ(out.resized[0]->data.size(), 64u * 48 * 3);
}

TEST(FramePipeline, ScaleCameraInfo)
{
  sensor_msgs::msg::CameraInfo ci;
  ci.width = 1920;
  ci.height = 1280;
  ci.k = {1000, 0, 960, 0, 1000, 640, 0, 0, 1};
  ci.p = {1000, 0, 960, 0, 0, 1000, 640, 0, 0, 0, 1, 0};
  ci.d = {0.1, -0.05, 0, 0, 0};

  ResizeSpec s;
  s.width = 640; s.height = 360;
  auto r = FramePipeline::scaleCameraInfo(ci, 1920, 1280, s);
  EXPECT_EQ(r.width, 640u);
  EXPECT_EQ(r.height, 360u);
  EXPECT_DOUBLE_EQ(r.k[0], 1000.0 / 3);
  EXPECT_DOUBLE_EQ(r.k[2], 320.0);
  EXPECT_DOUBLE_EQ(r.k[4], 1000.0 * 360 / 1280);
  EXPECT_DOUBLE_EQ(r.k[5], 180.0);
  EXPECT_EQ(r.d, ci.d);

  // Crop 1920x960 band starting at y=160, then resize to 640x320
  s.height = 320; s.crop_x = 0; s.crop_y = 160; s.crop_w = 1920; s.crop_h = 960;
  r = FramePipeline::scaleCameraInfo(ci, 1920, 1280, s);
  EXPECT_DOUBLE_EQ(r.k[5], (640.0 - 160) / 3);
  EXPECT_DOUBLE_EQ(r.p[6], (640.0 - 160) / 3);
}
