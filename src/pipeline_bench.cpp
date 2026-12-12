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

// Offline benchmark: per-frame processing cost of the legacy driver path vs the fast pipeline,
// on a synthetic camera frame. No camera or ROS graph needed.
//
//   ros2 run v4l2_camera v4l2_camera_pipeline_bench [width height frames threads fps]
//
// "legacy" reproduces what happens per frame in the original driver + image_transport:
//   copy V4L2 buffer -> scalar YUV->RGB -> copy for image_transport raw publish ->
//   RGB->BGR (cv_bridge) -> cv::imencode (compressed plugin)
// and for the CD stream additionally the external decompress + resize node:
//   cv::imdecode -> cv::resize

#include <linux/videodev2.h>
#include <sys/resource.h>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "v4l2_camera/frame_pipeline.hpp"

using v4l2_camera::FramePipeline;
using v4l2_camera::JpegSource;
using v4l2_camera::PipelineConfig;
using v4l2_camera::RawFrame;
using v4l2_camera::ResizeSpec;

namespace
{

std::vector<uint8_t> makeSyntheticUyvy(int w, int h)
{
  // Something JPEG-realistic: gradients, shapes, texture and sensor noise
  cv::Mat bgr(h, w, CV_8UC3);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      bgr.at<cv::Vec3b>(y, x) = cv::Vec3b(
        static_cast<uint8_t>(255 * x / w), static_cast<uint8_t>(255 * y / h),
        static_cast<uint8_t>(128 + 100 * std::sin(x * 0.02) * std::cos(y * 0.015)));
    }
  }
  cv::RNG rng(42);
  for (int i = 0; i < 300; ++i) {
    cv::rectangle(
      bgr, cv::Rect(rng.uniform(0, w), rng.uniform(0, h), rng.uniform(5, w / 8),
      rng.uniform(5, h / 8)), cv::Scalar(rng.uniform(0, 255), rng.uniform(0, 255),
      rng.uniform(0, 255)), rng.uniform(0, 2) ? -1 : 2);
  }
  cv::Mat noise(h, w, CV_8UC3);
  rng.fill(noise, cv::RNG::NORMAL, 0, 6);
  bgr += noise;

  std::vector<uint8_t> uyvy(static_cast<size_t>(w) * h * 2);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; x += 2) {
      auto yuv = [](cv::Vec3b p, int & Y, int & U, int & V) {
          const double b = p[0], g = p[1], r = p[2];
          Y = cv::saturate_cast<uint8_t>(0.299 * r + 0.587 * g + 0.114 * b);
          U = cv::saturate_cast<uint8_t>(-0.169 * r - 0.331 * g + 0.5 * b + 128);
          V = cv::saturate_cast<uint8_t>(0.5 * r - 0.419 * g - 0.081 * b + 128);
        };
      int y0, u0, v0, y1, u1, v1;
      yuv(bgr.at<cv::Vec3b>(y, x), y0, u0, v0);
      yuv(bgr.at<cv::Vec3b>(y, x + 1), y1, u1, v1);
      uint8_t * d = uyvy.data() + (static_cast<size_t>(y) * w + x) * 2;
      d[0] = static_cast<uint8_t>((u0 + u1) / 2);
      d[1] = static_cast<uint8_t>(y0);
      d[2] = static_cast<uint8_t>((v0 + v1) / 2);
      d[3] = static_cast<uint8_t>(y1);
    }
  }
  return uyvy;
}

double cpuSeconds()
{
  rusage ru{};
  getrusage(RUSAGE_SELF, &ru);
  return ru.ru_utime.tv_sec + ru.ru_stime.tv_sec +
         1e-6 * (ru.ru_utime.tv_usec + ru.ru_stime.tv_usec);
}

struct Result
{
  double wall_median_ms, wall_p95_ms, cpu_ms_per_frame;
};

Result run(int frames, std::function<void()> const & body)
{
  for (int i = 0; i < 5; ++i) {body();}  // warm up (allocations, thread pool)
  std::vector<double> wall;
  wall.reserve(frames);
  const double c0 = cpuSeconds();
  for (int i = 0; i < frames; ++i) {
    auto t0 = std::chrono::steady_clock::now();
    body();
    wall.push_back(
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
  }
  const double cpu = (cpuSeconds() - c0) * 1000.0 / frames;
  std::sort(wall.begin(), wall.end());
  return {wall[wall.size() / 2], wall[static_cast<size_t>(wall.size() * 0.95)], cpu};
}

void print(const char * name, Result const & r, double fps)
{
  std::printf(
    "  %-46s %8.2f %8.2f %10.2f %9.1f%%\n", name, r.wall_median_ms, r.wall_p95_ms,
    r.cpu_ms_per_frame, r.cpu_ms_per_frame * fps / 10.0);
}

}  // namespace

int main(int argc, char ** argv)
{
  const int w = argc > 1 ? std::atoi(argv[1]) : 1920;
  const int h = argc > 2 ? std::atoi(argv[2]) : 1280;
  const int frames = argc > 3 ? std::atoi(argv[3]) : 100;
  const int threads = argc > 4 ? std::atoi(argv[4]) : 1;
  const double fps = argc > 5 ? std::atof(argv[5]) : 10.0;
  cv::setNumThreads(threads);

  const auto uyvy = makeSyntheticUyvy(w, h);
  const RawFrame frame{uyvy.data(), static_cast<uint32_t>(w), static_cast<uint32_t>(h),
    static_cast<uint32_t>(w * 2), V4L2_PIX_FMT_UYVY};

  std::printf(
    "Frame %dx%d UYVY, %d frames, OpenCV threads=%d, CPU%% at %.0f fps (100%% = one core)\n",
    w, h, frames, cv::getNumThreads(), fps);
  std::printf(
    "  %-46s %8s %8s %10s %10s\n", "path", "med ms", "p95 ms", "CPU ms/fr", "CPU%");

  // ---------------- legacy ----------------
  std::vector<uint8_t> legacy_jpeg;
  auto legacy_jpeg_only = [&]() {
      auto cap = std::make_unique<sensor_msgs::msg::Image>();  // V4l2CameraDevice::capture()
      cap->data.resize(uyvy.size());
      std::copy(uyvy.begin(), uyvy.end(), cap->data.begin());
      auto rgb = std::make_unique<sensor_msgs::msg::Image>();  // V4L2Camera::convert()
      rgb->data.resize(static_cast<size_t>(w) * h * 3);
      RawFrame f2{cap->data.data(), frame.width, frame.height, frame.step, frame.fourcc};
      v4l2_camera::legacyYuv422ToRgbReference(f2, rgb->data.data(), w * 3);
      auto raw_copy = std::make_unique<sensor_msgs::msg::Image>(*rgb);  // publish(const &)
      cv::Mat rgb_mat(h, w, CV_8UC3, rgb->data.data());
      cv::Mat bgr;
      cv::cvtColor(rgb_mat, bgr, cv::COLOR_RGB2BGR);  // cv_bridge::toCvShare(msg, "bgr8")
      cv::imencode(".jpg", bgr, legacy_jpeg, {cv::IMWRITE_JPEG_QUALITY, 95});
      sensor_msgs::msg::CompressedImage c;
      c.data = legacy_jpeg;
    };
  auto legacy_cd = [&]() {
      legacy_jpeg_only();
      cv::Mat dec = cv::imdecode(legacy_jpeg, cv::IMREAD_COLOR);  // decompressor node
      cv::Mat small;
      cv::resize(dec, small, cv::Size(640, 360), 0, 0, cv::INTER_LINEAR);  // resize node
      sensor_msgs::msg::Image cd;
      cd.data.assign(small.datastart, small.dataend);
    };
  print("legacy: JPEG (+raw)", run(frames, legacy_jpeg_only), fps);
  print("legacy: JPEG (+raw) + CD via decode+resize", run(frames, legacy_cd), fps);

  // ---------------- fast pipeline ----------------
  auto make = [&](bool raw, bool jpeg, JpegSource src, bool cd, bool css) {
      PipelineConfig c;
      c.publish_raw = raw;
      c.publish_jpeg = jpeg;
      c.jpeg_source = src;
      if (cd) {
        ResizeSpec s;
        s.name = "cd"; s.width = 640; s.height = 360;
        c.resized.push_back(s);
      }
      if (css) {
        ResizeSpec s;
        s.name = "css"; s.width = 640; s.height = 320;
        c.resized.push_back(s);
      }
      return std::make_unique<FramePipeline>(c);
    };
  struct Case {const char * name; bool raw, jpeg; JpegSource src; bool cd, css;};
  const Case cases[] = {
    {"fast: JPEG(rgb) + raw", true, true, JpegSource::RGB, false, false},
    {"fast: JPEG(yuv) + raw", true, true, JpegSource::YUV, false, false},
    {"fast: JPEG(yuv) only", false, true, JpegSource::YUV, false, false},
    {"fast: JPEG(rgb) + raw + CD + CSS", true, true, JpegSource::RGB, true, true},
    {"fast: JPEG(yuv) + CD + CSS (DNN-input set)", false, true, JpegSource::YUV, true, true},
  };
  for (auto const & k : cases) {
    auto p = make(k.raw, k.jpeg, k.src, k.cd, k.css);
    print(k.name, run(frames, [&]() {p->process(frame);}), fps);
  }

  // JPEG size check (quality parity with the legacy path)
  auto p_rgb = make(false, true, JpegSource::RGB, false, false);
  auto p_yuv = make(false, true, JpegSource::YUV, false, false);
  std::printf(
    "\nJPEG size @q95: legacy %zu B, fast(rgb) %zu B, fast(yuv) %zu B\n", legacy_jpeg.size(),
    p_rgb->process(frame).jpeg->data.size(), p_yuv->process(frame).jpeg->data.size());
  return 0;
}
