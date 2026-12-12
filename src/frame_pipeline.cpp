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

#include "v4l2_camera/frame_pipeline.hpp"

#include <linux/videodev2.h>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <algorithm>
#include <array>
#include <functional>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifdef HAVE_TURBOJPEG
#include <turbojpeg.h>
#endif

namespace enc = sensor_msgs::image_encodings;

namespace v4l2_camera
{

namespace
{

// ---------------------------------------------------------------------------------------------
// Legacy colour conversion (same integer math as V4L2Camera::convert(), so output is bit-exact),
// but: reads straight from the capture buffer, computes the chroma terms once per pixel pair,
// uses a clip table instead of branches, and runs rows in parallel.
// ---------------------------------------------------------------------------------------------
struct ClipTable
{
  // Value range of y + chroma term is [-262, 514]
  static constexpr int kOffset = 512;
  std::array<uint8_t, 1536> t;
  ClipTable()
  {
    for (int i = 0; i < static_cast<int>(t.size()); ++i) {
      int v = i - kOffset;
      t[i] = static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
    }
  }
  inline uint8_t operator()(int v) const {return t[v + kOffset];}
};

const ClipTable & clip()
{
  static const ClipTable table;
  return table;
}

// y0_idx/u_idx/y1_idx/v_idx: byte positions inside one 4-byte macro-pixel
template<int Y0, int U, int Y1, int V, bool BGR>
inline void legacyRow(const uint8_t * src, uint8_t * dst, uint32_t width)
{
  const auto & c = clip();
  const uint32_t pairs = width / 2;
  for (uint32_t p = 0; p < pairs; ++p, src += 4, dst += 6) {
    const int u2 = static_cast<int>(src[U]) - 128;
    const int v2 = static_cast<int>(src[V]) - 128;
    const int rd = (v2 * 37221) >> 15;
    const int gd = ((u2 * 12975) + (v2 * 18949)) >> 15;
    const int bd = (u2 * 66883) >> 15;
    const int y0 = src[Y0];
    const int y1 = src[Y1];
    dst[BGR ? 2 : 0] = c(y0 + rd);
    dst[1] = c(y0 - gd);
    dst[BGR ? 0 : 2] = c(y0 + bd);
    dst[BGR ? 5 : 3] = c(y1 + rd);
    dst[4] = c(y1 - gd);
    dst[BGR ? 3 : 5] = c(y1 + bd);
  }
}

void legacyConvert(RawFrame const & f, uint8_t * dst, uint32_t dst_step, bool bgr)
{
  const bool yuyv = f.fourcc == V4L2_PIX_FMT_YUYV;
  cv::parallel_for_(
    cv::Range(0, static_cast<int>(f.height)),
    [&](cv::Range const & r) {
      for (int y = r.start; y < r.end; ++y) {
        const uint8_t * s = f.data + static_cast<size_t>(y) * f.step;
        uint8_t * d = dst + static_cast<size_t>(y) * dst_step;
        if (yuyv) {
          bgr ? legacyRow<0, 1, 2, 3, true>(s, d, f.width) :
          legacyRow<0, 1, 2, 3, false>(s, d, f.width);
        } else {
          bgr ? legacyRow<1, 0, 3, 2, true>(s, d, f.width) :
          legacyRow<1, 0, 3, 2, false>(s, d, f.width);
        }
      }
    });
}

}  // namespace

void legacyYuv422ToRgbReference(RawFrame const & f, uint8_t * rgb, uint32_t rgb_step)
{
  // Verbatim port of the original per-pixel loop, single threaded.
  auto clipv = [](int v) -> uint8_t {v = v < 0 ? 0 : v; return v > 255 ? 255 : v;};
  auto yuv2rgb = [&](int y, int u, int v, uint8_t * o) {
      const int u2 = u - 128;
      const int v2 = v - 128;
      o[0] = clipv(y + ((v2 * 37221) >> 15));
      o[1] = clipv(y - (((u2 * 12975) + (v2 * 18949)) >> 15));
      o[2] = clipv(y + ((u2 * 66883) >> 15));
    };
  const bool yuyv = f.fourcc == V4L2_PIX_FMT_YUYV;
  for (uint32_t row = 0; row < f.height; ++row) {
    const uint8_t * s = f.data + row * f.step;
    uint8_t * d = rgb + row * rgb_step;
    for (uint32_t i = 0; i < f.width * 2; i += 4, d += 6) {
      int y0, u, y1, v;
      if (yuyv) {
        y0 = s[i]; u = s[i + 1]; y1 = s[i + 2]; v = s[i + 3];
      } else {
        u = s[i]; y0 = s[i + 1]; v = s[i + 2]; y1 = s[i + 3];
      }
      yuv2rgb(y0, u, v, d);
      yuv2rgb(y1, u, v, d + 3);
    }
  }
}

// ---------------------------------------------------------------------------------------------

struct FramePipeline::Impl
{
  std::vector<uint8_t> rgb_scratch;
  std::vector<uint8_t> y_plane, u_plane, v_plane;
  cv::Mat resize_scratch;

#ifdef HAVE_TURBOJPEG
  tjhandle tj{nullptr};
  unsigned char * jpeg_buf{nullptr};
  unsigned long jpeg_capacity{0};  // NOLINT(runtime/int): TurboJPEG API type

  Impl() {tj = tjInitCompress();}
  ~Impl()
  {
    if (jpeg_buf) {tjFree(jpeg_buf);}
    if (tj) {tjDestroy(tj);}
  }

  void ensureJpegCapacity(int w, int h, int subsamp)
  {
    unsigned long need = tjBufSize(w, h, subsamp);  // NOLINT(runtime/int)
    if (need > jpeg_capacity) {
      if (jpeg_buf) {tjFree(jpeg_buf);}
      jpeg_buf = tjAlloc(static_cast<int>(need));
      if (!jpeg_buf) {throw std::bad_alloc{};}
      jpeg_capacity = need;
    }
  }
#endif
};

FramePipeline::FramePipeline(PipelineConfig config)
: config_{std::move(config)}, impl_{std::make_unique<Impl>()}
{
  config_.jpeg_quality = std::clamp(config_.jpeg_quality, 1, 100);
#ifndef HAVE_TURBOJPEG
  // YUV-direct encoding needs libjpeg-turbo; fall back to encoding the RGB image with OpenCV.
  config_.jpeg_source = JpegSource::RGB;
#endif
}

FramePipeline::~FramePipeline() = default;

std::string FramePipeline::encodingOf(uint32_t fourcc)
{
  switch (fourcc) {
    case V4L2_PIX_FMT_YUYV: return enc::YUV422_YUY2;
    case V4L2_PIX_FMT_UYVY: return enc::YUV422;
    case V4L2_PIX_FMT_GREY: return enc::MONO8;
    default: return "";
  }
}

PipelineOutputs FramePipeline::process(
  RawFrame const & f, std::function<void(PipelineOutputs &)> const & on_resized_ready)
{
  PipelineOutputs out;
  const std::string src_encoding = encodingOf(f.fourcc);
  if (src_encoding.empty() || f.data == nullptr) {
    return out;
  }
  const bool mono_src = f.fourcc == V4L2_PIX_FMT_GREY;
  const int w = static_cast<int>(f.width);
  const int h = static_cast<int>(f.height);

  const bool raw_color = config_.publish_raw &&
    (config_.raw_encoding == enc::RGB8 || config_.raw_encoding == enc::BGR8);
  bool jpeg_from_base = config_.publish_jpeg &&
    (config_.jpeg_source == JpegSource::RGB || mono_src);
  const bool need_base = raw_color || jpeg_from_base || !config_.resized.empty() ||
    (config_.publish_raw && config_.raw_encoding == enc::MONO8);

  // 1) The "base" image every output is derived from: full resolution RGB/BGR, or grey.
  cv::Mat base;
  bool base_bgr = false;
  if (need_base) {
    if (mono_src) {
      base = cv::Mat(h, w, CV_8UC1, const_cast<uint8_t *>(f.data), f.step);  // zero copy
    } else {
      uint8_t * dst = nullptr;
      uint32_t dst_step = static_cast<uint32_t>(w) * 3;
      if (raw_color) {
        // Convert straight into the outgoing message: no extra copy for the raw topic.
        out.raw = std::make_unique<sensor_msgs::msg::Image>();
        out.raw->data.resize(static_cast<size_t>(dst_step) * h);
        dst = out.raw->data.data();
        base_bgr = config_.raw_encoding == enc::BGR8;
      } else {
        impl_->rgb_scratch.resize(static_cast<size_t>(dst_step) * h);
        dst = impl_->rgb_scratch.data();
      }
      if (config_.color_conversion == ColorConversion::LEGACY) {
        legacyConvert(f, dst, dst_step, base_bgr);
      } else {
        cv::Mat src(h, w, CV_8UC2, const_cast<uint8_t *>(f.data), f.step);
        cv::Mat dmat(h, w, CV_8UC3, dst, dst_step);
        int code = f.fourcc == V4L2_PIX_FMT_YUYV ?
          (base_bgr ? cv::COLOR_YUV2BGR_YUYV : cv::COLOR_YUV2RGB_YUYV) :
          (base_bgr ? cv::COLOR_YUV2BGR_UYVY : cv::COLOR_YUV2RGB_UYVY);
        cv::cvtColor(src, dmat, code);
      }
      base = cv::Mat(h, w, CV_8UC3, dst, dst_step);
    }
  }

  // 2) Resized raw outputs (DNN inputs), made from the base image, never from the JPEG
  out.resized.reserve(config_.resized.size());
  for (auto const & spec : config_.resized) {
    cv::Rect roi(0, 0, w, h);
    if (spec.crop_w > 0 && spec.crop_h > 0) {
      roi = cv::Rect(spec.crop_x, spec.crop_y, spec.crop_w, spec.crop_h) & cv::Rect(0, 0, w, h);
    }
    auto img = std::make_unique<sensor_msgs::msg::Image>();
    img->width = spec.width;
    img->height = spec.height;
    img->encoding = spec.encoding;
    const bool out_mono = spec.encoding == enc::MONO8;
    const int ch = out_mono ? 1 : 3;
    img->step = spec.width * ch;
    img->data.resize(static_cast<size_t>(img->step) * spec.height);
    cv::Mat dst(static_cast<int>(spec.height), static_cast<int>(spec.width),
      out_mono ? CV_8UC1 : CV_8UC3, img->data.data(), img->step);
    const cv::Size size(static_cast<int>(spec.width), static_cast<int>(spec.height));

    if (base.channels() == ch) {
      cv::resize(base(roi), dst, size, 0, 0, spec.interpolation);
      const bool want_bgr = spec.encoding == enc::BGR8;
      if (ch == 3 && want_bgr != base_bgr) {
        cv::cvtColor(dst, dst, cv::COLOR_RGB2BGR);  // in place, at the small size
      }
    } else {
      cv::resize(base(roi), impl_->resize_scratch, size, 0, 0, spec.interpolation);
      int code;
      if (out_mono) {
        code = base_bgr ? cv::COLOR_BGR2GRAY : cv::COLOR_RGB2GRAY;
      } else {
        code = spec.encoding == enc::BGR8 ? cv::COLOR_GRAY2BGR : cv::COLOR_GRAY2RGB;
      }
      cv::cvtColor(impl_->resize_scratch, dst, code);
    }
    out.resized.push_back(std::move(img));
  }

  if (on_resized_ready) {
    on_resized_ready(out);  // lets the caller publish DNN inputs before the JPEG is encoded
  }

  // 3) Full-resolution raw output
  if (config_.publish_raw) {
    if (!out.raw) {
      out.raw = std::make_unique<sensor_msgs::msg::Image>();
    }
    auto & img = *out.raw;
    img.width = f.width;
    img.height = f.height;
    if (raw_color) {
      img.encoding = config_.raw_encoding;
      img.step = f.width * 3;  // data already filled in step 1 (or below for mono sources)
      if (mono_src) {
        img.data.resize(static_cast<size_t>(img.step) * h);
        cv::Mat dmat(h, w, CV_8UC3, img.data.data(), img.step);
        cv::cvtColor(base, dmat, cv::COLOR_GRAY2RGB);
        if (config_.raw_encoding == enc::BGR8) {cv::cvtColor(dmat, dmat, cv::COLOR_RGB2BGR);}
      }
    } else if (config_.raw_encoding == enc::MONO8 && !mono_src) {
      img.encoding = enc::MONO8;
      img.step = f.width;
      img.data.resize(static_cast<size_t>(img.step) * h);
      cv::Mat dmat(h, w, CV_8UC1, img.data.data(), img.step);
      cv::cvtColor(base, dmat, base_bgr ? cv::COLOR_BGR2GRAY : cv::COLOR_RGB2GRAY);
    } else {
      // Passthrough of the native format (yuv422 / yuv422_yuy2 / mono8): a single row copy.
      img.encoding = src_encoding;
      img.step = mono_src ? f.width : f.width * 2;
      img.data.resize(static_cast<size_t>(img.step) * h);
      for (int y = 0; y < h; ++y) {
        std::memcpy(img.data.data() + static_cast<size_t>(y) * img.step,
          f.data + static_cast<size_t>(y) * f.step, img.step);
      }
    }
  }

  // 4) JPEG of the full-resolution image
  if (config_.publish_jpeg) {
    out.jpeg = std::make_unique<sensor_msgs::msg::CompressedImage>();
    // Same format string as compressed_image_transport, so existing decompressors work unchanged
    out.jpeg->format = mono_src ? "mono8; jpeg compressed mono8" : "rgb8; jpeg compressed bgr8";
#ifdef HAVE_TURBOJPEG
    auto & I = *impl_;
    const int subsamp = mono_src ? TJSAMP_GRAY :
      (config_.jpeg_subsampling_422 ? TJSAMP_422 : TJSAMP_420);
    I.ensureJpegCapacity(w, h, subsamp);
    unsigned long jpeg_size = I.jpeg_capacity;  // NOLINT(runtime/int)
    int rc = 0;
    if (jpeg_from_base) {
      const int pf = mono_src ? TJPF_GRAY : (base_bgr ? TJPF_BGR : TJPF_RGB);
      rc = tjCompress2(I.tj, base.data, w, static_cast<int>(base.step), h, pf,
          &I.jpeg_buf, &jpeg_size, subsamp, config_.jpeg_quality,
          TJFLAG_NOREALLOC | TJFLAG_FASTDCT);
    } else {
      // Deinterleave packed YUV 4:2:2 into planes and encode them as-is: the JPEG encoder's
      // RGB->YCbCr conversion and chroma downsampling are skipped entirely.
      const bool s420 = subsamp == TJSAMP_420;
      const int cw = w / 2;
      const int ch = s420 ? h / 2 : h;
      I.y_plane.resize(static_cast<size_t>(w) * h);
      I.u_plane.resize(static_cast<size_t>(cw) * ch);
      I.v_plane.resize(static_cast<size_t>(cw) * ch);
      const bool yuyv = f.fourcc == V4L2_PIX_FMT_YUYV;
      const int yo = yuyv ? 0 : 1, uo = yuyv ? 1 : 0, vo = yuyv ? 3 : 2;
      cv::parallel_for_(cv::Range(0, ch), [&](cv::Range const & r) {
          for (int cy = r.start; cy < r.end; ++cy) {
            const int y0 = s420 ? cy * 2 : cy;
            const uint8_t * s0 = f.data + static_cast<size_t>(y0) * f.step;
            const uint8_t * s1 = s420 ? s0 + f.step : s0;
            uint8_t * yp0 = I.y_plane.data() + static_cast<size_t>(y0) * w;
            uint8_t * yp1 = yp0 + w;
            uint8_t * up = I.u_plane.data() + static_cast<size_t>(cy) * cw;
            uint8_t * vp = I.v_plane.data() + static_cast<size_t>(cy) * cw;
            for (int x = 0; x < cw; ++x) {
              const uint8_t * a = s0 + 4 * x;
              yp0[2 * x] = a[yo];
              yp0[2 * x + 1] = a[yo + 2];
              if (s420) {
                const uint8_t * b = s1 + 4 * x;
                yp1[2 * x] = b[yo];
                yp1[2 * x + 1] = b[yo + 2];
                up[x] = static_cast<uint8_t>((a[uo] + b[uo] + 1) >> 1);
                vp[x] = static_cast<uint8_t>((a[vo] + b[vo] + 1) >> 1);
              } else {
                up[x] = a[uo];
                vp[x] = a[vo];
              }
            }
          }
        });
      const unsigned char * planes[3] = {I.y_plane.data(), I.u_plane.data(), I.v_plane.data()};
      int strides[3] = {w, cw, cw};
      rc = tjCompressFromYUVPlanes(I.tj, planes, w, strides, h, subsamp,
          &I.jpeg_buf, &jpeg_size, config_.jpeg_quality, TJFLAG_NOREALLOC | TJFLAG_FASTDCT);
    }
    if (rc != 0) {
      throw std::runtime_error{std::string{"TurboJPEG: "} + tjGetErrorStr2(I.tj)};
    }
    out.jpeg->data.assign(I.jpeg_buf, I.jpeg_buf + jpeg_size);
#else
    cv::Mat bgr;
    if (mono_src || base_bgr) {
      bgr = base;
    } else {
      cv::cvtColor(base, bgr, cv::COLOR_RGB2BGR);
    }
    std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, config_.jpeg_quality};
    cv::imencode(".jpg", bgr, out.jpeg->data, params);
#endif
  }

  return out;
}

sensor_msgs::msg::CameraInfo FramePipeline::scaleCameraInfo(
  sensor_msgs::msg::CameraInfo const & full, uint32_t full_width, uint32_t full_height,
  ResizeSpec const & spec)
{
  auto ci = full;
  ci.width = spec.width;
  ci.height = spec.height;
  double cx0 = 0.0, cy0 = 0.0;
  double cw = full_width, ch = full_height;
  if (spec.crop_w > 0 && spec.crop_h > 0) {
    cx0 = spec.crop_x;
    cy0 = spec.crop_y;
    cw = spec.crop_w;
    ch = spec.crop_h;
  }
  const double sx = spec.width / cw;
  const double sy = spec.height / ch;
  // Same convention as image_proc's resize: plain scaling of the intrinsics.
  ci.k[0] *= sx;
  ci.k[2] = (ci.k[2] - cx0) * sx;
  ci.k[4] *= sy;
  ci.k[5] = (ci.k[5] - cy0) * sy;
  ci.p[0] *= sx;
  ci.p[2] = (ci.p[2] - cx0) * sx;
  ci.p[3] *= sx;
  ci.p[5] *= sy;
  ci.p[6] = (ci.p[6] - cy0) * sy;
  ci.roi = sensor_msgs::msg::RegionOfInterest{};
  return ci;
}

}  // namespace v4l2_camera
