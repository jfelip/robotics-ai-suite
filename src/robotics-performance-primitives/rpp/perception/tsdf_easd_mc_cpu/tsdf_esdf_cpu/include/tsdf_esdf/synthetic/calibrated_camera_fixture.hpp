// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_SYNTHETIC_CALIBRATED_CAMERA_FIXTURE_HPP
#define TSDF_ESDF_SYNTHETIC_CALIBRATED_CAMERA_FIXTURE_HPP

#include <Eigen/Geometry>
#include <string>
#include <vector>

namespace tsdf_esdf
{
namespace synthetic
{

struct CalibratedCameraPose
{
  std::string name;
  Eigen::Isometry3f optical_to_base;
};

// Imported once from cameras_415_20260819_083010.yaml. Runtime validation uses
// this checked-in fixture and does not require the calibration file.
inline std::vector<CalibratedCameraPose> calibratedCameraFixture()
{
  std::vector<CalibratedCameraPose> cameras;
  CalibratedCameraPose front_yp;
  front_yp.name = "front_yp_depth_optical_frame";
  front_yp.optical_to_base.matrix() << -0.7999493439945298f, 0.4068067668205506f,
    -0.4411227737013446f, 0.8488331809322928f, 0.5857573434949396f, 0.3697956793377728f,
    -0.7212069675607945f, 0.6538889960142413f, -0.1302665789236567f, -0.8353199446296067f,
    -0.534107862153f, 0.4914483435993589f, 0.0f, 0.0f, 0.0f, 1.0f;
  cameras.push_back(front_yp);

  CalibratedCameraPose front_yn;
  front_yn.name = "front_yn_depth_optical_frame";
  front_yn.optical_to_base.matrix() << 0.7891548339433705f, 0.3511404296336418f,
    -0.5039196207144849f, 0.8436241895648595f, 0.6111885422708665f, -0.5300289190166283f,
    0.5878077154156433f, -0.7727977837472647f, -0.06068892389357616f, -0.7718612430261095f,
    -0.6328879462661173f, 0.5069149947950495f, 0.0f, 0.0f, 0.0f, 1.0f;
  cameras.push_back(front_yn);

  CalibratedCameraPose back_yp;
  back_yp.name = "back_yp_depth_optical_frame";
  back_yp.optical_to_base.matrix() << -0.8738256471578424f, -0.1842525174061527f,
    0.4499774340358982f, 0.08185778955983156f, -0.4840154994728308f, 0.2411985904662719f,
    -0.8411612826596079f, 0.7375284492401392f, 0.04645214313501374f, -0.952824354107f,
    -0.299946575883f, 0.3324149223082383f, 0.0f, 0.0f, 0.0f, 1.0f;
  cameras.push_back(back_yp);

  CalibratedCameraPose back_yn;
  back_yn.name = "back_yn_depth_optical_frame";
  back_yn.optical_to_base.matrix() << 0.8628429078391264f, -0.1516373811536766f,
    0.4821910627838060f, -0.02995109214734798f, -0.5053149994871823f, -0.2825522484915818f,
    0.8153655487973602f, -0.6806055288945008f, 0.01260427948954787f, -0.947190757758f,
    -0.3204228468848676f, 0.3218838468036126f, 0.0f, 0.0f, 0.0f, 1.0f;
  cameras.push_back(back_yn);
  return cameras;
}

inline const char * calibratedBaseFrame() { return "panda_umi_panda_base_link"; }

}  // namespace synthetic
}  // namespace tsdf_esdf

#endif
