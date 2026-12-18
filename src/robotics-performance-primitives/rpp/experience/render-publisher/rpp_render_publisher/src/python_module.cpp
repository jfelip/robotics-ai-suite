// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

#include <cstdint>
#include <memory>
#include <string>

#include "rpp_render_publisher/render_image_publisher.hpp"

namespace py = pybind11;
using rpp_render_publisher::CameraSpec;
using rpp_render_publisher::RenderImagePublisher;

PYBIND11_MODULE(rpp_render_publisher, m)
{
  m.doc() = "Simulated camera image publisher (rclcpp, image_transport), for the render node.";

  py::class_<RenderImagePublisher>(m, "RenderImagePublisher")
    .def(
      py::init<const std::string &, const std::string &, int, int,
      const std::string &, const std::string &, const std::string &>(),
      py::arg("node_name"), py::arg("topic_prefix") = "", py::arg("jpeg_quality") = 80,
      py::arg("png_level") = 3, py::arg("color_transport") = "raw",
      py::arg("depth_transport") = "raw", py::arg("depth_format") = "rvl")
    .def(
      "add_camera",
      [](RenderImagePublisher & self, const std::string & name, const std::string & frame_id,
      uint32_t width, uint32_t height, double fx, double fy, double cx, double cy,
      bool color, bool depth) {
        self.add_camera(CameraSpec{name, frame_id, width, height, fx, fy, cx, cy}, color, depth);
      },
      py::arg("name"), py::arg("frame_id"), py::arg("width"), py::arg("height"),
      py::arg("fx"), py::arg("fy"), py::arg("cx"), py::arg("cy"),
      py::arg("color"), py::arg("depth"))
    .def(
      "publish_color",
      [](RenderImagePublisher & self, const std::string & name,
      py::array_t<uint8_t, py::array::c_style | py::array::forcecast> image,
      int32_t sec, uint32_t nsec) {
        py::buffer_info info = image.request();
        py::gil_scoped_release release;
        self.publish_color(name, static_cast<const uint8_t *>(info.ptr),
          static_cast<std::size_t>(info.size), sec, nsec);
      },
      py::arg("name"), py::arg("image"), py::arg("sec"), py::arg("nsec"))
    .def(
      "publish_depth",
      [](RenderImagePublisher & self, const std::string & name,
      py::array_t<uint16_t, py::array::c_style | py::array::forcecast> depth,
      int32_t sec, uint32_t nsec) {
        py::buffer_info info = depth.request();
        py::gil_scoped_release release;
        self.publish_depth(name, static_cast<const uint16_t *>(info.ptr),
          static_cast<std::size_t>(info.size), sec, nsec);
      },
      py::arg("name"), py::arg("depth"), py::arg("sec"), py::arg("nsec"))
    .def("image_topic", &RenderImagePublisher::image_topic, py::arg("name"), py::arg("stream"))
    .def("has_color_subscribers", &RenderImagePublisher::has_color_subscribers, py::arg("name"))
    .def("has_depth_subscribers", &RenderImagePublisher::has_depth_subscribers, py::arg("name"));
}
