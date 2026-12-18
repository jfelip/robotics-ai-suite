// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

#include "semantic_vision_core/preprocessor.h"

namespace
{

std::vector<float> original_preprocess(const cv::Mat & image, const int model_size)
{
  const float width_scale = static_cast<float>(model_size) / static_cast<float>(image.cols);
  const float height_scale = static_cast<float>(model_size) / static_cast<float>(image.rows);
  const float scale = std::min(width_scale, height_scale);
  const int resized_width =
    std::min(model_size, std::max(1, static_cast<int>(std::round(image.cols * scale))));
  const int resized_height =
    std::min(model_size, std::max(1, static_cast<int>(std::round(image.rows * scale))));
  const int pad_left = (model_size - resized_width) / 2;
  const int pad_top = (model_size - resized_height) / 2;
  cv::Mat resized;
  cv::resize(
    image, resized, cv::Size(resized_width, resized_height), 0.0, 0.0,
    scale < 1.0F ? cv::INTER_AREA : cv::INTER_LINEAR);
  cv::Mat letterboxed(model_size, model_size, CV_8UC3, cv::Scalar(114, 114, 114));
  resized.copyTo(letterboxed(cv::Rect(pad_left, pad_top, resized_width, resized_height)));

  const std::size_t plane =
    static_cast<std::size_t>(model_size) * static_cast<std::size_t>(model_size);
  std::vector<float> tensor(3U * plane);
  for (int row = 0; row < model_size; ++row) {
    const cv::Vec3b * pixels = letterboxed.ptr<cv::Vec3b>(row);
    for (int column = 0; column < model_size; ++column) {
      const std::size_t index =
        static_cast<std::size_t>(row) * static_cast<std::size_t>(model_size) +
        static_cast<std::size_t>(column);
      tensor[index] = static_cast<float>(pixels[column][0]) / 255.0F;
      tensor[plane + index] = static_cast<float>(pixels[column][1]) / 255.0F;
      tensor[2U * plane + index] = static_cast<float>(pixels[column][2]) / 255.0F;
    }
  }
  return tensor;
}

cv::Mat patterned_image(const int rows, const int columns)
{
  cv::Mat image(rows, columns, CV_8UC3);
  for (int row = 0; row < rows; ++row) {
    cv::Vec3b * pixels = image.ptr<cv::Vec3b>(row);
    for (int column = 0; column < columns; ++column) {
      pixels[column] = cv::Vec3b(
        static_cast<std::uint8_t>((3 * row + 5 * column) % 256),
        static_cast<std::uint8_t>((7 * row + 11 * column) % 256),
        static_cast<std::uint8_t>((13 * row + 17 * column) % 256));
    }
  }
  return image;
}

}  // namespace

TEST(PreprocessorTest, RejectsEmptyImage)
{
  const semantic_vision::Preprocessor preprocessor(640, 640, 114);
  std::vector<float> tensor;
  semantic_vision::LetterboxInfo letterbox;

  const semantic_vision::Status status = preprocessor.prepare(cv::Mat(), tensor, letterbox);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_TRUE(tensor.empty());
}

TEST(PreprocessorTest, LetterboxesRgbDirectlyToNchw)
{
  const semantic_vision::Preprocessor preprocessor(640, 640, 114);
  const cv::Mat image(720, 1280, CV_8UC3, cv::Scalar(10, 20, 30));
  std::vector<float> tensor;
  semantic_vision::LetterboxInfo letterbox;

  const semantic_vision::Status status = preprocessor.prepare(image, tensor, letterbox);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(tensor.size(), 3U * 640U * 640U);
  EXPECT_EQ(letterbox.source_width, 1280);
  EXPECT_EQ(letterbox.source_height, 720);
  EXPECT_EQ(letterbox.resized_width, 640);
  EXPECT_EQ(letterbox.resized_height, 360);
  EXPECT_EQ(letterbox.pad_left, 0);
  EXPECT_EQ(letterbox.pad_top, 140);
  EXPECT_FLOAT_EQ(letterbox.scale, 0.5F);

  const std::size_t plane = 640U * 640U;
  const std::size_t content_index = 200U * 640U + 100U;
  EXPECT_NEAR(tensor[content_index], 10.0F / 255.0F, 1.0e-6F);
  EXPECT_NEAR(tensor[plane + content_index], 20.0F / 255.0F, 1.0e-6F);
  EXPECT_NEAR(tensor[2U * plane + content_index], 30.0F / 255.0F, 1.0e-6F);

  const std::size_t padding_index = 20U * 640U + 100U;
  EXPECT_NEAR(tensor[padding_index], 114.0F / 255.0F, 1.0e-6F);
}

TEST(PreprocessorTest, PreservesSourceGeometryAtAllPlannedTensorSizes)
{
  const int tensor_sizes[] = {320, 640, 1280};
  const int expected_heights[] = {180, 360, 720};
  const int expected_pads[] = {70, 140, 280};
  const cv::Mat image(720, 1280, CV_8UC3, cv::Scalar(10, 20, 30));

  for (int index = 0; index < 3; ++index) {
    const int tensor_size = tensor_sizes[index];
    const semantic_vision::Preprocessor preprocessor(tensor_size, tensor_size, 114);
    std::vector<float> tensor;
    semantic_vision::LetterboxInfo letterbox;

    const semantic_vision::Status status = preprocessor.prepare(image, tensor, letterbox);

    ASSERT_TRUE(status.is_ok()) << status.message();
    EXPECT_EQ(letterbox.source_width, 1280);
    EXPECT_EQ(letterbox.source_height, 720);
    EXPECT_EQ(letterbox.model_width, tensor_size);
    EXPECT_EQ(letterbox.model_height, tensor_size);
    EXPECT_EQ(letterbox.resized_width, tensor_size);
    EXPECT_EQ(letterbox.resized_height, expected_heights[index]);
    EXPECT_EQ(letterbox.pad_left, 0);
    EXPECT_EQ(letterbox.pad_top, expected_pads[index]);
  }
}

TEST(PreprocessorTest, ReusesStorageAndClearsLetterboxAcrossRepeatedCalls)
{
  const semantic_vision::Preprocessor preprocessor(320, 320, 114);
  const cv::Mat wide_image(720, 1280, CV_8UC3, cv::Scalar(10, 20, 30));
  const cv::Mat tall_image(1280, 720, CV_8UC3, cv::Scalar(40, 50, 60));
  std::vector<float> tensor;
  semantic_vision::LetterboxInfo letterbox;

  ASSERT_TRUE(preprocessor.prepare(wide_image, tensor, letterbox).is_ok());
  const std::vector<float> reference = tensor;
  const float * const storage = tensor.data();

  ASSERT_TRUE(preprocessor.prepare(tall_image, tensor, letterbox).is_ok());
  EXPECT_EQ(tensor.data(), storage);
  ASSERT_TRUE(preprocessor.prepare(wide_image, tensor, letterbox).is_ok());
  EXPECT_EQ(tensor.data(), storage);
  EXPECT_EQ(tensor, reference);

  const std::size_t plane = 320U * 320U;
  const std::size_t padding_index = 20U * 320U + 100U;
  EXPECT_NEAR(tensor[padding_index], 114.0F / 255.0F, 1.0e-6F);
  EXPECT_NEAR(tensor[plane + padding_index], 114.0F / 255.0F, 1.0e-6F);
}

TEST(PreprocessorTest, MatchesOriginalPixelsForDownscaleAndUpscale)
{
  const cv::Mat images[] = {patterned_image(720, 1280), patterned_image(9, 13)};
  const int model_sizes[] = {320, 640, 1280};
  for (const cv::Mat & image : images) {
    for (const int model_size : model_sizes) {
      const semantic_vision::Preprocessor preprocessor(model_size, model_size, 114);
      std::vector<float> tensor;
      semantic_vision::LetterboxInfo letterbox;
      ASSERT_TRUE(preprocessor.prepare(image, tensor, letterbox).is_ok());
      EXPECT_EQ(tensor, original_preprocess(image, model_size));
    }
  }
}

TEST(PreprocessorTest, RejectsUnsupportedImageType)
{
  const semantic_vision::Preprocessor preprocessor(640, 640, 114);
  const cv::Mat image(10, 10, CV_8UC1, cv::Scalar(0));
  std::vector<float> tensor;
  semantic_vision::LetterboxInfo letterbox;

  const semantic_vision::Status status = preprocessor.prepare(image, tensor, letterbox);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
}

TEST(PreprocessorTest, BuildsBatchesOneThroughFourAtAllPlannedTensorSizes)
{
  const int tensor_sizes[] = {320, 640, 1280};
  for (int tensor_size : tensor_sizes) {
    const semantic_vision::Preprocessor preprocessor(tensor_size, tensor_size, 114);
    for (std::size_t batch = 1U; batch <= 4U; ++batch) {
      std::vector<cv::Mat> images;
      for (std::size_t index = 0U; index < batch; ++index) {
        images.push_back(cv::Mat(8, 8, CV_8UC3, cv::Scalar(10 + index, 20 + index, 30 + index)));
      }

      std::vector<float> tensor;
      std::vector<semantic_vision::LetterboxInfo> letterboxes;
      const semantic_vision::Status status =
        preprocessor.prepare_batch(images, tensor, letterboxes);

      ASSERT_TRUE(status.is_ok()) << status.message();
      EXPECT_EQ(letterboxes.size(), batch);
      EXPECT_EQ(
        tensor.size(),
        batch * 3U * static_cast<std::size_t>(tensor_size) * static_cast<std::size_t>(tensor_size));
      const std::size_t image_elements =
        3U * static_cast<std::size_t>(tensor_size) * static_cast<std::size_t>(tensor_size);
      for (std::size_t index = 0U; index < batch; ++index) {
        EXPECT_EQ(letterboxes[index].model_width, tensor_size);
        EXPECT_EQ(letterboxes[index].model_height, tensor_size);
        EXPECT_NEAR(
          tensor[index * image_elements], static_cast<float>(10U + index) / 255.0F, 1.0e-6F);
      }
    }
  }
}

TEST(PreprocessorTest, ReusesBatchStorageWithIdenticalOutput)
{
  const semantic_vision::Preprocessor preprocessor(320, 320, 114);
  const std::vector<cv::Mat> images = {
    cv::Mat(720, 1280, CV_8UC3, cv::Scalar(10, 20, 30)),
    cv::Mat(720, 1280, CV_8UC3, cv::Scalar(40, 50, 60)),
    cv::Mat(720, 1280, CV_8UC3, cv::Scalar(70, 80, 90)),
    cv::Mat(720, 1280, CV_8UC3, cv::Scalar(100, 110, 120))};
  std::vector<float> tensor;
  std::vector<semantic_vision::LetterboxInfo> letterboxes;

  ASSERT_TRUE(preprocessor.prepare_batch(images, tensor, letterboxes).is_ok());
  const std::vector<float> reference = tensor;
  const float * const storage = tensor.data();
  ASSERT_TRUE(preprocessor.prepare_batch(images, tensor, letterboxes).is_ok());

  EXPECT_EQ(tensor.data(), storage);
  EXPECT_EQ(tensor, reference);
  EXPECT_EQ(letterboxes.size(), images.size());
}

TEST(PreprocessorTest, RejectsBatchOutsideSupportedRange)
{
  const semantic_vision::Preprocessor preprocessor(320, 320, 114);
  std::vector<float> tensor;
  std::vector<semantic_vision::LetterboxInfo> letterboxes;

  semantic_vision::Status status = preprocessor.prepare_batch({}, tensor, letterboxes);
  EXPECT_FALSE(status.is_ok());

  const std::vector<cv::Mat> images(5U, cv::Mat(8, 8, CV_8UC3, cv::Scalar(0, 0, 0)));
  status = preprocessor.prepare_batch(images, tensor, letterboxes);
  EXPECT_FALSE(status.is_ok());
}
