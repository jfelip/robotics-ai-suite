// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/sha256_calculator.h"

#include <openssl/evp.h>

#include <array>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace semantic_vision
{
namespace
{

Status digest_text(const void * data, std::size_t size, std::string & output)
{
  output.clear();
  EVP_MD_CTX * context = EVP_MD_CTX_new();
  if (context == nullptr) {
    return Status::error(StatusCode::kInternalError, "cannot create SHA-256 context");
  }
  if (
    EVP_DigestInit_ex(context, EVP_sha256(), nullptr) != 1 ||
    EVP_DigestUpdate(context, data, size) != 1) {
    EVP_MD_CTX_free(context);
    return Status::error(StatusCode::kInternalError, "cannot hash text with SHA-256");
  }
  std::array<unsigned char, EVP_MAX_MD_SIZE> digest;
  unsigned int digest_size = 0U;
  if (EVP_DigestFinal_ex(context, digest.data(), &digest_size) != 1) {
    EVP_MD_CTX_free(context);
    return Status::error(StatusCode::kInternalError, "cannot finish SHA-256 for text");
  }
  EVP_MD_CTX_free(context);

  std::ostringstream encoded;
  encoded << std::hex << std::setfill('0');
  for (unsigned int index = 0U; index < digest_size; ++index) {
    encoded << std::setw(2) << static_cast<unsigned int>(digest[index]);
  }
  output = encoded.str();
  return Status::ok();
}

}  // namespace

Status Sha256Calculator::file(const std::string & path, std::string & output) const
{
  output.clear();
  std::ifstream stream(path, std::ios::binary);
  if (!stream.is_open()) {
    return Status::error(StatusCode::kNotFound, "cannot hash file: " + path);
  }

  EVP_MD_CTX * context = EVP_MD_CTX_new();
  if (context == nullptr) {
    return Status::error(StatusCode::kInternalError, "cannot create SHA-256 context");
  }
  if (EVP_DigestInit_ex(context, EVP_sha256(), nullptr) != 1) {
    EVP_MD_CTX_free(context);
    return Status::error(StatusCode::kInternalError, "cannot initialize SHA-256");
  }

  std::array<char, 64U * 1024U> buffer;
  while (stream.good()) {
    stream.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    const std::streamsize count = stream.gcount();
    if (
      count > 0 && EVP_DigestUpdate(context, buffer.data(), static_cast<std::size_t>(count)) != 1) {
      EVP_MD_CTX_free(context);
      return Status::error(StatusCode::kInternalError, "cannot update SHA-256 for: " + path);
    }
  }
  if (!stream.eof()) {
    EVP_MD_CTX_free(context);
    return Status::error(StatusCode::kInternalError, "failed while hashing file: " + path);
  }

  std::array<unsigned char, EVP_MAX_MD_SIZE> digest;
  unsigned int digest_size = 0U;
  if (EVP_DigestFinal_ex(context, digest.data(), &digest_size) != 1) {
    EVP_MD_CTX_free(context);
    return Status::error(StatusCode::kInternalError, "cannot finish SHA-256 for: " + path);
  }
  EVP_MD_CTX_free(context);

  std::ostringstream text;
  text << std::hex << std::setfill('0');
  for (unsigned int index = 0U; index < digest_size; ++index) {
    text << std::setw(2) << static_cast<unsigned int>(digest[index]);
  }
  output = text.str();
  return Status::ok();
}

Status Sha256Calculator::text(const std::string & value, std::string & output) const
{
  return digest_text(value.data(), value.size(), output);
}

}  // namespace semantic_vision
