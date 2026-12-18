// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <thread>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <tsdf_esdf_ros/esdf_consumer.hpp>
#include <tsdf_esdf_ros/esdf_consumer_health.hpp>
#include <vector>

namespace
{

tsdf_esdf_msgs::msg::EsdfProduct makeProduct(
  const std::string & instance, std::uint64_t sequence, std::uint64_t configuration, float offset)
{
  tsdf_esdf_msgs::msg::EsdfProduct product;
  product.schema_version = 1u;
  product.field_instance_id = instance;
  product.grid.schema_version = 1u;
  product.grid.nx = 4u;
  product.grid.ny = 4u;
  product.grid.nz = 4u;
  product.grid.voxel_size_m = 1.0f;
  product.grid.frame_id = "map";
  product.grid.configuration_id = configuration;
  product.grid.cache_generation = 3u;
  product.grid.configuration_commit_sequence = 7u;
  product.grid.flag_layout_version = 1u;
  product.product_sequence = sequence;
  product.product_stamp.sec = 10;
  product.distances_m.resize(64u);
  product.flags.resize(64u, 1u);
  for (std::size_t z = 0u; z < 4u; ++z) {
    for (std::size_t y = 0u; y < 4u; ++y) {
      for (std::size_t x = 0u; x < 4u; ++x) {
        const std::size_t index = x + 4u * (y + 4u * z);
        product.distances_m[index] = offset + static_cast<float>(x) + 2.0f * static_cast<float>(y) +
                                     3.0f * static_cast<float>(z);
      }
    }
  }
  product.source_tsdf_sequence = sequence;
  product.cache_generation = 3u;
  product.esdf_in_meters = true;
  return product;
}

}  // namespace

TEST(EsdfConsumerHealth, ClassifiesProductLifecycle)
{
  tsdf_esdf_ros::EsdfConsumerHealthSnapshot snapshot;
  EXPECT_STREQ(
    tsdf_esdf_ros::toString(tsdf_esdf_ros::classifyEsdfConsumerHealth(snapshot)), "NO_PRODUCT");
  snapshot.received_products = 1u;
  snapshot.rejected_products = 1u;
  EXPECT_STREQ(
    tsdf_esdf_ros::toString(tsdf_esdf_ros::classifyEsdfConsumerHealth(snapshot)), "REJECTING");
  snapshot.accepted_products = 1u;
  snapshot.last_accepted_age_ms = 100;
  EXPECT_STREQ(
    tsdf_esdf_ros::toString(tsdf_esdf_ros::classifyEsdfConsumerHealth(snapshot)), "VALID");
  snapshot.last_accepted_age_ms = 2000;
  EXPECT_STREQ(
    tsdf_esdf_ros::toString(tsdf_esdf_ros::classifyEsdfConsumerHealth(snapshot)), "STALE");
}

TEST(EsdfConsumer, QueriesImmutableActiveGenerationAndRejectsStaleProducts)
{
  tsdf_esdf_ros::EsdfGenerationStore store;
  store.setExpectedConfiguration(9u);
  tsdf_esdf_ros::EsdfConsumer consumer(&store);
  tsdf_esdf_msgs::msg::EsdfProduct first = makeProduct("producer-a", 4u, 9u, 0.0f);
  ASSERT_TRUE(store.replace(first));

  tsdf_esdf_msgs::srv::QueryEsdf::Request request;
  request.x = 1.5f;
  request.y = 1.5f;
  request.z = 1.5f;
  request.frame_id = "map";
  tsdf_esdf_msgs::srv::QueryEsdf::Response response;
  consumer.query(request, &response);
  EXPECT_TRUE(response.accepted);
  EXPECT_EQ(response.status, static_cast<std::uint8_t>(tsdf_esdf::EsdfQueryValid));
  EXPECT_NEAR(response.distance_m, 6.0f, 1.0e-6f);
  EXPECT_NEAR(response.gradient_m_inv.x, 1.0f, 1.0e-6f);
  EXPECT_EQ(response.product_sequence, 4u);

  EXPECT_FALSE(store.replace(makeProduct("producer-a", 3u, 9u, 0.0f)));
  tsdf_esdf_msgs::msg::EsdfProduct malformed = makeProduct("producer-a", 5u, 9u, 0.0f);
  malformed.distances_m.resize(2u);
  EXPECT_FALSE(store.replace(malformed));
  consumer.query(request, &response);
  EXPECT_EQ(response.product_sequence, 4u);
  EXPECT_NEAR(response.distance_m, 6.0f, 1.0e-6f);
}

TEST(EsdfConsumer, AcceptsProducerRestartButRejectsRequestMismatches)
{
  tsdf_esdf_ros::EsdfGenerationStore store;
  tsdf_esdf_ros::EsdfConsumer consumer(&store);
  ASSERT_TRUE(store.replace(makeProduct("producer-a", 12u, 9u, 0.0f)));
  ASSERT_TRUE(store.replace(makeProduct("producer-b", 1u, 9u, 10.0f)));

  tsdf_esdf_msgs::srv::QueryEsdf::Request request;
  request.x = 1.5f;
  request.y = 1.5f;
  request.z = 1.5f;
  request.frame_id = "other";
  tsdf_esdf_msgs::srv::QueryEsdf::Response response;
  consumer.query(request, &response);
  EXPECT_FALSE(response.accepted);
  EXPECT_EQ(response.product_sequence, 1u);

  request.frame_id = "map";
  request.requested_product_sequence = 12u;
  consumer.query(request, &response);
  EXPECT_FALSE(response.accepted);
  EXPECT_EQ(response.product_sequence, 1u);
  EXPECT_EQ(store.acceptedCount(), 2u);
  EXPECT_GE(store.rejectedCount(), 0u);
}

TEST(EsdfConsumer, RejectsOlderProviderEpochAfterReconnect)
{
  tsdf_esdf_ros::EsdfGenerationStore store;
  ASSERT_TRUE(store.replace(makeProduct("producer-a", 8u, 9u, 0.0f)));
  auto newer = makeProduct("producer-a", 1u, 9u, 10.0f);
  newer.provenance.capture_sequence_epoch = 2u;
  ASSERT_TRUE(store.replace(newer));

  auto delayed = makeProduct("producer-a", 99u, 9u, 20.0f);
  delayed.provenance.capture_sequence_epoch = 1u;
  EXPECT_FALSE(store.replace(delayed));
  EXPECT_EQ(store.lastRejection(), "stale ESDF provider epoch");
  EXPECT_EQ(store.acquire()->product_sequence, 1u);
  EXPECT_EQ(store.acquire()->capture_sequence_epoch, 2u);
}

TEST(EsdfConsumer, ConcurrentQueriesSeeOnlyCompleteGenerations)
{
  tsdf_esdf_ros::EsdfGenerationStore store;
  tsdf_esdf_ros::EsdfConsumer consumer(&store);
  ASSERT_TRUE(store.replace(makeProduct("producer-a", 1u, 9u, 0.0f)));

  std::atomic<bool> running(true);
  std::atomic<std::uint64_t> queries(0u);
  std::atomic<bool> failed(false);
  std::atomic<int> started(0);
  std::vector<std::thread> query_threads;
  for (int thread_index = 0; thread_index < 4; ++thread_index) {
    query_threads.emplace_back([&]() {
      ++started;
      while (running.load()) {
        tsdf_esdf_msgs::srv::QueryEsdf::Request request;
        request.x = 1.5f;
        request.y = 1.5f;
        request.z = 1.5f;
        request.frame_id = "map";
        tsdf_esdf_msgs::srv::QueryEsdf::Response response;
        consumer.query(request, &response);
        if (
          response.product_sequence < 1u || response.product_sequence > 20u ||
          response.frame_id != "map") {
          failed.store(true);
        }
        ++queries;
      }
    });
  }
  while (started.load() != 4) std::this_thread::yield();
  for (std::uint64_t sequence = 2u; sequence <= 20u; ++sequence) {
    ASSERT_TRUE(
      store.replace(makeProduct("producer-a", sequence, 9u, static_cast<float>(sequence))));
    std::this_thread::yield();
  }
  running.store(false);
  for (std::thread & query_thread : query_threads) query_thread.join();
  EXPECT_GT(queries.load(), 0u);
  EXPECT_FALSE(failed.load());
  EXPECT_EQ(store.acceptedCount(), 20u);
}
