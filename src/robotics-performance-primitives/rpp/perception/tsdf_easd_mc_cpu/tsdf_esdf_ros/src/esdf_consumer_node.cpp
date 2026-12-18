// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <std_msgs/msg/string.hpp>
#include <stdexcept>
#include <string>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <tsdf_esdf_msgs/srv/query_esdf.hpp>
#include <tsdf_esdf_ros/esdf_consumer.hpp>
#include <tsdf_esdf_ros/esdf_consumer_health.hpp>
#include <vector>

namespace
{

class EsdfConsumerNode final : public rclcpp::Node
{
public:
  EsdfConsumerNode() : Node("tsdf_esdf_esdf_consumer"), store_(), consumer_(&store_)
  {
    ingestion_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    query_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    const std::string product_topic = declare_parameter<std::string>("product_topic", "field/esdf");
    const std::string query_service = declare_parameter<std::string>("query_service", "query_esdf");
    expected_configuration_id_ = declare_parameter<std::int64_t>("expected_configuration_id", 0);
    benchmark_queries_ = declare_parameter<std::int64_t>("benchmark_queries", 10000);
    benchmark_period_ms_ = declare_parameter<std::int64_t>("benchmark_period_ms", 1000);
    stale_timeout_ms_ = declare_parameter<std::int64_t>("stale_timeout_ms", 2000);
    if (benchmark_queries_ <= 0 || benchmark_period_ms_ <= 0) {
      throw std::invalid_argument("benchmark_queries and benchmark_period_ms must be positive");
    }
    store_.setExpectedConfiguration(static_cast<std::uint64_t>(expected_configuration_id_));
    rclcpp::SubscriptionOptions subscription_options;
    subscription_options.callback_group = ingestion_group_;
    subscription_ = create_subscription<tsdf_esdf_msgs::msg::EsdfProduct>(
      product_topic, rclcpp::QoS(1).reliable(),
      [this](tsdf_esdf_msgs::msg::EsdfProduct::ConstSharedPtr product) {
        const auto callback_start = std::chrono::steady_clock::now();
        ++received_products_;
        last_receive_steady_ns_.store(nowSteadyNanoseconds());
        const auto replace_start = std::chrono::steady_clock::now();
        if (!store_.replace(*product)) {
          ++rejected_products_;
          RCLCPP_WARN(
            get_logger(), "rejected ESDF sequence=%lu: %s",
            static_cast<unsigned long>(product->product_sequence), store_.lastRejection().c_str());
          return;
        }
        const auto replace_end = std::chrono::steady_clock::now();
        last_accept_steady_ns_.store(nowSteadyNanoseconds());
        const auto callback_end = std::chrono::steady_clock::now();
        const double capture_to_p2_ms =
          static_cast<double>(
            get_clock()->now().nanoseconds() -
            (static_cast<std::int64_t>(product->product_stamp.sec) * 1000000000LL +
             product->product_stamp.nanosec)) /
          1.0e6;
        recordAcceptanceTiming(
          capture_to_p2_ms,
          std::chrono::duration<double, std::milli>(replace_end - replace_start).count(),
          std::chrono::duration<double, std::milli>(callback_end - callback_start).count());
        RCLCPP_DEBUG(
          get_logger(), "accepted ESDF sequence=%lu frame=%s",
          static_cast<unsigned long>(product->product_sequence), product->grid.frame_id.c_str());
      },
      subscription_options);
    health_publisher_ =
      create_publisher<std_msgs::msg::String>("esdf_consumer/health", rclcpp::QoS(1).reliable());
    health_timer_ =
      create_wall_timer(std::chrono::seconds(1), [this]() { publishHealth(); }, query_group_);
    service_ = create_service<tsdf_esdf_msgs::srv::QueryEsdf>(
      query_service,
      [this](
        const std::shared_ptr<tsdf_esdf_msgs::srv::QueryEsdf::Request> request,
        std::shared_ptr<tsdf_esdf_msgs::srv::QueryEsdf::Response> response) {
        const auto start = std::chrono::steady_clock::now();
        consumer_.query(*request, response.get());
        const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::steady_clock::now() - start)
                               .count();
        ++queries_;
        if (response->accepted) {
          ++valid_queries_;
        } else {
          ++invalid_queries_;
        }
        query_latency_ns_.fetch_add(static_cast<std::uint64_t>(elapsed));
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "ESDF metrics received=%lu accepted=%lu rejected=%lu "
          "queries=%lu valid=%lu invalid=%lu mean_query_us=%.3f",
          static_cast<unsigned long>(received_products_.load()),
          static_cast<unsigned long>(store_.acceptedCount()),
          static_cast<unsigned long>(rejected_products_.load()),
          static_cast<unsigned long>(queries_.load()),
          static_cast<unsigned long>(valid_queries_.load()),
          static_cast<unsigned long>(invalid_queries_.load()),
          queries_.load() == 0u ? 0.0
                                : static_cast<double>(query_latency_ns_.load()) /
                                    static_cast<double>(queries_.load()) / 1000.0);
      },
      rclcpp::ServicesQoS(), query_group_);
    benchmark_timer_ = create_wall_timer(
      std::chrono::milliseconds(benchmark_period_ms_), [this]() { benchmarkOnce(); }, query_group_);
  }

private:
  static std::int64_t nowSteadyNanoseconds()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
  }

  void recordAcceptanceTiming(double capture_to_p2_ms, double replace_ms, double callback_ms)
  {
    std::lock_guard<std::mutex> lock(timing_mutex_);
    constexpr std::size_t kMaximumTimingSamples = 1000u;
    if (p0_to_p2_transport_ms_.size() >= kMaximumTimingSamples) {
      p0_to_p2_transport_ms_.erase(p0_to_p2_transport_ms_.begin());
      p2_replace_ms_.erase(p2_replace_ms_.begin());
      p2_callback_ms_.erase(p2_callback_ms_.begin());
    }
    p0_to_p2_transport_ms_.push_back(capture_to_p2_ms);
    p2_replace_ms_.push_back(replace_ms);
    p2_callback_ms_.push_back(callback_ms);
    if (p0_to_p2_transport_ms_.size() >= 100u && p0_to_p2_transport_ms_.size() % 100u == 0u) {
      const auto samples = p0_to_p2_transport_ms_.size();
      RCLCPP_INFO(
        get_logger(),
        "P0-P2 timing samples=%lu capture_to_p2_mean_ms=%.3f "
        "capture_to_p2_p95_ms=%.3f capture_to_p2_p99_ms=%.3f "
        "replace_mean_ms=%.3f replace_p95_ms=%.3f "
        "replace_p99_ms=%.3f callback_mean_ms=%.3f "
        "callback_p95_ms=%.3f callback_p99_ms=%.3f",
        static_cast<unsigned long>(samples), mean(p0_to_p2_transport_ms_),
        percentile(p0_to_p2_transport_ms_, 95u), percentile(p0_to_p2_transport_ms_, 99u),
        mean(p2_replace_ms_), percentile(p2_replace_ms_, 95u), percentile(p2_replace_ms_, 99u),
        mean(p2_callback_ms_), percentile(p2_callback_ms_, 95u), percentile(p2_callback_ms_, 99u));
    }
  }

  static double percentile(std::vector<double> values, std::size_t p)
  {
    std::sort(values.begin(), values.end());
    return values[(values.size() * p + 99u) / 100u - 1u];
  }

  static double mean(const std::vector<double> & values)
  {
    double total = 0.0;
    for (double value : values) total += value;
    return total / static_cast<double>(values.size());
  }

  void appendTimingSummary(
    std::ostringstream & text, const char * name, const std::vector<double> & values) const
  {
    if (values.size() < 100u) return;
    text << " " << name << "_samples=" << values.size() << "_mean_ms=" << mean(values)
         << "_p95_ms=" << percentile(values, 95u) << "_p99_ms=" << percentile(values, 99u);
  }

  void publishHealth()
  {
    const auto active = store_.acquire();
    const std::int64_t now_ns = nowSteadyNanoseconds();
    const std::int64_t accepted_ns = last_accept_steady_ns_.load();
    const std::int64_t received_ns = last_receive_steady_ns_.load();
    const auto ageMilliseconds = [now_ns](std::int64_t timestamp) {
      return timestamp == 0 ? -1 : (now_ns - timestamp) / 1000000;
    };
    tsdf_esdf_ros::EsdfConsumerHealthSnapshot health;
    health.received_products = received_products_.load();
    health.accepted_products = store_.acceptedCount();
    health.rejected_products = rejected_products_.load();
    health.last_received_age_ms = ageMilliseconds(received_ns);
    health.last_accepted_age_ms = ageMilliseconds(accepted_ns);
    health.stale_timeout_ms = stale_timeout_ms_;
    const char * state = tsdf_esdf_ros::toString(tsdf_esdf_ros::classifyEsdfConsumerHealth(health));
    std::ostringstream text;
    text << "state=" << state << " received=" << received_products_.load()
         << " accepted=" << store_.acceptedCount() << " rejected=" << rejected_products_.load()
         << " active_sequence=" << (active ? active->product_sequence : 0u)
         << " last_received_age_ms=" << health.last_received_age_ms
         << " last_accepted_age_ms=" << health.last_accepted_age_ms
         << " stale_timeout_ms=" << stale_timeout_ms_ << " last_rejection=\""
         << store_.lastRejection() << "\"" << " queries=" << queries_.load()
         << " valid_queries=" << valid_queries_.load()
         << " invalid_queries=" << invalid_queries_.load() << " mean_query_us="
         << (queries_.load() == 0u ? 0.0
                                   : static_cast<double>(query_latency_ns_.load()) /
                                       static_cast<double>(queries_.load()) / 1000.0);
    {
      std::lock_guard<std::mutex> lock(timing_mutex_);
      appendTimingSummary(text, "p0_capture_to_p2", p0_to_p2_transport_ms_);
      appendTimingSummary(text, "p2_replace", p2_replace_ms_);
      appendTimingSummary(text, "p2_callback", p2_callback_ms_);
    }
    if (active) {
      const auto & metadata = active->generation->metadata();
      text << " grid=" << metadata.nx << "x" << metadata.ny << "x" << metadata.nz
           << " voxel_size_m=" << metadata.voxel_size_m << " frame=" << metadata.frame_id
           << " configuration_id=" << active->configuration_id
           << " cache_generation=" << active->cache_generation;
    }
    std_msgs::msg::String message;
    message.data = text.str();
    health_publisher_->publish(message);
  }

  void benchmarkOnce()
  {
    const auto active = store_.acquire();
    if (!active) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000, "ESDF benchmark waiting for a product");
      return;
    }
    const std::string frame = active->generation->metadata().frame_id;
    const auto start = std::chrono::steady_clock::now();
    const tsdf_esdf::EsdfFieldQuery field_query(active->generation);
    const tsdf_esdf::Vec3f origin = active->generation->metadata().origin_m;
    volatile float checksum = 0.0f;
    std::uint64_t valid = 0u;
    std::uint64_t invalid = 0u;
    for (std::int64_t index = 0; index < benchmark_queries_; ++index) {
      const float phase = static_cast<float>(index % 1000) / 1000.0f;
      const tsdf_esdf::EsdfQueryResult result =
        field_query.query(tsdf_esdf::Vec3f{origin.x + phase, origin.y + phase, origin.z + phase});
      if (result.valid()) {
        ++valid;
        checksum += result.distance_m + result.gradient_m_inv.x;
      } else {
        ++invalid;
      }
    }
    const auto end = std::chrono::steady_clock::now();
    const double elapsed_ns = static_cast<double>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count());
    RCLCPP_INFO(
      get_logger(),
      "ESDF benchmark sequence=%lu frame=%s queries=%ld valid=%lu "
      "invalid=%lu total_ms=%.3f ns_per_query=%.1f checksum=%.6f",
      static_cast<unsigned long>(active->product_sequence), frame.c_str(),
      static_cast<long>(benchmark_queries_), static_cast<unsigned long>(valid),
      static_cast<unsigned long>(invalid), elapsed_ns / 1.0e6,
      elapsed_ns / static_cast<double>(benchmark_queries_), static_cast<double>(checksum));
  }

  tsdf_esdf_ros::EsdfGenerationStore store_;
  tsdf_esdf_ros::EsdfConsumer consumer_;
  rclcpp::Subscription<tsdf_esdf_msgs::msg::EsdfProduct>::SharedPtr subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_publisher_;
  rclcpp::TimerBase::SharedPtr health_timer_;
  rclcpp::Service<tsdf_esdf_msgs::srv::QueryEsdf>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr benchmark_timer_;
  std::int64_t expected_configuration_id_{0};
  std::int64_t benchmark_queries_{10000};
  std::int64_t benchmark_period_ms_{1000};
  std::int64_t stale_timeout_ms_{2000};
  std::atomic<std::uint64_t> received_products_{0u};
  std::atomic<std::uint64_t> rejected_products_{0u};
  std::atomic<std::uint64_t> queries_{0u};
  std::atomic<std::uint64_t> valid_queries_{0u};
  std::atomic<std::uint64_t> invalid_queries_{0u};
  std::atomic<std::uint64_t> query_latency_ns_{0u};
  std::atomic<std::int64_t> last_accept_steady_ns_{0};
  std::atomic<std::int64_t> last_receive_steady_ns_{0};
  mutable std::mutex timing_mutex_;
  std::vector<double> p0_to_p2_transport_ms_;
  std::vector<double> p2_replace_ms_;
  std::vector<double> p2_callback_ms_;
  rclcpp::CallbackGroup::SharedPtr ingestion_group_;
  rclcpp::CallbackGroup::SharedPtr query_group_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<EsdfConsumerNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
