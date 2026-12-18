// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ContactSensorData.hh>

#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "physics_sim/msg/gazebo_base_wrench.hpp"
#include "physics_sim/msg/gazebo_body_state.hpp"
#include "physics_sim/msg/gazebo_joint_command.hpp"
#include "physics_sim/msg/gazebo_link_state.hpp"
#include "physics_sim/msg/gazebo_world_state.hpp"
#include "physics_sim/srv/register_gazebo_body.hpp"
#include "physics_sim/srv/set_gazebo_joint_command.hpp"
#include "physics_sim/srv/set_gazebo_joints.hpp"

namespace physics_sim {
namespace gazebo {
namespace {

geometry_msgs::msg::Pose ToRosPose(const gz::math::Pose3d& pose) {
  geometry_msgs::msg::Pose result;
  result.position.x = pose.Pos().X();
  result.position.y = pose.Pos().Y();
  result.position.z = pose.Pos().Z();
  result.orientation.x = pose.Rot().X();
  result.orientation.y = pose.Rot().Y();
  result.orientation.z = pose.Rot().Z();
  result.orientation.w = pose.Rot().W();
  return result;
}

geometry_msgs::msg::Vector3 ToRosVector(const gz::math::Vector3d& vector) {
  geometry_msgs::msg::Vector3 result;
  result.x = vector.X();
  result.y = vector.Y();
  result.z = vector.Z();
  return result;
}

double Clamp(double value, double limit) {
  const double positive_limit = std::abs(limit);
  return std::clamp(value, -positive_limit, positive_limit);
}

}  // namespace

class GazeboPhysicsSystem final : public gz::sim::System,
                                  public gz::sim::ISystemConfigure,
                                  public gz::sim::ISystemPreUpdate,
                                  public gz::sim::ISystemPostUpdate {
 public:
  GazeboPhysicsSystem() = default;

  ~GazeboPhysicsSystem() override {
    if (executor_) {
      executor_->cancel();
    }
    if (executor_thread_.joinable()) {
      executor_thread_.join();
    }
  }

  void Configure(const gz::sim::Entity& entity,
                 const std::shared_ptr<const sdf::Element>&,
                 gz::sim::EntityComponentManager&,
                 gz::sim::EventManager&) override {
    world_entity_ = entity;
    rclcpp::NodeOptions node_options;
    node_options.use_global_arguments(false);
    node_ = std::make_shared<rclcpp::Node>(
      "physics_sim_gazebo_system", node_options);

    state_publisher_ = node_->create_publisher<msg::GazeboWorldState>(
        "/physics_sim/gazebo/world_state", rclcpp::SensorDataQoS());
    command_subscription_ = node_->create_subscription<msg::GazeboJointCommand>(
        "/physics_sim/gazebo/joint_command", rclcpp::SystemDefaultsQoS(),
        [this](const msg::GazeboJointCommand::SharedPtr command) {
          std::string error;
          if (!this->StoreJointCommand(*command, error)) {
            RCLCPP_ERROR(node_->get_logger(),
                         "Rejected command for '%s': %s",
                         command->body_name.c_str(), error.c_str());
          }
        });
    wrench_subscription_ = node_->create_subscription<msg::GazeboBaseWrench>(
        "/physics_sim/gazebo/base_wrench", rclcpp::SystemDefaultsQoS(),
        [this](const msg::GazeboBaseWrench::SharedPtr wrench) {
          std::lock_guard<std::mutex> lock(mutex_);
          pending_wrenches_[wrench->body_name] = *wrench;
        });

    register_service_ = node_->create_service<srv::RegisterGazeboBody>(
        "/physics_sim/gazebo/register_body",
        [this](const std::shared_ptr<srv::RegisterGazeboBody::Request> request,
               std::shared_ptr<srv::RegisterGazeboBody::Response> response) {
          const auto size = request->joint_names.size();
          if (request->kp.size() != size || request->kv.size() != size ||
              request->effort_limit.size() != size || request->damping.size() != size ||
              request->velocity_limit.size() != size) {
            response->success = false;
            response->message = "motor parameter arrays must match joint_names";
            return;
          }
          Registration registration;
          registration.joint_names = request->joint_names;
          registration.kp = request->kp;
          registration.kv = request->kv;
          registration.effort_limit = request->effort_limit;
          registration.damping = request->damping;
          registration.velocity_limit = request->velocity_limit;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            registrations_[request->body_name] = std::move(registration);
          }
          response->success = true;
          response->message = "registered";
        });

    command_service_ = node_->create_service<srv::SetGazeboJointCommand>(
        "/physics_sim/gazebo/set_joint_command",
        [this](const std::shared_ptr<srv::SetGazeboJointCommand::Request> request,
               std::shared_ptr<srv::SetGazeboJointCommand::Response> response) {
          response->success = this->StoreJointCommand(
              request->command, response->message);
          if (response->success) {
            response->message = "queued";
          }
        });

    set_joints_service_ = node_->create_service<srv::SetGazeboJoints>(
        "/physics_sim/gazebo/set_joints",
        [this](const std::shared_ptr<srv::SetGazeboJoints::Request> request,
               std::shared_ptr<srv::SetGazeboJoints::Response> response) {
          if (request->joint_names.size() != request->positions.size()) {
            response->success = false;
            response->message = "positions must match joint_names";
            return;
          }
          if (!request->velocities.empty() &&
              request->velocities.size() != request->joint_names.size()) {
            response->success = false;
            response->message = "velocities must be empty or match joint_names";
            return;
          }
          {
            std::lock_guard<std::mutex> lock(mutex_);
            pending_resets_[request->body_name] = *request;
          }
          response->success = true;
          response->message = "queued";
        });

    executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor_->add_node(node_);
    executor_thread_ = std::thread([this]() { executor_->spin(); });
    RCLCPP_INFO(node_->get_logger(), "Gazebo physics_sim System ready");
  }

  void PreUpdate(const gz::sim::UpdateInfo&,
                 gz::sim::EntityComponentManager& ecm) override {
    std::unordered_map<std::string, Registration> registrations;
    std::unordered_map<std::string, std::unordered_map<std::string, JointTarget>> commands;
    std::unordered_map<std::string, srv::SetGazeboJoints::Request> resets;
    std::unordered_map<std::string, msg::GazeboBaseWrench> wrenches;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      registrations = registrations_;
      commands = commands_;
      resets.swap(pending_resets_);
      wrenches.swap(pending_wrenches_);
    }

    for (const auto& [body_name, registration] : registrations) {
      const auto model_entity = ecm.EntityByComponents(
          gz::sim::components::Model(), gz::sim::components::Name(body_name));
      if (model_entity == gz::sim::kNullEntity) {
        continue;
      }
      gz::sim::Model model(model_entity);

      const auto reset_it = resets.find(body_name);
      if (reset_it != resets.end()) {
        const auto& reset = reset_it->second;
        for (std::size_t index = 0; index < reset.joint_names.size(); ++index) {
          const auto joint_entity = model.JointByName(ecm, reset.joint_names[index]);
          if (joint_entity == gz::sim::kNullEntity) {
            continue;
          }
          gz::sim::Joint joint(joint_entity);
          joint.ResetPosition(ecm, {reset.positions[index]});
          const double velocity = reset.velocities.empty() ? 0.0 : reset.velocities[index];
          joint.ResetVelocity(ecm, {velocity});
        }
      }

      const auto command_it = commands.find(body_name);
      if (command_it != commands.end()) {
        ApplyCommand(model, registration, command_it->second, ecm);
      }

      const auto wrench_it = wrenches.find(body_name);
      if (wrench_it != wrenches.end()) {
        const auto link_entity = model.CanonicalLink(ecm);
        if (link_entity != gz::sim::kNullEntity) {
          gz::sim::Link link(link_entity);
          const auto& wrench = wrench_it->second.wrench;
          link.AddWorldWrench(
              ecm,
              gz::math::Vector3d(wrench.force.x, wrench.force.y, wrench.force.z),
              gz::math::Vector3d(wrench.torque.x, wrench.torque.y, wrench.torque.z));
        }
      }

      for (const auto joint_entity : model.Joints(ecm)) {
        gz::sim::Joint joint(joint_entity);
        joint.EnablePositionCheck(ecm);
        joint.EnableVelocityCheck(ecm);
        joint.EnableTransmittedWrenchCheck(ecm);
      }
      for (const auto link_entity : model.Links(ecm)) {
        gz::sim::Link(link_entity).EnableVelocityChecks(ecm);
      }
    }
  }

  void PostUpdate(const gz::sim::UpdateInfo& info,
                  const gz::sim::EntityComponentManager& ecm) override {
    if (!state_publisher_ || info.iterations == last_published_iteration_) {
      return;
    }
    last_published_iteration_ = info.iterations;

    std::unordered_map<std::string, Registration> registrations;
    std::unordered_map<std::string, std::unordered_map<std::string, JointTarget>> commands;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      registrations = registrations_;
      commands = commands_;
    }

    msg::GazeboWorldState state;
    const auto sim_nanoseconds =
        std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    state.header.stamp.sec = static_cast<int32_t>(sim_nanoseconds / 1000000000LL);
    state.header.stamp.nanosec = static_cast<uint32_t>(sim_nanoseconds % 1000000000LL);
    state.header.frame_id = "world";
    state.iteration = info.iterations;

    for (const auto& [body_name, registration] : registrations) {
      const auto model_entity = ecm.EntityByComponents(
          gz::sim::components::Model(), gz::sim::components::Name(body_name));
      if (model_entity == gz::sim::kNullEntity) {
        continue;
      }
      gz::sim::Model model(model_entity);
      msg::GazeboBodyState body;
      body.name = body_name;
      body.base_pose = ToRosPose(gz::sim::worldPose(model_entity, ecm));
      body.joint_state.header = state.header;

      const auto canonical_entity = model.CanonicalLink(ecm);
      if (canonical_entity != gz::sim::kNullEntity) {
        gz::sim::Link canonical_link(canonical_entity);
        if (const auto velocity = canonical_link.WorldLinearVelocity(ecm)) {
          body.base_twist.linear = ToRosVector(*velocity);
        }
        if (const auto velocity = canonical_link.WorldAngularVelocity(ecm)) {
          body.base_twist.angular = ToRosVector(*velocity);
        }
      }

      const auto command_it = commands.find(body_name);
      for (std::size_t index = 0; index < registration.joint_names.size(); ++index) {
        const auto& joint_name = registration.joint_names[index];
        body.joint_state.name.push_back(joint_name);
        double position = 0.0;
        double velocity = 0.0;
        double effort = 0.0;
        const auto joint_entity = model.JointByName(ecm, joint_name);
        if (joint_entity != gz::sim::kNullEntity) {
          gz::sim::Joint joint(joint_entity);
          if (const auto values = joint.Position(ecm); values && !values->empty()) {
            position = values->front();
          }
          if (const auto values = joint.Velocity(ecm); values && !values->empty()) {
            velocity = values->front();
          }
        }
        if (command_it != commands.end()) {
          const auto target_it = command_it->second.find(joint_name);
          if (target_it != command_it->second.end()) {
            effort = AppliedEffort(registration, target_it->second, index, position, velocity);
          }
        }
        body.joint_state.position.push_back(position);
        body.joint_state.velocity.push_back(velocity);
        body.joint_state.effort.push_back(effort);
      }

      for (const auto link_entity : model.Links(ecm)) {
        gz::sim::Link link(link_entity);
        msg::GazeboLinkState link_state;
        link_state.name = link.Name(ecm).value_or("");
        link_state.pose = ToRosPose(gz::sim::worldPose(link_entity, ecm));
        if (const auto velocity = link.WorldLinearVelocity(ecm)) {
          link_state.twist.linear = ToRosVector(*velocity);
        }
        if (const auto velocity = link.WorldAngularVelocity(ecm)) {
          link_state.twist.angular = ToRosVector(*velocity);
        }
        if (const auto inertial = link.WorldInertial(ecm)) {
          link_state.mass = inertial->MassMatrix().Mass();
          body.mass += link_state.mass;
        }
        body.links.push_back(std::move(link_state));
      }
      state.bodies.push_back(std::move(body));
    }

    AppendContacts(state, ecm);

    state_publisher_->publish(state);
  }

 private:
  struct Registration {
    std::vector<std::string> joint_names;
    std::vector<double> kp;
    std::vector<double> kv;
    std::vector<double> effort_limit;
    std::vector<double> damping;
    std::vector<double> velocity_limit;
  };

  struct JointTarget {
    double value;
    uint8_t mode;
  };

  bool StoreJointCommand(
      const msg::GazeboJointCommand& command, std::string& error) {
    if (command.joint_names.size() != command.values.size() ||
        command.joint_names.size() != command.modes.size()) {
      error = "joint_names, values, and modes must have equal length";
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    auto& body_commands = commands_[command.body_name];
    for (std::size_t index = 0; index < command.joint_names.size(); ++index) {
      body_commands[command.joint_names[index]] =
          JointTarget{command.values[index], command.modes[index]};
    }
    return true;
  }

  static std::pair<std::string, std::string> BodyAndLink(
      const std::string& scoped_collision) {
    std::vector<std::string> parts;
    std::size_t start = 0;
    while (start <= scoped_collision.size()) {
      const auto end = scoped_collision.find("::", start);
      parts.push_back(scoped_collision.substr(start, end - start));
      if (end == std::string::npos) {
        break;
      }
      start = end + 2;
    }
    const std::string body = parts.empty() ? scoped_collision : parts.front();
    const std::string link = parts.size() >= 2 ? parts[parts.size() - 2] : "";
    return {body, link};
  }

  static void AppendContacts(
      msg::GazeboWorldState& state,
      const gz::sim::EntityComponentManager& ecm) {
    std::unordered_set<std::string> seen;
    ecm.Each<gz::sim::components::ContactSensorData>(
        [&state, &seen](const gz::sim::Entity&,
                        const gz::sim::components::ContactSensorData* data) {
          for (const auto& contact : data->Data().contact()) {
            const auto [body_a, link_a] = BodyAndLink(contact.collision1().name());
            const auto [body_b, link_b] = BodyAndLink(contact.collision2().name());
            for (int index = 0; index < contact.position_size(); ++index) {
              const auto& position = contact.position(index);
                const auto collision_a = contact.collision1().name();
                const auto collision_b = contact.collision2().name();
                const auto ordered_collisions = std::minmax(collision_a, collision_b);
              std::ostringstream key;
                key << ordered_collisions.first << '|' << ordered_collisions.second
                  << '|' << std::round(position.x() * 100000.0)
                  << '|' << std::round(position.y() * 100000.0)
                  << '|' << std::round(position.z() * 100000.0);
              if (!seen.insert(key.str()).second) {
                continue;
              }
              physics_sim_interfaces::msg::ContactInfo result;
              result.position.x = position.x();
              result.position.y = position.y();
              result.position.z = position.z();
              if (index < contact.normal_size()) {
                result.normal.x = contact.normal(index).x();
                result.normal.y = contact.normal(index).y();
                result.normal.z = contact.normal(index).z();
              }
              if (index < contact.wrench_size()) {
                const auto& wrench = contact.wrench(index).body_1_wrench();
                result.wrench.force.x = wrench.force().x();
                result.wrench.force.y = wrench.force().y();
                result.wrench.force.z = wrench.force().z();
                result.wrench.torque.x = wrench.torque().x();
                result.wrench.torque.y = wrench.torque().y();
                result.wrench.torque.z = wrench.torque().z();
              }
              result.body_a = body_a;
              result.body_b = body_b;
              result.link_a = link_a;
              result.link_b = link_b;
              result.frame_id = "world";
              state.contacts.push_back(std::move(result));
            }
          }
          return true;
        });
  }

  static double AppliedEffort(const Registration& registration,
                              const JointTarget& target,
                              std::size_t index, double position, double velocity) {
    double effort = 0.0;
    if (target.mode == msg::GazeboJointCommand::POSITION) {
      effort = registration.kp[index] * (target.value - position) -
               registration.kv[index] * velocity;
    } else if (target.mode == msg::GazeboJointCommand::VELOCITY) {
      const double target_velocity = Clamp(target.value, registration.velocity_limit[index]);
      effort = registration.kv[index] * (target_velocity - velocity) -
               registration.damping[index] * velocity;
    } else if (target.mode == msg::GazeboJointCommand::EFFORT) {
      effort = target.value;
    }
    return Clamp(effort, registration.effort_limit[index]);
  }

  static void ApplyCommand(const gz::sim::Model& model,
                           const Registration& registration,
                           const std::unordered_map<std::string, JointTarget>& commands,
                           gz::sim::EntityComponentManager& ecm) {
    for (std::size_t index = 0; index < registration.joint_names.size(); ++index) {
      const auto target_it = commands.find(registration.joint_names[index]);
      if (target_it == commands.end()) {
        continue;
      }
      const auto joint_entity = model.JointByName(ecm, registration.joint_names[index]);
      if (joint_entity == gz::sim::kNullEntity) {
        continue;
      }
      gz::sim::Joint joint(joint_entity);
      const auto position_values = joint.Position(ecm);
      const auto velocity_values = joint.Velocity(ecm);
      const double position = position_values && !position_values->empty()
                                  ? position_values->front()
                                  : 0.0;
      const double velocity = velocity_values && !velocity_values->empty()
                                  ? velocity_values->front()
                                  : 0.0;
      joint.SetForce(ecm, {AppliedEffort(registration, target_it->second, index, position, velocity)});
    }
  }

  gz::sim::Entity world_entity_{gz::sim::kNullEntity};
  uint64_t last_published_iteration_{std::numeric_limits<uint64_t>::max()};
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread executor_thread_;
  rclcpp::Publisher<msg::GazeboWorldState>::SharedPtr state_publisher_;
  rclcpp::Subscription<msg::GazeboJointCommand>::SharedPtr command_subscription_;
  rclcpp::Subscription<msg::GazeboBaseWrench>::SharedPtr wrench_subscription_;
  rclcpp::Service<srv::RegisterGazeboBody>::SharedPtr register_service_;
  rclcpp::Service<srv::SetGazeboJointCommand>::SharedPtr command_service_;
  rclcpp::Service<srv::SetGazeboJoints>::SharedPtr set_joints_service_;

  std::mutex mutex_;
  std::unordered_map<std::string, Registration> registrations_;
  std::unordered_map<std::string, std::unordered_map<std::string, JointTarget>> commands_;
  std::unordered_map<std::string, srv::SetGazeboJoints::Request> pending_resets_;
  std::unordered_map<std::string, msg::GazeboBaseWrench> pending_wrenches_;
};

}  // namespace gazebo
}  // namespace physics_sim

GZ_ADD_PLUGIN(
    physics_sim::gazebo::GazeboPhysicsSystem,
    gz::sim::System,
  gz::sim::ISystemConfigure,
  gz::sim::ISystemPreUpdate,
  gz::sim::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(
    physics_sim::gazebo::GazeboPhysicsSystem,
    "physics_sim::gazebo::GazeboPhysicsSystem")
