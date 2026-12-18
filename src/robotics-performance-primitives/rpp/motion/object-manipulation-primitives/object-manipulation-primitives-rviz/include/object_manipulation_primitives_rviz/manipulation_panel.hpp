// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef OBJECT_MANIPULATION_PRIMITIVES_RVIZ__MANIPULATION_PANEL_HPP_
#define OBJECT_MANIPULATION_PRIMITIVES_RVIZ__MANIPULATION_PANEL_HPP_

#include <QButtonGroup>
#include <QDialog>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QStringList>
#include <QTimer>
#include <QVBoxLayout>
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "controller_manager_msgs/msg/controller_manager_activity.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "object_manipulation_primitives_rviz/panel_status.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rclcpp/parameter_client.hpp"
#include "rviz_common/panel.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace object_manipulation_primitives_rviz
{

// Touch panel of the manipulation coordinator and the mode orchestrator.
//
// The object and placement-area buttons come from the coordinator's
// catalog_object_ids and placement_area_names parameters. The optional
// "Objects" entry of the panel configuration (a comma-separated list) limits and
// orders the object buttons.
class ManipulationPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit ManipulationPanel(QWidget * parent = nullptr);
  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void refreshState();
  void selectObject();
  void pickObject();
  void placeObject();
  void cancelOperation();
  void goHome();
  void releaseObject();
  void cleanupObjects();
  void runVla();
  void recoverHardware();
  void selectPlacementArea();
  void setVelocityMultiplier(int value);
  void setGraspCandidateCount(int value);
  void setMode();

private:
  friend class ManipulationPanelTest;
  using Trigger = std_srvs::srv::Trigger;
  using GetParameters = rcl_interfaces::srv::GetParameters;
  using ParameterMap = std::map<std::string, rclcpp::Parameter>;

  void buildUi();
  void createClients();
  void createSubscriptions();
  void createRobotEndpointClients();
  void createRobotEndpointSubscriptions();
  // Subscribe on the ROS node and run apply(panel, message) on the Qt thread.
  template <typename MessageT, typename ApplyT>
  typename rclcpp::Subscription<MessageT>::SharedPtr subscribe(
    const std::string & topic, const rclcpp::QoS & qos, ApplyT apply);
  void requestState();
  void applyState(const std::vector<rclcpp::Parameter> & parameters);
  void applyProviderState(const ParameterMap & state);
  void applyPlacementAreas(const ParameterMap & state);
  void applyObjectAvailability(const ParameterMap & state);
  void updateActionButtons(const QString & operation_state);
  void rebuildObjectButtons();
  void rebuildPlacementButtons(const std::vector<std::string> & names);
  void setCoordinatorParameters(const std::string & operation);
  void runCommand(const std::string & command);
  void showStatus(const QString & message, bool error = false);
  void setBusy(bool busy);
  void setParameter(const rclcpp::Parameter & parameter);
  void activateVelocityController();
  void enableDifferentialIk();
  void enableVelocityShaping();
  void finishRecovery(bool success, const QString & message);
  void applyControllerActivity(
    const controller_manager_msgs::msg::ControllerManagerActivity & message);
  void applyWrench(const geometry_msgs::msg::WrenchStamped & message);
  void applyEndEffectorPose(const geometry_msgs::msg::PoseStamped & message);
  void applyMotionError(const geometry_msgs::msg::TwistStamped & message);
  void applyMode(const QString & mode, const QString & status);
  void refreshRuntimeStates();
  bool vlaDeployed() const;
  bool vlaControlsLocked() const;
  bool coordinatorDeployed() const;
  void updateVlaButton();
  void requestVla(bool start);
  void applyVlaStatus(const Trigger::Response::SharedPtr & response, const QString & error);
  void resetVlaStatus();
  void configureRuntimeTargets(
    const GetParameters::Response::SharedPtr & response, const QString & error);
  template <typename ServiceT>
  void pollStatus(
    const typename rclcpp::Client<ServiceT>::SharedPtr & client, StatusRequest & state,
    const typename ServiceT::Request::SharedPtr & request, std::chrono::milliseconds interval,
    std::function<void(typename ServiceT::Response::SharedPtr, const QString &)> apply);

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::AsyncParametersClient> parameter_client_;
  rclcpp::Client<GetParameters>::SharedPtr runtime_config_client_;
  rclcpp::Client<GetParameters>::SharedPtr semantic_vision_parameters_;
  rclcpp::Client<GetParameters>::SharedPtr esdf_parameters_;
  StatusRequest runtime_config_request_;
  StatusRequest semantic_request_;
  StatusRequest esdf_request_;
  StatusRequest::Time runtime_next_send_{};
  QString semantic_endpoint_;
  bool mode_status_received_{false};
  bool mode_transitioning_{false};
  bool mode_request_pending_{false};
  QString pending_mode_target_;
  QString latest_post_request_mode_status_;
  bool vla_mode_ready_{false};
  bool semantic_disabled_{false};
  bool esdf_disabled_{false};
  StatusRequest vla_start_request_;
  StatusRequest vla_stop_request_;
  StatusRequest vla_status_request_;
  bool vla_active_{false};
  bool vla_status_known_{false};
  bool vla_stop_requested_{false};
  bool vla_stop_after_start_{false};
  bool vla_start_timeout_reported_{false};
  uint64_t vla_unresolved_starts_{0};
  std::map<std::string, rclcpp::Client<Trigger>::SharedPtr> command_clients_;
  QTimer * refresh_timer_{nullptr};
  bool refresh_pending_{false};
  StatusRequest::Time refresh_deadline_{};
  uint64_t refresh_generation_{0};
  bool applying_state_{false};
  bool busy_{false};
  bool action_running_{false};
  bool coordinator_command_pending_{false};
  bool coordinator_cancel_after_command_{false};
  bool coordinator_state_known_{false};
  StatusRequest::Time coordinator_state_time_{};
  bool coordinator_state_stale_{false};
  uint64_t coordinator_state_epoch_{0};
  QString selected_object_;
  QString selected_placement_area_;
  QStringList configured_objects_;
  std::string esdf_node_{"/panda_umi_arm_peg"};
  std::string recovery_service_{"/panda_umi/recover_hardware"};
  std::string controller_manager_{"/panda_umi/controller_manager"};
  std::string velocity_controller_{"arm_forward_velocity_controller"};
  std::string velocity_shaping_service_{"/panda_umi/arm_forward_velocity_controller/enable"};
  std::string hardware_interface_name_{"panda_umi_FrankaHardwareInterface"};
  std::string hardware_interface_label_{"FrankaHW Interface"};
  std::vector<std::string> catalog_objects_;
  std::vector<std::string> placement_area_names_;

  QWidget * object_buttons_{nullptr};
  QGridLayout * object_grid_{nullptr};
  QWidget * placement_buttons_{nullptr};
  QHBoxLayout * placement_layout_{nullptr};
  QLabel * selected_label_{nullptr};
  QLabel * executor_label_{nullptr};
  QLabel * state_label_{nullptr};
  QLabel * status_label_{nullptr};
  QLabel * mode_status_label_{nullptr};
  QLabel * vla_status_label_{nullptr};
  QLabel * velocity_label_{nullptr};
  QLabel * grasp_count_label_{nullptr};
  QWidget * controller_status_widget_{nullptr};
  QGridLayout * controller_status_layout_{nullptr};
  QLabel * hardware_status_label_{nullptr};
  QLabel * diff_ik_status_label_{nullptr};
  QLabel * velocity_shaping_status_label_{nullptr};
  QLabel * semantic_vision_status_label_{nullptr};
  QLabel * esdf_status_label_{nullptr};
  std::array<QLabel *, 3> force_labels_{};
  std::array<QLabel *, 3> torque_labels_{};
  QLabel * end_effector_pose_label_{nullptr};
  QLabel * motion_error_label_{nullptr};
  std::map<std::string, QLabel *> controller_status_labels_;
  QPushButton * pick_button_{nullptr};
  QPushButton * place_button_{nullptr};
  QPushButton * cancel_button_{nullptr};
  QPushButton * home_button_{nullptr};
  QPushButton * release_button_{nullptr};
  QPushButton * recover_button_{nullptr};
  QPushButton * cleanup_button_{nullptr};
  QPushButton * vla_button_{nullptr};
  QWidget * mode_buttons_{nullptr};
  QButtonGroup * mode_button_group_{nullptr};
  std::map<std::string, QPushButton *> mode_button_widgets_;
  QSlider * velocity_slider_{nullptr};
  QSlider * grasp_count_slider_{nullptr};
  rclcpp::Client<Trigger>::SharedPtr recovery_client_;
  rclcpp::Client<Trigger>::SharedPtr vla_start_client_;
  rclcpp::Client<Trigger>::SharedPtr vla_stop_client_;
  rclcpp::Client<Trigger>::SharedPtr vla_status_client_;
  std::map<std::string, rclcpp::Client<Trigger>::SharedPtr> mode_clients_;
  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_client_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr diff_ik_client_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr velocity_shaping_client_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr executor_ready_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_status_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr motion_error_subscription_;
  rclcpp::Subscription<controller_manager_msgs::msg::ControllerManagerActivity>::SharedPtr
    controller_activity_subscription_;
};

}  // namespace object_manipulation_primitives_rviz

#endif  // OBJECT_MANIPULATION_PRIMITIVES_RVIZ__MANIPULATION_PANEL_HPP_
