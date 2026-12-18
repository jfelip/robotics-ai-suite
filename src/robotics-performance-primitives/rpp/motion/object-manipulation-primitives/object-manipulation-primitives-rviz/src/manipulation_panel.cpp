// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "object_manipulation_primitives_rviz/manipulation_panel.hpp"

#include <QDialogButtonBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMetaObject>
#include <QPointer>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <type_traits>
#include <utility>

#include "pluginlib/class_list_macros.hpp"
#include "rcl_interfaces/msg/parameter_type.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"

namespace object_manipulation_primitives_rviz
{

namespace
{
constexpr char kCoordinatorNode[] = "/manipulation_coordinator";
constexpr char kModeOrchestratorNode[] = "/mode_orchestrator";
constexpr char kExecutorReadyTopic[] = "/action_chunk_executor/ready";
constexpr char kExternalWrenchTopic[] = "/manipulation_coordinator/zeroed_wrench";
constexpr char kEndEffectorPoseTopic[] = "/manipulation_coordinator/end_effector_pose";
constexpr char kMotionErrorTopic[] = "/manipulation_coordinator/motion_error";
// Default endpoints of the hardware recovery sequence and status displays
// (overridable via RViz panel config keys: EsdfNode, RecoveryService,
// ControllerManager, VelocityController, VelocityShapingService,
// HardwareInterfaceName, HardwareInterfaceLabel).
constexpr char kDefaultEsdfNode[] = "/panda_umi_arm_peg";
constexpr char kDefaultRecoveryService[] = "/panda_umi/recover_hardware";
constexpr char kDefaultControllerManager[] = "/panda_umi/controller_manager";
constexpr char kDefaultVelocityController[] = "arm_forward_velocity_controller";
constexpr char kDefaultVelocityShapingService[] = "/panda_umi/arm_forward_velocity_controller/enable";
constexpr char kDefaultHardwareInterfaceName[] = "panda_umi_FrankaHardwareInterface";
constexpr char kDefaultHardwareInterfaceLabel[] = "FrankaHW Interface";
constexpr char kVlaStartService[] = "/fr3_vla_pi05_leader/start_inference";
constexpr char kVlaStopService[] = "/fr3_vla_pi05_leader/stop_inference";
constexpr char kVlaStatusService[] = "/fr3_vla_pi05_leader/get_status";
const std::vector<std::string> kStateParameters = {
  "operation_state",      "status_message",        "diff_ik_active",     "velocity_shaping_active",
  "placement_area_names", "placement_area_colors", "catalog_object_ids", "available_object_ids"};

struct ControlMode
{
  const char * name;
  const char * label;
};
// The orchestrator's control modes, labelled by what each one configures.
constexpr ControlMode kModes[] = {
  {"joint_velocity_esdf", "Joint Vel\nESDF ON\nSemantic processing ON"},
  {"joint_velocity", "Joint Vel\nESDF OFF\nSemantic processing ON"},
  {"joint_impedance", "Joint Imp\nESDF OFF\nSemantic processing OFF"},
};

bool readStringArray(
  const std::map<std::string, rclcpp::Parameter> & state, const std::string & name,
  std::vector<std::string> & values)
{
  const auto it = state.find(name);
  if (it == state.end() || it->second.get_type() != rclcpp::PARAMETER_STRING_ARRAY) {
    return false;
  }
  values = it->second.as_string_array();
  return true;
}

QString areaButtonStyle(const std::vector<double> & colors, std::size_t index)
{
  std::array<int, 4> rgba{};
  for (std::size_t channel = 0; channel < rgba.size(); ++channel) {
    rgba[channel] = static_cast<int>(std::clamp(colors[index * 4 + channel] * 255.0, 0.0, 255.0));
  }
  return QString(
           "QPushButton { background: rgba(%1, %2, %3, %4); color: %5; }"
           "QPushButton:checked { border: 2px solid #1769aa; }")
    .arg(rgba[0])
    .arg(rgba[1])
    .arg(rgba[2])
    .arg(rgba[3])
    .arg((rgba[0] + rgba[1] + rgba[2]) > 360 ? "#17212b" : "#ffffff");
}

// Detach the buttons at once, so findChildren no longer returns them, and delete them later.
void removeButtons(QWidget * parent)
{
  for (auto * button : parent->findChildren<QPushButton *>()) {
    button->setParent(nullptr);
    button->deleteLater();
  }
}

// Read the semantic detector node from the orchestrator's parameters; return the failure.
QString semanticEndpoint(
  const rcl_interfaces::srv::GetParameters::Response::SharedPtr & response, QString & target)
{
  if (
    !response || response->values.empty() ||
    response->values[0].type != rcl_interfaces::msg::ParameterType::PARAMETER_STRING) {
    return "MISSING/INVALID semantic_detector_node";
  }
  target = QString::fromStdString(response->values[0].string_value).trimmed();
  while (target.endsWith('/')) target.chop(1);
  if (target.isEmpty()) {
    return "MISSING/INVALID semantic_detector_node";
  }
  if (!target.startsWith('/')) target.prepend('/');
  target += "/get_parameters";
  return {};
}

QString statusBoxStyle(const QString & tone)
{
  if (tone == "error") {
    return "QLabel { background: #fff0f0; border: 1px solid #df9b9b; border-left: 5px solid "
           "#c93636; "
           "border-radius: 5px; padding: 9px 10px; color: #8e2424; font-weight: 600; }";
  }
  if (tone == "warning") {
    return "QLabel { background: #fff8e6; border: 1px solid #e2c477; border-left: 5px solid "
           "#c28a16; "
           "border-radius: 5px; padding: 9px 10px; color: #76530b; font-weight: 600; }";
  }
  if (tone == "success") {
    return "QLabel { background: #edf8f0; border: 1px solid #a9cfb1; border-left: 5px solid "
           "#2e8b57; "
           "border-radius: 5px; padding: 9px 10px; color: #21643d; font-weight: 600; }";
  }
  return "QLabel { background: #edf5fc; border: 1px solid #a9c6df; border-left: 5px solid #39739d; "
         "border-radius: 5px; padding: 9px 10px; color: #285474; font-weight: 600; }";
}

QString operationStateTone(const QString & state)
{
  if (
    state.contains("ERROR", Qt::CaseInsensitive) || state.contains("FAIL", Qt::CaseInsensitive) ||
    state.contains("FAULT", Qt::CaseInsensitive)) {
    return "error";
  }
  if (state == "HELD" || state == "READY" || state == "IDLE" || state == "SUCCEEDED") {
    return "success";
  }
  if (state == "PICKING" || state == "PLACING" || state == "RECOVERING") {
    return "warning";
  }
  return "info";
}

void setStatusLabel(QLabel * label, const StatusDisplay & status, const QString & endpoint = {})
{
  label->setText(status.text);
  label->setStyleSheet(statusBoxStyle(status.tone));
  label->setToolTip(endpoint + (status.detail.isEmpty() ? QString() : "\n" + status.detail));
}

QString lifecycleStateTone(const QString & state)
{
  if (state == "active") {
    return "success";
  }
  if (state == "error" || state == "finalized") {
    return "error";
  }
  if (state == "activating" || state == "deactivating" || state == "configuring") {
    return "warning";
  }
  return "info";
}

QString hardwareStateTone(const QString & state)
{
  if (state == "active") {
    return "success";
  }
  if (state == "activating" || state == "deactivating" || state == "configuring") {
    return "warning";
  }
  return "error";
}

QString wrenchValueStyle(const QString & color)
{
  return QString(
           "QLabel { background: #f8fafc; border: 1px solid %1; border-top: 4px solid %1; "
           "border-radius: 5px; padding: 3px 6px; color: %2; font-size: 9pt; "
           "font-weight: 700; }")
    .arg(color, color);
}
}  // namespace

ManipulationPanel::ManipulationPanel(QWidget * parent) : rviz_common::Panel(parent) { buildUi(); }

void ManipulationPanel::buildUi()
{
  auto * content = new QWidget(this);
  auto * root = new QVBoxLayout(content);
  root->setContentsMargins(10, 10, 10, 10);
  root->setSpacing(10);
  setStyleSheet(
    "QGroupBox { border: 1px solid #c7d0d9; border-radius: 6px; margin-top: 10px; "
    "padding: 12px 8px 8px 8px; font-weight: 600; color: #263746; }"
    "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; "
    "background: #f4f7fa; }"
    "QPushButton { background: #ffffff; border: 1px solid #aebbc8; border-radius: 5px; "
    "padding: 8px 12px; color: #243746; font-size: 12pt; font-weight: 600; }"
    "QPushButton:hover { background: #eaf3fb; border-color: #39739d; }"
    "QPushButton:pressed { background: #d7e8f5; }"
    "QPushButton:checked { background: #d8eee0; color: #185c35; border: 2px solid #2e8b57; }"
    "QPushButton:checked:hover { background: #c9e6d3; }"
    "QPushButton:disabled { background: #dfe3e7; color: #7a858d; border: 2px solid #b4bdc4; }"
    "QPushButton[role=primary] { background: #1769aa; color: white; border-color: #1769aa; }"
    "QPushButton[role=primary]:hover { background: #12558b; }"
    "QPushButton[role=primary]:disabled { background: #aebdca; color: #eef3f6; border-color: "
    "#9eabb5; }"
    "QPushButton[role=danger] { color: #a52d2d; border-color: #d99b9b; }"
    "QPushButton[role=danger]:hover { background: #fff0f0; border-color: #c93636; }"
    "QPushButton[role=danger]:disabled { background: #dfe3e7; color: #7a858d; border-color: "
    "#b4bdc4; }"
    "QPushButton[role=utility] { background: #eef5f1; border-color: #a9c8b5; }"
    "QPushButton[role=utility]:hover { background: #dcefe3; border-color: #4b9567; }"
    "QPushButton[role=utility]:checked { background: #c9e6d3; color: #185c35; border: 2px solid "
    "#2e8b57; }"
    "QPushButton[role=utility]:checked:hover { background: #b8ddc5; border-color: #21643d; }"
    "QPushButton[role=utility]:disabled { background: #dfe3e7; color: #7a858d; border-color: "
    "#b4bdc4; }"
    "QLabel#sectionStatus { color: #536575; }");
  auto * title = new QLabel("Object manipulation", this);
  title->setStyleSheet("font-size: 18pt; font-weight: 700; color: #203444;");
  root->addWidget(title);

  selected_label_ = new QLabel("Touch an object to begin", this);
  selected_label_->setStyleSheet("font-size: 13pt; font-weight: 600; color: #1769aa;");
  root->addWidget(selected_label_);

  auto * status_group = new QGroupBox("Status", this);
  auto * status_layout = new QGridLayout(status_group);
  status_layout->setContentsMargins(8, 4, 8, 8);
  status_layout->setSpacing(6);
  state_label_ = new QLabel("State: waiting for coordinator", status_group);
  state_label_->setStyleSheet(statusBoxStyle("info"));
  executor_label_ = new QLabel("Executor: waiting for action-chunk executor", status_group);
  executor_label_->setStyleSheet(statusBoxStyle("info"));
  status_label_ = new QLabel("Start manipulation coordinator to enable actions", status_group);
  status_label_->setWordWrap(true);
  status_label_->setStyleSheet(statusBoxStyle("info"));
  status_layout->addWidget(state_label_, 0, 0);
  status_layout->addWidget(executor_label_, 0, 1);
  status_layout->addWidget(status_label_, 0, 2);
  root->addWidget(status_group);

  auto * mode_group = new QGroupBox("Control mode", this);
  // The status sits above the buttons, so the three-line button labels get the full width.
  auto * mode_layout = new QVBoxLayout(mode_group);
  mode_layout->setSpacing(8);
  mode_status_label_ = new QLabel("Mode: waiting for orchestrator", mode_group);
  mode_status_label_->setTextFormat(Qt::PlainText);
  mode_status_label_->setWordWrap(true);
  mode_status_label_->setStyleSheet(statusBoxStyle("info"));
  mode_layout->addWidget(mode_status_label_);
  mode_buttons_ = new QWidget(mode_group);
  mode_button_group_ = new QButtonGroup(mode_buttons_);
  mode_button_group_->setExclusive(true);
  auto * mode_button_layout = new QHBoxLayout(mode_buttons_);
  mode_button_layout->setContentsMargins(0, 0, 0, 0);
  for (const auto & mode : kModes) {
    auto * button = new QPushButton(mode.label, mode_buttons_);
    button->setCheckable(true);
    button->setMinimumHeight(84);
    button->setProperty("mode", QString(mode.name));
    button->setToolTip(QString(kModeOrchestratorNode) + "/" + mode.name);
    mode_button_group_->addButton(button);
    mode_button_layout->addWidget(button);
    mode_button_widgets_[mode.name] = button;
    connect(button, &QPushButton::clicked, this, &ManipulationPanel::setMode);
  }
  mode_layout->addWidget(mode_buttons_);
  root->addWidget(mode_group);

  auto * controller_group = new QGroupBox("Controller manager", this);
  auto * controller_layout = new QVBoxLayout(controller_group);
  controller_layout->setContentsMargins(8, 4, 8, 8);
  controller_layout->setSpacing(6);
  controller_status_widget_ = new QWidget(controller_group);
  controller_status_layout_ = new QGridLayout(controller_status_widget_);
  controller_status_layout_->setContentsMargins(0, 0, 0, 0);
  auto * waiting_label = new QLabel("Controllers: waiting for activity", controller_status_widget_);
  waiting_label->setStyleSheet(statusBoxStyle("info"));
  controller_status_labels_["__waiting__"] = waiting_label;
  controller_status_layout_->addWidget(waiting_label, 0, 0);
  hardware_status_label_ = new QLabel("Waiting for hardware activity", controller_status_widget_);
  hardware_status_label_->setStyleSheet(statusBoxStyle("info"));
  controller_layout->addWidget(controller_status_widget_);
  controller_status_layout_->addWidget(hardware_status_label_, 0, 1);
  auto * motion_interface_widget = new QWidget(controller_group);
  auto * motion_interface_layout = new QGridLayout(motion_interface_widget);
  motion_interface_layout->setContentsMargins(0, 0, 0, 0);
  motion_interface_layout->setSpacing(6);
  diff_ik_status_label_ = new QLabel("Differential IK: UNKNOWN", motion_interface_widget);
  diff_ik_status_label_->setStyleSheet(statusBoxStyle("info"));
  velocity_shaping_status_label_ = new QLabel("Velocity shaping: UNKNOWN", motion_interface_widget);
  velocity_shaping_status_label_->setStyleSheet(statusBoxStyle("info"));
  motion_interface_layout->addWidget(diff_ik_status_label_, 0, 0);
  motion_interface_layout->addWidget(velocity_shaping_status_label_, 0, 1);
  semantic_vision_status_label_ = new QLabel("Semantic vision: UNKNOWN", motion_interface_widget);
  semantic_vision_status_label_->setStyleSheet(statusBoxStyle("info"));
  esdf_status_label_ = new QLabel("FastDense ESDF: UNKNOWN", motion_interface_widget);
  esdf_status_label_->setStyleSheet(statusBoxStyle("info"));
  for (auto * label : {semantic_vision_status_label_, esdf_status_label_}) {
    label->setTextFormat(Qt::PlainText);
    label->setWordWrap(true);
  }
  motion_interface_layout->addWidget(semantic_vision_status_label_, 1, 0);
  motion_interface_layout->addWidget(esdf_status_label_, 1, 1);
  controller_layout->addWidget(motion_interface_widget);
  root->addWidget(controller_group);

  auto * wrench_group = new QGroupBox("End effector", this);
  auto * wrench_layout = new QGridLayout(wrench_group);
  wrench_layout->setContentsMargins(8, 4, 8, 8);
  wrench_layout->setSpacing(6);
  const std::array<QString, 3> axis_names = {"X", "Y", "Z"};
  const std::array<QString, 3> axis_colors = {"#c93636", "#2e8b57", "#3973c6"};
  for (std::size_t axis = 0; axis < axis_names.size(); ++axis) {
    force_labels_[axis] = new QLabel("F" + axis_names[axis] + ": -- N", wrench_group);
    torque_labels_[axis] = new QLabel("T" + axis_names[axis] + ": -- Nm", wrench_group);
    force_labels_[axis]->setAlignment(Qt::AlignCenter);
    torque_labels_[axis]->setAlignment(Qt::AlignCenter);
    force_labels_[axis]->setStyleSheet(wrenchValueStyle(axis_colors[axis]));
    torque_labels_[axis]->setStyleSheet(wrenchValueStyle(axis_colors[axis]));
    wrench_layout->addWidget(force_labels_[axis], 0, static_cast<int>(axis));
    wrench_layout->addWidget(torque_labels_[axis], 1, static_cast<int>(axis));
  }
  end_effector_pose_label_ = new QLabel("Pose: waiting for coordinator", wrench_group);
  end_effector_pose_label_->setWordWrap(true);
  end_effector_pose_label_->setStyleSheet(statusBoxStyle("info"));
  wrench_layout->addWidget(end_effector_pose_label_, 2, 0, 1, 3);
  motion_error_label_ = new QLabel("Motion error: no active target", wrench_group);
  motion_error_label_->setWordWrap(true);
  motion_error_label_->setStyleSheet(statusBoxStyle("info"));
  wrench_layout->addWidget(motion_error_label_, 3, 0, 1, 3);
  root->addWidget(wrench_group);

  auto * object_group = new QGroupBox("Object", this);
  object_buttons_ = new QWidget(object_group);
  object_grid_ = new QGridLayout(object_buttons_);
  object_grid_->setContentsMargins(0, 0, 0, 0);
  object_grid_->setSpacing(8);
  auto * object_layout = new QVBoxLayout(object_group);
  object_layout->setContentsMargins(8, 4, 8, 4);
  object_layout->addWidget(object_buttons_);
  root->addWidget(object_group);

  auto * placement_group = new QGroupBox("Placement area", this);
  placement_layout_ = new QHBoxLayout(placement_group);
  placement_layout_->setSpacing(8);
  placement_buttons_ = placement_group;
  root->addWidget(placement_group);

  auto * velocity_group = new QGroupBox("Velocity", this);
  auto * velocity_layout = new QHBoxLayout(velocity_group);
  velocity_layout->setSpacing(10);
  velocity_slider_ = new QSlider(Qt::Horizontal, velocity_group);
  velocity_slider_->setRange(0, 300);
  velocity_slider_->setValue(100);
  velocity_slider_->setMinimumWidth(180);
  velocity_label_ = new QLabel("100%", velocity_group);
  velocity_layout->addWidget(velocity_slider_);
  velocity_layout->addWidget(velocity_label_);
  connect(
    velocity_slider_, &QSlider::valueChanged, this, &ManipulationPanel::setVelocityMultiplier);

  auto * grasp_group = new QGroupBox("Grasp candidates", this);
  auto * grasp_layout = new QHBoxLayout(grasp_group);
  grasp_layout->setSpacing(10);
  grasp_count_slider_ = new QSlider(Qt::Horizontal, grasp_group);
  grasp_count_slider_->setRange(1, 8);
  grasp_count_slider_->setValue(3);
  grasp_count_slider_->setMinimumWidth(180);
  grasp_count_label_ = new QLabel("3", grasp_group);
  grasp_layout->addWidget(grasp_count_slider_);
  grasp_layout->addWidget(grasp_count_label_);
  connect(
    grasp_count_slider_, &QSlider::valueChanged, this, &ManipulationPanel::setGraspCandidateCount);
  auto * tuning_row = new QWidget(this);
  auto * tuning_layout = new QHBoxLayout(tuning_row);
  tuning_layout->setContentsMargins(0, 0, 0, 0);
  tuning_layout->setSpacing(8);
  tuning_layout->addWidget(velocity_group);
  tuning_layout->addWidget(grasp_group);
  root->addWidget(tuning_row);

  auto * action_group = new QGroupBox("Actions", this);
  auto * actions = new QGridLayout(action_group);
  actions->setContentsMargins(8, 4, 8, 4);
  actions->setSpacing(8);
  pick_button_ = new QPushButton("Pick", action_group);
  place_button_ = new QPushButton("Place here", action_group);
  cancel_button_ = new QPushButton("Cancel", action_group);
  home_button_ = new QPushButton("Go home", action_group);
  release_button_ = new QPushButton("Release", action_group);
  recover_button_ = new QPushButton("Recover hardware", action_group);
  cleanup_button_ = new QPushButton("Clean up table", action_group);
  vla_button_ = new QPushButton("Run VLA", action_group);
  vla_button_->setEnabled(false);
  vla_button_->setToolTip(
    "Requires Joint Impedance, ESDF OFF and Semantic processing OFF. "
    "Starts the VLA using its deployment configuration (which may enable robot motion).");
  pick_button_->setProperty("role", "primary");
  place_button_->setProperty("role", "primary");
  cancel_button_->setProperty("role", "danger");
  home_button_->setProperty("role", "utility");
  release_button_->setProperty("role", "utility");
  recover_button_->setProperty("role", "utility");
  for (auto * button :
       {pick_button_, place_button_, cancel_button_, home_button_, release_button_, recover_button_,
        cleanup_button_, vla_button_}) {
    button->setMinimumHeight(64);
  }
  actions->addWidget(pick_button_, 0, 0);
  actions->addWidget(place_button_, 0, 1);
  actions->addWidget(home_button_, 0, 2);
  actions->addWidget(release_button_, 1, 0);
  actions->addWidget(cancel_button_, 1, 1);
  actions->addWidget(recover_button_, 1, 2);
  actions->addWidget(cleanup_button_, 2, 0, 1, 2);
  actions->addWidget(vla_button_, 2, 2);
  vla_status_label_ = new QLabel("VLA: waiting for status", action_group);
  vla_status_label_->setWordWrap(true);
  vla_status_label_->setStyleSheet(statusBoxStyle("info"));
  actions->addWidget(vla_status_label_, 3, 0, 1, 3);
  place_button_->setEnabled(false);
  cancel_button_->setEnabled(false);
  release_button_->setEnabled(false);
  root->addWidget(action_group);

  root->addStretch();

  auto * scroll_area = new QScrollArea(this);
  scroll_area->setWidget(content);
  scroll_area->setWidgetResizable(true);
  scroll_area->setFrameShape(QFrame::NoFrame);
  scroll_area->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  scroll_area->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
  auto * outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  outer->addWidget(scroll_area);

  connect(pick_button_, &QPushButton::clicked, this, &ManipulationPanel::pickObject);
  connect(place_button_, &QPushButton::clicked, this, &ManipulationPanel::placeObject);
  connect(cancel_button_, &QPushButton::clicked, this, &ManipulationPanel::cancelOperation);
  connect(home_button_, &QPushButton::clicked, this, &ManipulationPanel::goHome);
  connect(release_button_, &QPushButton::clicked, this, &ManipulationPanel::releaseObject);
  connect(recover_button_, &QPushButton::clicked, this, &ManipulationPanel::recoverHardware);
  connect(cleanup_button_, &QPushButton::clicked, this, &ManipulationPanel::cleanupObjects);
  connect(vla_button_, &QPushButton::clicked, this, &ManipulationPanel::runVla);
}

void ManipulationPanel::onInitialize()
{
  auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction) {
    showStatus("RViz ROS node is unavailable", true);
    return;
  }
  node_ = abstraction->get_raw_node();
  createClients();
  createSubscriptions();
  setStatusLabel(
    semantic_vision_status_label_, {"Semantic vision: DISCOVERING TARGET", "info", {}},
    QString::fromStdString(runtime_config_client_->get_service_name()));
  if (!selected_object_.isEmpty()) {
    setParameter(rclcpp::Parameter("requested_object_id", selected_object_.toStdString()));
  }
  refresh_timer_ = new QTimer(this);
  connect(refresh_timer_, &QTimer::timeout, this, &ManipulationPanel::refreshState);
  refresh_timer_->start(500);
  refreshState();
}

void ManipulationPanel::createClients()
{
  parameter_client_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, kCoordinatorNode);
  runtime_config_client_ =
    node_->create_client<GetParameters>(std::string(kModeOrchestratorNode) + "/get_parameters");
  for (const auto & command : {"pick", "place", "cancel", "home", "release", "cleanup"}) {
    command_clients_[command] =
      node_->create_client<Trigger>(std::string(kCoordinatorNode) + "/" + command);
  }
  for (const auto & mode : kModes) {
    mode_clients_[mode.name] =
      node_->create_client<Trigger>(std::string(kModeOrchestratorNode) + "/" + mode.name);
  }
  vla_start_client_ = node_->create_client<Trigger>(kVlaStartService);
  vla_stop_client_ = node_->create_client<Trigger>(kVlaStopService);
  vla_status_client_ = node_->create_client<Trigger>(kVlaStatusService);
  createRobotEndpointClients();
}

void ManipulationPanel::createRobotEndpointClients()
{
  esdf_request_.reset();
  esdf_disabled_ = false;
  updateVlaButton();
  esdf_parameters_ =
    node_->create_client<GetParameters>(esdf_node_ + "/get_parameters");
  recovery_client_ = node_->create_client<Trigger>(recovery_service_);
  switch_client_ = node_->create_client<controller_manager_msgs::srv::SwitchController>(
    controller_manager_ + "/switch_controller");
  diff_ik_client_ = node_->create_client<std_srvs::srv::SetBool>(
    controller_manager_ + "/arm_ik_enable");
  velocity_shaping_client_ = node_->create_client<std_srvs::srv::SetBool>(velocity_shaping_service_);
}

template <typename MessageT, typename ApplyT>
typename rclcpp::Subscription<MessageT>::SharedPtr ManipulationPanel::subscribe(
  const std::string & topic, const rclcpp::QoS & qos, ApplyT apply)
{
  return node_->create_subscription<MessageT>(
    topic, qos,
    [panel = QPointer<ManipulationPanel>(this), apply](const typename MessageT::SharedPtr message) {
      if (!panel) return;
      // ROS callbacks run on the executor thread; widgets change only on the Qt thread.
      QMetaObject::invokeMethod(
        panel,
        [panel, apply, message]() {
          if (panel) apply(*panel, *message);
        },
        Qt::QueuedConnection);
    });
}

void ManipulationPanel::createSubscriptions()
{
  using std_msgs::msg::Bool;
  using std_msgs::msg::String;
  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  const auto latest = rclcpp::QoS(1).best_effort();
  mode_subscription_ = subscribe<String>(
    std::string(kModeOrchestratorNode) + "/active_mode", latched,
    [](ManipulationPanel & panel, const String & message) {
      panel.applyMode(QString::fromStdString(message.data), "");
    });
  mode_status_subscription_ = subscribe<String>(
    std::string(kModeOrchestratorNode) + "/status", latched,
    [](ManipulationPanel & panel, const String & message) {
      panel.applyMode("", QString::fromStdString(message.data));
    });
  executor_ready_subscription_ = subscribe<Bool>(
    kExecutorReadyTopic, latched, [](ManipulationPanel & panel, const Bool & message) {
      panel.executor_label_->setText(message.data ? "Executor: READY" : "Executor: NOT READY");
      panel.executor_label_->setStyleSheet(statusBoxStyle(message.data ? "success" : "error"));
    });
  wrench_subscription_ = subscribe<geometry_msgs::msg::WrenchStamped>(
    kExternalWrenchTopic, latest,
    [](ManipulationPanel & panel, const auto & message) { panel.applyWrench(message); });
  pose_subscription_ = subscribe<geometry_msgs::msg::PoseStamped>(
    kEndEffectorPoseTopic, latest,
    [](ManipulationPanel & panel, const auto & message) { panel.applyEndEffectorPose(message); });
  motion_error_subscription_ = subscribe<geometry_msgs::msg::TwistStamped>(
    kMotionErrorTopic, latest,
    [](ManipulationPanel & panel, const auto & message) { panel.applyMotionError(message); });
  createRobotEndpointSubscriptions();
}

void ManipulationPanel::createRobotEndpointSubscriptions()
{
  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  controller_activity_subscription_ =
    subscribe<controller_manager_msgs::msg::ControllerManagerActivity>(
      controller_manager_ + "/activity", latched,
      [](ManipulationPanel & panel, const auto & message) {
        panel.applyControllerActivity(message);
      });
}

void ManipulationPanel::applyControllerActivity(
  const controller_manager_msgs::msg::ControllerManagerActivity & message)
{
  for (const auto & entry : controller_status_labels_) {
    entry.second->setVisible(false);
  }
  for (const auto & controller : message.controllers) {
    const QString name = QString::fromStdString(controller.name);
    const QString state = QString::fromStdString(controller.state.label);
    auto label_it = controller_status_labels_.find(controller.name);
    if (label_it == controller_status_labels_.end()) {
      auto * label = new QLabel(controller_status_widget_);
      label->setWordWrap(true);
      const auto index = static_cast<int>(controller_status_labels_.size()) - 1;
      controller_status_layout_->addWidget(label, index / 2, index % 2);
      label_it = controller_status_labels_.emplace(controller.name, label).first;
    }
    label_it->second->setText(name + ": " + state);
    label_it->second->setStyleSheet(statusBoxStyle(lifecycleStateTone(state)));
    label_it->second->setVisible(true);
  }
  controller_status_layout_->addWidget(
    hardware_status_label_, static_cast<int>(message.controllers.size()) / 2,
    static_cast<int>(message.controllers.size()) % 2);
  auto waiting_it = controller_status_labels_.find("__waiting__");
  if (waiting_it != controller_status_labels_.end()) {
    waiting_it->second->setVisible(message.controllers.empty());
  }

  QString hardware_text;
  QString hardware_tone = "success";
  if (message.hardware_components.empty()) {
    hardware_text = "No components reported";
    hardware_tone = "error";
  } else {
    QStringList components;
    for (const auto & component : message.hardware_components) {
      const QString state = QString::fromStdString(component.state.label);
      const QString name =
        (!hardware_interface_name_.empty() && component.name == hardware_interface_name_)
          ? QString::fromStdString(hardware_interface_label_)
          : QString::fromStdString(component.name);
      components.append(name + " - " + state);
      const QString tone = hardwareStateTone(state);
      if (tone == "error") {
        hardware_tone = "error";
      } else if (tone == "warning" && hardware_tone != "error") {
        hardware_tone = "warning";
      }
    }
    hardware_text += components.join("; ");
  }
  hardware_status_label_->setText(hardware_text);
  hardware_status_label_->setStyleSheet(statusBoxStyle(hardware_tone));
}

void ManipulationPanel::applyWrench(const geometry_msgs::msg::WrenchStamped & message)
{
  const std::array<double, 3> force = {
    message.wrench.force.x, message.wrench.force.y, message.wrench.force.z};
  const std::array<double, 3> torque = {
    message.wrench.torque.x, message.wrench.torque.y, message.wrench.torque.z};
  const std::array<QString, 3> force_units = {" N", " N", " N"};
  const std::array<QString, 3> torque_units = {" Nm", " Nm", " Nm"};
  for (std::size_t axis = 0; axis < force.size(); ++axis) {
    force_labels_[axis]->setText(QString("F%1: %2%3")
                                   .arg(QString("XYZ").at(static_cast<int>(axis)))
                                   .arg(force[axis], 0, 'f', 2)
                                   .arg(force_units[axis]));
    torque_labels_[axis]->setText(QString("T%1: %2%3")
                                    .arg(QString("XYZ").at(static_cast<int>(axis)))
                                    .arg(torque[axis], 0, 'f', 3)
                                    .arg(torque_units[axis]));
  }
}

void ManipulationPanel::applyEndEffectorPose(const geometry_msgs::msg::PoseStamped & message)
{
  const auto & position = message.pose.position;
  const auto & orientation = message.pose.orientation;
  const auto now = node_->get_clock()->now();
  const auto stamp = rclcpp::Time(message.header.stamp);
  const double age_ms = std::max(0.0, (now.nanoseconds() - stamp.nanoseconds()) / 1.0e6);
  const double quaternion_norm = std::sqrt(
    orientation.x * orientation.x + orientation.y * orientation.y + orientation.z * orientation.z +
    orientation.w * orientation.w);
  const double inverse_norm = quaternion_norm > 1.0e-12 ? 1.0 / quaternion_norm : 0.0;
  const double x = orientation.x * inverse_norm;
  const double y = orientation.y * inverse_norm;
  const double z = orientation.z * inverse_norm;
  const double w = orientation.w * inverse_norm;
  const double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  const double pitch = std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
  const double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  constexpr double kDegreesPerRadian = 180.0 / 3.14159265358979323846;
  end_effector_pose_label_->setText(
    QString("Age: %1 ms | XYZ: [%2, %3, %4] m | RPY: [%5, %6, %7] deg")
      .arg(age_ms, 5, 'f', 1)
      .arg(position.x, 7, 'f', 4)
      .arg(position.y, 7, 'f', 4)
      .arg(position.z, 7, 'f', 4)
      .arg(roll * kDegreesPerRadian, 5, 'f', 1)
      .arg(pitch * kDegreesPerRadian, 5, 'f', 1)
      .arg(yaw * kDegreesPerRadian, 5, 'f', 1));
  end_effector_pose_label_->setStyleSheet(statusBoxStyle("success"));
}

void ManipulationPanel::applyMotionError(const geometry_msgs::msg::TwistStamped & message)
{
  const auto & linear = message.twist.linear;
  const auto & angular = message.twist.angular;
  motion_error_label_->setText(QString("Error XYZ: [%1, %2, %3] mm | RPY vector: [%4, %5, %6] deg")
                                 .arg(linear.x * 1000.0, 7, 'f', 2)
                                 .arg(linear.y * 1000.0, 7, 'f', 2)
                                 .arg(linear.z * 1000.0, 7, 'f', 2)
                                 .arg(angular.x * 180.0 / 3.14159265358979323846, 5, 'f', 1)
                                 .arg(angular.y * 180.0 / 3.14159265358979323846, 5, 'f', 1)
                                 .arg(angular.z * 180.0 / 3.14159265358979323846, 5, 'f', 1));
  motion_error_label_->setStyleSheet(statusBoxStyle("warning"));
}

void ManipulationPanel::applyMode(const QString & mode, const QString & status)
{
  QString active_mode = mode;
  if (!status.isEmpty()) {
    const auto parsed = parseModeStatus(status);
    // The structured snapshot is authoritative. active_mode is a separate topic
    // and may arrive later with the previous mode, including after a transition.
    mode_status_received_ = true;
    mode_transitioning_ = parsed.valid && parsed.transitioning;
    active_mode = parsed.valid ? parsed.mode : QString();
    if (mode_request_pending_) {
      latest_post_request_mode_status_ = status;
    } else if (!pending_mode_target_.isEmpty() && parsed.valid &&
               (parsed.transitioning || parsed.mode == pending_mode_target_ ||
                parsed.display.tone == "error")) {
      pending_mode_target_.clear();
    }
    vla_mode_ready_ = !mode_request_pending_ && pending_mode_target_.isEmpty() &&
                      parsed.valid && !parsed.transitioning &&
                      parsed.mode == "joint_impedance" && parsed.display.tone != "error";
    setStatusLabel(mode_status_label_, parsed.display, QString(kModeOrchestratorNode) + "/status");
  } else {
    if (mode_status_received_ || mode.isEmpty()) return;
    setStatusLabel(
      mode_status_label_,
      {"Mode: " + mode,
       mode == "fault" ? "error" : (mode == "independent" ? "info" : "success"),
       {}},
      QString(kModeOrchestratorNode) + "/active_mode");
  }
  // Exclusive QButtonGroup otherwise refuses to uncheck its last selection.
  mode_button_group_->setExclusive(false);
  for (auto & [name, button] : mode_button_widgets_) {
    QSignalBlocker blocker(button);
    button->setChecked(QString::fromStdString(name) == active_mode);
  }
  mode_button_group_->setExclusive(true);
  updateVlaButton();
}

void ManipulationPanel::refreshState()
{
  refreshRuntimeStates();
  const auto now = StatusRequest::Clock::now();
  if (refresh_pending_ && now >= refresh_deadline_) {
    refresh_pending_ = false;
    ++refresh_generation_;
    coordinator_state_known_ = false;
    updateVlaButton();
  }
  if (!parameter_client_ || !parameter_client_->service_is_ready()) {
    if (coordinator_state_known_) {
      coordinator_state_known_ = false;
      updateVlaButton();
    }
    return;
  }
  if (coordinator_state_known_ && now - coordinator_state_time_ > std::chrono::seconds(2)) {
    coordinator_state_known_ = false;
    updateVlaButton();
  }
  if (refresh_pending_) {
    return;
  }
  requestState();
}

template <typename ServiceT>
void ManipulationPanel::pollStatus(
  const typename rclcpp::Client<ServiceT>::SharedPtr & client, StatusRequest & state,
  const typename ServiceT::Request::SharedPtr & request, std::chrono::milliseconds interval,
  std::function<void(typename ServiceT::Response::SharedPtr, const QString &)> apply)
{
  if (!client) return;
  const auto now = StatusRequest::Clock::now();
  if (state.expired(now)) {
    client->remove_pending_request(state.request_id);
    state.reset(now + std::chrono::seconds(2));
    apply(nullptr, "TIMEOUT (2 s)");
    return;
  }
  if (!state.ready(now) || now < runtime_next_send_) return;
  if (!client->service_is_ready()) {
    state.next_poll = now + std::chrono::seconds(2);
    apply(nullptr, "SERVICE UNAVAILABLE");
    return;
  }
  const auto token = state.begin(now, interval);
  runtime_next_send_ = now + std::chrono::milliseconds(500);
  try {
    const auto pending = client->async_send_request(
      request, [panel = QPointer<ManipulationPanel>(this), state_ptr = &state, token,
                apply](typename rclcpp::Client<ServiceT>::SharedFuture future) {
        if (!panel) return;
        typename ServiceT::Response::SharedPtr response;
        QString error;
        try {
          response = future.get();  // Called only for a completed ROS response.
          if (!response) error = "EMPTY RESPONSE";
        } catch (const std::exception & exception) {
          error = "REQUEST FAILED: " + QString::fromUtf8(exception.what());
        }
        QMetaObject::invokeMethod(
          panel,
          [panel, state_ptr, token, apply, response, error]() {
            if (!panel || !state_ptr->accepts(token, StatusRequest::Clock::now())) return;
            state_ptr->pending = false;
            apply(response, error);
          },
          Qt::QueuedConnection);
      });
    state.request_id = pending.request_id;
  } catch (const std::exception & exception) {
    state.reset(now + std::chrono::seconds(2));
    apply(nullptr, "REQUEST FAILED: " + QString::fromUtf8(exception.what()));
  }
}

void ManipulationPanel::configureRuntimeTargets(
  const GetParameters::Response::SharedPtr & response, const QString & error)
{
  QString target;
  QString failure = error.isEmpty() ? semanticEndpoint(response, target) : error;
  if (failure.isEmpty() && semantic_endpoint_ == target && semantic_vision_parameters_) return;
  if (semantic_vision_parameters_ && semantic_request_.pending) {
    semantic_vision_parameters_->remove_pending_request(semantic_request_.request_id);
  }
  semantic_request_.reset();  // Invalidate already queued completions before replacing the client.
  semantic_disabled_ = false;
  updateVlaButton();
  semantic_vision_parameters_.reset();
  semantic_endpoint_ = target;
  if (failure.isEmpty()) {
    try {
      semantic_vision_parameters_ = node_->create_client<GetParameters>(target.toStdString());
    } catch (const std::exception & exception) {
      failure = "INVALID ENDPOINT: " + QString::fromUtf8(exception.what());
    }
  }
  setStatusLabel(
    semantic_vision_status_label_,
    {"Semantic vision: " + (failure.isEmpty() ? "CHECKING STATUS" : "CONFIGURATION " + failure),
     failure.isEmpty() ? "info" : "error",
     {}},
    target + "\n" + kModeOrchestratorNode + "/get_parameters: semantic_detector_node");
}

void ManipulationPanel::refreshRuntimeStates()
{
  if (!node_) return;
  if (vla_start_request_.expired(StatusRequest::Clock::now()) && !vla_start_timeout_reported_) {
    // Keep the pending start request attached so late acceptance can still trigger a stop.
    vla_start_timeout_reported_ = true;
    resetVlaStatus();
    if (vla_stop_requested_) {
      vla_stop_after_start_ = true;
    }
    showStatus(
      "VLA start timed out; completion is unknown. Check VLA status or retry Cancel.", true);
  }
  if (vla_stop_request_.expired(StatusRequest::Clock::now())) {
    vla_stop_client_->remove_pending_request(vla_stop_request_.request_id);
    vla_stop_request_.reset();
    resetVlaStatus();
    if (vla_stop_after_start_ && vla_unresolved_starts_ == 0 && !vla_start_request_.pending) {
      vla_stop_after_start_ = false;
      requestVla(false);
    } else {
      showStatus(
        "VLA stop timed out; completion is unknown. Check VLA status or retry Cancel.", true);
    }
  }
  pollStatus<Trigger>(
    vla_status_client_, vla_status_request_, std::make_shared<Trigger::Request>(),
    std::chrono::seconds(1),
    [this](auto response, const QString & error) { applyVlaStatus(response, error); });
  updateVlaButton();
  auto config_request = std::make_shared<GetParameters::Request>();
  config_request->names = {"semantic_detector_node"};
  pollStatus<GetParameters>(
    runtime_config_client_, runtime_config_request_, config_request, std::chrono::seconds(5),
    [this](auto response, const QString & error) { configureRuntimeTargets(response, error); });
  const auto poll_parameter = [this](
                                const auto & client, StatusRequest & state,
                                const std::string & parameter, QLabel * label,
                                const QString & prefix, bool & disabled) {
    auto request = std::make_shared<GetParameters::Request>();
    request->names = {parameter};
    const auto endpoint = client ? QString::fromUtf8(client->get_service_name()) : QString();
    pollStatus<GetParameters>(
      client, state, request, std::chrono::seconds(2),
      [this, label, prefix, endpoint, parameter, disabled_ptr = &disabled](
        auto response, const QString & error) {
        *disabled_ptr = false;
        StatusDisplay display{prefix + ": " + error, "error", {}};
        if (error.isEmpty()) {
          if (
            !response || response->values.size() != 1 ||
            response->values.front().type != rcl_interfaces::msg::ParameterType::PARAMETER_BOOL) {
            display.text = prefix + ": MISSING/INVALID " + QString::fromStdString(parameter);
          } else {
            const bool enabled = response->values.front().bool_value;
            *disabled_ptr = !enabled;
            display = {
              prefix + (enabled ? ": ENABLED" : ": DISABLED"), enabled ? "success" : "warning", {}};
          }
        }
        setStatusLabel(label, display, endpoint);
        updateVlaButton();
      });
  };
  poll_parameter(
    semantic_vision_parameters_, semantic_request_, "processing_enabled",
    semantic_vision_status_label_, "Semantic vision", semantic_disabled_);
  poll_parameter(
    esdf_parameters_, esdf_request_, "enable_esdf_subscription", esdf_status_label_,
    "FastDense ESDF", esdf_disabled_);
}

bool ManipulationPanel::vlaDeployed() const
{
  return (vla_start_client_ && vla_start_client_->service_is_ready()) ||
         (vla_stop_client_ && vla_stop_client_->service_is_ready()) ||
         (vla_status_client_ && vla_status_client_->service_is_ready());
}

bool ManipulationPanel::vlaControlsLocked() const
{
  return vla_active_ || (!vla_status_known_ && vlaDeployed());
}

bool ManipulationPanel::coordinatorDeployed() const
{
  if (parameter_client_ && parameter_client_->service_is_ready()) {
    return true;
  }
  for (const auto & [name, client] : command_clients_) {
    if (client && client->service_is_ready()) {
      return true;
    }
  }
  return false;
}

void ManipulationPanel::updateVlaButton()
{
  const bool vla_locked = vlaControlsLocked();
  const bool coordinator_busy =
    action_running_ || coordinator_command_pending_ || coordinator_state_stale_;
  const bool coordinator_fresh =
    coordinator_state_known_ &&
    (StatusRequest::Clock::now() - coordinator_state_time_ <= std::chrono::seconds(2));
  const bool coordinator_ready = coordinator_fresh || !coordinatorDeployed();
  vla_button_->setEnabled(
    vla_mode_ready_ && !mode_transitioning_ && !mode_request_pending_ &&
    semantic_disabled_ && esdf_disabled_ &&
    vla_status_known_ && !vla_active_ && vla_unresolved_starts_ == 0 &&
    !busy_ && !coordinator_busy && coordinator_ready &&
    vla_start_client_ && vla_start_client_->service_is_ready() &&
    vla_stop_client_ && vla_stop_client_->service_is_ready() &&
    runtime_config_client_ && runtime_config_client_->service_is_ready());
  const bool vla_cancellable =
    vla_active_ || (!vla_status_known_ && vla_stop_client_ && vla_stop_client_->service_is_ready());
  cancel_button_->setEnabled(
    coordinator_busy || (vla_cancellable && !vla_stop_request_.pending));
  mode_buttons_->setEnabled(!busy_ && !mode_transitioning_ && !vla_locked);
  if (vla_locked || busy_ || coordinator_command_pending_ || coordinator_state_stale_) {
    for (auto * button :
         {pick_button_, place_button_, home_button_, release_button_, recover_button_,
          cleanup_button_}) {
      button->setEnabled(false);
    }
  }
}

void ManipulationPanel::resetVlaStatus()
{
  if (vla_status_request_.pending) {
    vla_status_client_->remove_pending_request(vla_status_request_.request_id);
  }
  vla_status_request_.reset();
  vla_status_known_ = false;
}

void ManipulationPanel::applyVlaStatus(
  const Trigger::Response::SharedPtr & response, const QString & error)
{
  QString failure = error;
  QJsonObject status;
  if (failure.isEmpty()) {
    if (!response || !response->success) {
      failure = response ? QString::fromStdString(response->message) : "EMPTY RESPONSE";
    } else {
      const auto document = QJsonDocument::fromJson(QByteArray::fromStdString(response->message));
      status = document.object();
      if (!document.isObject() || !status.value("state").isString() ||
          !status.value("running").isBool() || !status.value("publishing").isBool() ||
          !status.value("homing").isBool() || !status.value("event").isString()) {
        failure = "INVALID STATUS";
      }
    }
  }
  vla_status_known_ = failure.isEmpty();
  if (!failure.isEmpty()) {
    setStatusLabel(vla_status_label_, {"VLA: " + failure, "error", {}}, kVlaStatusService);
  } else {
    const auto state = status.value("state").toString();
    const bool active = state != "idle" || status.value("running").toBool() ||
                        status.value("publishing").toBool() || status.value("homing").toBool();
    // A snapshot predating a command must not unlock controls during its acceptance handshake.
    if (
      active ||
      (vla_unresolved_starts_ == 0 && !vla_start_request_.pending && !vla_stop_request_.pending &&
       !vla_stop_after_start_)) {
      vla_active_ = active;
      if (!active) vla_stop_requested_ = false;
    }
    setStatusLabel(
      vla_status_label_,
      {"VLA: " + state + " — " + status.value("event").toString(),
       state == "fault" ? "error" : (active ? "warning" : "success"), {}},
      kVlaStatusService);
  }
  updateVlaButton();
}

void ManipulationPanel::requestState()
{
  refresh_pending_ = true;
  refresh_deadline_ = StatusRequest::Clock::now() + std::chrono::seconds(2);
  const auto generation = ++refresh_generation_;
  const auto epoch = coordinator_state_epoch_;
  QPointer<ManipulationPanel> panel(this);
  parameter_client_->get_parameters(
    kStateParameters,
    [panel, generation, epoch](std::shared_future<std::vector<rclcpp::Parameter>> future) {
      if (!panel) {
        return;
      }
      try {
        const auto values = future.get();
        QMetaObject::invokeMethod(
          panel,
          [panel, generation, epoch, values]() {
            if (!panel || generation != panel->refresh_generation_) {
              return;
            }
            panel->refresh_pending_ = false;
            if (epoch != panel->coordinator_state_epoch_) {
              if (!panel->coordinator_command_pending_) {
                panel->refreshState();
              }
              return;
            }
            panel->applyState(values);
          },
          Qt::QueuedConnection);
      } catch (const std::exception & error) {
        const QString message = QString::fromUtf8(error.what());
        QMetaObject::invokeMethod(
          panel,
          [panel, generation, message]() {
            if (!panel || generation != panel->refresh_generation_) {
              return;
            }
            panel->refresh_pending_ = false;
            panel->coordinator_state_known_ = false;
            panel->updateVlaButton();
            panel->showStatus(message, true);
          },
          Qt::QueuedConnection);
      }
    });
}

void ManipulationPanel::applyState(const std::vector<rclcpp::Parameter> & parameters)
{
  ParameterMap state;
  for (const auto & parameter : parameters) {
    state.emplace(parameter.get_name(), parameter);
  }
  const auto state_it = state.find("operation_state");
  const auto status_it = state.find("status_message");
  if (
    state_it == state.end() || status_it == state.end() ||
    state_it->second.get_type() != rclcpp::PARAMETER_STRING ||
    status_it->second.get_type() != rclcpp::PARAMETER_STRING) {
    coordinator_state_known_ = false;
    updateVlaButton();
    showStatus("Coordinator state parameters are incomplete", true);
    return;
  }
  coordinator_state_known_ = true;
  coordinator_state_time_ = StatusRequest::Clock::now();
  coordinator_state_stale_ = false;
  const QString operation_state = QString::fromStdString(state_it->second.as_string());
  state_label_->setText("State: " + operation_state);
  state_label_->setStyleSheet(statusBoxStyle(operationStateTone(operation_state)));
  showStatus(QString::fromStdString(status_it->second.as_string()));
  applyProviderState(state);
  applyPlacementAreas(state);
  updateActionButtons(operation_state);
  applyObjectAvailability(state);
}

void ManipulationPanel::applyProviderState(const ParameterMap & state)
{
  const auto diff_ik_it = state.find("diff_ik_active");
  const auto shaping_it = state.find("velocity_shaping_active");
  if (
    diff_ik_it == state.end() || shaping_it == state.end() ||
    diff_ik_it->second.get_type() != rclcpp::PARAMETER_BOOL ||
    shaping_it->second.get_type() != rclcpp::PARAMETER_BOOL) {
    return;
  }
  const bool diff_ik_active = diff_ik_it->second.as_bool();
  const bool shaping_active = shaping_it->second.as_bool();
  diff_ik_status_label_->setText(
    QString("Differential IK: %1").arg(diff_ik_active ? "ACTIVE" : "NOT ACTIVE"));
  velocity_shaping_status_label_->setText(
    QString("Velocity shaping: %1").arg(shaping_active ? "ACTIVE" : "NOT ACTIVE"));
  diff_ik_status_label_->setStyleSheet(statusBoxStyle(diff_ik_active ? "success" : "error"));
  velocity_shaping_status_label_->setStyleSheet(
    statusBoxStyle(shaping_active ? "success" : "error"));
}

void ManipulationPanel::applyPlacementAreas(const ParameterMap & state)
{
  std::vector<std::string> names;
  const auto colors_it = state.find("placement_area_colors");
  if (
    !readStringArray(state, "placement_area_names", names) || colors_it == state.end() ||
    colors_it->second.get_type() != rclcpp::PARAMETER_DOUBLE_ARRAY) {
    return;
  }
  if (names != placement_area_names_) {
    rebuildPlacementButtons(names);
  }
  const auto colors = colors_it->second.as_double_array();
  const auto buttons = placement_buttons_->findChildren<QPushButton *>();
  for (std::size_t index = 0;
       index < names.size() && index < static_cast<std::size_t>(buttons.size()); ++index) {
    if (index * 4 + 3 < colors.size()) {
      buttons[static_cast<int>(index)]->setStyleSheet(areaButtonStyle(colors, index));
    }
  }
}

void ManipulationPanel::rebuildPlacementButtons(const std::vector<std::string> & names)
{
  placement_area_names_ = names;
  removeButtons(placement_buttons_);
  const auto selected = selected_placement_area_.toStdString();
  if (!names.empty() && std::find(names.begin(), names.end(), selected) == names.end()) {
    selected_placement_area_ = QString::fromStdString(names.front());
  }
  for (const auto & name : names) {
    auto * button = new QPushButton(QString::fromStdString(name), placement_buttons_);
    button->setCheckable(true);
    button->setChecked(QString::fromStdString(name) == selected_placement_area_);
    button->setProperty("placement_area", QString::fromStdString(name));
    button->setMinimumHeight(52);
    button->setProperty("role", "utility");
    placement_layout_->addWidget(button);
    connect(button, &QPushButton::clicked, this, &ManipulationPanel::selectPlacementArea);
  }
}

void ManipulationPanel::updateActionButtons(const QString & operation_state)
{
  const bool held = operation_state == "HELD" || operation_state == "PLACING";
  const bool active = operation_state == "PICKING" || operation_state == "PLACING" ||
                      operation_state == "HOMING" || operation_state == "RELEASING";
  action_running_ = active;
  pick_button_->setEnabled(!active && !held && !selected_object_.isEmpty());
  place_button_->setEnabled(!active && held);
  cancel_button_->setEnabled(action_running_);
  home_button_->setEnabled(!active && !held);
  release_button_->setEnabled(!active && held);
  recover_button_->setEnabled(!active && !busy_);
  cleanup_button_->setEnabled(!active && !held && !busy_);
  updateVlaButton();
}

void ManipulationPanel::applyObjectAvailability(const ParameterMap & state)
{
  std::vector<std::string> catalog;
  if (readStringArray(state, "catalog_object_ids", catalog) && catalog != catalog_objects_) {
    catalog_objects_ = catalog;
    rebuildObjectButtons();
  }
  std::vector<std::string> available;
  if (!readStringArray(state, "available_object_ids", available)) {
    return;
  }
  for (auto * button : object_buttons_->findChildren<QPushButton *>()) {
    const auto object_id = button->property("object_id").toString().toStdString();
    button->setEnabled(std::find(available.begin(), available.end(), object_id) != available.end());
  }
}

void ManipulationPanel::rebuildObjectButtons()
{
  QStringList object_ids = configured_objects_;
  if (object_ids.isEmpty()) {
    for (const auto & object_id : catalog_objects_) {
      object_ids.append(QString::fromStdString(object_id));
    }
  }
  removeButtons(object_buttons_);
  int index = 0;
  for (const auto & object_id : object_ids) {
    auto * button = new QPushButton(object_id, object_buttons_);
    button->setCheckable(true);
    button->setChecked(object_id == selected_object_);
    button->setMinimumSize(120, 64);
    button->setProperty("object_id", object_id);
    object_grid_->addWidget(button, index / 2, index % 2);
    connect(button, &QPushButton::clicked, this, &ManipulationPanel::selectObject);
    ++index;
  }
}

void ManipulationPanel::selectPlacementArea()
{
  auto * button = qobject_cast<QPushButton *>(sender());
  if (!button) return;
  selected_placement_area_ = button->property("placement_area").toString();
  for (auto * other : placement_buttons_->findChildren<QPushButton *>()) {
    other->setChecked(other == button);
  }
  setParameter(
    rclcpp::Parameter("requested_placement_area", selected_placement_area_.toStdString()));
}

void ManipulationPanel::setVelocityMultiplier(int value)
{
  velocity_label_->setText(QString::number(value) + "%");
  setParameter(rclcpp::Parameter("velocity_multiplier", static_cast<double>(value) / 100.0));
}

void ManipulationPanel::setGraspCandidateCount(int value)
{
  grasp_count_label_->setText(QString::number(value));
  setParameter(rclcpp::Parameter("display_grasp_count", value));
}

void ManipulationPanel::setMode()
{
  auto * button = qobject_cast<QPushButton *>(sender());
  if (!button || busy_ || mode_transitioning_ || vlaControlsLocked()) {
    return;
  }
  const auto mode = button->property("mode").toString().toStdString();
  const auto client_it = mode_clients_.find(mode);
  if (client_it == mode_clients_.end() || !client_it->second->service_is_ready()) {
    showStatus("Mode orchestrator service is unavailable", true);
    return;
  }
  mode_request_pending_ = true;
  pending_mode_target_ = QString::fromStdString(mode);
  latest_post_request_mode_status_.clear();
  vla_mode_ready_ = false;
  setBusy(true);
  client_it->second->async_send_request(
    std::make_shared<Trigger::Request>(),
    [panel = QPointer<ManipulationPanel>(this)](rclcpp::Client<Trigger>::SharedFuture future) {
      const auto response = future.get();
      QMetaObject::invokeMethod(
        panel,
        [panel, response]() {
          if (!panel) return;
          panel->mode_request_pending_ = false;
          if (!response || !response->success) {
            panel->pending_mode_target_.clear();
          }
          const QString deferred_status = std::move(panel->latest_post_request_mode_status_);
          panel->latest_post_request_mode_status_.clear();
          if (!deferred_status.isEmpty()) {
            panel->applyMode("", deferred_status);
          }
          panel->setBusy(false);
          panel->updateVlaButton();
          panel->showStatus(QString::fromStdString(response->message), !response->success);
        },
        Qt::QueuedConnection);
    });
}

void ManipulationPanel::setParameter(const rclcpp::Parameter & parameter)
{
  if (!parameter_client_) return;
  applying_state_ = true;
  parameter_client_->set_parameters(
    {parameter}, [this](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>>) {
      applying_state_ = false;
    });
}

void ManipulationPanel::selectObject()
{
  auto * button = qobject_cast<QPushButton *>(sender());
  if (!button || busy_) {
    return;
  }
  const QString object_id = button->property("object_id").toString();
  selected_object_ = selected_object_ == object_id ? QString() : object_id;
  for (auto * other : object_buttons_->findChildren<QPushButton *>()) {
    other->setChecked(!selected_object_.isEmpty() && other == button);
  }
  selected_label_->setText(
    selected_object_.isEmpty() ? "No object selected" : "Selected: " + selected_object_);
  setParameter(rclcpp::Parameter("requested_object_id", selected_object_.toStdString()));
  refreshState();
}

void ManipulationPanel::pickObject()
{
  if (selected_object_.isEmpty()) {
    showStatus("Select an object first", true);
    return;
  }
  setCoordinatorParameters("pick");
}

void ManipulationPanel::placeObject()
{
  if (selected_object_.isEmpty()) {
    showStatus("Select an object first", true);
    return;
  }
  setCoordinatorParameters("place");
}

void ManipulationPanel::cancelOperation()
{
  const bool stop_vla = vla_active_ ||
    (!vla_status_known_ && vla_stop_client_ && vla_stop_client_->service_is_ready());
  if (stop_vla) requestVla(false);
  if (action_running_ || coordinator_command_pending_ || coordinator_state_stale_ || !stop_vla) {
    runCommand("cancel");
  }
}

void ManipulationPanel::goHome() { runCommand("home"); }

void ManipulationPanel::releaseObject() { runCommand("release"); }

void ManipulationPanel::cleanupObjects() { runCommand("cleanup"); }

void ManipulationPanel::runVla()
{
  updateVlaButton();
  if (!vla_button_->isEnabled()) {
    showStatus("VLA unavailable: confirm Joint Impedance, ESDF OFF and Semantic processing OFF.", true);
    return;
  }
  requestVla(true);
}

void ManipulationPanel::requestVla(bool start)
{
  auto & request = start ? vla_start_request_ : vla_stop_request_;
  const auto & client = start ? vla_start_client_ : vla_stop_client_;
  const QString operation = start ? "start" : "stop";
  if (request.pending || (start && vla_unresolved_starts_ > 0)) return;
  if (!client || !client->service_is_ready()) {
    showStatus("VLA " + operation + " service unavailable; completion is not confirmed.", true);
    return;
  }
  vla_active_ = true;
  vla_stop_requested_ = !start;
  if (start) {
    vla_stop_after_start_ = false;
    vla_start_timeout_reported_ = false;
    ++vla_unresolved_starts_;
  } else if (vla_start_request_.pending || vla_unresolved_starts_ > 0) {
    vla_stop_after_start_ = true;
  }
  resetVlaStatus();
  showStatus("Requesting VLA " + operation + "...");
  const auto token = request.begin(StatusRequest::Clock::now(), std::chrono::seconds(2));
  updateVlaButton();
  try {
    const auto pending = client->async_send_request(
      std::make_shared<Trigger::Request>(),
      [panel = QPointer<ManipulationPanel>(this), token, start, operation](
        rclcpp::Client<Trigger>::SharedFuture future) {
        if (!panel) return;
        Trigger::Response::SharedPtr response;
        QString error;
        try {
          response = future.get();
          if (!response) error = "Empty VLA " + operation + " response";
        } catch (const std::exception & exception) {
          error = "VLA " + operation + " failed: " + QString::fromUtf8(exception.what());
        }
        QMetaObject::invokeMethod(
          panel,
          [panel, token, start, response, error]() {
            if (!panel) return;
            auto & request = start ? panel->vla_start_request_ : panel->vla_stop_request_;
            const bool accepted =
              start ? (request.pending && token == request.generation)
                    : request.accepts(token, StatusRequest::Clock::now());
            if (!accepted) {
              return;
            }
            request.reset();
            if (start) {
              panel->vla_start_timeout_reported_ = false;
              if (panel->vla_unresolved_starts_ > 0) {
                --panel->vla_unresolved_starts_;
              }
            }
            panel->resetVlaStatus();
            if (start && panel->vla_stop_requested_) {
              const bool start_rejected = error.isEmpty() && response && !response->success;
              if (start_rejected) {
                panel->vla_stop_after_start_ = false;
                panel->updateVlaButton();
              } else if (!panel->vla_stop_request_.pending) {
                panel->vla_stop_after_start_ = false;
                panel->requestVla(false);
              } else {
                panel->vla_stop_after_start_ = true;
                panel->updateVlaButton();
              }
              return;
            }
            if (
              !start && panel->vla_unresolved_starts_ == 0 && !panel->vla_start_request_.pending &&
              panel->vla_stop_after_start_) {
              panel->vla_stop_after_start_ = false;
              panel->requestVla(false);
              return;
            }
            panel->updateVlaButton();
            panel->showStatus(
              error.isEmpty() ? QString::fromStdString(response->message) : error,
              !error.isEmpty() || !response->success);
          },
          Qt::QueuedConnection);
      });
    request.request_id = pending.request_id;
  } catch (const std::exception & exception) {
    request.reset();
    if (start) {
      vla_start_timeout_reported_ = false;
      if (vla_unresolved_starts_ > 0) {
        --vla_unresolved_starts_;
      }
    }
    updateVlaButton();
    showStatus("VLA " + operation + " failed: " + QString::fromUtf8(exception.what()), true);
  }
}

void ManipulationPanel::recoverHardware()
{
  if (!recovery_client_ || !recovery_client_->service_is_ready()) {
    showStatus("Hardware recovery service is unavailable", true);
    return;
  }
  setBusy(true);
  recovery_client_->async_send_request(
    std::make_shared<Trigger::Request>(),
    [panel = QPointer<ManipulationPanel>(this)](rclcpp::Client<Trigger>::SharedFuture future) {
      const auto response = future.get();
      QMetaObject::invokeMethod(
        panel,
        [panel, response]() {
          if (panel) {
            if (!response->success) {
              panel->finishRecovery(false, QString::fromStdString(response->message));
              return;
            }
            panel->showStatus("Hardware recovered; activating velocity controller");
            panel->activateVelocityController();
          }
        },
        Qt::QueuedConnection);
    });
}

void ManipulationPanel::activateVelocityController()
{
  if (!switch_client_->service_is_ready()) {
    finishRecovery(false, "Velocity controller switch service is unavailable");
    return;
  }
  auto request = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
  request->activate_controllers = {velocity_controller_};
  request->strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  request->activate_asap = true;
  switch_client_->async_send_request(
    request,
    [panel = QPointer<ManipulationPanel>(this)](
      rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedFuture future) {
      const auto response = future.get();
      QMetaObject::invokeMethod(
        panel,
        [panel, response]() {
          if (!panel) return;
          if (!response->ok) {
            panel->finishRecovery(false, QString::fromStdString(response->message));
            return;
          }
          panel->showStatus("Velocity controller active; enabling differential IK");
          panel->enableDifferentialIk();
        },
        Qt::QueuedConnection);
    });
}

void ManipulationPanel::enableDifferentialIk()
{
  if (!diff_ik_client_->service_is_ready()) {
    diff_ik_status_label_->setText("Differential IK: NOT ACTIVE");
    diff_ik_status_label_->setStyleSheet(statusBoxStyle("error"));
    finishRecovery(false, "Differential-IK service is unavailable");
    return;
  }
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = true;
  diff_ik_client_->async_send_request(
    request, [panel = QPointer<ManipulationPanel>(this)](
               rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
      const auto response = future.get();
      QMetaObject::invokeMethod(
        panel,
        [panel, response]() {
          if (!panel) return;
          if (!response->success) {
            panel->diff_ik_status_label_->setText("Differential IK: NOT ACTIVE");
            panel->diff_ik_status_label_->setStyleSheet(statusBoxStyle("error"));
            panel->finishRecovery(false, QString::fromStdString(response->message));
            return;
          }
          panel->diff_ik_status_label_->setText("Differential IK: ACTIVE");
          panel->diff_ik_status_label_->setStyleSheet(statusBoxStyle("success"));
          panel->showStatus("Differential IK enabled; enabling velocity shaping");
          panel->enableVelocityShaping();
        },
        Qt::QueuedConnection);
    });
}

void ManipulationPanel::enableVelocityShaping()
{
  if (!velocity_shaping_client_->service_is_ready()) {
    velocity_shaping_status_label_->setText("Velocity shaping: NOT ACTIVE");
    velocity_shaping_status_label_->setStyleSheet(statusBoxStyle("error"));
    finishRecovery(false, "Velocity-shaping service is unavailable");
    return;
  }
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = true;
  velocity_shaping_client_->async_send_request(
    request, [panel = QPointer<ManipulationPanel>(this)](
               rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
      const auto response = future.get();
      QMetaObject::invokeMethod(
        panel,
        [panel, response]() {
          if (!panel) return;
          panel->velocity_shaping_status_label_->setText(
            response->success ? "Velocity shaping: ACTIVE" : "Velocity shaping: NOT ACTIVE");
          panel->velocity_shaping_status_label_->setStyleSheet(
            statusBoxStyle(response->success ? "success" : "error"));
          panel->finishRecovery(response->success, QString::fromStdString(response->message));
        },
        Qt::QueuedConnection);
    });
}

void ManipulationPanel::finishRecovery(bool success, const QString & message)
{
  setBusy(false);
  showStatus(message, !success);
  refreshState();
}

void ManipulationPanel::setCoordinatorParameters(const std::string & operation)
{
  if (!parameter_client_) {
    showStatus("Manipulation coordinator is unavailable", true);
    return;
  }
  std::vector<rclcpp::Parameter> parameters = {
    rclcpp::Parameter("requested_object_id", selected_object_.toStdString()),
    rclcpp::Parameter("requested_placement_area", selected_placement_area_.toStdString())};
  setBusy(true);
  QPointer<ManipulationPanel> panel(this);
  parameter_client_->set_parameters_atomically(
    parameters,
    [panel, operation](std::shared_future<rcl_interfaces::msg::SetParametersResult> future) {
      const auto result = future.get();
      QMetaObject::invokeMethod(
        panel,
        [panel, result, operation]() {
          if (!panel) {
            return;
          }
          if (!result.successful) {
            panel->setBusy(false);
            panel->showStatus(QString::fromStdString(result.reason), true);
            return;
          }
          panel->runCommand(operation);
        },
        Qt::QueuedConnection);
    });
}

void ManipulationPanel::runCommand(const std::string & command)
{
  const bool motion_command = command != "cancel";
  if (motion_command && (coordinator_command_pending_ || coordinator_state_stale_)) {
    return;
  }
  auto client = command_clients_.at(command);
  if (!client->service_is_ready()) {
    if (!coordinator_command_pending_) {
      setBusy(false);
    }
    showStatus(QString::fromStdString(command + " service is unavailable"), true);
    return;
  }
  if (motion_command) {
    coordinator_command_pending_ = true;
    coordinator_cancel_after_command_ = false;
    coordinator_state_stale_ = true;
    ++coordinator_state_epoch_;
    setBusy(true);
  } else if (coordinator_command_pending_) {
    coordinator_cancel_after_command_ = true;
  }
  client->async_send_request(
    std::make_shared<Trigger::Request>(),
    [panel = QPointer<ManipulationPanel>(this), motion_command](
      rclcpp::Client<Trigger>::SharedFuture future) {
      const auto response = future.get();
      QMetaObject::invokeMethod(
        panel,
        [panel, motion_command, response]() {
          if (panel) {
            if (motion_command) {
              panel->coordinator_command_pending_ = false;
              const bool follow_up_cancel = panel->coordinator_cancel_after_command_;
              panel->coordinator_cancel_after_command_ = false;
              if (response && response->success) {
                ++panel->coordinator_state_epoch_;
                panel->coordinator_state_stale_ = true;
                if (follow_up_cancel) {
                  panel->setBusy(false);
                  panel->runCommand("cancel");
                  return;
                }
              } else {
                panel->coordinator_state_stale_ = false;
              }
            }
            if (!panel->coordinator_command_pending_) {
              panel->setBusy(false);
            }
            panel->showStatus(QString::fromStdString(response->message), !response->success);
            panel->refreshState();
          }
        },
        Qt::QueuedConnection);
    });
}

void ManipulationPanel::showStatus(const QString & message, bool error)
{
  status_label_->setText(message);
  status_label_->setStyleSheet(statusBoxStyle(error ? "error" : "success"));
}

void ManipulationPanel::setBusy(bool busy)
{
  busy_ = busy;
  updateVlaButton();
  mode_buttons_->setEnabled(!busy && !mode_transitioning_ && !vlaControlsLocked());
  for (auto * button : object_buttons_->findChildren<QPushButton *>()) {
    button->setEnabled(!busy);
  }
  if (busy) {
    for (auto * button :
         {pick_button_, place_button_, cancel_button_, home_button_, release_button_,
          recover_button_, cleanup_button_, vla_button_}) {
      button->setEnabled(false);
    }
    updateVlaButton();
    for (auto & [mode, button] : mode_button_widgets_) {
      button->setEnabled(false);
    }
    return;
  }
  for (auto & [mode, button] : mode_button_widgets_) {
    button->setEnabled(true);
  }
  refreshState();
}

void ManipulationPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  auto load_endpoint = [&config](const char * key, std::string & target) -> bool {
    QString value;
    if (config.mapGetString(key, &value) && !value.trimmed().isEmpty()) {
      const std::string updated = value.trimmed().toStdString();
      if (updated != target) {
        target = updated;
        return true;
      }
    }
    return false;
  };
  bool endpoints_changed = false;
  endpoints_changed |= load_endpoint("EsdfNode", esdf_node_);
  endpoints_changed |= load_endpoint("RecoveryService", recovery_service_);
  endpoints_changed |= load_endpoint("ControllerManager", controller_manager_);
  load_endpoint("VelocityController", velocity_controller_);
  endpoints_changed |= load_endpoint("VelocityShapingService", velocity_shaping_service_);
  load_endpoint("HardwareInterfaceName", hardware_interface_name_);
  load_endpoint("HardwareInterfaceLabel", hardware_interface_label_);
  if (endpoints_changed && node_) {
    createRobotEndpointClients();
    createRobotEndpointSubscriptions();
  }
  QString objects;
  if (config.mapGetString("Objects", &objects)) {
    configured_objects_.clear();
    for (const auto & object_id : objects.split(',', Qt::SkipEmptyParts)) {
      configured_objects_.append(object_id.trimmed());
    }
  }
  QString object;
  if (config.mapGetString("SelectedObject", &object)) {
    selected_object_ = object;
    selected_label_->setText("Selected: " + selected_object_);
  }
  rebuildObjectButtons();
  QString area;
  if (config.mapGetString("PlacementArea", &area)) {
    selected_placement_area_ = area;
  }
  int velocity = 100;
  config.mapGetInt("VelocityPercent", &velocity);
  velocity_slider_->setValue(velocity);
  int grasp_count = 3;
  config.mapGetInt("GraspCandidateCount", &grasp_count);
  grasp_count_slider_->setValue(std::clamp(grasp_count, 1, 8));
}

void ManipulationPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  auto save_if_custom = [&config](
                          const char * key, const std::string & value, const char * default_value) {
    if (value != default_value) {
      config.mapSetValue(key, QString::fromStdString(value));
    }
  };
  save_if_custom("EsdfNode", esdf_node_, kDefaultEsdfNode);
  save_if_custom("RecoveryService", recovery_service_, kDefaultRecoveryService);
  save_if_custom("ControllerManager", controller_manager_, kDefaultControllerManager);
  save_if_custom("VelocityController", velocity_controller_, kDefaultVelocityController);
  save_if_custom("VelocityShapingService", velocity_shaping_service_, kDefaultVelocityShapingService);
  save_if_custom("HardwareInterfaceName", hardware_interface_name_, kDefaultHardwareInterfaceName);
  save_if_custom(
    "HardwareInterfaceLabel", hardware_interface_label_, kDefaultHardwareInterfaceLabel);
  if (!configured_objects_.isEmpty()) {
    config.mapSetValue("Objects", configured_objects_.join(", "));
  }
  config.mapSetValue("SelectedObject", selected_object_);
  config.mapSetValue("PlacementArea", selected_placement_area_);
  config.mapSetValue("VelocityPercent", velocity_slider_->value());
  config.mapSetValue("GraspCandidateCount", grasp_count_slider_->value());
}

}  // namespace object_manipulation_primitives_rviz

PLUGINLIB_EXPORT_CLASS(object_manipulation_primitives_rviz::ManipulationPanel, rviz_common::Panel)
