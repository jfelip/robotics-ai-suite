// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <QApplication>
#include <gtest/gtest.h>

#include "object_manipulation_primitives_rviz/manipulation_panel.hpp"

namespace object_manipulation_primitives_rviz
{

class ManipulationPanelTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    static int argc = 1;
    static char name[] = "test_vla_button";
    static char * argv[] = {name, nullptr};
    application_ = std::make_unique<QApplication>(argc, argv);
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
    application_.reset();
  }

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("mode_orchestrator");
    start_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "/fr3_vla_pi05_leader/start_inference",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        ++starts_;
        response->success = false;
        response->message = "Model still loading";
      });
    stop_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "/fr3_vla_pi05_leader/stop_inference",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        ++stops_;
        response->success = true;
        response->message = "Stop accepted";
      });
    status_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "/fr3_vla_pi05_leader/get_status",
      [](const std_srvs::srv::Trigger::Request::SharedPtr,
         std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = true;
        response->message =
          R"({"state":"idle","running":false,"publishing":false,"homing":false,"event":"test"})";
      });
    panel_ = std::make_unique<ManipulationPanel>();
    panel_->node_ = node_;
    panel_->createClients();
    ASSERT_TRUE(panel_->vla_start_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(panel_->vla_stop_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(panel_->vla_status_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(panel_->runtime_config_client_->wait_for_service(std::chrono::seconds(2)));
    vlaStatus("idle");
  }

  void mode(const QString & name, bool transitioning = false)
  {
    panel_->applyMode(
      "", QString(
        R"({"mode":"%1","transitioning":%2,"requested_mode":"joint_impedance",)"
        R"("message":"","failures":[]})")
            .arg(name, transitioning ? "true" : "false"));
  }

  void disabled(bool esdf, bool semantic)
  {
    panel_->esdf_disabled_ = esdf;
    panel_->semantic_disabled_ = semantic;
    panel_->updateVlaButton();
  }

  bool enabled() const { return panel_->vla_button_->isEnabled(); }
  void status(const QString & json) { panel_->applyMode("", json); }
  void busy(bool value) { panel_->setBusy(value); }
  void operation(const QString & state) { panel_->updateActionButtons(state); }
  void click() { panel_->vla_button_->click(); }
  void invoke() { panel_->runVla(); }
  void cancel() { panel_->cancel_button_->click(); }
  bool cancellable() const { return panel_->cancel_button_->isEnabled(); }
  bool modeEnabled() const { return panel_->mode_buttons_->isEnabled(); }
  bool homeEnabled() const { return panel_->home_button_->isEnabled(); }
  bool recoverEnabled() const { return panel_->recover_button_->isEnabled(); }
  void resetVlaStatus() { panel_->resetVlaStatus(); }
  void reloadRobotEndpoints() { panel_->createRobotEndpointClients(); }
  void recreatePanelWithoutVla()
  {
    start_service_.reset();
    stop_service_.reset();
    status_service_.reset();
    panel_ = std::make_unique<ManipulationPanel>();
    panel_->node_ = node_;
    panel_->createClients();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (panel_->vlaDeployed() && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
    }
    ASSERT_FALSE(panel_->vlaDeployed());
  }
  void vlaStatus(const QString & state)
  {
    auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
    response->success = true;
    response->message = QString(
      R"({"state":"%1","running":false,"publishing":false,"homing":false,"event":"test"})")
                          .arg(state).toStdString();
    panel_->applyVlaStatus(response, "");
  }
  void vlaUnavailable() { panel_->applyVlaStatus(nullptr, "TIMEOUT"); }
  void waitForMessage(const QString & expected)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (message() != expected && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
      QApplication::processEvents();
    }
    ASSERT_EQ(message(), expected);
  }
  void waitForStartService()
  {
    ASSERT_TRUE(panel_->vla_start_client_->wait_for_service(std::chrono::seconds(2)));
  }
  void waitForHomeService()
  {
    ASSERT_TRUE(panel_->command_clients_.at("home")->wait_for_service(std::chrono::seconds(2)));
  }
  void waitForCancelService()
  {
    ASSERT_TRUE(panel_->command_clients_.at("cancel")->wait_for_service(std::chrono::seconds(2)));
  }
  void expireVlaStart()
  {
    panel_->vla_start_request_.deadline =
      StatusRequest::Clock::now() - std::chrono::milliseconds(1);
    panel_->refreshRuntimeStates();
  }
  void expireVlaStop()
  {
    panel_->vla_stop_request_.deadline =
      StatusRequest::Clock::now() - std::chrono::milliseconds(1);
    panel_->refreshRuntimeStates();
  }
  void clickMode(const std::string & mode_name)
  {
    panel_->mode_button_widgets_.at(mode_name)->click();
  }
  void waitForModeService(const std::string & mode_name)
  {
    ASSERT_TRUE(panel_->mode_clients_.at(mode_name)->wait_for_service(std::chrono::seconds(2)));
  }
  void waitForStopServiceGone()
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (panel_->vla_stop_client_->service_is_ready() &&
           std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
    }
    ASSERT_FALSE(panel_->vla_stop_client_->service_is_ready());
  }
  void updateVlaButton() { panel_->updateVlaButton(); }
  void expireCoordinatorState()
  {
    panel_->coordinator_state_time_ =
      StatusRequest::Clock::now() - std::chrono::seconds(3);
    panel_->refreshState();
  }
  void goHome() { panel_->goHome(); }
  void coordinatorState(const std::string & operation_state, const std::string & status_message)
  {
    panel_->applyState({
      rclcpp::Parameter("operation_state", operation_state),
      rclcpp::Parameter("status_message", status_message),
    });
  }
  void waitForStops(int expected)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (stops_ < expected && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
      QApplication::processEvents();
    }
    ASSERT_EQ(stops_, expected);
  }
  QString message() const { return panel_->status_label_->text(); }

  inline static std::unique_ptr<QApplication> application_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr status_service_;
  std::unique_ptr<ManipulationPanel> panel_;
  int starts_{0};
  int stops_{0};
};

TEST_F(ManipulationPanelTest, RequiresConfirmedImpedanceModeAndBothProcessingFlagsOff)
{
  EXPECT_FALSE(enabled());
  disabled(true, true);
  EXPECT_FALSE(enabled());
  mode("joint_impedance");
  EXPECT_TRUE(enabled());
  disabled(false, true);
  EXPECT_FALSE(enabled());
  disabled(true, false);
  EXPECT_FALSE(enabled());
  disabled(true, true);
  mode("joint_velocity");
  EXPECT_FALSE(enabled());
  mode("joint_impedance", true);
  EXPECT_FALSE(enabled());
  mode("fault");
  EXPECT_FALSE(enabled());
}

TEST_F(ManipulationPanelTest, ReloadingRobotEndpointsRequiresFreshEsdfStatus)
{
  disabled(true, true);
  mode("joint_impedance");
  ASSERT_TRUE(enabled());
  reloadRobotEndpoints();
  EXPECT_FALSE(enabled());
  disabled(true, true);
  EXPECT_TRUE(enabled());
}

TEST_F(ManipulationPanelTest, InvalidStatusAndActiveOperationsDisableRun)
{
  disabled(true, true);
  mode("joint_impedance");
  busy(true);
  EXPECT_FALSE(enabled());
  busy(false);
  EXPECT_TRUE(enabled());
  operation("PICKING");
  EXPECT_FALSE(enabled());
  operation("IDLE");
  EXPECT_TRUE(enabled());
  status("{invalid");
  EXPECT_FALSE(enabled());
  status(
    R"({"mode":"joint_impedance","transitioning":false,"requested_mode":null,)"
    R"("message":"partial failure","failures":["semantic stop failed"]})");
  EXPECT_FALSE(enabled());
  invoke();
  EXPECT_EQ(starts_, 0);
}

TEST_F(ManipulationPanelTest, SendsVlaStartAndDisplaysRejection)
{
  disabled(true, true);
  mode("joint_impedance");
  click();
  EXPECT_FALSE(enabled());
  waitForMessage("Model still loading");
  EXPECT_EQ(starts_, 1);
  EXPECT_EQ(message(), "Model still loading");
  EXPECT_FALSE(enabled());
  vlaStatus("idle");
  EXPECT_TRUE(enabled());
}

TEST_F(ManipulationPanelTest, CancelRemainsAvailableWhileStartIsPending)
{
  disabled(true, true);
  mode("joint_impedance");
  click();
  EXPECT_TRUE(cancellable());
  cancel();
  waitForMessage("Stop accepted");
  EXPECT_EQ(stops_, 1);
  EXPECT_FALSE(enabled());
  vlaStatus("idle");
  EXPECT_TRUE(enabled());
}

TEST_F(ManipulationPanelTest, CancelStopsHomingAndWaitsForConfirmedIdle)
{
  disabled(true, true);
  mode("joint_impedance");
  vlaStatus("homing");
  operation("IDLE");
  EXPECT_TRUE(cancellable());
  EXPECT_FALSE(modeEnabled());
  cancel();
  waitForMessage("Stop accepted");
  EXPECT_EQ(stops_, 1);
  vlaStatus("stopping");
  EXPECT_FALSE(enabled());
  vlaUnavailable();
  EXPECT_FALSE(enabled());
  EXPECT_TRUE(cancellable());
  vlaStatus("idle");
  EXPECT_TRUE(enabled());
  EXPECT_FALSE(cancellable());
}

TEST_F(ManipulationPanelTest, LocksMotionAndModeControlsUntilVlaStatusIsKnown)
{
  disabled(true, true);
  mode("joint_impedance");
  resetVlaStatus();
  operation("IDLE");
  EXPECT_FALSE(enabled());
  EXPECT_FALSE(modeEnabled());
  EXPECT_FALSE(homeEnabled());
  EXPECT_FALSE(recoverEnabled());
  EXPECT_TRUE(cancellable());

  vlaStatus("idle");
  operation("IDLE");
  EXPECT_TRUE(enabled());
  EXPECT_TRUE(modeEnabled());
  EXPECT_TRUE(homeEnabled());
  EXPECT_TRUE(recoverEnabled());

  vlaUnavailable();
  operation("IDLE");
  EXPECT_FALSE(enabled());
  EXPECT_FALSE(modeEnabled());
  EXPECT_FALSE(homeEnabled());
  EXPECT_FALSE(recoverEnabled());
  EXPECT_TRUE(cancellable());
}

TEST_F(ManipulationPanelTest, PreservesMotionAndModeControlsWhenVlaIsNotDeployed)
{
  recreatePanelWithoutVla();
  operation("IDLE");
  EXPECT_FALSE(enabled());
  EXPECT_TRUE(modeEnabled());
  EXPECT_TRUE(homeEnabled());
  EXPECT_TRUE(recoverEnabled());
}

TEST_F(ManipulationPanelTest, CancelSendsFollowUpStopWhenDelayedStartSucceeds)
{
  auto start_node = std::make_shared<rclcpp::Node>("delayed_vla_start");
  start_service_.reset();
  start_service_ = start_node->create_service<std_srvs::srv::Trigger>(
    "/fr3_vla_pi05_leader/start_inference",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr response) {
      ++starts_;
      response->success = true;
      response->message = "Started";
    });
  waitForStartService();
  disabled(true, true);
  mode("joint_impedance");

  click();
  ASSERT_TRUE(cancellable());
  cancel();

  // Process stop on node_ while start remains pending on start_node.
  waitForMessage("Stop accepted");
  EXPECT_EQ(stops_, 1);
  EXPECT_EQ(starts_, 0);
  vlaStatus("idle");
  EXPECT_FALSE(enabled());
  EXPECT_FALSE(modeEnabled());

  // Now let the delayed start succeed; cancellation must issue a follow-up stop.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (stops_ < 2 && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(start_node);
    rclcpp::spin_some(node_);
    QApplication::processEvents();
  }
  EXPECT_EQ(starts_, 1);
  EXPECT_EQ(stops_, 2);
  waitForMessage("Stop accepted");
  vlaStatus("idle");
  EXPECT_TRUE(enabled());
  EXPECT_TRUE(modeEnabled());
}

TEST_F(ManipulationPanelTest, CancelSendsFollowUpStopWhenStartResolvesAfterDeadline)
{
  auto start_node = std::make_shared<rclcpp::Node>("timed_out_vla_start");
  start_service_.reset();
  start_service_ = start_node->create_service<std_srvs::srv::Trigger>(
    "/fr3_vla_pi05_leader/start_inference",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr response) {
      ++starts_;
      response->success = true;
      response->message = "Started late";
    });
  waitForStartService();
  disabled(true, true);
  mode("joint_impedance");

  click();
  // Simulate the 2-second client deadline expiring before the server handles start.
  expireVlaStart();
  EXPECT_FALSE(enabled());
  ASSERT_TRUE(cancellable());
  cancel();
  waitForMessage("Stop accepted");
  EXPECT_EQ(stops_, 1);
  EXPECT_EQ(starts_, 0);

  // Idle status must not unlock controls while the timed-out start is still unresolved.
  vlaStatus("idle");
  EXPECT_FALSE(enabled());
  EXPECT_FALSE(modeEnabled());

  // When the delayed start finally resolves after the deadline, issue a follow-up stop.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (stops_ < 2 && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(start_node);
    rclcpp::spin_some(node_);
    QApplication::processEvents();
  }
  EXPECT_EQ(starts_, 1);
  EXPECT_EQ(stops_, 2);
  waitForMessage("Stop accepted");
  vlaStatus("idle");
  EXPECT_TRUE(enabled());
  EXPECT_TRUE(modeEnabled());
}

TEST_F(ManipulationPanelTest, CoordinatorMotionCommandsDisableVlaUntilFreshOperationState)
{
  auto coordinator_node = std::make_shared<rclcpp::Node>("coordinator_home_test");
  int home_calls = 0;
  auto home_service = coordinator_node->create_service<std_srvs::srv::Trigger>(
    "/manipulation_coordinator/home",
    [&home_calls](const std_srvs::srv::Trigger::Request::SharedPtr,
                  std_srvs::srv::Trigger::Response::SharedPtr response) {
      ++home_calls;
      response->success = true;
      response->message = "Homing started";
    });
  waitForHomeService();
  disabled(true, true);
  mode("joint_impedance");
  // Deployed coordinator must report a confirmed state before Run VLA enables.
  EXPECT_FALSE(enabled());
  coordinatorState("IDLE", "Idle");
  ASSERT_TRUE(enabled());

  // Latch motion ownership immediately when Go home is sent.
  goHome();
  EXPECT_FALSE(enabled());
  invoke();
  EXPECT_EQ(starts_, 0);

  // Even after the home service accepts, keep VLA disabled until a fresh state snapshot arrives.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (message() != "Homing started" && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(coordinator_node);
    rclcpp::spin_some(node_);
    QApplication::processEvents();
  }
  ASSERT_EQ(home_calls, 1);
  EXPECT_FALSE(enabled());

  coordinatorState("HOMING", "Homing");
  EXPECT_FALSE(enabled());

  coordinatorState("IDLE", "Idle");
  EXPECT_TRUE(enabled());
}

TEST_F(ManipulationPanelTest, StopTimeoutSendsQueuedFollowUpStopAfterStartResolves)
{
  auto start_node = std::make_shared<rclcpp::Node>("start_before_stop_timeout");
  auto stop_node = std::make_shared<rclcpp::Node>("stalled_stop");
  start_service_.reset();
  stop_service_.reset();
  start_service_ = start_node->create_service<std_srvs::srv::Trigger>(
    "/fr3_vla_pi05_leader/start_inference",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr response) {
      ++starts_;
      response->success = true;
      response->message = "Started";
    });
  stop_service_ = stop_node->create_service<std_srvs::srv::Trigger>(
    "/fr3_vla_pi05_leader/stop_inference",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr response) {
      ++stops_;
      response->success = true;
      response->message = "Stop accepted";
    });
  waitForStartService();
  disabled(true, true);
  mode("joint_impedance");

  click();
  ASSERT_TRUE(cancellable());
  cancel();

  // Start resolves while the initial stop response is still missing, queuing a follow-up stop.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (starts_ < 1 && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(start_node);
    rclcpp::spin_some(node_);
    QApplication::processEvents();
  }
  ASSERT_EQ(starts_, 1);
  QApplication::processEvents();

  // Initial stop times out; panel must send the queued follow-up stop rather than discarding it.
  expireVlaStop();
  const auto stop_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (stops_ < 2 && std::chrono::steady_clock::now() < stop_deadline) {
    rclcpp::spin_some(stop_node);
    rclcpp::spin_some(node_);
    QApplication::processEvents();
  }
  EXPECT_EQ(stops_, 2);
  vlaStatus("idle");
  EXPECT_TRUE(enabled());
}

TEST_F(ManipulationPanelTest, ModeSwitchDisablesVlaUntilFreshStructuredStatusConfirmsCompletion)
{
  auto mode_node = std::make_shared<rclcpp::Node>("mode_switch_test");
  auto velocity_service = mode_node->create_service<std_srvs::srv::Trigger>(
    "/mode_orchestrator/joint_velocity",
    [](const std_srvs::srv::Trigger::Request::SharedPtr,
       std_srvs::srv::Trigger::Response::SharedPtr response) {
      response->success = true;
      response->message = "Transition accepted";
    });
  waitForModeService("joint_velocity");
  disabled(true, true);
  mode("joint_impedance");
  ASSERT_TRUE(enabled());

  clickMode("joint_velocity");
  EXPECT_FALSE(enabled());
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (message() != "Transition accepted" && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(mode_node);
    rclcpp::spin_some(node_);
    QApplication::processEvents();
  }
  // Accepting the transition must not re-enable Run VLA from cached readiness or stale status.
  EXPECT_FALSE(enabled());
  mode("joint_impedance");
  EXPECT_FALSE(enabled());
  mode("joint_velocity");
  EXPECT_FALSE(enabled());
  mode("joint_impedance");
  EXPECT_TRUE(enabled());
}

TEST_F(ManipulationPanelTest, ModeSwitchToJointImpedanceEnablesVlaWhenStatusArrivesBeforeResponse)
{
  auto mode_node = std::make_shared<rclcpp::Node>("mode_switch_status_first_test");
  auto impedance_service = mode_node->create_service<std_srvs::srv::Trigger>(
    "/mode_orchestrator/joint_impedance",
    [](const std_srvs::srv::Trigger::Request::SharedPtr,
       std_srvs::srv::Trigger::Response::SharedPtr response) {
      response->success = true;
      response->message = "Joint impedance active";
    });
  waitForModeService("joint_impedance");
  disabled(true, true);
  mode("joint_velocity");
  ASSERT_FALSE(enabled());

  clickMode("joint_impedance");
  // Completed status arrives before the Trigger response returns.
  mode("joint_impedance");
  EXPECT_FALSE(enabled());

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (message() != "Joint impedance active" && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(mode_node);
    rclcpp::spin_some(node_);
    QApplication::processEvents();
  }
  EXPECT_TRUE(enabled());
}

TEST_F(ManipulationPanelTest, RequiresStopServiceBeforeEnablingRunVla)
{
  disabled(true, true);
  mode("joint_impedance");
  ASSERT_TRUE(enabled());
  stop_service_.reset();
  waitForStopServiceGone();
  updateVlaButton();
  EXPECT_FALSE(enabled());
}

TEST_F(ManipulationPanelTest, CancelSendsFollowUpCancelWhenCoordinatorCommandResolvesAfterCancel)
{
  auto home_node = std::make_shared<rclcpp::Node>("delayed_home_test");
  auto cancel_node = std::make_shared<rclcpp::Node>("fast_cancel_test");
  int home_calls = 0;
  int cancel_calls = 0;
  auto home_service = home_node->create_service<std_srvs::srv::Trigger>(
    "/manipulation_coordinator/home",
    [&home_calls](const std_srvs::srv::Trigger::Request::SharedPtr,
                  std_srvs::srv::Trigger::Response::SharedPtr response) {
      ++home_calls;
      response->success = true;
      response->message = "Homing started";
    });
  auto cancel_service = cancel_node->create_service<std_srvs::srv::Trigger>(
    "/manipulation_coordinator/cancel",
    [&cancel_calls](const std_srvs::srv::Trigger::Request::SharedPtr,
                    std_srvs::srv::Trigger::Response::SharedPtr response) {
      ++cancel_calls;
      response->success = true;
      response->message = cancel_calls == 1 ? "No operation is in progress" : "Cancelled";
    });
  waitForHomeService();
  waitForCancelService();

  goHome();
  ASSERT_TRUE(cancellable());
  cancel();

  // First cancel reaches coordinator before home.
  const auto first_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (cancel_calls < 1 && std::chrono::steady_clock::now() < first_deadline) {
    rclcpp::spin_some(cancel_node);
    rclcpp::spin_some(node_);
    QApplication::processEvents();
  }
  ASSERT_EQ(cancel_calls, 1);
  EXPECT_EQ(home_calls, 0);
  // An IDLE update or second Home click while Home is still pending must not overlap or clear cancel.
  operation("IDLE");
  EXPECT_FALSE(homeEnabled());
  goHome();

  // Now let home resolve; panel must send a follow-up cancel.
  const auto second_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (cancel_calls < 2 && std::chrono::steady_clock::now() < second_deadline) {
    rclcpp::spin_some(home_node);
    rclcpp::spin_some(cancel_node);
    rclcpp::spin_some(node_);
    QApplication::processEvents();
  }
  EXPECT_EQ(home_calls, 1);
  EXPECT_EQ(cancel_calls, 2);
}

TEST_F(ManipulationPanelTest, StaleCoordinatorStateDisablesRunVlaUntilRefreshed)
{
  auto coordinator_node = std::make_shared<rclcpp::Node>("stale_coordinator_test");
  auto home_service = coordinator_node->create_service<std_srvs::srv::Trigger>(
    "/manipulation_coordinator/home",
    [](const std_srvs::srv::Trigger::Request::SharedPtr,
       std_srvs::srv::Trigger::Response::SharedPtr response) {
      response->success = true;
      response->message = "ok";
    });
  waitForHomeService();
  disabled(true, true);
  mode("joint_impedance");
  coordinatorState("IDLE", "Idle");
  ASSERT_TRUE(enabled());

  expireCoordinatorState();
  EXPECT_FALSE(enabled());

  coordinatorState("IDLE", "Idle");
  EXPECT_TRUE(enabled());
}

}  // namespace object_manipulation_primitives_rviz
