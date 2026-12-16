#include "leo_nav_test_rviz/estop_panel.hpp"

#include <QVBoxLayout>

#include <chrono>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace leo_nav_test_rviz
{

namespace
{
int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

EStopPanel::EStopPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  stop_button_ = new QPushButton("STOP");
  stop_button_->setMinimumHeight(70);
  stop_button_->setStyleSheet(
    "QPushButton { background-color: #d62828; color: white; font-size: 22px; font-weight: bold; }"
    "QPushButton:pressed { background-color: #8b1a1a; }");
  stop_button_->setToolTip("Block all motion commands and cancel the Nav2 goal");

  resume_button_ = new QPushButton("Resume");
  resume_button_->setMinimumHeight(32);
  resume_button_->setToolTip("Allow motion again. The robot moves only after a new goal.");

  status_ = new QLabel("Robot: waiting for estop_gate ...");
  status_->setAlignment(Qt::AlignCenter);
  status_->setWordWrap(true);

  auto * layout = new QVBoxLayout;
  layout->addWidget(stop_button_);
  layout->addWidget(resume_button_);
  layout->addWidget(status_);
  setLayout(layout);

  connect(stop_button_, &QPushButton::clicked, this, &EStopPanel::onStop);
  connect(resume_button_, &QPushButton::clicked, this, &EStopPanel::onResume);

  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &EStopPanel::refresh);
  timer_->start(200);
}

void EStopPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  pub_ = node_->create_publisher<std_msgs::msg::Bool>(
    "/estop", rclcpp::QoS(10).reliable());
  sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    "/estop_state", rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
      state_ = msg->data ? 1 : 0;
      last_state_ns_ = now_ns();
    });
}

void EStopPanel::send(bool stop)
{
  if (!pub_) {
    return;
  }
  std_msgs::msg::Bool msg;
  msg.data = stop;
  // Sent three times: cheap insurance against a dropped packet over Wi-Fi.
  for (int i = 0; i < 3; ++i) {
    pub_->publish(msg);
  }
}

void EStopPanel::onStop() {send(true);}
void EStopPanel::onResume() {send(false);}

void EStopPanel::refresh()
{
  const double age = (now_ns() - last_state_ns_.load()) * 1e-9;
  const int s = state_.load();
  if (s < 0 || age > 3.0) {
    status_->setText("Robot: NO ANSWER from estop_gate\n(test not running, or network problem)");
    status_->setStyleSheet("color: #b36b00; font-weight: bold;");
  } else if (s == 1) {
    status_->setText("Robot: STOPPED (confirmed)");
    status_->setStyleSheet("color: #d62828; font-weight: bold;");
  } else {
    status_->setText("Robot: running (motion allowed)");
    status_->setStyleSheet("color: #1b7f3b; font-weight: bold;");
  }
}

}  // namespace leo_nav_test_rviz

PLUGINLIB_EXPORT_CLASS(leo_nav_test_rviz::EStopPanel, rviz_common::Panel)
