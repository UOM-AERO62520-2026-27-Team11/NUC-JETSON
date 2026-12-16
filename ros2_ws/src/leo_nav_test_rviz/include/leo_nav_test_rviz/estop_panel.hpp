#pragma once

#include <QLabel>
#include <QPushButton>
#include <QTimer>

#include <atomic>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/bool.hpp>

namespace leo_nav_test_rviz
{

// Big STOP / RESUME buttons publishing std_msgs/Bool on /estop.
// The status line shows /estop_state as reported by estop_gate on the robot,
// so "STOPPED" means the robot confirmed it, not just that the button was pressed.
class EStopPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit EStopPanel(QWidget * parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void onStop();
  void onResume();
  void refresh();

private:
  void send(bool stop);

  QPushButton * stop_button_;
  QPushButton * resume_button_;
  QLabel * status_;
  QTimer * timer_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_;

  std::atomic<int> state_{-1};                 // -1 unknown, 0 running, 1 stopped
  std::atomic<int64_t> last_state_ns_{0};      // steady clock, ns
};

}  // namespace leo_nav_test_rviz
