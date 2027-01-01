#include <memory>
#include "motor_pid/asi_pid.hpp"

#include <cstdint>
#include <functional>

namespace asi_pid_node
{
  AsiPidNode::AsiPidNode() : Node("asi_pid_node")
  {

    kp_ = this->declare_parameter("kp", 2.0);
    ki_ = this->declare_parameter("ki", 0.01);
    kd_ = this->declare_parameter("kd", 0.01);
    out_max_ = this->declare_parameter("out_max", 3000.0);

    target_subscriber = this->create_subscription<std_msgs::msg::Float64>(
      "/motor1/target",
      rclcpp::SystemDefaultsQos(),
      std::bind(&AsiPidNode::target_callback,this,std::placeholders::_1)
    );

    feedback_subscriber_ = this->create_subscription<std_msgs::msg::MotorFeedback>(
      "/motor1/target",
      rclcpp::SystemDefaultsQos(),
      std::bind(&AsiPidNode::target_callback,this,std::placeholders::_1)
    );

    publisher_ = this->create_publishere<std_msgs::Int16>("/motor1/output",rclcpp::SystemsQoS());

    using namespace std::chrono_literals;

    timer_ = this->create_wall_timer(
      1ms,
      std::bind(&AsiPidNode::timer_callback,this)
    );

    RCLCPP_INFO(this->get_logger(), "asi_pid_nodeを起動しました");
  }

  void AsiPidNode::target_callback(const std_msgs::msg::Float64::SharedPtr msg)
  {
    target_ = msg->data;
    target_time_ = std::chrono:: steady_clock::now();
  }

  void AsiPidNode::feedback_callback(const calamaro_msgs::msg::MotorFeedback::SharedPtr msg)
  {
    actual_ = msg->velocity;
    actual_time_ = std::chrono:: steady_clock::now();
  }


  // PIDの計算
  double AsiPidNode::calc_pid()
  {
      const double dt = 0.001;  // 計算周期（秒）。タイマーの1msと合わせる

      // 誤差 = 目標 - 現在
      const double error = target_ - actual_;

      // I：誤差をためる
      const double next_integral = integral_ + error * dt;

      // D：誤差の変化の速さ（最初の１回は前の誤差がないので0）
      double derivative = 0.0;
      if (!is_first_)
      {
          derivative = (error - prev_error_) / dt;
      }
      prev_error_ = error;
      is_first_ = false;

      // P + I + D
      const double raw = kp_ * error + ki_ * next_integral + kd_ * derivative;

      // 出力を -out_max_ ～ out_max_ の範囲におさめる
      double output = raw;
      if (output > out_max_)
      {
          output = out_max_;
      }
      if (output < -out_max_)
      {
          output = -out_max_;
      }

      // 出力が上限に張り付いている間は、誤差をためすぎないようにする
      if (raw == output || raw * error < 0.0)
      {
          integral_ = next_integral;
      }

      return output;
  }

  // PIDの計算をはじめの状態に戻す
  void AsiPidNode::reset_pid()
  {
      integral_ = 0.0;
      prev_error_ = 0.0;
      is_first_ = true;
  }

  void AsiPidNode::timer_callback()
  {
      using namespace std::chrono_literals;

      // 今回送るメッセージはInt16（整数）である。最初は0が入っている
      auto publish_msg = std_msgs::msg::Int16();

      const auto now = std::chrono::steady_clock::now();

      if (now - target_time_ > 500ms || now - actual_time_ > 500ms)
      {
          // 受信が0.5秒途切れたら、0を送って止める
          reset_pid();
      }
      else
      {
          publish_msg.data = static_cast<int16_t>(calc_pid());
      }

      // publisher_がpublish_msgを送信する
      publisher_->publish(publish_msg);
  }
  
}

class AsiPidNode : public rclcpp::Node
{
public:
  AsiPidNode()
  : rclcpp::Node("asi_pid_node")
  {
    RCLCPP_INFO(this->get_logger(), "asi_pid_node started");
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<asi_pid_node::AsiPidNode>());
  rclcpp::shutdown();
  return 0;
}
