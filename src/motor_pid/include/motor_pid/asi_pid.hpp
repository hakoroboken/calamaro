#include <rclcpp/rclcpp.hpp> // ROS2本体のライブラリ
#include <std_msgs/msg/float64.hpp> // 目標回転数のデータ形式（受信）
#include <std_msgs/msg/int16.hpp> // モーターへの出力のデータ形式（送信）
#include <calamaro_msgs/msg/motor_feedback.hpp> // 現在の回転数のデータ形式（受信）

// ここからはROS2ではなく、C++のライブラリ
#include <chrono> // 時間を扱うため

// 名前空間を定義する
namespace asi_pid_node
{
    // AsiPidNodeというクラスを定義する
    // rclcpp::Nodeというクラスを継承する
    class AsiPidNode : public rclcpp::Node
    {
        // 関数の中身は.cpp側で書く
        public:
        // コンストラクタ
        AsiPidNode();

        // 目標回転数を受信したときに呼び出される関数
        void target_callback(const std_msgs::msg::Float64::SharedPtr msg);

        // 現在の回転数を受信したときに呼び出される関数
        void feedback_callback(const calamaro_msgs::msg::MotorFeedback::SharedPtr msg);

        // タイマーで呼び出す関数（PIDを計算して送信する）
        void timer_callback();

        // PIDを計算して、モーターへの出力を返す関数
        double calc_pid();

        // PIDの計算をはじめの状態に戻す関数
        void reset_pid();

        // 変数は基本、プライベートで宣言する
        private:
        // タイマー
        rclcpp::TimerBase::SharedPtr timer_;

        // データを受信する本体
        rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr target_subscriber_;
        rclcpp::Subscription<calamaro_msgs::msg::MotorFeedback>::SharedPtr feedback_subscriber_;

        // データを送信する本体
        rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr publisher_;

        // PIDのゲイン
        double kp_;
        double ki_;
        double kd_;

        // 出力の上限
        double out_max_;

        // 誤差をためた値（Iで使う）
        double integral_ = 0.0;

        // １回前の誤差（Dで使う）
        double prev_error_ = 0.0;

        // 最初の計算かどうか
        bool is_first_ = true;

        // 目標回転数
        double target_ = 0.0;

        // 現在の回転数
        double actual_ = 0.0;

        // 最後に受信した時刻（通信が途切れたことを調べるため）
        std::chrono::steady_clock::time_point target_time_{};
        std::chrono::steady_clock::time_point actual_time_{};
    };
}