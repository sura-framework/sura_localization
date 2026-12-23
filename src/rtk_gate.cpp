#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

/*
 * Puerta RTK delante de navsat_transform_node.
 *
 * navsat calcula la transformacion GPS -> map una sola vez, con el primer
 * fix que recibe, y acepta cualquier fix (basta con que no sea NO_FIX).
 * Si ese primer fix es un GPS normal (1-3 m de error), el error se queda
 * para toda la prueba.
 *
 * Este nodo no deja pasar nada hasta tener un fix RTK fijo:
 *   - status == STATUS_GBAS_FIX (el broadcaster lo pone con RTK float o fixed)
 *   - precision horizontal (de la covarianza) < max_h_acc_m, que es lo que
 *     separa fixed (~1-2 cm) de float (decimetros)
 *
 * Con gate_only_until_first_fix = true, despues del primer fix bueno deja
 * pasar todos los fixes; el EKF ya pondera cada uno por su covarianza.
 */
class RtkGateNode : public rclcpp::Node
{
public:
  RtkGateNode()
  : Node("rtk_gate")
  {
    input_topic_ = this->declare_parameter<std::string>(
      "input_topic",
      "sensors/gps/fix"
    );

    output_topic_ = this->declare_parameter<std::string>(
      "output_topic",
      "sensors/gps/fix_rtk"
    );

    max_h_acc_m_ = this->declare_parameter<double>(
      "max_h_acc_m",
      0.05
    );

    gate_only_until_first_fix_ = this->declare_parameter<bool>(
      "gate_only_until_first_fix",
      true
    );

    /*
     * QoS por defecto (reliable): el broadcaster publica reliable, y un
     * publisher reliable vale tanto para navsat (best effort) como para
     * gps_anchor_node (reliable).
     */
    fix_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>(
      output_topic_,
      10
    );

    fix_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
      input_topic_,
      10,
      std::bind(&RtkGateNode::fixCallback, this, std::placeholders::_1)
    );

    RCLCPP_INFO(this->get_logger(), "RTK gate started");
    RCLCPP_INFO(this->get_logger(), "input_topic: %s", input_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "output_topic: %s", output_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "max_h_acc_m: %.3f", max_h_acc_m_);
    RCLCPP_INFO(
      this->get_logger(),
      "gate_only_until_first_fix: %s",
      gate_only_until_first_fix_ ? "true" : "false"
    );
  }

private:
  /*
   * Precision horizontal (1 sigma, en metros) a partir de la covarianza.
   * Devuelve NaN si la covarianza no es conocida.
   */
  static double horizontalAccuracy(const sensor_msgs::msg::NavSatFix & fix)
  {
    const double var_x = fix.position_covariance[0];
    const double var_y = fix.position_covariance[4];

    if (fix.position_covariance_type ==
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN ||
      !std::isfinite(var_x) || !std::isfinite(var_y) ||
      var_x <= 0.0 || var_y <= 0.0)
    {
      return std::numeric_limits<double>::quiet_NaN();
    }

    return std::sqrt(std::max(var_x, var_y));
  }

  bool isRtkFixed(const sensor_msgs::msg::NavSatFix & fix, double & h_acc) const
  {
    h_acc = horizontalAccuracy(fix);

    return
      fix.status.status == sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX &&
      std::isfinite(fix.latitude) &&
      std::isfinite(fix.longitude) &&
      std::isfinite(h_acc) &&
      h_acc < max_h_acc_m_;
  }

  void fixCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
  {
    if (gate_open_ && gate_only_until_first_fix_) {
      fix_pub_->publish(*msg);
      return;
    }

    double h_acc = 0.0;

    if (!isRtkFixed(*msg, h_acc)) {
      if (!gate_open_) {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          5000,
          "Waiting for RTK fixed: status=%d h_acc=%.3f m (need status=%d and h_acc < %.3f m)",
          msg->status.status,
          h_acc,
          sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX,
          max_h_acc_m_
        );
      }
      return;
    }

    if (!gate_open_) {
      gate_open_ = true;
      RCLCPP_INFO(
        this->get_logger(),
        "First RTK fixed: lat=%.9f lon=%.9f h_acc=%.3f m. Gate open.",
        msg->latitude,
        msg->longitude,
        h_acc
      );
    }

    fix_pub_->publish(*msg);
  }

  std::string input_topic_;
  std::string output_topic_;

  double max_h_acc_m_;
  bool gate_only_until_first_fix_;
  bool gate_open_{false};

  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fix_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RtkGateNode>());
  rclcpp::shutdown();

  return 0;
}
