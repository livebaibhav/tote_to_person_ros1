#ifndef ROS_CLASS_H
#define ROS_CLASS_H

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "anscer_msgs/msg/motor_diagnostics_array.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Quaternion.h"
#include "LowerLevelInterface.h"

class RosClass : public rclcpp::Node
{
public:
    RosClass(const rclcpp::NodeOptions & options);
    ~RosClass();

    geometry_msgs::msg::Twist getCommandVelocity();
    bool getEStopStatus();

    void sendOdometry(const nav_msgs::msg::Odometry &odom);
    void sendReadParameters(const readParameters &parameterValue);
    void updateTF(const nav_msgs::msg::Odometry &odom);

private:
    void initializeParameters();
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    void eStopCallback(const std_msgs::msg::Bool::SharedPtr msg);

    // Subscribers
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr e_stop_sub_;

    // Publishers
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
    rclcpp::Publisher<anscer_msgs::msg::MotorDiagnosticsArray>::SharedPtr motor_diag_pub_;

    // TF Broadcaster
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // Member variables
    geometry_msgs::msg::Twist m_cmdVel;
    bool m_eStop = false;
    rclcpp::Time m_cmdVelPrevUpdateTime;

    // Parameters
    std::string m_cmdVelTopic;
    std::string m_odomTopic;
    std::string m_emergencyStopTopic;
    std::string m_motorDiagnosticsTopic;
    std::string m_batteryTopic;
    double m_cmdVelResetTimeout;
    int m_controllerType;

    // A simple enum to distinguish controller types
    enum ControllerType {
        ROBOTEQ_DEVICE = 1
    };
};

#endif // ROS_CLASS_H
