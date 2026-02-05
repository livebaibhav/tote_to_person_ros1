#ifndef ROS_CLASS_H
#define ROS_CLASS_H

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/bool.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <sensor_msgs/msg/battery_state.hpp>
#include "anscer_msgs/msg/battery_state.hpp"
#include "anscer_msgs/msg/motor_diagnostics_array.hpp"

#include "Utilities.h"

class RosClass : public rclcpp::Node
{
public:
    /**
    * @brief  Constructor for the Ros class
    */

    RosClass();

    /**
    * @brief  Destructor for the Ros class
    */
    ~RosClass();

    /*Getter Functions*/
    geometry_msgs::msg::Twist getCommandVelocity();
    bool getEStopStatus();
    bool setRelayState();
    bool getBrakeActivationState();

    /*Setter function*/
    void sendOdometry(const nav_msgs::msg::Odometry &odom);
    void sendReadParameters(const readParameters &parameterValue);
    void updateTF(const nav_msgs::msg::Odometry &odom);


private:

    /**
     * @brief ROS Subscriber
    */
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr eStopSub;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSub;

    /**
     * @brief ROS Publishers
    */
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPub;
    rclcpp::Publisher<anscer_msgs::msg::MotorDiagnosticsArray>::SharedPtr motorDiagPub;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr emergencyPub;
    rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr batteryPub;

    /**
     * @brief ROS timers
    */
    rclcpp::Time m_cmdVelPrevUpdateTime;


    /*Member Functions*/

    void eStopCallback(const std_msgs::msg::Bool::SharedPtr msg);
    void initializeParameters();
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);



    /*Member variables*/
    int m_controllerType;
    bool m_eStop = false;
    bool m_isBrakeActivated = false;
    bool m_relayState = false;
    std::string m_odomTopic,m_cmdVelTopic,m_emergencyStopTopic,m_emergencyButtonTopic, m_motorDiagnosticsTopic,m_batteryTopic;
    std::string m_modeSelTopic;
    std::string m_relayStateService;
    geometry_msgs::msg::Twist m_cmdVel;
    double m_cmdVelResetTimeout = 0.25f;


    std::unique_ptr<tf2_ros::TransformBroadcaster> m_broadcaster;
    tf2::Transform m_transform;
};

#endif
