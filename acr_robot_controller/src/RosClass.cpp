#include "RosClass.h"
#include "rclcpp/rclcpp.hpp"

/**
* @brief  Constructor for the RosClass
*/
RosClass::RosClass(const rclcpp::NodeOptions & options)
    : Node("acr_robot_controller_node", options)
{
    RCLCPP_INFO(this->get_logger(), "RosClass Constructor called");

    initializeParameters();

    /*Subscribers*/
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        m_cmdVelTopic, 1, std::bind(&RosClass::cmdVelCallback, this, std::placeholders::_1));
    e_stop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        m_emergencyStopTopic, 1, std::bind(&RosClass::eStopCallback, this, std::placeholders::_1));

    /*Publishers*/
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(m_odomTopic, 1);
    battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>(m_batteryTopic, 1);

    if(m_controllerType == ROBOTEQ_DEVICE)
    {
        motor_diag_pub_ = this->create_publisher<anscer_msgs::msg::MotorDiagnosticsArray>(m_motorDiagnosticsTopic, 1);
    }

    // Initialize the transform broadcaster
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
}

/**
* @brief  Destructor for the RosClass
*/
RosClass::~RosClass()
{
    // Destructor logic can be added here if needed.
}

/**
* @brief  Initializes the parameters
*/
void RosClass::initializeParameters()
{
    this->declare_parameter<int>("controller_type", 1);
    this->declare_parameter<std::string>("cmd_topic", "cmd_vel");
    this->declare_parameter<std::string>("odom_topic", "odom");
    this->declare_parameter<std::string>("emergency_stop_topic", "e_stop");
    this->declare_parameter<std::string>("motor_diagnostics_topic", "motor_diagnostics");
    this->declare_parameter<std::string>("battery_topic", "bms/battery_state");
    this->declare_parameter<double>("cmd_vel_timeout", 0.25);

    this->get_parameter("controller_type", m_controllerType);
    this->get_parameter("cmd_topic", m_cmdVelTopic);
    this->get_parameter("odom_topic", m_odomTopic);
    this->get_parameter("emergency_stop_topic", m_emergencyStopTopic);
    this->get_parameter("motor_diagnostics_topic", m_motorDiagnosticsTopic);
    this->get_parameter("battery_topic", m_batteryTopic);
    this->get_parameter("cmd_vel_timeout", m_cmdVelResetTimeout);
}

/**
* @brief  Call back for command velocities for robot
*/
void RosClass::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    m_cmdVel = *msg;
    m_cmdVelPrevUpdateTime = this->get_clock()->now();
}

/**
* @brief  Call back for emergency stops(UI/Hardware)
*/
void RosClass::eStopCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
    m_eStop = msg->data;
}

/*Getter Functions*/

/**
* @brief  Access the robot velocity command
* @return velocity command to the interface class
*/
geometry_msgs::msg::Twist RosClass::getCommandVelocity()
{
   bool resetVel = false;
   rclcpp::Duration elapsedTime = this->get_clock()->now() - m_cmdVelPrevUpdateTime;
   if(elapsedTime.seconds() >= m_cmdVelResetTimeout) resetVel = true;

   if(m_eStop || resetVel)
   {
     m_cmdVel.linear.x  = 0.0;
     m_cmdVel.angular.z = 0.0;
   }
   return m_cmdVel;
}

/**
* @brief  Gets the estop status
* @return boolean value of estop status
*/
bool RosClass::getEStopStatus()
{
    return m_eStop;
}

/**
* @brief  Publishing the odometry value for the robot
* @param odom value computed for the robot
*/
void RosClass::sendOdometry(const nav_msgs::msg::Odometry &odom)
{
    odom_pub_->publish(odom);
}

/**
* @brief  Publishing the transformation about odom frame
* @param odom value computed for the robot
*/
void RosClass::updateTF(const nav_msgs::msg::Odometry &odom)
{
    geometry_msgs::msg::TransformStamped t;

    t.header.stamp = this->get_clock()->now();
    t.header.frame_id = "odom";
    t.child_frame_id = "base_footprint";

    t.transform.translation.x = odom.pose.pose.position.x;
    t.transform.translation.y = odom.pose.pose.position.y;
    t.transform.translation.z = 0.0;

    t.transform.rotation = odom.pose.pose.orientation;

    tf_broadcaster_->sendTransform(t);
}

/**
* @brief  Publishing the read parameters from the controller
* @param parameterValue the read parameters in the readParameters structure
*/
void RosClass::sendReadParameters(const readParameters &parameterValue)
{
    if (m_controllerType == ROBOTEQ_DEVICE)
    {
        anscer_msgs::msg::MotorDiagnosticsArray motorDiagnosticsArray;
        motorDiagnosticsArray.motor_diagnostics = parameterValue.m_roboteqDiagnosticsFeedback.motor_diagnostics;

        sensor_msgs::msg::BatteryState batteryMsg;
        batteryMsg.header.stamp = this->get_clock()->now();
        batteryMsg.charge   = 100.0f; //Dummy value
        batteryMsg.capacity = 120.0f; //Dummy value
        batteryMsg.design_capacity = 120.0f; //Dummy value
        batteryMsg.percentage = 1.0f; //Dummy value
        batteryMsg.power_supply_status = 1;
        batteryMsg.power_supply_health = 1;
        batteryMsg.power_supply_technology = 2;
        batteryMsg.present = 1;
        batteryMsg.voltage  = parameterValue.m_batteryVoltage;
        batteryMsg.current  = parameterValue.m_batteryCurrent;

        battery_pub_->publish(batteryMsg);
        motor_diag_pub_->publish(motorDiagnosticsArray);
    }
}
