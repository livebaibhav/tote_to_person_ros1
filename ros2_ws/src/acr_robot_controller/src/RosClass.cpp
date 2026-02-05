#include "RosClass.h"

using std::placeholders::_1;

/**
* @brief  Constructor for the Computations
*/
RosClass::RosClass() : Node("acr_robot_controller")
{
    RCLCPP_INFO(this->get_logger(), "RosClass Constructor called ");

    initializeParameters();

    /*Subscribers*/
    cmdVelSub       = this->create_subscription<geometry_msgs::msg::Twist>(
        m_cmdVelTopic, 1, std::bind(&RosClass::cmdVelCallback, this, _1));
    eStopSub        = this->create_subscription<std_msgs::msg::Bool>(
        m_emergencyStopTopic, 1, std::bind(&RosClass::eStopCallback, this, _1));

    /*Publishers*/
    odomPub         = this->create_publisher<nav_msgs::msg::Odometry>(m_odomTopic, 1);
    batteryPub      = this->create_publisher<sensor_msgs::msg::BatteryState>(m_batteryTopic, 1);

    if(m_controllerType == ROBOTEQ_DEVICE)
    {
        motorDiagPub   = this->create_publisher<anscer_msgs::msg::MotorDiagnosticsArray>(m_motorDiagnosticsTopic, 1);
    }

    m_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    m_cmdVelPrevUpdateTime = this->now();
}

/**
* @brief  Destructor for the Computations
*/

RosClass::~RosClass()
{
    // Destructor logic if any
}

/**
* @brief  Initializes the parameters
*/
void RosClass::initializeParameters()
{
    this->declare_parameter("controller_type", 1);
    m_controllerType = this->get_parameter("controller_type").as_int();

    this->declare_parameter("cmd_topic", "cmd_vel");
    m_cmdVelTopic = this->get_parameter("cmd_topic").as_string();

    this->declare_parameter("odom_topic", "odom");
    m_odomTopic = this->get_parameter("odom_topic").as_string();

    this->declare_parameter("emergency_stop_topic", "e_stop");
    m_emergencyStopTopic = this->get_parameter("emergency_stop_topic").as_string();

    this->declare_parameter("motor_diagnostics_topic", "motor_diagnostics");
    m_motorDiagnosticsTopic = this->get_parameter("motor_diagnostics_topic").as_string();

    this->declare_parameter("battery_topic", "bms/battery_state");
    m_batteryTopic = this->get_parameter("battery_topic").as_string();

    this->declare_parameter("cmd_vel_timeout", 0.25);
    m_cmdVelResetTimeout = this->get_parameter("cmd_vel_timeout").as_double();
}

/**
* @brief  Call back for command velocities for robot
*/
void RosClass::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    m_cmdVel  = *msg;
    m_cmdVelPrevUpdateTime = this->now();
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
   rclcpp::Duration elapsedTime = this->now() - m_cmdVelPrevUpdateTime;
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
    odomPub->publish(odom);
}


/**
* @brief  Publishing the transformation about odom frame
* @param odom value computed for the robot
*/
void RosClass::updateTF(const nav_msgs::msg::Odometry &odom)
{
    geometry_msgs::msg::Pose inputPose;
    std::string targetFrame           = "base_footprint"; // removed leading slash
    std::string parentFrame           = "odom_frame"; // removed leading slash
    inputPose.position                = odom.pose.pose.position;
    inputPose.orientation             = odom.pose.pose.orientation;

    // tf2::Transform setOrigin and setRotation
    m_transform.setOrigin(tf2::Vector3(inputPose.position.x,inputPose.position.y, 0.0) );
    m_transform.setRotation(tf2::Quaternion(inputPose.orientation.x, inputPose.orientation.y, inputPose.orientation.z, inputPose.orientation.w)); // Note: tf2 quat constructor is x,y,z,w or w,x,y,z? It's x,y,z,w usually. Wait, tf::Quaternion is x,y,z,w. tf2 is x,y,z,w.
    // Actually tf2::Quaternion(x,y,z,w)

    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->now();
    t.header.frame_id = parentFrame;
    t.child_frame_id = targetFrame;
    t.transform.translation.x = inputPose.position.x;
    t.transform.translation.y = inputPose.position.y;
    t.transform.translation.z = 0.0;
    t.transform.rotation = inputPose.orientation;

    m_broadcaster->sendTransform(t);
}



/**
* @brief  Publishing the read parmaters from the controller
* @param parameterValue the read parameters in the readParameters structure
*/
void RosClass::sendReadParameters(const readParameters &parameterValue)
{
    std_msgs::msg::Bool emergencyState;
    emergencyState.data = parameterValue.m_emergencyFeedback;
   // emergencyPub->publish(emergencyState);

    // std_msgs::msg::UInt8 modeSelMsg;
    // modeSelMsg.data = parameterValue.m_modeSelectionFeedback;
    // modeSelPub->publish(modeSelMsg);

    if (m_controllerType == ROBOTEQ_DEVICE)
    {
        anscer_msgs::msg::MotorDiagnosticsArray motorDiagnosticsArray;
        motorDiagnosticsArray.motor_diagnostics = parameterValue.m_roboteqDiagnosticsFeedback.motor_diagnostics;
        sensor_msgs::msg::BatteryState batteryMsg;

        batteryMsg.header.stamp = this->now();
        batteryMsg.charge   = 100.0f; //Dummy value as charge cannot be calculated
        batteryMsg.capacity = 120.0f; //Dummy value as capacity is unknown
        batteryMsg.design_capacity = 120.0f; //Dummy design capcity
        batteryMsg.percentage = 1.0f; //Dummy percentage
        batteryMsg.power_supply_status = 1;
        batteryMsg.power_supply_health = 1;
        batteryMsg.power_supply_technology = 2;
        batteryMsg.present = 1;
        batteryMsg.voltage  = parameterValue.m_batteryVoltage;
        batteryMsg.current  = parameterValue.m_batteryCurrent;

        batteryPub->publish(batteryMsg);
        motorDiagPub->publish(motorDiagnosticsArray);
    }
}
