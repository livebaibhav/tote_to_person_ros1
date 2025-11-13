#include "LowerLevelInterface.h"
#include "rclcpp/rclcpp.hpp"
#include <chrono>

/**
* @brief  Constructor for the LowerLevelInterface
*/
LowerLevelInterface::LowerLevelInterface(std::shared_ptr<RosClass> ros_class_ptr)
    : p_getVariables(ros_class_ptr)
{
    initializeParameters();
    p_lowerLevelComputation = std::make_unique<LowerLevelComputations>();

    // Since Client and AHighLevelController are not fully implemented in ROS2,
    // their initialization is removed for now. A proper ROS2 implementation
    // would likely use services or actions.

    m_lastTime = m_currentTime = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();

    RCLCPP_INFO(p_getVariables->get_logger(), "LowerLevelInterface Constructor called");
}

/**
* @brief  Destructor for the LowerLevelInterface
*/
LowerLevelInterface::~LowerLevelInterface()
{
}

/**
* @brief  Initialize parameters from the parameter server
*/
void LowerLevelInterface::initializeParameters()
{
    p_getVariables->declare_parameter("publish_tf", true);
    p_getVariables->get_parameter("publish_tf", m_publishTF);

    // Controller type is assumed to be handled by RosClass
    m_odom.pose.pose.orientation.z = 0.0;
    m_odom.pose.pose.orientation.w = 1.0;
}

/**
* @brief  Entire control flow for the LowerLevelInterface
*/
void LowerLevelInterface::controlFlow()
{
    m_currentTime = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    m_deltaTime = m_currentTime - m_lastTime;

    geometry_msgs::msg::Twist cmdVel = p_getVariables->getCommandVelocity();
    bool eStopStatus = p_getVariables->getEStopStatus();

    if (eStopStatus)
    {
        RCLCPP_ERROR_THROTTLE(p_getVariables->get_logger(), *p_getVariables->get_clock(), 2000,
                              "Lower level Robot in emergency stop condition");
        resetCmdVelocity(cmdVel);
    }

    diagnoseMotorControllerHealth(m_readParams, cmdVel);
    RCLCPP_WARN(p_getVariables->get_logger(), "Linear : %f   Angular : %f", cmdVel.linear.x, cmdVel.angular.z);

    p_lowerLevelComputation->initializeComputation(cmdVel, m_writeParams);

    // These lines are commented out as they depend on the unimplemented Client/AHighLevelController
    // p_highLevelController->writeCommands(m_writeParams);
    // p_highLevelController->readCommands(m_readParams);

    p_lowerLevelComputation->updateOdometry(m_deltaTime, m_readParams, m_odom);

    p_getVariables->sendOdometry(m_odom);
    p_getVariables->sendReadParameters(m_readParams);

    if (m_publishTF)
    {
        p_getVariables->updateTF(m_odom);
    }

    m_lastTime = m_currentTime;
}

/**
* @brief  Diagnose motor controller health and stops the robot if any error observed
*/
void LowerLevelInterface::diagnoseMotorControllerHealth(const readParameters &readParams, geometry_msgs::msg::Twist &cmdVel)
{
    anscer_msgs::msg::MotorDiagnosticsArray motorDiagnosticsArray = readParams.m_roboteqDiagnosticsFeedback;

    bool motorErrorCondition = (motorDiagnosticsArray.motor_diagnostics[0].fault_flags.overheat ||
                                motorDiagnosticsArray.motor_diagnostics[0].fault_flags.overvoltage ||
                                motorDiagnosticsArray.motor_diagnostics[0].fault_flags.undervoltage ||
                                motorDiagnosticsArray.motor_diagnostics[0].fault_flags.short_circuit ||
                                motorDiagnosticsArray.motor_diagnostics[0].fault_flags.emergency_stop ||
                                motorDiagnosticsArray.motor_diagnostics[0].fault_flags.motor_setup_fault ||
                                motorDiagnosticsArray.motor_diagnostics[0].fault_flags.mosfet_failure);

    if(motorErrorCondition)
    {
        RCLCPP_ERROR(p_getVariables->get_logger(), "Robot stopping due to motor errors, please check /motor_diagnostics topic for details");
        resetCmdVelocity(cmdVel);
    }
}

/**
* @brief  Resets the command velocity for robot
*/
void LowerLevelInterface::resetCmdVelocity(geometry_msgs::msg::Twist &cmdVel)
{
    cmdVel.linear.x  = 0.0;
    cmdVel.angular.z = 0.0;
}

/**
* @brief Main function
*/
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions options;
    auto ros_class_node = std::make_shared<RosClass>(options);

    // Spin the node in a separate thread
    std::thread spin_thread([&]() {
        rclcpp::spin(ros_class_node);
    });

    LowerLevelInterface lowerlevelcontroller(ros_class_node);

    rclcpp::Rate rate(40);

    while(rclcpp::ok())
    {
        lowerlevelcontroller.controlFlow();
        rate.sleep();
    }

    spin_thread.join();
    rclcpp::shutdown();
    return 0;
}
