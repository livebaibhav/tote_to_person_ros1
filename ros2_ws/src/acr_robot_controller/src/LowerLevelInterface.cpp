#include "LowerLevelInterface.h"

/**
* @brief  Constructor for the LowerLevelInterface
*/
LowerLevelInterface::LowerLevelInterface()
{
    // Instantiate the node
    p_getVariables = std::make_shared<RosClass>();

    initializeParameters();

    // Pass the node to LowerLevelComputations
    p_lowerLevelComputation = new LowerLevelComputations(p_getVariables);

    // Pass the node to Client
    p_client = new Client(p_getVariables, m_controllerType);
	p_highLevelController = p_client->getHighLevelController();

    //authenticationProcess();

    m_lastTime = m_currentTime = Utilities::millis();


    RCLCPP_INFO_NAMED(p_getVariables->get_logger(), "LowerLevelInterface","LowerLevelInterface Constructor called ");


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
    p_getVariables->declare_parameter("controller_type", 1);
    m_controllerType = p_getVariables->get_parameter("controller_type").as_int();

    p_getVariables->declare_parameter("publish_tf", true);
    m_publishTF = p_getVariables->get_parameter("publish_tf").as_bool();

    m_odom.pose.pose.orientation.z = 0.0;
    m_odom.pose.pose.orientation.w = 1.0;
}

void LowerLevelInterface::authenticationProcess()
{
    getMACAddress();
    if(m_macAddress == MACADDRESS)
    {
        RCLCPP_INFO_NAMED(p_getVariables->get_logger(), "LowerLevelInterface","LowerLevelInterface::Authentication succeeful");
    }
    else
    {
        RCLCPP_FATAL_NAMED(p_getVariables->get_logger(), "LowerLevelInterface","Authentication failed.Contact Vendor");
        //exit(0);
    }
}


/**
* @brief Access the MAC address
*/
void LowerLevelInterface::getMACAddress()
{
  int max_buffer = 256;
  char buffer[max_buffer];
  std::string str = "cat /sys/class/net/eth0/address";

  FILE *stream = popen(str.c_str(), "r");
  if (stream)
  {
    while (!feof(stream))
    {
        if (fgets(buffer, max_buffer, stream) != NULL)
        {

		m_macAddress.append(buffer);
        }

    }

    m_macAddress = m_macAddress.substr(0, m_macAddress.length() - 1);
    pclose(stream);

   }
}



/**
* @brief  Entire control flow for the LowerLevelInterface
*/
void LowerLevelInterface::controlFlow()
{
    m_currentTime = Utilities::millis();
    m_deltaTime = m_currentTime - m_lastTime;

    geometry_msgs::msg::Twist cmdVel     = p_getVariables->getCommandVelocity();
    bool eStopStatus                = p_getVariables->getEStopStatus();


    if (eStopStatus)
    {
        // THROTTLE in ROS2 takes clock and duration in ms
        RCLCPP_ERROR_THROTTLE(p_getVariables->get_logger(), *p_getVariables->get_clock(), 2000, "Lower level Robot in emergency stop condition");
        resetCmdVelocity(cmdVel);
    }

    diagnoseMotorControllerHealth(m_readParams,cmdVel);
    RCLCPP_WARN(p_getVariables->get_logger(), "Linear : %f   Angular : %f",cmdVel.linear.x,cmdVel.angular.z);

    p_lowerLevelComputation->initializeComputation(cmdVel, m_writeParams);

    /*Passes the left and right motor command to motor controller*/
    p_highLevelController->writeCommands(m_writeParams);

    /*Reads the left and right encoder readings from the motor controller*/
    p_highLevelController->readCommands(m_readParams);

    p_lowerLevelComputation->updateOdometry(m_deltaTime, m_readParams, m_odom);

    /*Publishes the odometry using the setter function*/
    p_getVariables->sendOdometry(m_odom);
    p_getVariables->sendReadParameters(m_readParams);

    /*Comment the following line if the transformation is not required to be published*/
    if (m_publishTF)
    {
        p_getVariables->updateTF(m_odom);
    }

    m_lastTime = m_currentTime;

}



/**
* @brief  Diagnose motor controller health and stops the robot if any error observed
*/
void LowerLevelInterface::diagnoseMotorControllerHealth(const readParameters &readParams,geometry_msgs::msg::Twist &cmdVel)
{

    anscer_msgs::msg::MotorDiagnosticsArray motorDiagnosticsArray = readParams.m_roboteqDiagnosticsFeedback;

    // return; // Kept the return as in original code

    if (motorDiagnosticsArray.motor_diagnostics.empty()) return;

    bool motorErrorCondition = (motorDiagnosticsArray.motor_diagnostics[0].fault_flags.overheat ||
                                motorDiagnosticsArray.motor_diagnostics[0].fault_flags.overvoltage ||
                                motorDiagnosticsArray.motor_diagnostics[0].fault_flags.undervoltage ||
                                motorDiagnosticsArray.motor_diagnostics[0].fault_flags.short_circuit ||
                                motorDiagnosticsArray.motor_diagnostics[0].fault_flags.emergency_stop ||
                                motorDiagnosticsArray.motor_diagnostics[0].fault_flags.motor_setup_fault ||
                                motorDiagnosticsArray.motor_diagnostics[0].fault_flags.mosfet_failure);

    if(motorErrorCondition)
    {
        RCLCPP_ERROR_NAMED(p_getVariables->get_logger(), "LowerLevelInterface","Robot stopping due to motor errors,please check /motor_diagnostics topic for details");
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
    auto lowerlevelcontroller = std::make_shared<LowerLevelInterface>();

    rclcpp::Rate rate(40);

    while(rclcpp::ok())
    {
        lowerlevelcontroller->controlFlow();
        rclcpp::spin_some(lowerlevelcontroller->getRosNode());
        rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}
