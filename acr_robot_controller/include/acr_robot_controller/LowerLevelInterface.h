#ifndef LOWER_LEVEL_INTERFACE_H
#define LOWER_LEVEL_INTERFACE_H

#include <memory>
#include "RosClass.h"
#include "LowerLevelComputations.h"
#include "Client.h"

#define MACADDRESS "48:b0:2d:5f:86:30"

/**
   * @class LowerLevelInterface
   * @brief Lower level controller for reading encoders, writing to motor drivers, and publishing odometry.
   */
class LowerLevelInterface
{
public:
    /**
    * @brief  Constructor for the LowerLevelInterface
    */
    LowerLevelInterface(std::shared_ptr<RosClass> ros_class_ptr);

    /**
    * @brief  Destructor for the LowerLevelInterface
    */
    ~LowerLevelInterface();
    void controlFlow();

private:
    void initializeParameters();
    void authenticationProcess();
    void getMACAddress();
    void diagnoseMotorControllerHealth(const readParameters &readParams, geometry_msgs::msg::Twist &cmdVel);
    void resetCmdVelocity(geometry_msgs::msg::Twist &cmdVel);

    /*Member variables*/
    int64_t m_currentTime, m_lastTime, m_deltaTime;
    int m_controllerType = 1;
    bool m_publishTF = false;
    std::string m_macAddress;
    nav_msgs::msg::Odometry m_odom;
    writeParameters m_writeParams;
    readParameters m_readParams;

    /*Class instances*/
    std::shared_ptr<RosClass> p_getVariables;
    std::unique_ptr<Client> p_client;
    AHighLevelController *p_highLevelController;
    std::unique_ptr<LowerLevelComputations> p_lowerLevelComputation;
};

#endif // LOWER_LEVEL_INTERFACE_H
