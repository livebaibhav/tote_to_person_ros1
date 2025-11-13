#ifndef LOWER_LEVEL_COMPUTATIONS_H
#define LOWER_LEVEL_COMPUTATIONS_H

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "anscer_msgs/msg/pgv_pose.hpp"
#include "Utilities.h"

#define LEFT 0
#define RIGHT 1
#define CW 0
#define CCW 1

using namespace std;
/**
   * @class LowerLevelComputations
   * @brief Handles odometry calculations and motor command generation.
   */
class LowerLevelComputations
{
public:
    LowerLevelComputations();
    ~LowerLevelComputations();

    void initializeComputation(const geometry_msgs::msg::Twist &cmdVel, writeParameters &writeParam);
    void updateOdometry(uint32_t deltaTime, const readParameters &readParam, nav_msgs::msg::Odometry &odometryData);

private:
    /*Member functions*/
    void initializeParameters(); // This will need to be adapted to get params from a non-node class
    void velocityLimiter(double &linearVel, double &angularVel);
    void motorDriveCommands(writeParameters &writeParam);
    void processEncoderValues(const uint32_t &leftEncoder, const uint32_t &rightEncoder);
    double ticksToMeters(long ticks);

    // Barcode callback is removed as this class is no longer a ROS node.
    // That functionality should be moved to RosClass if needed.

    /*Member variables*/
    int32_t m_lastReading[2] = {0,0};
    int32_t m_lastDiffReading[2] ={0,0};
    double m_wheelSeperation, m_wheelRadius, m_gearRatio, m_ticksPerRevolutionBaseMotor;
    double m_linearVelocityLimit, m_angularVelocityLimit;
    double m_linearVelocity, m_angularVelocity;
    double m_odomPose[3] = {0.0, 0.0, 0.0};
    double m_odomVel[3] = {0.0, 0.0, 0.0};
    double m_deltaLeftWheel, m_deltaRightWheel;
    double m_meterPerTick;
    double m_TPR;
    bool m_initEncoder[2] = {false, false};
    std::string m_odomFrame, m_baseFrame;

    // PGV global pose is removed as barcode callback is no longer here.
};

#endif // LOWER_LEVEL_COMPUTATIONS_H
