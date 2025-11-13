#include "LowerLevelComputations.h"
#include <cmath>
#include "tf2/utils.h"

/**
* @brief  Constructor for the Computations
*/
LowerLevelComputations::LowerLevelComputations()
{
    initializeParameters();
}

/**
* @brief  Destructor for the Computations
*/
LowerLevelComputations::~LowerLevelComputations()
{
}

/**
* @brief  Initializes the parameters
*/
void LowerLevelComputations::initializeParameters()
{
    // These parameters are hardcoded for now. In a proper ROS2 architecture,
    // they should be passed from the RosClass node during construction.
    m_wheelSeperation = 0.5; // example value
    m_wheelRadius = 0.1;     // example value
    m_gearRatio = 1.0;       // example value
    m_ticksPerRevolutionBaseMotor = 1024; // example value
    m_linearVelocityLimit = 1.0;   // example value
    m_angularVelocityLimit = 1.5; // example value
    m_odomFrame = "odom";
    m_baseFrame = "base_footprint";

    m_TPR = m_gearRatio * m_ticksPerRevolutionBaseMotor;
    m_meterPerTick = (2 * M_PI * m_wheelRadius) / m_TPR;
}

/**
* @brief  Initialize the computation for the robot by taking the cmd vel
*/
void LowerLevelComputations::initializeComputation(const geometry_msgs::msg::Twist &cmdVel, writeParameters &writeParam)
{
    m_linearVelocity  = cmdVel.linear.x;
    m_angularVelocity = cmdVel.angular.z;

    velocityLimiter(m_linearVelocity, m_angularVelocity);
    motorDriveCommands(writeParam);
}

/**
* @brief  Limits the velocity for the robot based on the set limits
*/
void LowerLevelComputations::velocityLimiter(double &linearVel, double &angularVel)
{
    if (linearVel > m_linearVelocityLimit)
        linearVel = m_linearVelocityLimit;
    else if (linearVel < -m_linearVelocityLimit)
        linearVel = -m_linearVelocityLimit;

    if (angularVel > m_angularVelocityLimit)
        angularVel = m_angularVelocityLimit;
    else if (angularVel < -m_angularVelocityLimit)
        angularVel = -m_angularVelocityLimit;
}

/**
* @brief  Computes the motor drive commands for the left and right motors
*/
void LowerLevelComputations::motorDriveCommands(writeParameters &writeParam)
{
    double velLeft  = m_linearVelocity - (m_angularVelocity * m_wheelSeperation / 2.0);
    double velRight = m_linearVelocity + (m_angularVelocity * m_wheelSeperation / 2.0);

    writeParam.m_leftMotorCommand  = (velLeft * m_TPR) / (2 * M_PI * m_wheelRadius);
    writeParam.m_rightMotorCommand = (velRight * m_TPR) / (2 * M_PI * m_wheelRadius);
}

/**
* @brief  Process the encoder values by handling the overflow conditions
*/
void LowerLevelComputations::processEncoderValues(const uint32_t &leftEncoder, const uint32_t &rightEncoder)
{
    long currentReading[2];
    currentReading[LEFT]  = leftEncoder;
    currentReading[RIGHT] = rightEncoder;

    if (!m_initEncoder[LEFT])
    {
        m_lastReading[LEFT] = currentReading[LEFT];
        m_initEncoder[LEFT] = true;
    }
    if (!m_initEncoder[RIGHT])
    {
        m_lastReading[RIGHT] = currentReading[RIGHT];
        m_initEncoder[RIGHT] = true;
    }

    m_lastDiffReading[LEFT]  = currentReading[LEFT] - m_lastReading[LEFT];
    m_lastDiffReading[RIGHT] = currentReading[RIGHT] - m_lastReading[RIGHT];

    m_lastReading[LEFT]  = currentReading[LEFT];
    m_lastReading[RIGHT] = currentReading[RIGHT];

    m_deltaLeftWheel  = ticksToMeters(m_lastDiffReading[LEFT]);
    m_deltaRightWheel = ticksToMeters(m_lastDiffReading[RIGHT]);
}

/**
* @brief  Update odometry based on the encoder readings
*/
void LowerLevelComputations::updateOdometry(uint32_t deltaTime, const readParameters &readParam, nav_msgs::msg::Odometry &odometryData)
{
    processEncoderValues(readParam.m_leftMotorEncoder, readParam.m_rightMotorEncoder);

    double cycleDistance = (m_deltaRightWheel + m_deltaLeftWheel) / 2.0;
    double cycleAngle    = (m_deltaRightWheel - m_deltaLeftWheel) / m_wheelSeperation;

    double avgAngle = m_odomPose[2] + (cycleAngle / 2.0);

    if (avgAngle > M_PI)
        avgAngle -= 2 * M_PI;
    else if (avgAngle < -M_PI)
        avgAngle += 2 * M_PI;

    m_odomPose[0] += cycleDistance * cos(avgAngle);
    m_odomPose[1] += cycleDistance * sin(avgAngle);
    m_odomPose[2] += cycleAngle;

    if (m_odomPose[2] > M_PI)
        m_odomPose[2] -= 2 * M_PI;
    else if (m_odomPose[2] < -M_PI)
        m_odomPose[2] += 2 * M_PI;

    // Velocities
    if (deltaTime > 0) {
        m_odomVel[0] = cycleDistance / (deltaTime / 1000.0);
        m_odomVel[1] = 0.0;
        m_odomVel[2] = cycleAngle / (deltaTime / 1000.0);
    } else {
        m_odomVel[0] = 0.0;
        m_odomVel[1] = 0.0;
        m_odomVel[2] = 0.0;
    }

    // Populate odometry message
    odometryData.header.frame_id = m_odomFrame;
    odometryData.child_frame_id = m_baseFrame;

    odometryData.pose.pose.position.x = m_odomPose[0];
    odometryData.pose.pose.position.y = m_odomPose[1];
    odometryData.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, m_odomPose[2]);
    odometryData.pose.pose.orientation.x = q.x();
    odometryData.pose.pose.orientation.y = q.y();
    odometryData.pose.pose.orientation.z = q.z();
    odometryData.pose.pose.orientation.w = q.w();

    odometryData.twist.twist.linear.x = m_odomVel[0];
    odometryData.twist.twist.angular.z = m_odomVel[2];
}

/**
* @brief Converts encoder ticks to meters
*/
double LowerLevelComputations::ticksToMeters(long ticks)
{
    return (double)ticks * m_meterPerTick;
}
