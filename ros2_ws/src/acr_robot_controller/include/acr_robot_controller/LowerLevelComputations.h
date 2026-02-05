#ifndef LOWER_LEVEL_COMPUTATIONS_H
#define LOWER_LEVEL_COMPUTATIONS_H

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "anscer_msgs/msg/pgv_pose.hpp"

#include "Utilities.h"

#define LEFT 0
#define RIGHT 1

#define CW 0
#define CCW 1

using namespace std;

class LowerLevelComputations
{
public:

    LowerLevelComputations(rclcpp::Node::SharedPtr node);
    ~LowerLevelComputations();

    void initializeComputation(const geometry_msgs::msg::Twist &cmdVel, writeParameters &writeParam);
    void updateOdometry(uint32_t deltaTime,const readParameters &readParam,nav_msgs::msg::Odometry &odometryData);

private:

    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<anscer_msgs::msg::PGVPose>::SharedPtr barcodePoseSub;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr debugCmdVelPub;

    /*Member functions*/

    void initializeParameters();
    void velocityLimiter(double &linearVel, double &angularVel);
    void motorDriveCommands(writeParameters &writeParam);
    void processEncoderValues(const uint32_t &leftEncoder, const uint32_t &rightEncoder);
    void barcodeCallback(const anscer_msgs::msg::PGVPose::SharedPtr msg);
    double ticksToMeters(long ticks);

    /*Member variables*/

    int32_t m_lastReading[2] = {0,0};
    int32_t m_lastDiffReading[2] ={0,0};
    double m_wheelSeperation, m_wheelRadius,m_gearRatio ,m_ticksPerRevolutionBaseMotor;
    double m_linearVelocityLimit, m_angularVelocityLimit;
    double m_linearVelocity, m_angularVelocity;
    double m_odomPose[3] = {0.0, 0.0, 0.0};
    double m_odomVel[3] = {0.0, 0.0, 0.0};
    double m_deltaLeftWheel,m_deltaRightWheel;
    double m_meterPerTick;
    double m_TPR;
    bool m_initEncoder[2] = {false, false};
    bool m_barCodeDataReceived = false;
    std::string m_odomFrame, m_baseFrame,m_barcodeGlobalTopic,m_debugCmdVelTopic;
    anscer_msgs::msg::PGVPose m_pgvGlobalPose;
};
#endif
