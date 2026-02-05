#include "LowerLevelComputations.h"

using std::placeholders::_1;

/**
* @brief  Constructor for the LowerLevelComputations
*/
LowerLevelComputations::LowerLevelComputations(rclcpp::Node::SharedPtr node) : node_(node)
{
    RCLCPP_INFO(node_->get_logger(), "LowerLevelComputations Constructor called");
    initializeParameters();

    barcodePoseSub    = node_->create_subscription<anscer_msgs::msg::PGVPose>(
        m_barcodeGlobalTopic, 1, std::bind(&LowerLevelComputations::barcodeCallback, this, _1));
    debugCmdVelPub    = node_->create_publisher<geometry_msgs::msg::Twist>(m_debugCmdVelTopic, 1);
}


/**
* @brief  Destructor for the LowerLevelController
*/
LowerLevelComputations::~LowerLevelComputations()
{
}



/**
* @brief  Reads parameters from parameter server
*/
void LowerLevelComputations::initializeParameters()
{
    node_->declare_parameter("robot.wheel_seperation", 0.39);
    m_wheelSeperation = node_->get_parameter("robot.wheel_seperation").as_double();

    node_->declare_parameter("robot.wheel_radius", 0.10);
    m_wheelRadius = node_->get_parameter("robot.wheel_radius").as_double();

    node_->declare_parameter("robot.TPR", 16384.0);
    m_TPR = node_->get_parameter("robot.TPR").as_double();

    node_->declare_parameter("robot.linear_vel_limit", 2.0);
    m_linearVelocityLimit = node_->get_parameter("robot.linear_vel_limit").as_double();

    node_->declare_parameter("robot.angular_vel_limit", 1.0);
    m_angularVelocityLimit = node_->get_parameter("robot.angular_vel_limit").as_double();

    node_->declare_parameter("robot.gearRatio", 9.0);
    m_gearRatio = node_->get_parameter("robot.gearRatio").as_double();

    node_->declare_parameter("odom_frame", "odom_frame");
    m_odomFrame = node_->get_parameter("odom_frame").as_string();

    node_->declare_parameter("base_frame", "base_footprint");
    m_baseFrame = node_->get_parameter("base_frame").as_string();

    node_->declare_parameter("barcode_global_topic", "barcode/global");
    m_barcodeGlobalTopic = node_->get_parameter("barcode_global_topic").as_string();

    node_->declare_parameter("debug_cmd_topic", "debug/cmd_vel");
    m_debugCmdVelTopic = node_->get_parameter("debug_cmd_topic").as_string();

}


/**
* @brief  Subscribes the Barcode data from PGV for the odometry correction
*/
void LowerLevelComputations::barcodeCallback(const anscer_msgs::msg::PGVPose::SharedPtr msg)
{
    m_pgvGlobalPose = *msg;
    m_barCodeDataReceived = true;
}


/**
* @brief  Initializes the lower level computation by converting cmdVel to differential kinematics
* @param command velocity (geometry_msgs::Twist) ,left and right counts per second (double)
*/
void LowerLevelComputations::initializeComputation(const geometry_msgs::msg::Twist &cmdVel, writeParameters &writeParam)
{
    m_meterPerTick= (2*M_PI*m_wheelRadius)/(m_TPR*m_gearRatio);

    m_linearVelocity  = cmdVel.linear.x;
    m_angularVelocity = cmdVel.angular.z;

    velocityLimiter(m_linearVelocity, m_angularVelocity);

    geometry_msgs::msg::Twist cmdMsg;
    cmdMsg.linear.x  = m_linearVelocity;
    cmdMsg.angular.z = m_angularVelocity;
    debugCmdVelPub->publish(cmdMsg);

    motorDriveCommands(writeParam);
}

/**
* @brief  Ensuring the robot velocity stay within the bounds
* @param command linear and angular velocity (double)
*/
void LowerLevelComputations::velocityLimiter(double &linearVel, double &angularVel)
{
    if (linearVel > m_linearVelocityLimit)
    {
        linearVel = m_linearVelocityLimit;
    }
    else if (linearVel < -m_linearVelocityLimit)
    {
        linearVel = -m_linearVelocityLimit;
    }

    if (angularVel > m_angularVelocityLimit)
    {
        angularVel = m_angularVelocityLimit;
    }
    else if (angularVel < -m_angularVelocityLimit)
    {
        angularVel = -m_angularVelocityLimit;
    }
}

/**
* @brief  Compute the motor driver commands in counts per second
* @param left and right counts per second (double)
*/
void LowerLevelComputations::motorDriveCommands(writeParameters &writeParam)
{
    double leftSpeed    = m_linearVelocity + m_angularVelocity * m_wheelSeperation / 2.0;
    double rightSpeed   = m_linearVelocity - m_angularVelocity * m_wheelSeperation / 2.0;

    double leftRPM      = 60 / (2 * M_PI * m_wheelRadius) * leftSpeed;
    double rightRPM     = 60 / (2 * M_PI * m_wheelRadius) * rightSpeed;


    /*Roboteq expects leftRPM  or rightRPM*/
    writeParam.m_leftMotorCommand = int(leftRPM*m_gearRatio);
    writeParam.m_rightMotorCommand = int(rightRPM*m_gearRatio);

}

/**
* @brief  Updates the odometry using delta time,and encoder ticks
* @param delta time in ms(double),encoder ticks in left and right (long),odometry (nav_msgs::Odometry)
*/
/*TODO : Careful with data types*/
void LowerLevelComputations::updateOdometry(uint32_t deltaTime,const readParameters &readParam,nav_msgs::msg::Odometry &odometryData)
{


    /*Note: To account for the arc and inplace turns*/
    uint32_t leftEncoder  = readParam.m_rightEncoder;
    uint32_t rightEncoder = readParam.m_leftEncoder;
    processEncoderValues(leftEncoder, rightEncoder);

    if (deltaTime == 0)
    {
        return;
    }


    /*Since the LeftRPM is already inverted,deltaLeftWheel also should be inverted so as to unaffect the kinematics calculations*/
    m_deltaLeftWheel   =  m_lastDiffReading[RIGHT]  * m_meterPerTick;
    m_deltaRightWheel  =  m_lastDiffReading[LEFT] * m_meterPerTick;



    if (std::isnan(m_deltaLeftWheel))
    {
        m_deltaLeftWheel = 0.0;
    }

    if (std::isnan(m_deltaRightWheel))
    {
        m_deltaRightWheel = 0.0;
    }


    double deltaTheta = (m_deltaRightWheel - m_deltaLeftWheel) / m_wheelSeperation;
    double deltaS     = (m_deltaRightWheel + m_deltaLeftWheel) / 2.0;


    double leftMotorRPM                = readParam.m_leftSpeed/m_gearRatio;
    double rightMotorRPM               = readParam.m_rightSpeed/m_gearRatio;


    double rightSpeed                  = leftMotorRPM*2*M_PI*m_wheelRadius/60;
    double leftSpeed                   = rightMotorRPM*2*M_PI*m_wheelRadius/60;


    double v = deltaS/(deltaTime*0.001);
    double w = deltaTheta/(deltaTime*0.001);

    RCLCPP_WARN(node_->get_logger(), "v : %f w: %f", v,w);


    if(m_barCodeDataReceived)
    {
        m_odomPose[0]                       = m_pgvGlobalPose.x;
        m_odomPose[1]                       = m_pgvGlobalPose.y;
        m_odomPose[2]                       = m_pgvGlobalPose.yaw;
    }
    else
    {
        m_odomPose[0]                      += deltaS * cos(m_odomPose[2] + (deltaTheta / 2.0));
        m_odomPose[1]                      += deltaS * sin(m_odomPose[2] + (deltaTheta / 2.0));
        m_odomPose[2]                      += deltaTheta;
    }



    m_odomVel[0]                        = v;
    m_odomVel[1]                        = 0.0;
    m_odomVel[2]                        = w;


    odometryData.header.stamp           = node_->now();
    odometryData.header.frame_id        = m_odomFrame;
    odometryData.child_frame_id         = m_baseFrame;

    odometryData.pose.pose.position.x   = m_odomPose[0];
    odometryData.pose.pose.position.y   = m_odomPose[1];
    odometryData.pose.pose.position.z   = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, m_odomPose[2]);
    odometryData.pose.pose.orientation = tf2::toMsg(q);

    odometryData.twist.twist.linear.x   = m_odomVel[0];
    odometryData.twist.twist.angular.z  = m_odomVel[2];

    m_barCodeDataReceived = false;

}

double LowerLevelComputations::ticksToMeters(long ticks)
{
    return (2 * M_PI * m_wheelRadius * ticks) / m_TPR;
}

/**
* @brief  Reads the encoder values from the controller
* @param ticks for left and right motor (long)
*/
void LowerLevelComputations::processEncoderValues(const uint32_t &leftEncoder, const uint32_t &rightEncoder)
{
    uint32_t currentReading;

    currentReading = leftEncoder;
    if (!m_initEncoder[LEFT])
    {
        m_lastReading[LEFT]         = currentReading;
        m_lastDiffReading[LEFT]     = 0;
        m_initEncoder[LEFT]         = true;
    }

    m_lastDiffReading[LEFT]         = currentReading - m_lastReading[LEFT];
    m_lastReading[LEFT]             = currentReading;



    currentReading = rightEncoder;
    if (!m_initEncoder[RIGHT])
    {
        m_lastReading[RIGHT]        = currentReading;
        m_lastDiffReading[RIGHT]    = 0;
        m_initEncoder[RIGHT]        = true;
    }
    m_lastDiffReading[RIGHT]        = currentReading - m_lastReading[RIGHT];
    m_lastReading[RIGHT]            = currentReading;

}
