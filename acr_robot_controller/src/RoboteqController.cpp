#include "RoboteqController.h"

/**
* @brief  Constructor for the RoboteqController
*/
RoboteqController::RoboteqController()
{
    initialize();
}

/**
* @brief  Initializes the roboteq controller
*/
void RoboteqController::initialize()
{
    initializeParameters();
    m_roboteqDevice.connect(m_roboteqPort);
}

/**
* @brief  Initializes parameters
*/
void RoboteqController::initializeParameters()
{
    // Hardcoded port. In a real application, this should be passed in.
    m_roboteqPort = "/dev/ttyACM0";
}

/**
* @brief  Writes the motor command to the roboteq
*/
void RoboteqController::writeCommands(writeParameters &writeParams)
{
    m_leftSpeed  = writeParams.m_leftMotorCommand;
    m_rightSpeed = writeParams.m_rightMotorCommand;

    m_roboteqDevice.setSpeed(m_leftSpeed, m_rightSpeed);
}

/**
* @brief  Reads the motor command and other parameters from the roboteq
*/
void RoboteqController::readCommands(readParameters &readParam)
{
    m_leftEncoderReading  = m_roboteqDevice.readEncoder(1);
    m_rightEncoderReading = m_roboteqDevice.readEncoder(2);

    readParam.m_leftMotorEncoder  = m_leftEncoderReading;
    readParam.m_rightMotorEncoder = m_rightEncoderReading;

    readMotorControllerFlags(readParam.m_roboteqDiagnosticsFeedback);
    readBatteryParameters(readParam.m_batteryVoltage, readParam.m_batteryCurrent);
}

/**
* @brief  Sets the motor fault flags based on the read values
*/
void RoboteqController::setMotorFaultFlags(int setFaultFlags, anscer_msgs::msg::MotorFaultFlags &motorFaultFlags)
{
    motorFaultFlags.overheat = setFaultFlags & 0x01;
    motorFaultFlags.overvoltage = (setFaultFlags & 0x02) >> 1;
    motorFaultFlags.undervoltage = (setFaultFlags & 0x04) >> 2;
    motorFaultFlags.short_circuit = (setFaultFlags & 0x08) >> 3;
    motorFaultFlags.emergency_stop = (setFaultFlags & 0x10) >> 4;
    motorFaultFlags.motor_setup_fault = (setFaultFlags & 0x20) >> 5;
    motorFaultFlags.mosfet_failure = (setFaultFlags & 0x40) >> 6;
}

/**
* @brief  Sets the motor status flags based on the read values
*/
void RoboteqController::setMotorStatusFlags(int setStatusFlags, anscer_msgs::msg::MotorStatusFlags &motorStatusFlags)
{
    motorStatusFlags.serial_mode = setStatusFlags & 0x01;
    motorStatusFlags.pulse_mode = (setStatusFlags & 0x02) >> 1;
    motorStatusFlags.analog_mode = (setStatusFlags & 0x04) >> 2;
    motorStatusFlags.power_stage_off = (setStatusFlags & 0x08) >> 3;
    motorStatusFlags.stall_detected = (setStatusFlags & 0x10) >> 4;
    motorStatusFlags.at_limit = (setStatusFlags & 0x20) >> 5;
}

/**
* @brief  Reads motor controller flags
*/
void RoboteqController::readMotorControllerFlags(anscer_msgs::msg::MotorDiagnosticsArray &motorDiagnosticsArray)
{
    motorDiagnosticsArray.motor_diagnostics.resize(2); // Assuming 2 motors

    m_motorFaultFlags  = m_roboteqDevice.readFaultFlags();
    m_motorStatusFlags = m_roboteqDevice.readStatusFlags();

    setMotorFaultFlags(m_motorFaultFlags, motorDiagnosticsArray.motor_diagnostics[0].fault_flags);
    setMotorStatusFlags(m_motorStatusFlags, motorDiagnosticsArray.motor_diagnostics[0].status_flags);
}

/**
* @brief  Reads battery parameters
*/
void RoboteqController::readBatteryParameters(int &batteryVoltage, int &batteryCurrent)
{
    batteryVoltage = m_roboteqDevice.readBatteryVoltage();
    batteryCurrent = m_roboteqDevice.readBatteryCurrent();
}
