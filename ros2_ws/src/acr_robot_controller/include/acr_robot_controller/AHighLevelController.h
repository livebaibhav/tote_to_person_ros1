#ifndef AHIGHLEVELCONTROLLER_H
#define AHIGHLEVELCONTROLLER_H

#include <rclcpp/rclcpp.hpp>
#include <iostream>
#include <bitset>


#include "Utilities.h"


class AHighLevelController
{
public:
    // AHighLevelController(){}
    virtual ~AHighLevelController(){}
    virtual void writeCommands(writeParameters &writeParams) = 0;
    virtual void readCommands(readParameters &readParam) = 0;
};

#endif
