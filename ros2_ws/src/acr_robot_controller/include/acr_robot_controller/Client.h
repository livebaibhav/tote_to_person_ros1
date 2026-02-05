#ifndef CLIENT_H
#define CLIENT_H


#include "RoboteqController.h"
#include <rclcpp/rclcpp.hpp>

class Client {
public:
    Client(rclcpp::Node::SharedPtr node, int type)
    {
        RCLCPP_INFO_NAMED(node->get_logger(), "Client","Client costructor called with type %d", type);
        if (type == ROBOTEQ_DEVICE)
        {
            p_highLevelController = new RoboteqController(node);
        }
        else
        {
            p_highLevelController = NULL;
            RCLCPP_FATAL_NAMED(node->get_logger(), "Client","Please check the controller type selected");
            exit(0);
        }

    }

    ~Client()
    {
        if (p_highLevelController) {
            delete[] p_highLevelController;
            p_highLevelController = NULL;
        }
    }

    AHighLevelController* getHighLevelController() { return p_highLevelController; }

private:
    AHighLevelController* p_highLevelController;
};

#endif
