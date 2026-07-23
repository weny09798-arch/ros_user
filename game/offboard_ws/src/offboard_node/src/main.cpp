/**
 * main.cpp - Entry point for offboard_node
 */
#include "offboard_node/offboard_node.h"

int main(int argc, char** argv)
{
    ros::init(argc, argv, "offboard_node");

    OffboardNode node;
    node.run();

    return 0;
}
