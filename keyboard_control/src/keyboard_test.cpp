#include <ros/ros.h>
#include <std_msgs/String.h>
#include <signal.h>

bool execute_program = false;
bool running = true;

void keyCallback(const std_msgs::String::ConstPtr& msg) {
    if (msg->data == "s") {
        execute_program = true;
        ROS_INFO("Program execution enabled.");
    } else if (msg->data == "e") {
        execute_program = false;
        ROS_INFO("Program execution disabled.");
    }
}

void mySigintHandler(int sig) {
    running = false;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "keyboard_test_node", ros::init_options::NoSigintHandler);
    ros::NodeHandle nh;

    ros::Subscriber key_sub = nh.subscribe("/keyboard/control", 10, keyCallback);

    signal(SIGINT, mySigintHandler);

    ros::Rate loop_rate(10);
    while (running && ros::ok()) {
        if (execute_program) {
            // Place your program logic here
            ROS_INFO("Executing program...");
        } else {
            ROS_INFO("Program execution is disabled.");
        }

        ros::spinOnce();
        loop_rate.sleep();
    }

    std::cout << "\nKeyboard test node shutting down..." << std::endl;
    return 0;
}
