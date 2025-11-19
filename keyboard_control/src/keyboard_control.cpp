#include <ros/ros.h>
#include <std_msgs/String.h>
#include <iostream>
#include <signal.h>
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>

bool running = true;

void mySigintHandler(int sig) {
    running = false;
}

char getch() {
    char buf = 0;
    struct termios old = {0};
    if (tcgetattr(0, &old) < 0)
        perror("tcsetattr()");
    old.c_lflag &= ~ICANON;
    old.c_lflag &= ~ECHO;
    old.c_cc[VMIN] = 1;
    old.c_cc[VTIME] = 0;
    if (tcsetattr(0, TCSANOW, &old) < 0)
        perror("tcsetattr ICANON");

    fd_set set;
    struct timeval timeout;
    FD_ZERO(&set);
    FD_SET(0, &set);
    timeout.tv_sec = 0;
    timeout.tv_usec = 100000; // 100 ms

    int res = select(1, &set, NULL, NULL, &timeout);
    if (res > 0) {
        if (read(0, &buf, 1) < 0)
            perror("read()");
    }

    old.c_lflag |= ICANON;
    old.c_lflag |= ECHO;
    if (tcsetattr(0, TCSADRAIN, &old) < 0)
        perror("tcsetattr ~ICANON");
    return buf;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "keyboard_input_node", ros::init_options::NoSigintHandler);
    ros::NodeHandle nh;
    ros::Publisher key_pub = nh.advertise<std_msgs::String>("/keyboard/control", 10);
    bool trigger_flag = false, init_flag = false;
    signal(SIGINT, mySigintHandler);
    ROS_WARN("\nPlease press keyboard 'i' to contrl MAV to reach the initial pose firstly;\nThen please press 't' to trigger exploration.\nPlease press 's' to start and 'e' to end or pause exploration.");
    ros::Rate loop_rate(10);
    while (running && ros::ok()) {
        std_msgs::String msg;
        char input = getch();
        if (input == 'i') {
            if (init_flag){
                ROS_WARN("MAV has been initialized, please donot press 'i' ");
                continue;
            }
            msg.data = std::string(1, input);
            key_pub.publish(msg);
            ROS_INFO("Pressed 'i' to initialize MAV");
            init_flag = true;
        } else if (input == 't') {
            if (trigger_flag){
                ROS_WARN("Has triggered exploration, please donot press 't' ");
                continue;
            }    
            msg.data = std::string(1, input);
            key_pub.publish(msg);
            ROS_INFO("Pressed 't' to trigger exploration!");
            trigger_flag = true;
        } else if (input == 's') {
            msg.data = std::string(1, input);
            key_pub.publish(msg);
            ROS_INFO("Pressed 's' to start exploration!");
        }else if (input == 'e') {
            msg.data = std::string(1, input);
            key_pub.publish(msg);
            ROS_INFO("Pressed 'e' to end or pause exploration!");
        }
        ros::spinOnce();
        loop_rate.sleep();
    }

    std::cout << "\nKeyboard control node shutting down..." << std::endl;
    return 0;
}