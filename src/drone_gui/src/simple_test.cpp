#include <ros/ros.h>
#include <mavros_msgs/State.h>
#include <geometry_msgs/PoseStamped.h>
#include <iostream>

mavros_msgs::State current_state;
geometry_msgs::PoseStamped current_pose;

void state_cb(const mavros_msgs::State::ConstPtr& msg) {
    current_state = *msg;
    std::cout << "State - Connected: " << (current_state.connected ? "Yes" : "No") 
              << ", Armed: " << (current_state.armed ? "Yes" : "No")
              << ", Mode: " << current_state.mode << std::endl;
}

void pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_pose = *msg;
    std::cout << "Position - X: " << current_pose.pose.position.x
              << ", Y: " << current_pose.pose.position.y
              << ", Z: " << current_pose.pose.position.z << std::endl;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "simple_test");
    ros::NodeHandle nh;
    
    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("/mavros/state", 10, state_cb);
    ros::Subscriber pose_sub = nh.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 10, pose_cb);
    
    ros::Rate rate(1.0); // 1 Hz
    
    while(ros::ok()) {
        ros::spinOnce();
        rate.sleep();
    }
    
    return 0;
}
