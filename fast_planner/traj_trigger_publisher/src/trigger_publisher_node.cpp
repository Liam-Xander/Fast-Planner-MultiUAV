#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>

int main(int argc, char** argv) {
  ros::init(argc, argv, "trigger_publisher_node");
  ros::NodeHandle nh;

  ros::Publisher trigger_pub = nh.advertise<geometry_msgs::PoseStamped>("/traj_start_trigger", 10);

  ros::Duration(1.0).sleep();

  geometry_msgs::PoseStamped trigger_msg;
  trigger_msg.header.stamp = ros::Time::now();
  trigger_msg.header.frame_id = "world"; 

  trigger_pub.publish(trigger_msg);

  ROS_INFO("Trigger signal published.");

  ros::spin();  
}

