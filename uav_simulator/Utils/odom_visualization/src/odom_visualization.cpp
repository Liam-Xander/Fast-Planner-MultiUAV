#include <iostream>
#include <string.h>
#include "ros/ros.h"
#include "tf/transform_broadcaster.h"
#include "nav_msgs/Odometry.h"
#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include "geometry_msgs/PoseStamped.h"
#include "nav_msgs/Path.h"
#include "sensor_msgs/Range.h"
#include "visualization_msgs/Marker.h"
#include "armadillo"
#include "pose_utils.h"
#include "quadrotor_msgs/PositionCommand.h"

using namespace arma;
using namespace std;

// std::string tf_prefix;
double offset_x, offset_y, offset_z;

static  string mesh_resource;
static double color_r, color_g, color_b, color_a, cov_scale, scale;

bool   cross_config = false;
bool   tf45       = false;
bool   cov_pos    = false;
bool   cov_vel    = false;
bool   cov_color  = false;
bool   origin       = false;
bool   isOriginSet  = false;
colvec poseOrigin(6);
ros::Publisher posePub;
ros::Publisher pathPub;
ros::Publisher velPub;
ros::Publisher covPub;
ros::Publisher covVelPub;
ros::Publisher trajPub;
ros::Publisher sensorPub;
ros::Publisher meshPub, meshPub2;
ros::Publisher heightPub;

ros::Publisher posePub1;
ros::Publisher pathPub1;
ros::Publisher velPub1;
ros::Publisher covPub1;
ros::Publisher covVelPub1;
ros::Publisher trajPub1;
ros::Publisher sensorPub1;
ros::Publisher meshPub1;
ros::Publisher heightPub1;
tf::TransformBroadcaster* broadcaster;
geometry_msgs::PoseStamped poseROS;
nav_msgs::Path             pathROS;
visualization_msgs::Marker velROS;
visualization_msgs::Marker covROS;
visualization_msgs::Marker covVelROS;
visualization_msgs::Marker trajROS;
visualization_msgs::Marker sensorROS;
visualization_msgs::Marker meshROS;
sensor_msgs::Range         heightROS;

tf::TransformBroadcaster* broadcaster1;
geometry_msgs::PoseStamped poseROS1;
nav_msgs::Path             pathROS1;
visualization_msgs::Marker velROS1;
visualization_msgs::Marker covROS1;
visualization_msgs::Marker covVelROS1;
visualization_msgs::Marker trajROS1;
visualization_msgs::Marker sensorROS1;
visualization_msgs::Marker meshROS1;
sensor_msgs::Range         heightROS1;
string _frame_id;

void odom_callback(const nav_msgs::Odometry::ConstPtr& msg)
{
  if (msg->header.frame_id == string("null"))
    return;
  colvec pose(6);  
  pose(0) = msg->pose.pose.position.x;
  pose(1) = msg->pose.pose.position.y;
  pose(2) = msg->pose.pose.position.z;
  colvec q(4);
  q(0)    = msg->pose.pose.orientation.w;
  q(1)    = msg->pose.pose.orientation.x;
  q(2)    = msg->pose.pose.orientation.y;
  q(3)    = msg->pose.pose.orientation.z;
  pose.rows(3,5) = R_to_ypr(quaternion_to_R(q));
  colvec vel(3);
  vel(0) = msg->twist.twist.linear.x;
  vel(1) = msg->twist.twist.linear.y;
  vel(2) = msg->twist.twist.linear.z;  
  
  if (origin && !isOriginSet)
  {
    isOriginSet = true;
    poseOrigin  = pose;
  }
  if (origin)
  {
    vel  = trans(ypr_to_R(pose.rows(3,5))) * vel;  
    pose = pose_update(pose_inverse(poseOrigin), pose);
    vel  = ypr_to_R(pose.rows(3,5)) * vel;  
  }

  // Pose
  poseROS.header = msg->header;
  poseROS.header.stamp = msg->header.stamp;
  poseROS.header.frame_id = string("/world");
  poseROS.pose.position.x = pose(0);
  poseROS.pose.position.y = pose(1);
  poseROS.pose.position.z = pose(2);
  q = R_to_quaternion(ypr_to_R(pose.rows(3,5)));
  poseROS.pose.orientation.w = q(0);
  poseROS.pose.orientation.x = q(1);
  poseROS.pose.orientation.y = q(2);
  poseROS.pose.orientation.z = q(3);      
  posePub.publish(poseROS);
  
  // Velocity
  colvec yprVel(3);
  yprVel(0) =  atan2(vel(1), vel(0));
  yprVel(1) = -atan2(vel(2), norm(vel.rows(0,1),2));
  yprVel(2) = 0;
  q = R_to_quaternion(ypr_to_R(yprVel));    
  velROS.header.frame_id = string("/world");
  velROS.header.stamp = msg->header.stamp;
  velROS.ns = string("velocity");
  velROS.id = 0;
  velROS.type = visualization_msgs::Marker::ARROW;
  velROS.action = visualization_msgs::Marker::ADD;
  velROS.pose.position.x = pose(0);
  velROS.pose.position.y = pose(1);
  velROS.pose.position.z = pose(2);
  velROS.pose.orientation.w = q(0);
  velROS.pose.orientation.x = q(1);
  velROS.pose.orientation.y = q(2);
  velROS.pose.orientation.z = q(3);      
  velROS.scale.x = norm(vel, 2); 
  velROS.scale.y = 0.05;
  velROS.scale.z = 0.05;
  velROS.color.a = 1.0;
  velROS.color.r = color_r;
  velROS.color.g = color_g;
  velROS.color.b = color_b;
  velPub.publish(velROS);

  // Path
  static ros::Time prevt = msg->header.stamp;
  if ((msg->header.stamp - prevt).toSec() > 0.1)
  {
    prevt = msg->header.stamp;
    pathROS.header = poseROS.header;
    pathROS.poses.push_back(poseROS);
    pathPub.publish(pathROS);
  }

  // Covariance color
  double r = 1;
  double g = 1;
  double b = 1;
  bool G = msg->twist.covariance[33];
  bool V = msg->twist.covariance[34];
  bool L = msg->twist.covariance[35];
  if (cov_color)
  {
    r = G;
    g = V;
    b = L;
  }
  
  // Covariance Position
  if (cov_pos)
  {
    mat P(6,6);
    for (int j = 0; j < 6; j++)
      for (int i = 0; i < 6; i++)
        P(i,j) = msg->pose.covariance[i+j*6];
    colvec eigVal;
    mat    eigVec;
    eig_sym(eigVal, eigVec, P.submat(0,0,2,2));
    if (det(eigVec) < 0)
    {
      for (int k = 0; k < 3; k++)
      {
        mat eigVecRev = eigVec;
        eigVecRev.col(k) *= -1;
        if (det(eigVecRev) > 0)
        {
          eigVec = eigVecRev;
          break;
        }
      }
    }
    covROS.header.frame_id = string("/world");
    covROS.header.stamp = msg->header.stamp;
    covROS.ns = string("covariance");
    covROS.id = 0;
    covROS.type = visualization_msgs::Marker::SPHERE;
    covROS.action = visualization_msgs::Marker::ADD;
    covROS.pose.position.x = pose(0);
    covROS.pose.position.y = pose(1);
    covROS.pose.position.z = pose(2);
    q = R_to_quaternion(eigVec);
    covROS.pose.orientation.w = q(0);
    covROS.pose.orientation.x = q(1);
    covROS.pose.orientation.y = q(2);
    covROS.pose.orientation.z = q(3);      
    covROS.scale.x = sqrt(eigVal(0))*cov_scale;
    covROS.scale.y = sqrt(eigVal(1))*cov_scale;
    covROS.scale.z = sqrt(eigVal(2))*cov_scale;
    covROS.color.a = 0.4;
    covROS.color.r = r * 0.5;
    covROS.color.g = g * 0.5;
    covROS.color.b = b * 0.5;
    covPub.publish(covROS);
  }

  // Covariance Velocity
  if (cov_vel)
  {
    mat P(3,3);
    for (int j = 0; j < 3; j++)
      for (int i = 0; i < 3; i++)
        P(i,j) = msg->twist.covariance[i+j*6];
    mat R = ypr_to_R(pose.rows(3,5));
    P = R * P * trans(R);
    colvec eigVal;
    mat    eigVec;
    eig_sym(eigVal, eigVec, P);
    if (det(eigVec) < 0)
    {
      for (int k = 0; k < 3; k++)
      {
        mat eigVecRev = eigVec;
        eigVecRev.col(k) *= -1;
        if (det(eigVecRev) > 0)
        {
          eigVec = eigVecRev;
          break;
        }
      }
    }
    covVelROS.header.frame_id = string("/world");
    covVelROS.header.stamp = msg->header.stamp;
    covVelROS.ns = string("covariance_velocity");
    covVelROS.id = 0;
    covVelROS.type = visualization_msgs::Marker::SPHERE;
    covVelROS.action = visualization_msgs::Marker::ADD;
    covVelROS.pose.position.x = pose(0);
    covVelROS.pose.position.y = pose(1);
    covVelROS.pose.position.z = pose(2);
    q = R_to_quaternion(eigVec);
    covVelROS.pose.orientation.w = q(0);
    covVelROS.pose.orientation.x = q(1);
    covVelROS.pose.orientation.y = q(2);
    covVelROS.pose.orientation.z = q(3);      
    covVelROS.scale.x = sqrt(eigVal(0))*cov_scale;
    covVelROS.scale.y = sqrt(eigVal(1))*cov_scale;
    covVelROS.scale.z = sqrt(eigVal(2))*cov_scale;
    covVelROS.color.a = 0.4;
    covVelROS.color.r = r;
    covVelROS.color.g = g;
    covVelROS.color.b = b;
    covVelPub.publish(covVelROS);
  }

  // Color Coded Trajectory
  static colvec ppose = pose;
  static ros::Time pt = msg->header.stamp;
  ros::Time t = msg->header.stamp;
  if ((t - pt).toSec() > 0.5)
  {
    trajROS.header.frame_id = string("/world");
    trajROS.header.stamp    = ros::Time::now();
    trajROS.ns              = string("trajectory");
    trajROS.type            = visualization_msgs::Marker::LINE_LIST;
    trajROS.action          = visualization_msgs::Marker::ADD;  
    trajROS.pose.position.x    = 0;
    trajROS.pose.position.y    = 0;
    trajROS.pose.position.z    = 0;  
    trajROS.pose.orientation.w = 1;  
    trajROS.pose.orientation.x = 0;  
    trajROS.pose.orientation.y = 0;  
    trajROS.pose.orientation.z = 0;
    trajROS.scale.x = 0.1;
    trajROS.scale.y = 0;
    trajROS.scale.z = 0;
    trajROS.color.r = 0.0;
    trajROS.color.g = 1.0;
    trajROS.color.b = 0.0;
    trajROS.color.a = 0.8;  
    geometry_msgs::Point p;          
    p.x = ppose(0);
    p.y = ppose(1);
    p.z = ppose(2);
    trajROS.points.push_back(p);   
    p.x = pose(0);
    p.y = pose(1);
    p.z = pose(2);
    trajROS.points.push_back(p);    
    std_msgs::ColorRGBA color;
    color.r = r;
    color.g = g;
    color.b = b;
    color.a = 1;
    trajROS.colors.push_back(color);
    trajROS.colors.push_back(color);
    ppose = pose;
    pt = t;
    trajPub.publish(trajROS);
  }

  // Sensor availability
  sensorROS.header.frame_id = string("/world");
  sensorROS.header.stamp    = msg->header.stamp;
  sensorROS.ns              = string("sensor");
  sensorROS.type            = visualization_msgs::Marker::TEXT_VIEW_FACING;
  sensorROS.action          = visualization_msgs::Marker::ADD;  
  sensorROS.pose.position.x = pose(0);
  sensorROS.pose.position.y = pose(1);
  sensorROS.pose.position.z = pose(2) + 1.0;
  sensorROS.pose.orientation.w = q(0);
  sensorROS.pose.orientation.x = q(1);
  sensorROS.pose.orientation.y = q(2);
  sensorROS.pose.orientation.z = q(3);      
  string strG = G?string(" GPS "):string("");
  string strV = V?string(" Vision "):string("");
  string strL = L?string(" Laser "):string("");
  sensorROS.text = "| " + strG + strV + strL + " |";
  sensorROS.color.a = 1.0;
  sensorROS.color.r = 1.0;
  sensorROS.color.g = 1.0;
  sensorROS.color.b = 1.0;
  sensorROS.scale.z = 0.5;
  sensorPub.publish(sensorROS);

  // Laser height measurement
  double H = msg->twist.covariance[32];
  heightROS.header.frame_id = string("height");
  heightROS.header.stamp = msg->header.stamp;
  heightROS.radiation_type = sensor_msgs::Range::ULTRASOUND;
  heightROS.field_of_view = 5.0 * M_PI / 180.0;
  heightROS.min_range = -100;
  heightROS.max_range =  100;
  heightROS.range     =  H; 
  heightPub.publish(heightROS);

  // Mesh model                                                  
  meshROS.header.frame_id = _frame_id;
  meshROS.header.stamp = msg->header.stamp; 
  meshROS.ns = "mesh";
  meshROS.id = 0;
  meshROS.type = visualization_msgs::Marker::MESH_RESOURCE;
  meshROS.action = visualization_msgs::Marker::ADD;
  meshROS.pose.position.x = msg->pose.pose.position.x;
  meshROS.pose.position.y = msg->pose.pose.position.y;
  meshROS.pose.position.z = msg->pose.pose.position.z;
  q(0) = msg->pose.pose.orientation.w;
  q(1) = msg->pose.pose.orientation.x;
  q(2) = msg->pose.pose.orientation.y;
  q(3) = msg->pose.pose.orientation.z;
  if (cross_config)
  {
    colvec ypr = R_to_ypr(quaternion_to_R(q));
    ypr(0)    += 45.0*PI/180.0;
    q          = R_to_quaternion(ypr_to_R(ypr)); 
  }  
  meshROS.pose.orientation.w = q(0);
  meshROS.pose.orientation.x = q(1);
  meshROS.pose.orientation.y = q(2);
  meshROS.pose.orientation.z = q(3);
  meshROS.scale.x = scale;
  meshROS.scale.y = scale;
  meshROS.scale.z = scale;
  meshROS.color.a = color_a;
  meshROS.color.r = color_r;
  meshROS.color.g = color_g;
  meshROS.color.b = color_b;
  meshROS.mesh_resource = mesh_resource;
  meshPub.publish(meshROS);                                                  

  // // Second Mesh model (meshPub2)                                                  
  visualization_msgs::Marker meshROS2 = meshROS; // Copy data from the first marker
  meshROS2.ns = "mesh2";  // Different namespace for the second robot
  meshROS2.id = 1;        // Different ID to avoid conflicts

  offset_x = 0.0;
  offset_y = 2.0;
  offset_z = 0.0;
  meshROS2.pose.position.x = msg->pose.pose.position.x + offset_x; 
  meshROS2.pose.position.y = msg->pose.pose.position.y + offset_y;
  meshROS2.pose.position.z = msg->pose.pose.position.z + offset_z;

  meshPub2.publish(meshROS2);                                                   

  // TF for raw sensor visualization
  if (tf45)
  {
    tf::Transform transform;
    transform.setOrigin(tf::Vector3(pose(0), pose(1), pose(2)));
    transform.setRotation(tf::Quaternion(q(1), q(2), q(3), q(0)));

    tf::Transform transform45;
    transform45.setOrigin(tf::Vector3(0, 0, 0));
    colvec y45 = zeros<colvec>(3);
    y45(0) = 45.0 * M_PI/180;
    colvec q45 = R_to_quaternion(ypr_to_R(y45));  
    transform45.setRotation(tf::Quaternion(q45(1), q45(2), q45(3), q45(0)));  

    tf::Transform transform90;
    transform90.setOrigin(tf::Vector3(0, 0, 0));
    colvec p90 = zeros<colvec>(3);
    p90(1) = 90.0 * M_PI/180;
    colvec q90 = R_to_quaternion(ypr_to_R(p90));  
    transform90.setRotation(tf::Quaternion(q90(1), q90(2), q90(3), q90(0)));  

    broadcaster->sendTransform(tf::StampedTransform(transform,   msg->header.stamp, string("/world"),  string("/base")));      
    broadcaster->sendTransform(tf::StampedTransform(transform45, msg->header.stamp, string("/base"), string("/laser")));          
    broadcaster->sendTransform(tf::StampedTransform(transform45, msg->header.stamp, string("/base"), string("/vision")));          
    broadcaster->sendTransform(tf::StampedTransform(transform90, msg->header.stamp, string("/base"), string("/height")));   

    // broadcaster->sendTransform(tf::StampedTransform(transform,   
    //                                             msg->header.stamp, 
    //                                             tf_prefix + "world",  
    //                                             tf_prefix + "base"));

    // broadcaster->sendTransform(tf::StampedTransform(transform45, 
    //                                                 msg->header.stamp, 
    //                                                 tf_prefix + "base", 
    //                                                 tf_prefix + "laser"));

    // broadcaster->sendTransform(tf::StampedTransform(transform45, 
    //                                                 msg->header.stamp, 
    //                                                 tf_prefix + "base", 
    //                                                 tf_prefix + "vision"));

    // broadcaster->sendTransform(tf::StampedTransform(transform90, 
    //                                                 msg->header.stamp, 
    //                                                 tf_prefix + "base", 
    //                                                 tf_prefix + "height"));

  } 
}

void odom_callback1(const nav_msgs::Odometry::ConstPtr& msg)
{
  if (msg->header.frame_id == string("null"))
    return;
  colvec pose(6);  
  pose(0) = msg->pose.pose.position.x;
  pose(1) = msg->pose.pose.position.y;
  pose(2) = msg->pose.pose.position.z;
  colvec q(4);
  q(0)    = msg->pose.pose.orientation.w;
  q(1)    = msg->pose.pose.orientation.x;
  q(2)    = msg->pose.pose.orientation.y;
  q(3)    = msg->pose.pose.orientation.z;
  pose.rows(3,5) = R_to_ypr(quaternion_to_R(q));
  colvec vel(3);
  vel(0) = msg->twist.twist.linear.x;
  vel(1) = msg->twist.twist.linear.y;
  vel(2) = msg->twist.twist.linear.z;  
  
  if (origin && !isOriginSet)
  {
    isOriginSet = true;
    poseOrigin  = pose;
  }
  if (origin)
  {
    vel  = trans(ypr_to_R(pose.rows(3,5))) * vel;  
    pose = pose_update(pose_inverse(poseOrigin), pose);
    vel  = ypr_to_R(pose.rows(3,5)) * vel;  
  }

  // Pose
  poseROS1.header = msg->header;
  poseROS1.header.stamp = msg->header.stamp;
  poseROS1.header.frame_id = string("/world1");
  poseROS1.pose.position.x = pose(0);
  poseROS1.pose.position.y = pose(1);
  poseROS1.pose.position.z = pose(2);
  q = R_to_quaternion(ypr_to_R(pose.rows(3,5)));
  poseROS1.pose.orientation.w = q(0);
  poseROS1.pose.orientation.x = q(1);
  poseROS1.pose.orientation.y = q(2);
  poseROS1.pose.orientation.z = q(3);      
  posePub1.publish(poseROS1);
  
  // Velocity
  colvec yprVel(3);
  yprVel(0) =  atan2(vel(1), vel(0));
  yprVel(1) = -atan2(vel(2), norm(vel.rows(0,1),2));
  yprVel(2) = 0;
  q = R_to_quaternion(ypr_to_R(yprVel));    
  velROS1.header.frame_id = string("/world1");
  velROS1.header.stamp = msg->header.stamp;
  velROS1.ns = string("velocity1");
  velROS1.id = 1;
  velROS1.type = visualization_msgs::Marker::ARROW;
  velROS1.action = visualization_msgs::Marker::ADD;
  velROS1.pose.position.x = pose(0);
  velROS1.pose.position.y = pose(1);
  velROS1.pose.position.z = pose(2);
  velROS1.pose.orientation.w = q(0);
  velROS1.pose.orientation.x = q(1);
  velROS1.pose.orientation.y = q(2);
  velROS1.pose.orientation.z = q(3);      
  velROS1.scale.x = norm(vel, 2); 
  velROS1.scale.y = 0.05;
  velROS1.scale.z = 0.05;
  velROS1.color.a = 1.0;
  velROS1.color.r = color_r;
  velROS1.color.g = color_g;
  velROS1.color.b = color_b;
  velPub1.publish(velROS1);

  // Path
  static ros::Time prevt = msg->header.stamp;
  if ((msg->header.stamp - prevt).toSec() > 0.1)
  {
    prevt = msg->header.stamp;
    pathROS1.header = poseROS1.header;
    pathROS1.poses.push_back(poseROS1);
    pathPub1.publish(pathROS1);
  }

  // Covariance color
  double r = 1;
  double g = 1;
  double b = 1;
  bool G = msg->twist.covariance[33];
  bool V = msg->twist.covariance[34];
  bool L = msg->twist.covariance[35];
  if (cov_color)
  {
    r = G;
    g = V;
    b = L;
  }
  
  // Covariance Position
  if (cov_pos)
  {
    mat P(6,6);
    for (int j = 0; j < 6; j++)
      for (int i = 0; i < 6; i++)
        P(i,j) = msg->pose.covariance[i+j*6];
    colvec eigVal;
    mat    eigVec;
    eig_sym(eigVal, eigVec, P.submat(0,0,2,2));
    if (det(eigVec) < 0)
    {
      for (int k = 0; k < 3; k++)
      {
        mat eigVecRev = eigVec;
        eigVecRev.col(k) *= -1;
        if (det(eigVecRev) > 0)
        {
          eigVec = eigVecRev;
          break;
        }
      }
    }
    covROS1.header.frame_id = string("/world1");
    covROS1.header.stamp = msg->header.stamp;
    covROS1.ns = string("covariance1");
    covROS1.id = 1;
    covROS1.type = visualization_msgs::Marker::SPHERE;
    covROS1.action = visualization_msgs::Marker::ADD;
    covROS1.pose.position.x = pose(0);
    covROS1.pose.position.y = pose(1);
    covROS1.pose.position.z = pose(2);
    q = R_to_quaternion(eigVec);
    covROS1.pose.orientation.w = q(0);
    covROS1.pose.orientation.x = q(1);
    covROS1.pose.orientation.y = q(2);
    covROS1.pose.orientation.z = q(3);      
    covROS1.scale.x = sqrt(eigVal(0))*cov_scale;
    covROS1.scale.y = sqrt(eigVal(1))*cov_scale;
    covROS1.scale.z = sqrt(eigVal(2))*cov_scale;
    covROS1.color.a = 0.4;
    covROS1.color.r = r * 0.5;
    covROS1.color.g = g * 0.5;
    covROS1.color.b = b * 0.5;
    covPub1.publish(covROS1);
  }

  // Covariance Velocity
  if (cov_vel)
  {
    mat P(3,3);
    for (int j = 0; j < 3; j++)
      for (int i = 0; i < 3; i++)
        P(i,j) = msg->twist.covariance[i+j*6];
    mat R = ypr_to_R(pose.rows(3,5));
    P = R * P * trans(R);
    colvec eigVal;
    mat    eigVec;
    eig_sym(eigVal, eigVec, P);
    if (det(eigVec) < 0)
    {
      for (int k = 0; k < 3; k++)
      {
        mat eigVecRev = eigVec;
        eigVecRev.col(k) *= -1;
        if (det(eigVecRev) > 0)
        {
          eigVec = eigVecRev;
          break;
        }
      }
    }
    covVelROS1.header.frame_id = string("/world1");
    covVelROS1.header.stamp = msg->header.stamp;
    covVelROS1.ns = string("covariance_velocity1");
    covVelROS1.id = 1;
    covVelROS1.type = visualization_msgs::Marker::SPHERE;
    covVelROS1.action = visualization_msgs::Marker::ADD;
    covVelROS1.pose.position.x = pose(0);
    covVelROS1.pose.position.y = pose(1);
    covVelROS1.pose.position.z = pose(2);
    q = R_to_quaternion(eigVec);
    covVelROS1.pose.orientation.w = q(0);
    covVelROS1.pose.orientation.x = q(1);
    covVelROS1.pose.orientation.y = q(2);
    covVelROS1.pose.orientation.z = q(3);      
    covVelROS1.scale.x = sqrt(eigVal(0))*cov_scale;
    covVelROS1.scale.y = sqrt(eigVal(1))*cov_scale;
    covVelROS1.scale.z = sqrt(eigVal(2))*cov_scale;
    covVelROS1.color.a = 0.4;
    covVelROS1.color.r = r;
    covVelROS1.color.g = g;
    covVelROS1.color.b = b;
    covVelPub1.publish(covVelROS1);
  }

  // Color Coded Trajectory
  static colvec ppose = pose;
  static ros::Time pt = msg->header.stamp;
  ros::Time t = msg->header.stamp;
  if ((t - pt).toSec() > 0.5)
  {
    trajROS1.header.frame_id = string("/world1");
    trajROS1.header.stamp    = ros::Time::now();
    trajROS1.ns              = string("trajectory1");
    trajROS1.type            = visualization_msgs::Marker::LINE_LIST;
    trajROS1.action          = visualization_msgs::Marker::ADD;  
    trajROS1.pose.position.x    = 0;
    trajROS1.pose.position.y    = 0;
    trajROS1.pose.position.z    = 0;  
    trajROS1.pose.orientation.w = 1;  
    trajROS1.pose.orientation.x = 0;  
    trajROS1.pose.orientation.y = 0;  
    trajROS1.pose.orientation.z = 0;
    trajROS1.scale.x = 0.1;
    trajROS1.scale.y = 0;
    trajROS1.scale.z = 0;
    trajROS1.color.r = 0.0;
    trajROS1.color.g = 1.0;
    trajROS1.color.b = 0.0;
    trajROS1.color.a = 0.8;  
    geometry_msgs::Point p;          
    p.x = ppose(0);
    p.y = ppose(1);
    p.z = ppose(2);
    trajROS.points.push_back(p);   
    p.x = pose(0);
    p.y = pose(1);
    p.z = pose(2);
    trajROS1.points.push_back(p);    
    std_msgs::ColorRGBA color;
    color.r = r;
    color.g = g;
    color.b = b;
    color.a = 1;
    trajROS1.colors.push_back(color);
    trajROS1.colors.push_back(color);
    ppose = pose;
    pt = t;
    trajPub1.publish(trajROS1);
  }

  // Sensor availability
  sensorROS1.header.frame_id = string("/world1");
  sensorROS1.header.stamp    = msg->header.stamp;
  sensorROS1.ns              = string("sensor1");
  sensorROS1.type            = visualization_msgs::Marker::TEXT_VIEW_FACING;
  sensorROS1.action          = visualization_msgs::Marker::ADD;  
  sensorROS1.pose.position.x = pose(0);
  sensorROS1.pose.position.y = pose(1);
  sensorROS1.pose.position.z = pose(2) + 1.0;
  sensorROS1.pose.orientation.w = q(0);
  sensorROS1.pose.orientation.x = q(1);
  sensorROS1.pose.orientation.y = q(2);
  sensorROS1.pose.orientation.z = q(3);      
  string strG = G?string(" GPS "):string("");
  string strV = V?string(" Vision "):string("");
  string strL = L?string(" Laser "):string("");
  sensorROS1.text = "| " + strG + strV + strL + " |";
  sensorROS1.color.a = 1.0;
  sensorROS1.color.r = 1.0;
  sensorROS1.color.g = 1.0;
  sensorROS1.color.b = 1.0;
  sensorROS1.scale.z = 0.5;
  sensorPub1.publish(sensorROS1);

  // Laser height measurement
  double H = msg->twist.covariance[32];
  heightROS1.header.frame_id = string("height1");
  heightROS1.header.stamp = msg->header.stamp;
  heightROS1.radiation_type = sensor_msgs::Range::ULTRASOUND;
  heightROS1.field_of_view = 5.0 * M_PI / 180.0;
  heightROS1.min_range = -100;
  heightROS1.max_range =  100;
  heightROS1.range     =  H; 
  heightPub1.publish(heightROS1);

  // Mesh model                                                  
  meshROS1.header.frame_id = _frame_id;
  meshROS1.header.stamp = msg->header.stamp; 
  meshROS1.ns = "mesh1";
  meshROS1.id = 1;
  meshROS1.type = visualization_msgs::Marker::MESH_RESOURCE;
  meshROS1.action = visualization_msgs::Marker::ADD;
  meshROS1.pose.position.x = msg->pose.pose.position.x;
  meshROS1.pose.position.y = msg->pose.pose.position.y+2.0;
  meshROS1.pose.position.z = msg->pose.pose.position.z;
  q(0) = msg->pose.pose.orientation.w;
  q(1) = msg->pose.pose.orientation.x;
  q(2) = msg->pose.pose.orientation.y;
  q(3) = msg->pose.pose.orientation.z;
  if (cross_config)
  {
    colvec ypr = R_to_ypr(quaternion_to_R(q));
    ypr(0)    += 45.0*PI/180.0;
    q          = R_to_quaternion(ypr_to_R(ypr)); 
  }  
  meshROS1.pose.orientation.w = q(0);
  meshROS1.pose.orientation.x = q(1);
  meshROS1.pose.orientation.y = q(2);
  meshROS1.pose.orientation.z = q(3);
  meshROS1.scale.x = scale;
  meshROS1.scale.y = scale;
  meshROS1.scale.z = scale;
  meshROS1.color.a = color_a;
  meshROS1.color.r = color_r;
  meshROS1.color.g = color_g;
  meshROS1.color.b = color_b;
  meshROS1.mesh_resource = mesh_resource;
  meshPub1.publish(meshROS1);                                                                                                 

  // TF for raw sensor visualization
  if (tf45)
  {
    tf::Transform transform;
    transform.setOrigin(tf::Vector3(pose(0), pose(1), pose(2)));
    transform.setRotation(tf::Quaternion(q(1), q(2), q(3), q(0)));

    tf::Transform transform45;
    transform45.setOrigin(tf::Vector3(0, 0, 0));
    colvec y45 = zeros<colvec>(3);
    y45(0) = 45.0 * M_PI/180;
    colvec q45 = R_to_quaternion(ypr_to_R(y45));  
    transform45.setRotation(tf::Quaternion(q45(1), q45(2), q45(3), q45(0)));  

    tf::Transform transform90;
    transform90.setOrigin(tf::Vector3(0, 0, 0));
    colvec p90 = zeros<colvec>(3);
    p90(1) = 90.0 * M_PI/180;
    colvec q90 = R_to_quaternion(ypr_to_R(p90));  
    transform90.setRotation(tf::Quaternion(q90(1), q90(2), q90(3), q90(0)));  

    broadcaster1->sendTransform(tf::StampedTransform(transform,   msg->header.stamp, string("/world"),  string("/base")));      
    broadcaster1->sendTransform(tf::StampedTransform(transform45, msg->header.stamp, string("/base"), string("/laser")));          
    broadcaster1->sendTransform(tf::StampedTransform(transform45, msg->header.stamp, string("/base"), string("/vision")));          
    broadcaster1->sendTransform(tf::StampedTransform(transform90, msg->header.stamp, string("/base"), string("/height")));          
  } 
}

void cmd_callback(const quadrotor_msgs::PositionCommand cmd)
{   
  if (cmd.header.frame_id == string("null"))
    return;
  
  colvec pose(6);  
  pose(0) = cmd.position.x;
  pose(1) = cmd.position.y;
  pose(2) = cmd.position.z;
  colvec q(4);
  q(0)    = 1.0;
  q(1)    = 0.0;
  q(2)    = 0.0;
  q(3)    = 0.0;
  pose.rows(3,5) = R_to_ypr(quaternion_to_R(q));
  
  // Mesh model                                                  
  meshROS.header.frame_id = _frame_id;
  meshROS.header.stamp = cmd.header.stamp; 
  meshROS.ns = "mesh";
  meshROS.id = 0;
  meshROS.type = visualization_msgs::Marker::MESH_RESOURCE;
  meshROS.action = visualization_msgs::Marker::ADD;
  meshROS.pose.position.x = cmd.position.x;
  meshROS.pose.position.y = cmd.position.y;
  meshROS.pose.position.z = cmd.position.z;
 
  if (cross_config)
  {
    colvec ypr = R_to_ypr(quaternion_to_R(q));
    ypr(0)    += 45.0*PI/180.0;
    q          = R_to_quaternion(ypr_to_R(ypr)); 
  }  
  meshROS.pose.orientation.w = q(0);
  meshROS.pose.orientation.x = q(1);
  meshROS.pose.orientation.y = q(2);
  meshROS.pose.orientation.z = q(3);
  meshROS.scale.x = 2.0;
  meshROS.scale.y = 2.0;
  meshROS.scale.z = 2.0;
  meshROS.color.a = color_a;
  meshROS.color.r = color_r;
  meshROS.color.g = color_g;
  meshROS.color.b = color_b;
  meshROS.mesh_resource = mesh_resource;
  meshPub.publish(meshROS);                                                  
}

void cmd_callback1(const quadrotor_msgs::PositionCommand cmd)
{   
  if (cmd.header.frame_id == string("null"))
    return;
  
  colvec pose(6);  
  pose(0) = cmd.position.x;
  pose(1) = cmd.position.y;
  pose(2) = cmd.position.z;
  colvec q(4);
  q(0)    = 1.0;
  q(1)    = 0.0;
  q(2)    = 0.0;
  q(3)    = 0.0;
  pose.rows(3,5) = R_to_ypr(quaternion_to_R(q));
  
  // Mesh model                                                  
  meshROS1.header.frame_id = _frame_id;
  meshROS1.header.stamp = cmd.header.stamp; 
  meshROS1.ns = "mesh1";
  meshROS1.id = 1;
  meshROS1.type = visualization_msgs::Marker::MESH_RESOURCE;
  meshROS1.action = visualization_msgs::Marker::ADD;
  meshROS1.pose.position.x = cmd.position.x;
  meshROS1.pose.position.y = cmd.position.y+2.0;
  meshROS1.pose.position.z = cmd.position.z;
 
  if (cross_config)
  {
    colvec ypr = R_to_ypr(quaternion_to_R(q));
    ypr(0)    += 45.0*PI/180.0;
    q          = R_to_quaternion(ypr_to_R(ypr)); 
  }  
  meshROS1.pose.orientation.w = q(0);
  meshROS1.pose.orientation.x = q(1);
  meshROS1.pose.orientation.y = q(2);
  meshROS1.pose.orientation.z = q(3);
  meshROS1.scale.x = 2.0;
  meshROS1.scale.y = 2.0;
  meshROS1.scale.z = 2.0;
  meshROS1.color.a = color_a;
  meshROS1.color.r = color_r;
  meshROS1.color.g = color_g;
  meshROS1.color.b = color_b;
  meshROS1.mesh_resource = mesh_resource;
  meshPub1.publish(meshROS1);                                                  
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "odom_visualization");
  ros::NodeHandle n("~");

  // n.param<std::string>("tf_prefix", tf_prefix, "");
  // if (!tf_prefix.empty() && tf_prefix.back() != '/')
  //   tf_prefix += '/';

  n.param("mesh_resource", mesh_resource, std::string("package://odom_visualization/meshes/hummingbird.mesh"));
  n.param("color/r", color_r, 1.0);
  n.param("color/g", color_g, 0.0);
  n.param("color/b", color_b, 0.0);
  n.param("color/a", color_a, 1.0);
  n.param("origin", origin, false);  
  n.param("robot_scale", scale, 2.0);    
  n.param("frame_id",   _frame_id, string("/world") );    
 
  n.param("cross_config", cross_config, false);    
  n.param("tf45", tf45, false);    
  n.param("covariance_scale",    cov_scale,  100.0);
  n.param("covariance_position", cov_pos,    false);    
  n.param("covariance_velocity", cov_vel,    false);    
  n.param("covariance_color",    cov_color,  false);    
  
  ros::Subscriber sub_odom = n.subscribe("odom", 100,  odom_callback);
  // ros::Subscriber sub_odom1 = n.subscribe("odom1", 100,  odom_callback1);
  ros::Subscriber sub_cmd  = n.subscribe("cmd",  100,  cmd_callback);
  // ros::Subscriber sub_cmd1  = n.subscribe("cmd1",  100,  cmd_callback1);
  posePub   = n.advertise<geometry_msgs::PoseStamped>("pose",                100, true);
  pathPub   = n.advertise<nav_msgs::Path>(            "path",                100, true);
  velPub    = n.advertise<visualization_msgs::Marker>("velocity",            100, true);
  covPub    = n.advertise<visualization_msgs::Marker>("covariance",          100, true);
  covVelPub = n.advertise<visualization_msgs::Marker>("covariance_velocity", 100, true);
  trajPub   = n.advertise<visualization_msgs::Marker>("trajectory",          100, true);
  sensorPub = n.advertise<visualization_msgs::Marker>("sensor",              100, true);
  meshPub   = n.advertise<visualization_msgs::Marker>("robot",               100, true);  
  meshPub2   = n.advertise<visualization_msgs::Marker>("robot2",               100, true);  
  heightPub = n.advertise<sensor_msgs::Range>(        "height",              100, true);  
  tf::TransformBroadcaster b;
  broadcaster = &b;
  ros::spin();

  return 0;
}
