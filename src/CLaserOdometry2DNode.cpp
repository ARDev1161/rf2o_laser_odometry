/** ****************************************************************************************
*  This node presents a fast and precise method to estimate the planar motion of a lidar
*  from consecutive range scans. It is very useful for the estimation of the robot odometry from
*  2D laser range measurements.
*  This module is developed for mobile robots with innacurate or inexistent built-in odometry.
*  It allows the estimation of a precise odometry with low computational cost.
*  For more information, please refer to:
*
*  Planar Odometry from a Radial Laser Scanner. A Range Flow-based Approach. ICRA'16.
*  Available at: http://mapir.uma.es/papersrepo/2016/2016_Jaimez_ICRA_RF2O.pdf
*
* Maintainer: Javier G. Monroy
* MAPIR group: https://mapir.isa.uma.es
*
* Modifications: Jeremie Deray & (see contributons on github)
******************************************************************************************** */

#include "rf2o_laser_odometry/CLaserOdometry2DNode.hpp"

using namespace rf2o;

CLaserOdometry2DNode::CLaserOdometry2DNode(): Node("CLaserOdometry2DNode")
{
  RCLCPP_INFO(get_logger(), "Initializing RF2O node...");

  // Read Parameters
  //----------------
  this->declare_parameter<std::string>("laser_scan_topic", "/scan");
  this->get_parameter("laser_scan_topic", laser_scan_topic);
  this->declare_parameter<std::string>("odom_topic", "/odom_rf2o");
  this->get_parameter("odom_topic", odom_topic);
  this->declare_parameter<std::string>("base_frame_id", "base_link");
  this->get_parameter("base_frame_id", base_frame_id);
  this->declare_parameter<std::string>("odom_frame_id", "odom");
  this->get_parameter("odom_frame_id", odom_frame_id);
  this->declare_parameter<bool>("publish_tf", false);
  this->get_parameter("publish_tf", publish_tf);
  this->declare_parameter<std::string>("init_pose_from_topic", "");
  this->get_parameter("init_pose_from_topic", init_pose_from_topic);
  this->declare_parameter<double>("freq", 10.0);
  this->get_parameter("freq", freq);
  max_interval_s=declare_parameter<double>("max_interval_s",.5);
  min_interval_s=declare_parameter<double>("min_interval_s",.001);
  if(!std::isfinite(freq)||freq<=0||freq>1000||!std::isfinite(max_interval_s)||!std::isfinite(min_interval_s)||min_interval_s<=0||max_interval_s<=min_interval_s)throw std::invalid_argument("invalid timing configuration");

  // Init Publishers and Subscribers
  //---------------------------------
  buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
  odom_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(this);
  odom_pub  = this->create_publisher<nav_msgs::msg::Odometry>(odom_topic, 5);
  laser_sub = this->create_subscription<sensor_msgs::msg::LaserScan>(laser_scan_topic,rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile(),
      std::bind(&CLaserOdometry2DNode::LaserCallBack, this, std::placeholders::_1));
  
  // Initialize pose
  if (init_pose_from_topic != "")
  {
    initPose_sub = this->create_subscription<nav_msgs::msg::Odometry>(init_pose_from_topic,rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile(),
        std::bind(&CLaserOdometry2DNode::initPoseCallBack, this, std::placeholders::_1));
    GT_pose_initialized  = false;
  }
  else
  {
    // init to 0
    GT_pose_initialized = true;
    initial_robot_pose.pose.pose.position.x = 0;
    initial_robot_pose.pose.pose.position.y = 0;
    initial_robot_pose.pose.pose.position.z = 0;
    initial_robot_pose.pose.pose.orientation.w = 1;
    initial_robot_pose.pose.pose.orientation.x = 0;
    initial_robot_pose.pose.pose.orientation.y = 0;
    initial_robot_pose.pose.pose.orientation.z = 0;
  }

  // Init variables
  rf2o_ref.module_initialized = false;
  rf2o_ref.first_laser_scan   = true;
}


/**
 * Keeps the last scan from the 2D lidar to be latter processed
 * On the first laser scan, the node is initialized.
*/
void CLaserOdometry2DNode::LaserCallBack(const sensor_msgs::msg::LaserScan::SharedPtr scan)
{
  if(!GT_pose_initialized)return;
  const auto& s=*scan;
  // R1 supports symmetric angular lattices; general geometry is R2.
  if(s.header.frame_id.empty()||s.header.stamp.sec<0||s.header.stamp.nanosec>=1000000000u||
     (s.header.stamp.sec==0&&s.header.stamp.nanosec==0)||s.ranges.size()<64||s.ranges.size()>8192||
     !std::isfinite(s.angle_min)||!std::isfinite(s.angle_max)||!std::isfinite(s.angle_increment)||
     s.angle_increment<=0||s.angle_max<=s.angle_min||s.angle_max-s.angle_min>6.28319f||
     std::abs(s.angle_min+s.angle_max)>1e-3||
     std::abs((s.angle_max-s.angle_min)-(s.ranges.size()-1)*s.angle_increment)>1e-3||
     !std::isfinite(s.range_min)||!std::isfinite(s.range_max)||s.range_min<0||s.range_max<=s.range_min)return;
  last_scan=s;
  for(auto& r:last_scan.ranges)if(!std::isfinite(r)||r<=0||r<s.range_min||r>s.range_max)r=0;
  new_scan_available=true;
}

bool CLaserOdometry2DNode::setLaserPoseFromTf()
{  
  if(base_frame_id==last_scan.header.frame_id){rf2o_ref.setLaserPose(Pose3d::Identity());return true;}
  bool retrieved = false;  
  geometry_msgs::msg::TransformStamped tf_laser;

  try
  {
    tf_laser = buffer_->lookupTransform(base_frame_id, last_scan.header.frame_id, rclcpp::Time(last_scan.header.stamp));
    retrieved = true;
  }
  catch (tf2::TransformException &ex)
  {
    RCLCPP_ERROR(get_logger(), "%s",ex.what());
    retrieved = false;
  }

  if(!retrieved)return false;
  const auto& q=tf_laser.transform.rotation;
  const auto& v=tf_laser.transform.translation;
  if(!std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.z)||!std::isfinite(q.w)||
     std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)>1e-6||std::abs(q.x)>1e-6||std::abs(q.y)>1e-6||
     !std::isfinite(v.x)||!std::isfinite(v.y)||!std::isfinite(v.z))return false;
  // Keep this transform as Eigen Matrix3d
  tf2::Transform transform;
  tf2::convert(tf_laser.transform, transform);
  const tf2::Matrix3x3 &basis = transform.getBasis();
  Eigen::Matrix3d R;

  for(int r = 0; r < 3; r++)
    for(int c = 0; c < 3; c++)
      R(r,c) = basis[r][c];

  Pose3d laser_tf(R);

  const tf2::Vector3 &t = transform.getOrigin();
  laser_tf.translation()(0) = t[0];
  laser_tf.translation()(1) = t[1];
  laser_tf.translation()(2) = t[2];

  // Sets this transform in rf2o 
  rf2o_ref.setLaserPose(laser_tf);

  return retrieved;
}


bool CLaserOdometry2DNode::scan_available()
{
  return new_scan_available;
}


/**
 * Process the last scans to estimate the current odometry
*/
void CLaserOdometry2DNode::process()
{
  if(!scan_available())return;
  new_scan_available=false;
  const auto stamp=rclcpp::Time(last_scan.header.stamp);
  if(stamp>get_clock()->now())return;
  const auto same_geometry=[&](){
    return baseline_scan.header.frame_id==last_scan.header.frame_id&&
      baseline_scan.ranges.size()==last_scan.ranges.size()&&
      baseline_scan.angle_min==last_scan.angle_min&&baseline_scan.angle_increment==last_scan.angle_increment&&
      baseline_scan.angle_max==last_scan.angle_max&&baseline_scan.range_min==last_scan.range_min&&baseline_scan.range_max==last_scan.range_max;
  };
  if(!reset_required){
    const double dt=(stamp-rclcpp::Time(baseline_scan.header.stamp)).seconds();
    if(dt==0.)return;
    if(dt<0.||dt>max_interval_s||!same_geometry())reset_required=true;
    else if(dt<min_interval_s)return;
  }
  const auto old_mount=rf2o_ref.laser_pose_on_robot_;
  if(!setLaserPoseFromTf()){reset_required=true;return;}
  if(!reset_required&&!old_mount.matrix().isApprox(rf2o_ref.laser_pose_on_robot_.matrix(),1e-6))reset_required=true;
  if(reset_required||!rf2o_ref.is_initialized()){
    rf2o_ref.init(last_scan,initial_robot_pose.pose.pose);
    baseline_scan=last_scan;reset_required=!rf2o_ref.is_initialized();
    return;
  }
  if(!rf2o_ref.odometryCalculation(last_scan)){reset_required=true;return;}
  baseline_scan=last_scan;
  publish();
}

void CLaserOdometry2DNode::initPoseCallBack(const nav_msgs::msg::Odometry::SharedPtr new_initPose)
{
  // Initialize module on first GT pose. Else do Nothing!
  if (!GT_pose_initialized)
  {
    initial_robot_pose = *new_initPose;
    GT_pose_initialized = true;
  }
}


/**
 * Publish current odocmetry estimation over ROS
 * According to the node parameters it will publish over tf and/or especified topic
*/
void CLaserOdometry2DNode::publish()
{
  // 1. publish odom as a topic (no harm!)
  RCLCPP_DEBUG(get_logger(), "Publishing odom over topic:[%s]", odom_topic.c_str());
  tf2::Quaternion tf_quaternion;
  tf_quaternion.setRPY(0.0, 0.0, rf2o::getYaw(rf2o_ref.robot_pose_.rotation()));
  geometry_msgs::msg::Quaternion quaternion = tf2::toMsg(tf_quaternion);
  
  // compose odom msg
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = rf2o_ref.last_odom_time;    // the time of the last scan used!
  odom.header.frame_id = odom_frame_id;
  //set the position
  odom.pose.pose.position.x = rf2o_ref.robot_pose_.translation()(0);
  odom.pose.pose.position.y = rf2o_ref.robot_pose_.translation()(1);
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation = quaternion;
  //set the velocity
  odom.child_frame_id = base_frame_id;
  odom.twist.twist.linear.x = rf2o_ref.lin_speed;    //linear speed
  odom.twist.twist.linear.y = rf2o_ref.lateral_speed;
  odom.twist.twist.angular.z = rf2o_ref.ang_speed;   //angular speed
  //publish the message
  odom_pub->publish(odom);

  // 2. publish over tf? (one one node should publish this transform!)
  if (publish_tf)
  {
    RCLCPP_DEBUG(get_logger(), "Publishing TF: [base_link] to [odom]");
    geometry_msgs::msg::TransformStamped odom_trans;
    odom_trans.header.stamp = rf2o_ref.last_odom_time;    // the time of the last scan used!
    odom_trans.header.frame_id = odom_frame_id;
    odom_trans.child_frame_id = base_frame_id;
    odom_trans.transform.translation.x = rf2o_ref.robot_pose_.translation()(0);
    odom_trans.transform.translation.y = rf2o_ref.robot_pose_.translation()(1);
    odom_trans.transform.translation.z = 0.0;
    odom_trans.transform.rotation = quaternion;
    //send the transform
    odom_broadcaster->sendTransform(odom_trans);
  }
}

} /* namespace rf2o */


//-----------------------------------------------------------------------------------
//                                   MAIN
//-----------------------------------------------------------------------------------
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto myLaserOdomNode = std::make_shared<rf2o::CLaserOdometry2DNode>();

  // set desired loop rate
  rclcpp::Rate rate(myLaserOdomNode->freq);

  // Loop
  while (rclcpp::ok()){ 
      rclcpp::spin_some(myLaserOdomNode);
      myLaserOdomNode->process();
      rate.sleep();
  }

  return 0;
}