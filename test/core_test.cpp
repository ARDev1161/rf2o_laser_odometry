#include <gtest/gtest.h>
#include "rf2o_laser_odometry/CLaserOdometry2D.hpp"
namespace {
sensor_msgs::msg::LaserScan scan(int sec){
  sensor_msgs::msg::LaserScan s;s.header.stamp.sec=sec;s.header.frame_id="laser";
  s.angle_min=-1.8f;s.angle_increment=.01f;s.angle_max=1.8f;s.range_min=.1f;s.range_max=20.f;
  s.ranges.resize(361);
  for(size_t i=0;i<s.ranges.size();++i){const float a=s.angle_min+i*s.angle_increment;s.ranges[i]=3.f+.4f*std::sin(3*a)+.2f*std::cos(7*a);}
  return s;
}
struct Core:testing::Test{
  void SetUp()override{if(!rclcpp::ok())rclcpp::init(0,nullptr);}
  void TearDown()override{rclcpp::shutdown();}
};
TEST_F(Core,RealBaselineAndTime){
  rf2o::CLaserOdometry2D core;geometry_msgs::msg::Pose pose;pose.orientation.w=1.;
  auto s=scan(1);core.init(s,pose);ASSERT_TRUE(core.is_initialized());
  EXPECT_GT(core.range[0].sum(),100.f);EXPECT_EQ(core.last_odom_time.nanoseconds(),1000000000);
  EXPECT_FALSE(core.odometryCalculation(s));
  s.header.stamp.nanosec=100000000;
  ASSERT_TRUE(core.odometryCalculation(s));
  EXPECT_LT(core.getIncrement().translation().norm(),.02);
  EXPECT_NEAR(rf2o::getYaw(core.getIncrement().rotation()),0.,.02);
  EXPECT_EQ(core.last_odom_time.nanoseconds(),1100000000);
}
TEST_F(Core,NoReturnsAndShapeMismatch){
  rf2o::CLaserOdometry2D core;geometry_msgs::msg::Pose pose;pose.orientation.w=1.;
  auto s=scan(1);core.init(s,pose);
  auto bad=s;bad.ranges.resize(100);bad.header.stamp.sec=2;
  EXPECT_FALSE(core.odometryCalculation(bad));
  std::fill(s.ranges.begin(),s.ranges.end(),0.f);s.header.stamp.sec=2;
  EXPECT_FALSE(core.odometryCalculation(s));EXPECT_FALSE(core.is_initialized());
  EXPECT_EQ(core.last_odom_time.nanoseconds(),1000000000);
}
}
