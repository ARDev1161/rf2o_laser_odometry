// SPDX-License-Identifier: GPL-3.0-or-later
#include "rf2o_laser_odometry/CLaserOdometry2D.hpp"
#include "rf2o_laser_odometry/pair_calibration.hpp"
#include <random>
#include <iomanip>
#include <fstream>
#include <stdexcept>
using namespace rf2o;
sensor_msgs::msg::LaserScan scan(double x,double y,double yaw,int sec,std::mt19937& rng){
  sensor_msgs::msg::LaserScan s;s.header.stamp.sec=sec;s.header.frame_id="laser";
  s.angle_min=-.7f;s.angle_increment=.008f;s.ranges.resize(601);
  s.angle_max=s.angle_min+(s.ranges.size()-1)*s.angle_increment;s.range_min=.05f;s.range_max=20.f;
  std::normal_distribution<double> noise(0.,.003);
  for(size_t i=0;i<s.ranges.size();++i){
    const double a=yaw+s.angle_min+i*s.angle_increment,dx=std::cos(a),dy=std::sin(a);
    const double tx=dx>0?(4.-x)/dx:(-3.-x)/dx,ty=dy>0?(3.-y)/dy:(-2.-y)/dy;
    s.ranges[i]=static_cast<float>(std::min(tx,ty)+noise(rng));
  }
  return s;
}
int main(int argc,char** argv){
  if(argc!=2)return 2;
  rclcpp::init(argc,argv);
  CLaserOdometry2D core;core.pair_local=true;
  geometry_msgs::msg::Pose p;p.orientation.w=1.;
  std::ofstream out(argv[1]);if(!out)return 2;
  out<<"split,session,start_ns,end_ns,truth_x,truth_y,truth_yaw,estimate_x,estimate_y,estimate_yaw\n"<<std::setprecision(16);
  const char* sets[]={"fit","scale","validate"};
  for(int split=0;split<3;++split){
    std::mt19937 rng(22733+split*193);
    std::uniform_real_distribution<double> pos(-.5,.5),heading(-.5,.5),delta(-.04,.04),turn(-.025,.025);
    for(int k=0;k<160;++k){
      double x=pos(rng),y=pos(rng),yaw=heading(rng),dx=delta(rng),dy=delta(rng),da=turn(rng);
      int sec=10+3*k;
      auto a=scan(x,y,yaw,sec,rng);
      auto b=scan(x+std::cos(yaw)*dx-std::sin(yaw)*dy,y+std::sin(yaw)*dx+std::cos(yaw)*dy,yaw+da,sec+1,rng);
      core.init(a,p);
      if(!core.odometryCalculation(b))throw std::runtime_error("unexpected synthetic pair failure");
      const auto& z=core.getIncrement();
      out<<sets[split]<<",room_"<<split<<','<<int64_t(sec)*1000000000LL<<','<<int64_t(sec+1)*1000000000LL<<','
         <<dx<<','<<dy<<','<<da<<','<<z.translation().x()<<','<<z.translation().y()<<','<<getYaw(z.rotation())<<'\n';
    }
  }
  PairCalibration invalid;
  if(invalid.valid())return 3;
  PairCalibration fixture;fixture.id="unit_test_only";fixture.covariance=Eigen::Matrix3d::Identity();
  fixture.min_dt=.1;fixture.max_dt=.2;fixture.max_translation=.5;fixture.max_yaw=.3;
  if(!fixture.for_delta(.15,Eigen::Vector3d(.1,.2,.1))||fixture.for_delta(.3,Eigen::Vector3d::Zero())||
     fixture.for_delta(.15,Eigen::Vector3d(0,0,.4)))return 4;
  rclcpp::shutdown();
}
