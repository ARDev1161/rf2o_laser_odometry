// SPDX-License-Identifier: GPL-3.0-or-later
#include "rf2o_laser_odometry/CLaserOdometry2D.hpp"
#include "rf2o_laser_odometry/pair_calibration.hpp"
#include "odom_ros2/msg/relative_observation.hpp"
#include "odom_ros2/msg/estimate_status.hpp"
#include <chrono>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>
using Scan=sensor_msgs::msg::LaserScan;
using State=odom_ros2::msg::EstimateStatus;
using Relative=odom_ros2::msg::RelativeObservation;
using Stamp=int64_t;
using Steady=std::chrono::steady_clock;
class RelativeNode final:public rclcpp::Node {
  rf2o::CLaserOdometry2D core_;
  rf2o::PairCalibration calibration_;
  std::string source_,sensor_,reference_,stream_;
  uint64_t producer_epoch_{},sequence_{};
  int64_t beams_{};
  double angle_min_{},angle_step_{},range_min_{},range_max_{},max_scan_duration_{},status_timeout_{};
  std::optional<std::pair<uint64_t,uint64_t>> identity_,sequence_identity_;
  std::optional<Stamp> floor_,last_seen_,last_clock_,last_status_stamp_,last_acquisition_end_;
  std::optional<Scan> baseline_;
  Steady::time_point status_received_{};
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Subscription<State>::SharedPtr status_sub_;
  rclcpp::Publisher<Relative>::SharedPtr out_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr guard_;
  static std::optional<Stamp> stamp(const builtin_interfaces::msg::Time& t){
    if(t.sec<0||t.nanosec>=1000000000u)return {};
    const Stamp s=Stamp(t.sec)*1000000000LL+t.nanosec;
    if(s<=0)return {};
    return s;
  }
  static bool named(const std::string& s){return !s.empty()&&s.size()<=128;}
  void invalidate(){
    identity_.reset();baseline_.reset();floor_.reset();last_status_stamp_.reset();last_seen_.reset();last_acquisition_end_.reset();
  }
  bool clock_ok(){
    const Stamp now=get_clock()->now().nanoseconds();
    const bool ok=now>0&&(!last_clock_||now>=*last_clock_);
    last_clock_=now;
    if(!ok)invalidate();
    return ok;
  }
  void state(const State& m){
    if(!clock_ok()||m.clock_fault){invalidate();return;}
    const auto t=stamp(m.stamp);
    if(!t||*t>*last_clock_||m.source_ids.size()!=m.source_generations.size())return;
    if(last_status_stamp_&&*t<*last_status_stamp_)return;
    auto i=std::find(m.source_ids.begin(),m.source_ids.end(),source_);
    if(i==m.source_ids.end()){invalidate();return;}
    const auto next=std::make_pair(m.timeline_epoch,m.source_generations[i-m.source_ids.begin()]);
    if(identity_!=next){
      baseline_.reset();last_seen_.reset();last_acquisition_end_.reset();floor_=*t;identity_=next;
      // Authorization loss alone must not reuse sequence numbers in a generation.
      if(sequence_identity_!=next){sequence_identity_=next;sequence_=0;}
    }else if(last_status_stamp_&&*t==*last_status_stamp_){
      return; // repeated status must not keep stale authorization alive
    }
    last_status_stamp_=*t;status_received_=Steady::now();
  }
  std::optional<Stamp> clean(Scan& s)const{
    const auto t=stamp(s.header.stamp);
    if(!t||s.header.frame_id!=sensor_||s.ranges.size()!=static_cast<size_t>(beams_)||
       !std::isfinite(s.angle_min)||!std::isfinite(s.angle_max)||!std::isfinite(s.angle_increment)||
       !std::isfinite(s.range_min)||!std::isfinite(s.range_max)||!std::isfinite(s.time_increment)||!std::isfinite(s.scan_time)||
       std::abs(s.angle_min-angle_min_)>1e-6||std::abs(s.angle_increment-angle_step_)>1e-7||
       std::abs(s.angle_max-(angle_min_+(beams_-1)*angle_step_))>1e-3||
       std::abs(s.range_min-range_min_)>1e-6||std::abs(s.range_max-range_max_)>1e-4||
       s.time_increment<0||s.scan_time<0)return {};
    const double duration=double(s.time_increment)*(beams_-1);
    if(duration>max_scan_duration_)return {};
    const Stamp end=*t+static_cast<Stamp>(std::ceil(duration*1e9));
    if(end>*last_clock_)return {};
    for(auto& x:s.ranges)if(!std::isfinite(x)||x<=0||x<s.range_min||x>s.range_max)x=0;
    return end;
  }
  void scan(const Scan& msg){
    if(!clock_ok()||!identity_||!floor_)return;
    if(std::chrono::duration<double>(Steady::now()-status_received_).count()>status_timeout_){
      invalidate();return;
    }
    Scan s=msg;const auto end=clean(s);const auto t=stamp(s.header.stamp);
    if(!end||!t||*t<=*floor_||(last_seen_&&*t<=*last_seen_)||
       (last_acquisition_end_&&*t<=*last_acquisition_end_))return;
    last_seen_=*t;last_acquisition_end_=*end;
    if(!baseline_){baseline_=std::move(s);return;}
    const auto begin=*stamp(baseline_->header.stamp);
    const double dt=double(*t-begin)*1e-9;
    if(dt<calibration_.min_dt)return;
    if(dt>calibration_.max_dt){baseline_=std::move(s);return;}
    // Consume both endpoints before solving, even on numerical or envelope failure.
    Scan first=std::move(*baseline_);baseline_.reset();
    geometry_msgs::msg::Pose origin;origin.orientation.w=1.;
    core_.init(first,origin);
    if(!core_.odometryCalculation(s))return;
    const auto& z=core_.getIncrement();
    const Eigen::Vector3d delta(z.translation().x(),z.translation().y(),rf2o::getYaw(z.rotation()));
    const auto cov=calibration_.for_delta(dt,delta);
    if(!cov||sequence_==std::numeric_limits<uint64_t>::max())return;
    Relative out;out.start_stamp=first.header.stamp;out.end_stamp=s.header.stamp;
    out.timeline_epoch=identity_->first;out.source_generation=identity_->second;
    out.sensor_frame=sensor_;out.reference_frame=reference_;
    out.evidence_stream=stream_;out.evidence_epoch=producer_epoch_;out.evidence_sequence=++sequence_;
    for(int i=0;i<3;++i){out.delta[i]=delta[i];for(int j=0;j<3;++j)out.covariance[3*i+j]=(*cov)(i,j);}
    out_->publish(out);
  }
public:
  RelativeNode():Node("rf2o_relative"){
    source_=declare_parameter<std::string>("source_id","");
    sensor_=declare_parameter<std::string>("sensor_frame","");
    reference_=declare_parameter<std::string>("reference_frame","");
    stream_=declare_parameter<std::string>("evidence_stream","");
    const auto epoch=declare_parameter<int64_t>("evidence_epoch",0);
    if(!named(source_)||!named(sensor_)||!named(reference_)||sensor_==reference_||!named(stream_)||epoch<=0)
      throw std::invalid_argument("explicit source, frames, evidence stream and producer epoch required");
    producer_epoch_=static_cast<uint64_t>(epoch);
    calibration_.id=declare_parameter<std::string>("calibration.id","");
    auto c=declare_parameter<std::vector<double>>("calibration.covariance",std::vector<double>{});
    if(c.size()!=9)throw std::invalid_argument("explicit calibrated 3x3 covariance required");
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)calibration_.covariance(i,j)=c[3*i+j];
    calibration_.min_dt=declare_parameter<double>("calibration.min_dt",0.);
    calibration_.max_dt=declare_parameter<double>("calibration.max_dt",0.);
    calibration_.max_translation=declare_parameter<double>("calibration.max_translation",0.);
    calibration_.max_yaw=declare_parameter<double>("calibration.max_yaw",0.);
    beams_=declare_parameter<int64_t>("calibration.beams",0);
    angle_min_=declare_parameter<double>("calibration.angle_min",0.);
    angle_step_=declare_parameter<double>("calibration.angle_increment",0.);
    range_min_=declare_parameter<double>("calibration.range_min",0.);
    range_max_=declare_parameter<double>("calibration.range_max",0.);
    max_scan_duration_=declare_parameter<double>("calibration.max_scan_duration_s",-1.);
    status_timeout_=declare_parameter<double>("status_timeout_s",.5);
    if(!calibration_.valid()||beams_<64||beams_>8192||!std::isfinite(angle_min_)||
       !std::isfinite(angle_step_)||angle_step_<=0||(beams_-1)*angle_step_>6.28319||
       !std::isfinite(range_min_)||!std::isfinite(range_max_)||range_min_<0||range_max_<=range_min_||
       !std::isfinite(max_scan_duration_)||max_scan_duration_<0||max_scan_duration_>=calibration_.min_dt||
       !std::isfinite(status_timeout_)||status_timeout_<=0)
      throw std::invalid_argument("invalid calibration geometry, acquisition duration or time envelope");
    core_.pair_local=true;core_.setLaserPose(rf2o::Pose3d::Identity());
    const auto scan_topic=declare_parameter<std::string>("scan_topic","/scan");
    const auto status_topic=declare_parameter<std::string>("status_topic","/odom/estimate_status");
    const auto relative_topic=declare_parameter<std::string>("relative_topic","/rf2o/relative");
    if(scan_topic.empty()||status_topic.empty()||relative_topic.empty())throw std::invalid_argument("empty topic");
    out_=create_publisher<Relative>(relative_topic,rclcpp::QoS(10).reliable());
    scan_sub_=create_subscription<Scan>(scan_topic,rclcpp::SensorDataQoS(),[this](const Scan& m){scan(m);});
    status_sub_=create_subscription<State>(status_topic,rclcpp::QoS(10).reliable(),[this](const State& m){state(m);});
    guard_=add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter>&){
      rcl_interfaces::msg::SetParametersResult result;result.successful=false;result.reason="restart for calibrated configuration changes";return result;});
  }
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<RelativeNode>());}
  catch(const std::exception& e){RCLCPP_ERROR(rclcpp::get_logger("rf2o_relative"),"%s",e.what());rclcpp::shutdown();return 2;}
  rclcpp::shutdown();return 0;
}
