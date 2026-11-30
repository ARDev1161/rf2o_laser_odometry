// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <optional>
#include <string>
namespace rf2o {
// Explicit calibrated final additive [x,y,yaw], in start sensor coordinates.
struct PairCalibration {
  std::string id;
  Eigen::Matrix3d covariance=Eigen::Matrix3d::Zero();
  double min_dt{},max_dt{},max_translation{},max_yaw{};
  bool valid()const{
    if(id.empty()||id.size()>128||!covariance.allFinite()||
       !covariance.isApprox(covariance.transpose(),1e-10)||
       !std::isfinite(min_dt)||!std::isfinite(max_dt)||!std::isfinite(max_translation)||
       !std::isfinite(max_yaw)||min_dt<=0||max_dt<min_dt||max_translation<=0||
       max_yaw<=0||max_yaw>3.141592653589793)return false;
    Eigen::LLT<Eigen::Matrix3d> llt(covariance);
    return llt.info()==Eigen::Success;
  }
  std::optional<Eigen::Matrix3d> for_delta(double dt,const Eigen::Vector3d& delta)const{
    if(!valid()||!std::isfinite(dt)||!delta.allFinite()||dt<min_dt||dt>max_dt||
       delta.head<2>().norm()>max_translation||std::abs(delta.z())>max_yaw)return {};
    return covariance;
  }
};
}
