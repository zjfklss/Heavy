#pragma once
// Read-only adapters from existing hero outputs to the diagnostic dashboard. No algorithm state changes here.
#include <limits>
#include <list>

#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_outpost/shooter.hpp"
#include "tools/jlcv_show/dashboard.hpp"

inline void publish_hero_estimate(
  tools::jlcv_show::Channel * display, const std::list<auto_aim::Target> & targets,
  const auto_outpost::AimPoint & aim, const cv::Mat & image)
{
  if (!display) return;
  std::vector<tools::jlcv_show::ArmorPose> plates;
  std::string name;
  double spin_speed = std::numeric_limits<double>::quiet_NaN();
  double measured_spin_speed = std::numeric_limits<double>::quiet_NaN();
  if (!targets.empty()) {
    const auto & target = targets.front();
    name = auto_aim::ARMOR_NAMES.at(target.name);
    if (target.name == auto_aim::outpost) {
      spin_speed = target.ekf_x()[7];  // 锁定(EKF 设定)角速度 w，rad/s
      if (const auto measured = target.measured_spin_speed()) measured_spin_speed = *measured;
    }
    for (const auto & xyza : target.armor_xyza_list())
      plates.push_back(
        {xyza, target.armor_type == auto_aim::big ? .23 : .135, .125,
         (target.name == auto_aim::outpost ? -15 : 15) * 3.14159265358979323846 / 180});
  }
  std::optional<Eigen::Vector3d> point;
  if (aim.valid) point = aim.xyza.head<3>();
  display->estimate(
    std::move(plates), std::move(point), std::move(name), image, spin_speed, measured_spin_speed);
}
