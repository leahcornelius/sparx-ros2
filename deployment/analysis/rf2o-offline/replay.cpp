#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

#include "rf2o_laser_odometry/CLaserOdometry2D.hpp"

int main(int argc, char **argv) {
  if (argc != 3) {
    std::cerr << "Usage: sparx_rf2o_offline scans.txt odometry.csv\n";
    return 1;
  }

  rclcpp::init(0, nullptr);
  try {
    std::ifstream input(argv[1]);
    std::ofstream output(argv[2]);
    double x, y, z, qx, qy, qz, qw;
    if (!(input >> x >> y >> z >> qx >> qy >> qz >> qw) || !output) {
      throw std::runtime_error("Could not open input or output");
    }

    rf2o::CLaserOdometry2D estimator;
    rf2o::Pose3d mount(Eigen::Quaterniond(qw, qx, qy, qz));
    mount.translation() = Eigen::Vector3d(x, y, z);
    estimator.setLaserPose(mount);
    geometry_msgs::msg::Pose initial;
    initial.orientation.w = 1.0;

    output << "stamp_ns,x,y,yaw_rad\n" << std::setprecision(16);
    sensor_msgs::msg::LaserScan scan;
    std::size_t count = 0;
    std::size_t width;
    while (input >> scan.header.stamp.sec >> scan.header.stamp.nanosec >> scan.angle_min
                 >> scan.angle_max >> scan.angle_increment >> scan.range_min >> scan.range_max >> width) {
      if (width == 0 || (count && width != estimator.width)) {
        throw std::runtime_error("Scan width changed during capture");
      }
      scan.ranges.clear();
      scan.ranges.reserve(width);
      for (std::size_t index = 0; index < width; ++index) {
        std::string token;
        if (!(input >> token)) {
          throw std::runtime_error("Truncated scan");
        }
        scan.ranges.push_back(std::stof(token));
      }

      estimator.current_scan_time = rclcpp::Time(scan.header.stamp);
      if (count++ == 0) {
        estimator.init(scan, initial);
        continue;
      }
      estimator.odometryCalculation(scan);
      const auto &pose = estimator.robot_pose_;
      const double yaw = std::atan2(pose.rotation()(1, 0), pose.rotation()(0, 0));
      if (!std::isfinite(yaw) || !pose.translation().allFinite()) {
        throw std::runtime_error("RF2O produced nonfinite odometry");
      }
      output << estimator.last_odom_time.nanoseconds() << ',' << pose.translation().x()
             << ',' << pose.translation().y() << ',' << yaw << '\n';
    }
    if (!input.eof() || count < 2 || !output) {
      throw std::runtime_error("Incomplete RF2O replay");
    }
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
