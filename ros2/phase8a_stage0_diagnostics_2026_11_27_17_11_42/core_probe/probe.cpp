#include "rf2o_laser_odometry/CLaserOdometry2D.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using Scan = sensor_msgs::msg::LaserScan;
using ScanList = std::vector<Scan>;

std::vector<std::string> splitCsv(const std::string& line)
{
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) {
    fields.push_back(field);
  }
  return fields;
}

ScanList loadScans(const std::string& path)
{
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("Unable to open scan CSV: " + path);
  }

  ScanList scans;
  std::string line;
  while (std::getline(input, line)) {
    const auto fields = splitCsv(line);
    if (fields.size() < 9) {
      throw std::runtime_error("Malformed scan CSV row.");
    }

    Scan scan;
    const std::int64_t timestamp_ns = std::stoll(fields[0]);
    scan.header.stamp.sec = static_cast<std::int32_t>(timestamp_ns / 1000000000LL);
    scan.header.stamp.nanosec = static_cast<std::uint32_t>(timestamp_ns % 1000000000LL);
    scan.header.frame_id = "laser_frame";
    scan.angle_min = std::stof(fields[1]);
    scan.angle_max = std::stof(fields[2]);
    scan.angle_increment = std::stof(fields[3]);
    scan.time_increment = std::stof(fields[4]);
    scan.scan_time = std::stof(fields[5]);
    scan.range_min = std::stof(fields[6]);
    scan.range_max = std::stof(fields[7]);
    const std::size_t count = std::stoul(fields[8]);
    if (fields.size() != count + 9) {
      throw std::runtime_error("LaserScan range count does not match CSV row.");
    }
    scan.ranges.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      scan.ranges.push_back(std::stof(fields[i + 9]));
    }
    scans.push_back(std::move(scan));
  }
  if (scans.empty()) {
    throw std::runtime_error("No LaserScan rows in CSV.");
  }
  return scans;
}

std::int64_t stampNs(const Scan& scan)
{
  return static_cast<std::int64_t>(scan.header.stamp.sec) * 1000000000LL +
    scan.header.stamp.nanosec;
}

void setStamp(Scan& scan, std::int64_t timestamp_ns)
{
  scan.header.stamp.sec = static_cast<std::int32_t>(timestamp_ns / 1000000000LL);
  scan.header.stamp.nanosec = static_cast<std::uint32_t>(timestamp_ns % 1000000000LL);
}

Scan mirrored(const Scan& scan)
{
  Scan result = scan;
  std::reverse(result.ranges.begin(), result.ranges.end());
  std::reverse(result.intensities.begin(), result.intensities.end());
  result.angle_min = -scan.angle_max;
  result.angle_max = -scan.angle_min;
  return result;
}

void initialize(rf2o::CLaserOdometry2D& odometry, const Scan& first)
{
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.0;
  odometry.setLaserPose(rf2o::Pose3d::Identity());
  odometry.init(first, pose);
}

bool matchPair(
  rf2o::CLaserOdometry2D& odometry,
  const Scan& reference,
  Scan current,
  const bool force_positive_dt)
{
  if (!odometry.resetScanReference(reference)) {
    return false;
  }
  odometry.Reset(rf2o::Pose3d::Identity());

  if (force_positive_dt && stampNs(current) <= stampNs(reference)) {
    setStamp(current, stampNs(reference) + 86000000LL);
  }
  return odometry.odometryCalculation(current);
}

void emit(
  const std::string& case_name,
  const std::size_t reference_index,
  const std::size_t current_index,
  const bool accepted,
  const rf2o::CLaserOdometry2D& odometry)
{
  std::cout << case_name << ',' << reference_index << ',' << current_index << ','
            << (accepted ? 1 : 0);
  if (accepted) {
    const auto& increment = odometry.getIncrement();
    const double yaw = std::atan2(increment.rotation()(1, 0), increment.rotation()(0, 0));
    const auto& covariance = odometry.getIncrementCovariance();
    std::cout << ',' << increment.translation()(0) << ',' << increment.translation()(1) << ','
              << yaw << ',' << odometry.last_normal_condition_number << ','
              << odometry.last_residual_rms << ',' << covariance(0, 0) << ','
              << covariance(2, 2);
  } else {
    std::cout << ",nan,nan,nan,nan,nan,nan,nan";
  }
  std::cout << '\n';
}

void runPair(
  rf2o::CLaserOdometry2D& odometry,
  const ScanList& scans,
  const std::size_t reference_index,
  const std::size_t current_index,
  const std::string& case_name,
  const bool reverse_order,
  const bool mirror)
{
  if (reference_index >= scans.size() || current_index >= scans.size()) {
    throw std::out_of_range("Scan index is outside the bag.");
  }

  Scan reference = reverse_order ? scans[current_index] : scans[reference_index];
  Scan current = reverse_order ? scans[reference_index] : scans[current_index];
  if (mirror) {
    reference = mirrored(reference);
    current = mirrored(current);
  }
  const bool accepted = matchPair(odometry, reference, current, reverse_order);
  emit(case_name, reference_index, current_index, accepted, odometry);
}

}  // namespace

int main(int argc, char** argv)
{
  if (argc < 3) {
    std::cerr << "usage: rf2o_core_probe scans.csv mode [indices...]\n";
    return 2;
  }

  rclcpp::init(argc, argv);
  try {
    const auto scans = loadScans(argv[1]);
    const std::string mode(argv[2]);
    rf2o::CLaserOdometry2D odometry;
    std::cout << std::setprecision(10);
    std::cout << "case,reference_index,current_index,accepted,dx,dy,dyaw,scaled_condition,"
                 "residual_rms,cov_x,cov_yaw\n";

    if (mode == "identical") {
      const std::size_t index = argc > 3 ? std::stoul(argv[3]) : 0;
      Scan same = scans.at(index);
      setStamp(same, stampNs(scans.at(index)) + 86000000LL);
      initialize(odometry, scans.at(index));
      const bool accepted = matchPair(odometry, scans.at(index), same, false);
      emit("identical", index, index, accepted, odometry);
    } else if (mode == "pair" || mode == "reverse" || mode == "mirror") {
      if (argc < 5) {
        throw std::runtime_error("pair modes require two scan indices.");
      }
      const std::size_t first = std::stoul(argv[3]);
      const std::size_t second = std::stoul(argv[4]);
      initialize(odometry, scans.at(first));
      runPair(odometry, scans, first, second, mode,
              mode == "reverse", mode == "mirror");
    } else if (mode == "consecutive" || mode == "fixed") {
      initialize(odometry, scans.front());
      if (mode == "consecutive") {
        for (std::size_t i = 1; i < scans.size(); ++i) {
          const bool accepted = odometry.odometryCalculation(scans[i]);
          emit(mode, i - 1, i, accepted, odometry);
          if (!accepted && !odometry.resetScanReference(scans[i])) {
            throw std::runtime_error("Unable to rebase after a rejected consecutive pair.");
          }
        }
      } else {
        for (std::size_t i = 1; i < scans.size(); ++i) {
          runPair(odometry, scans, 0, i, mode, false, false);
        }
      }
    } else {
      throw std::runtime_error("Unknown probe mode: " + mode);
    }
  } catch (const std::exception& error) {
    std::cerr << "probe error: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
