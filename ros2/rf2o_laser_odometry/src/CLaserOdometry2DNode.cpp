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
#include "rf2o_laser_odometry/bounded_scan_queue.hpp"
#include "rf2o_laser_odometry/scan_validation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace rf2o
{
namespace
{
constexpr std::size_t kPendingScanCapacity = 3;

bool stampIsAfter(
  const builtin_interfaces::msg::Time& current,
  const builtin_interfaces::msg::Time& previous)
{
  return current.sec > previous.sec ||
    (current.sec == previous.sec && current.nanosec > previous.nanosec);
}
}

CLaserOdometry2DNode::CLaserOdometry2DNode(): Node("CLaserOdometry2DNode")
{
  RCLCPP_INFO(get_logger(), "Initializing RF2O node...");
  has_received_scan_stamp = false;
  rebase_required = false;
  received_scan_count = 0;
  accepted_scan_count = 0;
  rejected_scan_count = 0;
  dropped_scan_count = 0;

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
  this->declare_parameter<bool>("publish_tf", true);
  this->get_parameter("publish_tf", publish_tf);
  this->declare_parameter<std::string>("init_pose_from_topic", "/base_pose_ground_truth");
  this->get_parameter("init_pose_from_topic", init_pose_from_topic);
  this->declare_parameter<double>("freq", 10.0);
  this->get_parameter("freq", freq);
  if (!std::isfinite(freq) || freq <= 0.0) {
    throw std::invalid_argument("RF2O processing frequency must be finite and positive.");
  }
  this->declare_parameter<double>("motion_confidence_threshold", 2000.0);
  double motion_confidence_threshold = 2000.0;
  this->get_parameter("motion_confidence_threshold", motion_confidence_threshold);
  if (!std::isfinite(motion_confidence_threshold) ||
      motion_confidence_threshold <= 0.0)
  {
    throw std::invalid_argument(
      "RF2O motion confidence threshold must be finite and positive.");
  }
  rf2o_ref.motion_confidence_threshold =
    static_cast<float>(motion_confidence_threshold);

  // Init Publishers and Subscribers
  //---------------------------------
  buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
  odom_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(this);
  odom_pub  = this->create_publisher<nav_msgs::msg::Odometry>(odom_topic, 5);
  laser_sub = this->create_subscription<sensor_msgs::msg::LaserScan>(laser_scan_topic,rclcpp::QoS(rclcpp::KeepLast(4)).best_effort().durability_volatile(),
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
void CLaserOdometry2DNode::LaserCallBack(const sensor_msgs::msg::LaserScan::SharedPtr new_scan)
{
  received_scan_count++;
  if (!GT_pose_initialized)
  {
    return;
  }

  if (new_scan->ranges.empty())
  {
    rejected_scan_count++;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Rejecting LaserScan with empty ranges.");
    return;
  }

  if (!validLaserScanMetadata(
      new_scan->angle_min,
      new_scan->angle_increment,
      new_scan->range_min,
      new_scan->range_max))
  {
    rejected_scan_count++;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejecting LaserScan with invalid angular or range metadata.");
    return;
  }

  if (rf2o_ref.is_initialized() && new_scan->ranges.size() != rf2o_ref.width)
  {
    rejected_scan_count++;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Rejecting LaserScan with %zu ranges; RF2O expects %u.",
                         new_scan->ranges.size(), rf2o_ref.width);
    return;
  }

  if (has_received_scan_stamp &&
      !stampIsAfter(new_scan->header.stamp, last_received_scan_stamp))
  {
    rejected_scan_count++;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Rejecting LaserScan with a duplicate or backward timestamp.");
    return;
  }
  last_received_scan_stamp = new_scan->header.stamp;
  has_received_scan_stamp = true;

  const std::size_t dropped =
    enqueueBoundedScan(scan_queue, *new_scan, kPendingScanCapacity);
  if (dropped > 0) {
    dropped_scan_count += dropped;
    rebase_required = rf2o_ref.is_initialized();
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "RF2O scan queue overflow; discarded pending scans and will rebase before resuming.");
  }

  if (received_scan_count % 100 == 0) {
    RCLCPP_INFO(
      get_logger(),
      "RF2O scan counts: received=%llu accepted=%llu rejected=%llu dropped=%llu pending=%zu",
      static_cast<unsigned long long>(received_scan_count),
      static_cast<unsigned long long>(accepted_scan_count),
      static_cast<unsigned long long>(rejected_scan_count),
      static_cast<unsigned long long>(dropped_scan_count),
      scan_queue.size());
  }
}


/** 
   * Gets the laser pose with respect the base_link (through TF)
   * This allow estimation of the odometry with respect to the robot base reference system.
   */
bool CLaserOdometry2DNode::setLaserPoseFromTf()
{  
  bool retrieved = false;  
  geometry_msgs::msg::TransformStamped tf_laser;

  try
  {
    tf_laser = buffer_->lookupTransform(base_frame_id, last_scan.header.frame_id, tf2::TimePointZero);
    retrieved = true;
  }
  catch (tf2::TransformException &ex)
  {
    RCLCPP_ERROR(get_logger(), "%s",ex.what());
    return false;
  }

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
  return !scan_queue.empty();
}


/**
 * Process the last scans to estimate the current odometry
*/
void CLaserOdometry2DNode::process()
{
  if (!GT_pose_initialized || !scan_available()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Waiting for laser_scans....");
    return;
  }

  last_scan = std::move(scan_queue.front());
  scan_queue.pop_front();
  const int64_t scan_stamp_ns =
      static_cast<int64_t>(last_scan.header.stamp.sec) * 1000000000LL +
      static_cast<int64_t>(last_scan.header.stamp.nanosec);
  const double queue_age =
      static_cast<double>(get_clock()->now().nanoseconds() - scan_stamp_ns) * 1e-9;
  RCLCPP_DEBUG(
    get_logger(), "RF2O processing scan with queue age %.6f seconds and %zu pending scans.",
    queue_age, scan_queue.size());

  if (!rf2o_ref.is_initialized()) {
    rf2o_ref.current_scan_time = last_scan.header.stamp;
    if (!setLaserPoseFromTf()) {
      return;
    }
    rf2o_ref.init(last_scan, initial_robot_pose.pose.pose);
    rf2o_ref.first_laser_scan = false;
    return;
  }

  if (rebase_required) {
    if (!rf2o_ref.resetScanReference(last_scan)) {
      rejected_scan_count++;
      RCLCPP_ERROR(get_logger(), "Unable to reset RF2O scan reference after queue overflow.");
      return;
    }
    rebase_required = false;
    rejected_scan_count++;
    RCLCPP_WARN(
      get_logger(),
      "RF2O scan reference rebased after queue overflow; no odometry was emitted for the gap.");
    return;
  }

  rf2o_ref.current_scan_time = last_scan.header.stamp;
  if (rf2o_ref.odometryCalculation(last_scan)) {
    accepted_scan_count++;
    publish();
    return;
  }

  rejected_scan_count++;
  if (!rf2o_ref.resetScanReference(last_scan)) {
    RCLCPP_ERROR(get_logger(), "Unable to reset RF2O scan reference after rejecting a match.");
    return;
  }
  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), 5000,
    "RF2O rejected a scan match and rebased to the current scan; no odometry was emitted.");
}


/**
 * This function is used to initialize the robot pose before estimating its odometry.
 * By default the odometry will start from pose_0, but when comparing different methods
 * it may be necessary to start from a different pose.
*/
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
  tf_quaternion.setRPY(0.0, 0.0, getYaw(rf2o_ref.robot_pose_.rotation()));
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
  odom.twist.twist.linear.y = 0.0;
  odom.twist.twist.angular.z = rf2o_ref.ang_speed;   //angular speed

  const auto& increment_covariance = rf2o_ref.getIncrementCovariance();
  if (
    !increment_covariance.allFinite() ||
    increment_covariance(0, 0) <= 0.0f ||
    increment_covariance(2, 2) <= 0.0f)
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "RF2O covariance estimate is invalid; skipping odometry publication.");
    return;
  }

  // ROS twist covariance order is (linear x, y, z, angular x, y, z).
  odom.twist.covariance[0] = increment_covariance(0, 0);
  odom.twist.covariance[5] = increment_covariance(0, 2);
  odom.twist.covariance[30] = increment_covariance(2, 0);
  odom.twist.covariance[35] = increment_covariance(2, 2);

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