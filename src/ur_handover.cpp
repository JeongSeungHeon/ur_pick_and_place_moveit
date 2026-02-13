#include <Eigen/Geometry>
#include <librealsense2/rs.hpp>
#include <iostream>
#include <unistd.h>     // UNIX Standard Definitions
#include <fcntl.h>      // File Control Definitions
#include <termios.h>    // POSIX Terminal Control Definitions
#include <string>
#include <sstream>
#include <iomanip>
#include <cstring>
#include <vector>
#include <cctype>
#include <cstdlib>
#include <ur_rtde/robotiq_gripper.h>
#include <thread>
#include <chrono>

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
//#include <sensor_msgs/msg/camera_info.hpp>
//#include "yolo_msgs/msg/detection_info.hpp"  // Legacy YOLO input
#include <visualization_msgs/msg/marker.hpp>

#define PI 3.141592

using namespace std::chrono_literals;
using namespace std;
using namespace ur_rtde;

int main(int argc, char * argv[])
{
  ur_rtde::RobotiqGripper gripper("192.168.56.101", 63352, true);
  gripper.connect();

  if (!gripper.isActive())
  {
    gripper.emergencyRelease(RobotiqGripper::OPEN);
  }
  gripper.activate();

  auto const LOGGER = rclcpp::get_logger("ur_camera_position");

  double box_center_x = 0.0;
  double box_center_y = 0.0;
  double box_center_z = 0.0;
  double object_width = 0.0;
  bool non_detected = true;

  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto move_group_node =
      rclcpp::Node::make_shared("ur_camera_position", node_options);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(move_group_node);
  std::thread([&executor]() { executor.spin(); }).detach();

  static const std::string PLANNING_GROUP_ARM = "ur_manipulator";

  moveit::planning_interface::MoveGroupInterface move_group_arm(
      move_group_node, PLANNING_GROUP_ARM);

  // Speed/acc scaling parameters
  const double max_velocity_scaling =
      move_group_node->declare_parameter<double>("max_velocity_scaling", 0.1);
  const double max_acceleration_scaling =
      move_group_node->declare_parameter<double>("max_acceleration_scaling", 0.1);
  const double min_cartesian_fraction =
      move_group_node->declare_parameter<double>("min_cartesian_fraction", 0.95);

  move_group_arm.setMaxVelocityScalingFactor(max_velocity_scaling);
  move_group_arm.setMaxAccelerationScalingFactor(max_acceleration_scaling);

  const moveit::core::JointModelGroup *joint_model_group_arm =
      move_group_arm.getCurrentState()->getJointModelGroup(PLANNING_GROUP_ARM);

  const auto robot_model = move_group_arm.getRobotModel();

  // Cartesian trajectory retime helper (applies scaling)
  auto retime_cartesian_trajectory =
      [&](moveit_msgs::msg::RobotTrajectory& traj_msg) -> bool {
        auto current_state = move_group_arm.getCurrentState(1.0);
        if (!current_state) {
          RCLCPP_ERROR(LOGGER, "Failed to get current state for retiming");
          return false;
        }

        robot_trajectory::RobotTrajectory rt(robot_model, PLANNING_GROUP_ARM);
        rt.setRobotTrajectoryMsg(*current_state, traj_msg);

        trajectory_processing::TimeOptimalTrajectoryGeneration totg;
        if (!totg.computeTimeStamps(rt, max_velocity_scaling, max_acceleration_scaling)) {
          trajectory_processing::IterativeParabolicTimeParameterization iptp;
          if (!iptp.computeTimeStamps(rt, max_velocity_scaling, max_acceleration_scaling)) {
            RCLCPP_ERROR(LOGGER, "Failed to retime Cartesian trajectory");
            return false;
          }
        }

        rt.getRobotTrajectoryMsg(traj_msg);
        return true;
      };

  // ---------------------- Add ground plane --------------------------------------
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
  moveit_msgs::msg::CollisionObject collision_object;
  collision_object.header.frame_id = move_group_arm.getPlanningFrame();
  collision_object.id = "ground";

  shape_msgs::msg::Plane plane_z;
  plane_z.coef = {0, 0, 1, 0}; // z = 0

  geometry_msgs::msg::Pose ground_pose;
  ground_pose.orientation.w = 1.0;
  ground_pose.position.z = -0.01;

  collision_object.planes.push_back(plane_z);
  collision_object.plane_poses.push_back(ground_pose);
  collision_object.operation = collision_object.ADD;

  std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
  collision_objects.push_back(collision_object);
  planning_scene_interface.addCollisionObjects(collision_objects);

  // ------------------------------- Initial state ---------------------------------
  moveit::core::RobotStatePtr current_state_arm =
      move_group_arm.getCurrentState(10);

  std::vector<double> joint_group_positions_arm;
  current_state_arm->copyJointGroupPositions(joint_model_group_arm,
                                             joint_group_positions_arm);

  move_group_arm.setStartStateToCurrentState();

  moveit::planning_interface::MoveGroupInterface::Plan my_plan_arm1;
  bool success = (move_group_arm.plan(my_plan_arm1) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
  (void)success;

  // Pregrasp
  RCLCPP_INFO(LOGGER, "Pregrasp Position");
  current_state_arm = move_group_arm.getCurrentState();
  geometry_msgs::msg::Pose start_pose = move_group_arm.getCurrentPose().pose;

  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.push_back(start_pose);

  tf2::Quaternion orientation;
  orientation.setRPY(-0.5 * PI, 0.000, -0.5 * PI);
  geometry_msgs::msg::Quaternion ros_orientation = tf2::toMsg(orientation);

  geometry_msgs::msg::Pose target_pose;
  target_pose.orientation = ros_orientation;
  target_pose.position.x = 0.406;
  target_pose.position.y = 0.110;
  target_pose.position.z = 0.799;
  waypoints.push_back(target_pose);

  moveit_msgs::msg::RobotTrajectory trajectory;
  const double eef_step = 0.005;
  const double jump_threshold = 0.0;
  double fraction = move_group_arm.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

  if (fraction >= min_cartesian_fraction) {
    if (retime_cartesian_trajectory(trajectory)) {
      moveit::planning_interface::MoveGroupInterface::Plan my_plan;
      my_plan.trajectory_ = trajectory;
      move_group_arm.execute(my_plan);
    } else {
      move_group_arm.stop();
    }
  } else {
    RCLCPP_WARN(
        LOGGER,
        "Skip execution: pregrasp cartesian fraction %.3f is below threshold %.3f",
        fraction, min_cartesian_fraction);
    move_group_arm.stop();
  }

  rclcpp::sleep_for(std::chrono::seconds(5));
  int status = gripper.move(1, 1, 0, RobotiqGripper::WAIT_FINISHED);
  (void)status;

  auto estimated_object_subscriber =
      move_group_node->create_subscription<visualization_msgs::msg::Marker>(
          "/estimatedObject", 10,
          [&LOGGER, &box_center_x, &box_center_y, &box_center_z, &object_width, &non_detected](
              const visualization_msgs::msg::Marker::SharedPtr msg) {
            box_center_x = msg->pose.position.x;
            box_center_y = msg->pose.position.y;
            box_center_z = msg->pose.position.z;
            object_width = msg->scale.x;

            non_detected = false;
            RCLCPP_INFO(
                LOGGER,
                "Estimated object received: (%.4f, %.4f, %.4f), width=%.4f",
                box_center_x, box_center_y, box_center_z, object_width);
          });

  while (rclcpp::ok()) {
    while (rclcpp::ok()) {
      if (!non_detected) {
        target_pose.position.x = box_center_x - 0.1;
        target_pose.position.y = box_center_y;
        target_pose.position.z = box_center_z + 0.05;

        RCLCPP_INFO(LOGGER, "Move to Placing Point");

        std::vector<geometry_msgs::msg::Pose> carry_waypoints;
        carry_waypoints.push_back(target_pose);

        moveit_msgs::msg::RobotTrajectory trajectory_carry;
        fraction = move_group_arm.computeCartesianPath(
            carry_waypoints, eef_step, jump_threshold, trajectory_carry);

        if (fraction >= min_cartesian_fraction) {
          if (retime_cartesian_trajectory(trajectory_carry)) {
            moveit::planning_interface::MoveGroupInterface::Plan carry_plan;
            carry_plan.trajectory_ = trajectory_carry;
            move_group_arm.execute(carry_plan);
          } else {
            move_group_arm.stop();
          }
        } else {
          RCLCPP_WARN(
              LOGGER,
              "Skip execution: carry cartesian fraction %.3f is below threshold %.3f",
              fraction, min_cartesian_fraction);
          move_group_arm.stop();
        }

        non_detected = true;
        rclcpp::sleep_for(std::chrono::seconds(4));
        break;
      }
    }

    status = gripper.move(0, 1, 0, RobotiqGripper::WAIT_FINISHED);

    // Return home
    target_pose.position.x = 0.406;
    target_pose.position.y = 0.110;
    target_pose.position.z = 0.799;
    waypoints.push_back(target_pose);

    fraction = move_group_arm.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

    if (fraction >= min_cartesian_fraction) {
      if (retime_cartesian_trajectory(trajectory)) {
        moveit::planning_interface::MoveGroupInterface::Plan home_plan;
        home_plan.trajectory_ = trajectory;
        move_group_arm.execute(home_plan);
      } else {
        move_group_arm.stop();
      }
    } else {
      RCLCPP_WARN(
          LOGGER,
          "Skip execution: home cartesian fraction %.3f is below threshold %.3f",
          fraction, min_cartesian_fraction);
      move_group_arm.stop();
    }

    rclcpp::sleep_for(std::chrono::seconds(4));
  }

  rclcpp::shutdown();
  return 0;
}
