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
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
//#include <sensor_msgs/msg/camera_info.hpp>
//#include "yolo_msgs/msg/detection_info.hpp"  // Legacy YOLO input
#include <visualization_msgs/msg/marker.hpp>


#define PI 3.141592

using namespace std::chrono_literals; // For using milliseconds
using namespace std;

using namespace ur_rtde;

/*
 * Legacy path (YOLO pixel/depth -> camera frame -> world frame).
 * baseline_cv_ros2.py publishes `/estimatedObject` in `base_link`, so this
 * conversion path is intentionally disabled.
 */
// Eigen::Vector3d pixel_to_camera_coordinates(int x_pixel, int y_pixel, double depth, double focal_length, const Eigen::Vector2d& image_center) {
//     double x_camera = (x_pixel - image_center.x()) * depth / focal_length;
//     double y_camera = (y_pixel - image_center.y()) * depth / focal_length;
//     double z_camera = depth;
//     return Eigen::Vector3d(x_camera, y_camera, z_camera);
// }
//
// Eigen::Vector3d quaternion_to_rpy(const Eigen::Quaterniond& quaternion) {
//     Eigen::Vector3d rpy = quaternion.toRotationMatrix().eulerAngles(0, 1, 2);
//     return rpy;
// }
//
// Eigen::Matrix3d quaternion_to_rotation_matrix(const Eigen::Quaterniond& quaternion) {
//     Eigen::Matrix3d rotation_matrix = quaternion.toRotationMatrix();
//     return rotation_matrix;
// }
//
// Eigen::Matrix3d rpy_to_rotation_matrix(const Eigen::Vector3d& rpy) {
//     Eigen::AngleAxisd rollAngle(rpy.x(), Eigen::Vector3d::UnitX());
//     Eigen::AngleAxisd pitchAngle(rpy.y(), Eigen::Vector3d::UnitY());
//     Eigen::AngleAxisd yawAngle(rpy.z(), Eigen::Vector3d::UnitZ());
//     Eigen::Quaternion<double> q = yawAngle * pitchAngle * rollAngle;
//     Eigen::Matrix3d rotation_matrix = q.matrix();
//     return rotation_matrix;
// }
//
// Eigen::Vector3d translate_to_world(const Eigen::Vector3d& camera_position, const Eigen::Quaterniond& camera_orientation_quaternion, const Eigen::Vector3d& object_position_camera_frame) {
//     Eigen::Matrix3d R = quaternion_to_rotation_matrix(camera_orientation_quaternion);
//     Eigen::Vector3d object_position_world_frame = R * object_position_camera_frame + camera_position;
//     return object_position_world_frame;
// }


/*
class CameraInfoListener : public rclcpp::Node
{
public:
    CameraInfoListener() : Node("camera_info_listener")
    {
        subscription_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/camera/depth/camera_info", 10,
            std::bind(&CameraInfoListener::camera_info_callback, this, std::placeholders::_1));
    }
    // pixel 좌표를 camera coordinate로 변환하는 함수
    Eigen::Vector3d pixel_to_camera_coordinates(int x_pixel, int y_pixel, double depth) {
        double x_camera = (x_pixel - image_center_.x()) * depth / focal_length_x_;
        double y_camera = (y_pixel - image_center_.y()) * depth / focal_length_y_;
        double z_camera = depth;
        return Eigen::Vector3d(x_camera, y_camera, z_camera);
    }
private:
    void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
    {
        focal_length_x_ = msg->k[0]; // X 축 초점 거리
        focal_length_y_ = msg->k[4]; // Y 축 초점 거리
        image_center_ = Eigen::Vector2d(msg->k[2], msg->k[5]); // 이미지 중심 (cx, cy)
    }
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr subscription_;
    double focal_length_x_, focal_length_y_;
    Eigen::Vector2d image_center_; // 이미지 중심 (cx, cy)
};
*/

/* ------------------------------------ Main Function -------------------------------------*/

int main(int argc, char * argv[])
{

//   const char* portname = "/dev/ttyUSB0";
//   int serial_port = open(portname, O_RDWR | O_NOCTTY);

//   if (serial_port < 0) {
//       cerr << "Error " << errno << " opening " << portname << ": " << strerror(errno) << endl;
//       return 1;
//   }

//   struct termios tty;
//   memset(&tty, 0, sizeof tty);

//   if (tcgetattr(serial_port, &tty) != 0) {
//       cerr << "Error " << errno << " from tcgetattr: " << strerror(errno) << endl;
//       return 1;
//   }

//   cfsetospeed(&tty, B38400);
//   cfsetispeed(&tty, B38400);

//   tty.c_cflag |= (CLOCAL | CREAD);   // Enable reading and ignore control lines
//   tty.c_cflag &= ~CSIZE;             // Clear bit mask for data bits
//   tty.c_cflag |= CS8;                // 8 data bits
//   tty.c_cflag &= ~PARENB;            // No parity bit
//   tty.c_cflag &= ~CSTOPB;            // 1 stop bit
//   tty.c_cflag &= ~CRTSCTS;           // No hardware flow control

//   tty.c_lflag &= ~ICANON;
//   tty.c_lflag &= ~ECHO;
//   tty.c_lflag &= ~ECHOE;
//   tty.c_lflag &= ~ECHONL;
//   tty.c_lflag &= ~ISIG;

//   tty.c_iflag &= ~(IXON | IXOFF | IXANY);
//   tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
//   tty.c_oflag &= ~OPOST;
//   tty.c_oflag &= ~ONLCR;

//   tty.c_cc[VTIME] = 1;
//   tty.c_cc[VMIN] = 0;

//   if (tcsetattr(serial_port, TCSANOW, &tty) != 0) {
//     cerr << "Error " << errno << " from tcsetattr" << endl;
//     return 1;
//   }

  // Create a ROS logger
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

  // Slow down arm motion (1.0 = 100%). Default to ~50% speed.
  const double max_velocity_scaling =
      move_group_node->declare_parameter<double>("max_velocity_scaling", 0.2);
  const double max_acceleration_scaling =
      move_group_node->declare_parameter<double>("max_acceleration_scaling", 0.2);
  move_group_arm.setMaxVelocityScalingFactor(max_velocity_scaling);
  move_group_arm.setMaxAccelerationScalingFactor(max_acceleration_scaling);

  const moveit::core::JointModelGroup *joint_model_group_arm =
      move_group_arm.getCurrentState()->getJointModelGroup(PLANNING_GROUP_ARM);


  // ---------------------- Make plane to appropriate path planning --------------------------------------

  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
  moveit_msgs::msg::CollisionObject collision_object;
  collision_object.header.frame_id = move_group_arm.getPlanningFrame();
  collision_object.id = "ground";

  shape_msgs::msg::Plane plane_z;
  //shape_msgs::msg::Plane plane_x, plane_y, plane_z;
  //plane_x.coef = {1, 0, 0, -0.2}; // Equation of plane x = -0.1
  //plane_z.coef = {0, 1, 0, -0.2}; // Equation of plane y = -0.1
  plane_z.coef = {0, 0, 1, 0}; // Equation of plane z = 0

  geometry_msgs::msg::Pose ground_pose;
  ground_pose.orientation.w = 1.0;
  ground_pose.position.z = -0.01; // z position

  //collision_object.planes.push_back(plane_x);
  //collision_object.planes.push_back(plane_y);
  collision_object.planes.push_back(plane_z);
  collision_object.plane_poses.push_back(ground_pose);

  collision_object.operation = collision_object.ADD;

  std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
  collision_objects.push_back(collision_object);
  planning_scene_interface.addCollisionObjects(collision_objects);

  // ------------------------------- End of plane making ---------------------------------------------------


  // ------------------------------- Go to initial state ---------------------------------------------------

  // Get Current State
  moveit::core::RobotStatePtr current_state_arm =
      move_group_arm.getCurrentState(10);

  std::vector<double> joint_group_positions_arm;
  current_state_arm->copyJointGroupPositions(joint_model_group_arm,
                                             joint_group_positions_arm);

  move_group_arm.setStartStateToCurrentState();



  moveit::planning_interface::MoveGroupInterface::Plan my_plan_arm1;
  bool success = (move_group_arm.plan(my_plan_arm1) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

  // Pregrasp - Move to Picking Point
  RCLCPP_INFO(LOGGER, "Pregrasp Position");
  current_state_arm = move_group_arm.getCurrentState();
  geometry_msgs::msg::Pose start_pose = move_group_arm.getCurrentPose().pose;

  // Make waypoint vector
  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.push_back(start_pose); // Push start position

  // Set Target Position
  tf2::Quaternion orientation;
  // orientation.setRPY(0, -PI, 0.5*PI); // Set Rotation Roll Pitch Yaw
  orientation.setRPY(-0.5*PI, 0.000, -0.5*PI); // Set Rotation Roll Pitch Yaw
  geometry_msgs::msg::Quaternion ros_orientation;
  ros_orientation = tf2::toMsg(orientation);  // tf2 Quaternion -> ROS msg
  geometry_msgs::msg::Pose target_pose;   // Assign Quaternion
  target_pose.orientation = ros_orientation; 

//  target_pose.position.x = 0.387; // X 좌표
//  target_pose.position.y = -0.111;  // Y 좌표
//  target_pose.position.z = 0.737;  // Z 좌표

  target_pose.position.x = 0.406; // X 좌표
  target_pose.position.y = 0.110;  // Y 좌표
  target_pose.position.z = 0.799;  // Z 좌표
  waypoints.push_back(target_pose); // Push target position

  // Cartesian Path planning
  moveit_msgs::msg::RobotTrajectory trajectory;
  const double eef_step = 0.005;  // 엔드 이펙터가 한 번에 이동할 최대 거리 (미터)
  const double jump_threshold = 0.0;  // 조인트가 허용하는 최대 거리, 0은 비활성화
  double fraction = move_group_arm.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

  if (fraction > 0.0) {
    // 계획된 경로를 실행합니다.
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    my_plan.trajectory_ = trajectory;
    move_group_arm.execute(my_plan);
    
  }
  rclcpp::sleep_for(std::chrono::seconds(5));
  int status = gripper.move(1, 1, 0, RobotiqGripper::WAIT_FINISHED);

  // Legacy camera_link based path is disabled because estimatedObject is already
  // expressed in robot base frame.
  // static const std::string CAMERA_LINK = "camera_link";

  // baseline_cv_ros2.py -> visualization_msgs/Marker "/estimatedObject"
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
  // Get position and quaternion of camera
    while (rclcpp::ok()) {

      if (!non_detected){
        // estimatedObject is already in base_link, so use it directly.
        target_pose.position.x = box_center_x - 0.1;
        target_pose.position.y = box_center_y;
        target_pose.position.z = box_center_z + 0.05;

        // Carry - Move to Placing Point

        RCLCPP_INFO(LOGGER, "Move to Placing Point");

        std::vector<geometry_msgs::msg::Pose> carry_waypoints;

        // Legacy camera compensation block disabled.

        // 실제 coordinate로 이동
        if (true){
          carry_waypoints.push_back(target_pose);

          moveit_msgs::msg::RobotTrajectory trajectory_carry;


          fraction = move_group_arm.computeCartesianPath(
          carry_waypoints, eef_step, jump_threshold, trajectory_carry);

          move_group_arm.execute(trajectory_carry);

          /*
          //rclcpp::spin_some(move_group_node);
          rclcpp::sleep_for(std::chrono::seconds(4));
          target_pose.position.x = -0.230; // X 좌표
          target_pose.position.y = 0.230;  // Y 좌표
          target_pose.position.z = 0.350;  // Z 좌표
          waypoints.push_back(target_pose); // Push target position
          fraction = move_group_arm.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
          move_group_arm.execute(trajectory);
          */
          non_detected = true;
          rclcpp::sleep_for(std::chrono::seconds(4));
          break;
        }
        rclcpp::sleep_for(std::chrono::seconds(1));
        non_detected = true;
      }
    }

    // Approach - Get close to object along the Cartesian Path
    // RCLCPP_INFO(LOGGER, "Approach to object!");

    // std::vector<geometry_msgs::msg::Pose> approach_waypoints1;
    // target_pose.position.z -= 0.09;
    // approach_waypoints1.push_back(target_pose);

    // target_pose.position.z -= 0.09;
    // approach_waypoints1.push_back(target_pose);

    // moveit_msgs::msg::RobotTrajectory trajectory_approach1;

    // fraction = move_group_arm.computeCartesianPath(
    //     approach_waypoints1, eef_step, jump_threshold, trajectory_approach1);

    // move_group_arm.execute(trajectory_approach1);

    // rclcpp::sleep_for(std::chrono::seconds(3));

    // // Grasp - Add Grasping action here


    // int status = gripper.move(1, 1, 0, RobotiqGripper::WAIT_FINISHED);
    // printStatus(status);
    status = gripper.move(0, 1, 0, RobotiqGripper::WAIT_FINISHED);
    // printStatus(status);



    // Retreat - Lift up the object along the Cartesian Path
    // RCLCPP_INFO(LOGGER, "Retreat from object!");

    // std::vector<geometry_msgs::msg::Pose> retreat_waypoints1;
    // target_pose.position.z += 0.09;
    // retreat_waypoints1.push_back(target_pose);

    // target_pose.position.z += 0.09;
    // retreat_waypoints1.push_back(target_pose);

    // moveit_msgs::msg::RobotTrajectory trajectory_retreat1;

    // fraction = move_group_arm.computeCartesianPath(
    //     retreat_waypoints1, eef_step, jump_threshold, trajectory_retreat1);

    // move_group_arm.execute(trajectory_retreat1);
    
    // rclcpp::sleep_for(std::chrono::seconds(3));

    // Carry - Move to Placing Point

    // Make waypoint vector

    // RCLCPP_INFO(LOGGER, "Move to Placing Point");

    // std::vector<geometry_msgs::msg::Pose> end_waypoints;

    // // Set Target Position
    // target_pose.position.x = -0.0; // X 좌표
    // target_pose.position.y = 0.505;  // Y 좌표
    // target_pose.position.z = 0.516;  // Z 좌표
    // end_waypoints.push_back(target_pose); // Push target position

    // // Cartesian Path planning
    // moveit_msgs::msg::RobotTrajectory trajectory_end;
    // fraction = move_group_arm.computeCartesianPath(end_waypoints, eef_step, jump_threshold, trajectory_end);

    // move_group_arm.execute(trajectory_end);

    // rclcpp::sleep_for(std::chrono::seconds(5));


      // Approach - Get close to object along the Cartesian Path
    // RCLCPP_INFO(LOGGER, "Approach to object!");

    // std::vector<geometry_msgs::msg::Pose> approach_waypoints2;
    // target_pose.position.z -= 0.05;
    // approach_waypoints2.push_back(target_pose);

    // target_pose.position.z -= 0.05;
    // approach_waypoints2.push_back(target_pose);

    // moveit_msgs::msg::RobotTrajectory trajectory_approach2;

    // fraction = move_group_arm.computeCartesianPath(
    //     approach_waypoints2, eef_step, jump_threshold, trajectory_approach2);

    // move_group_arm.execute(trajectory_approach2);

    // rclcpp::sleep_for(std::chrono::seconds(3));

    // // Dropping - Add Dropping action here
    // data_hex = "e0fd" + VelToHex(15) + AngToHex(1440);
    // TxSerial(serial_port, data_hex);
    // sleep(2);

    // Retreat - Lift up the object along the Cartesian Path
    // RCLCPP_INFO(LOGGER, "Retreat from object!");

    // std::vector<geometry_msgs::msg::Pose> retreat_waypoints2;
    // target_pose.position.z += 0.05;
    // retreat_waypoints2.push_back(target_pose);

    // target_pose.position.z += 0.05;
    // retreat_waypoints2.push_back(target_pose);

    // moveit_msgs::msg::RobotTrajectory trajectory_retreat2;

    // fraction = move_group_arm.computeCartesianPath(
    //     retreat_waypoints2, eef_step, jump_threshold, trajectory_retreat2);

    // move_group_arm.execute(trajectory_retreat2);
    
    // rclcpp::sleep_for(std::chrono::seconds(3));


    // home 위치로 복귀
    target_pose.position.x = 0.406; // X 좌표
    target_pose.position.y = 0.110;  // Y 좌표
    target_pose.position.z = 0.799;  // Z 좌표
    waypoints.push_back(target_pose); // Push target position

    fraction = move_group_arm.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

    move_group_arm.execute(trajectory);
    rclcpp::sleep_for(std::chrono::seconds(4));
  }

  // Shutdown ROS
  rclcpp::shutdown();
  return 0;
  
}
