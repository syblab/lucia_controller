#ifndef LUCIA_CONTROLLER__LUCIA_CONTROLLER_HPP_
#define LUCIA_CONTROLLER__LUCIA_CONTROLLER_HPP_

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include <yarp/os/all.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace VehicleStateConstants
{
constexpr double DEFAULT_DT = 0.05;
constexpr double MIN_DT = 0.001;
constexpr double MAX_DT = 0.2;

constexpr double PI = 3.14159265358979323846;

constexpr size_t CMD_DATA_SIZE = 4;
constexpr size_t ENCODER_DATA_SIZE = 3;
}  // namespace VehicleStateConstants

class LuciaController : public rclcpp::Node
{
public:
    LuciaController();
    ~LuciaController();

private:
    // Initialization
    void declare_parameters();
    void load_parameters();
    void initialize_yarp();
    void initialize_ros_interfaces();
    void initialize_timers();

    // ROS callbacks
    void velocity_callback(
        const geometry_msgs::msg::Twist::SharedPtr msg);

    void encoder_timer_callback();
    void watchdog_timer_callback();

    // YARP communication
    void send_velocity_command(
        const std::vector<double>& command);

    yarp::os::Bottle* read_encoder();

    // Encoder processing
    void read_encoder_and_update(
        double dt,
        const rclcpp::Time& stamp);

    bool validate_encoder_data(
        const yarp::os::Bottle& encoder_data) const;

    void extract_encoder_velocity(
        const yarp::os::Bottle& encoder_data,
        double& vx,
        double& vy,
        double& vth,
        double& auxiliary_value) const;

    // Odometry processing
    void integrate_odometry_exact(
        double vx,
        double vy,
        double vth,
        double dt);

    double normalize_angle(double angle) const;

    bool is_valid_dt(double dt) const;
    bool is_finite(double value) const;

    // Publishing
    void publish_odometry(
        const rclcpp::Time& stamp,
        double vx,
        double vy,
        double vth);

    nav_msgs::msg::Odometry create_odometry_message(
        const rclcpp::Time& stamp,
        double vx,
        double vy,
        double vth) const;

    void publish_transform(
        const rclcpp::Time& stamp);

    geometry_msgs::msg::TransformStamped create_transform(
        const rclcpp::Time& stamp) const;

    // Logging
    void log_encoder_values(
        double vx,
        double vy,
        double vth,
        double auxiliary_value,
        double dt);

private:
    // YARP ports
    yarp::os::BufferedPort<yarp::os::Bottle> command_port_;
    yarp::os::BufferedPort<yarp::os::Bottle> encoder_port_;

    // ROS publishers
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr
        odom_publisher_;

    std::unique_ptr<tf2_ros::TransformBroadcaster>
        tf_broadcaster_;

    // ROS subscribers
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr
        velocity_subscriber_;

    // ROS timers
    rclcpp::TimerBase::SharedPtr encoder_timer_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;

    // Parameters
    std::string odom_frame_id_;
    std::string child_frame_id_;
    bool publish_tf_;

    // Odometry state
    double x_;
    double y_;
    double yaw_;
    double dt_;

    // Time tracking
    rclcpp::Time last_callback_time_;
    std::chrono::steady_clock::time_point last_cmd_time_;

    // Mutex
    std::mutex yarp_mutex_;

    // Command watchdog
    static constexpr std::chrono::milliseconds CMD_TIMEOUT{500};

    // Error counters
    int encoder_failure_count_;
    int encoder_error_count_;
    int encoder_log_count_;

    bool cmd_timeout_warned_;
};

#endif  // LUCIA_CONTROLLER__LUCIA_CONTROLLER_HPP_