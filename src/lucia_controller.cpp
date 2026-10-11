#include "lucia_controller/lucia_controller.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <functional>

LuciaController::LuciaController()
    : Node("lucia_controller"),
      publish_tf_(true),
      x_(0.0),
      y_(0.0),
      yaw_(0.0),
      dt_(VehicleStateConstants::DEFAULT_DT),
      encoder_failure_count_(0),
      encoder_error_count_(0),
      encoder_log_count_(0),
      cmd_timeout_warned_(false)
{
    declare_parameters();
    load_parameters();

    initialize_yarp();
    initialize_ros_interfaces();
    initialize_timers();

    last_callback_time_ = this->get_clock()->now();
    last_cmd_time_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(this->get_logger(), "LuciaController initialized");
    RCLCPP_INFO(this->get_logger(), "odom_frame_id: %s", odom_frame_id_.c_str());
    RCLCPP_INFO(this->get_logger(), "child_frame_id: %s", child_frame_id_.c_str());
    RCLCPP_INFO(this->get_logger(), "publish_tf: %s", publish_tf_ ? "true" : "false");
}

LuciaController::~LuciaController()
{
    std::lock_guard<std::mutex> lock(yarp_mutex_);

    command_port_.close();
    encoder_port_.close();

    yarp::os::Network::fini();

    RCLCPP_INFO(this->get_logger(), "Lucia Controller shutdown");
}

void LuciaController::declare_parameters()
{
    this->declare_parameter<std::string>("odom_frame_id", "odom");
    this->declare_parameter<std::string>("child_frame_id", "base_link");
    this->declare_parameter<bool>("publish_tf", true);
}

void LuciaController::load_parameters()
{
    odom_frame_id_ = this->get_parameter("odom_frame_id").as_string();
    child_frame_id_ = this->get_parameter("child_frame_id").as_string();
    publish_tf_ = this->get_parameter("publish_tf").as_bool();

    if (odom_frame_id_.empty()) {
        RCLCPP_WARN(
            this->get_logger(),
            "odom_frame_id is empty. Using 'odom'.");

        odom_frame_id_ = "odom";
    }

    if (child_frame_id_.empty()) {
        RCLCPP_WARN(
            this->get_logger(),
            "child_frame_id is empty. Using 'base_link'.");

        child_frame_id_ = "base_link";
    }
}

void LuciaController::initialize_yarp()
{
    RCLCPP_INFO(this->get_logger(), "Initializing YARP network");

    yarp::os::Network::init();

    const bool command_opened = command_port_.open("/ros2/command:o");
    const bool encoder_opened = encoder_port_.open("/ros2/encoder:i");

    if (!command_opened || !encoder_opened) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open YARP ports");
        yarp::os::Network::fini();
        throw std::runtime_error("Failed to open YARP ports");
    }

    const bool command_connected = yarp::os::Network::connect("/ros2/command:o", "/vehicleDriver/remote:i");
    const bool encoder_connected = yarp::os::Network::connect("/vehicleDriver/encoder:o", "/ros2/encoder:i");

    if (!command_connected || !encoder_connected) {
        RCLCPP_ERROR(this->get_logger(), "Failed to connect YARP ports");
        command_port_.close();
        encoder_port_.close();
        yarp::os::Network::fini();
        throw std::runtime_error("Failed to connect YARP ports");
    }

    RCLCPP_INFO(this->get_logger(), "YARP ports connected successfully");
}

void LuciaController::initialize_ros_interfaces()
{
    odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::QoS(rclcpp::KeepLast(50)).reliable());
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

    velocity_subscriber_ =
        this->create_subscription<geometry_msgs::msg::Twist>(
            "/smoothed_cmd_vel",
            rclcpp::QoS(
                rclcpp::KeepLast(10)).best_effort(),
            std::bind(
                &LuciaController::velocity_callback,
                this,
                std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "ROS interfaces initialized");
}

void LuciaController::initialize_timers()
{
    encoder_timer_ = this->create_wall_timer(std::chrono::milliseconds(50), std::bind(&LuciaController::encoder_timer_callback, this));
    watchdog_timer_ = this->create_wall_timer(std::chrono::milliseconds(1000), std::bind(&LuciaController::watchdog_timer_callback, this));
}

void LuciaController::velocity_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(yarp_mutex_);

    const std::vector<double> command = {
        msg->linear.x,
        msg->linear.y,
        msg->angular.z,
        0.0
    };

    send_velocity_command(command);
    last_cmd_time_ = std::chrono::steady_clock::now();
    cmd_timeout_warned_ = false;
    RCLCPP_DEBUG(
        this->get_logger(),
        "Velocity command received: "
        "vx=%.3f, vy=%.3f, vth=%.3f",
        msg->linear.x,
        msg->linear.y,
        msg->angular.z);
}

void LuciaController::watchdog_timer_callback()
{
    std::lock_guard<std::mutex> lock(yarp_mutex_);

    const auto now = std::chrono::steady_clock::now();
    const auto elapsed = now - last_cmd_time_;

    if (elapsed <= CMD_TIMEOUT) {
        return;
    }

    const std::vector<double> zero_command = {
        0.0,
        0.0,
        0.0,
        0.0
    };

    send_velocity_command(zero_command);

    if (!cmd_timeout_warned_) {
        RCLCPP_WARN(
            this->get_logger(),
            "Command timeout detected. "
            "Sending zero velocity. Elapsed time: %.1f ms",
            std::chrono::duration<double, std::milli>(
                elapsed).count());

        cmd_timeout_warned_ = true;
    }
}

void LuciaController::send_velocity_command(
    const std::vector<double>& command)
{
    if (command.size() !=
        VehicleStateConstants::CMD_DATA_SIZE) {
        RCLCPP_WARN(
            this->get_logger(),
            "Invalid command size: %zu",
            command.size());

        return;
    }

    for (const double value : command) {
        if (!is_finite(value)) {
            RCLCPP_WARN(
                this->get_logger(),
                "Command contains NaN or Inf");

            return;
        }
    }

    yarp::os::Bottle& bottle =
        command_port_.prepare();

    bottle.clear();

    for (const double value : command) {
        bottle.addFloat64(value);
    }

    command_port_.write();
}

yarp::os::Bottle* LuciaController::read_encoder()
{
    yarp::os::Bottle* encoder_data =
        encoder_port_.read(false);

    if (encoder_data == nullptr) {
        ++encoder_failure_count_;

        if (encoder_failure_count_ % 50 == 0) {
            RCLCPP_DEBUG(
                this->get_logger(),
                "Encoder read failed %d times",
                encoder_failure_count_);
        }
    }

    return encoder_data;
}

void LuciaController::encoder_timer_callback()
{
    std::lock_guard<std::mutex> lock(yarp_mutex_);

    const rclcpp::Time current_time = this->get_clock()->now();
    const int64_t delta_time_ns = (current_time - last_callback_time_).nanoseconds();
    const double current_dt = static_cast<double>(delta_time_ns) * 1.0e-9;
    last_callback_time_ = current_time;

    if (!is_valid_dt(current_dt)) {
        RCLCPP_DEBUG(
            this->get_logger(),
            "Invalid time interval: dt=%.9f",
            current_dt);

        return;
    }

    dt_ = current_dt;

    read_encoder_and_update(dt_, current_time);
}

bool LuciaController::validate_encoder_data(
    const yarp::os::Bottle& encoder_data) const
{
    if (encoder_data.size() <
        VehicleStateConstants::ENCODER_DATA_SIZE) {
        return false;
    }

    const double vx = encoder_data.get(0).asFloat64();
    const double vy = encoder_data.get(1).asFloat64();
    const double vth = encoder_data.get(2).asFloat64();

    return is_finite(vx) &&
           is_finite(vy) &&
           is_finite(vth);
}

void LuciaController::extract_encoder_velocity(
    const yarp::os::Bottle& encoder_data,
    double& vx,
    double& vy,
    double& vth,
    double& auxiliary_value) const
{
    vx = encoder_data.get(0).asFloat64();
    vy = encoder_data.get(1).asFloat64();
    vth = encoder_data.get(2).asFloat64();
    auxiliary_value = 0.0;

    if (encoder_data.size() >= 4) {
        auxiliary_value = encoder_data.get(3).asFloat64();
    }
}

void LuciaController::read_encoder_and_update(
    double dt,
    const rclcpp::Time& stamp)
{
    yarp::os::Bottle* encoder_data = read_encoder();

    if (encoder_data == nullptr) {
        publish_odometry(stamp, 0.0, 0.0, 0.0);

        return;
    }

    if (!validate_encoder_data(*encoder_data)) {
        ++encoder_error_count_;

        RCLCPP_WARN(
            this->get_logger(),
            "Invalid encoder data. "
            "Expected at least three finite values.");

        return;
    }

    double vx = 0.0;
    double vy = 0.0;
    double vth = 0.0;
    double auxiliary_value = 0.0;

    extract_encoder_velocity(*encoder_data, vx, vy, vth, auxiliary_value);
    log_encoder_values(vx, vy, vth, auxiliary_value, dt);
    integrate_odometry_exact(vx, vy, vth, dt);
    publish_odometry(stamp, vx, vy, vth);
}

void LuciaController::integrate_odometry_exact(
    double vx,
    double vy,
    double vth,
    double dt)
{
    if (!is_valid_dt(dt)) {
        RCLCPP_DEBUG(
            this->get_logger(),
            "Invalid dt for integration: %.9f",
            dt);

        return;
    }

    if (!is_finite(vx) ||
        !is_finite(vy) ||
        !is_finite(vth)) {
        RCLCPP_WARN(
            this->get_logger(),
            "Invalid velocity: "
            "vx=%.6f, vy=%.6f, vth=%.6f",
            vx,
            vy,
            vth);

        return;
    }

    const double delta_yaw = vth * dt;
    double delta_x_body = 0.0;
    double delta_y_body = 0.0;
    constexpr double ANGULAR_VELOCITY_EPSILON = 1.0e-9;

    if (std::abs(vth) < ANGULAR_VELOCITY_EPSILON) {
        delta_x_body = vx * dt;
        delta_y_body = vy * dt;
    } else {
        const double sin_delta_yaw = std::sin(delta_yaw);
        const double one_minus_cos_delta_yaw = 1.0 - std::cos(delta_yaw);
        delta_x_body = (sin_delta_yaw / vth) * vx - (one_minus_cos_delta_yaw / vth) * vy;
        delta_y_body = (one_minus_cos_delta_yaw / vth) * vx + (sin_delta_yaw / vth) * vy;
    }

    const double cos_yaw = std::cos(yaw_);
    const double sin_yaw = std::sin(yaw_);
    const double delta_x_odom = cos_yaw * delta_x_body - sin_yaw * delta_y_body;
    const double delta_y_odom = sin_yaw * delta_x_body + cos_yaw * delta_y_body;

    x_ += delta_x_odom;
    y_ += delta_y_odom;
    yaw_ = normalize_angle(yaw_ + delta_yaw);

    RCLCPP_DEBUG(
        this->get_logger(),
        "Odometry integration: "
        "dx_body=%.6f, dy_body=%.6f, "
        "dx_odom=%.6f, dy_odom=%.6f, "
        "dtheta=%.6f, x=%.6f, y=%.6f, yaw=%.6f",
        delta_x_body,
        delta_y_body,
        delta_x_odom,
        delta_y_odom,
        delta_yaw,
        x_,
        y_,
        yaw_);
}

double LuciaController::normalize_angle(
    double angle) const
{
    while (angle > VehicleStateConstants::PI) {
        angle -= 2.0 * VehicleStateConstants::PI;
    }

    while (angle < -VehicleStateConstants::PI) {
        angle += 2.0 * VehicleStateConstants::PI;
    }

    return angle;
}

bool LuciaController::is_valid_dt(
    double dt) const
{
    return is_finite(dt) &&
           dt > VehicleStateConstants::MIN_DT &&
           dt <= VehicleStateConstants::MAX_DT;
}

bool LuciaController::is_finite(
    double value) const
{
    return std::isfinite(value);
}

void LuciaController::log_encoder_values(
    double vx,
    double vy,
    double vth,
    double auxiliary_value,
    double dt)
{
    ++encoder_log_count_;

    if (encoder_log_count_ % 10 != 0) {
        return;
    }

    RCLCPP_DEBUG(
        this->get_logger(),
        "Encoder: vx=%.6f, vy=%.6f, "
        "vth=%.6f, auxiliary=%.6f, dt=%.6f",
        vx,
        vy,
        vth,
        auxiliary_value,
        dt);
}

nav_msgs::msg::Odometry
LuciaController::create_odometry_message(
    const rclcpp::Time& stamp,
    double vx,
    double vy,
    double vth) const
{
    nav_msgs::msg::Odometry odom;

    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_id_;
    odom.child_frame_id = child_frame_id_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.position.z = 0.0;

    tf2::Quaternion quaternion;
    quaternion.setRPY(0.0, 0.0, yaw_);

    quaternion.normalize();
    odom.pose.pose.orientation = tf2::toMsg(quaternion);
    odom.twist.twist.linear.x = vx;
    odom.twist.twist.linear.y = vy;
    odom.twist.twist.linear.z = 0.0;
    odom.twist.twist.angular.x = 0.0;
    odom.twist.twist.angular.y = 0.0;
    odom.twist.twist.angular.z = vth;

    // 共分散行列
    odom.pose.covariance[0] = 0.01;
    odom.pose.covariance[7] = 0.01;
    odom.pose.covariance[14] = 0.0;
    odom.pose.covariance[21] = 0.0;
    odom.pose.covariance[28] = 0.0;
    odom.pose.covariance[35] = 0.1;
    odom.twist.covariance[0] = 0.01;
    odom.twist.covariance[35] = 0.1;

    return odom;
}

void LuciaController::publish_odometry(
    const rclcpp::Time& stamp,
    double vx,
    double vy,
    double vth)
{
    const auto odom = create_odometry_message(stamp, vx, vy, vth);
    odom_publisher_->publish(odom);
    if (publish_tf_) {
        publish_transform(stamp);
    }
}

geometry_msgs::msg::TransformStamped
LuciaController::create_transform(const rclcpp::Time& stamp) const
{
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = odom_frame_id_;
    transform.child_frame_id = child_frame_id_;
    transform.transform.translation.x = x_;
    transform.transform.translation.y = y_;
    transform.transform.translation.z = 0.0;

    tf2::Quaternion quaternion;
    quaternion.setRPY(0.0, 0.0, yaw_);
    quaternion.normalize();
    transform.transform.rotation = tf2::toMsg(quaternion);

    return transform;
}

void LuciaController::publish_transform(
    const rclcpp::Time& stamp)
{
    if (!tf_broadcaster_) {
        RCLCPP_WARN(
            this->get_logger(),
            "TF broadcaster is not initialized");

        return;
    }

    const auto transform = create_transform(stamp);

    tf_broadcaster_->sendTransform(
        transform);
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LuciaController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}