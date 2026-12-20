#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/wrench.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <cmath>
#include <algorithm>
#include <optional>
#include <stdexcept>


class HydrodynamicsNode : public rclcpp::Node
{
public:

    HydrodynamicsNode()
        : Node("hydrodynamics_node")
    {

        // =====================================================
        // ROV PARAMETERS
        // =====================================================

        this->declare_parameter("volume", 0.0132);
        this->declare_parameter("water_surface_z", 0.0);
        this->declare_parameter("displacement_height", 0.05);

        this->declare_parameter("water_density", 1000.0);

        this->declare_parameter("gravity", 9.81);


        // =====================================================
        // CENTER OF MASS
        // =====================================================

        this->declare_parameter("center_of_mass.x", 0.0);

        this->declare_parameter("center_of_mass.y", 0.0);

        this->declare_parameter("center_of_mass.z", -0.011);


        // =====================================================
        // CENTER OF BUOYANCY
        // =====================================================

        this->declare_parameter("center_of_buoyancy.x", 0.0);

        this->declare_parameter("center_of_buoyancy.y", 0.0);

        this->declare_parameter("center_of_buoyancy.z", 0.020);


        // =====================================================
        // LINEAR DRAG
        // =====================================================

        this->declare_parameter("linear_drag.surge", 5.0);

        this->declare_parameter("linear_drag.sway", 8.0);

        this->declare_parameter("linear_drag.heave", 5.0);


        // =====================================================
        // QUADRATIC DRAG
        // =====================================================

        this->declare_parameter("quadratic_drag.surge", 8.0);

        this->declare_parameter("quadratic_drag.sway", 12.0);

        this->declare_parameter("quadratic_drag.heave", 8.0);


        // =====================================================
        // ROTATIONAL DRAG
        // =====================================================

        this->declare_parameter("rotational_drag.roll", 1.0);

        this->declare_parameter("rotational_drag.pitch", 1.0);

        this->declare_parameter("rotational_drag.yaw", 2.0);


        // =====================================================
        // ADDED MASS
        // =====================================================

        this->declare_parameter("added_mass.surge", 0.0);

        this->declare_parameter("added_mass.sway", 0.0);

        this->declare_parameter("added_mass.heave", 0.0);

        this->declare_parameter("added_mass.roll", 0.0);

        this->declare_parameter("added_mass.pitch", 0.0);

        this->declare_parameter("added_mass.yaw", 0.0);


        // =====================================================
        // READ PARAMETERS
        // =====================================================

        volume_ =
            this->get_parameter("volume").as_double();

        water_surface_z_ = this->get_parameter("water_surface_z").as_double();
        displacement_height_ = this->get_parameter("displacement_height").as_double();
        if (!std::isfinite(displacement_height_) || displacement_height_ <= 0.0) {
            throw std::invalid_argument("displacement_height must be finite and positive");
        }

        rho_ =
            this->get_parameter("water_density").as_double();

        g_ =
            this->get_parameter("gravity").as_double();


        com_x_ =
            this->get_parameter("center_of_mass.x").as_double();

        com_y_ =
            this->get_parameter("center_of_mass.y").as_double();

        com_z_ =
            this->get_parameter("center_of_mass.z").as_double();


        cob_x_ =
            this->get_parameter("center_of_buoyancy.x").as_double();

        cob_y_ =
            this->get_parameter("center_of_buoyancy.y").as_double();

        cob_z_ =
            this->get_parameter("center_of_buoyancy.z").as_double();


        // =====================================================
        // LINEAR DRAG PARAMETERS
        // =====================================================

        linear_drag_x_ =
            this->get_parameter("linear_drag.surge").as_double();

        linear_drag_y_ =
            this->get_parameter("linear_drag.sway").as_double();

        linear_drag_z_ =
            this->get_parameter("linear_drag.heave").as_double();


        // =====================================================
        // QUADRATIC DRAG PARAMETERS
        // =====================================================

        quadratic_drag_x_ =
            this->get_parameter("quadratic_drag.surge").as_double();

        quadratic_drag_y_ =
            this->get_parameter("quadratic_drag.sway").as_double();

        quadratic_drag_z_ =
            this->get_parameter("quadratic_drag.heave").as_double();


        // =====================================================
        // ROTATIONAL DRAG
        // =====================================================

        rotational_drag_roll_ =
            this->get_parameter("rotational_drag.roll").as_double();

        rotational_drag_pitch_ =
            this->get_parameter("rotational_drag.pitch").as_double();

        rotational_drag_yaw_ =
            this->get_parameter("rotational_drag.yaw").as_double();


        // =====================================================
        // ADDED MASS
        // =====================================================

        added_mass_x_ =
            this->get_parameter("added_mass.surge").as_double();

        added_mass_y_ =
            this->get_parameter("added_mass.sway").as_double();

        added_mass_z_ =
            this->get_parameter("added_mass.heave").as_double();

        added_mass_roll_ =
            this->get_parameter("added_mass.roll").as_double();

        added_mass_pitch_ =
            this->get_parameter("added_mass.pitch").as_double();

        added_mass_yaw_ =
            this->get_parameter("added_mass.yaw").as_double();


        // =====================================================
        // SUBSCRIBE ODOM
        // =====================================================

        odom_sub_ =
            this->create_subscription<nav_msgs::msg::Odometry>(
                "/odom",
                10,
                std::bind(
                    &HydrodynamicsNode::odomCallback,
                    this,
                    std::placeholders::_1));


        // =====================================================
        // SUBSCRIBE EXTERNAL COMMAND FORCE
        // =====================================================

        cmd_force_sub_ =
            this->create_subscription<geometry_msgs::msg::Wrench>(
                "/cmd_force",
                10,
                std::bind(
                    &HydrodynamicsNode::cmdForceCallback,
                    this,
                    std::placeholders::_1));


        // =====================================================
        // PUBLISH TOTAL HYDRODYNAMIC WRENCH
        // =====================================================

        wrench_pub_ =
            this->create_publisher<geometry_msgs::msg::Wrench>(
                "/applied_force",
                10);


        // =====================================================
        // INITIAL COMMAND
        // =====================================================

        cmd_wrench_.force.x = 0.0;
        cmd_wrench_.force.y = 0.0;
        cmd_wrench_.force.z = 0.0;

        cmd_wrench_.torque.x = 0.0;
        cmd_wrench_.torque.y = 0.0;
        cmd_wrench_.torque.z = 0.0;


        RCLCPP_INFO(
            this->get_logger(),
            "========================================");

        RCLCPP_INFO(
            this->get_logger(),
            "BlueROV2 Hydrodynamics");

        RCLCPP_INFO(
            this->get_logger(),
            "Water density: %.1f kg/m3",
            rho_);

        RCLCPP_INFO(
            this->get_logger(),
            "Volume: %.5f m3",
            volume_);

        RCLCPP_INFO(
            this->get_logger(),
            "========================================");
    }


private:


    // =========================================================
    // COMMAND FORCE CALLBACK
    // =========================================================

    void cmdForceCallback(
        const geometry_msgs::msg::Wrench::SharedPtr msg)
    {

        cmd_wrench_ = *msg;
    }


    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        const auto & pose = msg->pose.pose;
        const tf2::Quaternion orientation(
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
        const double orientation_length_squared = orientation.length2();
        if (!std::isfinite(orientation_length_squared) || orientation_length_squared <= 0.0) {
            return;
        }

        // P3D publishes world-frame velocities with frame_name=world.
        const tf2::Matrix3x3 body_to_world(orientation);
        const tf2::Matrix3x3 world_to_body = body_to_world.transpose();
        const auto & twist = msg->twist.twist;
        const tf2::Vector3 linear = world_to_body * tf2::Vector3(
            twist.linear.x, twist.linear.y, twist.linear.z);
        const tf2::Vector3 angular = world_to_body * tf2::Vector3(
            twist.angular.x, twist.angular.y, twist.angular.z);

        // Approximate the displaced volume as a slab around the center of
        // buoyancy. This gives full buoyancy when submerged and zero above water.
        // Gazebo already applies the vehicle weight.
        const tf2::Vector3 center_of_buoyancy(cob_x_, cob_y_, cob_z_);
        const double buoyancy_z = pose.position.z + (body_to_world * center_of_buoyancy).z();
        const double submerged_fraction = std::clamp(
            0.5 + (water_surface_z_ - buoyancy_z) / displacement_height_, 0.0, 1.0);
        const double buoyancy_magnitude = submerged_fraction * rho_ * g_ * volume_;
        const tf2::Vector3 buoyancy =
            world_to_body * tf2::Vector3(0.0, 0.0, buoyancy_magnitude);
        const tf2::Vector3 buoyancy_torque =
            (center_of_buoyancy - tf2::Vector3(com_x_, com_y_, com_z_)).cross(buoyancy);

        const rclcpp::Time stamp(msg->header.stamp);
        tf2::Vector3 linear_acceleration(0.0, 0.0, 0.0);
        tf2::Vector3 angular_acceleration(0.0, 0.0, 0.0);
        if (previous_stamp_ && stamp > *previous_stamp_) {
            const double dt = (stamp - *previous_stamp_).seconds();
            linear_acceleration = (linear - previous_linear_) / dt;
            angular_acceleration = (angular - previous_angular_) / dt;
        }
        previous_stamp_ = stamp;
        previous_linear_ = linear;
        previous_angular_ = angular;

        geometry_msgs::msg::Wrench wrench;
        wrench.force.x = buoyancy.x() + cmd_wrench_.force.x - submerged_fraction * (
            (linear_drag_x_ + quadratic_drag_x_ * std::abs(linear.x())) * linear.x()
            + added_mass_x_ * linear_acceleration.x());
        wrench.force.y = buoyancy.y() + cmd_wrench_.force.y - submerged_fraction * (
            (linear_drag_y_ + quadratic_drag_y_ * std::abs(linear.y())) * linear.y()
            + added_mass_y_ * linear_acceleration.y());
        wrench.force.z = buoyancy.z() + cmd_wrench_.force.z - submerged_fraction * (
            (linear_drag_z_ + quadratic_drag_z_ * std::abs(linear.z())) * linear.z()
            + added_mass_z_ * linear_acceleration.z());

        wrench.torque.x = buoyancy_torque.x() + cmd_wrench_.torque.x - submerged_fraction * (
            rotational_drag_roll_ * angular.x() + added_mass_roll_ * angular_acceleration.x());
        wrench.torque.y = buoyancy_torque.y() + cmd_wrench_.torque.y - submerged_fraction * (
            rotational_drag_pitch_ * angular.y() + added_mass_pitch_ * angular_acceleration.y());
        wrench.torque.z = buoyancy_torque.z() + cmd_wrench_.torque.z - submerged_fraction * (
            rotational_drag_yaw_ * angular.z() + added_mass_yaw_ * angular_acceleration.z());

        wrench_pub_->publish(wrench);
    }


    // =========================================================
    // PARAMETERS
    // =========================================================

    double volume_;
    double water_surface_z_;
    double displacement_height_;

    double rho_;

    double g_;


    double com_x_;

    double com_y_;

    double com_z_;


    double cob_x_;

    double cob_y_;

    double cob_z_;


    double linear_drag_x_;

    double linear_drag_y_;

    double linear_drag_z_;


    double quadratic_drag_x_;

    double quadratic_drag_y_;

    double quadratic_drag_z_;


    double rotational_drag_roll_;

    double rotational_drag_pitch_;

    double rotational_drag_yaw_;


    double added_mass_x_;

    double added_mass_y_;

    double added_mass_z_;

    double added_mass_roll_;

    double added_mass_pitch_;

    double added_mass_yaw_;


    // =========================================================
    // PREVIOUS VELOCITY
    // =========================================================

    std::optional<rclcpp::Time> previous_stamp_;
    tf2::Vector3 previous_linear_{0.0, 0.0, 0.0};
    tf2::Vector3 previous_angular_{0.0, 0.0, 0.0};

    // =========================================================
    // ROS
    // =========================================================

    geometry_msgs::msg::Wrench cmd_wrench_;


    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
        odom_sub_;


    rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr
        cmd_force_sub_;


    rclcpp::Publisher<geometry_msgs::msg::Wrench>::SharedPtr
        wrench_pub_;
};


// =============================================================
// MAIN
// =============================================================

int main(
    int argc,
    char ** argv)
{

    rclcpp::init(
        argc,
        argv);


    auto node =
        std::make_shared<HydrodynamicsNode>();


    rclcpp::spin(node);


    rclcpp::shutdown();


    return 0;
}
