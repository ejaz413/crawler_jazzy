#include "maxon_hardware/hardware_interface.hpp"

#include <cmath>
#include <cstdint>

namespace mobile_base_hardware
{

static constexpr double PI = 3.14159265358979323846;

// Encoder is on MOTOR shaft in most EPOS setups
static constexpr double CPR        = 2048.0;
static constexpr double QUADRATURE = 4.0;
static constexpr double GEAR_RATIO = 913.0;

static constexpr double COUNTS_PER_MOTOR_REV = CPR * QUADRATURE; // 8192

// motor encoder counts -> wheel radians
static constexpr double COUNTS_TO_WHEEL_RADS = (2.0 * PI) / (COUNTS_PER_MOTOR_REV * GEAR_RATIO);

// wheel rad/s -> motor RPM (then EPOS "VelocityMust" uses that unit in many common configs)
static inline int wheelRadSec_to_motorRpm(double wheel_rad_s)
{
    const double motor_rad_s = wheel_rad_s * GEAR_RATIO;
    const double motor_rpm   = motor_rad_s * (60.0 / (2.0 * PI));
    return static_cast<int>(std::lround(motor_rpm));
}

static inline double motorRpm_to_wheelRadSec(int motor_rpm)
{
    const double motor_rad_s = static_cast<double>(motor_rpm) * (2.0 * PI / 60.0);
    return motor_rad_s / GEAR_RATIO;
}

// Flip sign if a wheel moves backward when commanded forward
static constexpr int LEFT_SIGN  = -1;
static constexpr int RIGHT_SIGN = 1; // change to -1 if needed

static inline bool ok(int ret) { return ret != 0; }

hardware_interface::CallbackReturn MobileBaseHardwareInterface::on_init(
    const hardware_interface::HardwareInfo & info)
{
    if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
        return CallbackReturn::ERROR;

    device_name_    = "EPOS4";
    protocol_name_  = "CANopen";
    interface_name_ = "CAN_kvaser_usb 0";
    port_name_      = "CAN0";
    baudrate_       = 1000000;

    node_1_ = 1;
    node_2_ = 2;

    RCLCPP_INFO(rclcpp::get_logger("MaxonSystem"),
                "EPOS4 hardware interface initialized.");

    return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MobileBaseHardwareInterface::on_configure(
    const rclcpp_lifecycle::State &)
{
    auto logger = rclcpp::get_logger("MaxonSystem");

    keyHandle_ = VCS_OpenDevice(
        (char*)device_name_.c_str(),
        (char*)protocol_name_.c_str(),
        (char*)interface_name_.c_str(),
        (char*)port_name_.c_str(),
        &errorCode_);

    if (!keyHandle_) {
        RCLCPP_ERROR(logger, "Failed to open EPOS4! errorCode=0x%08X",
                     static_cast<unsigned>(errorCode_));
        return CallbackReturn::ERROR;
    }

    const unsigned int timeout_ms = 500;
    if (!ok(VCS_SetProtocolStackSettings(keyHandle_, baudrate_, timeout_ms, &errorCode_))) {
        RCLCPP_ERROR(logger, "Failed to set protocol settings! errorCode=0x%08X",
                     static_cast<unsigned>(errorCode_));
        return CallbackReturn::ERROR;
    }

    ok(VCS_ClearFault(keyHandle_, node_1_, &errorCode_));
    ok(VCS_ClearFault(keyHandle_, node_2_, &errorCode_));

    return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MobileBaseHardwareInterface::on_activate(
    const rclcpp_lifecycle::State &)
{
    auto logger = rclcpp::get_logger("MaxonSystem");

    ok(VCS_SetEnableState(keyHandle_, node_1_, &errorCode_));
    ok(VCS_SetEnableState(keyHandle_, node_2_, &errorCode_));

    ok(VCS_SetOperationMode(keyHandle_, node_1_, OMD_VELOCITY_MODE, &errorCode_));
    ok(VCS_SetOperationMode(keyHandle_, node_2_, OMD_VELOCITY_MODE, &errorCode_));

    ok(VCS_SetVelocityMust(keyHandle_, node_1_, 0, &errorCode_));
    ok(VCS_SetVelocityMust(keyHandle_, node_2_, 0, &errorCode_));

    RCLCPP_INFO(logger, "Motors enabled and set to VELOCITY MODE.");

    set_state("base_left_wheel_joint/velocity", 0.0);
    set_state("base_right_wheel_joint/velocity", 0.0);
    set_state("base_left_wheel_joint/position", 0.0);
    set_state("base_right_wheel_joint/position", 0.0);

    return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MobileBaseHardwareInterface::on_deactivate(
    const rclcpp_lifecycle::State &)
{
    auto logger = rclcpp::get_logger("MaxonSystem");

    ok(VCS_SetVelocityMust(keyHandle_, node_1_, 0, &errorCode_));
    ok(VCS_SetVelocityMust(keyHandle_, node_2_, 0, &errorCode_));

    ok(VCS_SetDisableState(keyHandle_, node_1_, &errorCode_));
    ok(VCS_SetDisableState(keyHandle_, node_2_, &errorCode_));

    ok(VCS_CloseDevice(keyHandle_, &errorCode_));

    RCLCPP_INFO(logger, "EPOS4 device closed.");
    return CallbackReturn::SUCCESS;
}

hardware_interface::return_type MobileBaseHardwareInterface::read(
    const rclcpp::Time &, const rclcpp::Duration &)
{
    auto logger = rclcpp::get_logger("MaxonSystem");

    int vel_1 = 0;
    int vel_2 = 0;
    int pos_1 = 0;
    int pos_2 = 0;

    if (!ok(VCS_GetVelocityIs(keyHandle_, node_1_, &vel_1, &errorCode_))) {
        RCLCPP_ERROR(logger, "VCS_GetVelocityIs(node_1) failed. errorCode=0x%08X",
                     static_cast<unsigned>(errorCode_));
    }
    if (!ok(VCS_GetVelocityIs(keyHandle_, node_2_, &vel_2, &errorCode_))) {
        RCLCPP_ERROR(logger, "VCS_GetVelocityIs(node_2) failed. errorCode=0x%08X",
                     static_cast<unsigned>(errorCode_));
    }

    if (!ok(VCS_GetPositionIs(keyHandle_, node_1_, &pos_1, &errorCode_))) {
        RCLCPP_ERROR(logger, "VCS_GetPositionIs(node_1) failed. errorCode=0x%08X",
                     static_cast<unsigned>(errorCode_));
    }
    if (!ok(VCS_GetPositionIs(keyHandle_, node_2_, &pos_2, &errorCode_))) {
        RCLCPP_ERROR(logger, "VCS_GetPositionIs(node_2) failed. errorCode=0x%08X",
                     static_cast<unsigned>(errorCode_));
    }

    const double left_rad_s  = LEFT_SIGN  * motorRpm_to_wheelRadSec(vel_1);
    const double right_rad_s = RIGHT_SIGN * motorRpm_to_wheelRadSec(vel_2);

    set_state("base_left_wheel_joint/velocity", left_rad_s);
    set_state("base_right_wheel_joint/velocity", right_rad_s);

    const double left_pos_rad  = LEFT_SIGN  * (static_cast<double>(pos_1) * COUNTS_TO_WHEEL_RADS);
    const double right_pos_rad = RIGHT_SIGN * (static_cast<double>(pos_2) * COUNTS_TO_WHEEL_RADS);

    set_state("base_left_wheel_joint/position", left_pos_rad);
    set_state("base_right_wheel_joint/position", right_pos_rad);

    

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type MobileBaseHardwareInterface::write(
    const rclcpp::Time &, const rclcpp::Duration &)
{
    auto logger = rclcpp::get_logger("MaxonSystem");

    const double left_wheel_rad_s  = get_command("base_left_wheel_joint/velocity");
    const double right_wheel_rad_s = get_command("base_right_wheel_joint/velocity");

    if (!std::isfinite(left_wheel_rad_s) || !std::isfinite(right_wheel_rad_s)) {
        ok(VCS_SetVelocityMust(keyHandle_, node_1_, 0, &errorCode_));
        ok(VCS_SetVelocityMust(keyHandle_, node_2_, 0, &errorCode_));
        return hardware_interface::return_type::OK;
    }

    static constexpr int MAX_MOTOR_RPM = 6000;

    // ...
    int left_rpm  = LEFT_SIGN  * wheelRadSec_to_motorRpm(left_wheel_rad_s);
    int right_rpm = RIGHT_SIGN * wheelRadSec_to_motorRpm(right_wheel_rad_s);

    left_rpm  = std::clamp(left_rpm,  -MAX_MOTOR_RPM, MAX_MOTOR_RPM);
    right_rpm = std::clamp(right_rpm, -MAX_MOTOR_RPM, MAX_MOTOR_RPM);

    if (!ok(VCS_SetVelocityMust(keyHandle_, node_1_, left_rpm, &errorCode_))) {
        RCLCPP_ERROR(logger, "VCS_SetVelocityMust(node_1) failed. errorCode=0x%08X",
                     static_cast<unsigned>(errorCode_));
    }
    if (!ok(VCS_SetVelocityMust(keyHandle_, node_2_, right_rpm, &errorCode_))) {
        RCLCPP_ERROR(logger, "VCS_SetVelocityMust(node_2) failed. errorCode=0x%08X",
                     static_cast<unsigned>(errorCode_));
    }

    return hardware_interface::return_type::OK;
}

} // namespace mobile_base_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(mobile_base_hardware::MobileBaseHardwareInterface,
                       hardware_interface::SystemInterface)
