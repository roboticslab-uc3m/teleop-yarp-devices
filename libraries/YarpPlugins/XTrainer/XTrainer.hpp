// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#ifndef __XTRAINER_HPP__
#define __XTRAINER_HPP__

#include <memory>
#include <mutex>
#include <optional>

#include <yarp/os/PeriodicThread.h>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/PolyDriver.h>
// motor interfaces
#include <yarp/dev/IAxisInfo.h>
#include <yarp/dev/IControlLimits.h>
#include <yarp/dev/IControlMode.h>
#include <yarp/dev/IEncodersTimed.h>
#include <yarp/dev/IPidControl.h>
#include <yarp/dev/IPositionDirect.h>
#include <yarp/dev/IVelocityDirect.h>
#include <yarp/dev/ITorqueControl.h>
// joypad interface
#include <yarp/dev/IJoypadController.h>

#include <dynamixel_sdk/group_fast_sync_read.h>
#include <dynamixel_easy_sdk/dynamixel_easy_sdk.hpp>

#include "XTrainer_ParamsParser.h"

constexpr auto N_CBOARD_AXES = 6; // controlled axes exposed by the control board NWS, not including the trigger
constexpr auto N_JOYPAD_AXES = N_CBOARD_AXES + 1; // controlled axes exposed by the joypad NWS, including the trigger
constexpr auto N_JOYPAD_BUTTONS = 2;
constexpr auto DUAL_MOTOR_AXIS_IDX = 1; // index of CB-managed axis with a dual motor setup (0-based)
constexpr auto EXTRA_MOTOR_IDX = N_CBOARD_AXES + 1; // index of implicitly CB-managed extra motor axis (0-based)

static_assert(N_JOYPAD_AXES > N_CBOARD_AXES, " N_JOYPAD_AXES must be greater than N_CBOARD_AXES");

#define CHECK_JOINT(j) do { if ((j) < 0 || (j) >= N_CBOARD_AXES) return yarp::dev::ReturnValue_error_input_out_of_bounds; } while (0)

/**
 * @ingroup YarpPlugins
 * @defgroup XTrainer
 * @brief Contains XTrainer.
 */

enum class direction : std::int8_t
{
    NORMAL = 1,
    REVERSED = -1
};

constexpr double operator*(double angle, direction dir) noexcept
{
    return angle * static_cast<std::int8_t>(dir);
}

constexpr double operator*(direction dir, double angle) noexcept
{
    return angle * static_cast<std::int8_t>(dir);
}

constexpr direction operator-(direction dir) noexcept
{
    return (dir == direction::NORMAL) ? direction::REVERSED : direction::NORMAL;
}

/**
 * @ingroup XTrainer
 * @brief Implements several motor interfaces.
 */
class XTrainer : public yarp::dev::DeviceDriver,
                 public yarp::os::PeriodicThread,
                 // motor interfaces
                 public yarp::dev::IAxisInfo,
                 public yarp::dev::IControlLimits,
                 public yarp::dev::IControlMode,
                 public yarp::dev::IEncodersTimed,
                 public yarp::dev::IPidControl,
                 public yarp::dev::IPositionDirect,
                 public yarp::dev::IVelocityDirect,
                 public yarp::dev::ITorqueControl,
                 // joypad interface
                 public yarp::dev::IJoypadController,
                 // parameter parser interface
                 public XTrainer_ParamsParser
{
public:
    XTrainer() : yarp::os::PeriodicThread(1.0, yarp::os::ShouldUseSystemClock::Yes) {}

    // --------- IAxisInfo Declarations. Implementation in IAxisInfoImpl.cpp ---------
    yarp::dev::ReturnValue getAxisName(int axis, std::string & name) override;
    yarp::dev::ReturnValue getJointType(int axis, yarp::dev::JointTypeEnum & type) override;

    // --------- IControlLimits Declarations. Implementation in IControlLimitsImpl.cpp ---------
    yarp::dev::ReturnValue setPosLimits(int axis, double min, double max) override;
    yarp::dev::ReturnValue getPosLimits(int axis, double * min, double * max) override;
    yarp::dev::ReturnValue setVelLimits(int axis, double min, double max) override;
    yarp::dev::ReturnValue getVelLimits(int axis, double * min, double * max) override;

    // --------- IControlMode Declarations. Implementation in IControlModeImpl.cpp ---------
    yarp::dev::ReturnValue getAvailableControlModes(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail) override;
    yarp::dev::ReturnValue getControlMode(int j, yarp::dev::ControlModeEnum & mode) override;
    yarp::dev::ReturnValue getControlModes(std::vector<yarp::dev::ControlModeEnum> & modes) override;
    yarp::dev::ReturnValue getControlModes(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes) override;
    yarp::dev::ReturnValue setControlMode(int j, yarp::dev::SelectableControlModeEnum mode) override;
    yarp::dev::ReturnValue setControlModes(const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override;
    yarp::dev::ReturnValue setControlModes(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override;

    // ---------- IEncodersTimed Declarations. Implementation in IEncoderImpl.cpp ----------
    yarp::dev::ReturnValue getAxes(std::size_t & axes) override;
    yarp::dev::ReturnValue resetEncoder(int j) override;
    yarp::dev::ReturnValue resetEncoders() override;
    yarp::dev::ReturnValue setEncoder(int j, double val) override;
    yarp::dev::ReturnValue setEncoders(const double * vals) override;
    yarp::dev::ReturnValue getEncoder(int j, double * v) override;
    yarp::dev::ReturnValue getEncoders(double * encs) override;
    yarp::dev::ReturnValue getEncoderTimed(int j, double * encs, double * time) override;
    yarp::dev::ReturnValue getEncodersTimed(double * encs, double * time) override;
    yarp::dev::ReturnValue getEncoderSpeed(int j, double * sp) override;
    yarp::dev::ReturnValue getEncoderSpeeds(double * spds) override;
    yarp::dev::ReturnValue getEncoderAcceleration(int j, double * spds) override;
    yarp::dev::ReturnValue getEncoderAccelerations(double * accs) override;

    // ------- IPidControl declarations. Implementation in IPidControlImpl.cpp -------
    yarp::dev::ReturnValue getAvailablePids(int j, std::vector<yarp::dev::PidControlTypeEnum> & avail) override;
    yarp::dev::ReturnValue setPid(const yarp::dev::PidControlTypeEnum & pidtype, int j, const yarp::dev::Pid & pid) override;
    yarp::dev::ReturnValue setPids(const yarp::dev::PidControlTypeEnum & pidtype, const yarp::dev::Pid * pids) override;
    yarp::dev::ReturnValue setPidReference(const yarp::dev::PidControlTypeEnum & pidtype, int j, double ref) override;
    yarp::dev::ReturnValue setPidReferences(const yarp::dev::PidControlTypeEnum & pidtype, const double * refs) override;
    yarp::dev::ReturnValue setPidErrorLimit(const yarp::dev::PidControlTypeEnum & pidtype, int j, double limit) override;
    yarp::dev::ReturnValue setPidErrorLimits(const yarp::dev::PidControlTypeEnum & pidtype, const double * limits) override;
    yarp::dev::ReturnValue getPidError(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * err) override;
    yarp::dev::ReturnValue getPidErrors(const yarp::dev::PidControlTypeEnum & pidtype, double * errs) override;
    yarp::dev::ReturnValue getPidOutput(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * out) override;
    yarp::dev::ReturnValue getPidOutputs(const yarp::dev::PidControlTypeEnum & pidtype, double * outs) override;
    yarp::dev::ReturnValue getPid(const yarp::dev::PidControlTypeEnum & pidtype, int j, yarp::dev::Pid * pid) override;
    yarp::dev::ReturnValue getPids(const yarp::dev::PidControlTypeEnum & pidtype, yarp::dev::Pid * pids) override;
    yarp::dev::ReturnValue getPidOffset(const yarp::dev::PidControlTypeEnum & pidtype, int j, double & v) override;
    yarp::dev::ReturnValue getPidFeedforward(const yarp::dev::PidControlTypeEnum & pidtype, int j, double & v) override;
    yarp::dev::ReturnValue getPidExtraInfo(const yarp::dev::PidControlTypeEnum & pidtype, int j, yarp::dev::PidExtraInfo & info) override;
    yarp::dev::ReturnValue getPidExtraInfos(const yarp::dev::PidControlTypeEnum & pidtype, std::vector<yarp::dev::PidExtraInfo> & info) override;
    yarp::dev::ReturnValue getPidReference(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * ref) override;
    yarp::dev::ReturnValue getPidReferences(const yarp::dev::PidControlTypeEnum & pidtype, double * refs) override;
    yarp::dev::ReturnValue getPidErrorLimit(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * limit) override;
    yarp::dev::ReturnValue getPidErrorLimits(const yarp::dev::PidControlTypeEnum & pidtype, double * limits) override;
    yarp::dev::ReturnValue resetPid(const yarp::dev::PidControlTypeEnum & pidtype, int j) override;
    yarp::dev::ReturnValue disablePid(const yarp::dev::PidControlTypeEnum & pidtype, int j) override;
    yarp::dev::ReturnValue enablePid(const yarp::dev::PidControlTypeEnum & pidtype, int j) override;
    yarp::dev::ReturnValue setPidOffset(const yarp::dev::PidControlTypeEnum & pidtype, int j, double v) override;
    yarp::dev::ReturnValue setPidFeedforward(const yarp::dev::PidControlTypeEnum & pidtype, int j, double v) override;
    yarp::dev::ReturnValue isPidEnabled(const yarp::dev::PidControlTypeEnum & pidtype, int j, bool & enabled) override;

    // ------- IPositionDirect declarations. Implementation in IPositionDirectImpl.cpp -------
    yarp::dev::ReturnValue setPosition(int j, double ref) override;
    yarp::dev::ReturnValue setPositions(const double * refs) override;
    yarp::dev::ReturnValue setPositions(int n_joint, const int * joints, const double * refs) override;
    yarp::dev::ReturnValue getRefPosition(int joint, double * ref) override;
    yarp::dev::ReturnValue getRefPositions(double * refs) override;
    yarp::dev::ReturnValue getRefPositions(int n_joint, const int * joints, double * refs) override;

    // ------- IVelocityDirect declarations. Implementation in IVelocityDirectImpl.cpp -------
    yarp::dev::ReturnValue setRefVelocity(int jnt, double vel) override;
    yarp::dev::ReturnValue setRefVelocity(const std::vector<double> & vels) override;
    yarp::dev::ReturnValue setRefVelocity(const std::vector<int> & jnts, const std::vector<double> & vels) override;
    yarp::dev::ReturnValue getRefVelocity(const int jnt, double & vel) override;
    yarp::dev::ReturnValue getRefVelocity(std::vector<double> & vels) override;
    yarp::dev::ReturnValue getRefVelocity(const std::vector<int> & jnts, std::vector<double> & vels) override;

    // ------- ITorqueControl declarations. Implementation in ITorqueControlImpl.cpp -------
    yarp::dev::ReturnValue setRefTorque(int j, double t) override;
    yarp::dev::ReturnValue setRefTorques(const double * refs) override;
    yarp::dev::ReturnValue setRefTorques(int n_joint, const int * joints, const double * t) override;
    yarp::dev::ReturnValue getRefTorque(int j, double * t) override;
    yarp::dev::ReturnValue getRefTorques(double * t) override;
    yarp::dev::ReturnValue getTorque(int j, double * t) override;
    yarp::dev::ReturnValue getTorques(double * t) override;
    yarp::dev::ReturnValue setMotorTorqueParams(int j, const yarp::dev::MotorTorqueParameters params) override;
    yarp::dev::ReturnValue getMotorTorqueParams(int j, yarp::dev::MotorTorqueParameters * params) override;
    yarp::dev::ReturnValue getTorqueRange(int j, double * min, double * max) override;
    yarp::dev::ReturnValue getTorqueRanges(double * min, double * max) override;

    // ------- IJoypadController declarations. Implementation in IJoypadControllerImpl.cpp -------
    yarp::dev::ReturnValue getAxisCount(std::size_t & axis_count) override;
    yarp::dev::ReturnValue getButtonCount(std::size_t & button_count) override;
    yarp::dev::ReturnValue getTrackballCount(std::size_t & trackball_count) override;
    yarp::dev::ReturnValue getHatCount(std::size_t & hat_count) override;
    yarp::dev::ReturnValue getTouchSurfaceCount(std::size_t & touch_count) override;
    yarp::dev::ReturnValue getStickCount(std::size_t & stick_count) override;
    yarp::dev::ReturnValue getButton(std::size_t button_id, double & value) override;
    yarp::dev::ReturnValue getTrackball(std::size_t trackball_id, yarp::dev::TrackballData & value) override;
    yarp::dev::ReturnValue getHat(std::size_t hat_id, unsigned char & value) override;
    yarp::dev::ReturnValue getAxis(std::size_t axis_id, double & value) override;
    yarp::dev::ReturnValue getAllAxes(std::vector<double> & values) override;
    yarp::dev::ReturnValue getStick(std::size_t stick_id, yarp::dev::StickData & value, JoypadCtrl_coordinateMode coordinate_mode) override;
    yarp::dev::ReturnValue getTouch(std::size_t touch_id, std::vector<yarp::dev::TouchData> & value) override;

    // -------- DeviceDriver declarations. Implementation in DeviceDriverImpl.cpp --------
    bool open(yarp::os::Searchable & config) override;
    bool close() override;

protected:
    void run() override;

private:
    bool setPidInternal(const yarp::dev::PidControlTypeEnum & pidtype, int j, const yarp::dev::Pid & pid);

    double torqueToPwm(int j, double torque) const;
    double pwmToTorque(int j, double pwm) const;

    void getDynamicParams(int j, double & tauViscous, double & tauDeadzone, double & smoothSign, double & vBus, double & vBemf) const;
    bool pollButtons();

    std::unique_ptr<dynamixel::Connector> connector {nullptr};
    std::vector<std::unique_ptr<dynamixel::Motor>> motors;
    std::unique_ptr<dynamixel::GroupFastSyncRead> syncRead {nullptr};

    // configuration read from motor .ini files
    std::vector<unsigned int> encoderPulses;
    std::vector<double> samplingPeriods;
    std::vector<double> loadFrictionCoeffs;
    std::vector<yarp::dev::MotorTorqueParameters> motorParams;

    // configuration read from live motor RAM
    std::vector<direction> directions;
    std::vector<unsigned int> pwmFullScales;
    std::vector<double> minVoltageLimits;
    std::vector<double> maxVoltageLimits;

    // precomputed cached values
    double dualMotorOffset {0.0};
    double emaAlpha {1.0}; // 1-st order low-pass filter alpha factor (exponential moving average)

    // last measured joint states updated in the background thread
    std::vector<double> lastJointPositions;
    std::vector<double> lastJointVelocities;
    std::vector<double> lastJointAccelerations;
    std::vector<double> lastJointDutyRatios;
    std::vector<double> lastJointInputVoltages;
    std::vector<double> lastButtonStates;

    // buffers for joint states used in the background thread
    std::vector<std::int32_t> jointPositionsBuffer;
    std::vector<std::int32_t> jointVelocitiesBuffer;
    std::vector<std::int16_t> jointDutyCyclesBuffer;
    std::vector<std::int16_t> jointInputVoltageBuffer;
    std::vector<double> buttonStatesBuffer;

    // reference joint commands
    std::vector<double> refPositions;
    std::vector<double> refVelocities;
    std::vector<double> refTorques;

    std::optional<bool> lastSafetySwitchOpt;
    bool lastSafetySwitchState {false};

    unsigned int buttonPollCounter {0};
    unsigned int buttonErrorCount {0};

    std::mutex dxlMutex;
    std::mutex axisMutex;
    std::mutex buttonMutex;

    static constexpr int EXTRA_MOTOR_NOT_USED = -1;
    static constexpr int TORQUE_SWITCH_DISABLED = -1;
};

#endif // __XTRAINER_HPP__
