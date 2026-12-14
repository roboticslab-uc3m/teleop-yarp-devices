// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "XTrainer.hpp"

#include <cmath> // M_PI, std::tanh

#include <algorithm> // std::clamp, std::copy
#include <numeric> // std::iota

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

// -----------------------------------------------------------------------------

double XTrainer::torqueToPwm(int j, double torque) const
{
    // Linear viscous assist [N*m] to trim remaining mechanical/H-bridge drag.
    const auto tauViscous = viscousGains[j] * lastJointVelocities[j] * (M_PI / 180.0);

    // Coulomb friction smoothing velocity [deg/s] for the tanh function.
    const auto coulombSmoothVel = m_velSmoothFactor / (encoderPulses[j] * samplingPeriods[j] / 360.0);

    // Smooth breakaway assist [N*m] to overcome static friction.
    const auto tauDeadzone = m_deadzoneDuty * stallTorques[j] * std::tanh(lastJointVelocities[j] / coulombSmoothVel);

    // Live supply voltage [V] (clamp if reading is invalid).
    const auto vBus = std::clamp(lastJointInputVoltages[j], minVoltageLimits[j], maxVoltageLimits[j]);

    // Voltage required to produce desired torque at stall.
    const auto vTorque = (torque + tauViscous + tauDeadzone) * (nominalVoltages[j] / stallTorques[j]);

    // Back-EMF voltage induced by current joint angular velocity (deg/s -> RPM via / 6.0).
    const auto vBemf = lastJointVelocities[j] * (nominalVoltages[j] / noLoadSpeeds[j]) / 6.0;

    return std::clamp((vTorque + vBemf) / vBus, -1.0, 1.0);
}

// -----------------------------------------------------------------------------

double XTrainer::pwmToTorque(int j, double pwm) const
{
    // Linear viscous assist [N*m] to trim remaining mechanical/H-bridge drag.
    const auto tauViscous = viscousGains[j] * lastJointVelocities[j] * (M_PI / 180.0);

    // Coulomb friction smoothing velocity [deg/s] for the tanh function.
    const auto coulombSmoothVel = m_velSmoothFactor / (encoderPulses[j] * samplingPeriods[j] / 360.0);

    // Smooth breakaway assist [N*m] to overcome static friction.
    const auto tauDeadzone = m_deadzoneDuty * stallTorques[j] * std::tanh(lastJointVelocities[j] / coulombSmoothVel);

    // Live supply voltage [V] (clamp if reading is invalid).
    const auto vBus = std::clamp(lastJointInputVoltages[j], minVoltageLimits[j], maxVoltageLimits[j]);

    // Back-EMF voltage induced by current joint angular velocity (deg/s -> RPM via / 6.0).
    const auto vBemf = lastJointVelocities[j] * (nominalVoltages[j] / noLoadSpeeds[j]) / 6.0;

    // Isolate torque-producing voltage and convert back to joint torque [N*m].
    const auto vTorque = (pwm * vBus) - vBemf;

    return vTorque * (stallTorques[j] / nominalVoltages[j]) - tauViscous - tauDeadzone;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setRefTorque(int j, double t)
{
    CHECK_JOINT(j);

    if (j == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
    {
        std::vector indices = {j};
        std::vector values = {t};
        return setRefTorques(indices.size(), indices.data(), values.data());
    }

    axisMutex.lock();
    const std::int16_t raw = torqueToPwm(j, t) * pwmFullScales[j] * directions[j];
    axisMutex.unlock();

    std::lock_guard lock(dxlMutex);

    if (auto result = motors[j]->setGoalPWM(raw); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to set reference torque:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }

    refTorques[j] = t;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setRefTorques(const double * refs)
{
    std::vector<int> indices(N_CBOARD_AXES);
    std::iota(indices.begin(), indices.end(), 0);
    return setRefTorques(N_CBOARD_AXES, indices.data(), refs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setRefTorques(int n_joint, const int * joints, const double * refs)
{
    std::vector<double> pwms(n_joint);

    {
        std::lock_guard lock(axisMutex);

        for (auto i = 0; i < n_joint; i++)
        {
            pwms[i] = torqueToPwm(joints[i], refs[i]);
        }
    }

    std::lock_guard lock(dxlMutex);

    auto executor = connector->createGroupExecutor();

    for (auto i = 0; i < n_joint; i++)
    {
        const std::int16_t raw = pwms[i] * pwmFullScales[joints[i]] * directions[joints[i]];
        executor->addCmd(motors[joints[i]]->stageSetGoalPWM(raw));

        if (joints[i] == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
        {
            // note the negative sign (both motors are opposed to each other) and the 2x factor in
            // stallTorques[DUAL_MOTOR_AXIS_IDX] and viscousGains[DUAL_MOTOR_AXIS_IDX] (see DeviceDriver::open)
            const std::int16_t rawExtra = pwms[i] * pwmFullScales[EXTRA_MOTOR_IDX] * -directions[EXTRA_MOTOR_IDX];
            executor->addCmd(motors[EXTRA_MOTOR_IDX]->stageSetGoalPWM(rawExtra));
        }
    }

    if (auto result = executor->executeWrite(); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to set torques:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (auto i = 0; i < n_joint; i++)
    {
        refTorques[joints[i]] = refs[i];
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefTorque(int j, double * t)
{
    CHECK_JOINT(j);
    *t = refTorques[j];
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefTorques(double * t)
{
    std::copy(refTorques.begin(), refTorques.end(), t);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getTorque(int j, double * t)
{
    CHECK_JOINT(j);
    std::lock_guard lock(axisMutex);
    *t = pwmToTorque(j, lastJointDutyRatios[j]);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getTorques(double * t)
{
    std::lock_guard lock(axisMutex);

    for (auto j = 0; j < N_CBOARD_AXES; j++)
    {
        t[j] = pwmToTorque(j, lastJointDutyRatios[j]);
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setMotorTorqueParams(int j, const yarp::dev::MotorTorqueParameters params)
{
    CHECK_JOINT(j);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getMotorTorqueParams(int j, yarp::dev::MotorTorqueParameters * params)
{
    CHECK_JOINT(j);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getTorqueRange(int j, double * min, double * max)
{
    CHECK_JOINT(j);
    *max = pwmFullScales[j] * maxVoltageLimits[j] * stallTorques[j] / nominalVoltages[j];
    *min = -(*max);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getTorqueRanges(double * min, double * max)
{
    bool ok = true;

    for (auto j = 0; j < N_CBOARD_AXES; j++)
    {
        ok &= getTorqueRange(j, &min[j], &max[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------
