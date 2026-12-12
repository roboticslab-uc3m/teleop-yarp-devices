// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "XTrainer.hpp"

#include <algorithm> // std::copy
#include <numeric> // std::iota

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setPosition(int j, double ref)
{
    CHECK_JOINT(j);

    if (j == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
    {
        std::vector indices = {j};
        std::vector values = {ref};
        return setPositions(indices.size(), indices.data(), values.data());
    }

    const std::int32_t raw = (ref + m_offsets[j]) * directions[j] * encoderPulses[j] / 360.0;

    std::lock_guard lock(dxlMutex);

    if (auto result = motors[j]->setGoalPosition(raw); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to set position:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }

    refPositions[j] = ref;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setPositions(const double * refs)
{
    std::vector<int> indices(N_CBOARD_AXES);
    std::iota(indices.begin(), indices.end(), 0);
    return setPositions(N_CBOARD_AXES, indices.data(), refs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setPositions(int n_joint, const int * joints, const double * refs)
{
    std::lock_guard lock(dxlMutex);

    auto executor = connector->createGroupExecutor();

    for (auto i = 0; i < n_joint; i++)
    {
        const std::int32_t raw = (refs[i] + m_offsets[joints[i]]) * directions[joints[i]] * encoderPulses[joints[i]] / 360.0;
        executor->addCmd(motors[joints[i]]->stageSetGoalPosition(raw));

        if (joints[i] == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
        {
            // note the negative sign (both motors are opposed to each other)
            const std::int32_t rawExtra = (2 * dualMotorOffset - refs[i] + m_offsets[i]) * -directions[i] * encoderPulses[i] / 360.0;
            executor->addCmd(motors[EXTRA_MOTOR_IDX]->stageSetGoalPosition(rawExtra));
        }
    }

    if (auto result = executor->executeWrite(); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to set positions:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (auto i = 0; i < n_joint; i++)
    {
        refPositions[joints[i]] = refs[i];
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefPosition(int joint, double * ref)
{
    CHECK_JOINT(joint);
    *ref = refPositions[joint];
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefPositions(double * refs)
{
    std::copy(refPositions.begin(), refPositions.end(), refs);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefPositions(int n_joint, const int * joints, double * refs)
{
    for (auto i = 0; i < n_joint; i++)
    {
        refs[i] = refPositions[joints[i]];
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
