// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "XTrainer.hpp"

#include <cmath> // std::copysign

#include <algorithm> // std::copy
#include <numeric> // std::iota

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setRefVelocity(int j, double ref)
{
    CHECK_JOINT(j);

    if (j == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
    {
        std::vector indices = {j};
        std::vector values = {ref};
        return setRefVelocity(indices, values);
    }

    const std::int32_t raw = ref * std::copysign(1.0, reductions[j]) * encoderPulses[j] * samplingPeriods[j] / 360.0;

    std::lock_guard lock(dxlMutex);

    if (auto result = motors[j]->setGoalVelocity(raw); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to set velocity:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }

    refVelocities[j] = ref;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setRefVelocity(const std::vector<double> & vels)
{
    std::vector<int> indices(N_CBOARD_AXES);
    std::iota(indices.begin(), indices.end(), 0);
    return setRefVelocity(indices, vels);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setRefVelocity(const std::vector<int> & jnts, const std::vector<double> & vels)
{
    std::lock_guard lock(dxlMutex);

    auto executor = connector->createGroupExecutor();

    for (auto i = 0; i < jnts.size(); i++)
    {
        const std::int32_t raw = vels[i] * std::copysign(1.0, reductions[jnts[i]]) * encoderPulses[jnts[i]] * samplingPeriods[jnts[i]] / 360.0;
        executor->addCmd(motors[jnts[i]]->stageSetGoalVelocity(raw));

        if (jnts[i] == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
        {
            // note the negative sign for the reduction (both motors are opposed to each other)
            const std::int32_t rawExtra = vels[i] * std::copysign(1.0, -reductions[EXTRA_MOTOR_IDX]) * encoderPulses[EXTRA_MOTOR_IDX] * samplingPeriods[EXTRA_MOTOR_IDX] / 360.0;
            executor->addCmd(motors[EXTRA_MOTOR_IDX]->stageSetGoalVelocity(rawExtra));
        }
    }

    if (auto result = executor->executeWrite(); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to set velocities:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (auto i = 0; i < jnts.size(); i++)
    {
        refVelocities[jnts[i]] = vels[i];
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefVelocity(int joint, double & ref)
{
    CHECK_JOINT(joint);
    ref = refVelocities[joint];
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefVelocity(std::vector<double> & vels)
{
    vels = refVelocities;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefVelocity(const std::vector<int> & jnts, std::vector<double> & vels)
{
    vels.resize(jnts.size());

    for (auto i = 0; i < jnts.size(); i++)
    {
        vels[i] = refVelocities[jnts[i]];
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
