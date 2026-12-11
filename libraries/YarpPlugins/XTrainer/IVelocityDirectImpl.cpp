// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "XTrainer.hpp"

#include <cmath> // std::copysign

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

    std::lock_guard lock(dxlMutex);

    if (auto result = motors[j]->setGoalVelocity(ref * std::copysign(1.0, reductions[j]) * m_encoderPulses * m_samplingPeriod / 360.0); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to set velocity:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }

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
        executor->addCmd(motors[jnts[i]]->stageSetGoalVelocity(vels[i] * std::copysign(1.0, reductions[jnts[i]]) * m_encoderPulses * m_samplingPeriod / 360.0));

        if (jnts[i] == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
        {
            // note the negative sign for the reduction (both motors are opposed to each other)
            executor->addCmd(motors[EXTRA_MOTOR_IDX]->stageSetGoalVelocity(vels[i] * std::copysign(1.0, -reductions[EXTRA_MOTOR_IDX]) * m_encoderPulses * m_samplingPeriod / 360.0));
        }
    }

    if (auto result = executor->executeWrite(); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to set velocities:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefVelocity(int joint, double & ref)
{
    CHECK_JOINT(joint);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefVelocity(std::vector<double> & vels)
{
    bool ok = true;

    vels.resize(N_CBOARD_AXES);

    for (auto j = 0; j < N_CBOARD_AXES; j++)
    {
        ok &= getRefVelocity(j, vels[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefVelocity(const std::vector<int> & jnts, std::vector<double> & vels)
{
    bool ok = true;

    vels.resize(jnts.size());

    for (auto i = 0; i < jnts.size(); i++)
    {
        ok &= getRefVelocity(jnts[i], vels[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------
