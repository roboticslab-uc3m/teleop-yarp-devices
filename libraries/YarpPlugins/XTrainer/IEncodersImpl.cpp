// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "XTrainer.hpp"

#include <algorithm> // std::copy, std::fill

#include <yarp/os/LogStream.h>
#include <yarp/os/SystemClock.h>

#include "LogComponent.hpp"

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getAxes(std::size_t & axes)
{
    axes = N_CBOARD_AXES;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::resetEncoder(int j)
{
    return setEncoder(j, 0.0);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::resetEncoders()
{
    std::vector vals(N_CBOARD_AXES, 0.0);
    return setEncoders(vals.data());
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setEncoder(int j, double val)
{
    CHECK_JOINT(j);

    axisMutex.lock();
    auto localValue = lastJointPositions[j];
    axisMutex.unlock();

    std::lock_guard lock(dxlMutex);
    m_offsets[j] += localValue - val;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setEncoders(const double * vals)
{
    axisMutex.lock();
    auto localValue = lastJointPositions;
    axisMutex.unlock();

    std::lock_guard lock(dxlMutex);

    for (auto i = 0; i < N_CBOARD_AXES; i++)
    {
        m_offsets[i] += localValue[i] - vals[i];
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getEncoder(int j, double * v)
{
    CHECK_JOINT(j);
    std::lock_guard lock(axisMutex);
    *v = lastJointPositions[j];
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getEncoders(double * encs)
{
    std::lock_guard lock(axisMutex);
    std::copy(lastJointPositions.begin(), lastJointPositions.end(), encs);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getEncoderSpeed(int j, double * sp)
{
    CHECK_JOINT(j);
    std::lock_guard lock(axisMutex);
    *sp = lastJointVelocities[j];
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getEncoderSpeeds(double * spds)
{
    std::lock_guard lock(axisMutex);
    std::copy(lastJointVelocities.begin(), lastJointVelocities.end(), spds);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getEncoderAcceleration(int j, double * spds)
{
    CHECK_JOINT(j);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getEncoderAccelerations(double * accs)
{
    bool ok = true;

    for (auto i = 0; i < N_CBOARD_AXES; i++)
    {
        ok &= getEncoderAcceleration(i, &accs[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getEncoderTimed(int j, double * encs, double * time)
{
    *time = yarp::os::SystemClock::nowSystem();
    return getEncoder(j, encs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getEncodersTimed(double * encs, double * time)
{
    std::fill(time, time + N_CBOARD_AXES, yarp::os::SystemClock::nowSystem());
    return getEncoders(encs);
}

// -----------------------------------------------------------------------------
