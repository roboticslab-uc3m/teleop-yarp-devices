// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "XTrainer.hpp"

#include <cmath> // std::abs

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setPosLimits(int axis, double min, double max)
{
    CHECK_JOINT(axis);

    if (min >= max)
    {
        yCIError(XTR, id()) << "Invalid position limits:" << min << "(min) is greater than or equal to" << max << "(max)";
        return yarp::dev::ReturnValue_error_method_failed;
    }

    m_mins[axis] = min;
    m_maxs[axis] = max;

    yCIInfo(XTR, id()) << "Position limits set to" << min << "(min) and" << max << "(max)";
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getPosLimits(int axis, double * min, double * max)
{
    CHECK_JOINT(axis);

    *min = m_mins[axis];
    *max = m_maxs[axis];

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setVelLimits(int axis, double min, double max)
{
    CHECK_JOINT(axis);

    const std::uint32_t raw = max * encoderPulses[axis] * samplingPeriods[axis] / 360.0;

    std::lock_guard lock(dxlMutex);

    if (auto result = motors[axis]->setVelocityLimit(raw); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to set velocity limit:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }

    yCIInfo(XTR, id()) << "Velocity limit set to" << max;

    // assuming min = -max

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getVelLimits(int axis, double * min, double * max)
{
    CHECK_JOINT(axis);

    std::lock_guard lock(dxlMutex);

    if (auto result = motors[axis]->getVelocityLimit(); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to get velocity limit:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }
    else
    {
        const auto factor = 360.0 / (encoderPulses[axis] * samplingPeriods[axis]);
        *max = result.value() * factor;
        *min = -*max;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
