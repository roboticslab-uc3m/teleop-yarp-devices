// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "XTrainer.hpp"

#include <cmath> // std::copysign

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getNumberOfMotors(int * number)
{
    *number = N_CBOARD_AXES;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setRefDutyCycle(int m, double ref)
{
    CHECK_JOINT(m);

    std::lock_guard lock(dxlMutex);

    if (m == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
    {
        auto executor = connector->createGroupExecutor();
        executor->addCmd(motors[m]->stageSetGoalPWM(ref * pwmFullScales[m] * 0.01 * std::copysign(1.0, reductions[m])));
        executor->addCmd(motors[EXTRA_MOTOR_IDX]->stageSetGoalPWM(ref * pwmFullScales[EXTRA_MOTOR_IDX] * 0.01 * std::copysign(1.0, reductions[EXTRA_MOTOR_IDX])));

        if (auto result = executor->executeWrite(); !result.isSuccess())
        {
            yCIError(XTR, id()) << "Failed to set PWM duty cycle for dual-motor axis:" << dynamixel::getErrorMessage(result.error());
            return yarp::dev::ReturnValue_error_method_failed;
        }
    }
    else
    {
        if (auto result = motors[m]->setGoalPWM(ref * pwmFullScales[m] * 0.01 * std::copysign(1.0, reductions[m])); !result.isSuccess())
        {
            yCIError(XTR, id()) << "Failed to set PWM duty cycle:" << dynamixel::getErrorMessage(result.error());
            return yarp::dev::ReturnValue_error_method_failed;
        }
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setRefDutyCycles(const double * refs)
{
    std::lock_guard lock(dxlMutex);

    auto executor = connector->createGroupExecutor();

    for (auto j = 0; j < N_CBOARD_AXES; j++)
    {
        executor->addCmd(motors[j]->stageSetGoalPWM(refs[j] * pwmFullScales[j] * 0.01 * std::copysign(1.0, reductions[j])));

        if (j == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
        {
            executor->addCmd(motors[EXTRA_MOTOR_IDX]->stageSetGoalPWM(refs[j] * pwmFullScales[EXTRA_MOTOR_IDX] * 0.01 * std::copysign(1.0, reductions[EXTRA_MOTOR_IDX])));
        }
    }

    if (auto result = executor->executeWrite(); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to set PWM duty cycles:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefDutyCycle(int m, double * ref)
{
    CHECK_JOINT(m);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefDutyCycles(double * refs)
{
    bool ok = true;

    for (auto j = 0; j < N_CBOARD_AXES; j++)
    {
        ok &= getRefDutyCycle(j, &refs[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getDutyCycle(int m, double * val)
{
    CHECK_JOINT(m);

    std::lock_guard lock(dxlMutex);

    if (auto result = motors[m]->getPresentPWM(); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to get PWM duty cycle:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }
    else
    {
        *val = 100 * result.value() / pwmFullScales[m];
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getDutyCycles(double * vals)
{
    std::lock_guard lock(dxlMutex);

    auto executor = connector->createGroupExecutor();

    for (auto j = 0; j < N_CBOARD_AXES; j++)
    {
        executor->addCmd(motors[j]->stageGetPresentPWM());
    }

    if (auto result = executor->executeRead(); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to get PWM duty cycles:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }
    else
    {
        for (auto j = 0; j < N_CBOARD_AXES; j++)
        {
            vals[j] = 100 * result.value()[j].value() / pwmFullScales[j];
        }
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
