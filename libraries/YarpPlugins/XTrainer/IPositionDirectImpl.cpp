// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "XTrainer.hpp"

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

    std::lock_guard lock(dxlMutex);

    if (auto result = motors[j]->setGoalPosition((ref + m_offsets[j]) * reductions[j]); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to set position:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }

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
        executor->addCmd(motors[joints[i]]->stageSetGoalPosition((refs[i] + m_offsets[joints[i]]) * reductions[joints[i]]));

        if (joints[i] == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
        {
            // note the negative sign for the reduction (both motors are opposed to each other)
            executor->addCmd(motors[EXTRA_MOTOR_IDX]->stageSetGoalPosition((2 * dualMotorOffset - refs[i] + m_offsets[i]) * -reductions[i]));
        }
    }

    if (auto result = executor->executeWrite(); !result.isSuccess())
    {
        yCIError(XTR, id()) << "Failed to set positions:" << dynamixel::getErrorMessage(result.error());
        return yarp::dev::ReturnValue_error_method_failed;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefPosition(int joint, double * ref)
{
    CHECK_JOINT(joint);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefPositions(double * refs)
{
    bool ok = true;

    for (auto j = 0; j < N_CBOARD_AXES; j++)
    {
        ok &= getRefPosition(j, &refs[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getRefPositions(int n_joint, const int * joints, double * refs)
{
    bool ok = true;

    for (auto i = 0; i < n_joint; i++)
    {
        ok &= getRefPosition(joints[i], &refs[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------
