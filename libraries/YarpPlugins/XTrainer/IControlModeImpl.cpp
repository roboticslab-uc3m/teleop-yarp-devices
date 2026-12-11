// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "XTrainer.hpp"

#include <algorithm> // std::find, std::transform
#include <numeric> // std::iota

#include <yarp/os/LogStream.h>
#include <yarp/os/Vocab32.h>

#include "LogComponent.hpp"

namespace
{
    const std::vector<yarp::dev::SelectableControlModeEnum> availableControlModes = {
        yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION_DIRECT,
        yarp::dev::SelectableControlModeEnum::VOCAB_CM_VELOCITY_DIRECT,
        yarp::dev::SelectableControlModeEnum::VOCAB_CM_TORQUE,
        yarp::dev::SelectableControlModeEnum::VOCAB_CM_IDLE,
    };

    yarp::dev::ControlModeEnum dynamixelToYarpControlMode(dynamixel::OperatingMode mode)
    {
        switch (mode)
        {
        case dynamixel::OperatingMode::POSITION:
            return yarp::dev::ControlModeEnum::VOCAB_CM_POSITION_DIRECT;
        case dynamixel::OperatingMode::VELOCITY:
            return yarp::dev::ControlModeEnum::VOCAB_CM_VELOCITY_DIRECT;
        case dynamixel::OperatingMode::PWM:
            return yarp::dev::ControlModeEnum::VOCAB_CM_TORQUE;
        default:
            return yarp::dev::ControlModeEnum::VOCAB_CM_UNKNOWN;
        }
    }

    dynamixel::OperatingMode yarpToDynamixelControlMode(yarp::dev::SelectableControlModeEnum mode)
    {
        switch (mode)
        {
        case yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION_DIRECT:
            return dynamixel::OperatingMode::POSITION;
        case yarp::dev::SelectableControlModeEnum::VOCAB_CM_VELOCITY_DIRECT:
            return dynamixel::OperatingMode::VELOCITY;
        case yarp::dev::SelectableControlModeEnum::VOCAB_CM_TORQUE:
            return dynamixel::OperatingMode::PWM;
        case yarp::dev::SelectableControlModeEnum::VOCAB_CM_IDLE:
        default:
            // there is no UNKNOWN mode on the dxl side
            return dynamixel::OperatingMode::CURRENT_BASED_POSITION;
        }
    }
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getAvailableControlModes(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail)
{
    CHECK_JOINT(j);
    avail = availableControlModes;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getControlMode(int j, yarp::dev::ControlModeEnum & mode)
{
    CHECK_JOINT(j);

    std::lock_guard lock(dxlMutex);

    if (motors[j]->getTorqueStatus() == 1)
    {
        auto modeStatus = motors[j]->getOperatingModeStatus();
        mode = dynamixelToYarpControlMode(modeStatus);
    }
    else
    {
        mode = yarp::dev::ControlModeEnum::VOCAB_CM_IDLE;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getControlModes(std::vector<yarp::dev::ControlModeEnum> & modes)
{
    modes.resize(N_CBOARD_AXES);

    std::lock_guard lock(dxlMutex);

    for (auto i = 0; i < N_CBOARD_AXES; i++)
    {
        if (motors[i]->getTorqueStatus() == 1)
        {
            auto modeStatus = motors[i]->getOperatingModeStatus();
            modes[i] = dynamixelToYarpControlMode(modeStatus);
        }
        else
        {
            modes[i] = yarp::dev::ControlModeEnum::VOCAB_CM_IDLE;
        }
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::getControlModes(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes)
{
    modes.resize(joints.size());

    std::lock_guard lock(dxlMutex);

    for (auto i = 0; i < joints.size(); i++)
    {
        if (motors[joints[i]]->getTorqueStatus() == 1)
        {
            auto modeStatus = motors[joints[i]]->getOperatingModeStatus();
            modes[i] = dynamixelToYarpControlMode(modeStatus);
        }
        else
        {
            modes[i] = yarp::dev::ControlModeEnum::VOCAB_CM_IDLE;
        }
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setControlMode(int j, yarp::dev::SelectableControlModeEnum mode)
{
    CHECK_JOINT(j);

    if (j == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
    {
        std::vector indices = {j};
        std::vector modes = {mode};
        return setControlModes(indices, modes);
    }

    if (std::find(availableControlModes.begin(), availableControlModes.end(), mode) == availableControlModes.end())
    {
        yCIError(XTR, id()) << "Control mode not available:" << yarp::os::Vocab32::decode(static_cast<yarp::conf::vocab32_t>(mode));
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    yCIDebug(XTR, id()) << "Setting control mode of joint" << j << "to" << yarp::os::Vocab32::decode(static_cast<yarp::conf::vocab32_t>(mode));

    refPositions[j] = refVelocities[j] = refTorques[j] = 0.0;

    {
        std::lock_guard lock(dxlMutex);

        const auto dxlMode = yarpToDynamixelControlMode(mode);
        const bool idleModeRequested = mode == yarp::dev::SelectableControlModeEnum::VOCAB_CM_IDLE;
        const bool dxlModeAlreadySet = dxlMode == motors[j]->getOperatingModeStatus();

        if (idleModeRequested && motors[j]->getTorqueStatus() == 0 || dxlModeAlreadySet && motors[j]->getTorqueStatus() == 1)
        {
            return yarp::dev::ReturnValue_ok;
        }

        if (motors[j]->getTorqueStatus() == 1 && (idleModeRequested || !dxlModeAlreadySet))
        {
            if (auto result = motors[j]->disableTorque(); !result.isSuccess())
            {
                yCIError(XTR, id()) << "Failed to disable torque:" << dynamixel::getErrorMessage(result.error());
                return yarp::dev::ReturnValue_error_method_failed;
            }
        }

        if (!idleModeRequested && !dxlModeAlreadySet)
        {
            if (auto result = motors[j]->setOperatingMode(dxlMode); !result.isSuccess())
            {
                yCIError(XTR, id()) << "Failed to set control mode:" << dynamixel::getErrorMessage(result.error());
                return yarp::dev::ReturnValue_error_method_failed;
            }

            yCIInfo(XTR, id()) << "Control mode of joint" << j << "set to" << yarp::os::Vocab32::decode(static_cast<yarp::conf::vocab32_t>(mode));
        }

        if (motors[j]->getTorqueStatus() == 0 && !idleModeRequested)
        {
            if (auto result = motors[j]->enableTorque(); !result.isSuccess())
            {
                yCIError(XTR, id()) << "Failed to enable torque:" << dynamixel::getErrorMessage(result.error());
                return yarp::dev::ReturnValue_error_method_failed;
            }
        }
    }

    if (mode == yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION)
    {
        std::lock_guard lock(axisMutex);
        refPositions[j] = lastJointPositions[j];
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setControlModes(const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    std::vector<int> joints(N_CBOARD_AXES);
    std::iota(joints.begin(), joints.end(), 0);
    return setControlModes(joints, modes);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue XTrainer::setControlModes(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    for (const auto & mode : modes)
    {
        if (std::find(availableControlModes.begin(), availableControlModes.end(), mode) == availableControlModes.end())
        {
            yCIError(XTR, id()) << "Control mode not available:" << yarp::os::Vocab32::decode(static_cast<yarp::conf::vocab32_t>(mode));
            return yarp::dev::ReturnValue_error_input_out_of_bounds;
        }
    }

    std::vector<dynamixel::OperatingMode> dxlModes;

    for (const auto & mode : modes)
    {
        dxlModes.push_back(yarpToDynamixelControlMode(mode));
    }

    std::vector<std::string> modesStr(modes.size());

    std::transform(modes.begin(), modes.end(), modesStr.begin(), [](auto mode)
    {
        return yarp::os::Vocab32::decode(static_cast<yarp::conf::vocab32_t>(mode));
    });

    yCIDebug(XTR, id()) << "Setting control modes of joint(s)" << joints << "to" << modesStr;

    for (auto j = 0; j < joints.size(); j++)
    {
        refPositions[joints[j]] = refVelocities[joints[j]] = refTorques[joints[j]] = 0.0;
    }

    {
        std::lock_guard lock(dxlMutex);

        auto executorOff = connector->createGroupExecutor();

        for (auto j = 0; j < joints.size(); j++)
        {
            const bool idleModeRequested = modes[j] == yarp::dev::SelectableControlModeEnum::VOCAB_CM_IDLE;
            const bool dxlModeAlreadySet = dxlModes[j] == motors[joints[j]]->getOperatingModeStatus();

            if (motors[joints[j]]->getTorqueStatus() == 1 && (idleModeRequested || !dxlModeAlreadySet))
            {
                executorOff->addCmd(motors[joints[j]]->stageDisableTorque());

                if (joints[j] == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
                {
                    executorOff->addCmd(motors[EXTRA_MOTOR_IDX]->stageDisableTorque());
                }
            }
        }

        if (!executorOff->getStagedWriteCommands().empty())
        {
            if (auto result = executorOff->executeWrite(); !result.isSuccess())
            {
                yCIError(XTR, id()) << "Failed to disable torque (staged):" << dynamixel::getErrorMessage(result.error());
                return yarp::dev::ReturnValue_error_method_failed;
            }
        }

        if (std::all_of(modes.begin(), modes.end(), [](auto mode) { return mode == yarp::dev::SelectableControlModeEnum::VOCAB_CM_IDLE; }))
        {
            auto decoded = static_cast<yarp::conf::vocab32_t>(yarp::dev::SelectableControlModeEnum::VOCAB_CM_IDLE);
            yCIInfo(XTR, id()) << "Control mode of all selected joints set to" << yarp::os::Vocab32::decode(decoded);
            return yarp::dev::ReturnValue_ok;
        }

        for (auto j = 0; j < joints.size(); j++)
        {
            const bool idleModeRequested = modes[j] == yarp::dev::SelectableControlModeEnum::VOCAB_CM_IDLE;
            const bool dxlModeAlreadySet = dxlModes[j] == motors[joints[j]]->getOperatingModeStatus();

            if (!idleModeRequested && !dxlModeAlreadySet)
            {
                if (auto result = motors[joints[j]]->setOperatingMode(dxlModes[j]); !result.isSuccess())
                {
                    yCIError(XTR, id()) << "Failed to set control mode:" << dynamixel::getErrorMessage(result.error());
                    return yarp::dev::ReturnValue_error_method_failed;
                }

                if (joints[j] == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
                {
                    if (auto result = motors[EXTRA_MOTOR_IDX]->setOperatingMode(dxlModes[j]); !result.isSuccess())
                    {
                        yCIError(XTR, id()) << "Failed to set control mode for extra motor:" << dynamixel::getErrorMessage(result.error());
                        return yarp::dev::ReturnValue_error_method_failed;
                    }
                }
            }
        }

        auto executorOn = connector->createGroupExecutor();

        for (auto j = 0; j < joints.size(); j++)
        {
            const bool idleModeRequested = modes[j] == yarp::dev::SelectableControlModeEnum::VOCAB_CM_IDLE;

            if (motors[joints[j]]->getTorqueStatus() == 0 && !idleModeRequested)
            {
                executorOn->addCmd(motors[joints[j]]->stageEnableTorque());

                if (joints[j] == DUAL_MOTOR_AXIS_IDX && m_extraId != EXTRA_MOTOR_NOT_USED)
                {
                    executorOn->addCmd(motors[EXTRA_MOTOR_IDX]->stageEnableTorque());
                }
            }
        }

        if (!executorOn->getStagedWriteCommands().empty())
        {
            if (auto result = executorOn->executeWrite(); !result.isSuccess())
            {
                yCIError(XTR, id()) << "Failed to enable torque (staged):" << dynamixel::getErrorMessage(result.error());
                return yarp::dev::ReturnValue_error_method_failed;
            }
        }
    }

    axisMutex.lock();
    auto local = lastJointPositions;
    axisMutex.unlock();

    for (auto j = 0; j < joints.size(); j++)
    {
        if (modes[j] == yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION)
        {
            refPositions[joints[j]] = local[joints[j]];
        }
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
