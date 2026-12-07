// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "XTrainer.hpp"

#include <algorithm> // std::any_of, std::clamp
#include <optional>

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

constexpr auto THROTTLE = 1.0; // [s]

namespace
{
    bool switchTorque(yarp::dev::IControlMode * handle, bool & state)
    {
        std::vector<yarp::dev::ControlModeEnum> current;

        if (!handle->getControlModes(current))
        {
            return false;
        }

        std::vector<yarp::dev::SelectableControlModeEnum> requested;

        if (std::any_of(current.begin(), current.end(), [](const auto & mode) { return mode == yarp::dev::ControlModeEnum::VOCAB_CM_IDLE; }))
        {
            requested.assign(current.size(), yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION_DIRECT);
            state = true;
        }
        else
        {
            requested.assign(current.size(), yarp::dev::SelectableControlModeEnum::VOCAB_CM_IDLE);
            state = false;
        }

        return handle->setControlModes(requested);
    }
}

// -----------------------------------------------------------------------------

void XTrainer::run()
{
    std::optional<bool> safetySwitchOpt;

    std::vector<double> buttonStatesBuffer(N_JOYPAD_BUTTONS);
    std::vector<double> jointPositionsBuffer(N_JOYPAD_AXES);

    {
        std::lock_guard lock(dxlMutex);

        auto * portHandler = connector->getPortHandler();

        std::uint8_t txBuffer[] = {0xAA, 0x55, 0xAA};
        std::uint8_t rxBuffer[4];

        auto ret = portHandler->writePort(txBuffer, sizeof(txBuffer));

        if (ret <= 0)
        {
            yCIErrorThrottle(XTR, id(), THROTTLE) << "Failed to write to port for retrieving button state";
        }

        portHandler->setPacketTimeout(static_cast<std::uint16_t>(4)); // packet length

        while (true)
        {
            ret = portHandler->readPort(rxBuffer, sizeof(rxBuffer));

            if (ret >= 4 || portHandler->isPacketTimeout())
            {
                break;
            }
        }

        if (ret == 4 && (rxBuffer[0] + rxBuffer[1] + rxBuffer[2] + rxBuffer[3]) == 255 * 2)
        {
            safetySwitchOpt = (rxBuffer[2] == 0x00); // true: user is holding the controller

            if (!m_useSafetySwitch || safetySwitchOpt.value())
            {
                buttonStatesBuffer[0] = static_cast<double>((rxBuffer[0] >> 4) == 0x00 && (rxBuffer[1] >> 4) == 0x0F ? 1.0 : 0.0);
                buttonStatesBuffer[1] = static_cast<double>((rxBuffer[0] & 0x0F) == 0x00 && (rxBuffer[1] & 0x0F) == 0x0F ? 1.0 : 0.0);
            }
        }
        else
        {
            yCIWarningThrottle(XTR, id(), THROTTLE) << "Invalid button state received:" << rxBuffer << ret;
        }
    }

    if (m_useSafetySwitch && safetySwitchOpt.has_value() && safetySwitchOpt.value() != lastSafetySwitchState)
    {
        if (safetySwitchOpt.value())
        {
            yCIWarning(XTR, id()) << "Safety switch: user is now holding the controller, buttons and trigger enabled";
        }
        else
        {
            yCIWarning(XTR, id()) << "Safety switch: user is no longer holding the controller, buttons and trigger disabled";
        }

        lastSafetySwitchState = safetySwitchOpt.value();
    }

    bool torqueSwitchRequested = false;

    {
        std::lock_guard lock(buttonMutex);

        if (m_torqueSwitchId != TORQUE_SWITCH_DISABLED &&
            (!m_useSafetySwitch || (safetySwitchOpt.has_value() && safetySwitchOpt.value())) &&
            lastButtonStates[m_torqueSwitchId] == 0.0 && buttonStatesBuffer[m_torqueSwitchId] == 1.0)
        {
            torqueSwitchRequested = true; // button was pressed
        }

        lastButtonStates = buttonStatesBuffer;
    }

    {
        std::lock_guard lock(dxlMutex);

        auto executor = connector->createGroupExecutor();

        for (auto i = 0; i < N_JOYPAD_AXES; i++)
        {
            executor->addCmd(motors[i]->stageGetPresentPosition());
        }

        if (auto result = executor->executeRead(); !result.isSuccess())
        {
            yCIErrorThrottle(XTR, id(), THROTTLE) << "Failed to get encoders:" << dynamixel::getErrorMessage(result.error());
        }
        else
        {
            for (auto i = 0; i < N_JOYPAD_AXES; i++)
            {
                jointPositionsBuffer[i] = result.value()[i].value() / reductions[i] - m_offsets[i];
            }

            if (!m_useSafetySwitch || (safetySwitchOpt.has_value() && safetySwitchOpt.value()))
            {
                auto normalized = jointPositionsBuffer[N_JOYPAD_AXES - 1] / (m_maxs[N_JOYPAD_AXES - 1] - m_mins[N_JOYPAD_AXES - 1]);
                jointPositionsBuffer[N_JOYPAD_AXES - 1] = std::clamp(normalized, 0.0, 1.0);
            }
            else
            {
                jointPositionsBuffer[N_JOYPAD_AXES - 1] = 0.0;
            }
        }
    }

    {
        std::lock_guard lock(axisMutex);
        lastJointPositions = jointPositionsBuffer;
    }

    if (torqueSwitchRequested)
    {
        if (bool state; switchTorque(this, state))
        {
            yCIInfo(XTR, id()) << "Setting torque" << (state ? "ON" : "OFF");
        }
        else
        {
            yCIError(XTR, id()) << "Failed to switch torque";
        }
    }
}

// -----------------------------------------------------------------------------
