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
            buttonStatesBuffer[0] = buttonStatesBuffer[1] = 0.0; // reset button state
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

        if (syncRead->txRxPacket() == COMM_SUCCESS)
        {
            for (auto i = 0; i < N_JOYPAD_AXES; i++)
            {
                const auto id = motors[i]->getID();

                if (syncRead->isAvailable(id, 124, 2) &&
                    syncRead->isAvailable(id, 128, 4) &&
                    syncRead->isAvailable(id, 132, 4) &&
                    syncRead->isAvailable(id, 144, 2))
                {
                    jointDutyCyclesBuffer[i] = syncRead->getData(id, 124, 2);
                    jointVelocitiesBuffer[i] = syncRead->getData(id, 128, 4);
                    jointPositionsBuffer[i] = syncRead->getData(id, 132, 4);
                    jointInputVoltageBuffer[i] = syncRead->getData(id, 144, 2);
                }
            }
        }
        else
        {
            yCIErrorThrottle(XTR, id(), THROTTLE) << "Failed to query data from motor";
        }
    }

    {
        std::lock_guard lock(axisMutex);

        for (auto i = 0; i < N_CBOARD_AXES; i++) // all but the trigger motor
        {
            lastJointPositions[i] = jointPositionsBuffer[i] * directions[i] / (encoderPulses[i] / 360.0) - m_offsets[i];
            const auto unfilteredJointVelocities = jointVelocitiesBuffer[i] * directions[i] / (encoderPulses[i] * samplingPeriods[i] / 360.0);
            lastJointVelocities[i] += emaAlpha * (unfilteredJointVelocities - lastJointVelocities[i]);
            // const auto prevJointVelocities = lastJointVelocities[i];
            lastJointAccelerations[i] = 0.0; // disabled due to excess jitter: (lastJointVelocities[i] - prevJointVelocities) / m_period;
            lastJointDutyRatios[i] = jointDutyCyclesBuffer[i] * directions[i] / pwmFullScales[i];
            lastJointInputVoltages[i] = jointInputVoltageBuffer[i] * 0.1;
        }

        if (auto index = N_JOYPAD_AXES - 1; !m_useSafetySwitch || (safetySwitchOpt.has_value() && safetySwitchOpt.value()))
        {
            auto jointPosition = jointPositionsBuffer[index] * directions[index] / (encoderPulses[index] / 360.0) - m_offsets[index];
            auto normalized = jointPosition / (m_maxs[index] - m_mins[index]);
            lastJointPositions[index] = std::clamp(normalized, 0.0, 1.0);
        }
        else
        {
            lastJointPositions[index] = 0.0;
        }
    }

    if (torqueSwitchRequested)
    {
        if (bool state; switchTorque(this, state))
        {
            yCIInfo(XTR, id()) << "Torque switched" << (state ? "ON" : "OFF");
        }
        else
        {
            yCIError(XTR, id()) << "Failed to switch torque";
        }
    }
}

// -----------------------------------------------------------------------------
