// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "XTrainer.hpp"

#include <cstdio> // std::snprintf

#include <algorithm> // std::any_of, std::clamp
#include <chrono>
#include <thread>

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

constexpr auto THROTTLE = 1.0; // [s]

constexpr auto BUTTON_POLL_DIVISOR = 5; // 200 Hz / 5 = 40 Hz button polling
constexpr auto MAX_BUTTON_ERRORS = 3;
constexpr auto BUTTON_TIMEOUT_MS = 2.0; // account for 200 Hz loop rates (5 ms)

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

bool XTrainer::pollButtons()
{
    auto * portHandler = connector->getPortHandler();

    std::uint8_t txBuffer[] = {0xAA, 0x55, 0xAA};
    std::uint8_t rxBuffer[4] = {};

    unsigned int totalRead = 0;

    bool validFrame = false;
    bool recoveredFromFault = false;

    portHandler->clearPort();

    if (int written = portHandler->writePort(txBuffer, sizeof(txBuffer)); written != sizeof(txBuffer))
    {
        yCIErrorThrottle(XTR, id(), THROTTLE, "Failed to write button query (%d/%zu bytes written)", written, sizeof(txBuffer));
    }
    else
    {
        portHandler->setPacketTimeout(BUTTON_TIMEOUT_MS);

        while (totalRead < sizeof(rxBuffer) && !portHandler->isPacketTimeout())
        {
            if (int n = portHandler->readPort(rxBuffer + totalRead, sizeof(rxBuffer) - totalRead); n > 0)
            {
                totalRead += n;
            }
            else
            {
                std::this_thread::sleep_for(std::chrono::microseconds(100));
            }
        }

        validFrame = (totalRead == sizeof(rxBuffer)) && ((rxBuffer[0] ^ rxBuffer[1]) == 0xFF) && ((rxBuffer[2] ^ rxBuffer[3]) == 0xFF);

        if (!validFrame && totalRead > 0)
        {
            char hexBuf[32];
            std::snprintf(hexBuf, sizeof(hexBuf), "0x%02X 0x%02X 0x%02X 0x%02X", rxBuffer[0], rxBuffer[1], rxBuffer[2], rxBuffer[3]);
            yCIWarningThrottle(XTR, id(), THROTTLE, "Invalid button state received: [%s] totalRead=%u", hexBuf, totalRead);
        }
    }

    if (validFrame)
    {
        recoveredFromFault = buttonErrorCount >= MAX_BUTTON_ERRORS;
        buttonErrorCount = 0;
        lastSafetySwitchOpt = (rxBuffer[2] == 0x00); // true: user is holding the controller

        if (!m_useSafetySwitch || lastSafetySwitchOpt.value())
        {
            buttonStatesBuffer[0] = ((rxBuffer[0] >> 4) == 0x00 && (rxBuffer[1] >> 4) == 0x0F) ? 1.0 : 0.0;
            buttonStatesBuffer[1] = ((rxBuffer[0] & 0x0F) == 0x00 && (rxBuffer[1] & 0x0F) == 0x0F) ? 1.0 : 0.0;
        }
        else
        {
            buttonStatesBuffer[0] = buttonStatesBuffer[1] = 0.0;
        }
    }
    else if (++buttonErrorCount >= MAX_BUTTON_ERRORS)
    {
        buttonStatesBuffer[0] = buttonStatesBuffer[1] = 0.0;
        lastSafetySwitchOpt.reset();
    }

    return recoveredFromFault;
}

// -----------------------------------------------------------------------------

void XTrainer::run()
{
    bool polledButtons = false;
    bool recoveredFromFault = false;

    if (bool shouldPollButtons = (buttonPollCounter++ % BUTTON_POLL_DIVISOR == 0); shouldPollButtons)
    {
        std::lock_guard lock(dxlMutex);
        recoveredFromFault = pollButtons();
        polledButtons = true;
    }

    const bool safetyEnabled = !m_useSafetySwitch || lastSafetySwitchOpt.value_or(false);

    if (polledButtons && m_useSafetySwitch && lastSafetySwitchOpt.has_value() && lastSafetySwitchOpt.value() != lastSafetySwitchState)
    {
        if (lastSafetySwitchOpt.value())
        {
            yCIWarning(XTR, id()) << "Safety switch: user is now holding the controller, buttons and trigger enabled";
        }
        else
        {
            yCIWarning(XTR, id()) << "Safety switch: user is no longer holding the controller, buttons and trigger disabled";
        }

        lastSafetySwitchState = lastSafetySwitchOpt.value();
    }

    bool torqueSwitchRequested = false;

    {
        std::lock_guard lock(buttonMutex);

        if (m_torqueSwitchId != TORQUE_SWITCH_DISABLED && safetyEnabled && !recoveredFromFault &&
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

        if (auto index = N_JOYPAD_AXES - 1; safetyEnabled)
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
