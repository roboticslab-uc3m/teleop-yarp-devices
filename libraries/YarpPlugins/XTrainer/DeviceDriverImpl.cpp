// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "XTrainer.hpp"

#include <cmath> // std::exp, M_PI

#include <algorithm> // std::find
#include <unordered_set>

#include <yarp/os/LogStream.h>
#include <yarp/os/Property.h>
#include <yarp/os/ResourceFinder.h>

#include "LogComponent.hpp"

// ------------------- DeviceDriver Related ------------------------------------

bool XTrainer::open(yarp::os::Searchable & config)
{
    if (yarp::dev::DeviceDriver::id() == "XTrainer")
    {
        // avoid verbose log if using default ID (i.e., if not invoked via yarprobotinterface)
        yarp::dev::DeviceDriver::setId("");
    }

    if (!parseParams(config))
    {
        yCIError(XTR, id()) << "Could not parse parameters";
        return false;
    }

    if (m_port.empty())
    {
        yCIError(XTR, id()) << "Invalid empty serial port";
        return false;
    }

    if (m_baudrate <= 0)
    {
        yCIError(XTR, id()) << "Invalid baudrate:" << m_baudrate;
        return false;
    }

    if (m_motorIds.size() != N_JOYPAD_AXES)
    {
        yCIError(XTR, id()) << "Invalid number of motor IDs, expected" << N_JOYPAD_AXES << "but got" << m_motorIds.size();
        return false;
    }

    if (std::unordered_set(m_motorIds.begin(), m_motorIds.end()).size() != m_motorIds.size())
    {
        yCIError(XTR, id()) << "Duplicate motor IDs found in the list";
        return false;
    }

    for (const auto & motorId : m_motorIds)
    {
        if (motorId <= 0)
        {
            yCIError(XTR, id()) << "Invalid motor ID in the list:" << motorId;
            return false;
        }
    }

    if (m_extraId < 0 && m_extraId != EXTRA_MOTOR_NOT_USED)
    {
        yCIError(XTR, id()) << "Invalid extra motor ID:" << m_extraId;
        return false;
    }
    else if (m_extraId != EXTRA_MOTOR_NOT_USED && std::find(m_motorIds.begin(), m_motorIds.end(), m_extraId) != m_motorIds.end())
    {
        yCIError(XTR, id()) << "Extra motor ID" << m_extraId << "is already in the list of motor IDs";
        return false;
    }

    if (m_offsets.size() != N_JOYPAD_AXES)
    {
        yCIError(XTR, id()) << "Invalid number of offsets, expected" << N_JOYPAD_AXES << "but got" << m_offsets.size();
        return false;
    }

    if (m_mins.size() != N_JOYPAD_AXES)
    {
        yCIError(XTR, id()) << "Invalid number of minimum positions, expected" << N_JOYPAD_AXES << "but got" << m_mins.size();
        return false;
    }

    if (m_maxs.size() != N_JOYPAD_AXES)
    {
        yCIError(XTR, id()) << "Invalid number of maximum positions, expected" << N_JOYPAD_AXES << "but got" << m_maxs.size();
        return false;
    }

    for (auto i = 0; i < N_JOYPAD_AXES; i++)
    {
        if (m_mins[i] > m_maxs[i])
        {
            yCIError(XTR, id()) << "Invalid min/max range for motor" << i << "because" << m_mins[i] << "(min) >" << m_maxs[i] << "(max)";
            return false;
        }
    }

    if (m_period <= 0.0)
    {
        yCIError(XTR, id()) << "Invalid period:" << m_period;
        return false;
    }

    if (m_cutoffFrequency < 0.0)
    {
        yCIError(XTR, id()) << "Invalid cutoff frequency:" << m_cutoffFrequency;
        return false;
    }

    if (m_deadzoneDuty < 0.0 || m_deadzoneDuty > 1.0)
    {
        yCIError(XTR, id()) << "Invalid deadzone ratio:" << m_deadzoneDuty;
        return false;
    }

    if (m_velSmoothFactor <= 0.0)
    {
        yCIError(XTR, id()) << "Invalid velocity smoothing factor:" << m_velSmoothFactor;
        return false;
    }

    if (m_torqueSwitchId > -1 && m_torqueSwitchId < N_JOYPAD_BUTTONS)
    {
        yCIInfo(XTR, id()) << "Using button with ID" << m_torqueSwitchId << "as torque switch";
    }
    else
    {
        m_torqueSwitchId = TORQUE_SWITCH_DISABLED;
    }

    if (m_useSafetySwitch)
    {
        yCIInfo(XTR, id()) << "Using safety switch, the user must hold the controller to enable both buttons and the trigger";
    }

    try
    {
        connector = std::make_unique<dynamixel::Connector>(m_port, m_baudrate);
    }
    catch (const dynamixel::DxlRuntimeError & e)
    {
        yCIError(XTR, id()) << "Failed to create connector:" << e.what();
        return false;
    }

    if (auto result = connector->broadcastPing(); result.isSuccess())
    {
        yCIInfo(XTR, id()) << "Broadcast ping successful, got IDs:" << result.value();
    }
    else
    {
        yCIError(XTR, id()) << "Broadcast ping failed:" << dynamixel::getErrorMessage(result.error());
        return false;
    }

    syncRead = std::make_unique<dynamixel::GroupFastSyncRead>(
        connector->getPortHandler(),
        connector->getPacketHandler(),
        124, // "Present PWM"
        22); // 144 ("Present Input Voltage") + 2 (size) - 124

    for (const auto & id : m_motorIds)
    {
        motors.push_back(connector->createMotor(id));
        syncRead->addParam(id);
    }

    if (m_extraId != EXTRA_MOTOR_NOT_USED)
    {
        yCIInfo(XTR, id()) << "Using extra motor with ID" << m_extraId;
        motors.push_back(connector->createMotor(m_extraId)); // new size: N_JOYPAD_AXES + 1
    }

    yarp::os::ResourceFinder rf;

    for (const auto & motor : motors)
    {
        auto motorId = motor->getID();
        auto modelNumber = motor->getModelNumber();
        auto modelName = motor->getModelName();

        yCIInfo(XTR, id()) << "Got motor ID" << motorId << "with model number" << modelNumber << "and model name" << modelName;

        auto path = rf.findFileByName("robots/xtrainer/motors/" + std::to_string(modelNumber) + ".ini");

        yarp::os::Property motorConfig;

        if (path.empty() || !motorConfig.fromConfigFile(path))
        {
            yCIError(XTR, id()) << "Motor configuration file not found for model number" << modelNumber;
            return false;
        }

        yCIDebug(XTR, id()) << "Configuration:" << motorConfig.toString();

        if (auto encoderPulsesMotor = motorConfig.find("encoderPulses").asInt32(); encoderPulsesMotor <= 0)
        {
            yCIError(XTR, id()) << "Invalid encoder pulses for motor ID" << motorId;
            return false;
        }
        else
        {
            encoderPulses.push_back(encoderPulsesMotor);
        }

        if (auto samplingPeriod = motorConfig.find("samplingPeriod").asFloat64(); samplingPeriod <= 0.0)
        {
            yCIError(XTR, id()) << "Invalid sampling period for motor ID" << motorId;
            return false;
        }
        else
        {
            samplingPeriods.push_back(samplingPeriod);
        }

        if (auto loadFrictionCoeff = motorConfig.find("loadFrictionCoeff").asFloat64(); loadFrictionCoeff < 0.0 || loadFrictionCoeff >= 1.0)
        {
            yCIError(XTR, id()) << "Invalid load friction coefficient for motor ID" << motorId;
            return false;
        }
        else
        {
            loadFrictionCoeffs.push_back(loadFrictionCoeff);
        }

        double nominalVoltage = 0.0;

        if (nominalVoltage = motorConfig.find("nominalVoltage").asFloat64(); nominalVoltage <= 0.0)
        {
            yCIError(XTR, id()) << "Invalid nominal voltage for motor ID" << motorId;
            return false;
        }

        double stallTorque = 0.0;

        if (stallTorque = motorConfig.find("stallTorque").asFloat64(); stallTorque <= 0.0)
        {
            yCIError(XTR, id()) << "Invalid stall torque for motor ID" << motorId;
            return false;
        }

        int noLoadSpeed = 0; // [rpm]

        if (noLoadSpeed = motorConfig.find("noLoadSpeedRPM").asInt32(); noLoadSpeed <= 0)
        {
            yCIError(XTR, id()) << "Invalid no-load speed for motor ID" << motorId;
            return false;
        }

        double viscousGain = 0.0;

        if (viscousGain = motorConfig.find("viscousGain").asFloat64(); viscousGain < 0.0)
        {
            yCIError(XTR, id()) << "Invalid viscous gain for motor ID" << motorId;
            return false;
        }

        if (auto result = connector->read1ByteData(motorId, 10); !result.isSuccess())
        {
            yCIError(XTR, id()) << "Failed to read drive mode from motor ID" << motorId
                                << "with error:" << dynamixel::getErrorMessage(result.error());
            return false;
        }
        else
        {
            directions.push_back((result.value() & 0b00000001) ? direction::REVERSED : direction::NORMAL);
        }

        if (auto result = motor->getPWMLimit(); !result.isSuccess())
        {
            yCIError(XTR, id()) << "Failed to get PWM limit for motor ID" << motor->getID()
                                << "with error:" << dynamixel::getErrorMessage(result.error());
            return false;
        }
        else
        {
            pwmFullScales.push_back(result.value());
        }

        if (auto result = connector->read2ByteData(motorId, 34); !result.isSuccess())
        {
            yCIError(XTR, id()) << "Failed to get minimum voltage limit for motor ID" << motor->getID()
                                << "with error:" << dynamixel::getErrorMessage(result.error());
            return false;
        }
        else
        {
            minVoltageLimits.push_back(result.value() * 0.1);
        }

        if (auto result = connector->read2ByteData(motorId, 32); !result.isSuccess())
        {
            yCIError(XTR, id()) << "Failed to get maximum voltage limit for motor ID" << motor->getID()
                                << "with error:" << dynamixel::getErrorMessage(result.error());
            return false;
        }
        else
        {
            maxVoltageLimits.push_back(result.value() * 0.1);
        }

        yarp::dev::MotorTorqueParameters params;
        params.bemf = nominalVoltage / (noLoadSpeed * 6.0); // convert rpm to deg/s
        params.bemf_scale = 1.0;
        params.ktau = nominalVoltage / stallTorque;
        params.ktau_scale = 1.0;
        params.viscousPos = viscousGain;
        params.viscousNeg = params.viscousPos;
        params.coulombPos = m_deadzoneDuty * stallTorque;
        params.coulombNeg = params.coulombPos;
        params.velocityThres = m_velSmoothFactor / (encoderPulses.back() * samplingPeriods.back() / 360.0);

        motorParams.push_back(params);
    }

    if (m_extraId != EXTRA_MOTOR_NOT_USED)
    {
        int dualMotorMain, dualMotorSecondary;

        if (auto result = motors[DUAL_MOTOR_AXIS_IDX]->getPresentPosition(); !result.isSuccess())
        {
            yCIError(XTR, id()) << "Failed to get present position for dual motor main axis:" << dynamixel::getErrorMessage(result.error());
            return false;
        }
        else
        {
            dualMotorMain = result.value();
        }

        if (auto result = motors[EXTRA_MOTOR_IDX]->getPresentPosition(); !result.isSuccess())
        {
            yCIError(XTR, id()) << "Failed to get present position for dual motor secondary axis:" << dynamixel::getErrorMessage(result.error());
            return false;
        }
        else
        {
            dualMotorSecondary = result.value();
        }

        // difference between the main and secondary motor positions, converted to degrees
        dualMotorOffset = 0.5 * (dualMotorMain + dualMotorSecondary) / (encoderPulses[DUAL_MOTOR_AXIS_IDX] / 360.0);

        // adjusted for dual motor configuration to correctly convert between joint torque and (single) motor PWM
        motorParams[DUAL_MOTOR_AXIS_IDX].ktau /= 2.0;
        motorParams[DUAL_MOTOR_AXIS_IDX].coulombNeg = motorParams[DUAL_MOTOR_AXIS_IDX].coulombPos *= 2.0;
        motorParams[DUAL_MOTOR_AXIS_IDX].viscousNeg = motorParams[DUAL_MOTOR_AXIS_IDX].viscousPos *= 2.0;
    }

    // m_cutoffFrequency = 0.0 -> low-pass filter disabled -> emaAlpha = 1.0
    emaAlpha = (m_cutoffFrequency != 0.0) ? (1.0 - std::exp(-2.0 * M_PI * m_cutoffFrequency * m_period)) : 1.0;
    yCIInfo(XTR, id()) << "EMA alpha set to (velocity filter):" << emaAlpha;

    lastJointPositions.resize(N_JOYPAD_AXES); // one additional motor for the trigger
    lastJointVelocities.resize(N_CBOARD_AXES);
    lastJointAccelerations.resize(N_CBOARD_AXES);
    lastJointDutyRatios.resize(N_CBOARD_AXES);
    lastJointInputVoltages.resize(N_CBOARD_AXES);
    lastButtonStates.resize(N_JOYPAD_BUTTONS);

    jointPositionsBuffer.resize(N_JOYPAD_AXES);
    jointVelocitiesBuffer.resize(N_JOYPAD_AXES);
    jointDutyCyclesBuffer.resize(N_JOYPAD_AXES);
    jointInputVoltageBuffer.resize(N_JOYPAD_AXES);
    buttonStatesBuffer.resize(N_JOYPAD_BUTTONS);

    refPositions.resize(N_CBOARD_AXES);
    refVelocities.resize(N_CBOARD_AXES);
    refTorques.resize(N_CBOARD_AXES);

    if (!yarp::os::PeriodicThread::setPeriod(m_period) || !yarp::os::PeriodicThread::start())
    {
        yCIError(XTR, id()) << "Failed to start periodic thread with period:" << m_period;
        return false;
    }

    return true;
}

// -----------------------------------------------------------------------------

bool XTrainer::close()
{
    if (yarp::os::PeriodicThread::isRunning())
    {
        yarp::os::PeriodicThread::stop();
    }

    if (syncRead)
    {
        syncRead.reset();
    }

    if (connector)
    {
        connector->closePort();
        connector.reset();
    }

    return true;
}

// -----------------------------------------------------------------------------
