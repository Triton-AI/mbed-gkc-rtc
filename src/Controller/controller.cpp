/**
 * @file controller.cpp
 * @brief Implementation of the main system controller
 * 
 * @copyright Copyright 2025 Triton AI
 */

#include "Controller/controller.hpp"
#include "config.h"
#include <chrono>
#include <iostream>

namespace tritonai::gkc {

    void Controller::UpdateLights() {
        auto now = chrono::steady_clock::now();
        auto elapsed = chrono::duration_cast<chrono::milliseconds>(now - m_LastLightToggle).count();

        // Flash at 1Hz (toggle every 500ms)
        if (elapsed >= 500) {
            m_LightState = !m_LightState;
            m_LastLightToggle = now;
        }

        // Turn off all lights first
        m_TowerLightRed = 0;
        m_TowerLightYellow = 0;
        m_TowerLightGreen = 0;

        // Emergency state takes precedence - flash red at 1Hz
        if (m_EmergencyActive) {
            m_TowerLightRed = m_LightState;
            return;
        }

        // If RC is not connected, flash yellow at 1Hz
        if (!m_RcConnected) {
            m_TowerLightYellow = m_LightState;
            return;
        }

#ifdef ENABLE_USB_PASSTHROUGH
        // Check for controller passthrough mode
        bool passthroughMode = (m_CurrentAutonomyMode == AUTONOMOUS && 
                                m_RcController.GetIndicatorState());

        // Check USB connection when in passthrough mode
        if (passthroughMode) {
            if (m_RcController.IsUSBConnected()) {
                // USB connected - solid orange for normal passthrough
                m_TowerLightRed = 1;
                m_TowerLightYellow = 1;
            } else {
                // USB not connected - flash orange to indicate issue
                m_TowerLightRed = m_LightState;
                m_TowerLightYellow = m_LightState;
            }
            return;
        }
#endif

        // If RC is connected, set lights based on autonomy mode
        switch (m_CurrentAutonomyMode) {
        case AUTONOMOUS:
            m_TowerLightGreen = 1; // Solid green for full autonomous
            break;
        case AUTONOMOUS_OVERRIDE:
            m_TowerLightYellow = 1; // Solid yellow for autonomous with override
            break;
        case MANUAL:
            m_TowerLightRed = 1; // Solid red for manual only
            break;
        default:
            m_TowerLightYellow = m_LightState; // Flash yellow for unknown state
            break;
        }
    }

    void Controller::AgxHeartbeat() {
        std::string state;
        std::string oldState;

        GkcStateMachine::Initialize();

        while(true) {
            auto loopStart = std::chrono::steady_clock::now();

            // Toggle LED and send heartbeat
            m_Led = !m_Led;

            // TODO: Add back heartback send functionality.
            this->IncCount();

            UpdateLights();

            // Log state changes
            switch(GetState()) {
            case GkcLifecycle::UNINITIALIZED:
                state = "Uninitialized";
                break;
            case GkcLifecycle::INITIALIZING:
                state = "Initializing";
                break;
            case GkcLifecycle::INACTIVE:
                state = "Inactive";
                break;
            case GkcLifecycle::ACTIVE:
                state = "Active";
                break;
            case GkcLifecycle::EMERGENCY:
                state = "Emergency";
                break;
            default:
                state = "Unknown";
                break;
            }

            if(state != oldState) {
                oldState = state;
                SendLog(Logger::Severity::WARNING, "Controller state: " + state);
            }

            // Calculate timing and sleep
            auto loopEnd = std::chrono::steady_clock::now();
            auto loopDuration = std::chrono::duration_cast<std::chrono::milliseconds>(loopEnd - loopStart);
            auto sleepTime = std::chrono::milliseconds(100) - loopDuration;
            if (sleepTime.count() > 0) {
                ThisThread::sleep_for(sleepTime);
            } else {
                if (loopDuration.count() > 110) {
                    SendLog(Logger::Severity::WARNING, 
                            "Heartbeat loop took " + std::to_string(loopDuration.count()) + "ms (>100ms target)");
                }
                ThisThread::sleep_for(std::chrono::milliseconds(1));
            }
        }
    }

    void Controller::OnRcDisconnect() {
        SendLog(Logger::Severity::INFO, "Controller heartbeat lost");
        m_RcConnected = false;

        if(GetState() != GkcLifecycle::ACTIVE) {
            SendLog(Logger::Severity::INFO, "Controller is not active, ignoring RC controller heartbeat lost");
            return;
        }

        SendLog(Logger::Severity::FATAL, "RC controller heartbeat lost");
        SetActuationValues(0.0, 0.0, EMERGENCY_BRAKE_PRESSURE); // Set the actuation values to stop the car
        EmergencyStop();
    }

    // Controller initialization
    Controller::Controller() :
        Watchable(DEFAULT_CONTROLLER_POLL_INTERVAL_MS, DEFAULT_CONTROLLER_POLL_LOST_TOLERANCE_MS, "Controller"),
        GkcStateMachine(),
        m_Severity(LOG_SEVERITY_THRESHOLD),
        m_Watchdog(DEFAULT_WD_INTERVAL_MS, DEFAULT_WD_MAX_INACTIVITY_MS, DEFAULT_WD_WAKEUP_INTERVAL_MS, this),
        m_SensorReader(this),
        m_Actuation(this),
        m_RcController(this),
        m_BrakePressureSensor(this),
        m_CanSensorProvider(this),
        m_RcHeartbeat(DEFAULT_RC_HEARTBEAT_INTERVAL_MS, DEFAULT_RC_HEARTBEAT_LOST_TOLERANCE_MS, "RCControllerHeartBeat")
    {
        Attach(callback(this, &Controller::WatchdogCallback));
        m_KeepAliveThread.start(callback(this, &Controller::AgxHeartbeat));
        m_SensorSendThread.start(callback(this, &Controller::SensorSendThreadImpl));

        // Add all objects to the watchlist
        m_Watchdog.AddToWatchlist(this);
        m_Watchdog.AddToWatchlist(&m_SensorReader);
        m_Watchdog.AddToWatchlist(&m_RcController);

        if(m_StopOnRcDisconnect) {
            m_RcHeartbeat.Attach(callback(this, &Controller::OnRcDisconnect));
            m_Watchdog.AddToWatchlist(&m_RcHeartbeat);
        }

        m_SensorReader.RegisterProvider(&m_BrakePressureSensor);
        m_SensorReader.RegisterProvider(&m_CanSensorProvider);

        SendLog(Logger::Severity::INFO, "Controller initialized");
    }

    void Controller::WatchdogCallback() {
        SendLog(Logger::Severity::FATAL, "Controller watchdog trigger");
        NVIC_SystemReset();
    }

    // ILogger API IMPLEMENTATION
    // TODO: SendLog partially implemented, complete the implementation
    void Controller::SendLog(const Logger::Severity& severity, const std::string& what) {
        if(severity == Logger::Severity::FATAL && m_Severity <= severity)
            std::cerr << "Fatal: " << what << std::endl;
        else if(severity == Logger::Severity::ERROR && m_Severity <= severity)
            std::cerr << "Error: " << what << std::endl;
        else if(severity == Logger::Severity::WARNING && m_Severity <= severity)
            std::cerr << "Warning: " << what << std::endl;
        else if(severity == Logger::Severity::INFO && m_Severity <= severity)
            std::cout << "Info: " << what << std::endl;
        else if(severity == Logger::Severity::DEBUG && m_Severity <= severity)
            std::cout << "Debug: " << what << std::endl;
    }

    // GkcStateMachine API IMPLEMENTATION
    // TODO: Implement on_initialize
    StateTransitionResult Controller::OnInitialize(const GkcLifecycle& lastState) {
        SendLog(Logger::Severity::INFO, "Controller initializing");
        m_Watchdog.Arm();
        SetActuationValues(0.0, 0.0, EMERGENCY_BRAKE_PRESSURE);

        return StateTransitionResult::SUCCESS;
    }

    // TODO: Implement on_deactivate
    StateTransitionResult Controller::OnDeactivate(const GkcLifecycle& lastState) {
        SendLog(Logger::Severity::INFO, "Controller deactivating");
        m_ThrottleVescDisable = 1;
        m_SteeringVescDisable = 1;
        return StateTransitionResult::SUCCESS;
    }

    // TODO: Implement on_activate
    StateTransitionResult Controller::OnActivate(const GkcLifecycle& lastState) {
        SendLog(Logger::Severity::INFO, "Controller activating");
        m_ThrottleVescDisable = 0;
        m_SteeringVescDisable = 0;
        return StateTransitionResult::SUCCESS;
    }

    // TODO: Implement on_emergency_stop
    StateTransitionResult Controller::OnEmergencyStop(const GkcLifecycle& lastState) {
        SendLog(Logger::Severity::INFO, "Controller emergency stopping");
        SetActuationValues(0.0, 0.0, EMERGENCY_BRAKE_PRESSURE);
        m_ThrottleVescDisable = 1;
        m_SteeringVescDisable = 1;
        m_EmergencyActive = true;
        return StateTransitionResult::SUCCESS;
    }

    // TODO: Implement on_reinitialize
    StateTransitionResult Controller::OnReinitialize(const GkcLifecycle& lastState) {
        SendLog(Logger::Severity::INFO, "Controller reinitializing");
        SetActuationValues(0.0, 0.0, EMERGENCY_BRAKE_PRESSURE);
        m_ThrottleVescDisable = 0;
        m_SteeringVescDisable = 0;
        m_EmergencyActive = false;

        return StateTransitionResult::SUCCESS;
    }

    void Controller::SetActuationValues(float throttle, float steering, float brake) {
        if(GetState() != GkcLifecycle::ACTIVE) {
            SendLog(Logger::Severity::INFO, "Controller is not active, ignoring SetActuationValues");
            m_Actuation.FullRelRevCurrentBrake();
            m_Actuation.SetBrakeCmd(brake);
            m_Actuation.SetSteeringCmd(0.0);
            return;
        }

        m_Actuation.SetSteeringCmd(steering);
        m_Actuation.SetThrottleCmd(throttle);
        m_Actuation.SetBrakeCmd(brake);
    }

    void Controller::SensorSendThreadImpl() {
        SendLog(Logger::Severity::INFO, "Sensor send thread started with " + 
                std::to_string(SEND_SENSOR_INTERVAL_MS) + "ms interval");

        while(true) {
            // TODO: Add back sensor packet sending functionality.

            ThisThread::sleep_for(std::chrono::milliseconds(SEND_SENSOR_INTERVAL_MS));
        }
    }

} // namespace tritonai::gkc