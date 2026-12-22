/**
 * @file state_machine.cpp
 * @brief Implementation of the system lifecycle state machine
 * 
 * @copyright Copyright 2025 Triton AI
 */

#include "state_machine.hpp"
#include <iostream>

namespace tritonai::gkc {

    GkcStateMachine::GkcStateMachine() : m_State(GkcLifecycle::UNINITIALIZED) {
        CommonChecks();
    }

    StateTransitionResult GkcStateMachine::Initialize() {
        if (m_State != GkcLifecycle::UNINITIALIZED) {
            return StateTransitionResult::FAILURE_INVALID_TRANSITION;
        }
        
        m_State = GkcLifecycle::INITIALIZING;
        const auto result = OnInitialize(m_State);
        
        switch (result) {
        case StateTransitionResult::SUCCESS:
            m_State = GkcLifecycle::INACTIVE;
            break;
        case StateTransitionResult::EMERGENCY_STOP:
            m_State = GkcLifecycle::EMERGENCY;
            break;
        default:
            m_State = GkcLifecycle::UNINITIALIZED;
            break;
        }
        
        CommonChecks();
        return result;
    }

    StateTransitionResult GkcStateMachine::Deactivate() {
        if (m_State != GkcLifecycle::ACTIVE) {
            return StateTransitionResult::FAILURE_INVALID_TRANSITION;
        }
        
        const auto result = OnDeactivate(m_State);
        
        switch (result) {
        case StateTransitionResult::SUCCESS:
            m_State = GkcLifecycle::INACTIVE;
            break;
        case StateTransitionResult::EMERGENCY_STOP:
            m_State = GkcLifecycle::EMERGENCY;
            break;
        default:
            m_State = GkcLifecycle::ACTIVE;
            break;
        }
        
        CommonChecks();
        return result;
    }

    StateTransitionResult GkcStateMachine::Activate() {
        if (m_State != GkcLifecycle::INACTIVE) {
            return StateTransitionResult::FAILURE_INVALID_TRANSITION;
        }
        
        const auto result = OnActivate(m_State);
        
        switch (result) {
        case StateTransitionResult::SUCCESS:
            m_State = GkcLifecycle::ACTIVE;
            break;
        case StateTransitionResult::EMERGENCY_STOP:
            m_State = GkcLifecycle::EMERGENCY;
            break;
        default:
            m_State = GkcLifecycle::INACTIVE;
            break;
        }
        
        CommonChecks();
        return result;
    }

    StateTransitionResult GkcStateMachine::EmergencyStop() {
        if (m_State == GkcLifecycle::UNINITIALIZED) {
            return StateTransitionResult::FAILURE_INVALID_TRANSITION;
        }
        
        if (m_State != GkcLifecycle::EMERGENCY) {
            m_State = GkcLifecycle::EMERGENCY;
            return EmergencyStop();
        }
        
        const auto result = OnEmergencyStop(m_State);
        
        switch (result) {
        case StateTransitionResult::SUCCESS:
            m_State = GkcLifecycle::INACTIVE;
            break;
        case StateTransitionResult::ERROR:
            NVIC_SystemReset();
        default:
            m_State = GkcLifecycle::EMERGENCY;
            break;
        }
        
        CommonChecks();
        return result;
    }

    StateTransitionResult GkcStateMachine::Reinitialize() {
        if (m_State != GkcLifecycle::UNINITIALIZED) {
            return StateTransitionResult::FAILURE_INVALID_TRANSITION;
        }
        
        m_State = GkcLifecycle::INITIALIZING;
        const auto result = OnReinitialize(m_State);
        
        switch (result) {
        case StateTransitionResult::SUCCESS:
            m_State = GkcLifecycle::INACTIVE;
            break;
        default:
            m_State = GkcLifecycle::UNINITIALIZED;
            break;
        }
        
        CommonChecks();
        return result;
    }

    GkcLifecycle GkcStateMachine::GetState() const { 
        return m_State; 
    }

    void GkcStateMachine::CommonChecks() {
        if (m_State == GkcLifecycle::ACTIVE)
            m_Led = 0;
        else
            m_Led = 1;
    }

} // namespace tritonai::gkc