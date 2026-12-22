/**
 * @file logger.hpp
 * @brief Logger interface for the system
 * 
 * @copyright Copyright 2025 Triton AI
 */

#pragma once

#include <string>

namespace tritonai::gkc {
    namespace Logger {
        enum Severity {
            FATAL = 0,
            ERROR = 1,
            WARNING = 2,
            INFO = 3,
            DEBUG = 4
        };
    }

    /**
     * @brief Logger interface
     * Abstract class for logger, allowing one to implement different loggers
     * of different severities and destinations.
     */
    class ILogger {
    public:
        ILogger() {}
        
        /**
         * @brief Sends a log packet with the given severity and message
         */
        virtual void SendLog(const Logger::Severity& severity,
                             const std::string& what) = 0;
    };

} // namespace tritonai::gkc