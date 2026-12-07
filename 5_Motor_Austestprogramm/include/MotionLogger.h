/*
* MotionLogger.h
* Copyright (c) 2026, ZHAW
* All rights reserved.
*
*/

#pragma once

#include "Thread.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <cstdlib>

class MotionLogger : public Thread {

public:

    static constexpr size_t NUMBER_OF_ARMS = 3;

    struct LogData {
        uint32_t timeMs;
        std::array<float, NUMBER_OF_ARMS> position;
        std::array<float, NUMBER_OF_ARMS> desired;
        std::array<float, NUMBER_OF_ARMS> velocity;
        std::array<float, NUMBER_OF_ARMS> torque;
        std::array<float, NUMBER_OF_ARMS> temperature;


    };

    MotionLogger();
    virtual ~MotionLogger();

    void beginLogging();
    void addSample(const LogData& data);
    void endLogging();

protected:

    void run() override;

private:

    static constexpr uint32_t LOG_DURATION = 10000;      // [ms]
    static constexpr size_t BUFFER_SIZE = 2048;
    static const int32_t    PERIOD = 1;                // [ms]

    std::array<LogData, BUFFER_SIZE> buffer_;

    size_t writeIndex_;
    size_t readIndex_;
    size_t count_;

    bool startRequested_;
    bool stopRequested_;
    bool acceptingSamples_;

    std::mutex mutex_;

    FILE* file_;

};