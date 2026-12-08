/*
* MotionLogger.cpp
* Copyright (c) 2026, ZHAW
* All rights reserved.
*
* Author: Thomas Jetter (jettetho)
*/

#include "MotionLogger.h"


/**
 * Constructor.
 * Initializes the logger, its buffer and status flags,
 * then starts the background logging thread.
 */
MotionLogger::MotionLogger() :
    Thread("MotionLogger", 2048, Thread::MIN_PRIORITY),
    writeIndex_(0),
    readIndex_(0),
    count_(0),
    startRequested_(false),
    stopRequested_(false),
    acceptingSamples_(false),
    file_(nullptr) {

    start();
}

/**
 * Destructor.
 * Releases the logger resources and ensures proper thread shutdown.
 */
MotionLogger::~MotionLogger() {}

/**
 * Starts a new logging session.
 * Resets the buffer, records the start time and enables sample collection.
 * Requests the background thread to open a new CSV file.
 */
void MotionLogger::beginLogging() {

    std::lock_guard lk(mutex_);

    writeIndex_ = 0;
    readIndex_ = 0;
    count_ = 0;

    startRequested_ = true;
    stopRequested_ = false;
    acceptingSamples_ = true;

}

/**
 * Adds a new sample to the circular buffer.
 * Rejects samples if logging is inactive, the logging duration
 * has expired or the buffer is full.
 */
void MotionLogger::addSample(const LogData& data) {

    std::lock_guard lk(mutex_);

    if (!acceptingSamples_) return;

    // logging only a specific timeduration
    if (data.timeMs >= LOG_DURATION) {
        acceptingSamples_ = false;
        stopRequested_ = true;
        return;
    }

    // Avoid buffer overflow
    if (count_ >= BUFFER_SIZE) return;

    buffer_[writeIndex_] = data;

    writeIndex_ = (writeIndex_ + 1) % BUFFER_SIZE;
    count_++;
}

/**
 * Stops accepting new samples and requests the background thread
 * to finish writing the remaining buffered samples.
 */
void MotionLogger::endLogging() {

    std::lock_guard lk(mutex_);

    acceptingSamples_ = false;
    stopRequested_ = true;
}

/**
 * Background thread responsible for writing buffered samples
 * to a CSV file.
 *
 * Handles file creation, sample processing, file flushing
 * and file closing.
 */
void MotionLogger::run() {

    while (true) {

        // Handle start request
        bool startFile = false;

        {
            std::lock_guard lk(mutex_);

            if (startRequested_) {
                startRequested_ = false;
                startFile = true;
            }
        }

        if (startFile) {

            if (file_ != nullptr) {
                fclose(file_);
                file_ = nullptr;
            }

            file_ = fopen("logs/motion_log.csv", "w");


            if (file_ == nullptr) {

                perror("MotionLogger: fopen failed");

            } else {

                fprintf(file_,
                    "Time_s,"
                    "Position_1,Position_2,Position_3,"
                    "Desired_1,Desired_2,Desired_3,"
                    "Velocity_1,Velocity_2,Velocity_3,"
                    "Torque_1,Torque_2,Torque_3,"
                    "Temperature_1,Temperature_2,Temperature_3\n");
            }
        }

        // Write all available samples
        LogData data;
        bool hasData = false;

        do {

            hasData = false;

            {
                std::lock_guard lk(mutex_);

                if (count_ > 0) {

                    data = buffer_[readIndex_];

                    readIndex_ = (readIndex_ + 1) % BUFFER_SIZE;
                    count_--;

                    hasData = true;
                }
            }

            if (hasData && file_ != nullptr) {

                fprintf(file_,
                    "%.3f,"
                    "%.6f,%.6f,%.6f,"
                    "%.6f,%.6f,%.6f,"
                    "%.4f,%.4f,%.4f,"
                    "%.4f,%.4f,%.4f,"
                    "%.2f,%.2f,%.2f\n",
                    

                    data.timeMs / 1000.0f,

                    data.position[0],
                    data.position[1],
                    data.position[2],

                    data.desired[0],
                    data.desired[1],
                    data.desired[2],

                    data.velocity[0],
                    data.velocity[1],
                    data.velocity[2],

                    data.torque[0],
                    data.torque[1],
                    data.torque[2],

                    data.temperature[0],
                    data.temperature[1],
                    data.temperature[2]
                );
            }

        } while (hasData);

        // Handle stop request after buffer is empty
        bool shouldStop = false;

        {
            std::lock_guard lk(mutex_);

            if (stopRequested_ && count_ == 0) {
                stopRequested_ = false;
                shouldStop = true;
            }
        }

        if (shouldStop && file_ != nullptr) {

            fflush(file_);
            fclose(file_);
            file_ = nullptr;
        }

        if (file_ != nullptr) {
            fflush(file_);
        }

        sleep(PERIOD);
    }
}
