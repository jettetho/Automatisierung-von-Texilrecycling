/*
* StateMachine.h
* Copyright (c) 2026, ZHAW
* All rights reserved.
*
*/

#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>
#include "Thread.h"
#include "Motion.h"
#include "CubeMarsAxis.h"
#include "MotionLogger.h"


/**
 * The <code>StateMachine</code> class controls the three arms of a delta robot.
 * It enables and homes the CubeMars motors, holds them in position when the robot
 * is on, and streams position setpoints (servo position mode) while moving the joints.
 */
class StateMachine : public Thread {

    public:

        static const int16_t    STATE_OFF = 0;               // states of the state machine
        static const int16_t    STATE_ENABLING = 1;          // enable all motors and wait until they are active
        static const int16_t    STATE_HOMING = 2;            // home the axes, for now the current position is taken as home
        static const int16_t    STATE_ON = 3;                // robot is on, the arms hold their position
        static const int16_t    STATE_MOVE_JOINTS = 4;       // the joints follow a sine motion around the home position
        static const int16_t    STATE_DISABLING = 5;         // disable all motors
        static const int16_t    STATE_ERROR = 6;             // fault state, motors disabled

        static const size_t     NUMBER_OF_ARMS = 3;

        // joint limits and motion profile of the arms, placeholders: adjust to the real robot
        static constexpr float  MIN_ANGLE = -6.84f;              // [rad]
        static constexpr float  MAX_ANGLE = 6.84f;               // [rad]
        static constexpr float  MIN_VELOCITY = -60.0f;           // [rad/s]
        static constexpr float  MAX_VELOCITY = 60.0f;            // [rad/s]
        static constexpr float  MIN_TORQUE = -12.0f;              // [Nm]
        static constexpr float  MAX_TORQUE = 12.0f;              // [Nm]
        static constexpr float  PROFILE_VELOCITY = 1.0f;        // [rad/s]
        static constexpr float  PROFILE_ACCELERATION = 5.0f;    // [rad/s²]
        static constexpr float  PROFILE_DECELERATION = 5.0f;    // [rad/s²]

        // sine motion of STATE_MOVE_JOINTS around the home position
        static constexpr float  SINE_AMPLITUDE = 1.0f; //1.2f; //1.0f;         // [rad]
        static constexpr float  SINE_FREQUENCY = 3.0f; //0.25f; //4.0f;         // [Hz]

                    StateMachine(std::array<CubeMarsAxis*, NUMBER_OF_ARMS> axes);
        virtual     ~StateMachine();
        void        setState(int16_t state);
        int16_t     getState() const;
        const char* getStateName() const;
        std::string getLastErrorReason() const;
        void        switchOn();
        void        switchOff();
        void        moveJoints();
        void        reset();

        void                                setTargetAngles(const std::array<float, NUMBER_OF_ARMS>& angles);
        std::array<float, NUMBER_OF_ARMS>   getTargetAngles() const;
        std::array<float, NUMBER_OF_ARMS>   getDesiredAngles() const;
        std::array<float, NUMBER_OF_ARMS>   getHomeAngles() const;

    private:

        static const size_t     STACK_SIZE = 8*1024*1024;
        static const int32_t    PRIORITY;
        static const int32_t    PERIOD = 1;                // [ms]
        static const int32_t    ENABLE_SETTLE_TIME = 200;   // time all axes must be active before homing, in [ms]
        static const int32_t    ENABLE_TIMEOUT = 2000;      // [ms]
        static const int32_t    DISABLE_TIMEOUT = 1000;     // [ms]

        std::array<CubeMarsAxis*, NUMBER_OF_ARMS>   axes_;
        std::array<Motion, NUMBER_OF_ARMS>          desired_;
        std::array<float, NUMBER_OF_ARMS>           target_;
        std::array<float, NUMBER_OF_ARMS>           home_;
        std::array<float, NUMBER_OF_ARMS>           velocity_;
        std::array<float, NUMBER_OF_ARMS>           acceleration_;
        std::array<float, NUMBER_OF_ARMS>           torque_;
        mutable std::mutex                          mtx_;

        std::atomic<int16_t>    state_;
        std::atomic<int16_t>    stateDemand_;
        std::atomic<bool>       resetRequested_;
        int32_t                 stateTime_;                 // time spent in the current state, in [ms]
        int32_t                 activeTime_;                // time all axes have been active while enabling, in [ms]
        std::string             lastErrorReason_;

        void            run();
        void            setStateInternal(int16_t state);
        bool            allAxesAlive() const;
        bool            anyAxisFault() const;
        bool            allAxesActive() const;
        bool            allAxesDisabled() const;
        void            holdAxes();
        void            disableAxes();
        void            sendDesiredAngles();
        void            enterError(int16_t fromState, const std::string& reason);

        // Logger
        MotionLogger logger_; // Logger
        std::chrono::steady_clock::time_point loggingStartTime_;

        // Chirp measurement y / n
        //#define CHIRP
        //#define LINEAR
        #define LOGARITHMIC

        // Chirpparameter
        static constexpr float STARTFREQUENCY = 0.01f; //[Hz]
        static constexpr float ENDFREQUENCY = 50.0f; //[Hz]
        static constexpr float MEASURETIME = 100;  //[Seconds]

        
        // Trajektorie
        std::vector<float> trajectory_;
        size_t trajectoryIndex_ = 0;

        bool loadTrajectory(const std::string& filename);

        #define TRAJECTORY
        static constexpr size_t TRAJECTORY_ARM = 0;
};
