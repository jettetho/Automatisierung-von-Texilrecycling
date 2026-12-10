/*
* StateMachine.cpp
* Copyright (c) 2026, ZHAW
* All rights reserved.
*
* Author: Lukas Stüssi (stki), Thomas Jetter (jettetho)
*/

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <filesystem>
#include "StateMachine.h"
#include "CubeMarsAxis.h"
#include <cctype>
#include <cstdlib>


const int32_t StateMachine::PRIORITY = Thread::MIN_PRIORITY; // priority level of private thread

namespace {

const char* stateName(int16_t state) {

    switch (state) {

        case StateMachine::STATE_OFF:           return "STATE_OFF";
        case StateMachine::STATE_ENABLING:      return "STATE_ENABLING";
        case StateMachine::STATE_HOMING:        return "STATE_HOMING";
        case StateMachine::STATE_ON:            return "STATE_ON";
        case StateMachine::STATE_MOVE_JOINTS:   return "STATE_MOVE_JOINTS";
        case StateMachine::STATE_DISABLING:     return "STATE_DISABLING";
        case StateMachine::STATE_ERROR:         return "STATE_ERROR";
        default:                                return "UNKNOWN";
    }
}

}

/**
 * Creates a state machine object, initializes local values and starts the
 * handler thread. The state machine starts in STATE_OFF.
 * @param axes the CubeMars axes of the three delta arms, unused arms may be <code>nullptr</code>.
 */
StateMachine::StateMachine(std::array<CubeMarsAxis*, NUMBER_OF_ARMS> axes) :
        Thread("StateMachine", STACK_SIZE, PRIORITY),
        axes_(axes) {

    // initialize local variables

    for (auto& motion : desired_) {

        motion.set(0.0, 0.0f, 0.0f);
        motion.setLimits(PROFILE_VELOCITY, PROFILE_ACCELERATION, PROFILE_DECELERATION);
    }
    target_.fill(0.0f);
    home_.fill(0.0f);

    state_ = STATE_OFF;
    stateDemand_ = STATE_OFF;
    resetRequested_ = false;
    stateTime_ = 0;
    activeTime_ = 0;

    if (!loadTrajectory("logs/trajectory.csv")) {
        std::fprintf(stderr, "Trajectory konnte nicht geladen werden!\n");
    }

    // start handler
    start();
}

/**
* Deletes the <code>StateMachine</code> object and releases all allocated resources.
*/
StateMachine::~StateMachine() {}

/**
* Set the desired state, i.e. STATE_OFF, STATE_ON or STATE_MOVE_JOINTS.
*/
void StateMachine::setState(int16_t state) {

    stateDemand_ = state;
}

/**
* Get the current state.
*/
int16_t StateMachine::getState() const {

    return state_;
}

/**
* Get the current state's name, e.g. for a status display.
*/
const char* StateMachine::getStateName() const {

    return stateName(state_);
}

/**
* Returns a description of which check sent the state machine into STATE_ERROR,
* e.g. "STATE_ON: motor comms fault", for a status display. Empty until the first fault.
*/
std::string StateMachine::getLastErrorReason() const {

    std::lock_guard lk(mtx_);
    return lastErrorReason_;
}

/**
* Enables and homes the motors and brings the robot into STATE_ON.
* While moving the joints, this stops the motion and returns the arms to the home position.
*/
void StateMachine::switchOn() {

    stateDemand_ = STATE_ON;
}

/**
* Disables all motors and returns to STATE_OFF.
*/
void StateMachine::switchOff() {

    stateDemand_ = STATE_OFF;
}

/**
* Starts the sine motion of the joints. If the robot is off, it is switched on first.
*/
void StateMachine::moveJoints() {

    stateDemand_ = STATE_MOVE_JOINTS;
}

/**
* Clears an error condition and returns to STATE_OFF.
*/
void StateMachine::reset() {

    stateDemand_ = STATE_OFF;
    resetRequested_ = true;
}

/**
* Set the target angles of the arms. The arms move there with the motion profile while in STATE_ON.
* @param angles the target angles in [rad], each clamped to [MIN_ANGLE, MAX_ANGLE].
*/
void StateMachine::setTargetAngles(const std::array<float, NUMBER_OF_ARMS>& angles) {

    std::lock_guard lk(mtx_);
    for (size_t i = 0; i < NUMBER_OF_ARMS; i++) target_[i] = std::clamp(angles[i], MIN_ANGLE, MAX_ANGLE);
}

/**
* Get the target angles of the arms.
* @return the target angles in [rad].
*/
std::array<float, StateMachine::NUMBER_OF_ARMS> StateMachine::getTargetAngles() const {

    std::lock_guard lk(mtx_);
    return target_;
}

/**
* Get the profiled angles which are currently sent to the arms.
* @return the desired angles in [rad].
*/
std::array<float, StateMachine::NUMBER_OF_ARMS> StateMachine::getDesiredAngles() const {

    std::lock_guard lk(mtx_);
    std::array<float, NUMBER_OF_ARMS> angles;
    for (size_t i = 0; i < NUMBER_OF_ARMS; i++) angles[i] = static_cast<float>(desired_[i].position);
    return angles;
}

/**
* Get the home angles of the arms, recorded in STATE_HOMING.
* @return the home angles in [rad].
*/
std::array<float, StateMachine::NUMBER_OF_ARMS> StateMachine::getHomeAngles() const {

    std::lock_guard lk(mtx_);
    return home_;
}

/**
* Changes the state and restarts the time spent in the state.
*/
void StateMachine::setStateInternal(int16_t state) {

    state_ = state;
    stateTime_ = 0;
}

/**
* Checks the CAN feedback watchdog (isAlive(), 500ms freshness) on every axis.
*/
bool StateMachine::allAxesAlive() const {

    for (auto* ax : axes_) if (ax && !ax->isAlive()) return false;

    return true;
}

/**
* Checks if any axis reports a fault in its status frame.
*/
bool StateMachine::anyAxisFault() const {

    for (auto* ax : axes_) if (ax && (ax->getFault() != cubemars::Fault::None)) return true;

    return false;
}

/**
* Checks if every axis is alive, enabled and free of faults.
*/
bool StateMachine::allAxesActive() const {

    for (auto* ax : axes_) if (ax && (!ax->isAlive() || ax->isDisabled() || (ax->getFault() != cubemars::Fault::None))) return false;

    return true;
}

/**
* Checks if every axis acknowledged the disable command.
*/
bool StateMachine::allAxesDisabled() const {

    for (auto* ax : axes_) if (ax && !ax->isDisabled()) return false;

    return true;
}

/**
* Enables every axis in servo position mode at its actual position.
*/
void StateMachine::holdAxes() {

    for (auto* ax : axes_) if (ax) ax->setPosition(ax->getPosition());
}

/**
* Sends the disable command to every axis.
*/
void StateMachine::disableAxes() {

    for (auto* ax : axes_) if (ax) ax->disable();
}

/**
* Moves the profile of every arm one period towards its target angle and sends
* the resulting setpoint in servo position mode.
*/
void StateMachine::sendDesiredAngles() {

    std::array<float, NUMBER_OF_ARMS> angles;
    {
        std::lock_guard lk(mtx_);
        for (size_t i = 0; i < NUMBER_OF_ARMS; i++) {

            desired_[i].incrementToPosition(target_[i], static_cast<float>(PERIOD)/1000.0f);
            angles[i] = static_cast<float>(desired_[i].position);
        }
    }

    for (size_t i = 0; i < NUMBER_OF_ARMS; i++) if (axes_[i]) axes_[i]->setPosition(angles[i]);
}

/**
* Records why the state machine is about to fault, prints it, disables the axes
* and moves the FSM into STATE_ERROR.
* @param fromState the state the fault was detected in, e.g. STATE_ON.
* @param reason human-readable description of the specific check that failed.
*/
void StateMachine::enterError(int16_t fromState, const std::string& reason) {

    {
        std::lock_guard lk(mtx_);
        lastErrorReason_ = std::string(stateName(fromState)) + ": " + reason;
        std::fprintf(stderr, "%s\n", lastErrorReason_.c_str());
    }
    disableAxes();
    setStateInternal(STATE_ERROR);
}

// Load Trajectory
bool StateMachine::loadTrajectory(const std::string& filename)
{
    std::ifstream file(filename);

    std::printf("Working Directory: %s\n", std::filesystem::current_path().c_str());
    std::fflush(stdout);

    if (!file.is_open()) {
        std::fprintf(stderr, "CSV konnte nicht geöffnet werden!\n");
        return false;
    }

    trajectory_.clear();

    std::string line;
    size_t lineNumber = 0;

    while (std::getline(file, line)) {

        lineNumber++;

        // Leerzeichen, Tabs und Windows-'\r' entfernen
        line.erase(std::remove_if(line.begin(), line.end(),
                   [](unsigned char c) { return std::isspace(c); }), line.end());
        if (line.empty()) continue;

        // Excel CH/DE: Dezimalkomma -> Punkt, eventuelles ';' am Ende entfernen
        std::replace(line.begin(), line.end(), ',', '.');
        if (line.back() == ';') line.pop_back();

        char* end = nullptr;
        float value = std::strtof(line.c_str(), &end);

        if (*end != '\0') {
            if (lineNumber == 1) continue;   // Kopfzeile überspringen
            std::fprintf(stderr, "Ungueltiger CSV-Wert in Zeile %zu: %s\n", lineNumber, line.c_str());
            return false;
        }

        trajectory_.push_back(value);
    }

    trajectoryIndex_ = 0;
    std::printf("Trajektorie geladen: %zu Punkte\n", trajectory_.size());
    std::fflush(stdout);

    return !trajectory_.empty();
}

/**
* This run method implements the FSM.
*/
void StateMachine::run() {

    int16_t prevState = -1;

    while (true) {

        int16_t state = state_;

        if (state != prevState) {

            std::printf("State: %s\n", stateName(state));
            prevState = state;
        }

        // all states except off and error supervise the motors

        if ((state != STATE_OFF) && (state != STATE_ERROR) && (state != STATE_ENABLING) && (state != STATE_DISABLING)) {

            if (!allAxesAlive()) {

                enterError(state, "motor comms fault");
                state = STATE_ERROR;

            } else if (anyAxisFault()) {

                enterError(state, "motor fault");
                state = STATE_ERROR;
            }
        }

        switch (state) {

            case STATE_OFF:

                resetRequested_ = false;

                if ((stateDemand_ == STATE_ON) || (stateDemand_ == STATE_MOVE_JOINTS)) {

                    activeTime_ = 0;
                    setStateInternal(STATE_ENABLING);
                }

                break;

            case STATE_ENABLING:

                // enable the motors in servo position mode at their actual position, and wait until they are active

                if (stateDemand_ == STATE_OFF) {

                    setStateInternal(STATE_DISABLING);
                    break;
                }

                holdAxes();

                activeTime_ = allAxesActive() ? activeTime_+PERIOD : 0;

                if (activeTime_ >= ENABLE_SETTLE_TIME) {

                    setStateInternal(STATE_HOMING);

                } else if (stateTime_ >= ENABLE_TIMEOUT) {

                    enterError(STATE_ENABLING, !allAxesAlive() ? "motor comms fault" : anyAxisFault() ? "motor fault" : "enable timeout");
                }

                break;

            case STATE_HOMING: {

                // for now the actual position of the arms is taken as home position

                bool inLimits = true;
                for (auto* ax : axes_) {

                    if (!ax) continue;
                    float angle = ax->getPosition();
                    if ((angle < MIN_ANGLE) || (angle > MAX_ANGLE)) inLimits = false;
                }

                if (!inLimits) {

                    enterError(STATE_HOMING, "arm outside of joint limits");
                    break;
                }

                {
                    std::lock_guard lk(mtx_);
                    for (size_t i = 0; i < NUMBER_OF_ARMS; i++) {

                        float angle = axes_[i] ? axes_[i]->getPosition() : 0.0f;
                        home_[i] = angle;
                        target_[i] = angle;
                        desired_[i].set(angle, 0.0f, 0.0f);
                    }
                }



                setStateInternal(STATE_ON);

                break;
            }

            case STATE_ON: {

                // hold the arms, or move them with the profile to the target angles

                sendDesiredAngles();

                if (stateDemand_ == STATE_OFF) {

                    setStateInternal(STATE_DISABLING);

                } else if (stateDemand_ == STATE_MOVE_JOINTS) {

                    // the sine motion starts at the home position, so wait until the arms are back there

                    bool atHome = true;
                    {
                        std::lock_guard lk(mtx_);
                        for (size_t i = 0; i < NUMBER_OF_ARMS; i++) {

                            if ((std::fabs(desired_[i].position-home_[i]) > 1.0e-4) || (std::fabs(desired_[i].velocity) > 1.0e-4f)) atHome = false;
                        }
                    }


                    if (atHome) {
                        
                        trajectoryIndex_ = 0;  
                        loggingStartTime_ = std::chrono::steady_clock::now();
                        // start Logger
                        logger_.beginLogging();
                        
                        setStateInternal(STATE_MOVE_JOINTS);
                    }
                }

                break;
            }

            case STATE_MOVE_JOINTS: {

                if (stateDemand_ != STATE_MOVE_JOINTS) {

                    // return to the home position with the motion profile
                    logger_.endLogging();

                    {
                        std::lock_guard lk(mtx_);
                        target_ = home_;
                    }

                    setStateInternal(STATE_ON);
                    break;
                }

                #ifdef TRAJECTORY
                    if (trajectoryIndex_ >= trajectory_.size()) {
                                
                        {
                            std::lock_guard lk(mtx_);
                            for (auto& d : desired_) d.set(d.position, 0.0f, 0.0f);   // Profil startet in Ruhe
                        }
                        switchOn();   // statt switchOff(): Profil fährt zurück auf Home und hält
                        break;
                    }
                #endif

                // sine motion of every joint around its home position
                
                float t = static_cast<float>(stateTime_+PERIOD)/1000.0f;
                float omega = 2.0f*static_cast<float>(M_PI)*SINE_FREQUENCY;

                std::array<float, NUMBER_OF_ARMS> angles;
                {
                    std::lock_guard lk(mtx_);
                    for (size_t i = 0; i < NUMBER_OF_ARMS; i++) {

                        #ifndef TRAJECTORY
                            #ifndef CHIRP
                            float angle = std::clamp(home_[i]+SINE_AMPLITUDE*std::sin(omega*t), MIN_ANGLE, MAX_ANGLE);
                            float velocity = SINE_AMPLITUDE*omega*std::cos(omega*t);
                            float acceleration = -SINE_AMPLITUDE * omega * omega * std::sin(omega * t);

                            #endif


                            #ifdef CHIRP

                                #ifdef LINEAR
                                    // 100s linear Chirp from 0.01 to 50 Hz
                                    //float angle = std::clamp(home_[i]+0.1f*std::sin(2.0f*static_cast<float>(M_PI)*t*(0.01f+24.995f*(t/100.0f))), MIN_ANGLE, MAX_ANGLE);
                                #endif

                                #ifdef LOGARITHMIC
                                    // logarithmic Chirp
                                    float frequency_ratio = powf(ENDFREQUENCY / STARTFREQUENCY,
                                                                t / MEASURETIME);

                                    // Phase
                                    float phase = (2.0f * static_cast<float>(M_PI) * MEASURETIME * STARTFREQUENCY
                                                / logf(ENDFREQUENCY / STARTFREQUENCY))
                                                * (frequency_ratio - 1.0f);

                                    // Phase derivative
                                    float phase_dot = 2.0f * static_cast<float>(M_PI)
                                                    * STARTFREQUENCY * frequency_ratio;

                                    // Second phase derivative
                                    float phase_ddot = phase_dot
                                                    * logf(ENDFREQUENCY / STARTFREQUENCY)
                                                    / MEASURETIME;

                                    float k = 0.3f * logf(ENDFREQUENCY / STARTFREQUENCY) / MEASURETIME;

                                    float amplitude = 0.1f / powf(frequency_ratio, 0.3f);

                                    float amplitude_dot = -k * amplitude;
                                    float amplitude_ddot = k * k * amplitude;

                                    // Position
                                    float angle = home_[i] + amplitude * sinf(phase);

                                    // Velocity
                                    float velocity = amplitude_dot * sinf(phase)
                                                + amplitude * cosf(phase) * phase_dot;

                                    // Acceleration
                                    float acceleration =
                                        amplitude_ddot * sinf(phase)
                                        + 2.0f * amplitude_dot * cosf(phase) * phase_dot
                                        + amplitude * (
                                            -sinf(phase) * phase_dot * phase_dot
                                            + cosf(phase) * phase_ddot
                                        );
                                #endif

                            #endif
                        

                            // clamping
                            angle = std::clamp(angle, MIN_ANGLE, MAX_ANGLE);
                            velocity = std::clamp(velocity, MIN_VELOCITY, MAX_VELOCITY);
                            float torque = std::clamp(acceleration*(0.00002435f + 0.0053f), MIN_TORQUE, MAX_TORQUE); //+0.0053f
                            
                        #endif

                        #ifdef TRAJECTORY
                            float angle    = home_[i];   // andere Arme halten Home
                            float velocity = 0.0f;
                            float torque   = 0.0f;

                            if (i == TRAJECTORY_ARM) {

                                const size_t n  = trajectory_.size();
                                const size_t k  = trajectoryIndex_;
                                const float  dt = static_cast<float>(PERIOD)/1000.0f;

                                const float p  = trajectory_[k];
                                const float pp = trajectory_[k > 0 ? k-1 : k];
                                const float pn = trajectory_[k+1 < n ? k+1 : k];

                                // CSV-Wert als Offset zur Home-Position -> kein Sprung beim Start
                                const float p0 = trajectory_.front();
                                angle = std::clamp(home_[i] + (p - p0), MIN_ANGLE, MAX_ANGLE);

                                // Soll-Geschwindigkeit per zentraler Differenz, damit kd nicht bremst
                                velocity = std::clamp((pn - pp) / (2.0f*dt), MIN_VELOCITY, MAX_VELOCITY);

                                // Soll-Beschleunigung per zentraler Differenz zweiter Ordnung
                                torque = std::clamp(((pn - 2.0f * p + pp) / (dt * dt)) * 0.0053f, MIN_TORQUE, MAX_TORQUE);
                            }
                        #endif

                        #ifndef TRAJECTORY
                        acceleration_[i] = std::abs(acceleration);
                        #endif

                        // velocity and acceleration
                        velocity_[i] = velocity;
                        torque_[i] = torque;

                        desired_[i].set(angle, velocity, 0.0f);
                        target_[i] = angle;
                        angles[i] = angle;
                    }
                }
                

                //for (size_t i = 0; i < NUMBER_OF_ARMS; i++) if (axes_[i]) axes_[i]->setPosition(angles[i]);
                for (size_t i = 0; i < NUMBER_OF_ARMS; i++) if (axes_[i]) axes_[i]->setMIT(angles[i],velocity_[i], 75.0f, 3.0f, torque_[i]);
                

                // not correct!!!
                //for (size_t i = 0; i < NUMBER_OF_ARMS; i++) if (axes_[i]) axes_[i]->setPositionVelocity(angles[i], velocity_[i], acceleration_[i]);
                
                // TrajectoryIndex
                trajectoryIndex_++;

                // Logging-data
                MotionLogger::LogData data;

                // Timestamp
                auto elapsed = std::chrono::steady_clock::now() - loggingStartTime_;

                data.timeMs = static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count());

                // measured values of the motors
                for (size_t i = 0; i < NUMBER_OF_ARMS; i++) {

                    if (axes_[i]) {
                        
                        data.position[i] = axes_[i]->getPosition(); // actual position
                        data.desired[i] = angles[i]; // desired position
                        data.velocity[i] = axes_[i]->getVelocity(); // actual velocity
                        data.torque[i] = axes_[i]->getTorque(); // actual torque
                        data.temperature[i] = axes_[i]->getTemperature(); // actual temperatur

                    } else {

                        data.position[i] = 0.0f;
                        data.desired[i] = 0.0f;
                        data.velocity[i] = 0.0f;
                        data.torque[i] = 0.0f;
                        data.temperature[i] = 0.0f;
                    }
                }

                logger_.addSample(data);
                
                #ifdef CHIRP
                // Messung beenden
                if(t>MEASURETIME) {
                    switchOff();
                }
                #endif

                break;
            }

            case STATE_DISABLING:

                disableAxes();

                logger_.endLogging();

                if (allAxesDisabled()) {

                    setStateInternal(STATE_OFF);

                } else if (stateTime_ >= DISABLE_TIMEOUT) {

                    std::fprintf(stderr, "STATE_DISABLING: no disable acknowledge from all motors\n");
                    setStateInternal(STATE_OFF);
                }

                break;

            case STATE_ERROR:

                if (resetRequested_) {

                    logger_.endLogging();

                    resetRequested_ = false;
                    stateDemand_ = STATE_OFF;
                    setStateInternal(STATE_OFF);
                }

                break;

            default:

                enterError(state, "unknown state");

                break;
        }

        stateTime_ += PERIOD;

        sleep(PERIOD);
    }
}
