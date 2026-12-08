/*
* CubeMarsAxis.cpp
* Copyright (c) 2026, ZHAW
* All rights reserved.
*
* Author: Lukas Stüssi (stki)
*/

#include "CubeMarsAxis.h"
#include "CANBus.h"
#include <algorithm>
#include <cstdint>

using namespace cubemars;


/**
 * Create a CubeMarsAxis driver object to control a CubeMars AK series motor with a V3 driver board.
 * All frames are 29 bit extended frames with the CAN ID = (control mode << 8) | drive id.
 * @param bus reference to a CANBus object
 * @param node_id the drive id (CAN ID) set in the configuration of the motor controller
 * @param label name of the motor (e.g. "X","Y","Z","A","B",...)
 * @param model the MIT parameter ranges and torque coefficient of the motor model, e.g. <code>cubemars::AK10_9</code>.
 * @param pole_pairs the number of pole pairs of the motor, used to convert ERPM to rad/s.
 * @param gear_ratio motor turns per output-shaft turn (e.g. 9 for a 9:1 reduction).
 */
CubeMarsAxis::CubeMarsAxis(CANBus& bus, uint8_t node_id, const std::string& label, const Model& model, uint8_t pole_pairs, float gear_ratio) :
        bus_(bus),
        node_id_(node_id),
        name_(label.empty() ? ("cm_" + std::to_string(node_id)) : label),
        model_(model),
        pole_pairs_(pole_pairs),
        gear_ratio_(gear_ratio)
    {
        pos_deg_ = 0.0f;
        erpm_ = 0.0f;
        current_ = 0.0f;
        temperature_ = 0.0f;
        fault_ = Fault::None;
        disabled_ = false;
    }

/**
 * Delete the CubeMarsAxis driver object.
 */
CubeMarsAxis::~CubeMarsAxis() {}

/**
 * Get the name of the motor.
 * @return The name of the motor.
 */
const std::string& CubeMarsAxis::name() const {
    return name_;
}

/**
 * Create the routing filter for the CAN bus. Accepts all extended frames whose lower 8 bits match the drive id.
 * @return the bit filter for the CAN bus to associate this device to.
 */
std::vector<CANFilter> CubeMarsAxis::rxFilters() const {
    return {{ CAN_EFF_FLAG | node_id_, CAN_EFF_FLAG | 0xFF }};
}

/**
 * Process a CAN frame which the can controller received.
 * @param f reference to the CAN frame
 */
void CubeMarsAxis::processFrame(const struct can_frame& f) {
    uint8_t function_id = static_cast<uint8_t>((f.can_id & CAN_EFF_MASK) >> 8);

    switch (function_id) {
        case feedback::Status:
            parseStatus(f);
            break;
        case feedback::Position:
            parsePosition(f);
            break;
        case feedback::ServoEntry: {
            std::lock_guard lk(mtx_);
            last_rx_ = std::chrono::steady_clock::now();
            break;
        }
        default:
            break;
    }
}

/**
 * Get the node id from this motor.
 * @return The node id
 */
uint8_t CubeMarsAxis::getNodeId() const {
    return node_id_;
}

/**
 * Get the number of pole pairs of the motor.
 * @return The number of pole pairs.
 */
uint8_t CubeMarsAxis::getPolePairs() const {
    return pole_pairs_;
}

/**
 * Get the gearbox ratio (motor turns per output-shaft turn).
 * @return The gearbox ratio.
 */
float CubeMarsAxis::getGearRatio() const {
    std::lock_guard lk(mtx_);
    return gear_ratio_;
}

/**
 * Set the gearbox ratio (motor turns per output-shaft turn).
 * @param gear_ratio The gearbox ratio.
 */
void CubeMarsAxis::setGearRatio(float gear_ratio) {
    std::lock_guard lk(mtx_);
    gear_ratio_ = gear_ratio;
}

/**
 * Get the position of the axis.
 * @return The position of the output shaft in rad.
 */
float CubeMarsAxis::getPosition() const {
    std::lock_guard lk(mtx_);
    return pos_deg_ * DEG_TO_RAD;
}

/**
 * Get the velocity of the axis.
 * @return The velocity of the output shaft in rad/s.
 */
float CubeMarsAxis::getVelocity() const {
    std::lock_guard lk(mtx_);
    return erpm_ / static_cast<float>(pole_pairs_) / gear_ratio_ * 2.0f * static_cast<float>(M_PI) / 60.0f;
}

/**
 * Get the torque current (Iq) of the motor.
 * @return The torque current in A.
 */
float CubeMarsAxis::getCurrent() const {
    std::lock_guard lk(mtx_);
    return current_;
}

/**
 * Get the torque at the output shaft, calculated from the torque current: T = Kt * Iq.
 * @return The torque in N·m.
 */
float CubeMarsAxis::getTorque() const {
    std::lock_guard lk(mtx_);
    return current_ * model_.kt;
}

/**
 * Get the temperature of the driver board.
 * @return The temperature in °C.
 */
float CubeMarsAxis::getTemperature() const {
    std::lock_guard lk(mtx_);
    return temperature_;
}

/**
 * Get the error code of the last status frame.
 * @return The fault of the motor, <code>Fault::None</code> if there is no fault.
 */
Fault CubeMarsAxis::getFault() const {
    std::lock_guard lk(mtx_);
    return fault_;
}

/**
 * Check if the motor is still sending status frames.
 * @return <code>true</code> if a frame was received earlier than the max time threshold, <code>false</code> otherwise.
 */
bool CubeMarsAxis::isAlive() const {
    std::lock_guard lk(mtx_);
    return (std::chrono::steady_clock::now() - last_rx_) < std::chrono::milliseconds(500);
}

/**
 * Check if the motor acknowledged a disable command and has not been commanded since.
 * @return <code>true</code> if the motor is disabled, <code>false</code> otherwise.
 */
bool CubeMarsAxis::isDisabled() const {
    std::lock_guard lk(mtx_);
    return disabled_;
}

/**
 * Set the duty cycle in duty cycle mode.
 * @param duty The desired duty cycle (-1.0 .. 1.0).
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::setDuty(float duty) {
    duty = std::clamp(duty, -1.0f, 1.0f);

    // wire unit is 0.00001/LSB
    return sendInt32(Mode::Duty, static_cast<int32_t>(duty * 100000.0f));
}

/**
 * Set the torque current (Iq) in current loop mode.
 * @param current The desired current in A (-60 .. 60).
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::setCurrent(float current) {
    current = std::clamp(current, -60.0f, 60.0f);

    // wire unit is 1 mA/LSB
    return sendInt32(Mode::Current, static_cast<int32_t>(current * 1000.0f));
}

/**
 * Set the torque at the output shaft in current loop mode: Iq = T / Kt.
 * @param torque The desired torque in N·m.
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::setTorque(float torque) {
    return setCurrent(torque / model_.kt);
}

/**
 * Lock the motor at its current position with the given brake current.
 * @param current The brake current in A (0 .. 60).
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::setBrakeCurrent(float current) {
    current = std::clamp(current, 0.0f, 60.0f);

    // wire unit is 1 mA/LSB
    return sendInt32(Mode::CurrentBrake, static_cast<int32_t>(current * 1000.0f));
}

/**
 * Set the speed in speed loop mode. The acceleration is the maximum set in the motor.
 * @param vel The desired speed of the output shaft in rad/s.
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::setVelocity(float vel) {
    float erpm = std::clamp(radPerSecToErpm(vel), -100000.0f, 100000.0f);

    // wire unit is 1 ERPM/LSB
    return sendInt32(Mode::Rpm, static_cast<int32_t>(std::lround(erpm)));
}

/**
 * Set the position in position loop mode. Speed and acceleration are the maximum set in the motor.
 * @param pos The desired position of the output shaft in rad (-36000° .. 36000°).
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::setPosition(float pos) {
    float pos_deg = std::clamp(pos * RAD_TO_DEG, -36000.0f, 36000.0f);

    // wire unit is 0.0001 deg/LSB
    return sendInt32(Mode::Pos, static_cast<int32_t>(std::lround(pos_deg * 10000.0f)));
}

/**
 * Set the position in position-velocity loop mode with speed and acceleration limits.
 * @param pos The desired position of the output shaft in rad (-36000° .. 36000°).
 * @param vel The maximum speed of the output shaft in rad/s.
 * @param acc The maximum acceleration of the output shaft in rad/s².
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::setPositionVelocity(float pos, float vel, float acc) {
    float pos_deg = std::clamp(pos * RAD_TO_DEG, -36000.0f, 36000.0f);

    // wire unit is 10 ERPM/LSB and 10 ERPM/s per LSB
    float spd_raw = std::clamp(radPerSecToErpm(vel) / 10.0f, -32768.0f, 32767.0f);
    float acc_raw = std::clamp(std::fabs(radPerSecToErpm(acc)) / 10.0f, 0.0f, 32767.0f);

    uint8_t d[8]{};
    putInt32(d, static_cast<int32_t>(std::lround(pos_deg * 10000.0f)));
    putInt16(d + 4, static_cast<int16_t>(std::lround(spd_raw)));
    putInt16(d + 6, static_cast<int16_t>(std::lround(acc_raw)));
    return send(Mode::PosSpd, d, 8);
}

/**
 * Set the current rotor position as the zero position.
 * @param permanent <code>true</code> to save the origin in the flash, <code>false</code> for a temporary origin which is reset on power loss.
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::setOrigin(bool permanent) {
    uint8_t d[1] = { static_cast<uint8_t>(permanent ? 1 : 0) };
    return send(Mode::SetOrigin, d, 1);
}

/**
 * Disable the motor. The motor acknowledges with 0x77 in data[7] of a status frame, see <code>isDisabled()</code>.
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::disable() {
    return send(Mode::Disable, nullptr, 0);
}

/**
 * Configure the feedback messages of the motor. Bit 15 adds the 0x2A position frame, bit 14 enables the single-turn position range (0..360°).
 * This command is written to the flash of the motor, do not send it frequently.
 * @param bits The feedback configuration bits.
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::setFeedbackConfig(uint16_t bits) {
    uint8_t d[8]{};
    putInt16(d + 6, static_cast<int16_t>(bits));
    return send(Mode::FeedbackConfig, d, 8);
}

/**
 * Send a command in force control mode (MIT): T = kp * (pos - pos_actual) + kd * (vel - vel_actual) + t_ff.
 * All values are clamped to the ranges of the motor model.
 * @param pos The desired position in rad.
 * @param vel The desired speed in rad/s.
 * @param kp The position gain.
 * @param kd The velocity gain.
 * @param t_ff The feed forward torque in N·m.
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::setMIT(float pos, float vel, float kp, float kd, float t_ff) {
    uint32_t p_int  = floatToUint(pos,  -model_.p_max, model_.p_max,  16);
    uint32_t v_int  = floatToUint(vel,  -model_.v_max, model_.v_max,  12);
    uint32_t kp_int = floatToUint(kp,   0.0f,          model_.kp_max, 12);
    uint32_t kd_int = floatToUint(kd,   0.0f,          model_.kd_max, 12);
    uint32_t t_int  = floatToUint(t_ff, -model_.t_max, model_.t_max,  12);

    uint8_t d[8];
    d[0] = static_cast<uint8_t>(kp_int >> 4);                           // Kp high 8 bit
    d[1] = static_cast<uint8_t>(((kp_int & 0xF) << 4) | (kd_int >> 8)); // Kp low 4 bit, Kd high 4 bit
    d[2] = static_cast<uint8_t>(kd_int & 0xFF);                         // Kd low 8 bit
    d[3] = static_cast<uint8_t>(p_int >> 8);                            // position high 8 bit
    d[4] = static_cast<uint8_t>(p_int & 0xFF);                          // position low 8 bit
    d[5] = static_cast<uint8_t>(v_int >> 4);                            // speed high 8 bit
    d[6] = static_cast<uint8_t>(((v_int & 0xF) << 4) | (t_int >> 8));   // speed low 4 bit, torque high 4 bit
    d[7] = static_cast<uint8_t>(t_int & 0xFF);                          // torque low 8 bit
    return send(Mode::MIT, d, 8);
}

/**
 * Send an extended CAN frame with the CAN ID (mode << 8) | node id.
 * @param mode The control mode.
 * @param data The data to be sent.
 * @param len The length of the data.
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::send(Mode mode, const uint8_t* data, uint8_t len) {
    if (mode != Mode::Disable) {
        std::lock_guard lk(mtx_);
        disabled_ = false;
    }

    uint32_t can_id = CAN_EFF_FLAG | (static_cast<uint32_t>(mode) << 8) | node_id_;
    return bus_.sendFrame(can_id, data, len);
}

/**
 * Send a single big-endian int32 value.
 * @param mode The control mode.
 * @param value The value to be sent.
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CubeMarsAxis::sendInt32(Mode mode, int32_t value) {
    uint8_t d[4];
    putInt32(d, value);
    return send(mode, d, 4);
}

/**
 * Convert a speed of the output shaft to the electrical speed of the motor.
 * @param vel The speed of the output shaft in rad/s.
 * @return The electrical speed in ERPM.
 */
float CubeMarsAxis::radPerSecToErpm(float vel) const {
    float ratio;
    {
        std::lock_guard lk(mtx_);
        ratio = gear_ratio_;
    }
    return vel * 60.0f / (2.0f * static_cast<float>(M_PI)) * static_cast<float>(pole_pairs_) * ratio;
}

/**
 * Extract the data from the status CAN frame message (0x29).
 * @param f CAN frame.
 */
void CubeMarsAxis::parseStatus(const struct can_frame& f) {
    if (f.can_dlc < 8) return;

    int16_t pos_raw = static_cast<int16_t>((static_cast<uint16_t>(f.data[0]) << 8) | f.data[1]);
    int16_t spd_raw = static_cast<int16_t>((static_cast<uint16_t>(f.data[2]) << 8) | f.data[3]);
    int16_t cur_raw = static_cast<int16_t>((static_cast<uint16_t>(f.data[4]) << 8) | f.data[5]);
    int8_t temp_raw = static_cast<int8_t>(f.data[6]);

    std::lock_guard lk(mtx_);
    pos_deg_        = static_cast<float>(pos_raw) * 0.1f;
    erpm_           = static_cast<float>(spd_raw) * 10.0f;
    current_        = static_cast<float>(cur_raw) * 0.01f;
    temperature_    = static_cast<float>(temp_raw);
    if (f.data[7] == DISABLE_ACK) {
        disabled_ = true;
    } else {
        fault_ = static_cast<Fault>(f.data[7]);
    }
    last_rx_        = std::chrono::steady_clock::now();
}

/**
 * Extract the data from the optional 4 byte position CAN frame message (0x2A).
 * This position has a higher resolution and range than the one in the status frame and overrides it.
 * @param f CAN frame.
 */
void CubeMarsAxis::parsePosition(const struct can_frame& f) {
    if (f.can_dlc < 4) return;

    int32_t pos_raw = static_cast<int32_t>((static_cast<uint32_t>(f.data[0]) << 24) |
                                           (static_cast<uint32_t>(f.data[1]) << 16) |
                                           (static_cast<uint32_t>(f.data[2]) << 8)  |
                                            static_cast<uint32_t>(f.data[3]));

    std::lock_guard lk(mtx_);
    pos_deg_    = static_cast<float>(pos_raw) * 0.01f;
    last_rx_    = std::chrono::steady_clock::now();
}

/**
 * Write a big-endian int32 into a buffer.
 */
void CubeMarsAxis::putInt32(uint8_t* buf, int32_t value) {
    uint32_t v = static_cast<uint32_t>(value);
    buf[0] = static_cast<uint8_t>(v >> 24);
    buf[1] = static_cast<uint8_t>(v >> 16);
    buf[2] = static_cast<uint8_t>(v >> 8);
    buf[3] = static_cast<uint8_t>(v);
}

/**
 * Write a big-endian int16 into a buffer.
 */
void CubeMarsAxis::putInt16(uint8_t* buf, int16_t value) {
    uint16_t v = static_cast<uint16_t>(value);
    buf[0] = static_cast<uint8_t>(v >> 8);
    buf[1] = static_cast<uint8_t>(v);
}

/**
 * Convert a float to an unsigned int with the given range and number of bits.
 */
uint32_t CubeMarsAxis::floatToUint(float x, float x_min, float x_max, uint8_t bits) {
    float span = x_max - x_min;
    x = std::clamp(x, x_min, x_max);
    return static_cast<uint32_t>((x - x_min) * (static_cast<float>((1u << bits) - 1) / span));
}
