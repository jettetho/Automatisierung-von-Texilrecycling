/*
* CubeMarsAxis.h
* Copyright (c) 2026, ZHAW
* All rights reserved.
*
* Author: Lukas Stüssi (stki)
*/

#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <linux/can.h>
#include <string>
#include <vector>
#include <mutex>
#include <chrono>

#include "CANBus.h"
#include "ICANDevice.h"

namespace cubemars {

    static constexpr float DEG_TO_RAD = 0.01745329f;
    static constexpr float RAD_TO_DEG = 57.2957795f;

    /**
     * Control mode ID, transmitted in bits [28..8] of the extended CAN ID.
     */
    enum class Mode : uint8_t {
        Duty           = 0,     // duty cycle mode
        Current        = 1,     // current loop mode
        CurrentBrake   = 2,     // current brake mode
        Rpm            = 3,     // speed loop mode
        Pos            = 4,     // position loop mode
        SetOrigin      = 5,     // set origin mode
        PosSpd         = 6,     // position-velocity loop mode
        MIT            = 8,     // force control mode (MIT)
        Disable        = 15,    // motor disabled mode
        FeedbackConfig = 16     // feedback message setting
    };

    /**
     * Function ID of the frames uploaded by the motor, in bits [28..8] of the extended CAN ID.
     */
    namespace feedback {
        static constexpr uint8_t Status     = 0x29;     // periodic status (pos, speed, current, temp, error)
        static constexpr uint8_t Position   = 0x2A;     // optional 4 byte position, see setFeedbackConfig()
        static constexpr uint8_t ServoEntry = 0x2C;     // sent once when the motor enters servo mode
    }

    static constexpr uint8_t DISABLE_ACK = 0x77;        // data[7] of a status frame after a disable command

    enum class Fault : uint8_t {
        None            = 0,
        MotorOverTemp   = 1,
        OverCurrent     = 2,
        OverVoltage     = 3,
        UnderVoltage    = 4,
        Encoder         = 5,
        MosfetOverTemp  = 6,
        Stall           = 7
    };

    /**
     * Parameter ranges of the force control mode (MIT) and the torque coefficient of a motor model.
     */
    struct Model {
        float p_max;    // position range +/- [rad]
        float v_max;    // speed range +/- [rad/s]
        float t_max;    // torque range +/- [N·m]
        float kp_max;   // Kp range 0..kp_max
        float kd_max;   // Kd range 0..kd_max
        float kt;       // torque coefficient [N·m/A]
    };

    static constexpr Model AK10_9   { 12.56f, 28.0f,  54.0f, 500.0f, 5.0f, 1.3137f };
    static constexpr Model AK40_10  { 12.56f, 45.0f,   5.0f, 500.0f, 5.0f, 0.4894f };
    static constexpr Model AK45_10  { 12.56f, 20.0f,   8.0f, 500.0f, 5.0f, 1.1286f };
    static constexpr Model AK45_36  { 12.56f,  6.0f,  34.0f, 500.0f, 5.0f, 3.9790f };
    static constexpr Model AK60_6   { 12.56f, 60.0f,  12.0f, 500.0f, 5.0f, 0.5994f };
    static constexpr Model AK60_39  { 12.56f, 10.0f,  80.0f, 500.0f, 5.0f, 3.4616f };
    static constexpr Model AK70_9   { 12.56f, 30.0f,  32.0f, 500.0f, 5.0f, 1.0621f };
    static constexpr Model AK80_8   { 12.56f, 38.0f,  32.0f, 500.0f, 5.0f, 1.0569f };
    static constexpr Model AK80_9   { 12.56f, 65.0f,  25.0f, 500.0f, 5.0f, 0.7044f };
    static constexpr Model AKE60_8  { 12.56f, 40.0f,  15.0f, 500.0f, 5.0f, 0.7382f };
    static constexpr Model AKE80_8  { 12.56f, 20.0f,  35.0f, 500.0f, 5.0f, 1.7909f };
    static constexpr Model AKE90_8  { 12.56f, 20.0f, 200.0f, 500.0f, 5.0f, 1.8265f };
    static constexpr Model AKH70_16 { 12.56f, 13.0f, 110.0f, 500.0f, 5.0f, 2.8334f };
    static constexpr Model AKH70_48 { 12.56f,  5.0f, 280.0f, 500.0f, 5.0f, 8.8123f };
}

class CubeMarsAxis : public ICANDevice {
    public:
        CubeMarsAxis(CANBus& bus, uint8_t node_id, const std::string& label = "", const cubemars::Model& model = cubemars::AK60_6, uint8_t pole_pairs = 14, float gear_ratio = 6.0f);
        ~CubeMarsAxis();

        const std::string&      name() const override;
        std::vector<CANFilter>  rxFilters() const override;
        void                    processFrame(const struct can_frame& f) override;

        uint8_t     getNodeId() const;
        uint8_t     getPolePairs() const;

        float       getGearRatio() const;
        void        setGearRatio(float gear_ratio);

        float           getPosition() const;
        float           getVelocity() const;
        float           getCurrent() const;
        float           getTorque() const;
        float           getTemperature() const;
        cubemars::Fault getFault() const;

        bool isAlive() const;
        bool isDisabled() const;

        bool setDuty(float duty);
        bool setCurrent(float current);
        bool setTorque(float torque);
        bool setBrakeCurrent(float current);
        bool setVelocity(float vel);
        bool setPosition(float pos);
        bool setPositionVelocity(float pos, float vel, float acc);
        bool setOrigin(bool permanent = false);
        bool disable();
        bool setFeedbackConfig(uint16_t bits);

        bool setMIT(float pos, float vel, float kp, float kd, float t_ff);

    private:

        bool send(cubemars::Mode mode, const uint8_t* data, uint8_t len);
        bool sendInt32(cubemars::Mode mode, int32_t value);
        float radPerSecToErpm(float vel) const;
        void parseStatus(const struct can_frame& f);
        void parsePosition(const struct can_frame& f);

        static void     putInt32(uint8_t* buf, int32_t value);
        static void     putInt16(uint8_t* buf, int16_t value);
        static uint32_t floatToUint(float x, float x_min, float x_max, uint8_t bits);

        CANBus&             bus_;
        uint8_t             node_id_;
        std::string         name_;
        cubemars::Model     model_;
        uint8_t             pole_pairs_;
        float               gear_ratio_;

        float               pos_deg_;
        float               erpm_;
        float               current_;
        float               temperature_;
        cubemars::Fault     fault_;
        bool                disabled_;

        mutable std::mutex mtx_;
        std::chrono::steady_clock::time_point last_rx_{};

};
