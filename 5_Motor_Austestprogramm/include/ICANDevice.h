/*
* ICANDevice.h
* Copyright (c) 2026, ZHAW
* All rights reserved.
*
* Author: Lukas Stüssi (stki)
*/

#pragma once

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>


struct CANFilter {
    uint32_t id;
    uint32_t mask;
};

/**
 * The <code>ICANDevice</code> class is an interface a CAN device must implement to communicate over the CAN bus.
 */
class ICANDevice {
public:
    virtual ~ICANDevice() = default;

    virtual const std::string& name() const = 0;
    virtual std::vector<CANFilter> rxFilters() const = 0;
    virtual void processFrame(const struct can_frame& frame) = 0;
    
};