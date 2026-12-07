/*
* CANBus.h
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
#include <unordered_map>
#include <mutex>
#include <atomic>
#include <thread>
#include <functional>
#include <memory>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include "ICANDevice.h"


struct Route {
        CANFilter   filter;
        ICANDevice* device;
};

/**
 * The <code>CANBus</code> class implements the driver for the CAN controller.
 * It offers methods to transmitt (tx) and reveive (rx) a CAN frame.
 * It distributes the incomming CAN frames to the registered Devices.
 */
class CANBus {
    
    public:
        explicit CANBus(const std::string& iface = "can0");
        ~CANBus();

        CANBus(const CANBus&) = delete;  // prevent copy of this class by copy contructor
        CANBus& operator=(const CANBus&) = delete;  // prevent copy of this class by assignment operator


        void registerDevice(ICANDevice* device);

        bool start();
        void stop();
        bool isRunning() const;

        bool sendFrame(uint32_t can_id, const uint8_t* data, uint8_t len);
        bool sendRTR(uint32_t can_id);
        int getSocket() const;

    private:

        void rxLoop();

        std::string         iface_;
        int                 sock_ = -1;
        std::atomic<bool>   running_{false};
        std::thread         rx_thread_;

        std::vector<Route> routes_;
    
};