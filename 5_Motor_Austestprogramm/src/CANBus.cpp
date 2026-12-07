/*
* CANBus.cpp
* Copyright (c) 2026, ZHAW
* All rights reserved.
*
* Author: Lukas Stüssi (stki)
*/

#include "CANBus.h"


/**
 * Create a CANBus driver object.
 * @param iface a reference to the CAN controller interface name, default = 'can0' 
 */
CANBus::CANBus(const std::string& iface) : 
        iface_(iface) 
    {}

/**
 * Delete the CANBus driver object and release all allocated resources.
 */
CANBus::~CANBus() {
    stop();
}

/**
 * Register a device on the CANBus. Gets the CAN ID and filter from the Device and link this filter to it.
 * @param device to register on the bus. The device must implement the ICANDevice interface.
 */
void CANBus::registerDevice(ICANDevice* device) {
    for (const auto& filt : device->rxFilters()) {
        routes_.push_back({ filt, device });
    }
}

/**
 * Start the socketcan interface and set kernel-level CAN filters from the routing table. Start the rx thread to receive CAN frames.
 * @return <code>true</code> if the socketcan interface was started, <code>false</code> otherwise.
 */
bool CANBus::start() {
    if (running_) return true;

    sock_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sock_ < 0) return false;

    struct timeval tv { .tv_sec = 0, .tv_usec = 100'000 };
    setsockopt(sock_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct ifreq ifr{};
    std::strncpy(ifr.ifr_name, iface_.c_str(), IFNAMSIZ - 1);
    if (::ioctl(sock_, SIOCGIFINDEX, &ifr) < 0) {
        ::close(sock_); sock_ = -1;
        return false;
    }

    struct sockaddr_can addr{};
    addr.can_family  = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(sock_, reinterpret_cast<struct sockaddr*>(&addr),
                sizeof(addr)) < 0) {
        ::close(sock_); sock_ = -1;
        return false;
    }

    if (!routes_.empty()) {
        std::vector<struct can_filter> kfilters;
        kfilters.reserve(routes_.size());
        for (auto& [filt, _] : routes_) {
            struct can_filter kf{};
            kf.can_id   = filt.id;
            kf.can_mask = filt.mask;
            kfilters.push_back(kf);
        }
        setsockopt(sock_, SOL_CAN_RAW, CAN_RAW_FILTER,
                    kfilters.data(),
                    kfilters.size() * sizeof(struct can_filter));
    }

    running_ = true;
    rx_thread_ = std::thread(&CANBus::rxLoop, this);
    return true;
}

/**
 * Wait for the rxLoop thread to finish and close the socketcan interface.
 */
void CANBus::stop() {

    if (!running_.exchange(false)) return;
    if (rx_thread_.joinable()) rx_thread_.join();
    
    routes_.clear();

    if (sock_ >= 0) {
        ::close(sock_);
        sock_ = -1;
    }
}

/**
 * Check if the socketcan interface is running.
 * @return <code>true</code> if the socketcan interface is running, <code>false</code> otherwise.
 */
bool CANBus::isRunning() const {
    return running_;
}

/**
 * Send a CAN frame to the CAN bus.
 * @param can_id the id on the CAN bus that the CAN frame will be sent.
 * @param data which should be sent.
 * @param len the length of data.
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CANBus::sendFrame(uint32_t can_id, const uint8_t *data, uint8_t len) {
    struct can_frame frame{};
    frame.can_id  = can_id;
    frame.can_dlc = len;
    if (data && len > 0) std::memcpy(frame.data, data, len);
    return ::write(sock_, &frame, sizeof(frame)) == sizeof(frame);
}

/**
 * Send a RTR to get remote frame from a CAN ID.
 * @param can_id the id on the CAN bus that the RTR will be sent.
 * @return <code>true</code> if bytes written is equal to the size of the CAN frame, <code>false</code> otherwise.
 */
bool CANBus::sendRTR(uint32_t can_id) {
    struct can_frame frame{};
    frame.can_id  = can_id | CAN_RTR_FLAG;
    frame.can_dlc = 0;
    return ::write(sock_, &frame, sizeof(frame)) == sizeof(frame);
}

/**
* Get the file descriptor of the CAN socket.
* @return file descriptor of the socket.
*/
int CANBus::getSocket() const {
    return sock_;
}

/**
* Receiving the CAN frames and assign them to the right device with the routing list.
*/
void CANBus::rxLoop() {
    struct can_frame frame{};

    while (running_) {
        auto n = ::read(sock_, &frame, sizeof(frame));
        if (n != sizeof(frame)) continue;
        if (frame.can_id & CAN_ERR_FLAG) continue;

        uint32_t arb_id = frame.can_id & (CAN_EFF_FLAG | CAN_EFF_MASK);

        for (auto& [filt, device] : routes_) {
            if ((arb_id & filt.mask) == filt.id) {
                device->processFrame(frame);
                break;
            }
        }
    }
}