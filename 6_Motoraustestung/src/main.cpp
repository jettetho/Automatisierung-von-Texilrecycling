/*
* main.cpp
* Copyright (c) 2026, ZHAW
* All rights reserved.
*
* Author: Lukas Stüssi (stki)
*/

#include <cstdlib>
#include <csignal>
#include <cstdio>
#include <cmath>
#include <string>
#include <array>
#include <thread>
#include <chrono>
#include <memory>
#include "StateMachine.h"
#include "CubeMarsAxis.h"
#include "HTTPServer.h"
#include "HTTPScriptRobot.h"

static constexpr float GEAR_RATIO = 6.0f;

// Signal handler for clean shutdown
static volatile bool g_running = true;
static void sigHandler(int) { g_running = false; }


int main(int argc, char** argv) {
    std::signal(SIGINT,  sigHandler);
    std::signal(SIGTERM, sigHandler);


    /** ─────────────────────────────────
    *   Initialise Axes
    *   ─────────────────────────────────
    */
    // Create the shared CAN bus
    CANBus bus("can0");

    // Create the CubeMars motors of the three delta arms
    CubeMarsAxis mot_0(bus, 104, "arm_0");
    // CubeMarsAxis mot_1(bus, 105, "arm_1");
    std::array<CubeMarsAxis*, StateMachine::NUMBER_OF_ARMS> axes = {
        &mot_0
        // &mot_1
    };

    // register on the bus, unused arms are nullptr
    for (auto* ax : axes) if (ax) bus.registerDevice(ax);

    // Start the bus
    if (!bus.start()) {
        std::fprintf(stderr,
            "Failed to open CAN bus.  Did you run:\n"
            "sudo ip link set can0 up type can bitrate 1000000\n");
        return 1;
    }
    std::printf("\n CAN bus started on can0 \n");

    // Wait for the periodic status frames (0x29) of the motors
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));

    std::printf("\n--- CubeMars status ---\n");
    for (auto* ax : axes) {
        if (!ax) continue;
        std::printf("  %-12s (id %u): temp=%.0f°C  pos=%.3f rad  %s\n",
                    ax->name().c_str(), ax->getNodeId(),
                    ax->getTemperature(),
                    ax->getPosition(),
                    ax->isAlive() ? "OK" : "NOT RESPONDING");
    }

    // Take the current position of every motor as zero. This is done before the state
    // machine enables the motors, so the origin never moves under an active position target.
    // The origin is temporary and is lost on power loss.
    for (auto* ax : axes) if (ax) ax->setOrigin(false);

    // Wait for status frames with the new origin
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    std::printf("\n--- Origin set ---\n");
    for (auto* ax : axes) {
        if (!ax) continue;
        std::printf("  %-12s pos=%.3f rad\n", ax->name().c_str(), ax->getPosition());
    }

    /** ─────────────────────────────────
    *   Initialise State Machine
    *   ─────────────────────────────────
    */
    auto stateMachine = std::make_unique<StateMachine>(axes);

    /** ─────────────────────────────────
    *   Initialise HTTP Server
    *   ─────────────────────────────────
    */
    // The web interface (src/html/home.html) sends the commands to the state machine
    auto httpServer = std::make_unique<HTTPServer>(80, HTML_DIR, "index.html");
    httpServer->add("robot", new HTTPScriptRobot(stateMachine.get(), axes));
    httpServer->start();
    std::printf("HTTP Server started on port 80\n");

    /** ─────────────────────────────────
    *   Main Loop
    *   ─────────────────────────────────
    */

    static constexpr auto kActionPlotPeriod = std::chrono::milliseconds(1000);
    auto lastActionPlot = std::chrono::steady_clock::now() - kActionPlotPeriod;

    while (g_running) {

        auto now = std::chrono::steady_clock::now();

        // Redrawn from here rather than inside PolicyThread's own realtime loop --
        // printf is comparatively slow, and this way it never risks a period overrun.
        // The RC receiver itself is now polled by PolicyThread every control period
        // (see PolicyThread::run()), not here -- this only reads its diagnostics.
        if (now - lastActionPlot >= kActionPlotPeriod) {
            lastActionPlot = now;

            // \x1b[H moves the cursor to the top-left, \x1b[J erases from there to the
            // end of the screen -- redraws the dashboard in place each tick instead of
            // scrolling a new copy of it every 250ms.
            std::printf("\x1b[H\x1b[J");

            std::printf("=== BrodX dashboard ===  state: %s\n", stateMachine->getStateName());
            std::printf("control via the web interface on port 80  Ctrl+C quit\n");
            if (stateMachine->getState() == StateMachine::STATE_ERROR) {
                std::printf("!! error source: %s\n", stateMachine->getLastErrorReason().c_str());
            }
            std::printf("\n");

            auto target = stateMachine->getTargetAngles();
            auto desired = stateMachine->getDesiredAngles();
            std::printf("  target  [rad]: %7.3f %7.3f %7.3f\n", target[0], target[1], target[2]);
            std::printf("  desired [rad]: %7.3f %7.3f %7.3f\n\n", desired[0], desired[1], desired[2]);

            for (auto* ax : axes) {
                if (!ax) continue;
                std::printf("  %-12s pos=%8.3f rad  vel=%8.3f rad/s  torque=%6.2f Nm  temp=%3.0f°C  fault=%u  %s\n",
                            ax->name().c_str(),
                            ax->getPosition(),
                            ax->getVelocity(),
                            ax->getTorque(),
                            ax->getTemperature(),
                            static_cast<unsigned>(ax->getFault()),
                            ax->isAlive() ? "OK" : "NOT RESPONDING");
            }

            std::fflush(stdout);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }


    /** ─────────────────────────────────
    *   Shutdown
    *   ─────────────────────────────────
    */
    std::printf("\nShutting down...\n");

    // Stop the HTTP server first, so no request reaches the state machine during teardown,
    // then let the state machine disable the motors through STATE_DISABLING.
    httpServer.reset();

    stateMachine->switchOff();
    for (int i = 0; (i < 150) && (stateMachine->getState() != StateMachine::STATE_OFF) && (stateMachine->getState() != StateMachine::STATE_ERROR); i++) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Tear down the state machine first: its destructor stops and joins the
    // PolicyThread (which reads the IMU and writes to the axes every cycle) and
    // releases the PolicyRunner's ONNX Runtime session, before the IMU and axes
    // it depends on are released below. Order matters here.
    stateMachine.reset();


    // Shut down the motors. CAN writes can be dropped (bus congestion, transient
    // errors), so retry each stop command until it's actually written rather than
    // firing it once and hoping - a lost stop frame otherwise leaves the motor
    // running at its last commanded setpoint indefinitely.
    constexpr int kStopMaxAttempts = 5;
    constexpr auto kStopRetryDelay = std::chrono::milliseconds(5);
    auto sendUntilOk = [kStopRetryDelay](auto&& fn) {
        for (int attempt = 0; attempt < kStopMaxAttempts; ++attempt) {
            if (fn()) return;
            std::this_thread::sleep_for(kStopRetryDelay);
        }
    };

    for (auto* ax : axes){
        if (!ax) continue;
        sendUntilOk([ax]{ return ax->disable(); });
    }

    // Stop the CAN bus RX thread before the axis objects (which it still
    // dispatches frames to via processFrame()) go out of scope below.
    // `bus` is declared before the axes, so it would otherwise be destroyed
    // last, letting the RX thread call a pure virtual on already-destroyed
    // axis objects.
    bus.stop();

    std::printf("Done.\n");
    return 0;

}