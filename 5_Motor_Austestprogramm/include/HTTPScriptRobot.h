/*
* HTTPScriptRobot.h
* Copyright (c) 2026, ZHAW
* All rights reserved.
*
* Author: Lukas Stüssi (stki)
*/

#pragma once

#include <array>
#include <string>
#include <vector>
#include "HTTPScript.h"
#include "StateMachine.h"
#include "CubeMarsAxis.h"


/**
 * The <code>HTTPScriptRobot</code> class implements the <code>/cgi-bin/robot</code> script
 * of the web interface. It accepts the commands <code>state=off|on|moveJoints|reset</code>
 * and returns the state of the robot and of its axes as xml.
 */
class HTTPScriptRobot : public HTTPScript {

    public:

                        HTTPScriptRobot(StateMachine* stateMachine, std::array<CubeMarsAxis*, StateMachine::NUMBER_OF_ARMS> axes);
        virtual         ~HTTPScriptRobot();
        std::string     call(std::vector<std::string> names, std::vector<std::string> values);

    private:

        StateMachine*                                               stateMachine_;
        std::array<CubeMarsAxis*, StateMachine::NUMBER_OF_ARMS>     axes_;
};
