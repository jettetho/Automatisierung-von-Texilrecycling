/*
* HTTPScriptRobot.cpp
* Copyright (c) 2026, ZHAW
* All rights reserved.
*
* Author: Lukas Stüssi (stki)
*/

#include <algorithm>
#include <cstdio>
#include "HTTPScriptRobot.h"


namespace {

std::string escape(const std::string& text) {

    std::string escaped;
    for (char c : text) {

        switch (c) {

            case '<':   escaped += "&lt;";      break;
            case '>':   escaped += "&gt;";      break;
            case '&':   escaped += "&amp;";     break;
            case '"':   escaped += "&quot;";    break;
            default:    escaped += c;           break;
        }
    }

    return escaped;
}

std::string tag(const char* name, const std::string& value) {

    return std::string("<")+name+">"+escape(value)+"</"+name+">";
}

std::string tag(const char* name, float value, int decimals = 3) {

    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%.*f", decimals, value);
    return std::string("<")+name+">"+buffer+"</"+name+">";
}

}

/**
 * Creates the robot http script.
 * @param stateMachine the state machine which receives the commands.
 * @param axes the CubeMars axes of the arms, unused arms may be <code>nullptr</code>.
 */
HTTPScriptRobot::HTTPScriptRobot(StateMachine* stateMachine, std::array<CubeMarsAxis*, StateMachine::NUMBER_OF_ARMS> axes) :
        stateMachine_(stateMachine),
        axes_(axes) {}

/**
 * Deletes the <code>HTTPScriptRobot</code> object.
 */
HTTPScriptRobot::~HTTPScriptRobot() {}

/**
 * Executes the commands passed as arguments and returns the state of the robot as xml.
 * @param names the names of the arguments, e.g. {"state"}.
 * @param values the values of the arguments, e.g. {"on"}.
 */
std::string HTTPScriptRobot::call(std::vector<std::string> names, std::vector<std::string> values) {

    // process commands

    for (size_t i = 0; i < std::min(names.size(), values.size()); i++) {

        if (names[i] != "state") continue;

        if (values[i] == "off") stateMachine_->switchOff();
        else if (values[i] == "on") stateMachine_->switchOn();
        else if (values[i] == "moveJoints") stateMachine_->moveJoints();
        else if (values[i] == "reset") stateMachine_->reset();
    }

    // return the state of the robot

    auto desired = stateMachine_->getDesiredAngles();
    auto home = stateMachine_->getHomeAngles();

    std::string response;

    response += "<state>"+std::to_string(stateMachine_->getState())+"</state>\r\n";
    response += tag("stateName", stateMachine_->getStateName())+"\r\n";
    response += tag("error", stateMachine_->getLastErrorReason())+"\r\n";
    response += "<sine>"+tag("amplitude", StateMachine::SINE_AMPLITUDE*cubemars::RAD_TO_DEG, 1)+tag("frequency", StateMachine::SINE_FREQUENCY, 2)+"</sine>\r\n";

    for (size_t i = 0; i < StateMachine::NUMBER_OF_ARMS; i++) {

        CubeMarsAxis* ax = axes_[i];
        if (!ax) continue;

        response += "<axis>";
        response += tag("name", ax->name());
        response += "<alive>"+std::string(ax->isAlive() ? "1" : "0")+"</alive>";
        response += "<fault>"+std::to_string(static_cast<unsigned>(ax->getFault()))+"</fault>";
        response += tag("actual", ax->getPosition()*cubemars::RAD_TO_DEG, 2);
        response += tag("desired", desired[i]*cubemars::RAD_TO_DEG, 2);
        response += tag("home", home[i]*cubemars::RAD_TO_DEG, 2);
        response += tag("velocity", ax->getVelocity());
        response += tag("torque", ax->getTorque(), 2);
        response += tag("temperature", ax->getTemperature(), 0);
        response += "</axis>\r\n";
    }

    return response;
}
