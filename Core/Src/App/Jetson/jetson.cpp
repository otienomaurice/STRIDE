/*
 * Jetson.cpp
 *
 *  Created on: May 15, 2026
 *      Author: otienom
 */

#include "jetson.hpp"
#include "../System_State/System_state.hpp"

extern "C" {
#include "usart.h"
}

#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>

namespace jetson {

Jetson::Jetson()
    : m_huart(&huart6),
      m_rxIndex(0U),
      m_rxByte(0U),
      m_commandReady(false)
{
    std::memset(m_rxBuffer, 0, RX_BUFFER_SIZE);
}

bool Jetson::init()
{
    if (m_huart == nullptr) {
        printf("[Jetson Init] FAILED: UART handle is null\r\n");
        return false;
    }

    std::memset(m_rxBuffer, 0, RX_BUFFER_SIZE);
    m_rxIndex = 0U;
    m_rxByte = 0U;
    m_commandReady = false;

    /*
     * Do not mark Jetson connected at startup.
     * Connection becomes true only after a valid command is received.
     */
    m_lastRxTick = 0U;
    m_lastTxTick = HAL_GetTick();

    system_state::SystemState::setJetsonConnected(false);
    system_state::SystemState::updateJetsonRxTick(m_lastRxTick);
    system_state::SystemState::updateJetsonTxTick(m_lastTxTick);

    restartReceiveInterrupt();

    printf("[Jetson Init] OK, USART6 RX interrupt started\r\n");

    return true;
}

void Jetson::tick()
{
    processReceivedCommand();

    const std::uint32_t now = HAL_GetTick();

    if ((now - m_lastTxTick) >= FEEDBACK_PERIOD_MS) {
        sendFeedback();
    }

    system_state::SystemState::setJetsonConnected(isConnected());
}

void Jetson::restartReceiveInterrupt()
{
    if (m_huart == nullptr) {
        printf("[Jetson RX Arm] FAILED: UART handle is null\r\n");
        return;
    }

    const HAL_StatusTypeDef status =
        HAL_UART_Receive_IT(m_huart, &m_rxByte, 1U);

    if (status != HAL_OK) {
        printf("[Jetson RX Arm] FAILED status=%d error=0x%08lX\r\n",
               static_cast<int>(status),
               static_cast<unsigned long>(HAL_UART_GetError(m_huart)));
    }
}

std::uint8_t Jetson::receivedByte() const
{
    return m_rxByte;
}

void Jetson::handleReceivedByte(std::uint8_t byte)
{
    const char c = static_cast<char>(byte);

    /*
     * A full command line is already waiting for tick() to process it.
     * Do not append new bytes into m_rxBuffer yet, otherwise the completed
     * command can be corrupted before processReceivedCommand() copies it.
     */
    if (m_commandReady) {
        return;
    }

    if (c == '\r') {
        return;
    }

    if (c == '\n') {
        m_rxBuffer[m_rxIndex] = '\0';
        m_commandReady = true;
        return;
    }

    if (m_rxIndex < (RX_BUFFER_SIZE - 1U)) {
        m_rxBuffer[m_rxIndex++] = c;
    } else {
        printf("[Jetson RX] Buffer overflow. Dropping partial command.\r\n");

        m_rxIndex = 0U;
        std::memset(m_rxBuffer, 0, RX_BUFFER_SIZE);
        m_commandReady = false;
    }
}

bool Jetson::processReceivedCommand()
{
    if (!m_commandReady) {
        return false;
    }

    char localBuffer[RX_BUFFER_SIZE];
    std::memset(localBuffer, 0, RX_BUFFER_SIZE);
    std::strncpy(localBuffer, m_rxBuffer, RX_BUFFER_SIZE - 1U);

    m_rxIndex = 0U;
    std::memset(m_rxBuffer, 0, RX_BUFFER_SIZE);
    m_commandReady = false;

    if (!parseCommand(localBuffer)) {
        printf("[Jetson RX] command parse failed: %s\r\n", localBuffer);
        return false;
    }

    printf("[Jetson RX] command parsed and pushed to SystemState\r\n");

    m_lastRxTick = HAL_GetTick();

    system_state::SystemState::updateJetsonRxTick(m_lastRxTick);
    system_state::SystemState::setJetsonConnected(true);

    return true;
}

bool Jetson::parseCommand(const char* msg)
{
    if (msg == nullptr) {
        return false;
    }

    if (std::strcmp(msg, "BAT_FULL") == 0) {
        system_state::SystemState::requestResetCapacityToFull();
        return true;
    }

    /*
     * Expected:
     * left_mph,right_mph,enable_left,enable_right,brake_left,brake_right,battery_full_flag,direction_left,direction_right
     *
     * Example:
     * 1.000,1.000,1,1,0,0,0,0,0
     */

    char buffer[RX_BUFFER_SIZE];
    std::memset(buffer, 0, sizeof(buffer));
    std::strncpy(buffer, msg, sizeof(buffer) - 1U);

    float speedLeftMph = 0.0f;
    float speedRightMph = 0.0f;

    int enableLeft = 0;
    int enableRight = 0;

    int brakeLeft = 1;
    int brakeRight = 1;

    int batteryFullFlag = 0;

    int directionLeft = 0;
    int directionRight = 0;

    char* token = std::strtok(buffer, ",");

    int field = 0;

    while (token != nullptr) {
        switch (field) {
            case 0:
                speedLeftMph = std::strtof(token, nullptr);
                break;

            case 1:
                speedRightMph = std::strtof(token, nullptr);
                break;

            case 2:
                enableLeft = static_cast<int>(std::strtol(token, nullptr, 10));
                break;

            case 3:
                enableRight = static_cast<int>(std::strtol(token, nullptr, 10));
                break;

            case 4:
                brakeLeft = static_cast<int>(std::strtol(token, nullptr, 10));
                break;

            case 5:
                brakeRight = static_cast<int>(std::strtol(token, nullptr, 10));
                break;

            case 6:
                batteryFullFlag = static_cast<int>(std::strtol(token, nullptr, 10));
                break;

            case 7:
                directionLeft = static_cast<int>(std::strtol(token, nullptr, 10));
                break;

            case 8:
                directionRight = static_cast<int>(std::strtol(token, nullptr, 10));
                break;

            default:
                break;
        }

        field++;
        token = std::strtok(nullptr, ",");
    }

    if (field != 9) {
        return false;
    }

    system_state::MotorCommand command{};

    command.speedLeft = speedLeftMph;
    command.speedRight = speedRightMph;

    command.enableLeft = enableLeft != 0;
    command.enableRight = enableRight != 0;

    command.brakeLeft = brakeLeft != 0;
    command.brakeRight = brakeRight != 0;

    command.directionLeft = directionLeft != 0
        ? system_state::Direction::Reverse
        : system_state::Direction::Forward;

    command.directionRight = directionRight != 0
        ? system_state::Direction::Reverse
        : system_state::Direction::Forward;

    command.commandValid = true;

    system_state::SystemState::setMotorCommand(command);

    if (batteryFullFlag != 0) {
        system_state::SystemState::requestResetCapacityToFull();
    }

    return true;
}

std::string Jetson::buildFeedbackString() const
{
    const auto battery = system_state::SystemState::getBatteryState();
    const auto motorFeedback = system_state::SystemState::getMotorFeedback();
    const auto sensors = system_state::SystemState::getSensorState();
    const auto userInput = system_state::SystemState::getUserInputState();
    const auto controlCluster = system_state::SystemState::getControlClusterState();

    const int controlMode = static_cast<int>(controlCluster.mode);
    const int controlValid = controlCluster.valid ? 1 : 0;

    char local[192];

    const int len = std::snprintf(
        local,
        sizeof(local),
        "FB,%.2f,%.2f,%.2f,%.2f,%d,%d,%.2f,%.2f,%.2f,%d,%d,%d\r\n",
        battery.percent,
        battery.realtimeCapacity_mAh,
        motorFeedback.speedLeft,
        motorFeedback.speedRight,
        motorFeedback.faultLeft ? 1 : 0,
        motorFeedback.faultRight ? 1 : 0,
        userInput.leftUserBrake,
        userInput.rightUserBrake,
        sensors.frontDistance,
        static_cast<int>(sensors.frontStatus),
        controlMode,
        controlValid
    );

    if (len <= 0 || len >= static_cast<int>(sizeof(local))) {
        return std::string{};
    }

    return std::string(local);
}

bool Jetson::sendFeedback()
{
    if (m_huart == nullptr) {
        return false;
    }

    const std::string feedback = buildFeedbackString();

    if (feedback.empty()) {
        return false;
    }

    const HAL_StatusTypeDef status = HAL_UART_Transmit(
        m_huart,
        reinterpret_cast<std::uint8_t*>(const_cast<char*>(feedback.c_str())),
        static_cast<std::uint16_t>(feedback.length()),
        20U
    );

    if (status == HAL_OK) {
        m_lastTxTick = HAL_GetTick();
        system_state::SystemState::updateJetsonTxTick(m_lastTxTick);
        return true;
    }

    return false;
}

bool Jetson::isConnected(std::uint32_t timeoutMs) const
{
    if (m_lastRxTick == 0U) {
        return false;
    }

    return (HAL_GetTick() - m_lastRxTick) <= timeoutMs;
}

std::uint32_t Jetson::lastReceiveTime() const
{
    return m_lastRxTick;
}

} // namespace jetsonp
