/*
 * Jetson.hpp
 *
 *  Created on: May 15, 2026
 *      Author: otienom
 */

#ifndef SRC_APP_JETSON_JETSON_HPP_
#define SRC_APP_JETSON_JETSON_HPP_

#include "main.h"
#include <cstdint>
#include <string>

namespace jetson {

class Jetson {
public:
    Jetson();

    /**
     * @brief Initialize Jetson UART communication.
     *
     * Starts USART6 interrupt-based receive.
     *
     * @return true if initialization succeeds.
     */
    bool init();

    /**
     * @brief Run Jetson communication task.
     *
     * This processes completed received command lines and periodically sends
     * feedback to Jetson.
     */
    void tick();

    /**
     * @brief Handle one received USART6 byte.
     *
     * Called from the UART RX complete callback through run_jetson.cpp.
     *
     * @param byte Received UART byte.
     */
    void handleReceivedByte(std::uint8_t byte);

    /**
     * @brief Restart interrupt receive for one USART6 byte.
     */
    void restartReceiveInterrupt();

    /**
     * @brief Get latest received byte from HAL_UART_Receive_IT().
     *
     * @return Latest received byte.
     */
    std::uint8_t receivedByte() const;

    /**
     * @brief Send feedback string to Jetson.
     *
     * @return true if HAL transmit succeeds.
     */
    bool sendFeedback();

    /**
     * @brief Check whether Jetson has sent data recently.
     *
     * @param timeoutMs Connection timeout in milliseconds.
     * @return true if last received command is within timeout.
     */
    bool isConnected(std::uint32_t timeoutMs = 500U) const;

    /**
     * @brief Get last received command tick.
     *
     * @return HAL tick of last valid received command.
     */
    std::uint32_t lastReceiveTime() const;

private:
    UART_HandleTypeDef* m_huart;

    static constexpr std::uint16_t RX_BUFFER_SIZE = 128U;
    static constexpr std::uint32_t FEEDBACK_PERIOD_MS = 100U;

    /*
     * Expected Jetson command:
     *
     * left_mph,right_mph,enable_left,enable_right,brake_left,brake_right,battery_full_flag,direction_left,direction_right\r\n
     *
     * Example:
     *
     * 1.200,1.200,1,1,0,0,0,0,0\r\n
     */
    char m_rxBuffer[RX_BUFFER_SIZE];
    std::uint16_t m_rxIndex = 0U;

    std::uint8_t m_rxByte = 0U;
    volatile bool m_commandReady = false;

    std::uint32_t m_lastRxTick = 0U;
    std::uint32_t m_lastTxTick = 0U;

    bool processReceivedCommand();
    bool parseCommand(const char* msg);
    std::string buildFeedbackString() const;
};

} // namespace jetson

#endif /* SRC_APP_JETSON_JETSON_HPP_ */
