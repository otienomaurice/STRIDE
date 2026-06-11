/*
 * run_jetson.cpp
 *
 *  Created on: May 19, 2026
 *      Author: otienom
 *
 *  Purpose:
 *  Runner layer for Jetson communication.
 *
 *  This matches the working UART4 test structure:
 *  - RX interrupt only queues one received byte
 *  - RX interrupt immediately restarts receive
 *  - globalTick processes queued bytes later
 *  - Jetson driver parses completed lines and updates SystemState
 */

#include "run_jetson.hpp"
#include "jetson.hpp"
#include "main.h"

extern "C" {
#include "usart.h"
}

#include <cstdio>
#include <cstdint>

namespace jetson {

static Jetson jetson_;
static bool initialized_ = false;

/*
 * USART6 RX ring buffer.
 *
 * Bytes are written from interrupt context and read from runJetsonTick().
 * This prevents parsing/printing inside HAL_UART_RxCpltCallback().
 */
static constexpr std::uint16_t RX_BUFFER_SIZE = 256U;

static volatile std::uint8_t rxBuffer_[RX_BUFFER_SIZE];
static volatile std::uint16_t rxHead_ = 0U;
static volatile std::uint16_t rxTail_ = 0U;

static volatile std::uint32_t rxCompleteCount_ = 0U;
static volatile std::uint32_t rxOverflowCount_ = 0U;
static volatile std::uint32_t rxErrorCount_ = 0U;

static std::uint32_t lastStatusPrintMs_ = 0U;

static void queueRxByte(std::uint8_t byte)
{
    const std::uint16_t nextHead =
        static_cast<std::uint16_t>((rxHead_ + 1U) % RX_BUFFER_SIZE);

    if (nextHead != rxTail_) {
        rxBuffer_[rxHead_] = byte;
        rxHead_ = nextHead;
    }
    else {
        /*
         * Buffer full. Drop the byte and count overflow.
         */
        rxOverflowCount_++;
    }
}

static bool readQueuedByte(std::uint8_t* byte)
{
    if (byte == nullptr) {
        return false;
    }

    if (rxHead_ == rxTail_) {
        return false;
    }

    *byte = rxBuffer_[rxTail_];

    rxTail_ =
        static_cast<std::uint16_t>((rxTail_ + 1U) % RX_BUFFER_SIZE);

    return true;
}

static void processQueuedBytes()
{
    std::uint8_t byte = 0U;

    /*
     * Process received USART6 bytes in normal loop context.
     * This is where we feed bytes into the Jetson command line parser.
     */
    while (readQueuedByte(&byte)) {
        jetson_.handleReceivedByte(byte);
    }
}

void runJetsonInit()
{
    rxHead_ = 0U;
    rxTail_ = 0U;
    rxCompleteCount_ = 0U;
    rxOverflowCount_ = 0U;
    rxErrorCount_ = 0U;

    initialized_ = jetson_.init();

    printf("[Jetson Runner] initialized=%d\r\n",
           initialized_ ? 1 : 0);
}

void runJetsonTick()
{
    const std::uint32_t now = HAL_GetTick();

    /*
     * First process all queued RX bytes.
     * This may complete a command line inside Jetson.
     */
    if (initialized_) {
        processQueuedBytes();

        /*
         * Jetson tick parses completed command lines,
         * updates SystemState, and sends feedback.
         */
        jetson_.tick();
    }

    /*
     * Short health print only. No byte spam.
     */
    if ((now - lastStatusPrintMs_) >= 5000U) {
        lastStatusPrintMs_ = now;

        printf("[Jetson Runner] initialized=%d rxComplete=%lu rxOverflow=%lu rxError=%lu\r\n",
               initialized_ ? 1 : 0,
               static_cast<unsigned long>(rxCompleteCount_),
               static_cast<unsigned long>(rxOverflowCount_),
               static_cast<unsigned long>(rxErrorCount_));
    }
}

void runJetsonHandleRxComplete()
{
    if (!initialized_) {
        return;
    }

    rxCompleteCount_++;

    /*
     * Get the byte that HAL_UART_Receive_IT() just filled.
     */
    const std::uint8_t byte = jetson_.receivedByte();

    /*
     * Queue only.
     * Do not parse.
     * Do not print.
     * Do not transmit.
     */
    queueRxByte(byte);

    /*
     * Immediately restart USART6 receive for the next byte.
     */
    jetson_.restartReceiveInterrupt();
}

void runJetsonHandleRxError()
{
    rxErrorCount_++;

    /*
     * Recover USART6 receive state.
     * Do not print from the UART error callback.
     */
    HAL_UART_AbortReceive(&huart6);

    __HAL_UART_CLEAR_OREFLAG(&huart6);
    __HAL_UART_CLEAR_NEFLAG(&huart6);
    __HAL_UART_CLEAR_FEFLAG(&huart6);
    __HAL_UART_CLEAR_PEFLAG(&huart6);

    if (!initialized_) {
        return;
    }

    jetson_.restartReceiveInterrupt();
}

} // namespace jetson
