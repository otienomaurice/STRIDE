/*
 * run_jetson.hpp
 *
 *  Created on: May 19, 2026
 *      Author: otienom
 */

#ifndef SRC_APP_JETSON_RUN_JETSON_HPP_
#define SRC_APP_JETSON_RUN_JETSON_HPP_

namespace jetson {

/**
 * @brief Initialize the Jetson runner.
 *
 * This initializes the Jetson UART driver and starts USART6 interrupt receive.
 */
void runJetsonInit();

/**
 * @brief Run the Jetson communication loop.
 *
 * Call this repeatedly from globalTick().
 */
void runJetsonTick();

/**
 * @brief Handle USART6 RX complete interrupt.
 *
 * Called from HAL_UART_RxCpltCallback().
 */
void runJetsonHandleRxComplete();

/**
 * @brief Handle USART6 UART error.
 *
 * Called from HAL_UART_ErrorCallback().
 */
void runJetsonHandleRxError();

} // namespace jetson

#endif /* SRC_APP_JETSON_RUN_JETSON_HPP_ */
