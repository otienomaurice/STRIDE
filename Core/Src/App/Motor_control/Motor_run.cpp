/*
 * motor_run.cpp
 *
 *  Created on: Mar 4, 2026
 *      Author: otienom
 *
 *  Purpose:
 *  Motor runner for STRIDE.
 *
 *  This file does not create motor commands.
 *  It only runs motor objects so they can:
 *  - Pull commands from SystemState
 *  - Apply commands to motor hardware
 *  - Read motor feedback
 *  - Push feedback back to SystemState
 */

#include "Motor_run.hpp"
#include "Motors.hpp"
#include "main.h"
#include "tim.h"
#include "../System_State/System_state.hpp"
#include <cstdint>
#include <cstdio>

namespace motors {

// Motor objects are created here.
// They represent physical motor channels.
static Motors leftMotor_(Motors::Channel::Left);
static Motors rightMotor_(Motors::Channel::Right);

static bool initialized_ = false;

// TIM15 is on APB2. From your current clock tree, APB2 is not divided,
// so TIM15 counter clock is 64 MHz when Prescaler = 0.
static constexpr std::uint32_t RIGHT_TACH_TIMER_CLOCK_HZ = 64000000U;

/*
 * Button-controlled motor run settings.
 *
 * Sequence:
 * - Program starts with motors stopped
 * - Press Nucleo user button to start
 * - Motors run at 1 mph
 * - Press Nucleo user button again to stop
 * - Motors also stop automatically after 1 minute
 */
static constexpr float TEST_SPEED_MPH = 1.0f;
static constexpr std::uint32_t RUN_TIME_MS = 60000U;
static constexpr std::uint32_t BUTTON_DEBOUNCE_MS = 50U;

static std::uint32_t motorRunStartTick_ = 0U;
static bool runStartedPrinted_ = false;
static bool stoppedPrinted_ = false;

static GPIO_PinState lastButtonRawState_ = GPIO_PIN_RESET;
static GPIO_PinState stableButtonState_ = GPIO_PIN_RESET;
static std::uint32_t lastButtonChangeTick_ = 0U;

enum class ButtonRunState {
  Idle,
  Running
};

static ButtonRunState runState_ = ButtonRunState::Idle;

static bool userButtonPressedEvent()
{
  /*
   * Nucleo blue user button helper.
   *
   * main.h includes stm32h7xx_nucleo.h, so we use the Nucleo BSP button API.
   *
   * BSP_PB_GetState(BUTTON_USER) returns:
   * 1 when pressed
   * 0 when not pressed
   */
  const std::uint32_t now = HAL_GetTick();

  const GPIO_PinState rawState =
      (BSP_PB_GetState(BUTTON_USER) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;

  if (rawState != lastButtonRawState_) {
    lastButtonRawState_ = rawState;
    lastButtonChangeTick_ = now;
  }

  if ((now - lastButtonChangeTick_) >= BUTTON_DEBOUNCE_MS) {
    if (rawState != stableButtonState_) {
      stableButtonState_ = rawState;

      if (stableButtonState_ == GPIO_PIN_SET) {
        return true;
      }
    }
  }

  return false;
}

static void setOneMphTestCommand()
{
  /*
   * Low-speed hardcoded motor test command.
   *
   * speed = 1.0 mph
   * enable = true
   * brake = false
   * direction = Forward
   */
  system_state::MotorCommand command{};

  command.speedLeft = TEST_SPEED_MPH;
  command.speedRight = TEST_SPEED_MPH;

  command.enableLeft = true;
  command.enableRight = true;

  command.brakeLeft = false;
  command.brakeRight = false;

  command.directionLeft = system_state::Direction::Forward;
  command.directionRight = system_state::Direction::Forward;

  command.commandValid = true;

  system_state::SystemState::setMotorCommand(command);
}

static void stopMotors()
{
  /*
   * Stop command.
   *
   * This forces the command in SystemState to a safe stopped state.
   */
  system_state::MotorCommand command =
      system_state::SystemState::getMotorCommand();

  command.speedLeft = 0.0f;
  command.speedRight = 0.0f;

  command.enableLeft = false;
  command.enableRight = false;

  command.brakeLeft = true;
  command.brakeRight = true;

  command.commandValid = true;

  system_state::SystemState::setMotorCommand(command);
}

static bool runTimeExpired()
{
  const std::uint32_t now = HAL_GetTick();
  return ((now - motorRunStartTick_) >= RUN_TIME_MS);
}

void RunMotors_Init()
{
  /*
   * Initialize shared motor hardware.
   *
   * This starts DAC channels and forces DAC outputs to 0 V through Motors::init().
   * It does not write commands to SystemState.
   */
  (void)Motors::init();

  /*
   * Initialize Nucleo blue user button as GPIO input.
   */
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_GPIO);

  /*
   * Start right tach input capture interrupt.
   *
   * Right tach:
   * PE6 -> TIM15_CH2
   */
  (void)HAL_TIM_IC_Start_IT(&htim15, TIM_CHANNEL_2);

  runState_ = ButtonRunState::Idle;
  motorRunStartTick_ = 0U;
  runStartedPrinted_ = false;
  stoppedPrinted_ = false;

  lastButtonRawState_ =
      (BSP_PB_GetState(BUTTON_USER) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;

  stableButtonState_ = lastButtonRawState_;
  lastButtonChangeTick_ = HAL_GetTick();

  /*
   * Force motors to a safe stopped state at startup.
   */
  stopMotors();

  initialized_ = true;

  printf("[Motor Runner] Initialized. Motors stopped. Press Nucleo user button to start 1 mph test.\r\n");
}

void RunMotors_Tick()
{
  if (!initialized_) {
    return;
  }

  const bool buttonPressed = userButtonPressedEvent();

  if (runState_ == ButtonRunState::Idle) {
    /*
     * Motors stay stopped until the Nucleo user button is pressed.
     */
    stopMotors();

    if (buttonPressed) {
      runState_ = ButtonRunState::Running;
      motorRunStartTick_ = HAL_GetTick();
      runStartedPrinted_ = false;
      stoppedPrinted_ = false;
    }

    leftMotor_.tick();
    rightMotor_.tick();
    return;
  }

  if (runState_ == ButtonRunState::Running) {
    /*
     * Run motors at 1 mph until:
     * - Nucleo user button is pressed again
     * - 1 minute expires
     */
    setOneMphTestCommand();

    if (!runStartedPrinted_) {
      runStartedPrinted_ = true;
      printf("[Motor Runner] User button pressed. Running hardcoded 1.0 mph motor test for up to 1 minute.\r\n");
    }

    if (buttonPressed || runTimeExpired()) {
      stopMotors();
      runState_ = ButtonRunState::Idle;

      if (!stoppedPrinted_) {
        stoppedPrinted_ = true;

        if (buttonPressed) {
          printf("[Motor Runner] User button pressed again. Motors stopped.\r\n");
        } else {
          printf("[Motor Runner] 1 minute run complete. Motors stopped.\r\n");
        }
      }

      leftMotor_.tick();
      rightMotor_.tick();
      return;
    }

    leftMotor_.tick();
    rightMotor_.tick();
    return;
  }
}

void RunMotors_RightTachCapture(TIM_HandleTypeDef* htim,
                                std::uint32_t timerChannel,
                                std::uint32_t timerClockHz)
{
  if (!initialized_) {
    return;
  }

  /*
   * Right tach only for now.
   *
   * This reads the timer input-capture value inside the motor driver,
   * calculates measured speed in mph, and pushes it to SystemState.
   */
  rightMotor_.readTachSpeedAndPushToSystemState(
      htim,
      timerChannel,
      timerClockHz);
}

} // namespace motors

extern "C" void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef* htim)
{
  if (htim->Instance == TIM15 &&
      htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
  {
    motors::RunMotors_RightTachCapture(
        htim,
        TIM_CHANNEL_2,
        motors::RIGHT_TACH_TIMER_CLOCK_HZ);
  }
}
