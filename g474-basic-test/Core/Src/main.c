/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : AGV differential-drive closed-loop firmware MVP
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "gpio.h"
#include "tim.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  CMD_STOP = 0,
  CMD_FORWARD,
  CMD_BACKWARD,
  CMD_LEFT,
  CMD_RIGHT
} MotionCommand;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LEFT_ENC_DIR                       1
#define RIGHT_ENC_DIR                     -1

/* Set either value to 1 if that motor's installed direction is reversed. */
#define LEFT_MOTOR_INVERT                  0
#define RIGHT_MOTOR_INVERT                 0

#define LEFT_IN1_GPIO_Port                 GPIOA
#define LEFT_IN1_Pin                       GPIO_PIN_1
#define LEFT_IN2_GPIO_Port                 GPIOA
#define LEFT_IN2_Pin                       GPIO_PIN_4
#define RIGHT_IN1_GPIO_Port                GPIOB
#define RIGHT_IN1_Pin                      GPIO_PIN_0
#define RIGHT_IN2_GPIO_Port                GPIOB
#define RIGHT_IN2_Pin                      GPIO_PIN_5
#define MOTOR_STBY_GPIO_Port               GPIOA
#define MOTOR_STBY_Pin                     GPIO_PIN_6

#define LEFT_PWM_TIMER                     htim3
#define LEFT_PWM_CHANNEL                   TIM_CHANNEL_1
#define RIGHT_PWM_TIMER                    htim2
#define RIGHT_PWM_CHANNEL                  TIM_CHANNEL_3

#define PWM_COMMAND_MAX                    400
#define PWM_COMMAND_FULL_SCALE             1000
#define CONTROL_PERIOD_MS                  50U
#define STATUS_PERIOD_MS                   500U

#define BASE_SPEED_INITIAL                 16
#define BASE_SPEED_MIN                     2
#define BASE_SPEED_MAX                     50
#define BASE_SPEED_STEP                    2

/* PI gains are deliberately conservative for first power-on testing. */
#define SPEED_KP_DEFAULT                   18.0f
#define SPEED_KI_DEFAULT                   1.0f
#define PI_INTEGRAL_PWM_LIMIT              300.0f

/* Existing bench calibration; re-measure after changing wheels/encoders. */
#define LEFT_CAL_DISTANCE_MM               785
#define LEFT_CAL_TICKS                     2036
#define RIGHT_CAL_DISTANCE_MM              780
#define RIGHT_CAL_TICKS                    2041

/* Distance estimation currently prioritizes this measured calibration. */
#define CAL_DISTANCE_MM                    590
#define CAL_AVG_TICKS                      1785

#define UART_RX_BUFFER_SIZE                64U
#define UART_TX_BUFFER_SIZE                1024U
#define UART_FORMAT_BUFFER_SIZE            320U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
volatile int32_t left_count = 0;
volatile int32_t right_count = 0;

static MotionCommand current_command = CMD_STOP;
static int32_t base_speed_ticks_per_50ms = BASE_SPEED_INITIAL;
static int32_t turn_speed_ticks_per_50ms = BASE_SPEED_INITIAL;
static int32_t target_left_ticks_per_50ms = 0;
static int32_t target_right_ticks_per_50ms = 0;

static int32_t left_delta_ticks = 0;
static int32_t right_delta_ticks = 0;
static int32_t left_total_ticks = 0;
static int32_t right_total_ticks = 0;
static int32_t average_ticks = 0;
static int32_t estimated_distance_mm = 0;
static int32_t previous_left_count = 0;
static int32_t previous_right_count = 0;

static float speed_kp = SPEED_KP_DEFAULT;
static float speed_ki = SPEED_KI_DEFAULT;
static float left_integral_pwm = 0.0f;
static float right_integral_pwm = 0.0f;
static int32_t left_pwm = 0;
static int32_t right_pwm = 0;

static uint32_t last_control_tick = 0U;
static uint32_t last_status_tick = 0U;
static uint32_t timed_motion_deadline = 0U;
static uint8_t timed_motion_active = 0U;

static uint8_t uart_rx_byte = 0U;
static uint8_t uart_rx_buffer[UART_RX_BUFFER_SIZE];
static volatile uint16_t uart_rx_head = 0U;
static volatile uint16_t uart_rx_tail = 0U;

static uint8_t uart_tx_buffer[UART_TX_BUFFER_SIZE];
static volatile uint16_t uart_tx_head = 0U;
static volatile uint16_t uart_tx_tail = 0U;
static volatile uint16_t uart_tx_active_len = 0U;
static volatile uint8_t uart_tx_busy = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static int32_t clamp_i32(int32_t value, int32_t minimum, int32_t maximum);
static float clamp_float(float value, float minimum, float maximum);
static int32_t float_to_i32(float value);
static uint32_t pwm_to_compare(TIM_HandleTypeDef *timer, int32_t pwm);
static void motor_set_left(int pwm);
static void motor_set_right(int pwm);
static void motor_set(int left_pwm_value, int right_pwm_value);
static void motor_stop(void);
static void get_encoder_counts(int32_t *left, int32_t *right);
static void reset_pi(void);
static void set_motion_command(MotionCommand command);
static void emergency_stop(void);
static void control_update(void);
static void clear_odometry(void);
static const char *command_name(MotionCommand command);
static void uart_tx_kick(void);
static void uart_tx_enqueue(const uint8_t *data, uint16_t length);
static void uart_tx_enqueue_text(const char *text);
static void uart_printf(const char *format, ...);
static uint8_t uart_rx_get(uint8_t *byte);
static void print_help(void);
static void print_status(uint8_t include_pi);
static void process_command(uint8_t command);
static void app_process(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static int32_t clamp_i32(int32_t value, int32_t minimum, int32_t maximum)
{
  if (value < minimum)
  {
    return minimum;
  }
  if (value > maximum)
  {
    return maximum;
  }
  return value;
}

static float clamp_float(float value, float minimum, float maximum)
{
  if (value < minimum)
  {
    return minimum;
  }
  if (value > maximum)
  {
    return maximum;
  }
  return value;
}

static int32_t float_to_i32(float value)
{
  return (value >= 0.0f) ? (int32_t)(value + 0.5f) : (int32_t)(value - 0.5f);
}

static uint32_t pwm_to_compare(TIM_HandleTypeDef *timer, int32_t pwm)
{
  uint32_t auto_reload = __HAL_TIM_GET_AUTORELOAD(timer);
  uint32_t magnitude = (uint32_t)((pwm < 0) ? -pwm : pwm);
  uint64_t scaled;

  if (magnitude > PWM_COMMAND_MAX)
  {
    magnitude = PWM_COMMAND_MAX;
  }

  scaled = ((uint64_t)magnitude * auto_reload) + (PWM_COMMAND_FULL_SCALE / 2U);
  return (uint32_t)(scaled / PWM_COMMAND_FULL_SCALE);
}

static void motor_set_left(int pwm)
{
  int32_t command = clamp_i32(pwm, -PWM_COMMAND_MAX, PWM_COMMAND_MAX);

#if LEFT_MOTOR_INVERT
  command = -command;
#endif

  if (command > 0)
  {
    HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LEFT_IN1_GPIO_Port, LEFT_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LEFT_IN2_GPIO_Port, LEFT_IN2_Pin, GPIO_PIN_RESET);
  }
  else if (command < 0)
  {
    HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LEFT_IN1_GPIO_Port, LEFT_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LEFT_IN2_GPIO_Port, LEFT_IN2_Pin, GPIO_PIN_SET);
  }
  else
  {
    HAL_GPIO_WritePin(LEFT_IN1_GPIO_Port, LEFT_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LEFT_IN2_GPIO_Port, LEFT_IN2_Pin, GPIO_PIN_RESET);
  }

  __HAL_TIM_SET_COMPARE(&LEFT_PWM_TIMER,
                        LEFT_PWM_CHANNEL,
                        pwm_to_compare(&LEFT_PWM_TIMER, command));
}

static void motor_set_right(int pwm)
{
  int32_t command = clamp_i32(pwm, -PWM_COMMAND_MAX, PWM_COMMAND_MAX);

#if RIGHT_MOTOR_INVERT
  command = -command;
#endif

  if (command > 0)
  {
    HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RIGHT_IN1_GPIO_Port, RIGHT_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RIGHT_IN2_GPIO_Port, RIGHT_IN2_Pin, GPIO_PIN_RESET);
  }
  else if (command < 0)
  {
    HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RIGHT_IN1_GPIO_Port, RIGHT_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RIGHT_IN2_GPIO_Port, RIGHT_IN2_Pin, GPIO_PIN_SET);
  }
  else
  {
    HAL_GPIO_WritePin(RIGHT_IN1_GPIO_Port, RIGHT_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RIGHT_IN2_GPIO_Port, RIGHT_IN2_Pin, GPIO_PIN_RESET);
  }

  __HAL_TIM_SET_COMPARE(&RIGHT_PWM_TIMER,
                        RIGHT_PWM_CHANNEL,
                        pwm_to_compare(&RIGHT_PWM_TIMER, command));
}

static void motor_set(int left_pwm_value, int right_pwm_value)
{
  if ((left_pwm_value == 0) && (right_pwm_value == 0))
  {
    motor_stop();
    return;
  }

  HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_SET);
  motor_set_left(left_pwm_value);
  motor_set_right(right_pwm_value);
}

static void motor_stop(void)
{
  __HAL_TIM_SET_COMPARE(&LEFT_PWM_TIMER, LEFT_PWM_CHANNEL, 0U);
  __HAL_TIM_SET_COMPARE(&RIGHT_PWM_TIMER, RIGHT_PWM_CHANNEL, 0U);

  HAL_GPIO_WritePin(LEFT_IN1_GPIO_Port, LEFT_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LEFT_IN2_GPIO_Port, LEFT_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(RIGHT_IN1_GPIO_Port, RIGHT_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(RIGHT_IN2_GPIO_Port, RIGHT_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_RESET);
}

static void get_encoder_counts(int32_t *left, int32_t *right)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  *left = left_count;
  *right = right_count;
  if (primask == 0U)
  {
    __enable_irq();
  }
}

static void reset_pi(void)
{
  left_integral_pwm = 0.0f;
  right_integral_pwm = 0.0f;
}

static void set_motion_command(MotionCommand command)
{
  current_command = command;
  reset_pi();

  switch (command)
  {
    case CMD_FORWARD:
      target_left_ticks_per_50ms = base_speed_ticks_per_50ms;
      target_right_ticks_per_50ms = base_speed_ticks_per_50ms;
      break;

    case CMD_BACKWARD:
      target_left_ticks_per_50ms = -base_speed_ticks_per_50ms;
      target_right_ticks_per_50ms = -base_speed_ticks_per_50ms;
      break;

    case CMD_LEFT:
      target_left_ticks_per_50ms = -turn_speed_ticks_per_50ms;
      target_right_ticks_per_50ms = turn_speed_ticks_per_50ms;
      break;

    case CMD_RIGHT:
      target_left_ticks_per_50ms = turn_speed_ticks_per_50ms;
      target_right_ticks_per_50ms = -turn_speed_ticks_per_50ms;
      break;

    case CMD_STOP:
    default:
      target_left_ticks_per_50ms = 0;
      target_right_ticks_per_50ms = 0;
      break;
  }
}

static void emergency_stop(void)
{
  timed_motion_active = 0U;
  set_motion_command(CMD_STOP);
  left_pwm = 0;
  right_pwm = 0;
  motor_stop();
}

static void control_update(void)
{
  int32_t left_now;
  int32_t right_now;
  float left_error;
  float right_error;
  float left_output;
  float right_output;

  get_encoder_counts(&left_now, &right_now);

  left_delta_ticks = left_now - previous_left_count;
  right_delta_ticks = right_now - previous_right_count;
  previous_left_count = left_now;
  previous_right_count = right_now;

  left_total_ticks += left_delta_ticks;
  right_total_ticks += right_delta_ticks;
  average_ticks = (int32_t)(((int64_t)left_total_ticks + right_total_ticks) / 2);
  estimated_distance_mm = (int32_t)(((int64_t)average_ticks * CAL_DISTANCE_MM) /
                                    CAL_AVG_TICKS);

  if (current_command == CMD_STOP)
  {
    reset_pi();
    left_pwm = 0;
    right_pwm = 0;
    motor_stop();
    return;
  }

  left_error = (float)(target_left_ticks_per_50ms - left_delta_ticks);
  right_error = (float)(target_right_ticks_per_50ms - right_delta_ticks);

  left_integral_pwm = clamp_float(left_integral_pwm + (speed_ki * left_error),
                                  -PI_INTEGRAL_PWM_LIMIT,
                                  PI_INTEGRAL_PWM_LIMIT);
  right_integral_pwm = clamp_float(right_integral_pwm + (speed_ki * right_error),
                                   -PI_INTEGRAL_PWM_LIMIT,
                                   PI_INTEGRAL_PWM_LIMIT);

  left_output = (speed_kp * left_error) + left_integral_pwm;
  right_output = (speed_kp * right_error) + right_integral_pwm;

  left_pwm = clamp_i32(float_to_i32(left_output),
                       -PWM_COMMAND_MAX,
                       PWM_COMMAND_MAX);
  right_pwm = clamp_i32(float_to_i32(right_output),
                        -PWM_COMMAND_MAX,
                        PWM_COMMAND_MAX);
  motor_set(left_pwm, right_pwm);
}

static void clear_odometry(void)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  left_count = 0;
  right_count = 0;
  if (primask == 0U)
  {
    __enable_irq();
  }

  previous_left_count = 0;
  previous_right_count = 0;
  left_delta_ticks = 0;
  right_delta_ticks = 0;
  left_total_ticks = 0;
  right_total_ticks = 0;
  average_ticks = 0;
  estimated_distance_mm = 0;
}

static const char *command_name(MotionCommand command)
{
  switch (command)
  {
    case CMD_FORWARD:
      return "forward";
    case CMD_BACKWARD:
      return "backward";
    case CMD_LEFT:
      return "left";
    case CMD_RIGHT:
      return "right";
    case CMD_STOP:
    default:
      return "stop";
  }
}

static void uart_tx_kick(void)
{
  uint16_t length;

  if ((uart_tx_busy != 0U) || (uart_tx_head == uart_tx_tail))
  {
    return;
  }

  if (uart_tx_head > uart_tx_tail)
  {
    length = uart_tx_head - uart_tx_tail;
  }
  else
  {
    length = UART_TX_BUFFER_SIZE - uart_tx_tail;
  }

  uart_tx_active_len = length;
  uart_tx_busy = 1U;
  if (HAL_UART_Transmit_IT(&huart3, &uart_tx_buffer[uart_tx_tail], length) != HAL_OK)
  {
    uart_tx_busy = 0U;
    uart_tx_active_len = 0U;
  }
}

static void uart_tx_enqueue(const uint8_t *data, uint16_t length)
{
  uint16_t used;
  uint16_t free_space;
  uint16_t index;

  if (uart_tx_head >= uart_tx_tail)
  {
    used = uart_tx_head - uart_tx_tail;
  }
  else
  {
    used = UART_TX_BUFFER_SIZE - uart_tx_tail + uart_tx_head;
  }
  free_space = UART_TX_BUFFER_SIZE - used - 1U;

  if (length > free_space)
  {
    length = free_space;
  }

  for (index = 0U; index < length; index++)
  {
    uart_tx_buffer[uart_tx_head] = data[index];
    uart_tx_head = (uart_tx_head + 1U) % UART_TX_BUFFER_SIZE;
  }

  uart_tx_kick();
}

static void uart_tx_enqueue_text(const char *text)
{
  size_t length = strlen(text);

  if (length > 0xFFFFU)
  {
    length = 0xFFFFU;
  }
  uart_tx_enqueue((const uint8_t *)text, (uint16_t)length);
}

static void uart_printf(const char *format, ...)
{
  char buffer[UART_FORMAT_BUFFER_SIZE];
  int length;
  va_list arguments;

  va_start(arguments, format);
  length = vsnprintf(buffer, sizeof(buffer), format, arguments);
  va_end(arguments);

  if (length <= 0)
  {
    return;
  }
  if (length >= (int)sizeof(buffer))
  {
    length = (int)sizeof(buffer) - 1;
  }

  uart_tx_enqueue((const uint8_t *)buffer, (uint16_t)length);
}

static uint8_t uart_rx_get(uint8_t *byte)
{
  if (uart_rx_head == uart_rx_tail)
  {
    return 0U;
  }

  *byte = uart_rx_buffer[uart_rx_tail];
  uart_rx_tail = (uart_rx_tail + 1U) % UART_RX_BUFFER_SIZE;
  return 1U;
}

static void print_help(void)
{
  uart_tx_enqueue_text(
      "\r\nAGV differential drive commands\r\n"
      "w forward\r\n"
      "x backward\r\n"
      "a turn left\r\n"
      "d turn right\r\n"
      "s stop\r\n"
      "+ speed up\r\n"
      "- speed down\r\n"
      "p print status / PI params\r\n"
      "h help\r\n"
      "legacy: 1-9 timed forward, r status, c clear odometry\r\n\r\n");
}

static void print_status(uint8_t include_pi)
{
  uart_printf("STAT cmd=%s base=%ld target=(%ld,%ld) delta=(%ld,%ld) "
              "pwm=(%ld,%ld) total=(%ld,%ld) avg=%ld dist=%ldmm\r\n",
              command_name(current_command),
              (long)base_speed_ticks_per_50ms,
              (long)target_left_ticks_per_50ms,
              (long)target_right_ticks_per_50ms,
              (long)left_delta_ticks,
              (long)right_delta_ticks,
              (long)left_pwm,
              (long)right_pwm,
              (long)left_total_ticks,
              (long)right_total_ticks,
              (long)average_ticks,
              (long)estimated_distance_mm);

  if (include_pi != 0U)
  {
    uart_printf("PI Kp_x100=%ld Ki_x100=%ld I_limit=%ld control=%lums\r\n",
                (long)float_to_i32(speed_kp * 100.0f),
                (long)float_to_i32(speed_ki * 100.0f),
                (long)float_to_i32(PI_INTEGRAL_PWM_LIMIT),
                (unsigned long)CONTROL_PERIOD_MS);
  }
}

static void process_command(uint8_t command)
{
  if ((command == '\r') || (command == '\n') || (command == ' '))
  {
    return;
  }

  switch (command)
  {
    case 'w':
    case 'W':
      timed_motion_active = 0U;
      set_motion_command(CMD_FORWARD);
      break;

    case 'x':
    case 'X':
      timed_motion_active = 0U;
      set_motion_command(CMD_BACKWARD);
      break;

    case 'a':
    case 'A':
      timed_motion_active = 0U;
      set_motion_command(CMD_LEFT);
      break;

    case 'd':
    case 'D':
      timed_motion_active = 0U;
      set_motion_command(CMD_RIGHT);
      break;

    case 's':
    case 'S':
      emergency_stop();
      uart_tx_enqueue_text("STOP\r\n");
      break;

    case '+':
      base_speed_ticks_per_50ms = clamp_i32(base_speed_ticks_per_50ms + BASE_SPEED_STEP,
                                             BASE_SPEED_MIN,
                                             BASE_SPEED_MAX);
      turn_speed_ticks_per_50ms = base_speed_ticks_per_50ms;
      set_motion_command(current_command);
      uart_printf("base_speed=%ld ticks/50ms\r\n", (long)base_speed_ticks_per_50ms);
      break;

    case '-':
      base_speed_ticks_per_50ms = clamp_i32(base_speed_ticks_per_50ms - BASE_SPEED_STEP,
                                             BASE_SPEED_MIN,
                                             BASE_SPEED_MAX);
      turn_speed_ticks_per_50ms = base_speed_ticks_per_50ms;
      set_motion_command(current_command);
      uart_printf("base_speed=%ld ticks/50ms\r\n", (long)base_speed_ticks_per_50ms);
      break;

    case 'p':
    case 'P':
    case 'r':
    case 'R':
      print_status(1U);
      break;

    case 'h':
    case 'H':
      print_help();
      break;

    case 'c':
    case 'C':
      clear_odometry();
      uart_tx_enqueue_text("Odometry cleared.\r\n");
      break;

    default:
      if ((command >= '1') && (command <= '9'))
      {
        uint32_t duration_ms = (uint32_t)(command - '0') * 1000U;

        set_motion_command(CMD_FORWARD);
        timed_motion_deadline = HAL_GetTick() + duration_ms;
        timed_motion_active = 1U;
        uart_printf("Legacy timed forward: %c s\r\n", command);
      }
      else
      {
        uart_tx_enqueue_text("Unknown command; send h for help.\r\n");
      }
      break;
  }
}

static void app_process(void)
{
  uint8_t command;
  uint32_t now;

  while (uart_rx_get(&command) != 0U)
  {
    process_command(command);
  }

  now = HAL_GetTick();

  if ((timed_motion_active != 0U) &&
      ((int32_t)(now - timed_motion_deadline) >= 0))
  {
    emergency_stop();
    uart_tx_enqueue_text("Timed motion complete.\r\n");
  }

  if ((uint32_t)(now - last_control_tick) >= CONTROL_PERIOD_MS)
  {
    last_control_tick = now;
    control_update();
  }

  if ((uint32_t)(now - last_status_tick) >= STATUS_PERIOD_MS)
  {
    last_status_tick = now;
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
    print_status(0U);
  }

  uart_tx_kick();
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART3_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();

  /* USER CODE BEGIN 2 */
  if (HAL_TIM_PWM_Start(&LEFT_PWM_TIMER, LEFT_PWM_CHANNEL) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Start(&RIGHT_PWM_TIMER, RIGHT_PWM_CHANNEL) != HAL_OK)
  {
    Error_Handler();
  }

  motor_stop();
  get_encoder_counts(&previous_left_count, &previous_right_count);

  HAL_NVIC_SetPriority(USART3_IRQn, 1U, 0U);
  HAL_NVIC_EnableIRQ(USART3_IRQn);
  if (HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1U) != HAL_OK)
  {
    Error_Handler();
  }

  last_control_tick = HAL_GetTick();
  last_status_tick = HAL_GetTick();
  print_help();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    app_process();
  /* USER CODE END WHILE */

  /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;

  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType =
      RCC_CLOCKTYPE_HCLK |
      RCC_CLOCKTYPE_SYSCLK |
      RCC_CLOCKTYPE_PCLK1 |
      RCC_CLOCKTYPE_PCLK2;

  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_8) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GPIO_PIN_7)
  {
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) == GPIO_PIN_SET)
    {
      left_count += LEFT_ENC_DIR;
    }
    else
    {
      left_count -= LEFT_ENC_DIR;
    }
  }
  else if (GPIO_Pin == GPIO_PIN_1)
  {
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0) == GPIO_PIN_SET)
    {
      right_count += RIGHT_ENC_DIR;
    }
    else
    {
      right_count -= RIGHT_ENC_DIR;
    }
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
  {
    uint16_t next_head = (uart_rx_head + 1U) % UART_RX_BUFFER_SIZE;

    if (next_head != uart_rx_tail)
    {
      uart_rx_buffer[uart_rx_head] = uart_rx_byte;
      uart_rx_head = next_head;
    }

    (void)HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1U);
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
  {
    uart_tx_tail = (uart_tx_tail + uart_tx_active_len) % UART_TX_BUFFER_SIZE;
    uart_tx_active_len = 0U;
    uart_tx_busy = 0U;
    uart_tx_kick();
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
  {
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    (void)HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1U);
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();

  while (1)
  {
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
    HAL_Delay(100);
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
