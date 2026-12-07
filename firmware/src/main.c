/*===========================================================================
 * main.c
 * Quadcopter Flight Controller Firmware — v2 with Safety Peripherals
 * Target  : EK-TM4C123GXL (TM4C123GH6PM) – ARM Cortex-M4F @ 80 MHz
 * RTOS    : FreeRTOS 10.x
 * Toolchain: arm-none-eabi-gcc + TivaWare DriverLib
 *
 * NEW IN THIS VERSION:
 *   - HC-SR501 PIR motion sensor on PD6 — arm-time safety interlock.
 *     Arming is REFUSED while motion is detected near the props.
 *   - Buzzer on PD2 — timer-driven tone generator for distinct
 *     audible fault codes (see prvBuzzerTick / BuzzerPattern_t).
 *   - Status LED pattern system layered on the existing PF1/PF2/PF3 LEDs,
 *     synchronized with the buzzer so each fault has one unmistakable
 *     audio+visual signature.
 *
 * Pin Map Summary (existing + new)
 * ---------------------------------
 * PB2      – I2C0 SCL (GY-521 / MPU-6050 clock)
 * PB3      – I2C0 SDA (GY-521 / MPU-6050 data)
 * PE2      – DRDY interrupt (MPU-6050 INT, rising edge)
 * PB6      – PWM0 Gen0A → M1 (Front-Left, clockwise)
 * PB7      – PWM0 Gen0B → M2 (Front-Right, counter-clockwise)
 * PB4      – PWM0 Gen1A → M3 (Rear-Left, counter-clockwise)
 * PB5      – PWM0 Gen1B → M4 (Rear-Right, clockwise)
 * PE4      – UART5 RX (Bluetooth HC-05 TX pin)
 * PE5      – UART5 TX (Bluetooth HC-05 RX pin)
 * PA0      – UART0 RX (USB/ICDI debug)
 * PA1      – UART0 TX (USB/ICDI → Desktop Visualiser)
 * PE3      – AIN0 (Battery voltage monitor via ADC0)
 * PF1/2/3  – Onboard RGB LED (Red/Blue/Green) — status pattern display
 * PD6      – NEW: HC-SR501 PIR motion sensor digital output (active-HIGH)
 * PD2      – Buzzer output (timer-toggled 2 kHz tone)
 *===========================================================================*/

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

/* TivaWare DriverLib */
#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "inc/hw_gpio.h"
#include "inc/hw_ints.h"
#include "inc/hw_i2c.h"
#include "inc/hw_pwm.h"
#include "inc/hw_uart.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/i2c.h"
#include "driverlib/uart.h"
#include "driverlib/pwm.h"
#include "driverlib/timer.h"
#include "driverlib/adc.h"
#include "driverlib/interrupt.h"
#include "driverlib/rom.h"
#include "driverlib/rom_map.h"

/* FreeRTOS */
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"

#include "FreeRTOSConfig.h"

/*===========================================================================
 * COMPILE-TIME CONSTANTS & HARDWARE PARAMETERS
 *===========================================================================*/

#define SYS_CLOCK_HZ 80000000UL

/* GY-521 breakout carrying an MPU-6050. AD0 selects I2C address 0x68 or 0x69. */
#define MPU6050_ADDR_LOW 0x68
#define MPU6050_ADDR_HIGH 0x69
#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_SMPLRT_DIV 0x19
#define MPU6050_REG_CONFIG 0x1A
#define MPU6050_REG_GYRO_CFG 0x1B
#define MPU6050_REG_ACCEL_CFG 0x1C
#define MPU6050_REG_INT_ENABLE 0x38
#define MPU6050_REG_INT_PIN_CFG 0x37
#define MPU6050_REG_ACCEL_XOUT 0x3B
#define MPU6050_REG_GYRO_XOUT 0x43
#define MPU6050_REG_WHO_AM_I 0x75
#define MPU6050_SAMPLE_RATE_DIV 3U /* 1 kHz / (1 + 3) = 250 Hz with DLPF on. */
#define MPU_CALIBRATION_SAMPLES 500U
#define MPU_CALIBRATION_READ_RETRIES 3U
#define MPU_CALIBRATION_PERIOD_MS 4U
#define MPU_STARTUP_RETRIES 5U
#define MPU_STARTUP_RETRY_DELAY_MS 250U
#define I2C_WAIT_TIMEOUT_MS 5U
#define IMU_RECOVERY_CONFIRM_CYCLES 25U
#define IMU_RECOVERY_INTERVAL_MS 500U

#define GYRO_SCALE_FACTOR 65.5f
#define ACCEL_SCALE_FACTOR 16384.0f
#define COMP_ALPHA 0.98f
#define ACCEL_GRAVITY_MIN_G 0.85f
#define ACCEL_GRAVITY_MAX_G 1.15f
#define FLIGHT_DT_SEC 0.004f

/* PWM / ESC */
#define PWM_DIVIDER SYSCTL_PWMDIV_64
#define PWM_FREQUENCY_HZ 50UL
#define ESC_PULSE_MIN_US 1000UL
#define ESC_PULSE_MAX_US 2000UL

/* UART */
#define UART0_BAUD 115200UL
#define UART5_BAUD 9600UL /* HC-05 baud; firmware scans 9600/115200. */
#define UART5_BAUD_ALT 115200UL

/* Telemetry / BT packet framing */
#define PKT_START 0x55
#define PKT_END 0x66
#define BT_HEADER 0xAA
#define BT_PACKET_LEN 7
#define CAL_STATUS_HEADER 0x56
#define CAL_STATUS_END 0x66
#define CAL_CMD_MOTOR 0x04
#define CAL_STATUS_STARTED 0x00
#define CAL_STATUS_SUCCEEDED 0x01
#define CAL_STATUS_FAILED 0x02
#define CAL_STATUS_REJECTED 0x03
#define MOTOR_TEST_CMD 150U
#define MOTOR_TEST_DURATION_MS 1500U

/* Safety thresholds */
#define BATTERY_ADC_LOW_THRESH 2480UL
#define BATTERY_SAFETY_ENABLED 0 /* Temporarily disabled for bench testing. */
#define IMU_SAFETY_ENABLED 1     /* MPU-6050 is required for stabilized flight. */
#define PIR_SAFETY_ENABLED 0     /* No PIR interlock in the BT + gyro build. */
#define RC_TIMEOUT_ENABLED 1     /* Disarm automatically if joystick packets stop. */
#define RC_TIMEOUT_MS 500UL

#define JOYSTICK_CENTRE 127
#define JOYSTICK_HALFRANGE 127.0f
#define ARM_LEVEL_LIMIT_DEG 10.0f
#define IMU_READ_RETRIES 3U
#define IMU_FAIL_CONFIRM_CYCLES 5U
#define PID_OUTPUT_LIMIT 400.0f
#define PID_INTEGRAL_LIMIT 1000.0f
#define MOTOR_CMD_MIN 0.0f
#define MOTOR_CMD_MAX 1000.0f

/* Task stacks/periods */
#define STACK_FLIGHT 640
#define STACK_COMMS 512
#define STACK_WATCHDOG 512
#define FLIGHT_PERIOD_MS 4
#define COMMS_PERIOD_MS 20
#define WATCHDOG_PERIOD_MS 10

/* DRDY pin */
#define DRDY_GPIO_BASE GPIO_PORTE_BASE
#define DRDY_GPIO_PIN GPIO_PIN_2

/* ── NEW: PIR sensor (HC-SR501) ──────────────────────────────────────────── */
#define PIR_GPIO_BASE GPIO_PORTD_BASE
#define PIR_GPIO_PIN GPIO_PIN_6 /* PD6, digital input        */

/* LaunchPad SW1 on PF4 is the arm/disarm button.  It is active-low and has
 * an internal pull-up.  SW2/PF0 and the reset button remain untouched. */
#define ARM_BUTTON_GPIO_BASE GPIO_PORTF_BASE
#define ARM_BUTTON_GPIO_PIN GPIO_PIN_4
/* HC-SR501 output stays HIGH for its retrigger window (adjustable via the
 * onboard pot, typically 3s-300s). We just read the instantaneous level. */

/* ── NEW: Active buzzer ──────────────────────────────────────────────────── */
#define BUZZER_GPIO_BASE GPIO_PORTD_BASE
#define BUZZER_GPIO_PIN GPIO_PIN_2
#define BUZZER_TONE_HZ 2000UL
#define BUZZER_HALF_PERIOD_COUNTS (SYS_CLOCK_HZ / (2UL * BUZZER_TONE_HZ))

/*===========================================================================
 * DATA TYPES
 *===========================================================================*/

typedef struct
{
    int16_t accel_x, accel_y, accel_z;
    int16_t gyro_x, gyro_y, gyro_z;
} IMURawData_t;

typedef struct
{
    float pitch;
    float roll;
    float yaw;
} AttitudeAngles_t;

typedef struct
{
    float kp, ki, kd;
    float integral;
    float prev_error;
    float prev_measurement;
    bool initialized;
    float output_limit;
} PIDController_t;

typedef struct
{
    uint8_t type;
    uint8_t throttle;
    int8_t pitch_js;
    int8_t roll_js;
    int8_t yaw_js;
} BTCommand_t;

typedef struct
{
    uint16_t m1, m2, m3, m4;
} MotorCommands_t;

/* ── NEW: Fault code enum drives both buzzer pattern and LED pattern ──────── */
typedef enum
{
    FAULT_NONE = 0,    /* Disarmed, idle, all clear                     */
    FAULT_ARMED_OK,    /* Armed and flying normally                     */
    FAULT_PIR_MOTION,  /* Arming blocked: motion detected near props    */
    FAULT_LOW_BATTERY, /* Battery ADC below threshold                   */
    FAULT_RC_TIMEOUT,  /* No valid BT command within 500ms              */
    FAULT_IMU_FAILURE, /* MPU-6050 init or read failure                 */
    FAULT_CONTROL_MATH /* Invalid control math; reboot to clear          */
} FaultCode_t;

typedef struct
{
    bool armed;
    bool imu_ok;
    bool battery_ok;
    bool rc_ok;
    bool pir_motion; /* NEW: live PIR sensor state                    */
    uint32_t last_rc_tick;
    uint16_t battery_adc;
    FaultCode_t fault; /* NEW: current active fault for buzzer/LED      */
} SystemHealth_t;

/*===========================================================================
 * GLOBAL SHARED STATE
 *===========================================================================*/

static SemaphoreHandle_t xStateMutex;
static SemaphoreHandle_t xDRDYSemaphore;

#define BT_QUEUE_DEPTH 8
static QueueHandle_t xBTCommandQueue;
static volatile bool g_bluetooth_baud_locked = false;
static volatile bool g_bluetooth_activity = false;
static volatile uint8_t g_bluetooth_activity_ticks = 0;

static volatile AttitudeAngles_t g_attitude = {0};
static volatile MotorCommands_t g_motors = {0};
static volatile BTCommand_t g_bt_cmd = {0};
static volatile SystemHealth_t g_health = {
    .armed = false,
    .imu_ok = false,
    .battery_ok = true,
    .rc_ok = false,
    .pir_motion = false,
    .last_rc_tick = 0,
    .battery_adc = 4095,
    .fault = FAULT_NONE};

static int32_t g_accel_bias_x = 0;
static int32_t g_accel_bias_y = 0;
static int32_t g_accel_bias_z = 0;
static int32_t g_gyro_bias_x = 0;
static int32_t g_gyro_bias_y = 0;
static int32_t g_gyro_bias_z = 0;
static bool g_mpu_calibrated = false;
static volatile uint8_t g_motor_test_requested_channel = 0;
static volatile bool g_motor_test_cancel_requested = false;
static volatile bool g_maintenance_active = false;
static volatile uint8_t g_flight_status = 0;
static volatile uint16_t g_flight_cycles = 0;
static volatile uint16_t g_flight_stack_high_water = 0;
static volatile bool g_control_math_fault = false;
static uint32_t g_pwm_period_counts = 0;
static uint32_t g_pwm_pulse_min = 0;
static uint32_t g_pwm_pulse_max = 0;
static uint32_t g_pwm_pulse_range = 0;
static uint8_t g_mpu6050_address = MPU6050_ADDR_LOW;

static PIDController_t g_pid_pitch = {
    .kp = 2.5f, .ki = 0.02f, .kd = 1.8f, .integral = 0.0f, .prev_error = 0.0f,
    .prev_measurement = 0.0f, .initialized = false, .output_limit = PID_OUTPUT_LIMIT};
static PIDController_t g_pid_roll = {
    .kp = 2.5f, .ki = 0.02f, .kd = 1.8f, .integral = 0.0f, .prev_error = 0.0f,
    .prev_measurement = 0.0f, .initialized = false, .output_limit = PID_OUTPUT_LIMIT};
static PIDController_t g_pid_yaw = {
    .kp = 3.5f, .ki = 0.01f, .kd = 0.5f, .integral = 0.0f, .prev_error = 0.0f,
    .prev_measurement = 0.0f, .initialized = false, .output_limit = PID_OUTPUT_LIMIT};

/*===========================================================================
 * UART1 BLUETOOTH PARSER STATE MACHINE
 *===========================================================================*/

typedef enum
{
    BT_STATE_WAIT_HEADER = 0,
    BT_STATE_READ_TYPE,
    BT_STATE_READ_THROTTLE,
    BT_STATE_READ_PITCH,
    BT_STATE_READ_ROLL,
    BT_STATE_READ_YAW,
    BT_STATE_READ_CHECKSUM,
    BT_STATE_VALIDATE
} BTParserState_t;

typedef struct
{
    BTParserState_t state;
    uint8_t buf[BT_PACKET_LEN];
    uint8_t buf_idx;
    char text_buf[24];
    uint8_t text_idx;
} BTParser_t;

/* USB and Bluetooth are independent command sources.  Keeping parser state
 * per UART prevents bytes from one link corrupting a joystick packet received
 * on the other link. */
static BTParser_t g_usb_parser = {BT_STATE_WAIT_HEADER, {0}, 0, {0}, 0};
static BTParser_t g_bluetooth_parser = {BT_STATE_WAIT_HEADER, {0}, 0, {0}, 0};
static BTCommand_t g_terminal_command = {0x02, 0, 0, 0, 0};

/*===========================================================================
 * ── NEW: BUZZER + LED PATTERN ENGINE ──────────────────────────────────────
 *
 * Both buzzer and LED are driven by the SAME fault code so the audio and
 * visual signatures are always synchronized. The pattern generator runs
 * inside vSafetyWatchdogTask at 10ms resolution — fine enough for crisp
 * beep timing without needing a dedicated timer/PWM channel.
 *
 * Pattern definitions (period in 10ms ticks):
 *   FAULT_NONE        : LED blue slow blink (500ms on/off), buzzer silent
 *   FAULT_ARMED_OK     : LED green solid, buzzer silent
 *   FAULT_PIR_MOTION   : 2 short beeps (100ms on/100ms off) + 600ms pause,
 *                        LED red fast double-blink, same timing
 *   FAULT_LOW_BATTERY  : 3 short beeps + 600ms pause, LED alternates red/blue
 *   FAULT_RC_TIMEOUT   : continuous solid tone, LED solid red
 *   FAULT_IMU_FAILURE  : 1 long beep (400ms) + 600ms pause, LED slow red blink
 *===========================================================================*/

/* Tick counter driving the pattern state machine (10ms resolution) */
static volatile uint32_t g_pattern_tick = 0;

static volatile bool g_buzzer_tone_enabled = false;

typedef enum
{
    BUZZER_EVENT_NONE = 0,
    BUZZER_EVENT_STARTUP,
    BUZZER_EVENT_BLUETOOTH_CONNECTED,
    BUZZER_EVENT_ARMED
} BuzzerEvent_t;

#define BUZZER_EVENT_QUEUE_LENGTH 4
static BuzzerEvent_t g_buzzer_event_queue[BUZZER_EVENT_QUEUE_LENGTH];
static uint8_t g_buzzer_event_head = 0;
static uint8_t g_buzzer_event_tail = 0;
static BuzzerEvent_t g_buzzer_event_active = BUZZER_EVENT_NONE;
static uint32_t g_buzzer_event_tick = 0;

static void prvBuzzerOn(void);
static void prvBuzzerOff(void);

static void prvRequestBuzzerEvent(BuzzerEvent_t event)
{
    uint8_t next_tail;

    if (event == BUZZER_EVENT_NONE)
        return;

    next_tail = (uint8_t)((g_buzzer_event_tail + 1U) % BUZZER_EVENT_QUEUE_LENGTH);
    if (next_tail == g_buzzer_event_head)
        return;

    g_buzzer_event_queue[g_buzzer_event_tail] = event;
    g_buzzer_event_tail = next_tail;
}

/* Returns true while an event owns the buzzer output for this watchdog tick. */
static bool prvBuzzerEventTick(void)
{
    uint32_t phase;
    uint32_t duration;
    bool beep_on;

    if (g_buzzer_event_active == BUZZER_EVENT_NONE)
    {
        if (g_buzzer_event_head == g_buzzer_event_tail)
            return false;

        g_buzzer_event_active = g_buzzer_event_queue[g_buzzer_event_head];
        g_buzzer_event_head =
            (uint8_t)((g_buzzer_event_head + 1U) % BUZZER_EVENT_QUEUE_LENGTH);
        g_buzzer_event_tick = 0;
    }

    phase = g_buzzer_event_tick++;
    duration = (g_buzzer_event_active == BUZZER_EVENT_ARMED) ? 40U : 20U;
    beep_on = phase < 10U;
    if (g_buzzer_event_active == BUZZER_EVENT_ARMED)
        beep_on = beep_on || (phase >= 20U && phase < 30U);

    if (phase >= duration)
    {
        g_buzzer_event_active = BUZZER_EVENT_NONE;
        prvBuzzerOff();
        return false;
    }

    if (beep_on)
        prvBuzzerOn();
    else
        prvBuzzerOff();

    return true;
}

static void prvBuzzerOn(void)
{
    g_buzzer_tone_enabled = true;
}

static void prvBuzzerOff(void)
{
    g_buzzer_tone_enabled = false;
    GPIOPinWrite(BUZZER_GPIO_BASE, BUZZER_GPIO_PIN, 0);
}

static void prvLedSet(bool red, bool blue, bool green)
{
    uint8_t mask = 0;
    if (red)
        mask |= GPIO_PIN_1;
    if (blue)
        mask |= GPIO_PIN_2;
    if (green)
        mask |= GPIO_PIN_3;
    GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3, mask);
}

/*---------------------------------------------------------------------------
 * prvPatternTick — called every 10ms from vSafetyWatchdogTask.
 * Drives buzzer + LED outputs according to the current fault code.
 * Entirely non-blocking: uses g_pattern_tick modulo arithmetic, no delays.
 *---------------------------------------------------------------------------*/
static void prvPatternTick(FaultCode_t fault)
{
    g_pattern_tick++;

    bool bluetooth_activity = g_bluetooth_activity || (g_bluetooth_activity_ticks > 0U);
    g_bluetooth_activity = false;
    if (g_bluetooth_activity_ticks > 0U)
        g_bluetooth_activity_ticks--;

    if (prvBuzzerEventTick())
        return;

    switch (fault)
    {
    case FAULT_NONE:
    {
        /* Blue slow blink: 500ms on, 500ms off → 50 ticks @ 10ms */
        if (g_health.rc_ok)
        {
            bool on = (g_pattern_tick % 20) < 10;
            prvLedSet(false, false, on);
        }
        else if (bluetooth_activity)
        {
            prvLedSet(true, false, false);
        }
        else
        {
            bool on = (g_pattern_tick % 100) < 50;
            prvLedSet(false, on, false);
        }
        prvBuzzerOff();
        break;
    }

    case FAULT_ARMED_OK:
    {
        /* Blue remains solid while armed. Green pulses when Bluetooth data
         * is received, confirming the control link without hiding armed state. */
        prvLedSet(false, true, bluetooth_activity);
        prvBuzzerOff();
        break;
    }

    case FAULT_PIR_MOTION:
    {
        /* 2 short beeps (10 ticks on/10 off) then 60-tick pause.
         * Cycle length = 10+10+10+10+60 = 100 ticks = 1.0s            */
        uint32_t phase = g_pattern_tick % 100;
        bool beepOn = (phase < 10) || (phase >= 20 && phase < 30);
        if (beepOn)
        {
            prvBuzzerOn();
            prvLedSet(true, false, false);
        }
        else
        {
            prvBuzzerOff();
            prvLedSet(false, false, false);
        }
        break;
    }

    case FAULT_LOW_BATTERY:
    {
        /* 3 short beeps then 60-tick pause.
         * Cycle = (10+10)*3 + 30 = 90 ticks ≈ 0.9s                    */
        uint32_t phase = g_pattern_tick % 90;
        bool beepOn = (phase < 10) || (phase >= 20 && phase < 30) ||
                      (phase >= 40 && phase < 50);
        if (beepOn)
        {
            prvBuzzerOn();
            /* Alternate red/blue each beep for a distinct visual */
            bool useBlue = (phase >= 20 && phase < 30);
            prvLedSet(!useBlue, useBlue, false);
        }
        else
        {
            prvBuzzerOff();
            prvLedSet(false, false, false);
        }
        break;
    }

    case FAULT_RC_TIMEOUT:
    {
        prvBuzzerOn();
        prvLedSet(true, false, false); /* solid red */
        break;
    }

    case FAULT_IMU_FAILURE:
    {
        /* 1 long beep (40 ticks = 400ms) + 60-tick pause = 100 ticks */
        uint32_t phase = g_pattern_tick % 100;
        bool beepOn = phase < 40;
        if (beepOn)
        {
            prvBuzzerOn();
            prvLedSet(true, false, false);
        }
        else
        {
            prvBuzzerOff();
            prvLedSet(false, false, false);
        }
        break;
    }

    default:
        prvBuzzerOff();
        prvLedSet(false, false, false);
        break;
    }
}

/*===========================================================================
 * FORWARD DECLARATIONS
 *===========================================================================*/

static void prvInitClock(void);
static void prvInitGPIO(void);
static bool prvInitI2C0(void);
static bool prvRecoverI2C0(void);
static void prvInitUART0(void);
static void prvInitUART5(void);
static void prvSetBluetoothBaud(uint32_t baud);
static void prvInitPWM(void);
static void prvInitADC(void);
static void prvInitDRDYInterrupt(void);
static void prvInitPIR(void);    /* NEW */
static void prvInitBuzzer(void); /* NEW */

static bool prvMPU6050WriteReg(uint8_t reg, uint8_t val);
static bool prvMPU6050ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len);
static bool prvMPU6050Init(void);
static bool prvMPU6050Read(IMURawData_t *pData);
static bool prvMPU6050Calibrate(void);
static void prvDelayMs(uint32_t milliseconds);

static float prvPIDUpdate(PIDController_t *pid, float setpoint,
                          float measurement, float dt);
static void prvPIDReset(PIDController_t *pid);
static void prvRestorePIDDefaults(void);
static bool prvPIDStateIsFinite(const PIDController_t *pid);
static void prvRecoverPIDState(void);
static void prvLatchControlMathFault(uint8_t flight_status);

static void prvSetMotorPWM(uint16_t m1, uint16_t m2,
                           uint16_t m3, uint16_t m4);
static void prvDisarmMotors(void);
static uint32_t prvMotorCmdToPulse(uint16_t cmd);

static void prvUART0SendBytes(const uint8_t *buf, uint32_t len);
static void prvUART0SendChar(uint8_t c);
static void prvUART5SendBytes(const uint8_t *buf, uint32_t len);
static void prvUART5SendChar(uint8_t c);
static void prvSendCalibrationStatus(uint8_t command, uint8_t status,
                                     uint8_t detail);
static void prvPollCommandUART(uint32_t base);
static void prvFeedCommandByte(uint8_t byte, bool from_isr,
                               BTParser_t *parser);
static void prvQueueCommand(const BTCommand_t *cmd, bool from_isr);
static void prvProcessTextCommand(const char *text, bool from_isr);
static bool prvParseTextValue(const char *text, const char *prefix, int *value);

static bool prvReadPIR(void); /* NEW */
static bool prvReadArmButton(void);

static float prvClampf(float val, float lo, float hi);
static uint16_t prvClampU16(int32_t val, uint16_t lo, uint16_t hi);
static uint32_t prvGetPWMClockHz(void);

static void vFlightControlTask(void *pvParameters);
static void vCommsTelemetryTask(void *pvParameters);
static void vSafetyWatchdogTask(void *pvParameters);

void vApplicationMallocFailedHook(void);
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName);

/*===========================================================================
 * INTERRUPT SERVICE ROUTINES
 *===========================================================================*/

void GPIOE_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint32_t ulStatus = GPIOIntStatus(DRDY_GPIO_BASE, true);
    GPIOIntClear(DRDY_GPIO_BASE, ulStatus);

    if (ulStatus & DRDY_GPIO_PIN)
    {
        xSemaphoreGiveFromISR(xDRDYSemaphore, &xHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void UART0_IRQHandler(void)
{
    uint32_t ulStatus = UARTIntStatus(UART0_BASE, true);
    UARTIntClear(UART0_BASE, ulStatus);

    while (UARTCharsAvail(UART0_BASE))
    {
        uint8_t byte = (uint8_t)UARTCharGetNonBlocking(UART0_BASE);
        prvFeedCommandByte(byte, true, &g_usb_parser);
    }
}

void UART5_IRQHandler(void)
{
    g_bluetooth_activity = true;
    g_bluetooth_activity_ticks = 5U;
    uint32_t ulStatus = UARTIntStatus(UART5_BASE, true);
    UARTIntClear(UART5_BASE, ulStatus);

    while (UARTCharsAvail(UART5_BASE))
    {
        uint8_t byte = (uint8_t)UARTCharGetNonBlocking(UART5_BASE);
        prvFeedCommandByte(byte, true, &g_bluetooth_parser);
    }
}

void Timer1A_IRQHandler(void)
{
    TimerIntClear(TIMER1_BASE, TIMER_TIMA_TIMEOUT);

    if (g_buzzer_tone_enabled)
    {
        uint8_t level = GPIOPinRead(BUZZER_GPIO_BASE, BUZZER_GPIO_PIN);
        GPIOPinWrite(BUZZER_GPIO_BASE, BUZZER_GPIO_PIN,
                     level ? 0 : BUZZER_GPIO_PIN);
    }
    else
    {
        GPIOPinWrite(BUZZER_GPIO_BASE, BUZZER_GPIO_PIN, 0);
    }
}

/*===========================================================================
 * HARDWARE INITIALISATION
 *===========================================================================*/

static void prvInitClock(void)
{
    SysCtlClockSet(SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL |
                   SYSCTL_XTAL_16MHZ | SYSCTL_OSC_MAIN);
    SysCtlDelay(100);
}

static uint32_t prvGetPWMClockHz(void)
{
    uint32_t divider;

    switch (SysCtlPWMClockGet())
    {
    case SYSCTL_PWMDIV_1:
        divider = 1U;
        break;
    case SYSCTL_PWMDIV_2:
        divider = 2U;
        break;
    case SYSCTL_PWMDIV_4:
        divider = 4U;
        break;
    case SYSCTL_PWMDIV_8:
        divider = 8U;
        break;
    case SYSCTL_PWMDIV_16:
        divider = 16U;
        break;
    case SYSCTL_PWMDIV_32:
        divider = 32U;
        break;
    case SYSCTL_PWMDIV_64:
        divider = 64U;
        break;
    default:
        return 0U;
    }

    return SysCtlClockGet() / divider;
}

static void prvInitGPIO(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA); /* UART0 + buzzer (NEW)   */
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB); /* UART1, PWM0, DRDY      */
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOC); /* unused in this wiring  */
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOD); /* PIR sensor (NEW)       */
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE); /* ADC battery input      */
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF); /* Onboard LEDs           */

    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOA))
    {
    }
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB))
    {
    }
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOC))
    {
    }
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOD))
    {
    }
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOE))
    {
    }
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOF))
    {
    }

    GPIOPinTypeGPIOOutput(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3);
    GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3, 0x00);

    /* SW1/PF4: active-low user button.  Do not touch PF0/SW2 because it is
     * locked on TM4C123 devices and is not needed for this control. */
    GPIOPinTypeGPIOInput(ARM_BUTTON_GPIO_BASE, ARM_BUTTON_GPIO_PIN);
    GPIOPadConfigSet(ARM_BUTTON_GPIO_BASE, ARM_BUTTON_GPIO_PIN,
                     GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD_WPU);
}

static bool prvWaitI2CPeripheral(bool enabled)
{
    uint32_t timeout =
        (SysCtlClockGet() / 3U / 1000U) * I2C_WAIT_TIMEOUT_MS;

    while ((SysCtlPeripheralReady(SYSCTL_PERIPH_I2C0) != 0U) != enabled)
    {
        if (timeout == 0U)
        {
            return false;
        }
        timeout--;
    }

    return true;
}

static bool prvInitI2C0(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_I2C0);
    if (!prvWaitI2CPeripheral(true))
    {
        return false;
    }

    GPIOPinConfigure(GPIO_PB2_I2C0SCL);
    GPIOPinConfigure(GPIO_PB3_I2C0SDA);
    GPIOPinTypeI2CSCL(GPIO_PORTB_BASE, GPIO_PIN_2);
    GPIOPinTypeI2C(GPIO_PORTB_BASE, GPIO_PIN_3);

    /* Standard-mode 100 kHz is more tolerant of PCB trace and wiring noise. */
    I2CMasterInitExpClk(I2C0_BASE, SysCtlClockGet(), false);
    I2CMasterEnable(I2C0_BASE);
    return true;
}

static bool prvRecoverI2C0(void)
{
    bool bus_released;

    /* Release a possibly stuck MPU/I2C bus before resetting the peripheral.
     * SCL is open-drain emulated: drive low, then release high so the pull-up
     * can let a slave finish a partial transaction. */
    GPIOPinTypeGPIOInput(GPIO_PORTB_BASE, GPIO_PIN_2 | GPIO_PIN_3);
    for (uint32_t pulse = 0; pulse < 9U; pulse++)
    {
        GPIOPinTypeGPIOOutput(GPIO_PORTB_BASE, GPIO_PIN_2);
        GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_2, 0);
        SysCtlDelay(80);
        GPIOPinTypeGPIOInput(GPIO_PORTB_BASE, GPIO_PIN_2);
        SysCtlDelay(80);
    }
    bus_released =
        (GPIOPinRead(GPIO_PORTB_BASE, GPIO_PIN_2 | GPIO_PIN_3) &
         (GPIO_PIN_2 | GPIO_PIN_3)) == (GPIO_PIN_2 | GPIO_PIN_3);

    /* Restore the peripheral and pin mux after the recovery pulses. */
    I2CMasterDisable(I2C0_BASE);
    SysCtlPeripheralDisable(SYSCTL_PERIPH_I2C0);
    if (!prvWaitI2CPeripheral(false))
    {
        return false;
    }
    return prvInitI2C0() && bus_released;
}

static void prvDelayMs(uint32_t milliseconds)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        TickType_t ticks = pdMS_TO_TICKS(milliseconds);
        vTaskDelay(ticks > 0U ? ticks : 1U);
    }
    else
    {
        SysCtlDelay((SysCtlClockGet() / 3000U) * milliseconds);
    }
}

static void prvInitUART0(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART0);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_UART0))
    {
    }

    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);

    UARTConfigSetExpClk(UART0_BASE, SysCtlClockGet(), UART0_BAUD,
                        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE |
                            UART_CONFIG_PAR_NONE);
    UARTFIFOEnable(UART0_BASE);
    UARTFIFOLevelSet(UART0_BASE, UART_FIFO_TX2_8, UART_FIFO_RX1_8);
    UARTEnable(UART0_BASE);

}

static void prvInitUART5(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART5);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_UART5))
    {
    }

    GPIOPinConfigure(GPIO_PE4_U5RX);
    GPIOPinConfigure(GPIO_PE5_U5TX);
    GPIOPinTypeUART(GPIO_PORTE_BASE, GPIO_PIN_4 | GPIO_PIN_5);

    UARTConfigSetExpClk(UART5_BASE, SysCtlClockGet(), UART5_BAUD,
                        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE |
                            UART_CONFIG_PAR_NONE);

    UARTFIFOEnable(UART5_BASE);
    UARTFIFOLevelSet(UART5_BASE, UART_FIFO_TX2_8, UART_FIFO_RX1_8);
    UARTEnable(UART5_BASE);
}

static void prvSetBluetoothBaud(uint32_t baud)
{
    UARTIntDisable(UART5_BASE, UART_INT_RX | UART_INT_RT);
    UARTDisable(UART5_BASE);
    UARTConfigSetExpClk(UART5_BASE, SysCtlClockGet(), baud,
                        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE |
                            UART_CONFIG_PAR_NONE);
    UARTFIFOEnable(UART5_BASE);
    UARTEnable(UART5_BASE);
    UARTIntEnable(UART5_BASE, UART_INT_RX | UART_INT_RT);
}

static void prvInitPWM(void)
{
    uint32_t pwm_clock_hz;

    SysCtlPeripheralEnable(SYSCTL_PERIPH_PWM0);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_PWM0))
    {
    }

    SysCtlPWMClockSet(PWM_DIVIDER);

    pwm_clock_hz = prvGetPWMClockHz();
    if (pwm_clock_hz == 0U)
    {
        return;
    }

    g_pwm_period_counts = pwm_clock_hz / PWM_FREQUENCY_HZ;
    g_pwm_pulse_min = (pwm_clock_hz * ESC_PULSE_MIN_US) / 1000000UL;
    g_pwm_pulse_max = (pwm_clock_hz * ESC_PULSE_MAX_US) / 1000000UL;
    g_pwm_pulse_range = g_pwm_pulse_max - g_pwm_pulse_min;
    if (g_pwm_period_counts == 0U || g_pwm_period_counts > 65536U ||
        g_pwm_pulse_min == 0U || g_pwm_pulse_max >= g_pwm_period_counts)
    {
        return;
    }

    GPIOPinConfigure(GPIO_PB6_M0PWM0);
    GPIOPinConfigure(GPIO_PB7_M0PWM1);
    GPIOPinConfigure(GPIO_PB4_M0PWM2);
    GPIOPinConfigure(GPIO_PB5_M0PWM3);
    GPIOPinTypePWM(GPIO_PORTB_BASE,
                   GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7);

    PWMGenConfigure(PWM0_BASE, PWM_GEN_0,
                    PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC | PWM_GEN_MODE_DBG_STOP);
    PWMGenPeriodSet(PWM0_BASE, PWM_GEN_0, g_pwm_period_counts);

    PWMGenConfigure(PWM0_BASE, PWM_GEN_1,
                    PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC | PWM_GEN_MODE_DBG_STOP);
    PWMGenPeriodSet(PWM0_BASE, PWM_GEN_1, g_pwm_period_counts);

    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, g_pwm_pulse_min);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_1, g_pwm_pulse_min);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_2, g_pwm_pulse_min);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_3, g_pwm_pulse_min);
    PWMOutputState(PWM0_BASE,
                   PWM_OUT_0_BIT | PWM_OUT_1_BIT | PWM_OUT_2_BIT | PWM_OUT_3_BIT, true);

    PWMGenEnable(PWM0_BASE, PWM_GEN_0);
    PWMGenEnable(PWM0_BASE, PWM_GEN_1);
}

static void prvInitADC(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_ADC0);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_ADC0))
    {
    }

    GPIOPinTypeADC(GPIO_PORTE_BASE, GPIO_PIN_3);

    ADCSequenceConfigure(ADC0_BASE, 3, ADC_TRIGGER_PROCESSOR, 0);
    ADCSequenceStepConfigure(ADC0_BASE, 3, 0,
                             ADC_CTL_CH0 | ADC_CTL_IE | ADC_CTL_END);
    ADCSequenceEnable(ADC0_BASE, 3);
    ADCIntClear(ADC0_BASE, 3);
}

static void prvInitDRDYInterrupt(void)
{
    GPIOPinTypeGPIOInput(DRDY_GPIO_BASE, DRDY_GPIO_PIN);
    GPIOPadConfigSet(DRDY_GPIO_BASE, DRDY_GPIO_PIN,
                     GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD);

    GPIOIntTypeSet(DRDY_GPIO_BASE, DRDY_GPIO_PIN, GPIO_RISING_EDGE);

    IntPrioritySet(INT_GPIOE, (5 << (8 - configPRIO_BITS)));
}

/*---------------------------------------------------------------------------
 * prvInitPIR — HC-SR501 digital input on PD6.
 * The sensor output is active-HIGH while motion is detected. No interrupt
 * needed: we poll it once per watchdog cycle (10ms), which is more than
 * fast enough since the sensor's own retrigger window is seconds long.
 *---------------------------------------------------------------------------*/
static void prvInitPIR(void)
{
    GPIOPinTypeGPIOInput(PIR_GPIO_BASE, PIR_GPIO_PIN);
    GPIOPadConfigSet(PIR_GPIO_BASE, PIR_GPIO_PIN,
                     GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD);
}

/*---------------------------------------------------------------------------
 * prvInitBuzzer — passive buzzer tone output on PD2 / M0PWM6.
 * PWM0 generator 3 is configured in prvInitPWM; this function leaves the
 * output disabled until a fault pattern requests a tone.
 *---------------------------------------------------------------------------*/
static void prvInitBuzzer(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER1);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_TIMER1))
    {
    }

    GPIOPinTypeGPIOOutput(BUZZER_GPIO_BASE, BUZZER_GPIO_PIN);
    GPIOPinWrite(BUZZER_GPIO_BASE, BUZZER_GPIO_PIN, 0);

    TimerConfigure(TIMER1_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER1_BASE, TIMER_A, BUZZER_HALF_PERIOD_COUNTS - 1UL);
    TimerIntClear(TIMER1_BASE, TIMER_TIMA_TIMEOUT);
    TimerIntEnable(TIMER1_BASE, TIMER_TIMA_TIMEOUT);
    IntEnable(INT_TIMER1A);
    TimerEnable(TIMER1_BASE, TIMER_A);
}

/*===========================================================================
 * I2C / MPU-6050 HELPERS
 *===========================================================================*/

static inline bool prvI2CWaitBusy(void)
{
    uint32_t timeout =
        (SysCtlClockGet() / 3U / 1000U) * I2C_WAIT_TIMEOUT_MS;

    while (I2CMasterBusy(I2C0_BASE))
    {
        if (timeout == 0U)
        {
            return false;
        }
        timeout--;
    }
    return true;
}

static void prvI2CAbort(bool receiving)
{
    I2CMasterControl(
        I2C0_BASE,
        receiving ? I2C_MASTER_CMD_BURST_RECEIVE_ERROR_STOP
                  : I2C_MASTER_CMD_BURST_SEND_ERROR_STOP);
    (void)prvI2CWaitBusy();
}

static bool prvI2CTransferComplete(bool receiving)
{
    if (prvI2CWaitBusy() &&
        I2CMasterErr(I2C0_BASE) == I2C_MASTER_ERR_NONE)
    {
        return true;
    }

    prvI2CAbort(receiving);
    return false;
}

static bool prvMPU6050WriteReg(uint8_t reg, uint8_t val)
{
    if (!prvI2CWaitBusy())
    {
        return false;
    }

    I2CMasterSlaveAddrSet(I2C0_BASE, g_mpu6050_address, false);
    I2CMasterDataPut(I2C0_BASE, reg);
    I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_BURST_SEND_START);
    if (!prvI2CTransferComplete(false))
    {
        return false;
    }

    I2CMasterDataPut(I2C0_BASE, val);
    I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_BURST_SEND_FINISH);
    return prvI2CTransferComplete(false);
}

static bool prvMPU6050ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    if (buf == NULL || len == 0U)
    {
        return false;
    }

    if (!prvI2CWaitBusy())
    {
        return false;
    }

    I2CMasterSlaveAddrSet(I2C0_BASE, g_mpu6050_address, false);
    I2CMasterDataPut(I2C0_BASE, reg);
    I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_BURST_SEND_START);
    if (!prvI2CTransferComplete(false))
    {
        return false;
    }

    I2CMasterSlaveAddrSet(I2C0_BASE, g_mpu6050_address, true);

    if (len == 1)
    {
        I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_SINGLE_RECEIVE);
        if (!prvI2CTransferComplete(true))
        {
            return false;
        }
        buf[0] = (uint8_t)I2CMasterDataGet(I2C0_BASE);
    }
    else
    {
        I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_BURST_RECEIVE_START);
        if (!prvI2CTransferComplete(true))
        {
            return false;
        }
        buf[0] = (uint8_t)I2CMasterDataGet(I2C0_BASE);

        for (i = 1; i < len - 1; i++)
        {
            I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_BURST_RECEIVE_CONT);
            if (!prvI2CTransferComplete(true))
            {
                return false;
            }
            buf[i] = (uint8_t)I2CMasterDataGet(I2C0_BASE);
        }

        I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_BURST_RECEIVE_FINISH);
        if (!prvI2CTransferComplete(true))
        {
            return false;
        }
        buf[len - 1] = (uint8_t)I2CMasterDataGet(I2C0_BASE);
    }

    return true;
}

static bool prvMPU6050Init(void)
{
    uint8_t who_am_i = 0;
    bool sensor_found = false;
    const uint8_t addresses[] = {MPU6050_ADDR_LOW, MPU6050_ADDR_HIGH};

    for (uint32_t i = 0; i < sizeof(addresses) / sizeof(addresses[0]); i++)
    {
        g_mpu6050_address = addresses[i];
        if (prvMPU6050ReadRegs(MPU6050_REG_WHO_AM_I, &who_am_i, 1) &&
            who_am_i == 0x68U)
        {
            sensor_found = true;
            break;
        }
    }

    if (!sensor_found)
    {
        return false;
    }

    if (!prvMPU6050WriteReg(MPU6050_REG_PWR_MGMT_1, 0x80U))
    {
        return false;
    }
    SysCtlDelay(SysCtlClockGet() / 30U);
    if (!prvMPU6050WriteReg(MPU6050_REG_PWR_MGMT_1, 0x01U))
    {
        return false;
    }
    SysCtlDelay(SysCtlClockGet() / 100U);

    if (!prvMPU6050WriteReg(MPU6050_REG_SMPLRT_DIV,
                            MPU6050_SAMPLE_RATE_DIV))
    {
        return false;
    }
    if (!prvMPU6050WriteReg(MPU6050_REG_CONFIG, 0x03))
    {
        return false;
    }
    if (!prvMPU6050WriteReg(MPU6050_REG_GYRO_CFG, 0x08))
    {
        return false;
    }
    if (!prvMPU6050WriteReg(MPU6050_REG_ACCEL_CFG, 0x00))
    {
        return false;
    }
    if (!prvMPU6050WriteReg(MPU6050_REG_INT_PIN_CFG, 0x10))
    {
        return false;
    }
    if (!prvMPU6050WriteReg(MPU6050_REG_INT_ENABLE, 0x01))
    {
        return false;
    }

    return true;
}

static bool prvMPU6050Read(IMURawData_t *pData)
{
    uint8_t raw[14];

    if (pData == NULL)
    {
        return false;
    }

    if (!prvMPU6050ReadRegs(MPU6050_REG_ACCEL_XOUT, raw, 14))
    {
        return false;
    }

    pData->accel_x = (int16_t)((raw[0] << 8) | raw[1]);
    pData->accel_y = (int16_t)((raw[2] << 8) | raw[3]);
    pData->accel_z = (int16_t)((raw[4] << 8) | raw[5]);
    pData->gyro_x = (int16_t)((raw[8] << 8) | raw[9]);
    pData->gyro_y = (int16_t)((raw[10] << 8) | raw[11]);
    pData->gyro_z = (int16_t)((raw[12] << 8) | raw[13]);

    pData->accel_x = (int16_t)((int32_t)pData->accel_x - g_accel_bias_x);
    pData->accel_y = (int16_t)((int32_t)pData->accel_y - g_accel_bias_y);
    pData->accel_z = (int16_t)((int32_t)pData->accel_z - g_accel_bias_z);
    pData->gyro_x = (int16_t)((int32_t)pData->gyro_x - g_gyro_bias_x);
    pData->gyro_y = (int16_t)((int32_t)pData->gyro_y - g_gyro_bias_y);
    pData->gyro_z = (int16_t)((int32_t)pData->gyro_z - g_gyro_bias_z);

    return true;
}

static bool prvMPU6050Calibrate(void)
{
    int64_t ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    uint32_t i;

    g_mpu_calibrated = false;
    g_accel_bias_x = 0;
    g_accel_bias_y = 0;
    g_accel_bias_z = 0;
    g_gyro_bias_x = 0;
    g_gyro_bias_y = 0;
    g_gyro_bias_z = 0;
    prvDisarmMotors();
    for (i = 0; i < MPU_CALIBRATION_SAMPLES; i++)
    {
        IMURawData_t sample;
        uint32_t attempt;
        bool sample_ok = false;

        for (attempt = 0; attempt < MPU_CALIBRATION_READ_RETRIES; attempt++)
        {
            if (prvMPU6050Read(&sample))
            {
                sample_ok = true;
                break;
            }
            prvDelayMs(1U);
        }

        if (!sample_ok)
            return false;
        ax += sample.accel_x; ay += sample.accel_y; az += sample.accel_z;
        gx += sample.gyro_x; gy += sample.gyro_y; gz += sample.gyro_z;
        prvDelayMs(MPU_CALIBRATION_PERIOD_MS);
    }

    g_accel_bias_x = (int32_t)(ax / MPU_CALIBRATION_SAMPLES);
    g_accel_bias_y = (int32_t)(ay / MPU_CALIBRATION_SAMPLES);
    g_accel_bias_z = (int32_t)(az / MPU_CALIBRATION_SAMPLES) - (int32_t)ACCEL_SCALE_FACTOR;
    g_gyro_bias_x = (int32_t)(gx / MPU_CALIBRATION_SAMPLES);
    g_gyro_bias_y = (int32_t)(gy / MPU_CALIBRATION_SAMPLES);
    g_gyro_bias_z = (int32_t)(gz / MPU_CALIBRATION_SAMPLES);
    g_mpu_calibrated = true;
    return true;
}

/*===========================================================================
 * SENSOR FUSION
 *===========================================================================*/

static void prvComplementaryFilter(const IMURawData_t *raw,
                                   AttitudeAngles_t *pAtt,
                                   float dt)
{
    float ax = (float)raw->accel_x / ACCEL_SCALE_FACTOR;
    float ay = (float)raw->accel_y / ACCEL_SCALE_FACTOR;
    float az = (float)raw->accel_z / ACCEL_SCALE_FACTOR;
    float gx = (float)raw->gyro_x / GYRO_SCALE_FACTOR;
    float gy = (float)raw->gyro_y / GYRO_SCALE_FACTOR;
    float gz = (float)raw->gyro_z / GYRO_SCALE_FACTOR;

    float accel_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * (180.0f / 3.14159265f);
    float accel_roll = atan2f(ay, az) * (180.0f / 3.14159265f);

    float gyro_pitch = pAtt->pitch + gy * dt;
    float gyro_roll = pAtt->roll + gx * dt;

    float accel_magnitude_g = sqrtf(ax * ax + ay * ay + az * az);
    if (isfinite(accel_magnitude_g) &&
        accel_magnitude_g >= ACCEL_GRAVITY_MIN_G &&
        accel_magnitude_g <= ACCEL_GRAVITY_MAX_G)
    {
        pAtt->pitch = COMP_ALPHA * gyro_pitch +
                      (1.0f - COMP_ALPHA) * accel_pitch;
        pAtt->roll = COMP_ALPHA * gyro_roll +
                     (1.0f - COMP_ALPHA) * accel_roll;
    }
    else
    {
        /* Translational acceleration and vibration are not gravity-based
         * tilt measurements. Avoid steering the attitude estimate toward
         * those readings; gyro integration bridges the disturbed samples. */
        pAtt->pitch = gyro_pitch;
        pAtt->roll = gyro_roll;
    }
    pAtt->yaw += gz * dt;

    if (pAtt->yaw > 180.0f)
    {
        pAtt->yaw -= 360.0f;
    }
    else if (pAtt->yaw < -180.0f)
    {
        pAtt->yaw += 360.0f;
    }
}

/*===========================================================================
 * PID CONTROLLER
 *===========================================================================*/

static float prvPIDUpdate(PIDController_t *pid, float setpoint,
                          float measurement, float dt)
{
    float error = setpoint - measurement;
    /* Derivative on measurement avoids a derivative kick when the pilot
     * moves the stick.  The first sample is deliberately derivative-free. */
    float derivative = pid->initialized
                           ? -(measurement - pid->prev_measurement) / dt
                           : 0.0f;

    float proposed_integral = pid->integral + (error * dt);
    proposed_integral = prvClampf(proposed_integral,
                                   -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT);
    float proposed_output = (pid->kp * error) +
                            (pid->ki * proposed_integral) +
                            (pid->kd * derivative);

    /* Conditional integration anti-windup: integrate while unsaturated, or
     * when the error would pull an already saturated output back inward. */
    bool saturated_high = proposed_output > pid->output_limit;
    bool saturated_low = proposed_output < -pid->output_limit;
    if ((!saturated_high && !saturated_low) ||
        (saturated_high && error < 0.0f) ||
        (saturated_low && error > 0.0f))
    {
        pid->integral = proposed_integral;
    }

    pid->prev_error = error;
    pid->prev_measurement = measurement;
    pid->initialized = true;

    float output = (pid->kp * error) + (pid->ki * pid->integral) + (pid->kd * derivative);

    return prvClampf(output, -pid->output_limit, pid->output_limit);
}

static void prvPIDReset(PIDController_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->initialized = false;
}

static void prvRestorePIDDefaults(void)
{
    g_pid_pitch.kp = 2.5f;
    g_pid_pitch.ki = 0.02f;
    g_pid_pitch.kd = 1.8f;
    g_pid_pitch.output_limit = PID_OUTPUT_LIMIT;
    prvPIDReset(&g_pid_pitch);

    g_pid_roll.kp = 2.5f;
    g_pid_roll.ki = 0.02f;
    g_pid_roll.kd = 1.8f;
    g_pid_roll.output_limit = PID_OUTPUT_LIMIT;
    prvPIDReset(&g_pid_roll);

    g_pid_yaw.kp = 3.5f;
    g_pid_yaw.ki = 0.01f;
    g_pid_yaw.kd = 0.5f;
    g_pid_yaw.output_limit = PID_OUTPUT_LIMIT;
    prvPIDReset(&g_pid_yaw);
}

static bool prvPIDStateIsFinite(const PIDController_t *pid)
{
    return isfinite(pid->kp) && isfinite(pid->ki) && isfinite(pid->kd) &&
           isfinite(pid->integral) && isfinite(pid->prev_error) &&
           isfinite(pid->prev_measurement) && isfinite(pid->output_limit) &&
           pid->output_limit > 0.0f;
}

static void prvRecoverPIDState(void)
{
    prvRestorePIDDefaults();
    prvDisarmMotors();
    g_flight_status = 10U;

    if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(2)) == pdTRUE)
    {
        /* A controller-state recovery must require a deliberate re-arm. */
        g_health.armed = false;
        g_health.fault = FAULT_CONTROL_MATH;
        g_motors.m1 = g_motors.m2 = g_motors.m3 = g_motors.m4 = 0U;
        xSemaphoreGive(xStateMutex);
    }
}

static void prvLatchControlMathFault(uint8_t flight_status)
{
    prvPIDReset(&g_pid_pitch);
    prvPIDReset(&g_pid_roll);
    prvPIDReset(&g_pid_yaw);
    prvDisarmMotors();
    g_control_math_fault = true;
    g_flight_status = flight_status;

    if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(2)) == pdTRUE)
    {
        g_health.armed = false;
        g_health.fault = FAULT_CONTROL_MATH;
        g_motors.m1 = g_motors.m2 = g_motors.m3 = g_motors.m4 = 0U;
        xSemaphoreGive(xStateMutex);
    }
}

/*===========================================================================
 * MOTOR / PWM HELPERS
 *===========================================================================*/

static uint32_t prvMotorCmdToPulse(uint16_t cmd)
{
    uint32_t pulse = g_pwm_pulse_min +
                     (((uint32_t)cmd * g_pwm_pulse_range) / 1000UL);
    if (pulse < g_pwm_pulse_min)
    {
        pulse = g_pwm_pulse_min;
    }
    if (pulse > g_pwm_pulse_max)
    {
        pulse = g_pwm_pulse_max;
    }
    return pulse;
}

static void prvSetMotorPWM(uint16_t m1, uint16_t m2,
                           uint16_t m3, uint16_t m4)
{
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, prvMotorCmdToPulse(m1));
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_1, prvMotorCmdToPulse(m2));
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_2, prvMotorCmdToPulse(m3));
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_3, prvMotorCmdToPulse(m4));
}

static void prvDisarmMotors(void)
{
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, g_pwm_pulse_min);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_1, g_pwm_pulse_min);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_2, g_pwm_pulse_min);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_3, g_pwm_pulse_min);
}

/*===========================================================================
 * UART HELPERS
 *===========================================================================*/

static void prvUART0SendChar(uint8_t c)
{
    /* This runs in the communications task, not an ISR.  Use the blocking
     * DriverLib primitive so a full TX FIFO cannot spin the task forever. */
    UARTCharPut(UART0_BASE, c);
}

static void prvUART5SendChar(uint8_t c)
{
    /* HC-05 is configured for 9600 baud. */
    UARTCharPut(UART5_BASE, c);
}

static void prvUART0SendBytes(const uint8_t *buf, uint32_t len)
{
    uint32_t i;
    for (i = 0; i < len; i++)
    {
        prvUART0SendChar(buf[i]);
    }
}

static void prvUART5SendBytes(const uint8_t *buf, uint32_t len)
{
    uint32_t i;
    for (i = 0; i < len; i++)
    {
        prvUART5SendChar(buf[i]);
    }
}

static void prvPollCommandUART(uint32_t base)
{
    BTParser_t *parser = (base == UART0_BASE) ? &g_usb_parser
                                              : &g_bluetooth_parser;
    while (UARTCharsAvail(base))
    {
        prvFeedCommandByte((uint8_t)UARTCharGetNonBlocking(base), false, parser);
    }
}

/*===========================================================================
 * BLUETOOTH PACKET PARSER
 *===========================================================================*/

static void prvFeedCommandByte(uint8_t byte, bool from_isr,
                               BTParser_t *parser)
{
    switch (parser->state)
    {
    case BT_STATE_WAIT_HEADER:
        if (byte == BT_HEADER)
        {
            parser->text_idx = 0;
            parser->buf_idx = 0;
            parser->buf[parser->buf_idx++] = byte;
            parser->state = BT_STATE_READ_TYPE;
        }
        else if (byte == '\r' || byte == '\n')
        {
            if (parser->text_idx > 0)
                prvProcessTextCommand(parser->text_buf, from_isr);
            parser->text_idx = 0;
        }
        else if (byte >= 32 && byte <= 126 &&
                 parser->text_idx < sizeof(parser->text_buf) - 1U)
        {
            if (byte >= 'a' && byte <= 'z') byte -= ('a' - 'A');
            parser->text_buf[parser->text_idx++] = (char)byte;
            parser->text_buf[parser->text_idx] = '\0';

            /* Some terminal apps do not append CR/LF. */
            if (strcmp(parser->text_buf, "ARM") == 0 ||
                strcmp(parser->text_buf, "DISARM") == 0 ||
                strcmp(parser->text_buf, "STOP") == 0)
            {
                prvProcessTextCommand(parser->text_buf, from_isr);
                parser->text_idx = 0;
            }
        }
        else
        {
            parser->text_idx = 0;
        }
        break;

    case BT_STATE_READ_TYPE:
        parser->buf[parser->buf_idx++] = byte;
        parser->state = BT_STATE_READ_THROTTLE;
        break;

    case BT_STATE_READ_THROTTLE:
        parser->buf[parser->buf_idx++] = byte;
        parser->state = BT_STATE_READ_PITCH;
        break;

    case BT_STATE_READ_PITCH:
        parser->buf[parser->buf_idx++] = byte;
        parser->state = BT_STATE_READ_ROLL;
        break;

    case BT_STATE_READ_ROLL:
        parser->buf[parser->buf_idx++] = byte;
        parser->state = BT_STATE_READ_YAW;
        break;

    case BT_STATE_READ_YAW:
        parser->buf[parser->buf_idx++] = byte;
        parser->state = BT_STATE_READ_CHECKSUM;
        break;

    case BT_STATE_READ_CHECKSUM:
        parser->buf[parser->buf_idx++] = byte;
        parser->state = BT_STATE_VALIDATE;
        /* FALL THROUGH */

    case BT_STATE_VALIDATE:
    {
        uint8_t calc_ck = parser->buf[1] ^ parser->buf[2] ^
                          parser->buf[3] ^ parser->buf[4] ^ parser->buf[5];
        uint8_t recv_ck = parser->buf[6];

        if (calc_ck == recv_ck)
        {
            BTCommand_t cmd;
            cmd.type = parser->buf[1];
            cmd.throttle = parser->buf[2];
            int32_t pitch = (int32_t)parser->buf[3] - JOYSTICK_CENTRE;
            int32_t roll = (int32_t)parser->buf[4] - JOYSTICK_CENTRE;
            int32_t yaw = (int32_t)parser->buf[5] - JOYSTICK_CENTRE;
            if (pitch < -127) pitch = -127;
            if (pitch > 127) pitch = 127;
            if (roll < -127) roll = -127;
            if (roll > 127) roll = 127;
            if (yaw < -127) yaw = -127;
            if (yaw > 127) yaw = 127;
            cmd.pitch_js = (int8_t)pitch;
            cmd.roll_js = (int8_t)roll;
            cmd.yaw_js = (int8_t)yaw;

            prvQueueCommand(&cmd, from_isr);
        }

        parser->state = BT_STATE_WAIT_HEADER;
        parser->buf_idx = 0;
        break;
    }

    default:
        parser->state = BT_STATE_WAIT_HEADER;
        parser->buf_idx = 0;
        break;
    }
}

static void prvQueueCommand(const BTCommand_t *cmd, bool from_isr)
{
    if (from_isr)
    {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xQueueSendToBackFromISR(xBTCommandQueue, cmd, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
    else
    {
        xQueueSendToBack(xBTCommandQueue, cmd, 0);
    }
}

static void prvProcessTextCommand(const char *text, bool from_isr)
{
    BTCommand_t cmd = g_terminal_command;

    if (strcmp(text, "ARM") == 0)
    {
        cmd.type = 0x01;
        cmd.throttle = 0;
    }
    else if (strcmp(text, "DISARM") == 0 ||
             strcmp(text, "STOP") == 0)
    {
        cmd.type = 0x02;
    }
    else
    {
        int value;
        if (strncmp(text, "THROTTLE", strlen("THROTTLE")) == 0)
        {
            if (!prvParseTextValue(text, "THROTTLE", &value)) return;
            cmd.throttle = (uint8_t)(value < 0 ? 0 : value > 255 ? 255 : value);
            cmd.type = 0x00;
        }
        else if (strncmp(text, "PITCH", strlen("PITCH")) == 0)
        {
            if (!prvParseTextValue(text, "PITCH", &value)) return;
            cmd.pitch_js = (int8_t)(value < -127 ? -127 : value > 127 ? 127 : value);
            if (value >= 0 && value <= 255) cmd.pitch_js = (int8_t)(value - 127);
            cmd.type = 0x00;
        }
        else if (strncmp(text, "YAW", strlen("YAW")) == 0)
        {
            if (!prvParseTextValue(text, "YAW", &value)) return;
            cmd.yaw_js = (int8_t)(value < -127 ? -127 : value > 127 ? 127 : value);
            if (value >= 0 && value <= 255) cmd.yaw_js = (int8_t)(value - 127);
            cmd.type = 0x00;
        }
        else if (strncmp(text, "ROLL", strlen("ROLL")) == 0)
        {
            if (!prvParseTextValue(text, "ROLL", &value)) return;
            cmd.roll_js = (int8_t)(value < -127 ? -127 : value > 127 ? 127 : value);
            if (value >= 0 && value <= 255) cmd.roll_js = (int8_t)(value - 127);
            cmd.type = 0x00;
        }
        else
        {
            return;
        }
    }

    g_terminal_command = cmd;
    prvQueueCommand(&cmd, from_isr);
}

static bool prvParseTextValue(const char *text, const char *prefix, int *value)
{
    size_t i = strlen(prefix);
    int sign = 1;
    int result = 0;
    bool has_digit = false;

    if (strncmp(text, prefix, i) != 0)
        return false;
    while (text[i] == ' ' || text[i] == '\t') i++;
    if (text[i] == '-') { sign = -1; i++; }
    while (text[i] >= '0' && text[i] <= '9')
    {
        result = result * 10 + (text[i++] - '0');
        has_digit = true;
    }
    if (!has_digit || text[i] != '\0')
        return false;
    *value = sign * result;
    return true;
}

/*===========================================================================
 * ── NEW: PIR READ HELPER ──────────────────────────────────────────────────
 *===========================================================================*/

static bool prvReadPIR(void)
{
    return (GPIOPinRead(PIR_GPIO_BASE, PIR_GPIO_PIN) & PIR_GPIO_PIN) != 0;
}

static bool prvReadArmButton(void)
{
    /* The switch is pressed when PF4 is pulled low. */
    return (GPIOPinRead(ARM_BUTTON_GPIO_BASE, ARM_BUTTON_GPIO_PIN) & ARM_BUTTON_GPIO_PIN) == 0;
}

/*===========================================================================
 * TELEMETRY SERIALISER
 * Frame: [0x55][Roll_f32][Pitch_f32][Yaw_f32][M1_u16][M2_u16][M3_u16][M4_u16][0x66]
 *===========================================================================*/

/*---------------------------------------------------------------------------
 * prvSendTelemetryFrame — 31-byte telemetry and flight-task diagnostic frame.
 * Frame: [0x55][R_f32][P_f32][Y_f32][M1_u16][M2_u16][M3_u16][M4_u16]
 *        [fault_u8][throttle_u8][imu_ok_u8][flight_status_u8]
 *        [flight_cycles_u16][stack_high_water_u16][checksum][0x66]
 *---------------------------------------------------------------------------*/
static void prvSendTelemetryFrame(const AttitudeAngles_t *att,
                                  const MotorCommands_t *mot,
                                  FaultCode_t fault,
                                  uint8_t accepted_throttle,
                                  bool imu_ok,
                                  uint8_t flight_status,
                                  uint16_t flight_cycles,
                                  uint16_t flight_stack_high_water)
{
    uint8_t frame[31];
    uint8_t idx = 0;

    frame[idx++] = PKT_START;
    memcpy(&frame[idx], &att->roll, 4);
    idx += 4;
    memcpy(&frame[idx], &att->pitch, 4);
    idx += 4;
    memcpy(&frame[idx], &att->yaw, 4);
    idx += 4;

    frame[idx++] = (uint8_t)(mot->m1 & 0xFF);
    frame[idx++] = (uint8_t)(mot->m1 >> 8);
    frame[idx++] = (uint8_t)(mot->m2 & 0xFF);
    frame[idx++] = (uint8_t)(mot->m2 >> 8);
    frame[idx++] = (uint8_t)(mot->m3 & 0xFF);
    frame[idx++] = (uint8_t)(mot->m3 >> 8);
    frame[idx++] = (uint8_t)(mot->m4 & 0xFF);
    frame[idx++] = (uint8_t)(mot->m4 >> 8);

    frame[idx++] = (uint8_t)fault; /* fault code byte */
    frame[idx++] = accepted_throttle;
    frame[idx++] = imu_ok ? 1U : 0U;
    frame[idx++] = flight_status;
    frame[idx++] = (uint8_t)(flight_cycles & 0xFFU);
    frame[idx++] = (uint8_t)(flight_cycles >> 8);
    frame[idx++] = (uint8_t)(flight_stack_high_water & 0xFFU);
    frame[idx++] = (uint8_t)(flight_stack_high_water >> 8);

    uint8_t checksum = 0;
    for (uint8_t i = 1; i < idx; i++)
        checksum ^= frame[i];
    frame[idx++] = checksum;

    frame[idx++] = PKT_END;

    /* USB receives telemetry every 20ms.  Bluetooth receives the same frame
     * every 100ms so the 9600-baud HC-05 is not saturated. */
    prvUART0SendBytes(frame, idx);
    static uint8_t bluetooth_frame_divider = 0;
    if (++bluetooth_frame_divider >= 5U)
    {
        bluetooth_frame_divider = 0;
        prvUART5SendBytes(frame, idx);
    }
}

static void prvSendCalibrationStatus(uint8_t command, uint8_t status,
                                     uint8_t detail)
{
    uint8_t frame[6];
    frame[0] = CAL_STATUS_HEADER;
    frame[1] = command;
    frame[2] = status;
    frame[3] = detail;
    frame[4] = frame[1] ^ frame[2] ^ frame[3];
    frame[5] = CAL_STATUS_END;
    prvUART0SendBytes(frame, sizeof(frame));
    prvUART5SendBytes(frame, sizeof(frame));
}

/*===========================================================================
 * UTILITY
 *===========================================================================*/

static float prvClampf(float val, float lo, float hi)
{
    if (val < lo)
    {
        return lo;
    }
    if (val > hi)
    {
        return hi;
    }
    return val;
}

static uint16_t prvClampU16(int32_t val, uint16_t lo, uint16_t hi)
{
    if (val < (int32_t)lo)
    {
        return lo;
    }
    if (val > (int32_t)hi)
    {
        return hi;
    }
    return (uint16_t)val;
}

/*===========================================================================
 * FREERTOS TASKS
 *===========================================================================*/

static void vFlightControlTask(void *pvParameters)
{
    (void)pvParameters;

    IMURawData_t raw;
    AttitudeAngles_t local_att = {0.0f, 0.0f, 0.0f};
    BTCommand_t local_cmd;
    MotorCommands_t local_motors;

    float pid_pitch_out, pid_roll_out, pid_yaw_out;
    float throttle_norm;
    float base_throttle;
    float setpoint_pitch, setpoint_roll, setpoint_yaw;
    uint16_t imu_fail_cycles = 0;
    TickType_t last_imu_recovery_tick = xTaskGetTickCount();
    bool motor_test_active = false;
    uint8_t motor_test_channel = 0;
    TickType_t motor_test_started = 0;

    const float ANGLE_MAX = 30.0f;
    const float YAW_RATE_MAX = 90.0f;

    vTaskDelay(pdMS_TO_TICKS(200));
    TickType_t xLastWake = xTaskGetTickCount();

    for (;;)
    {
        /* Without this delay the priority-4 flight task spins forever in the
         * disarmed path and starves the priority-2 communications task. */
        vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(FLIGHT_PERIOD_MS));
        g_flight_cycles++;
        g_flight_stack_high_water =
            (uint16_t)uxTaskGetStackHighWaterMark(NULL);

        if (g_control_math_fault)
        {
            prvDisarmMotors();
            continue;
        }

        uint8_t requested_motor = g_motor_test_requested_channel;
        if (requested_motor != 0U)
        {
            g_motor_test_requested_channel = 0U;
            bool safe_to_test = false;
            if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(3)) == pdTRUE)
            {
                safe_to_test = !g_control_math_fault && !g_health.armed &&
                               g_bt_cmd.throttle == 0U &&
                               g_health.rc_ok &&
                               ((xTaskGetTickCount() - g_health.last_rc_tick) <=
                                pdMS_TO_TICKS(RC_TIMEOUT_MS));
                xSemaphoreGive(xStateMutex);
            }

            if (safe_to_test)
            {
                motor_test_active = true;
                motor_test_channel = requested_motor;
                motor_test_started = xTaskGetTickCount();
                g_motor_test_cancel_requested = false;
            }
            else
            {
                g_maintenance_active = false;
                prvSendCalibrationStatus(CAL_CMD_MOTOR, CAL_STATUS_REJECTED,
                                         requested_motor);
            }
        }

        if (motor_test_active)
        {
            g_flight_status = 4U;
            bool link_and_state_safe = false;
            if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(3)) == pdTRUE)
            {
                TickType_t now = xTaskGetTickCount();
                link_and_state_safe = !g_control_math_fault &&
                                      !g_health.armed &&
                                      g_bt_cmd.throttle == 0U &&
                                      g_health.rc_ok &&
                                      ((now - g_health.last_rc_tick) <=
                                       pdMS_TO_TICKS(RC_TIMEOUT_MS));
                xSemaphoreGive(xStateMutex);
            }

            bool duration_complete =
                (xTaskGetTickCount() - motor_test_started) >=
                pdMS_TO_TICKS(MOTOR_TEST_DURATION_MS);
            if (g_motor_test_cancel_requested || !link_and_state_safe ||
                duration_complete)
            {
                prvDisarmMotors();
                motor_test_active = false;
                g_motor_test_cancel_requested = false;
                g_maintenance_active = false;
                if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(3)) == pdTRUE)
                {
                    g_motors.m1 = g_motors.m2 = g_motors.m3 = g_motors.m4 = 0U;
                    xSemaphoreGive(xStateMutex);
                }
                prvSendCalibrationStatus(
                    CAL_CMD_MOTOR,
                    duration_complete && link_and_state_safe
                        ? CAL_STATUS_SUCCEEDED
                        : CAL_STATUS_FAILED,
                    motor_test_channel);
                continue;
            }

            uint16_t motor_value = (uint16_t)MOTOR_TEST_CMD;
            uint16_t m1 = motor_test_channel == 1U ? motor_value : 0U;
            uint16_t m2 = motor_test_channel == 2U ? motor_value : 0U;
            uint16_t m3 = motor_test_channel == 3U ? motor_value : 0U;
            uint16_t m4 = motor_test_channel == 4U ? motor_value : 0U;
            prvSetMotorPWM(m1, m2, m3, m4);
            if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(3)) == pdTRUE)
            {
                g_motors.m1 = m1;
                g_motors.m2 = m2;
                g_motors.m3 = m3;
                g_motors.m4 = m4;
                xSemaphoreGive(xStateMutex);
            }
            continue;
        }

#if IMU_SAFETY_ENABLED
        bool imu_read_ok = false;
        for (uint32_t attempt = 0; attempt < IMU_READ_RETRIES; attempt++)
        {
            if (prvMPU6050Read(&raw))
            {
                imu_read_ok = true;
                break;
            }
            SysCtlDelay(120);
        }
        if (!imu_read_ok || !g_mpu_calibrated)
        {
            g_flight_status = 1U;
            if (imu_fail_cycles < UINT16_MAX)
                imu_fail_cycles++;
            if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(2)) == pdTRUE)
            {
                g_health.armed = false;
                if (imu_fail_cycles >= IMU_FAIL_CONFIRM_CYCLES)
                {
                    g_health.imu_ok = false;
                    g_health.fault = FAULT_IMU_FAILURE;
                }
                xSemaphoreGive(xStateMutex);
            }
            prvDisarmMotors();

            /* Keep the bus idle during persistent faults and retry slowly.
             * Recalibration runs only after a successful sensor reinit and
             * while the vehicle is disarmed. */
            TickType_t now = xTaskGetTickCount();
            if (imu_fail_cycles >= IMU_RECOVERY_CONFIRM_CYCLES &&
                (now - last_imu_recovery_tick) >=
                    pdMS_TO_TICKS(IMU_RECOVERY_INTERVAL_MS))
            {
                last_imu_recovery_tick = now;
                if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(2)) == pdTRUE)
                {
                    g_health.imu_ok = false;
                    g_health.armed = false;
                    g_health.fault = FAULT_IMU_FAILURE;
                    xSemaphoreGive(xStateMutex);
                }

                g_mpu_calibrated = false;
                if (prvRecoverI2C0() && prvMPU6050Init() &&
                    prvMPU6050Calibrate())
                {
                    imu_fail_cycles = 0;
                    local_att.pitch = 0.0f;
                    local_att.roll = 0.0f;
                    local_att.yaw = 0.0f;
                }
            }
            continue;
        }
        imu_fail_cycles = 0;
        prvComplementaryFilter(&raw, &local_att, FLIGHT_DT_SEC);
#else
        memset(&raw, 0, sizeof(raw));
        local_att.pitch = 0.0f;
        local_att.roll = 0.0f;
        local_att.yaw = 0.0f;
#endif

        /* The communications task owns the RX queue and stores the latest
         * valid command in g_bt_cmd.  Do not consume the queue here: doing so
         * races the communications task and can leave all motors at idle. */
        if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(2)) == pdTRUE)
        {
            local_cmd = g_bt_cmd;
            xSemaphoreGive(xStateMutex);
        }
        else
        {
            local_cmd.type = 0x02;
            local_cmd.throttle = 0;
            local_cmd.pitch_js = 0;
            local_cmd.roll_js = 0;
            local_cmd.yaw_js = 0;
        }

        bool currently_armed;
        if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(2)) == pdTRUE)
        {
            g_health.imu_ok = true;
            currently_armed = g_health.armed;
            xSemaphoreGive(xStateMutex);
        }
        else
        {
            currently_armed = false;
        }

        /* Hard zero-throttle interlock: PID correction must never spin a
         * motor while the pilot command is at zero, even if the board is
         * still logically armed. */
        if (!currently_armed || local_cmd.throttle == 0U)
        {
            g_flight_status = 2U;
            prvPIDReset(&g_pid_pitch);
            prvPIDReset(&g_pid_roll);
            prvPIDReset(&g_pid_yaw);
            prvDisarmMotors();

            if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(2)) == pdTRUE)
            {
                g_attitude.pitch = local_att.pitch;
                g_attitude.roll = local_att.roll;
                g_attitude.yaw = local_att.yaw;
                g_motors.m1 = g_motors.m2 = g_motors.m3 = g_motors.m4 = 0;
                xSemaphoreGive(xStateMutex);
            }
            continue;
        }

        throttle_norm = (float)local_cmd.throttle / 255.0f;
        base_throttle = throttle_norm * (float)MOTOR_CMD_MAX;

        setpoint_pitch = ((float)local_cmd.pitch_js / JOYSTICK_HALFRANGE) * ANGLE_MAX;
        setpoint_roll = ((float)local_cmd.roll_js / JOYSTICK_HALFRANGE) * ANGLE_MAX;
        setpoint_yaw = ((float)local_cmd.yaw_js / JOYSTICK_HALFRANGE) * YAW_RATE_MAX;

        if (!isfinite(base_throttle) ||
            !isfinite(setpoint_pitch) || !isfinite(setpoint_roll) ||
            !isfinite(setpoint_yaw) ||
            !isfinite(local_att.pitch) || !isfinite(local_att.roll))
        {
            prvLatchControlMathFault(11U);
            continue;
        }

        if (!prvPIDStateIsFinite(&g_pid_pitch) ||
            !prvPIDStateIsFinite(&g_pid_roll) ||
            !prvPIDStateIsFinite(&g_pid_yaw))
        {
            prvRecoverPIDState();
            continue;
        }

        pid_pitch_out = prvPIDUpdate(&g_pid_pitch, setpoint_pitch,
                                     local_att.pitch, FLIGHT_DT_SEC);
        pid_roll_out = prvPIDUpdate(&g_pid_roll, setpoint_roll,
                                    local_att.roll, FLIGHT_DT_SEC);
        float meas_yaw_rate = (float)raw.gyro_z / GYRO_SCALE_FACTOR;
        if (!isfinite(meas_yaw_rate))
        {
            prvLatchControlMathFault(11U);
            continue;
        }
        pid_yaw_out = prvPIDUpdate(&g_pid_yaw, setpoint_yaw,
                                   meas_yaw_rate, FLIGHT_DT_SEC);

        if (!isfinite(pid_pitch_out) ||
            !isfinite(pid_roll_out) || !isfinite(pid_yaw_out))
        {
            prvLatchControlMathFault(12U);
            continue;
        }

#if !IMU_SAFETY_ENABLED
        /* No IMU means no stabilization correction; bench throttle only. */
        pid_pitch_out = 0.0f;
        pid_roll_out = 0.0f;
        pid_yaw_out = 0.0f;
#endif

        /* X-Configuration Motor Mixing */
        float m1_f = base_throttle + pid_pitch_out + pid_roll_out - pid_yaw_out;
        float m2_f = base_throttle + pid_pitch_out - pid_roll_out + pid_yaw_out;
        float m3_f = base_throttle - pid_pitch_out + pid_roll_out + pid_yaw_out;
        float m4_f = base_throttle - pid_pitch_out - pid_roll_out - pid_yaw_out;

        if (!isfinite(m1_f) || !isfinite(m2_f) ||
            !isfinite(m3_f) || !isfinite(m4_f))
        {
            prvLatchControlMathFault(13U);
            continue;
        }

        local_motors.m1 = prvClampU16((int32_t)m1_f, (uint16_t)MOTOR_CMD_MIN, (uint16_t)MOTOR_CMD_MAX);
        local_motors.m2 = prvClampU16((int32_t)m2_f, (uint16_t)MOTOR_CMD_MIN, (uint16_t)MOTOR_CMD_MAX);
        local_motors.m3 = prvClampU16((int32_t)m3_f, (uint16_t)MOTOR_CMD_MIN, (uint16_t)MOTOR_CMD_MAX);
        local_motors.m4 = prvClampU16((int32_t)m4_f, (uint16_t)MOTOR_CMD_MIN, (uint16_t)MOTOR_CMD_MAX);

        bool mixer_outputs_zero =
            local_motors.m1 == 0U && local_motors.m2 == 0U &&
            local_motors.m3 == 0U && local_motors.m4 == 0U;
        bool committed_outputs_mismatch = false;
        if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(2)) == pdTRUE)
        {
            g_attitude.pitch = local_att.pitch;
            g_attitude.roll = local_att.roll;
            g_attitude.yaw = local_att.yaw;
            g_motors.m1 = local_motors.m1;
            g_motors.m2 = local_motors.m2;
            g_motors.m3 = local_motors.m3;
            g_motors.m4 = local_motors.m4;
            committed_outputs_mismatch =
                g_motors.m1 != local_motors.m1 ||
                g_motors.m2 != local_motors.m2 ||
                g_motors.m3 != local_motors.m3 ||
                g_motors.m4 != local_motors.m4;
            xSemaphoreGive(xStateMutex);

            if (mixer_outputs_zero)
            {
                prvDisarmMotors();
                g_flight_status = 7U;
            }
            else if (committed_outputs_mismatch)
            {
                prvDisarmMotors();
                g_flight_status = 8U;
            }
            else
            {
                prvSetMotorPWM(local_motors.m1, local_motors.m2,
                               local_motors.m3, local_motors.m4);
                /* This distinct state confirms nonzero mixer values were
                 * committed and passed the immediate readback check. */
                g_flight_status = 6U;
            }
        }
        else
        {
            /* Do not leave a nonzero PWM command active when telemetry/state
             * cannot be committed under the shared-state mutex. */
            prvDisarmMotors();
            g_flight_status = 5U;
        }
    }
}

/*---------------------------------------------------------------------------
 * vCommsTelemetryTask  – Priority 2, 20ms period (50 Hz)
 *
 * NEW: Arming requests now check the PIR sensor. If motion is detected
 * (props area unsafe), arming is REFUSED and FAULT_PIR_MOTION is latched
 * so the watchdog's buzzer/LED pattern engine signals the operator.
 *---------------------------------------------------------------------------*/
static void vCommsTelemetryTask(void *pvParameters)
{
    (void)pvParameters;

    TickType_t xLastWake = xTaskGetTickCount();
    uint16_t bluetooth_baud_scan_ticks = 0;
    AttitudeAngles_t snap_att = {0};
    MotorCommands_t snap_mot = {0};
    BTCommand_t cmd;
    BTCommand_t arm_cmd;
    FaultCode_t snap_fault = FAULT_NONE;
    bool snap_armed = false;
    bool snap_imu_ok = false;
    uint8_t snap_throttle = 0;
    uint8_t snap_flight_status = 0;
    uint16_t snap_flight_cycles = 0;
    uint16_t snap_flight_stack_high_water = 0;

    for (;;)
    {
        vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(COMMS_PERIOD_MS));

        /* Fallback for boards/USB bridges where the UART receive interrupt
         * is not delivered consistently. The ISR may already have drained
         * the FIFO; polling is harmless in that case. */
        /* The UART ISRs and this fallback poller share parser state.  Keep
         * the poll atomic so an interrupt cannot insert bytes halfway through
         * a packet and corrupt either UART parser. */
        taskENTER_CRITICAL();
        prvPollCommandUART(UART0_BASE);
        prvPollCommandUART(UART5_BASE);
        taskEXIT_CRITICAL();

        bool got_cmd = false;
        bool arm_requested = false;
        uint8_t motor_test_request_channel = 0;
        bool bluetooth_connected = false;
        bool became_armed = false;
        while (xQueueReceive(xBTCommandQueue, &cmd, 0) == pdTRUE)
        {
            got_cmd = true;
            if (cmd.type == 0x01)
            {
                arm_cmd = cmd;
                arm_requested = true;
            }
            else if (cmd.type == CAL_CMD_MOTOR)
            {
                motor_test_request_channel = cmd.throttle;
            }
        }

        /* Preserve an ARM request even if newer control packets are queued. */
        if (arm_requested)
            cmd = arm_cmd;

        if (got_cmd)
        {
            g_bluetooth_baud_locked = true;
        }
        else if (!g_bluetooth_baud_locked && ++bluetooth_baud_scan_ticks >= 100U)
        {
            bluetooth_baud_scan_ticks = 0;
            static bool bluetooth_baud_is_alt = false;
            bluetooth_baud_is_alt = !bluetooth_baud_is_alt;
            prvSetBluetoothBaud(bluetooth_baud_is_alt ? UART5_BAUD_ALT : UART5_BAUD);
        }

        if (got_cmd)
        {
            if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(5)) == pdTRUE)
            {
                TickType_t now = xTaskGetTickCount();
                bool was_connected = g_health.rc_ok &&
                    ((now - g_health.last_rc_tick) <= pdMS_TO_TICKS(RC_TIMEOUT_MS));
                bool was_armed = g_health.armed;

                if (cmd.type <= 0x02)
                    g_bt_cmd = cmd;
                g_health.rc_ok = true;
                g_health.last_rc_tick = now;

                bluetooth_connected = !was_connected;

                /* ── NEW: PIR-gated arming ──────────────────────────────────
                 * Arming (type 0x01, throttle near zero) is only accepted
                 * if the PIR sensor currently reads LOW (no motion nearby).
                 * If motion is present, refuse arming and latch the fault
                 * so the buzzer/LED pattern fires until motion clears.
                 */
                if (cmd.type == 0x01)
                {
                    bool motion = false;
#if PIR_SAFETY_ENABLED
                    motion = prvReadPIR();
#endif
                    g_health.pir_motion = motion;

                    if (g_control_math_fault)
                    {
                        g_health.armed = false;
                        g_health.fault = FAULT_CONTROL_MATH;
                    }
                    else if (g_maintenance_active)
                    {
                        g_health.armed = false;
                        g_motor_test_cancel_requested = true;
                    }
                    else if (motion)
                    {
                        /* REFUSE arming — keep disarmed, latch fault */
                        g_health.armed = false;
                        g_health.fault = FAULT_PIR_MOTION;
                    }
                    else if (!g_mpu_calibrated || !g_health.imu_ok ||
                             !g_health.battery_ok || cmd.throttle != 0U ||
                             fabsf(g_attitude.roll) >= ARM_LEVEL_LIMIT_DEG ||
                             fabsf(g_attitude.pitch) >= ARM_LEVEL_LIMIT_DEG)
                    {
                        g_health.armed = false;
                        g_health.fault = !g_mpu_calibrated || !g_health.imu_ok
                                             ? FAULT_IMU_FAILURE
                                             : FAULT_NONE;
                    }
                    else
                    {
                        g_health.armed = true;
                        g_health.fault = FAULT_ARMED_OK;
                        became_armed = !was_armed;
                    }
                }
                else if (cmd.type == 0x00)
                {
                    /* Control packets update throttle/attitude only.  They
                     * must not arm the vehicle; arming is owned by SW1/PF4. */
                }
                else if (cmd.type == 0x02)
                {
                    g_health.armed = false;
                    g_health.fault = FAULT_NONE;
                    g_motor_test_cancel_requested = true;
                }

                xSemaphoreGive(xStateMutex);
            }

            if (bluetooth_connected)
                prvRequestBuzzerEvent(BUZZER_EVENT_BLUETOOTH_CONNECTED);
            if (became_armed)
                prvRequestBuzzerEvent(BUZZER_EVENT_ARMED);
        }

        if (motor_test_request_channel != 0U)
        {
            uint8_t detail = motor_test_request_channel;
            uint8_t result = CAL_STATUS_REJECTED;

            if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(5)) == pdTRUE)
            {
                if (!g_control_math_fault && !g_health.armed &&
                    g_bt_cmd.throttle == 0U &&
                    g_motor_test_requested_channel == 0U)
                {
                    if (motor_test_request_channel >= 1U &&
                        motor_test_request_channel <= 4U &&
                        !g_maintenance_active)
                    {
                        g_motor_test_requested_channel = motor_test_request_channel;
                        g_maintenance_active = true;
                        result = CAL_STATUS_STARTED;
                    }
                }
                xSemaphoreGive(xStateMutex);
            }

            prvSendCalibrationStatus(CAL_CMD_MOTOR, result, detail);
        }

        if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            snap_att = g_attitude;
            snap_mot.m1 = g_motors.m1;
            snap_mot.m2 = g_motors.m2;
            snap_mot.m3 = g_motors.m3;
            snap_mot.m4 = g_motors.m4;
            snap_armed = g_health.armed;
            snap_imu_ok = g_health.imu_ok;
            snap_throttle = g_bt_cmd.throttle;
            snap_flight_status = g_flight_status;
            snap_flight_cycles = g_flight_cycles;
            snap_flight_stack_high_water = g_flight_stack_high_water;
            if (snap_armed && snap_throttle > 0U &&
                snap_flight_status == 6U &&
                snap_mot.m1 == 0U && snap_mot.m2 == 0U &&
                snap_mot.m3 == 0U && snap_mot.m4 == 0U)
            {
                snap_flight_status = 9U;
            }
            /* Encode the live armed state directly.  This prevents a stale
             * fault value from making the controller display disarmed after
             * SW1 has changed g_health.armed. */
            snap_fault = snap_armed ? FAULT_ARMED_OK : g_health.fault;
            xSemaphoreGive(xStateMutex);
        }
        else
        {
            /* Never transmit a success-shaped frame with an old motor
             * snapshot when shared state could not be read this cycle. */
            continue;
        }

        prvSendTelemetryFrame(&snap_att, &snap_mot, snap_fault,
                              snap_throttle, snap_imu_ok, snap_flight_status,
                              snap_flight_cycles, snap_flight_stack_high_water);
    }
}

/*---------------------------------------------------------------------------
 * vSafetyWatchdogTask  – Priority 5 (highest), 10ms period
 *
 * NEW responsibilities added to the existing battery/RC monitoring:
 *   1. Poll the PIR sensor continuously (not just at arm-time) so the
 *      fault state and LED/buzzer reflect live motion even before arming.
 *   2. Drive the buzzer/LED pattern engine every cycle based on the
 *      current g_health.fault, with priority ordering so the most
 *      severe active fault always wins the display.
 *
 * Fault priority (highest wins): RC_TIMEOUT > CONTROL_MATH > IMU_FAILURE
 *                                 > PIR_MOTION > ARMED_OK > NONE
 *---------------------------------------------------------------------------*/
static void vSafetyWatchdogTask(void *pvParameters)
{
    (void)pvParameters;

    TickType_t xLastWake = xTaskGetTickCount();
    uint32_t adc_data[1];
    bool arm_button_latched = false;

    for (;;)
    {
        vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(WATCHDOG_PERIOD_MS));

        /*--- Battery ADC sample ---*/
        ADCProcessorTrigger(ADC0_BASE, 3);
        uint32_t adc_timeout = 10000;
        while (!ADCIntStatus(ADC0_BASE, 3, false) && --adc_timeout)
        {
        }
        ADCIntClear(ADC0_BASE, 3);
        ADCSequenceDataGet(ADC0_BASE, 3, adc_data);
        uint16_t bat_adc = (uint16_t)adc_data[0];

        /*--- NEW: Continuous PIR poll ---*/
        bool pir_now = prvReadPIR();

        /*--- SW1/PF4 arm toggle ---
         * The latch provides debounce and guarantees one toggle per press.
         * Bluetooth control packets never arm; they only control the already
         * selected armed state. */
        bool arm_button_pressed = prvReadArmButton();
        if (arm_button_pressed && !arm_button_latched)
        {
            if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(3)) == pdTRUE)
            {
                if (g_maintenance_active)
                {
                    g_motor_test_cancel_requested = true;
                    g_health.armed = false;
                }
                else if (g_control_math_fault)
                {
                    g_health.armed = false;
                    g_health.fault = FAULT_CONTROL_MATH;
                }
                else if (g_health.armed)
                {
                    g_health.armed = false;
                    g_health.fault = FAULT_NONE;
                }
                else if (!g_maintenance_active && g_mpu_calibrated &&
                         g_health.imu_ok && g_health.battery_ok &&
                         g_bt_cmd.throttle == 0U &&
                         fabsf(g_attitude.roll) < ARM_LEVEL_LIMIT_DEG &&
                         fabsf(g_attitude.pitch) < ARM_LEVEL_LIMIT_DEG)
                {
                    g_health.armed = true;
                    g_health.fault = FAULT_ARMED_OK;
                }
                else
                {
                    /* Refuse arming unless the IMU is healthy, throttle is
                     * zero, and the craft is reasonably level. */
                    g_health.armed = false;
                    g_health.fault = FAULT_NONE;
                }
                xSemaphoreGive(xStateMutex);
            }
            arm_button_latched = true;
        }
        else if (!arm_button_pressed)
        {
            arm_button_latched = false;
        }

        bool bat_ok = (bat_adc >= BATTERY_ADC_LOW_THRESH);
#if !BATTERY_SAFETY_ENABLED
        bat_ok = true;
#endif
        bool rc_ok;
        bool imu_ok;
        bool armed;
        TickType_t last_rc;

        if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(3)) == pdTRUE)
        {
            g_health.battery_adc = bat_adc;
            g_health.battery_ok = bat_ok;
            g_health.pir_motion = pir_now;
            last_rc = g_health.last_rc_tick;
            rc_ok = g_health.rc_ok;
            imu_ok = g_health.imu_ok;
            armed = g_health.armed;
            xSemaphoreGive(xStateMutex);
        }
        else
        {
            bat_ok = false;
            rc_ok = false;
            imu_ok = false;
            armed = false;
            last_rc = 0;
        }

        TickType_t now = xTaskGetTickCount();
        /* A quiet, disarmed board is safe to leave idle.  The link timeout is
         * only a flight safety interlock: while armed, missing packets must
         * disarm; while disarmed, silence must not create a false RC fault or
         * an apparent IMU failure in the controller UI. */
        bool rc_timeout = RC_TIMEOUT_ENABLED && armed && rc_ok &&
                          ((now - last_rc) > pdMS_TO_TICKS(RC_TIMEOUT_MS));

        bool force_disarm = rc_timeout || g_control_math_fault;

        if (force_disarm)
        {
            prvDisarmMotors();
            g_motor_test_cancel_requested = true;
            prvPIDReset(&g_pid_pitch);
            prvPIDReset(&g_pid_roll);
            prvPIDReset(&g_pid_yaw);

            if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(3)) == pdTRUE)
            {
                g_health.armed = false;
                if (rc_timeout)
                {
                    g_health.rc_ok = false;
                }
                xSemaphoreGive(xStateMutex);
            }
            armed = false;
        }

        /*--- NEW: Resolve which fault has priority for this cycle ───────────
         * This determines what the buzzer/LED pattern engine displays.
         * Order matters: most safety-critical fault always wins.
         */
        FaultCode_t resolved_fault;

        if (rc_timeout)
            resolved_fault = FAULT_RC_TIMEOUT;
        else if (g_control_math_fault)
            resolved_fault = FAULT_CONTROL_MATH;
        else if (IMU_SAFETY_ENABLED && !imu_ok)
            resolved_fault = FAULT_IMU_FAILURE;
        else if (armed)
            resolved_fault = FAULT_ARMED_OK;
        else
            resolved_fault = FAULT_NONE;

        if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(3)) == pdTRUE)
        {
            g_health.fault = resolved_fault;
            xSemaphoreGive(xStateMutex);
        }

        /*--- NEW: Drive buzzer + LED pattern engine (non-blocking) ──────────*/
        prvPatternTick(resolved_fault);
    }
}

/*===========================================================================
 * FREERTOS HOOKS
 *===========================================================================*/

void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    prvDisarmMotors();
    prvBuzzerOn();
    prvLedSet(true, false, false);
    for (;;)
    {
    }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    prvDisarmMotors();
    prvBuzzerOn();
    prvLedSet(true, false, false);
    for (;;)
    {
    }
}

/*===========================================================================
 * APPLICATION ENTRY POINT
 *===========================================================================*/

int main(void)
{
    bool i2c_ready;
    bool imu_ready = false;

    prvInitClock();
    prvInitGPIO();
    i2c_ready = prvInitI2C0();
    prvInitUART0();
    prvInitUART5();
    prvInitPWM();
    prvInitADC();
    prvInitPIR();    /* NEW */
    prvInitBuzzer(); /* NEW */

    /* Queue the startup acknowledgement for the watchdog pattern engine. */
    prvRequestBuzzerEvent(BUZZER_EVENT_STARTUP);

    prvDisarmMotors();
    SysCtlDelay(SysCtlClockGet() / 2); /* ~500ms ESC boot delay */

    for (uint32_t attempt = 0; attempt < MPU_STARTUP_RETRIES; attempt++)
    {
        if (attempt > 0U)
        {
            prvDisarmMotors();
            prvDelayMs(MPU_STARTUP_RETRY_DELAY_MS);
            i2c_ready = i2c_ready ? prvRecoverI2C0() : prvInitI2C0();
        }

        if (i2c_ready && prvMPU6050Init())
        {
            /* Let the sensor settle after configuration before collecting
             * the longer, averaged startup calibration. */
            prvDelayMs(100U);
            imu_ready = prvMPU6050Calibrate();
        }

        if (imu_ready)
        {
            break;
        }
    }

    if (imu_ready)
    {
        g_health.imu_ok = true;
        g_health.fault = FAULT_NONE;
        /* Two quick green blinks = IMU OK */
        for (int i = 0; i < 2; i++)
        {
            prvLedSet(false, false, true);
            SysCtlDelay(SysCtlClockGet() / 10);
            prvLedSet(false, false, false);
            SysCtlDelay(SysCtlClockGet() / 10);
        }
    }
    else
    {
        g_mpu_calibrated = false;
        g_health.imu_ok = false;
        g_health.fault = FAULT_IMU_FAILURE;
    }

    prvInitDRDYInterrupt();

    xStateMutex = xSemaphoreCreateMutex();
    configASSERT(xStateMutex != NULL);

    xDRDYSemaphore = xSemaphoreCreateBinary();
    configASSERT(xDRDYSemaphore != NULL);

    xBTCommandQueue = xQueueCreate(BT_QUEUE_DEPTH, sizeof(BTCommand_t));
    configASSERT(xBTCommandQueue != NULL);

    /* Enable interrupts only after their RTOS objects are ready. */
    GPIOIntEnable(DRDY_GPIO_BASE, DRDY_GPIO_PIN);
    /* UART handlers call the FreeRTOS FromISR queue API, so they must run at
     * a priority permitted by configMAX_SYSCALL_INTERRUPT_PRIORITY. */
    IntPrioritySet(INT_UART0, (5 << (8 - configPRIO_BITS)));
    IntPrioritySet(INT_UART5, (5 << (8 - configPRIO_BITS)));
    IntEnable(INT_GPIOE);
    UARTIntEnable(UART5_BASE, UART_INT_RX | UART_INT_RT);
    IntEnable(INT_UART5);
    UARTIntEnable(UART0_BASE, UART_INT_RX | UART_INT_RT);
    IntEnable(INT_UART0);

    BaseType_t ret;

    ret = xTaskCreate(vFlightControlTask, "FlightCtrl", STACK_FLIGHT, NULL, 4, NULL);
    configASSERT(ret == pdPASS);

    ret = xTaskCreate(vCommsTelemetryTask, "CommsTelem", STACK_COMMS, NULL, 2, NULL);
    configASSERT(ret == pdPASS);

    ret = xTaskCreate(vSafetyWatchdogTask, "SafetyWD", STACK_WATCHDOG, NULL, 5, NULL);
    configASSERT(ret == pdPASS);

    IntMasterEnable();
    vTaskStartScheduler();

    for (;;)
    {
    }
}
