/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <errno.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct
{
    uint32_t current_raw;
    uint32_t tach_raw;
    uint8_t current_clip;
    uint8_t tach_clip;
} AnalogSample;

typedef enum
{
    CTRL_IDLE, CTRL_MANUAL, CTRL_ARMED, CTRL_FAULT
} ControlState;

typedef enum
{
    FAULT_NONE, FAULT_TIMEOUT, FAULT_ADC, FAULT_CLIP,
    FAULT_CURRENT, FAULT_COMMAND, FAULT_UART, FAULT_DAC
} ControlFault;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define DAC_MIN       1100
#define DAC_MAX       3050
#define DAC_NEUTRAL   2087

// IO commands use the same absolute DAC limits as manual commands.
#define IO_TIMEOUT_MS       100U
#define IO_ADC_STALE_MS     25U
// Provisional software trip on averaged, calibrated current (both signs).
// Not a replacement for hardware protection; calibration is extrapolated here.
#define CURRENT_TRIP_MA     800L
#define UART_RX_TIMEOUT_MS  1U
#define UART_TX_BYTE_MS     2U

#if DAC_MIN > DAC_NEUTRAL || DAC_NEUTRAL > DAC_MAX || DAC_MIN < 0 || DAC_MAX > 4095
#error "Invalid DAC limits"
#endif

#define ENC_COUNTS_PER_REV  1440U
#define ENC_SAMPLE_MS       100U

// ADC1: 12-bit, 16x oversampling, right shift 2, two ranks.
#define ADC_BUFFER_SIZE       64U
#define ADC_MAX_CODE          16380U
#define ADC_VREF_MV           3266.0f  // Estimated effective reference; verify VREF+ physically.
#define ADC_STALE_MS          100U

// End-to-end calibration from 14 steady-state experimental points.
// AI0 reference: Quanser AI0 (mV), nominal sensitivity 1 mV/mA.
// AI4 reference: signed encoder speed (RPM), checked against external tach.
// Validated only over the measured ranges; larger currents are extrapolated.
#define AI0_CURRENT_INTERCEPT_MA  1671.685395f
#define AI0_CURRENT_MA_PER_CODE   (-0.206236288f)
#define AI4_SPEED_INTERCEPT_RPM   9100.883833f
#define AI4_SPEED_RPM_PER_CODE    (-1.130465692f)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

DAC_HandleTypeDef hdac1;

UART_HandleTypeDef hlpuart1;

TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */

uint32_t dac_value = DAC_NEUTRAL;

static ControlState control_state = CTRL_IDLE;
static ControlFault control_fault = FAULT_NONE;
static uint32_t io_last_tick = 0;
static uint8_t dac_started = 0;
static uint8_t dac_ok = 0;

uint8_t rx_byte;
char rx_buffer[32];
uint8_t rx_index = 0;
uint8_t rx_overflow = 0;

char tx_buffer[320];

uint32_t last_led_tick = 0;

uint32_t encoder_zero = 0;
uint32_t encoder_previous = 0;
uint32_t encoder_last_tick = 0;
int32_t encoder_rpm = 0;
uint32_t encoder_freq = 0;

// DMA must be in ordinary DMA-accessible SRAM, not CCM SRAM.
// Half-word memory and peripheral transfers; ranks alternate AI0, AI4.
static volatile uint16_t adc_buffer[ADC_BUFFER_SIZE] __attribute__((aligned(4)));
static volatile AnalogSample adc_latest;
static volatile uint32_t adc_last_tick = 0;
static volatile uint8_t adc_ready = 0;
static volatile uint8_t adc_error = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_DAC1_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Interpret a modulo-2^32 counter difference as signed displacement.
static int32_t Encoder_Delta(uint32_t current, uint32_t previous)
{
    uint32_t diff = current - previous;
    if (diff <= INT32_MAX)
        return (int32_t)diff;
    return (int32_t)((int64_t)diff - 4294967296LL);
}

static int32_t Encoder_Position(void)
{
    return Encoder_Delta(__HAL_TIM_GET_COUNTER(&htim2), encoder_zero);
}

static void Encoder_Update(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t dt = now - encoder_last_tick;

    if (dt >= ENC_SAMPLE_MS)
    {
        uint32_t current = __HAL_TIM_GET_COUNTER(&htim2);
        int32_t delta = Encoder_Delta(current, encoder_previous);
        int64_t magnitude = (delta < 0) ? -(int64_t)delta : delta;

        encoder_freq = (uint32_t)(magnitude * 1000 / dt);
        encoder_rpm = (int32_t)((int64_t)delta * 60000 /
                          ((int64_t)ENC_COUNTS_PER_REV * dt));

        encoder_previous = current;
        encoder_last_tick = now;
    }
}

// Format angle without enabling floating-point printf in newlib-nano.
static void Encoder_FormatPosition(char *buffer, size_t size, int32_t count)
{
    uint32_t magnitude = (count < 0) ? (uint32_t)(-(int64_t)count)
                                     : (uint32_t)count;
    uint64_t angle100 = (uint64_t)magnitude * 36000U / ENC_COUNTS_PER_REV;

    snprintf(buffer, size, "POS = %ld counts, %s%lu.%02lu deg",
             (long)count, (count < 0) ? "-" : "",
             (unsigned long)(angle100 / 100),
             (unsigned long)(angle100 % 100));
}

// Snapshot both channels from the same completed DMA half-buffer.
// Keep the interrupt-masked section short; do not format or transmit here.
static uint8_t ADC_GetSampleMaxAge(AnalogSample *sample, uint32_t max_age)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t ready = adc_ready;
    uint8_t error = adc_error;
    uint32_t tick = adc_last_tick;
    sample->current_raw = adc_latest.current_raw;
    sample->tach_raw = adc_latest.tach_raw;
    sample->current_clip = adc_latest.current_clip;
    sample->tach_clip = adc_latest.tach_clip;
    __set_PRIMASK(primask);

    return ready && !error && (HAL_GetTick() - tick <= max_age);
}

static uint8_t ADC_GetSample(AnalogSample *sample)
{
    return ADC_GetSampleMaxAge(sample, ADC_STALE_MS);
}

static float ADC_ToMillivolts(uint32_t raw)
{
    return (float)raw * ADC_VREF_MV / (float)ADC_MAX_CODE;
}

static long RoundSigned(float value)
{
    return (long)(value >= 0.0f ? value + 0.5f : value - 0.5f);
}

static long ADC_Current_mA(uint32_t raw)
{
    // Direct raw-code calibration; independent of ADC_VREF_MV diagnostic scale.
    return RoundSigned(AI0_CURRENT_INTERCEPT_MA + AI0_CURRENT_MA_PER_CODE * (float)raw);
}

static long ADC_Tach_RPM(uint32_t raw)
{
    return RoundSigned(AI4_SPEED_INTERCEPT_RPM + AI4_SPEED_RPM_PER_CODE * (float)raw);
}

// Format values as integers; no floating-point printf linker option needed.
static void ADC_FormatCurrent(char *out, size_t size, const AnalogSample *sample)
{
    if (sample->current_clip)
        snprintf(out, size, "Current = SATURATED");
    else
        snprintf(out, size, "Current = %ld mA", ADC_Current_mA(sample->current_raw));
}

static void ADC_FormatTach(char *out, size_t size, const AnalogSample *sample)
{
    if (sample->tach_clip)
        snprintf(out, size, "Analog speed = SATURATED");
    else
        snprintf(out, size, "Analog speed = %ld RPM", ADC_Tach_RPM(sample->tach_raw));
}


// All control-state and DAC writes run in the main context, not in ADC IRQs.
static uint8_t DAC_Apply(uint32_t value)
{
    if (!dac_started || value < DAC_MIN || value > DAC_MAX ||
        HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, value) != HAL_OK)
    {
        dac_ok = 0;
        return 0;
    }
    dac_value = value;
    dac_ok = 1;
    return 1;
}

static const char *Control_FaultName(ControlFault fault)
{
    switch (fault)
    {
        case FAULT_TIMEOUT: return "TIMEOUT";
        case FAULT_ADC:     return "ADC";
        case FAULT_CLIP:    return "ADC_CLIP";
        case FAULT_CURRENT: return "OVERCURRENT";
        case FAULT_COMMAND: return "BAD_COMMAND";
        case FAULT_UART:    return "UART";
        case FAULT_DAC:     return "DAC";
        default:            return "NONE";
    }
}

static const char *Control_StateName(void)
{
    switch (control_state)
    {
        case CTRL_MANUAL: return "MANUAL";
        case CTRL_ARMED:  return "ARMED";
        case CTRL_FAULT:  return "FAULT";
        default:          return "IDLE";
    }
}

static void Control_Trip(ControlFault fault)
{
    // Preserve the first fault, unless the attempt to neutralize the DAC fails.
    if (control_state != CTRL_FAULT)
        control_fault = fault;
    control_state = CTRL_FAULT;
    if (!DAC_Apply(DAC_NEUTRAL))
        control_fault = FAULT_DAC;
}

static ControlFault Control_CheckSensors(AnalogSample *sample)
{
    if (!ADC_GetSampleMaxAge(sample, IO_ADC_STALE_MS))
        return FAULT_ADC;
    if (sample->current_clip || sample->tach_clip)
        return FAULT_CLIP;
    long current = ADC_Current_mA(sample->current_raw);
    if (current >= CURRENT_TRIP_MA || current <= -CURRENT_TRIP_MA)
        return FAULT_CURRENT;
    return FAULT_NONE;
}

static void Control_Service(void)
{
    if (control_state == CTRL_FAULT)
    {
        // Retry a failed neutral write; never resume the previous command.
        if (!dac_ok || dac_value != DAC_NEUTRAL)
            if (!DAC_Apply(DAC_NEUTRAL)) control_fault = FAULT_DAC;
        return;
    }

    if (control_state == CTRL_ARMED &&
        (uint32_t)(HAL_GetTick() - io_last_tick) >= IO_TIMEOUT_MS)
    {
        Control_Trip(FAULT_TIMEOUT);
        return;
    }

    if (control_state == CTRL_ARMED || control_state == CTRL_MANUAL)
    {
        AnalogSample sample;
        ControlFault fault = Control_CheckSensors(&sample);
        if (fault != FAULT_NONE) Control_Trip(fault);
    }
}

static void Control_ErrorReply(const char *reason)
{
    snprintf(tx_buffer, sizeof(tx_buffer), "ERR,%s\r\n", reason);
}

static void Control_FaultReply(void)
{
    Control_ErrorReply(Control_FaultName(control_fault));
}

static void Control_BadCommand(void)
{
    if (control_state == CTRL_ARMED || control_state == CTRL_MANUAL)
        Control_Trip(FAULT_COMMAND);
    if (control_state == CTRL_FAULT)
        Control_FaultReply();
    else
        Control_ErrorReply("BAD_COMMAND");
}

// ARM always neutralizes first. Only ARM can clear a latched control fault.
static void Control_Arm(void)
{
    if (!DAC_Apply(DAC_NEUTRAL))
    {
        Control_Trip(FAULT_DAC);
        Control_FaultReply();
        return;
    }

    AnalogSample sample;
    ControlFault fault = Control_CheckSensors(&sample);
    if (fault != FAULT_NONE)
    {
        Control_Trip(fault);
        // Report the present obstacle even when an older fault is latched.
        Control_ErrorReply(Control_FaultName(fault));
        return;
    }

    control_fault = FAULT_NONE;
    io_last_tick = HAL_GetTick();
    control_state = CTRL_ARMED;
    snprintf(tx_buffer, sizeof(tx_buffer), "OK,ARM,%lu\r\n",
             (unsigned long)dac_value);
}

static void Control_Stop(void)
{
    if (!DAC_Apply(DAC_NEUTRAL))
    {
        Control_Trip(FAULT_DAC);
        Control_FaultReply();
        return;
    }
    if (control_state != CTRL_FAULT)
    {
        control_state = CTRL_IDLE;
        control_fault = FAULT_NONE;
    }
    // Preserve the legacy STOP response; STOP does not clear a latched fault.
    snprintf(tx_buffer, sizeof(tx_buffer), "STOP: DAC = %lu\r\n",
             (unsigned long)dac_value);
}

// IO uses strict unsigned decimal counts; no whitespace, signs or suffixes.
static uint8_t IO_ParseDAC(const char *text, uint32_t *value)
{
    uint32_t n = 0;
    if (*text == '\0') return 0;
    while (*text)
    {
        if (*text < '0' || *text > '9') return 0;
        n = n * 10U + (uint32_t)(*text++ - '0');
        // Prevent overflow and reject values above the absolute DAC range.
        if (n > DAC_MAX) return 0;
    }
    if (n < DAC_MIN) return 0;
    *value = n;
    return 1;
}

static void Control_IO(const char *argument)
{
    uint32_t requested;
    Control_Service(); // Check expiration again before accepting any command.
    if (control_state == CTRL_FAULT)
    {
        Control_FaultReply();
        return;
    }
    if (control_state != CTRL_ARMED)
    {
        Control_ErrorReply("NOT_ARMED");
        return;
    }
    if (!IO_ParseDAC(argument, &requested))
    {
        Control_BadCommand();
        return;
    }

    AnalogSample sample;
    ControlFault fault = Control_CheckSensors(&sample);
    if (fault != FAULT_NONE)
    {
        Control_Trip(fault);
        Control_FaultReply();
        return;
    }

    // Latest completed ADC block is a snapshot BEFORE this new DAC command.
    // This is a sampled control exchange, not an instantaneous plant response.
    long current = ADC_Current_mA(sample.current_raw);
    long speed = ADC_Tach_RPM(sample.tach_raw);
    int32_t position = Encoder_Position();

    if (!DAC_Apply(requested))
    {
        Control_Trip(FAULT_DAC);
        Control_FaultReply();
        return;
    }

    io_last_tick = HAL_GetTick(); // Only a valid IO command refreshes this timer.
    snprintf(tx_buffer, sizeof(tx_buffer), "DATA,%lu,%ld,%ld,%ld\r\n",
             (unsigned long)dac_value, current, speed, (long)position);
}

// Legacy numeric commands remain available for bench diagnostics in IDLE/MANUAL.
// They cannot bypass a latched fault or take over an armed LabVIEW session.
// Legacy mode deliberately has no IO watchdog, preserving manual bench behavior.
static void Control_Manual(uint32_t requested)
{
    if (control_state == CTRL_FAULT)
    {
        Control_FaultReply();
        return;
    }
    if (control_state == CTRL_ARMED)
    {
        Control_BadCommand();
        return;
    }
    if (requested != DAC_NEUTRAL)
    {
        AnalogSample sample;
        ControlFault fault = Control_CheckSensors(&sample);
        if (fault != FAULT_NONE)
        {
            Control_Trip(fault);
            Control_FaultReply();
            return;
        }
    }
    if (!DAC_Apply(requested))
    {
        Control_Trip(FAULT_DAC);
        Control_FaultReply();
        return;
    }
    control_state = (requested == DAC_NEUTRAL) ? CTRL_IDLE : CTRL_MANUAL;
    snprintf(tx_buffer, sizeof(tx_buffer), "OK: DAC = %lu\r\n",
             (unsigned long)dac_value);
}

// Poll hardware errors explicitly because HAL polling RX need not report all
// framing/overrun errors. Discard the damaged partial command until end-of-line.
static uint8_t Serial_CheckError(void)
{
    if (__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_ORE) ||
        __HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_FE) ||
        __HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_NE) ||
        __HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_PE))
    {
        __HAL_UART_CLEAR_FLAG(&hlpuart1, UART_CLEAR_OREF | UART_CLEAR_FEF |
                                        UART_CLEAR_NEF | UART_CLEAR_PEF);
        __HAL_UART_SEND_REQ(&hlpuart1, UART_RXDATA_FLUSH_REQUEST);
        rx_index = 0;
        rx_overflow = 1;
        if (control_state == CTRL_ARMED || control_state == CTRL_MANUAL)
            Control_Trip(FAULT_UART);
        return 1;
    }
    return 0;
}

// Keep the existing polling UART (no new IRQ/DMA configuration required).
// Bound each HAL TX wait and service the protection between bytes.
// The host must use request-response, without pipelining commands.
static void Serial_SendResponse(void)
{
    Control_Service();
    if (control_state == CTRL_FAULT &&
        (strncmp(tx_buffer, "DATA,", 5) == 0 ||
         strncmp(tx_buffer, "OK,ARM,", 7) == 0 ||
         strncmp(tx_buffer, "OK: DAC =", 9) == 0))
        Control_FaultReply();

    size_t length = strlen(tx_buffer);
    for (size_t i = 0; i < length; ++i)
    {
        Control_Service();
        if (HAL_UART_Transmit(&hlpuart1, (uint8_t *)&tx_buffer[i], 1U,
                              UART_TX_BYTE_MS) != HAL_OK)
        {
            if (control_state == CTRL_ARMED || control_state == CTRL_MANUAL)
                Control_Trip(FAULT_UART);
            break;
        }
    }
    Control_Service();
}


static void Serial_ProcessCommand(void)
{
    Control_Service();
    if (rx_overflow)
    {
        Control_BadCommand();
        return;
    }

    rx_buffer[rx_index] = '\0';
    char *end;
    errno = 0;
    long value = strtol(rx_buffer, &end, 10);
    uint8_t numeric_ok = (errno != ERANGE && end != rx_buffer && *end == '\0');

    if (strcmp(rx_buffer, "STOP") == 0)
        Control_Stop();
    else if (strcmp(rx_buffer, "ARM") == 0)
        Control_Arm();
    else if (strcmp(rx_buffer, "STATUS") == 0)
    {
        if (!dac_ok)
            Control_ErrorReply("DAC");
        else
            snprintf(tx_buffer, sizeof(tx_buffer), "STATE,%s,%s,%lu\r\n",
                     Control_StateName(), Control_FaultName(control_fault),
                     (unsigned long)dac_value);
    }
    else if (strncmp(rx_buffer, "IO,", 3) == 0)
        Control_IO(rx_buffer + 3);
    else if (strcmp(rx_buffer, "GET") == 0 && !dac_ok)
        Control_ErrorReply("DAC");
    // GET command
    else if (strcmp(rx_buffer, "GET") == 0)
    {
        snprintf(tx_buffer, sizeof(tx_buffer),
                 "DAC = %lu\r\n",
                 (unsigned long)dac_value);
    }

    // Read angular position
    else if (strcmp(rx_buffer, "POS") == 0)
    {
        char position[64];
        Encoder_FormatPosition(position, sizeof(position),
                               Encoder_Position());
        snprintf(tx_buffer, sizeof(tx_buffer), "%s\r\n", position);
    }

    // Set the current position as zero without resetting TIM2
    else if (strcmp(rx_buffer, "ZERO") == 0)
    {
        encoder_zero = __HAL_TIM_GET_COUNTER(&htim2);
        snprintf(tx_buffer, sizeof(tx_buffer), "OK: Position zeroed\r\n");
    }

    // Read signed velocity
    else if (strcmp(rx_buffer, "RPM") == 0)
    {
        snprintf(tx_buffer, sizeof(tx_buffer), "RPM = %ld\r\n",
                 (long)encoder_rpm);
    }

    // Read estimated clock frequency
    else if (strcmp(rx_buffer, "FREQ") == 0)
    {
        snprintf(tx_buffer, sizeof(tx_buffer), "FREQ = %lu Hz\r\n",
                 (unsigned long)encoder_freq);
    }

    // Averaged oversampled ADC codes and conditioned voltages.
    else if (strcmp(rx_buffer, "ADC") == 0)
    {
        AnalogSample sample;
        if (ADC_GetSample(&sample))
        {
            // Display 0.1 mV increments without floating printf.
            unsigned long i10 = (unsigned long)(ADC_ToMillivolts(sample.current_raw) * 10.0f + 0.5f);
            unsigned long t10 = (unsigned long)(ADC_ToMillivolts(sample.tach_raw) * 10.0f + 0.5f);
            snprintf(tx_buffer, sizeof(tx_buffer),
                     "AI0 ADC = %lu, %lu.%lu mV%s\r\n"
                     "AI4 ADC = %lu, %lu.%lu mV%s\r\n",
                     (unsigned long)sample.current_raw, i10 / 10, i10 % 10,
                     sample.current_clip ? " (SATURATED)" : "",
                     (unsigned long)sample.tach_raw, t10 / 10, t10 % 10,
                     sample.tach_clip ? " (SATURATED)" : "");
        }
        else
            snprintf(tx_buffer, sizeof(tx_buffer), "ERROR: ADC data unavailable\r\n");
    }

    // Calibrated motor current (signed mA).
    else if (strcmp(rx_buffer, "CUR") == 0)
    {
        AnalogSample sample;
        if (ADC_GetSample(&sample))
        {
            char current[48];
            ADC_FormatCurrent(current, sizeof(current), &sample);
            snprintf(tx_buffer, sizeof(tx_buffer), "%s\r\n", current);
        }
        else
            snprintf(tx_buffer, sizeof(tx_buffer), "ERROR: ADC data unavailable\r\n");
    }

    // Analog tachometer speed (signed RPM, nominal sensor gain).
    else if (strcmp(rx_buffer, "TACH") == 0)
    {
        AnalogSample sample;
        if (ADC_GetSample(&sample))
        {
            char tach[48];
            ADC_FormatTach(tach, sizeof(tach), &sample);
            snprintf(tx_buffer, sizeof(tx_buffer), "%s\r\n", tach);
        }
        else
            snprintf(tx_buffer, sizeof(tx_buffer), "ERROR: ADC data unavailable\r\n");
    }

    // Read all available physical measurements.
    else if (strcmp(rx_buffer, "READ") == 0)
    {
        char position[64];
        char current[48];
        char tach[48];
        AnalogSample sample;
        Encoder_FormatPosition(position, sizeof(position),
                               Encoder_Position());
        if (ADC_GetSample(&sample))
        {
            ADC_FormatCurrent(current, sizeof(current), &sample);
            ADC_FormatTach(tach, sizeof(tach), &sample);
        }
        else
        {
            snprintf(current, sizeof(current), "Current = UNAVAILABLE");
            snprintf(tach, sizeof(tach), "Analog speed = UNAVAILABLE");
        }
        snprintf(tx_buffer, sizeof(tx_buffer),
                 "DAC = %lu\r\n%s\r\nRPM = %ld\r\nFREQ = %lu Hz\r\n%s\r\n%s\r\n",
                 (unsigned long)dac_value, position,
                 (long)encoder_rpm, (unsigned long)encoder_freq,
                 current, tach);
    }


    // Legacy numerical command
    else if (numeric_ok && value >= DAC_MIN && value <= DAC_MAX)
        Control_Manual((uint32_t)value);
    else
    {
        if (control_state == CTRL_ARMED || control_state == CTRL_MANUAL ||
            control_state == CTRL_FAULT || strncmp(rx_buffer, "IO", 2) == 0)
            Control_BadCommand();
        else
            snprintf(tx_buffer, sizeof(tx_buffer),
                     "ERROR: Enter %d to %d or GET STOP POS ZERO RPM FREQ ADC CUR TACH READ ARM STATUS IO,<DAC>\r\n",
                     DAC_MIN, DAC_MAX);
    }
}

static void Serial_Poll(void)
{
    if (Serial_CheckError()) return;
    HAL_StatusTypeDef status = HAL_UART_Receive(&hlpuart1, &rx_byte, 1U,
                                                UART_RX_TIMEOUT_MS);
    if (Serial_CheckError()) return;
    if (status != HAL_OK)
    {
        if (status != HAL_TIMEOUT &&
            (control_state == CTRL_ARMED || control_state == CTRL_MANUAL))
            Control_Trip(FAULT_UART);
        return;
    }

    if (rx_byte == '\r' || rx_byte == '\n')
    {
        if (rx_index > 0 || rx_overflow)
        {
            Serial_ProcessCommand();
            rx_index = 0;
            rx_overflow = 0;
            Serial_SendResponse();
        }
    }
    else if (rx_byte < 32U || rx_byte > 126U)
        rx_overflow = 1;
    else if (rx_index < sizeof(rx_buffer) - 1U && !rx_overflow)
        rx_buffer[rx_index++] = (char)rx_byte;
    else
        rx_overflow = 1;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_DAC1_Init();
  MX_LPUART1_UART_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */

  if (HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1,
                       DAC_ALIGN_12B_R, DAC_NEUTRAL) != HAL_OK)
      Error_Handler();

  if (HAL_DAC_Start(&hdac1, DAC_CHANNEL_1) != HAL_OK)
      Error_Handler();

  dac_started = 1;
  dac_ok = 1;

  __HAL_TIM_SET_COUNTER(&htim2, 0);
  if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK)
  {
      Error_Handler();
  }
  encoder_zero = __HAL_TIM_GET_COUNTER(&htim2);
  encoder_previous = encoder_zero;
  encoder_last_tick = HAL_GetTick();

  // DAC is already at neutral before ADC calibration/startup.
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
      Error_Handler();
  }
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buffer, ADC_BUFFER_SIZE) != HAL_OK)
  {
      Error_Handler();
  }

  snprintf(tx_buffer, sizeof(tx_buffer),
           "\r\nDCMCT Controller Ready\r\n"
           "DAC = %lu\r\n"
           "Allowed range: %d - %d\r\n"
           "GET STOP POS ZERO RPM FREQ ADC CUR TACH READ ARM STATUS IO,<DAC>\r\n",
           (unsigned long)dac_value,
           DAC_MIN, DAC_MAX);

  HAL_UART_Transmit(&hlpuart1,
                    (uint8_t *)tx_buffer,
                    strlen(tx_buffer), 100);

  /* USER CODE END 2 */

  /* Initialize led */
  BSP_LED_Init(LED_GREEN);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    Encoder_Update();

    // Non-blocking LED blink
    if (HAL_GetTick() - last_led_tick >= 500)
    {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
        last_led_tick = HAL_GetTick();
    }

    Control_Service();
    Serial_Poll();
    Control_Service();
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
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

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc1.Init.OversamplingMode = ENABLE;
  hadc1.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_16;
  hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_2;
  hadc1.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
  hadc1.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 115200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_CLOCKPLUSDIRECTION_X1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// Process only a completed half-buffer, while DMA writes the other half.
// 32 elements per half = 16 oversampled results per channel.
static void ADC_ProcessBlock(uint32_t start)
{
    uint32_t sum_i = 0;
    uint32_t sum_t = 0;
    uint8_t clip_i = 0;
    uint8_t clip_t = 0;
    const uint32_t pairs = ADC_BUFFER_SIZE / 4U;

    for (uint32_t j = 0; j < pairs; ++j)
    {
        uint16_t i = adc_buffer[start + 2U * j];
        uint16_t t = adc_buffer[start + 2U * j + 1U];
        sum_i += i;
        sum_t += t;
        if (i == 0U || i >= ADC_MAX_CODE) clip_i = 1;
        if (t == 0U || t >= ADC_MAX_CODE) clip_t = 1;
    }

    adc_latest.current_raw = (sum_i + pairs / 2U) / pairs;
    adc_latest.tach_raw = (sum_t + pairs / 2U) / pairs;
    adc_latest.current_clip = clip_i;
    adc_latest.tach_clip = clip_t;
    adc_last_tick = HAL_GetTick();
    adc_ready = 1;
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
        ADC_ProcessBlock(0U);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
        ADC_ProcessBlock(ADC_BUFFER_SIZE / 2U);
}

// Latch reported HAL ADC/DMA errors until reset; don't display stale data.
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
        adc_error = 1;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* Best effort: neutralize a DAC that was successfully started. */
  if (dac_started)
      (void)HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1,
                             DAC_ALIGN_12B_R, DAC_NEUTRAL);
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
