/******************************************************************************
 * @file    main.c — Slave_Only_Motor_Test (EM04 DMC)
 * @brief   Standalone Open-Loop Bidirectional DRV8411A H-Bridge Test Firmware
 *          - NO Master required, NO PID, NO SIN/COS sensors!
 *          - Auto-cycles M1 FWD -> STOP -> M1 REV -> STOP -> M2 FWD -> STOP
 *            -> M2 REV -> STOP -> BOTH FWD -> STOP -> BOTH REV -> STOP
 *            starting 2 s after boot.
 *          - Live Serial CLI on UART4 (PC10 TX / PC11 RX @ 115200 8N1):
 *              F1 <0..100>   Motor 1 Forward
 *              R1 <0..100>   Motor 1 Reverse
 *              F2 <0..100>   Motor 2 Forward
 *              R2 <0..100>   Motor 2 Reverse
 *              B <-100..100> Both motors signed %
 *              S             Stop (coast Hi-Z)
 *              A             Auto cycle ON
 *              C             Clear latched nFAULT
 *              P             Print status
 *              H             Help
 ******************************************************************************/
#include "main.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

UART_HandleTypeDef huart4;
TIM_HandleTypeDef  htim3;

#define RX_RING_SIZE 128U
static volatile uint8_t  vcp_ring[RX_RING_SIZE];
static volatile uint16_t vcp_head = 0U, vcp_tail = 0U;

static int8_t   g_m1_pct = 0;
static int8_t   g_m2_pct = 0;
static uint8_t  g_auto_mode = 1U;
static uint8_t  g_fault_latched = 0U;
static uint16_t g_ticks[4] = {0, 0, 0, 0}; /* M1_IN1, M1_IN2, M2_IN1, M2_IN2 */

static void SystemPower_Config(void);
static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_UART4_Init(void);

void VCP_ISR_PushByte(uint8_t b)
{
    uint16_t nxt = (uint16_t)((vcp_head + 1U) % RX_RING_SIZE);
    if (nxt != vcp_tail) { vcp_ring[vcp_head] = b; vcp_head = nxt; }
}

static int pop_byte(uint8_t *out)
{
    if (vcp_tail == vcp_head) return 0;
    *out = vcp_ring[vcp_tail];
    vcp_tail = (uint16_t)((vcp_tail + 1U) % RX_RING_SIZE);
    return 1;
}

static void log_str(const char *s)
{
    HAL_UART_Transmit(&huart4, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

static uint8_t read_nfault_low(void)
{
    return (HAL_GPIO_ReadPin(M12_NFAULT_GPIO_Port, M12_NFAULT_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
}

static void apply_motor(uint8_t idx, int8_t pct)
{
    if (pct > 100)  pct = 100;
    if (pct < -100) pct = -100;

    if (read_nfault_low()) {
        g_fault_latched = 1U;
    }
    if (g_fault_latched) {
        pct = 0;
    }

    uint32_t mag = (uint32_t)(pct < 0 ? -pct : pct);
    uint32_t ticks = (mag * PWM_PERIOD_TICKS) / 100U;

    if (idx == 0U) {
        g_m1_pct = pct;
        uint32_t t1 = (pct > 0) ? ticks : 0U;
        uint32_t t2 = (pct < 0) ? ticks : 0U;
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, t1);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, t2);
        g_ticks[0] = (uint16_t)t1;
        g_ticks[1] = (uint16_t)t2;
    } else {
        g_m2_pct = pct;
        uint32_t t3 = (pct > 0) ? ticks : 0U;
        uint32_t t4 = (pct < 0) ? ticks : 0U;
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, t3);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, t4);
        g_ticks[2] = (uint16_t)t3;
        g_ticks[3] = (uint16_t)t4;
    }
}

static void stop_all(void)
{
    g_m1_pct = 0; g_m2_pct = 0;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
    g_ticks[0] = g_ticks[1] = g_ticks[2] = g_ticks[3] = 0U;
}

static void print_help(void)
{
    log_str("\r\n--- DMC SLAVE-ONLY BIDIRECTIONAL MOTOR TEST ---\r\n");
    log_str(" F1 <0-100>   : Motor 1 Forward (PC6=PWM, PC7=0)\r\n");
    log_str(" R1 <0-100>   : Motor 1 Reverse (PC6=0,   PC7=PWM)\r\n");
    log_str(" F2 <0-100>   : Motor 2 Forward (PC8=PWM, PC9=0)\r\n");
    log_str(" R2 <0-100>   : Motor 2 Reverse (PC8=0,   PC9=PWM)\r\n");
    log_str(" B <-100..100>: Both motors signed %\r\n");
    log_str(" S            : Stop all (Hi-Z coast)\r\n");
    log_str(" A            : Resume Auto FWD/STOP/REV cycle\r\n");
    log_str(" C            : Clear latched nFAULT\r\n");
    log_str(" P            : Print live pin/PWM status\r\n");
    log_str("------------------------------------------------\r\n");
}

static void print_status(const char *phase)
{
    char line[160];
    snprintf(line, sizeof(line),
        "[%s] M1=%+4d%% (IN1=%4u IN2=%4u) | M2=%+4d%% (IN1=%4u IN2=%4u) | nFLT=%s%s\r\n",
        phase,
        (int)g_m1_pct, (unsigned)g_ticks[0], (unsigned)g_ticks[1],
        (int)g_m2_pct, (unsigned)g_ticks[2], (unsigned)g_ticks[3],
        read_nfault_low() ? "LOW!" : "HIGH",
        g_fault_latched ? "(LATCHED)" : "");
    log_str(line);
}

static void handle_cmd(char *cmd)
{
    while (*cmd == ' ' || *cmd == '\t') cmd++;
    if (*cmd == '\0') return;

    if (strcasecmp(cmd, "S") == 0 || strcasecmp(cmd, "STOP") == 0) {
        g_auto_mode = 0U;
        stop_all();
        log_str("OK: STOPPED (AUTO OFF)\r\n");
    } else if (strcasecmp(cmd, "A") == 0 || strcasecmp(cmd, "AUTO") == 0) {
        g_auto_mode = 1U;
        log_str("OK: AUTO CYCLE ON\r\n");
    } else if (strcasecmp(cmd, "C") == 0 || strcasecmp(cmd, "CLEAR") == 0) {
        g_fault_latched = read_nfault_low();
        log_str(g_fault_latched ? "WARN: PG7 nFAULT still LOW!\r\n" : "OK: Fault cleared\r\n");
    } else if (strcasecmp(cmd, "P") == 0) {
        print_status(g_auto_mode ? "AUTO" : "MAN");
    } else if (strcasecmp(cmd, "H") == 0 || strcasecmp(cmd, "?") == 0) {
        print_help();
    } else if (strncasecmp(cmd, "F1", 2) == 0) {
        int v = atoi(cmd + 2); if (v <= 0) v = 50; if (v > 100) v = 100;
        g_auto_mode = 0U; apply_motor(0U, (int8_t)v);
        print_status("MAN-F1");
    } else if (strncasecmp(cmd, "R1", 2) == 0) {
        int v = atoi(cmd + 2); if (v <= 0) v = 50; if (v > 100) v = 100;
        g_auto_mode = 0U; apply_motor(0U, (int8_t)(-v));
        print_status("MAN-R1");
    } else if (strncasecmp(cmd, "F2", 2) == 0) {
        int v = atoi(cmd + 2); if (v <= 0) v = 50; if (v > 100) v = 100;
        g_auto_mode = 0U; apply_motor(1U, (int8_t)v);
        print_status("MAN-F2");
    } else if (strncasecmp(cmd, "R2", 2) == 0) {
        int v = atoi(cmd + 2); if (v <= 0) v = 50; if (v > 100) v = 100;
        g_auto_mode = 0U; apply_motor(1U, (int8_t)(-v));
        print_status("MAN-R2");
    } else if (strncasecmp(cmd, "B", 1) == 0) {
        int v = atoi(cmd + 1); if (v > 100) v = 100; if (v < -100) v = -100;
        g_auto_mode = 0U; apply_motor(0U, (int8_t)v); apply_motor(1U, (int8_t)v);
        print_status("MAN-BOTH");
    } else {
        log_str("Unknown cmd. Send H for help.\r\n");
    }
}

typedef struct {
    const char *name;
    int8_t m1;
    int8_t m2;
    uint32_t ms;
} AutoStep_t;

static const AutoStep_t k_steps[] = {
    { "BOOT_WAIT", 0,   0, 2000 },
    { "M1_FWD",   50,   0, 2000 },
    { "COAST",     0,   0, 1000 },
    { "M1_REV",  -50,   0, 2000 },
    { "COAST",     0,   0, 1000 },
    { "M2_FWD",    0,  50, 2000 },
    { "COAST",     0,   0, 1000 },
    { "M2_REV",    0, -50, 2000 },
    { "COAST",     0,   0, 1000 },
    { "BOTH_FWD", 50,  50, 2000 },
    { "COAST",     0,   0, 1000 },
    { "BOTH_REV",-50, -50, 2000 },
    { "COAST",     0,   0, 1500 },
};

int main(void)
{
    HAL_Init();
    SystemPower_Config();
    SystemClock_Config();

    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWREx_EnableVddA();
    HAL_PWREx_EnableVddIO2();

    MX_GPIO_Init();
    MX_TIM3_Init();
    MX_UART4_Init();

    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    stop_all();

    __HAL_UART_ENABLE_IT(&huart4, UART_IT_RXNE);
    __HAL_UART_ENABLE_IT(&huart4, UART_IT_ERR);

    print_help();

    char cmd_buf[64];
    uint8_t cmd_len = 0U;
    uint8_t step = 0U;
    uint32_t step_t0 = HAL_GetTick();
    uint32_t log_t0 = HAL_GetTick();

    while (1) {
        uint8_t ch;
        while (pop_byte(&ch)) {
            if (ch == '\r' || ch == '\n') {
                if (cmd_len > 0U) {
                    cmd_buf[cmd_len] = '\0';
                    handle_cmd(cmd_buf);
                    cmd_len = 0U;
                }
            } else if (cmd_len < sizeof(cmd_buf) - 1U) {
                cmd_buf[cmd_len++] = (char)ch;
            }
        }

        uint32_t now = HAL_GetTick();
        if (g_auto_mode) {
            if (now - step_t0 >= k_steps[step].ms) {
                step = (uint8_t)((step + 1U) % (sizeof(k_steps) / sizeof(k_steps[0])));
                if (step == 0U) step = 1U;
                step_t0 = now;
                apply_motor(0U, k_steps[step].m1);
                apply_motor(1U, k_steps[step].m2);
                print_status(k_steps[step].name);
            }
        } else {
            /* Keep monitoring nFAULT in manual mode */
            if (read_nfault_low()) {
                g_fault_latched = 1U;
                stop_all();
            }
        }

        if (now - log_t0 >= 500U) {
            log_t0 = now;
            print_status(g_auto_mode ? k_steps[step].name : "MAN");
        }
    }
}

static void SystemPower_Config(void)
{
#if DMC_USE_SMPS_SUPPLY
    if (HAL_PWREx_ConfigSupply(PWR_SMPS_SUPPLY) != HAL_OK) Error_Handler();
#else
    if (HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY) != HAL_OK) Error_Handler();
#endif
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK) Error_Handler();

    osc.OscillatorType = RCC_OSCILLATORTYPE_MSI | RCC_OSCILLATORTYPE_MSIK;
    osc.MSIState = RCC_MSI_ON;
    osc.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT;
    osc.MSIClockRange = RCC_MSIRANGE_4;
    osc.MSIKState = RCC_MSIK_ON;
    osc.MSIKClockRange = RCC_MSIKRANGE_4;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_MSI;
    osc.PLL.PLLMBOOST = RCC_PLLMBOOST_DIV1;
    osc.PLL.PLLM = 1;
    osc.PLL.PLLN = 80;
    osc.PLL.PLLP = 2;
    osc.PLL.PLLQ = 2;
    osc.PLL.PLLR = 2;
    osc.PLL.PLLRGE = RCC_PLLVCIRANGE_0;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_PCLK3;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    clk.APB3CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();

    HAL_GPIO_WritePin(DA_5V_EN_GPIO_Port,  DA_5V_EN_Pin,  GPIO_PIN_SET);
    HAL_GPIO_WritePin(DA_3V3_EN_GPIO_Port, DA_3V3_EN_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(OP_EN1_GPIO_Port,    OP_EN1_Pin,    GPIO_PIN_SET);
    HAL_GPIO_WritePin(OP_EN2_GPIO_Port,    OP_EN2_Pin,    GPIO_PIN_SET);
    HAL_GPIO_WritePin(DA1_EN_GPIO_Port,    DA1_EN_Pin,    GPIO_PIN_SET);
    HAL_GPIO_WritePin(DA2_EN_GPIO_Port,    DA2_EN_Pin,    GPIO_PIN_SET);

    g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = DA_5V_EN_Pin;  HAL_GPIO_Init(DA_5V_EN_GPIO_Port, &g);
    g.Pin = DA_3V3_EN_Pin; HAL_GPIO_Init(DA_3V3_EN_GPIO_Port, &g);
    g.Pin = OP_EN1_Pin;    HAL_GPIO_Init(OP_EN1_GPIO_Port, &g);
    g.Pin = OP_EN2_Pin;    HAL_GPIO_Init(OP_EN2_GPIO_Port, &g);
    g.Pin = DA1_EN_Pin;    HAL_GPIO_Init(DA1_EN_GPIO_Port, &g);
    g.Pin = DA2_EN_Pin;    HAL_GPIO_Init(DA2_EN_GPIO_Port, &g);

    g.Pin = M12_NFAULT_Pin; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(M12_NFAULT_GPIO_Port, &g);
}

static void MX_TIM3_Init(void)
{
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 0;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = PWM_PERIOD_TICKS;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) Error_Handler();

    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_2);
    HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_3);
    HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_4);

    GPIO_InitTypeDef g = {0};
    g.Pin = M1_IN1_Pin | M1_IN2_Pin | M2_IN1_Pin | M2_IN2_Pin;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOC, &g);
}

static void MX_UART4_Init(void)
{
    RCC_PeriphCLKInitTypeDef pc = {0};
    pc.PeriphClockSelection = RCC_PERIPHCLK_UART4;
    pc.Uart4ClockSelection = RCC_UART4CLKSOURCE_PCLK1;
    HAL_RCCEx_PeriphCLKConfig(&pc);
    __HAL_RCC_UART4_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Pin = VCP_PC10_Pin | VCP_PC11_Pin;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(VCP_UART_GPIO_Port, &g);

    huart4.Instance = UART4;
    huart4.Init.BaudRate = 115200;
    huart4.Init.WordLength = UART_WORDLENGTH_8B;
    huart4.Init.StopBits = UART_STOPBITS_1;
    huart4.Init.Parity = UART_PARITY_NONE;
    huart4.Init.Mode = UART_MODE_TX_RX;
    huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart4.Init.OverSampling = UART_OVERSAMPLING_16;
    huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
#if DMC_VCP_SWAP_TXRX
    huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_SWAP_INIT;
    huart4.AdvancedInit.Swap = UART_ADVFEATURE_SWAP_ENABLE;
#else
    huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
#endif
    if (HAL_UART_Init(&huart4) != HAL_OK) Error_Handler();
    HAL_NVIC_SetPriority(UART4_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(UART4_IRQn);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}
