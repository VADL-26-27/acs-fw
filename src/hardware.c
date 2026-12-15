#include "hardware.h"

#if !defined(STM32H753xx) || HSE_VALUE != 8000000U || !defined(USE_PWR_LDO_SUPPLY)
#error Build all sources including system_stm32h7xx.c with the supplied Makefile flags
#endif

volatile hardware_status_t hardware_status = HW_START;

static void require(bool ok, hardware_status_t error) {
    if (!ok) {
        hardware_status = error;
        for (;;) { __NOP(); }  // Halt here for debugger inspection.
    }
}

static void wait_register(volatile uint32_t *reg, uint32_t mask,
                          uint32_t expected, hardware_status_t error) {
    uint32_t timeout = 2000000U;
    while ((*reg & mask) != expected) {
        require(--timeout != 0U, error);
    }
}

void clock_init(void) {
    // Reset-time setup for MB1364 with the default 8 MHz ST-LINK MCO.
    require((DBGMCU->IDCODE >> DBGMCU_IDCODE_REV_ID_Pos) == 0x2003U, HW_REVISION);
    require((RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_HSI &&
            !(RCC->CR & (RCC_CR_PLL1ON | RCC_CR_PLL2ON | RCC_CR_PLL3ON |
                         RCC_CR_HSEON)), HW_RESET_CLOCK);

    // ST's ExitRun0Mode selects the onboard LDO before entering main.
    require((PWR->CR3 & (PWR_CR3_LDOEN | PWR_CR3_BYPASS)) == PWR_CR3_LDOEN,
            HW_SUPPLY);
    wait_register(&PWR->CSR1, PWR_CSR1_ACTVOSRDY, PWR_CSR1_ACTVOSRDY, HW_SUPPLY);
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    PWR->D3CR |= PWR_D3CR_VOS;   // VOS1
    (void)PWR->D3CR;
    wait_register(&PWR->D3CR, PWR_D3CR_VOSRDY, PWR_D3CR_VOSRDY, HW_VOS1);
    SYSCFG->PWRCR |= SYSCFG_PWRCR_ODEN;  // VOS0
    (void)SYSCFG->PWRCR;
    wait_register(&PWR->D3CR, PWR_D3CR_VOSRDY, PWR_D3CR_VOSRDY, HW_VOS0);

    const uint32_t mask = FLASH_ACR_LATENCY | FLASH_ACR_WRHIGHFREQ;
    const uint32_t flash = FLASH_ACR_LATENCY_4WS | (2U << FLASH_ACR_WRHIGHFREQ_Pos);
    FLASH->ACR = (FLASH->ACR & ~mask) | flash;
    wait_register(&FLASH->ACR, mask, flash, HW_FLASH);

    RCC->CR |= RCC_CR_HSEBYP;
    RCC->CR |= RCC_CR_HSEON;
    wait_register(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY, HW_HSE);

    // PLL1: 8 MHz / 4 = 2 MHz, x 480 = 960 MHz wide VCO, / 2 = 480 MHz.
    enum { pll_m = 4U, pll_n = 480U, pll_p = 2U };
    _Static_assert((HSE_VALUE / pll_m) * pll_n / pll_p == 480000000U,
                   "PLL1P must supply 480 MHz");
    RCC->PLLCKSELR = (RCC->PLLCKSELR & ~(RCC_PLLCKSELR_PLLSRC |
                        RCC_PLLCKSELR_DIVM1)) | RCC_PLLCKSELR_PLLSRC_HSE |
                        (pll_m << RCC_PLLCKSELR_DIVM1_Pos);
    RCC->PLLCFGR = (RCC->PLLCFGR & ~(RCC_PLLCFGR_PLL1RGE | RCC_PLLCFGR_PLL1VCOSEL |
                    RCC_PLLCFGR_PLL1FRACEN | RCC_PLLCFGR_DIVQ1EN | RCC_PLLCFGR_DIVR1EN)) |
                    RCC_PLLCFGR_PLL1RGE_1 | RCC_PLLCFGR_DIVP1EN;
    RCC->PLL1DIVR = ((pll_n - 1U) << RCC_PLL1DIVR_N1_Pos) |
                    ((pll_p - 1U) << RCC_PLL1DIVR_P1_Pos) |
                    ((20U - 1U) << RCC_PLL1DIVR_Q1_Pos) |
                    ((2U - 1U) << RCC_PLL1DIVR_R1_Pos);
    RCC->CR |= RCC_CR_PLL1ON;
    wait_register(&RCC->CR, RCC_CR_PLL1RDY, RCC_CR_PLL1RDY, HW_PLL1);

    // CPU /1, AHB /2, APB1..4 /2 from AHB.
    RCC->D1CFGR = RCC_D1CFGR_HPRE_DIV2 | RCC_D1CFGR_D1PPRE_DIV2;
    RCC->D2CFGR = RCC_D2CFGR_D2PPRE1_DIV2 | RCC_D2CFGR_D2PPRE2_DIV2;
    RCC->D3CFGR = RCC_D3CFGR_D3PPRE_DIV2;
    __DSB();
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL1;
    wait_register(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL1, HW_SWITCH);
    __ISB();
    SystemCoreClockUpdate();
    require(SystemCoreClock == 480000000U && SystemD2Clock == 240000000U,
            HW_FREQUENCY);
}

void timer_init(void) {
    require(SysTick_Config(SystemCoreClock / 1000U) == 0U, HW_TICK);
    NVIC_SetPriority(SysTick_IRQn, 15U);
}

static void output_low(GPIO_TypeDef *port, uint32_t pin) {
    const uint32_t shift = 2U * pin;
    port->BSRR = 1U << (pin + 16U);
    port->OTYPER &= ~(1U << pin);
    port->PUPDR &= ~(3U << shift);
    port->OSPEEDR &= ~(3U << shift);
    port->MODER = (port->MODER & ~(3U << shift)) | (1U << shift);
}

void led0Init(void) { output_low(GPIOB, 0U); } // LD1, active high

void led0Set(bool on) {
    GPIOB->BSRR = on ? GPIO_BSRR_BS0 : GPIO_BSRR_BR0;
}

void latch_init(void) {
    output_low(GPIOB, 4U);  // SW1, use SWD instead of full JTAG
    output_low(GPIOB, 5U);  // SW2
    output_low(GPIOA, 8U);  // SW3
}

// D9 is a proposed external logic enable, never a 12 V connection.
void enable_12V(void) {
    if (hardware_status == HW_READY) GPIOD->BSRR = 1U << 15;
}

void hardwareInit(void) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIODEN;
    RCC->AHB4LPENR |= RCC_AHB4LPENR_GPIOALPEN | RCC_AHB4LPENR_GPIOBLPEN |
                      RCC_AHB4LPENR_GPIODLPEN;
    (void)RCC->AHB4ENR;
    output_low(GPIOD, 15U);
    latch_init();
    led0Init();
    clock_init();
    timer_init();  // Application must provide SysTick_Handler.
    hardware_status = HW_READY;
    // Call enable_12V() from main only after confirming the wiring and polarity.
}
