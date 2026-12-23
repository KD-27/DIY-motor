/* DIY Motor driver board: STM32G431CBU3, DRV8323RS, AS5047P. Pins are listed in pcb/driver/README.md.
 *
 * TIM1 switches the transistors at 40 kHz. At the middle of each pause, when all lower transistors conduct, it starts the current readings.
 * Their interrupt runs the control code every second time (20 kHz) and hands over the new voltages in between, so the delay never changes. */
#include "stm32g4xx.h"
#include "../control/commands.h"

#define CPU_HZ 170000000u
#define PWM_TOP 2125u                               /* 170 MHz / 40 kHz / 2 */
#define SAVED ((const uint32_t *)0x0801F800)        /* last 2 KB of flash */
#define SAVED_PAGE 63u
#define SAVED_WORDS (sizeof(motor_calibration_t) / 4)

static motor_t motor;
static motor_output_t output;
static volatile uint32_t steps, last_command;

/* --- Small helpers --- */
static void wait_ns(uint32_t ns)
{
    uint32_t from = DWT->CYCCNT, n = ns * (CPU_HZ / 1000000u) / 1000u;
    while (DWT->CYCCNT - from < n) { }
}

static void pin_function(GPIO_TypeDef *g, uint32_t pin, uint32_t function)
{
    g->AFR[pin >> 3] = (g->AFR[pin >> 3] & ~(0xFu << (pin & 7) * 4)) | function << (pin & 7) * 4;
    g->OSPEEDR = (g->OSPEEDR & ~(3u << pin * 2)) | 2u << pin * 2;
    g->MODER = (g->MODER & ~(3u << pin * 2)) | 2u << pin * 2;
}
static void pin_output(GPIO_TypeDef *g, uint32_t pin, uint32_t high)
{
    g->BSRR = high ? 1u << pin : 1u << (pin + 16);
    g->PUPDR &= ~(3u << pin * 2);
    g->MODER = (g->MODER & ~(3u << pin * 2)) | 1u << pin * 2;
}
static void pin_set(GPIO_TypeDef *g, uint32_t pin, uint32_t high) { g->BSRR = high ? 1u << pin : 1u << (pin + 16); }

static void all_off(void) { TIM1->BDTR &= ~TIM_BDTR_MOE; }

/* --- Start-up --- */
static void clock_start(void)                       /* 12 MHz crystal to 170 MHz */
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;
    PWR->CR3 |= PWR_CR3_UCPD_DBDIS;                 /* frees PB4 and PB6 from the USB-C pull-downs */
    PWR->CR5 &= ~PWR_CR5_R1MODE;                    /* needed above 150 MHz */
    FLASH->ACR = FLASH_ACR_LATENCY_4WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_4WS) { }
    RCC->CR |= RCC_CR_HSEON;
    while (!(RCC->CR & RCC_CR_HSERDY)) { }
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSE | 2u << RCC_PLLCFGR_PLLM_Pos | 85u << RCC_PLLCFGR_PLLN_Pos | RCC_PLLCFGR_PLLREN;     /* 12 / 3 x 85 / 2 */
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) { }
    RCC->CFGR = RCC_CFGR_HPRE_DIV2 | RCC_CFGR_SW_PLL;                       /* half speed first, as ST asks */
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) { }
    wait_ns(2000);
    RCC->CFGR = RCC_CFGR_SW_PLL;
    RCC->CR |= RCC_CR_CSSON;                        /* if the crystal stops, NMI_Handler switches everything off */
}

static void pins_start(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN | RCC_AHB2ENR_ADC12EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_SPI1EN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_SPI3EN | RCC_APB1ENR1_FDCANEN;
    (void)RCC->APB1ENR1;
    pin_output(GPIOB, 2, 0);                        /* driver chip asleep */
    pin_output(GPIOA, 15, 1);                       /* driver chip not selected */
    pin_output(GPIOA, 4, 1);                        /* encoder not selected */
    pin_output(GPIOC, 6, 0);
    pin_output(GPIOC, 10, 0);
    for (uint32_t p = 5; p <= 7; p++) pin_function(GPIOA, p, 5);            /* encoder: SPI1 */
    GPIOA->PUPDR |= 1u << 12;                       /* pull-up, so a missing encoder reads as an error */
    GPIOB->PUPDR &= ~(3u << 8);
    for (uint32_t p = 3; p <= 5; p++) pin_function(GPIOB, p, 6);            /* driver chip: SPI3 */
    for (uint32_t p = 8; p <= 10; p++) pin_function(GPIOA, p, 6);           /* upper transistors */
    pin_function(GPIOB, 13, 6); pin_function(GPIOB, 14, 6); pin_function(GPIOB, 15, 4);       /* lower transistors */
    pin_function(GPIOB, 12, 6);                     /* driver chip's fault line stops TIM1 by itself */
    pin_function(GPIOA, 11, 9); pin_function(GPIOA, 12, 9);                 /* CAN */
}

static uint16_t spi(SPI_TypeDef *s, GPIO_TypeDef *g, uint32_t select, uint16_t send)
{
    pin_set(g, select, 0);
    wait_ns(400);
    *(volatile uint16_t *)&s->DR = send;
    while (!(s->SR & SPI_SR_RXNE)) { }
    uint16_t got = (uint16_t)s->DR;
    wait_ns(100);
    pin_set(g, select, 1);
    return got;
}

static void spi_start(void)                         /* both chips: 16 bits, data read on the falling edge */
{
    SPI1->CR2 = SPI3->CR2 = 15u << SPI_CR2_DS_Pos;
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_CPHA | 4u << SPI_CR1_BR_Pos | SPI_CR1_SPE;       /* 5.3 MHz */
    SPI3->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_CPHA | 7u << SPI_CR1_BR_Pos | SPI_CR1_SPE;       /* 0.66 MHz */
}

static int driver_start(void)                       /* returns 0 if the driver chip does not answer as expected */
{
    static const uint16_t set[][2] = {
        { 2, 0x001 },                               /* six separate PWM inputs, clear old faults */
        { 3, 0x300 | 2 << 4 | 2 },                  /* upper gates: 60 mA on, 120 mA off, for edges near 40 ns */
        { 4, 0x700 | 2 << 4 | 2 },                  /* lower gates the same */
        { 5, 0 << 8 | 0 << 6 | 1 << 4 | 4 },        /* 50 ns pause (TIM1 adds its own); a short circuit (0.31 V over a transistor for 4 us) switches off for good */
        { 6, 1 << 9 | 2 << 6 | 1 },                 /* current amplifiers: 20 times, 0 A in the middle */
    };
    pin_set(GPIOB, 2, 1);
    wait_ns(2000000);
    for (uint32_t i = 0; i < 5; i++) { spi(SPI3, GPIOA, 15, (uint16_t)(set[i][0] << 11 | set[i][1])); wait_ns(1000); }
    for (uint32_t i = 1; i < 5; i++) {
        uint16_t got = spi(SPI3, GPIOA, 15, (uint16_t)(0x8000 | set[i][0] << 11)) & 0x7ff;
        wait_ns(1000);
        if (got != set[i][1]) return 0;
    }
    return 1;
}

static void adc_start(void)
{
    ADC12_COMMON->CCR = 3u << ADC_CCR_CKMODE_Pos;   /* 42.5 MHz */
    ADC_TypeDef *const both[] = { ADC1, ADC2 };
    for (int i = 0; i < 2; i++) both[i]->CR = 0;
    for (int i = 0; i < 2; i++) both[i]->CR = ADC_CR_ADVREGEN;
    wait_ns(30000);
    for (int i = 0; i < 2; i++) {
        ADC_TypeDef *a = both[i];
        a->CR |= ADC_CR_ADCAL;
        while (a->CR & ADC_CR_ADCAL) { }
        wait_ns(1000);
        a->CR |= ADC_CR_ADEN;
        while (!(a->ISR & ADC_ISR_ADRDY)) { }
        a->CFGR = ADC_CFGR_JQDIS | ADC_CFGR_OVRMOD;
        a->SMPR1 = 1u << 3 | 1u << 6 | 1u << 9 | 2u << 12;                  /* currents 0.15 us, supply 0.3 us */
        a->SMPR2 = 7u << 6 | 7u << 15;                                      /* temperatures 15 us */
    }
    const uint32_t trigger = 8u << ADC_JSQR_JEXTSEL_Pos | 1u << ADC_JSQR_JEXTEN_Pos;                                /* TIM1 TRGO2 */
    ADC1->JSQR = 2u << ADC_JSQR_JL_Pos | trigger | 1u << ADC_JSQR_JSQ1_Pos | 3u << ADC_JSQR_JSQ2_Pos | 4u << ADC_JSQR_JSQ3_Pos;     /* phase A, phase C, supply */
    ADC2->JSQR = trigger | 2u << ADC_JSQR_JSQ1_Pos;                         /* phase B, at the same moment as A */
    ADC1->IER = ADC_IER_JEOSIE;
    ADC1->CR |= ADC_CR_JADSTART;
    ADC2->CR |= ADC_CR_JADSTART;
    NVIC_SetPriority(ADC1_2_IRQn, 0);
    NVIC_EnableIRQ(ADC1_2_IRQn);
}

static uint16_t adc_slow(uint32_t channel)          /* the current readings may interrupt this one */
{
    ADC1->SQR1 = channel << ADC_SQR1_SQ1_Pos;
    ADC1->ISR = ADC_ISR_EOC;
    ADC1->CR |= ADC_CR_ADSTART;
    while (!(ADC1->ISR & ADC_ISR_EOC)) { }
    return (uint16_t)ADC1->DR;
}

static void pwm_start(void)
{
    TIM1->ARR = PWM_TOP;
    TIM1->CCMR1 = 6u << TIM_CCMR1_OC1M_Pos | TIM_CCMR1_OC1PE | 6u << TIM_CCMR1_OC2M_Pos | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = 6u << TIM_CCMR2_OC3M_Pos | TIM_CCMR2_OC3PE | 7u << TIM_CCMR2_OC4M_Pos;
    TIM1->CCR4 = PWM_TOP - 1;                       /* starts the current readings in the middle of the pause */
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC3NE;
    TIM1->CR2 = 7u << TIM_CR2_MMS2_Pos;             /* TRGO2 follows channel 4 */
    TIM1->BDTR = 17u | TIM_BDTR_OSSI | TIM_BDTR_OSSR | TIM_BDTR_BKE | 3u << TIM_BDTR_BKF_Pos;                       /* 100 ns between upper and lower; stops when FAULT goes low */
    DBGMCU->APB2FZ |= DBGMCU_APB2FZ_DBG_TIM1_STOP;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = 1u << TIM_CR1_CMS_Pos | TIM_CR1_ARPE | TIM_CR1_CEN;         /* counts up and down */
}

static volatile uint32_t *can_ram(uint32_t offset) { return (volatile uint32_t *)(SRAMCAN_BASE + offset); }

static void can_start(void)                         /* 1 Mbit/s */
{
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_FDCANSEL) | 2u << RCC_CCIPR_FDCANSEL_Pos;                                 /* 170 MHz */
    FDCAN1->CCCR = FDCAN_CCCR_INIT;
    while (!(FDCAN1->CCCR & FDCAN_CCCR_INIT)) { }
    FDCAN1->CCCR |= FDCAN_CCCR_CCE;
    FDCAN1->NBTP = 9u << FDCAN_NBTP_NBRP_Pos | 12u << FDCAN_NBTP_NTSEG1_Pos | 2u << FDCAN_NBTP_NTSEG2_Pos | 2u << FDCAN_NBTP_NSJW_Pos;
    for (uint32_t i = 0; i < 0x350; i += 4) *can_ram(i) = 0;
    *can_ram(0) = 2u << 30 | 1u << 27 | CAN_COMMAND << 16 | 0x7ff;          /* keep only our commands */
    FDCAN1->RXGFC = 1u << FDCAN_RXGFC_LSS_Pos | 2u << FDCAN_RXGFC_ANFS_Pos | 2u << FDCAN_RXGFC_ANFE_Pos | FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE | FDCAN_RXGFC_F0OM;
    FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
}

static void can_receive(void)
{
    if (FDCAN1->CCCR & FDCAN_CCCR_INIT) FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;   /* come back after too many bus errors */
    while (FDCAN1->RXF0S & FDCAN_RXF0S_F0FL) {
        uint32_t slot = (FDCAN1->RXF0S & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
        volatile uint32_t *r = can_ram(0xB0 + slot * 72);
        uint32_t words[2] = { r[2], r[3] }, length = r[1] >> 16 & 0xf;
        FDCAN1->RXF0A = slot;
        __disable_irq();
        command_receive(&motor, (const uint8_t *)words, (uint8_t)length);
        last_command = steps;
        __enable_irq();
    }
}

static void can_send(const uint8_t data[8])
{
    if (FDCAN1->TXFQS & FDCAN_TXFQS_TFQF) return;
    uint32_t slot = (FDCAN1->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
    volatile uint32_t *t = can_ram(0x278 + slot * 72);
    t[0] = CAN_STATUS << 18;
    t[1] = 8u << 16;
    t[2] = (uint32_t)data[0] | (uint32_t)data[1] << 8 | (uint32_t)data[2] << 16 | (uint32_t)data[3] << 24;
    t[3] = (uint32_t)data[4] | (uint32_t)data[5] << 8 | (uint32_t)data[6] << 16 | (uint32_t)data[7] << 24;
    FDCAN1->TXBAR = 1u << slot;
}

/* --- Calibration kept in flash --- */
static uint32_t check(const uint32_t *w)
{
    uint32_t sum = 0x4D4F5431u;
    for (uint32_t i = 0; i < SAVED_WORDS; i++) sum = (sum << 5 | sum >> 27) ^ w[i];
    return sum;
}

static void calibration_load(void)
{
    if (SAVED[0] == 1 && SAVED[SAVED_WORDS] == check(SAVED)) motor.cal = *(const motor_calibration_t *)SAVED;
}

static void calibration_save(void)                  /* only while the motor is off: the processor stands still for about 25 ms */
{
    uint32_t w[SAVED_WORDS + 2] = { 0 };
    *(motor_calibration_t *)w = motor.cal;
    w[SAVED_WORDS] = check(w);
    FLASH->KEYR = 0x45670123u;
    FLASH->KEYR = 0xCDEF89ABu;
    while (FLASH->SR & FLASH_SR_BSY) { }
    FLASH->SR = 0xC3FAu;                            /* clear old errors */
    FLASH->CR = FLASH_CR_PER | SAVED_PAGE << FLASH_CR_PNB_Pos;
    FLASH->CR |= FLASH_CR_STRT;
    while (FLASH->SR & FLASH_SR_BSY) { }
    FLASH->CR = FLASH_CR_PG;
    for (uint32_t i = 0; i < SAVED_WORDS + 1; i += 2) {
        ((volatile uint32_t *)SAVED)[i] = w[i];
        ((volatile uint32_t *)SAVED)[i + 1] = w[i + 1];
        while (FLASH->SR & FLASH_SR_BSY) { }
    }
    FLASH->CR = FLASH_CR_LOCK;
}

/* --- Interrupts --- */
static void encoder_read(motor_input_t *in)
{
    static uint8_t clearing;                        /* each answer belongs to the question before it */
    uint16_t got = spi(SPI1, GPIOA, 4, clearing == 1 ? 0x4001 : 0xFFFF);    /* error flags (reading clears them), or the angle with the encoder's own speed correction */
    int good = encoder_frame(got, &in->angle);
    in->angle_ok = good && clearing != 2;
    if (clearing) clearing = clearing == 1 ? 2 : 0;
    else if (!good) clearing = 1;
}

void ADC1_2_IRQHandler(void)                        /* 40,000 times a second */
{
    static uint32_t odd;
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    if (odd ^= 1) {
        motor_input_t in;
        in.current[0] = (uint16_t)ADC1->JDR1;
        in.current[1] = (uint16_t)ADC2->JDR1;
        in.current[2] = (uint16_t)ADC1->JDR2;
        in.supply = (uint16_t)ADC1->JDR3;
        in.driver_ok = GPIOB->IDR >> 12 & 1;
        encoder_read(&in);
        motor_step(&motor, &in, &output);
        if (!output.on) all_off();
        steps++;
    } else if (output.on) {
        TIM1->CCR1 = (uint32_t)(output.duty[0] * PWM_TOP);
        TIM1->CCR2 = (uint32_t)(output.duty[1] * PWM_TOP);
        TIM1->CCR3 = (uint32_t)(output.duty[2] * PWM_TOP);
        TIM1->BDTR |= TIM_BDTR_MOE;
    }
}

static void stop_for_good(void)                     /* the watchdog restarts the board */
{
    all_off();
    GPIOB->BSRR = 1u << (2 + 16);
    GPIOC->BSRR = 1u << 10;
    for (;;) { }
}
void NMI_Handler(void) { stop_for_good(); }
void HardFault_Handler(void) { stop_for_good(); }

int main(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    IWDG->KR = 0xCCCC;                              /* watchdog: 0.2 s */
    IWDG->KR = 0x5555;
    IWDG->PR = 0;
    IWDG->RLR = 1600;
    clock_start();
    pins_start();
    spi_start();
    motor_init(&motor);
    calibration_load();
    int driver_ready = driver_start();
    pwm_start();
    adc_start();
    can_start();
    SysTick_Config(CPU_HZ / 100);

    uint32_t seen = 0, blink = 0;
    for (;;) {
        can_receive();
        if (!(SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)) continue;        /* the rest 100 times a second */
        if (steps != seen) IWDG->KR = 0xAAAA;       /* only while the control loop is running */
        seen = steps;
        float winding = sensor_celsius(adc_slow(15)), board = sensor_celsius(adc_slow(12));
        uint8_t status[8];
        __disable_irq();
        motor_temperature(&motor, winding, board);
        command_watch(&motor, steps - last_command);
        if (!driver_ready) { motor_off(&motor); motor.mode = MODE_FAULT; motor.fault = FAULT_DRIVER; }
        command_status(&motor, status);
        int save = motor.mode == MODE_OFF && motor.cal.valid && SAVED[SAVED_WORDS] != check((const uint32_t *)&motor.cal);
        __enable_irq();
        if (save) calibration_save();
        if (driver_ready && motor.mode == MODE_OFF && !(GPIOB->IDR >> 12 & 1)) spi(SPI3, GPIOA, 15, 2 << 11 | 1);     /* switched off by command: clear the chip's fault too */
        can_send(status);
        blink++;
        pin_set(GPIOC, 6, motor.mode != MODE_FAULT && (motor.mode != MODE_OFF || blink % 100 < 50));              /* green: ready (blinking) or running */
        pin_set(GPIOC, 10, motor.mode == MODE_FAULT || (!motor.cal.valid && blink % 100 < 50));                   /* red: fault, or blinking: calibrate me */
    }
}
