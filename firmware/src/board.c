// ============================================================================
// STM-86 LITE / STM32F429ZGT6 - board support
// ----------------------------------------------------------------------------
// Clock setup, GPIO helpers, push buttons, LEDs and board services for the
// STM-86 LITE board. The panel is an ILI9341 240x320 on the FMC 8080 bus
// (NE4) and the backlight is a PNP switch on PB15 / TIM12_CH2. See board.h
// for the full pin map.
// ============================================================================
#include "board.h"
#include "bsp/bsp_uart.h"

extern uint32_t SystemCoreClock;

static volatile uint32_t g_ms;
static uint32_t g_apb1_hz = 16000000u;
static uint32_t g_apb2_hz = 16000000u;
static int g_dwt_available;
static int g_clk_src;    // 0 HSI, 1 HSE direct, 2 PLL from HSE, 3 PLL from HSI

// ---------------------------------------------------------------------------
// GPIO
// ---------------------------------------------------------------------------
void gpio_config(board_pin_t p, uint32_t mode, uint32_t pupd, uint32_t otype,
                 uint32_t speed, uint32_t af)
{
    GPIO_TypeDef *g = p.port;
    uint32_t pin = p.pin;
    uint32_t sh = pin * 2u;

    g->MODER   = (g->MODER   & ~(3u << sh)) | ((mode & 3u) << sh);
    g->PUPDR   = (g->PUPDR   & ~(3u << sh)) | ((pupd & 3u) << sh);
    g->OSPEEDR = (g->OSPEEDR & ~(3u << sh)) | ((speed & 3u) << sh);
    if (otype & 1u)
        g->OTYPER |= (1u << pin);
    else
        g->OTYPER &= ~(1u << pin);

    if (mode == GPIO_MODE_AF) {
        uint32_t idx = pin >> 3;
        uint32_t as = (pin & 7u) * 4u;
        g->AFR[idx] = (g->AFR[idx] & ~(0xFu << as)) | ((af & 0xFu) << as);
    }
}

void gpio_set_af(board_pin_t p, uint32_t af)
{
    uint32_t idx = p.pin >> 3;
    uint32_t as = (p.pin & 7u) * 4u;
    p.port->AFR[idx] = (p.port->AFR[idx] & ~(0xFu << as)) | ((af & 0xFu) << as);
}

void gpio_write(board_pin_t p, int value)
{
    if (value)
        p.port->BSRR = (1u << p.pin);
    else
        p.port->BSRR = (1u << (p.pin + 16u));
}

int gpio_read(board_pin_t p)
{
    return (p.port->IDR >> p.pin) & 1u;
}

// ---------------------------------------------------------------------------
// Clock
// ---------------------------------------------------------------------------
static int wait_set(volatile uint32_t *reg, uint32_t mask, uint32_t timeout)
{
    while (!(*reg & mask)) {
        if (!timeout--)
            return -1;
    }
    return 0;
}

// Overdrive is mandatory above 168 MHz and must be switched on while the core
// still runs from the low boot clock, before the PLL is reprogrammed.
static int board_clock_overdrive(void)
{
    PWR_CR |= PWR_CR_ODEN;
    uint32_t guard = 1000000u;
    while (!(PWR_CSR & PWR_CSR_ODRDY) && guard--) { }
    if (!(PWR_CSR & PWR_CSR_ODRDY))
        return 0;

    PWR_CR |= PWR_CR_ODSWEN;
    guard = 1000000u;
    while (!(PWR_CSR & PWR_CSR_ODSWRDY) && guard--) { }
    return (PWR_CSR & PWR_CSR_ODSWRDY) ? 1 : 0;
}

void board_clock_init(void)
{
    uint32_t timeout;

    RCC_APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC_APB1ENR;
    PWR_CR = (PWR_CR & ~PWR_CR_VOS_MASK) | PWR_CR_VOS_SCALE1;
    {
        uint32_t guard = 1000000u;
        while (!(PWR_CSR & PWR_CSR_VOSRDY) && guard--) { }
    }

    // Supply scale 1 + overdrive. 216 MHz is outside the 180 MHz spec; it is
    // chosen because VCO 432 MHz / Q 9 gives exactly 48 MHz PLL48CLK, which is
    // what the SDIO card clock is derived from (180/200 MHz would leave it at
    // 45/50 MHz). If overdrive fails the stock 168 MHz setting is used.
    int od = board_clock_overdrive();
    const uint32_t pll_n = od ? 432u : 336u;
    const uint32_t pll_q = od ? 9u : 7u;
    const uint32_t sys_hz = od ? 216000000u : 168000000u;
    // APB1 tops out at 45 MHz and APB2 at 90 MHz, so 216 MHz divides further
    // (27 / 54 MHz) instead of overclocking the peripheral bus as well. SDIO
    // and the LCD run from PLL48CLK / HCLK, not from PCLK.
    const uint32_t apb1_hz = od ? 27000000u : 42000000u;
    const uint32_t apb2_hz = od ? 54000000u : 84000000u;
    const uint32_t ppre = od ? (RCC_CFGR_PPRE1_DIV8 | RCC_CFGR_PPRE2_DIV4)
                             : (RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2);

    // Flash wait states must be programmed before the clock goes up: the
    // 6 WS setting is only needed above 180 MHz.
    FLASH_ACR = (od ? FLASH_ACR_LATENCY_6WS : FLASH_ACR_LATENCY_5WS) |
                FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

    // Try HSE 8 MHz (dev board crystal).
    RCC_CR |= RCC_CR_HSEON;
    timeout = 400000u;
    if (wait_set(&RCC_CR, RCC_CR_HSERDY, timeout) == 0) {
        // PLL: M=8, N=432, P=2 -> 216 MHz; Q=9 -> 48 MHz PLL48CLK.
        RCC_PLLCFGR = (8u) | (pll_n << 6) | (((2u / 2u) - 1u) << 16) |
                      (1u << 22) | (pll_q << 24);
        RCC_CR |= RCC_CR_PLLON;
        if (wait_set(&RCC_CR, RCC_CR_PLLRDY, 400000u) == 0) {
            RCC_CFGR = RCC_CFGR_HPRE_DIV1 | ppre | RCC_CFGR_SW_PLL;
            if (wait_set(&RCC_CFGR, RCC_CFGR_SWS_PLL, 400000u) == 0) {
                SystemCoreClock = sys_hz;
                g_apb1_hz = apb1_hz;
                g_apb2_hz = apb2_hz;
                g_clk_src = 2;
                return;
            }
        }
        // PLL failed: fall back to HSE direct (8 MHz).
        RCC_CFGR = RCC_CFGR_HPRE_DIV1 | ppre | RCC_CFGR_SW_HSE;
        timeout = 100000u;
        while ((RCC_CFGR & RCC_CFGR_SWS_MASK) != (1u << 2) && timeout--) { }
        SystemCoreClock = 8000000u;
        g_apb1_hz = 8000000u / (od ? 8u : 4u);
        g_apb2_hz = 8000000u / (od ? 4u : 2u);
        g_clk_src = 1;
        return;
    }

    // No crystal: run HSI through the PLL as well (16 MHz / 16 * N / 2).
    // Staying on the bare 16 MHz HSI would leave PLL48CLK off, which silently
    // kills the SDIO card clock (every command then times out).
    RCC_CR |= RCC_CR_HSION;
    timeout = 100000u;
    if (wait_set(&RCC_CR, RCC_CR_HSIRDY, timeout) == 0) {
        RCC_PLLCFGR = (16u) | (pll_n << 6) | (((2u / 2u) - 1u) << 16) |
                      (1u << 22) | (pll_q << 24);
        RCC_CR |= RCC_CR_PLLON;
        if (wait_set(&RCC_CR, RCC_CR_PLLRDY, 400000u) == 0) {
            RCC_CFGR = RCC_CFGR_HPRE_DIV1 | ppre | RCC_CFGR_SW_PLL;
            if (wait_set(&RCC_CFGR, RCC_CFGR_SWS_PLL, 400000u) == 0) {
                SystemCoreClock = sys_hz;
                g_apb1_hz = apb1_hz;
                g_apb2_hz = apb2_hz;
                g_clk_src = 3;
                return;
            }
        }
    }

    // Last resort: plain HSI. SDIO has no card clock here, so storage is
    // expected to report "absent" (the boot trace shows clk 16MHz).
    RCC_CFGR = RCC_CFGR_HPRE_DIV1 | ppre | RCC_CFGR_SW_HSI;
    SystemCoreClock = 16000000u;
    g_apb1_hz = 16000000u / (od ? 8u : 4u);
    g_apb2_hz = 16000000u / (od ? 4u : 2u);
    g_clk_src = 0;
}

// Which clock tree is live (for the boot trace): 0 HSI, 1 HSE direct,
// 2 PLL from HSE, 3 PLL from HSI. Only the PLL paths provide PLL48CLK,
// which is what the SDIO card clock is derived from.
int board_clock_source(void) { return g_clk_src; }

uint32_t board_sysclk_hz(void) { return SystemCoreClock; }
uint32_t board_apb1_hz(void) { return g_apb1_hz; }
uint32_t board_apb2_hz(void) { return g_apb2_hz; }

// APB timers run at 2x PCLK whenever the APB prescaler is not 1.
uint32_t board_tim2_hz(void) { return (g_apb1_hz == 42000000u) ? 84000000u : g_apb1_hz * 2u; }
uint32_t board_tim12_hz(void) { return board_tim2_hz(); }

// ---------------------------------------------------------------------------
// Time
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// Status LEDs: PF9 = disk activity, PF10 = status
// ---------------------------------------------------------------------------
#define LED_ON_LEVEL 0   // low-active; set to 1 if wired active high

static volatile uint8_t g_led_error;
static volatile uint8_t g_led_paused;
static volatile uint8_t g_led_init = 1;

static void led_write(board_pin_t p, int on)
{
    gpio_write(p, on ? LED_ON_LEVEL : !LED_ON_LEVEL);
}

void board_leds_init(void)
{
    gpio_config(PIN_LED_HDD, GPIO_MODE_OUTPUT, GPIO_PULL_NONE, 0, 0, 0);
    gpio_config(PIN_LED_STATUS, GPIO_MODE_OUTPUT, GPIO_PULL_NONE, 0, 0, 0);
    led_write(PIN_LED_HDD, 0);
    led_write(PIN_LED_STATUS, 1);
}

void board_led_hdd(int on) { led_write(PIN_LED_HDD, on); }
void board_led_error(int on) { g_led_error = on ? 1 : 0; }
void board_led_paused(int on) { g_led_paused = on ? 1 : 0; }
void board_led_init_done(void) { g_led_init = 0; }

void SysTick_Handler(void)
{
    g_ms++;

    // Error: 100 ms fast blink. Init/pause: 500 ms slow blink. Otherwise on.
    int on;
    if (g_led_error)
        on = (int)((g_ms / 100u) & 1u);
    else if (g_led_init || g_led_paused)
        on = (int)((g_ms / 500u) & 1u);
    else
        on = 1;
    led_write(PIN_LED_STATUS, on);
}

uint32_t millis(void)
{
    return g_ms;
}

int board_dwt_ok(void)
{
    return g_dwt_available;
}

static void dwt_init(void)
{
    DEMCR |= CoreDebug_DEMCR_TRCENA;
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1u;

    // Some simulators map DWT without a working cycle counter: the control bit
    // reads back set but CYCCNT never moves. Prove it advances before trusting
    // it, otherwise every delay_us() would spin forever.
    uint32_t a = DWT_CYCCNT;
    for (volatile int i = 0; i < 64; i++)
        __asm volatile("nop");
    uint32_t b = DWT_CYCCNT;
    g_dwt_available = ((DWT_CTRL & 1u) != 0) && (a != b);
}

void delay_us(uint32_t us)
{
    if (!g_dwt_available) {
        // No cycle counter (e.g. some simulators): approximate busy loop.
        volatile uint32_t n = us * 8u;
        while (n--)
            __asm volatile("nop");
        return;
    }

    uint32_t start = DWT_CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000u);
    while ((DWT_CYCCNT - start) < ticks) { }
}

void delay_ms(uint32_t ms)
{
    while (ms--)
        delay_us(1000);
}

// ---------------------------------------------------------------------------
// Board init
// ---------------------------------------------------------------------------
static void gpio_clock_enable(void)
{
    RCC_AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                   RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIODEN |
                   RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOFEN |
                   RCC_AHB1ENR_GPIOGEN | RCC_AHB1ENR_GPIOHEN |
                   RCC_AHB1ENR_CCMDATARAMEN;
    (void)RCC_AHB1ENR;
}

void board_init(void)
{
    // FPU on (CP10/CP11 full access).
    SCB_CPACR |= (0xFu << 20);

    // 4 bits of pre-emption priority. AIRCR requires VECTKEY in bits 31:16.
    *(volatile uint32_t *)0xE000ED0Cu = (0x05FAu << 16) | (3u << 8);

    board_clock_init();
    gpio_clock_enable();
    dwt_init();

    // STM32F4 has no AFIO block (0x40010000 is TIM1), and nothing here needs
    // the JTAG pins, so there is no SWJ remap to perform.

    // Backlight switch: PB15 drives the base of Q2 (9012 PNP) through 10K, so
    // the pin is active low. TIM12_CH2 (AF9) provides the PWM; the timer is
    // started by backlight_set().
    gpio_config(PIN_LCD_BL, GPIO_MODE_AF, GPIO_PULL_NONE, 0, 2, 9);

    // Low-active buzzer: keep PB10 high (off) as a GPIO until beep_init()
    // hands it to TIM2 with inverted output polarity.
    gpio_config(PIN_BEEP, GPIO_MODE_OUTPUT, GPIO_PULL_NONE, 0, 2, 0);
    gpio_write(PIN_BEEP, 1);

    // Push buttons: KEY_UP is active high, KEY0/KEY1 pull to ground.
    gpio_config(PIN_KEY_UP, GPIO_MODE_INPUT, GPIO_PULL_DOWN, 0, 0, 0);
    gpio_config(PIN_KEY0, GPIO_MODE_INPUT, GPIO_PULL_UP, 0, 0, 0);
    gpio_config(PIN_KEY1, GPIO_MODE_INPUT, GPIO_PULL_UP, 0, 0, 0);

    // SysTick 1 kHz.
    board_leds_init();
    SYST_RVR = (SystemCoreClock / 1000u) - 1u;
    SYST_CVR = 0;
    SYST_CSR = 7u;   // CLKSOURCE=CPU, TICKINT=1, ENABLE=1
}

// ---------------------------------------------------------------------------
// Backlight (PB15 / TIM12_CH2, active low through the PNP switch)
// ---------------------------------------------------------------------------
void backlight_set(uint8_t percent)
{
    if (percent > 100) percent = 100;

    // 1 kHz PWM; the PNP inverts the polarity, so a 100 % request means 0 %
    // duty on the pin.
    uint32_t duty = (100u - percent) * 10u;

    RCC_APB1ENR |= RCC_APB1ENR_TIM12EN;
    (void)RCC_APB1ENR;

    TIM12->PSC = (board_tim12_hz() / 1000000u) - 1u;
    TIM12->ARR = 999u;
    TIM12->CCR2 = duty;
    TIM12->CCMR1 = (TIM12->CCMR1 & ~(0xFFu << 8)) | TIM_CCMR1_OC2M_PWM1 |
                   TIM_CCMR1_OC2PE;
    TIM12->CCER |= TIM_CCER_CC2E;
    TIM12->EGR = TIM_EGR_UG;
    TIM12->CR1 |= TIM_CR1_CEN;
}

// ---------------------------------------------------------------------------
// Keys / clock
// ---------------------------------------------------------------------------
int key_up_pressed(void) { return gpio_read(PIN_KEY_UP); }
int key0_pressed(void)   { return !gpio_read(PIN_KEY0); }
int key1_pressed(void)   { return !gpio_read(PIN_KEY1); }

// The board has no RTC crystal, so the emulated CMOS clock is derived from
// uptime starting at 2026-01-01 00:00:00.
void board_uptime_clock(int *year, int *mon, int *day, int *hour, int *min,
                        int *sec)
{
    uint32_t t = millis() / 1000u;
    uint32_t days = t / 86400u;
    uint32_t rem = t % 86400u;

    *year = 2026;
    *mon = 1;
    *day = 1 + (int)days;          // 2026-01 has 31 days; the BIOS only prints it
    *hour = (int)(rem / 3600u);
    *min = (int)((rem / 60u) % 60u);
    *sec = (int)(rem % 60u);
}
