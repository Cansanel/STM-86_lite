// ============================================================================
// Buzzer on PB10 / TIM2_CH3 (AF1)
// ----------------------------------------------------------------------------
// The board has no audio codec, only a 5V buzzer on the IO header. The part
// fitted is a DC-driven (active) buzzer: it sounds while the pin is held low
// and stays silent while it is high. Driving it with a 50 % PWM at the tone
// frequency only chops its supply, so its own oscillator never starts and
// short tones are inaudible. The channel therefore holds a continuous active
// level for as long as a tone is requested, and the buzzer supplies the pitch
// itself.
// ============================================================================
#include "board.h"
#include "bsp_beep.h"

#define BEEP_MIN_HZ 40u
#define BEEP_MAX_HZ 20000u

static uint32_t g_beep_hz;
static uint32_t g_beep_off_ms;

void beep_init(void)
{
    RCC_APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC_APB1ENR;

    TIM2->PSC = (board_tim2_hz() / 1000000u) - 1u;   // 1 MHz tick
    TIM2->ARR = 999u;
    TIM2->CCR3 = 0;
    // PWM1, no preload: a CCR3 write takes effect immediately, so a beep
    // starts and stops on the exact millisecond requested.
    TIM2->CCMR2 = (TIM2->CCMR2 & ~(0xFFu << 4)) | TIM_CCMR2_OC3M_PWM1;
    // The buzzer is low-active: invert the channel so CCR3=0 drives the pin
    // high (silent) and an always-active compare drives it low (sounding).
    TIM2->CCER |= TIM_CCER_CC3P | TIM_CCER_CC3E;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 |= TIM_CR1_CEN;

    // Only now hand the pin to TIM2. board_init() leaves it a GPIO output
    // driving high (off), so a low-active buzzer cannot sound during boot.
    gpio_config(PIN_BEEP, GPIO_MODE_AF, GPIO_PULL_NONE, 0, 2, 1);
}

void beep_tone(uint32_t hz)
{
    if (hz < BEEP_MIN_HZ || hz > BEEP_MAX_HZ) {
        g_beep_hz = 0;
        TIM2->CCR3 = 0;              // OC3REF low -> inverted -> pin high
        return;
    }

    // CCR3 > ARR keeps OC3REF asserted for the whole period, which the
    // inverted output turns into a steady low: the only drive this buzzer
    // responds to. hz is kept for beep_active() and future hardware.
    TIM2->ARR = 999u;
    TIM2->CCR3 = 1000u;
    g_beep_hz = hz;
}

void beep_for(uint32_t hz, uint32_t ms)
{
    if (!ms)
        ms = 50;
    beep_tone(hz ? hz : 1000u);
    g_beep_off_ms = millis() + ms;
}

int beep_timed_active(void)
{
    return g_beep_off_ms != 0;
}

int beep_service(void)
{
    if (g_beep_off_ms && (int32_t)(millis() - g_beep_off_ms) >= 0) {
        g_beep_off_ms = 0;
        beep_tone(0);
        return 1;
    }
    return 0;
}

int beep_active(void)
{
    return g_beep_hz != 0 && TIM2->CCR3 != 0;
}
