// ============================================================================
// Lite emulated sound: 8253 PIT + PC speaker on the board's buzzer
// ----------------------------------------------------------------------------
// The 8086 BIOS programs PIT channel 0 for IRQ0 and channel 2 for the speaker.
// Channel 0 ticks are handed to the CPU core (one at a time) so the guest
// sees a correct 18.2 Hz / custom timer rate; channel 2 drives a 50 % PWM on
// the buzzer pin through bsp_beep.c.
// ============================================================================
#include <string.h>
#include "board.h"
#include "stm86.h"
#include "emu_sound.h"
#include "../bsp/bsp_beep.h"

#define PIT_CLOCK 1193182u
#define PIT_CREDIT_MAX 8u

typedef struct {
    uint8_t mode;
    uint8_t access;
    uint8_t write_phase;
    uint8_t read_phase;
    uint8_t write_low;
    uint8_t latch_valid;
    uint16_t latch_value;
    uint16_t divisor;
    uint32_t load_ms;
} pit_ch_t;

static pit_ch_t g_pit[3];
static uint32_t g_pit_last_ms;
static uint32_t g_pit_rem;
static uint32_t g_pit_credit;

static uint8_t g_port61;
static int g_volume = 70;
static int g_master = 1;
static int g_activity;
static uint32_t g_activity_ms;

// ---------------------------------------------------------------------------
// PIT
// ---------------------------------------------------------------------------
static uint32_t pit_div(int ch)
{
    uint32_t d = g_pit[ch].divisor;
    return d ? d : 65536u;
}

static void speaker_update(void)
{
    // A timed UI/host beep owns the buzzer until it expires. Applying the
    // guest's PIT state now would cut it short - a guest write to 0x42/0x43/
    // 0x61 during the menu used to silence the OSD click.
    if (beep_timed_active())
        return;

    int on = (g_port61 & 3) == 3;
    int pwm = (g_pit[2].mode == 0 || g_pit[2].mode == 4 || g_pit[2].mode == 5);

    if (on && !pwm && g_pit[2].divisor && g_master) {
        uint32_t f = PIT_CLOCK / g_pit[2].divisor;
        beep_tone(f);
        g_activity = 1;
        g_activity_ms = millis();
    } else {
        beep_tone(0);
    }
}

static void pit_commit(int ch, uint16_t divisor)
{
    pit_ch_t *c = &g_pit[ch];
    c->divisor = divisor;
    c->load_ms = millis();

    if (ch == 0) {
        // A few guests read the divisor back from the BIOS data area.
        mem_write8(0x4A8, (unsigned char)(divisor & 0xFF));
        mem_write8(0x4A9, (unsigned char)(divisor >> 8));
        g_pit_last_ms = millis();
        g_pit_rem = 0;
        g_pit_credit = 0;
    } else if (ch == 2) {
        speaker_update();
    }
}

static uint32_t pit_count(int ch);

static void pit_write_command(uint8_t v)
{
    int ch = (v >> 6) & 3;
    if (ch == 3)
        return;
    int access = (v >> 4) & 3;
    int mode = (v >> 1) & 7;
    pit_ch_t *c = &g_pit[ch];

    if (access == 0) {
        // Counter latch command: the next 1 or 2 reads return this value.
        c->latch_value = (uint16_t)pit_count(ch);
        c->latch_valid = 1;
        c->read_phase = 0;
        return;
    }
    c->access = (uint8_t)access;
    c->mode = (uint8_t)(mode > 5 ? 3 : mode);
    c->write_phase = 0;
    c->read_phase = 0;
}

static void pit_write_data(int ch, uint8_t v)
{
    pit_ch_t *c = &g_pit[ch];
    if (c->access == 2) {
        pit_commit(ch, (uint16_t)((uint16_t)v << 8));
    } else if (c->access == 1) {
        pit_commit(ch, v);
    } else if (c->write_phase == 0) {
        c->write_low = v;
        c->write_phase = 1;
    } else {
        pit_commit(ch, (uint16_t)(c->write_low | ((uint16_t)v << 8)));
        c->write_phase = 0;
    }
}

// Live down-counter. Guests use this to measure time (the DOS kernel divides
// by the delta between two reads), so returning a constant divisor makes them
// divide by zero.
static uint32_t pit_count(int ch)
{
    pit_ch_t *c = &g_pit[ch];
    uint32_t div = pit_div(ch);
    uint32_t elapsed = millis() - c->load_ms;
    uint64_t ticks = ((uint64_t)elapsed * PIT_CLOCK) / 1000u;

    if (c->mode == 2 || c->mode == 3)
        return (uint32_t)(div - (ticks % div));
    // One-shot modes stop at zero.
    if (ticks >= div)
        return 0;
    return (uint32_t)(div - ticks);
}

static uint8_t pit_read_data(int ch)
{
    pit_ch_t *c = &g_pit[ch];
    uint16_t d = c->latch_valid ? c->latch_value : (uint16_t)pit_count(ch);

    if (c->access == 2) {
        return (uint8_t)(d >> 8);
    }
    if (c->access == 1) {
        return (uint8_t)d;
    }
    // Lo/hi toggle for the 16-bit read.
    if (c->read_phase == 0) {
        c->read_phase = 1;
        return (uint8_t)(d & 0xFFu);
    }
    c->read_phase = 0;
    c->latch_valid = 0;
    return (uint8_t)(d >> 8);
}

uint32_t emu_sound_pit_ticks(void)
{
    uint32_t now = millis();
    uint32_t dt = now - g_pit_last_ms;
    if (dt > 100)
        dt = 100;
    if (!dt)
        return 0;
    g_pit_last_ms = now;

    uint32_t div = pit_div(0);
    uint32_t num = g_pit_rem + dt * PIT_CLOCK;
    uint32_t den = div * 1000u;
    uint32_t n = num / den;
    g_pit_rem = num % den;

    if (n > 500)
        n = 500;
    g_pit_credit += n;
    if (g_pit_credit > PIT_CREDIT_MAX)
        g_pit_credit = PIT_CREDIT_MAX;

    if (g_pit_credit) {
        g_pit_credit--;
        return 1;
    }
    return 0;
}

void emu_sound_sample_irq_vectors(void)
{
}

// ---------------------------------------------------------------------------
// I/O ports
// ---------------------------------------------------------------------------
unsigned char emu_sound_io_read(unsigned int port, unsigned char raw)
{
    switch (port) {
    case 0x40: case 0x41: case 0x42:
        return pit_read_data((int)(port - 0x40));
    case 0x20:
    case 0xA0:
        // PIC command/status port reads: with no pending interrupt the IRR/ISR
        // is zero. Returning the stored OCW3 command byte here breaks mouse
        // driver probes (they read 0x20 after writing OCW3).
        return 0;
    case 0x61:
        return g_port61;
    default:
        return raw;
    }
}

void emu_sound_io_write(unsigned int port, unsigned char value)
{
    switch (port) {
    case 0x40: case 0x41: case 0x42:
        pit_write_data((int)(port - 0x40), value);
        break;
    case 0x43:
        pit_write_command(value);
        break;
    case 0x61:
        g_port61 = (uint8_t)(value & 0x0F);
        speaker_update();
        break;
    default:
        // Sound Blaster / AdLib / Covox ports are not decoded on this board.
        break;
    }
}

// ---------------------------------------------------------------------------
// Lifecycle / info
// ---------------------------------------------------------------------------
void emu_sound_reset(void)
{
    memset(g_pit, 0, sizeof(g_pit));
    g_pit[0].access = 3;
    g_pit[1].access = 3;
    g_pit[2].access = 3;
    g_pit[0].mode = 3;
    g_pit[1].mode = 2;
    g_pit[2].mode = 3;
    g_pit_last_ms = millis();
    g_pit_rem = 0;
    g_pit_credit = 0;
    g_port61 = 0;
    g_activity = 0;
    beep_tone(0);
}

void emu_sound_service(void)
{
    if (beep_service())
        speaker_update();               // re-apply the guest tone after a beep
    if (g_activity && (millis() - g_activity_ms) > 1200)
        g_activity = 0;
}

void emu_sound_beep(void)
{
    beep_for(1000, 80);
    g_activity = 1;
    g_activity_ms = millis();
}

void emu_sound_set_enable(int adlib, int sb, int covox, int disney)
{
    (void)adlib; (void)sb; (void)covox; (void)disney;
}

void emu_sound_get_enable(int *adlib, int *sb, int *covox, int *disney)
{
    if (adlib) *adlib = 0;
    if (sb) *sb = 0;
    if (covox) *covox = 0;
    if (disney) *disney = 0;
}

void emu_sound_set_volume(int volume)
{
    if (volume < 0) volume = 0;
    if (volume > 100) volume = 100;
    g_volume = volume;
}

int emu_sound_get_volume(void) { return g_volume; }

void emu_sound_set_master(int on)
{
    g_master = on ? 1 : 0;
    speaker_update();
}

int emu_sound_get_master(void) { return g_master; }

uint8_t emu_sound_activity(void)
{
    return (uint8_t)(g_activity ? 0x01 : 0x00);
}
