#ifndef EMU_SOUND_H
#define EMU_SOUND_H

#include <stdint.h>

// Lite sound: the 8253 PIT (channel 0 = IRQ0 timer, channel 2 = PC speaker)
// and the on-board buzzer. There is no OPL2 / Sound Blaster / Covox: the
// board has no audio path, so those emulations were dropped.
void emu_sound_reset(void);
void emu_sound_service(void);
void emu_sound_beep(void);
uint32_t emu_sound_pit_ticks(void);
void emu_sound_sample_irq_vectors(void);
unsigned char emu_sound_io_read(unsigned int port, unsigned char raw);
void emu_sound_io_write(unsigned int port, unsigned char value);

// Kept so the protocol layer and the OSD can share one code path.
void emu_sound_set_enable(int adlib, int sb, int covox, int disney);
void emu_sound_get_enable(int *adlib, int *sb, int *covox, int *disney);
void emu_sound_set_volume(int volume);
int  emu_sound_get_volume(void);
void emu_sound_set_master(int on);
int  emu_sound_get_master(void);

// bit0 = PC speaker / buzzer activity
uint8_t emu_sound_activity(void);

#endif
