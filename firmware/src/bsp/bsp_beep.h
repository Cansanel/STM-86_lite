#ifndef BSP_BEEP_H
#define BSP_BEEP_H

#include <stdint.h>

void beep_init(void);
void beep_tone(uint32_t hz);              // 0 = silence
void beep_for(uint32_t hz, uint32_t ms);  // timed tone (host test / BEL)
int  beep_service(void);                  // ends a timed tone; 1 = it ended
int  beep_timed_active(void);             // 1 while beep_for() is running
int  beep_active(void);

#endif
