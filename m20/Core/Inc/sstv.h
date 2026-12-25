#ifndef INC_SSTV_H_
#define INC_SSTV_H_

#include "main.h"

#define SYSTEM_CLOCK 12000000

#define SSTV_WAIT 50
#define SSTV_DELAY 5000

// PWM 200kHz??
// phase increase timer interrupt at 10MHz / F_SAMPLE???
// core 1 sample handler loop

#define SSTV_PWM_CLKDIV 0 // PWM clock divider, we are already low on freq (sys clock is 12MHz)
#define SSTV_PWM_WRAP 255 // PWM counter wrap value, must be max value of sine table

//#define SSTV_SAMPLE_RATE ((1200 * 16) * 0.93)
#define SSTV_SAMPLE_RATE (SYSTEM_CLOCK/((SSTV_PWM_CLKDIV+1)*(SSTV_PWM_WRAP+1)))
#define SSTV_PHASE_INC_1HZ (4294967295 / SSTV_SAMPLE_RATE) // phase_inc wrap value divided by phase increase interrupt rate gives a phase increase value for 1Hz

#define SSTV_TIME_PER_SAMPLE (1000.0/SSTV_SAMPLE_RATE)

#define SSTV_FT(f) (uint32_t)(SSTV_PHASE_INC_1HZ * f)
#define SSTV_FT_SYNC SSTV_FT(1200)

const static uint32_t SSTV_HEADER[] = {SSTV_FT(2300), 100,SSTV_FT(1500), 100, SSTV_FT(2300), 100, SSTV_FT(1500), 100, SSTV_FT(1900), 300, SSTV_FT(1200), 10, SSTV_FT(1900), 300, SSTV_FT(1200), 30, 0, 0};

#define SSTV_VIS_CODE 44
#define SSTV_WIDTH 320
#define SSTV_HEIGHT 256
#define SSTV_LINE_TIME 446.4460001
#define SSTV_C_SYNC_TIME 0.572
#define SSTV_V_SYNC_TIME 4.862
#define SSTV_H_SYNC_TIME 30.0
#define SSTV_LEFT_MARIGIN_TIME 0.0
#define SSTV_VISIBLE_PIXELS_TIME (SSTV_LINE_TIME - SSTV_V_SYNC_TIME - SSTV_LEFT_MARIGIN_TIME - (2*SSTV_C_SYNC_TIME))
#define SSTV_PIXEL_TIME (SSTV_VISIBLE_PIXELS_TIME /  (SSTV_WIDTH * 3))

#define SSTV_BUFF_LEN (SSTV_WIDTH * SSTV_HEIGHT * 2)

void start_sstv();
void stop_sstv();
void sstv_phase_inc_handler();
extern bool sstv_running;

#endif