#include "sstv.h"
#include "adf.h"
#include "config.h"
#include "main.h"
#include "utils.h"

volatile static uint32_t phase = 0;
volatile static uint32_t phase_inc = SSTV_FT(1000);

volatile static uint16_t raster_x = 0;
volatile static uint16_t raster_y = 0;
volatile static uint8_t sstv_seq = 0;
static double sstv_time = 0;
static double sstv_next = 0;
static uint8_t vis_sr = SSTV_VIS_CODE;
static uint8_t vis_parity;
static uint8_t header_ptr = 0;

bool SSTV_Active = false;
static uint8_t QRGCounter = 0;

#define linear_map(x, in_min, in_max, out_min, out_max) ((x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min)

static uint16_t dummy_buffer(uint32_t addr){
    uint32_t x = (addr/2) % SSTV_WIDTH;
    uint32_t y = (addr/2) / SSTV_WIDTH;

    return (x & y) == 0 ? 0xFFFF : 0;
}

static void sampling_thread(){
    sstv_time += SSTV_TIME_PER_SAMPLE;
    if(!(sstv_time < sstv_next)){
    switch (sstv_seq){
        case 0:
            sstv_time = 0; header_ptr = 0; vis_parity = 0;
            // vis_sr = 44;
            phase_inc = SSTV_HEADER[header_ptr++];
            sstv_next = (float)SSTV_HEADER[header_ptr++];
            sstv_seq++;
            break;
        case 1:
            if(SSTV_HEADER[header_ptr + 1] == 0){
                sstv_seq++; header_ptr = 0;
            } else {
                phase_inc = SSTV_HEADER[header_ptr++];
                sstv_next += (float)SSTV_HEADER[header_ptr++];
            }
            break;
        case 2:
            if(header_ptr == 7) {
                header_ptr = 0;
                phase_inc = vis_parity ? SSTV_FT(1100) : SSTV_FT(1300);
                sstv_next += 30.0; sstv_seq++;
            } else {
                phase_inc = (vis_sr & 0x01) ? (vis_parity ^= 0x01, SSTV_FT(1100)) : SSTV_FT(1300);
                vis_sr >>= 1;
                sstv_next += 30.0; header_ptr++;
            }
            break;
        case 3:
            phase_inc = SSTV_FT(1200);
            sstv_next += 30.0 + SSTV_H_SYNC_TIME;
            raster_x = 0; raster_y = 0; sstv_seq = 10;
            break;
        case 10:
            if(raster_x == SSTV_WIDTH) {
                raster_x = 0;
                phase_inc = SSTV_FT(1500);
                sstv_next += SSTV_C_SYNC_TIME;
                sstv_seq++;
            } else {
                uint16_t rgb565 = dummy_buffer(2*(raster_x+raster_y*SSTV_WIDTH));
                uint8_t G = (rgb565 >> 5) & 0x3F; // 6 bits
                G = (uint32_t)(G * 259 + 33) >> 6; // scale to 8 bits
                int f = linear_map(G, 0, 255, 1500, 2300);
                phase_inc = SSTV_FT(f);
                sstv_next += SSTV_PIXEL_TIME; raster_x++;
            }
            break;
        case 11:
            if (raster_x == SSTV_WIDTH) {
                raster_x = 0;
                phase_inc = SSTV_FT(1500);
                sstv_next += SSTV_C_SYNC_TIME;
                sstv_seq++;
            } else {
                uint16_t rgb565 = dummy_buffer(2*(raster_x+raster_y*SSTV_WIDTH));
                uint8_t B =  rgb565 & 0x1F; // 5 bits
                B = (uint32_t)(B * 527 + 23) >> 6; // scale to 8 bits
                int f = linear_map(B, 0, 255, 1500, 2300);
                phase_inc = SSTV_FT(f);
                sstv_next += SSTV_PIXEL_TIME;
                raster_x++;
            }
            break;
        case 12:
            if (raster_x == SSTV_WIDTH) {
                raster_x = 0; raster_y++;
                if(raster_y == SSTV_HEIGHT){
                    SSTV_stop_TX();
                    sstv_seq = 0; phase_inc = 0; phase = 0;
                } else {
                    phase_inc = SSTV_FT_SYNC;
                    sstv_next += SSTV_V_SYNC_TIME;
                    sstv_seq = 10;
                }
            } else {
                uint16_t rgb565 = dummy_buffer(2*(raster_x+raster_y*SSTV_WIDTH));
                uint8_t R = (rgb565 >> 11) & 0x1F; // 5 bits
                R = (uint32_t)(R * 527 + 23) >> 6; // scale to 8 bits
                int f = linear_map(R, 0, 255, 1500, 2300);
                phase_inc = SSTV_FT(f);
                sstv_next += SSTV_PIXEL_TIME;
                raster_x++;
            }
            break;
    }
}
}

void SSTV_timer_handler(){
    TIM21->CCR1 = sine_table[(uint16_t)((phase>>23) & 0x1FF)]; // use last 8 bits of phase for pwm value

    phase += phase_inc;

    sampling_thread();
    //phase_inc = SSTV_FT(1000);
}

void SSTV_start_TX()
{
    adf_RF_on(QRG_SSTV[QRGCounter++], SSTV_POWER); // turn on radio TX
    if (QRGCounter >= sizeof(QRG_SSTV) / sizeof(QRG_SSTV[0])) QRGCounter = 0;

    // ADF module set deviation
	adf_set_deviation(ADF_FSK_DEVIATION);
    
    SSTV_Active = true;
    phase = 0;
    phase_inc = SSTV_FT(1000);

	// TIM21 - PWM timer generating tones and sampling interrupts
	TIM21->CR1 &= ~(TIM_CR1_CEN);  // Disable the TIM Counter
	TIM21->PSC = SSTV_PWM_CLKDIV; // Set prescaler
	TIM21->ARR = SSTV_PWM_WRAP; // Set autoreload
	TIM21->CNT = 0;

	TIM21->CCER |= LL_TIM_CHANNEL_CH1; // Set PWM channel
	TIM21->CR1 |= TIM_CR1_CEN;         // enable timer again
	TIM21->DIER |= TIM_DIER_UIE;       // Enable the interrupt


}

void SSTV_stop_TX()
{
	TIM21->CR1 &= ~(TIM_CR1_CEN);         // Disable the PWM counter
	TIM21->DIER &= ~(TIM_DIER_UIE);       // Disable the interrupt
	TIM21->CCER &= ~(LL_TIM_CHANNEL_CH1); // Reset PWM channel
	adf_RF_off();                         // turn TX off
	SSTV_Active = false;                  // turn off activty flag
}