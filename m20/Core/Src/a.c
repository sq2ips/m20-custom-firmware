#include <stdio.h>
#include <stdint.h>

static uint16_t dummy_buffer(uint16_t addr){
    static uint8_t r = 0; // 0-31
    static uint8_t g = 0; // 0-65
    static uint8_t b = 0; // 0-31

    if(r>=31){
        r = 0;
        g++;
    }
    if(g>=65){
        g = 0;
        b++;
    if(b>=31) b = 0;

    return (uint16_t)((r & 0x1F)<<11 | (g & 0x3F)<<5 | (b & 0x1F));
}

int main(){
    printf("%l", dummy_buffer());
    return 0;
}