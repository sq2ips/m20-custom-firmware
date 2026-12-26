#ifndef INC_UTILS_H_
#define INC_UTILS_H_

#include <stddef.h>
#include <stdint.h>

#define EULER_CONST 2.718281828459045235
#define TAYLOR_ITERATIONS 20

#define PI 3.14159265358979323846f

#define SINE_TABLE_SIZE 512
extern const uint8_t sine_table[SINE_TABLE_SIZE];

float Log(float x);
int32_t Round(float number);
uint32_t convert_buffer_to_uint32(const uint8_t* buffer, uint8_t size);
uint32_t timeDifference(uint32_t previousTime, uint32_t currentTime);
int16_t calculateAscentRate(uint32_t previousAlt, uint32_t currentAlt, uint32_t previousTime, uint32_t currentTime);
long long Floor(double num);
uint16_t crc16(char* string, uint8_t len);
void* Memset(void* dest, int val, size_t len);
void* Memcpy(void* dest, const void* src, size_t len);
int Memcmp(const void* str1, const void* str2, size_t count);
size_t Strlen(const char* str);
char* Strchr(register const char* s, int c);
uint16_t a_strtof(char* buffer);
void Strncpy(char* _dst, const char* _src, size_t _n);
char* Strstr(const char* s1, const char* s2);
size_t Strspn(const char* str, const char* chars);
char* Strtok(char* s, const char* delim);
char* Strpbrk(const char* s, const char* accept);

#endif
