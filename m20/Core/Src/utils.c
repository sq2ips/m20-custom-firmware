#include "utils.h"
#include <assert.h>

const uint8_t sine_table[SINE_TABLE_SIZE] = {
    127, 129, 130, 132, 133, 135, 136, 138, 139, 141, 143, 144, 146, 147, 149, 150, 152, 153, 155, 156, 158, 159, 161, 163, 164, 166, 167, 168, 170,
    171, 173, 174, 176, 177, 179, 180, 182, 183, 184, 186, 187, 188, 190, 191, 193, 194, 195, 197, 198, 199, 200, 202, 203, 204, 205, 207, 208, 209,
    210, 211, 213, 214, 215, 216, 217, 218, 219, 220, 221, 223, 224, 225, 226, 227, 228, 228, 229, 230, 231, 232, 233, 234, 235, 236, 236, 237, 238,
    239, 239, 240, 241, 242, 242, 243, 244, 244, 245, 245, 246, 247, 247, 248, 248, 249, 249, 249, 250, 250, 251, 251, 251, 252, 252, 252, 253, 253,
    253, 253, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 255, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 253, 253, 253, 253, 252, 252,
    252, 251, 251, 251, 250, 250, 249, 249, 249, 248, 248, 247, 247, 246, 245, 245, 244, 244, 243, 242, 242, 241, 240, 239, 239, 238, 237, 236, 236,
    235, 234, 233, 232, 231, 230, 229, 228, 228, 227, 226, 225, 224, 223, 221, 220, 219, 218, 217, 216, 215, 214, 213, 211, 210, 209, 208, 207, 205,
    204, 203, 202, 200, 199, 198, 197, 195, 194, 193, 191, 190, 188, 187, 186, 184, 183, 182, 180, 179, 177, 176, 174, 173, 171, 170, 168, 167, 166,
    164, 163, 161, 159, 158, 156, 155, 153, 152, 150, 149, 147, 146, 144, 143, 141, 139, 138, 136, 135, 133, 132, 130, 129, 127, 125, 124, 122, 121,
    119, 118, 116, 115, 113, 111, 110, 108, 107, 105, 104, 102, 101, 99,  98,  96,  95,  93,  91,  90,  88,  87,  86,  84,  83,  81,  80,  78,  77,
    75,  74,  72,  71,  70,  68,  67,  66,  64,  63,  61,  60,  59,  57,  56,  55,  54,  52,  51,  50,  49,  47,  46,  45,  44,  43,  41,  40,  39,
    38,  37,  36,  35,  34,  33,  31,  30,  29,  28,  27,  26,  26,  25,  24,  23,  22,  21,  20,  19,  18,  18,  17,  16,  15,  15,  14,  13,  12,
    12,  11,  10,  10,  9,   9,   8,   7,   7,   6,   6,   5,   5,   5,   4,   4,   3,   3,   3,   2,   2,   2,   1,   1,   1,   1,   0,   0,   0,
    0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   1,   1,   1,   1,   2,   2,   2,   3,   3,   3,   4,
    4,   5,   5,   5,   6,   6,   7,   7,   8,   9,   9,   10,  10,  11,  12,  12,  13,  14,  15,  15,  16,  17,  18,  18,  19,  20,  21,  22,  23,
    24,  25,  26,  26,  27,  28,  29,  30,  31,  33,  34,  35,  36,  37,  38,  39,  40,  41,  43,  44,  45,  46,  47,  49,  50,  51,  52,  54,  55,
    56,  57,  59,  60,  61,  63,  64,  66,  67,  68,  70,  71,  72,  74,  75,  77,  78,  80,  81,  83,  84,  86,  87,  88,  90,  91,  93,  95,  96,
    98,  99,  101, 102, 104, 105, 107, 108, 110, 111, 113, 115, 116, 118, 119, 121, 122, 124, 125};

static_assert(sizeof(sine_table)==SINE_TABLE_SIZE);

float Log(float x) {
	// Trap illegal values
	if (x <= 0) {
		return 0.0;
	}

	// Confine x to a sensible range
	int power_adjust = 0;
	while (x > 1.0) {
		x /= EULER_CONST;
		power_adjust++;
	}
	while (x < .25) {
		x *= EULER_CONST;
		power_adjust--;
	}

	// Now use the Taylor series to calculate the logarithm
	x -= 1.0;
	float t = 0.0, s = 1.0, z = x;
	for (int k = 1; k <= TAYLOR_ITERATIONS; k++) {
		t += z * s / k;
		z *= x;
		s = -s;
	}

	// Combine the result with the power_adjust value and return
	return t + power_adjust;
}

int32_t Round(float number) {
	// Get the integer part by truncating the float
	int int_part = (int)number;
	float fractional_part = number - int_part;
	if (fractional_part >= 0.5) {
		return int_part + 1;
	} else {
		return int_part;
	}
}

uint32_t convert_buffer_to_uint32(const uint8_t* buffer, const uint8_t size) {
	uint32_t result = 0;
	for (int i = 0; i < size; i++) {
		result <<= 8;
		result |= buffer[i];
	}
	return result;
}

// time difference in seconds, handles midnight crossing
uint32_t timeDifference(const uint32_t previousTime, const uint32_t currentTime) {
	if (previousTime < currentTime) return (uint32_t)(currentTime - previousTime);

	return (uint32_t)(24 * 60 * 60 - (previousTime - currentTime));
}

// ascent rate in cm/s
int16_t calculateAscentRate(const uint32_t previousAlt, const uint32_t currentAlt, const uint32_t previousTime, const uint32_t currentTime) {
	const int32_t altDiff = (int32_t)(currentAlt - previousAlt);
	const uint32_t timeDiff = timeDifference(previousTime, currentTime);

	return (int16_t)Round((float)altDiff / timeDiff);
}

long long Floor(double num) { // Used only for positive values
	if (num >= 0) {
		return (long long)num; // Truncates positive numbers down
	} else {
		// Handle negative numbers separately if needed, or rely on the logic below
		return (long long)num; // For negative, this truncates towards zero (e.g., -4.7 becomes -4)
	}
}

uint16_t crc16(char* string, uint8_t len) {
	uint16_t crc = 0xffff;
	char i;
	uint8_t ptr = 0;
	while (ptr < len) {
		ptr++;
		crc = crc ^ (*(string++) << 8);
		for (i = 0; i < 8; i++) {
			if (crc & 0x8000)
				crc = (uint16_t)((crc << 1) ^ 0x1021);
			else
				crc <<= 1;
		}
	}
	return crc;
}
uint16_t a_strtof(char* buffer) {
	uint8_t d_pos = 0;
	uint16_t value = 0;

	while (buffer[d_pos] != '.') {
		if (buffer[d_pos] == '\0') return 0;
		d_pos++;
	}
	uint16_t e = 1;
	for (int8_t pos = d_pos - 1; pos >= 0; pos--) {
		value += (buffer[pos] - '0') * e;
		e *= 10;
	}
	if ((buffer[d_pos + 1] - '0') >= 5) value++; // rounding first decimal place

	return value;
}

// From GNU GlibC
void* Memcpy(void* dest, const void* src, size_t len) {
	char* d = dest;
	const char* s = src;
	while (len--)
		*d++ = *s++;
	return dest;
}

void* Memset(void* dest, int val, size_t len) {
	unsigned char* ptr = dest;
	while (len-- > 0)
		*ptr++ = val;
	return dest;
}

int Memcmp(const void* str1, const void* str2, size_t count) {
	const unsigned char* s1 = str1;
	const unsigned char* s2 = str2;

	while (count-- > 0) {
		if (*s1++ != *s2++) return s1[-1] < s2[-1] ? -1 : 1;
	}
	return 0;
}

size_t Strlen(const char* str) {
	const char* s;

	for (s = str; *s; ++s)
		;
	return (s - str);
}

char* Strchr(register const char* s, int c) {
	do {
		if (*s == c) {
			return (char*)s;
		}
	} while (*s++);
	return (0);
}
void Strncpy(char* _dst, const char* _src, size_t _n) {
	size_t i = 0;
	while (i++ != _n && (*_dst++ = *_src++))
		;
}
char* Strstr(const char* s1, const char* s2) {
	size_t n = Strlen(s2);
	while (*s1)
		if (!Memcmp(s1++, s2, n)) return (char*)(s1 - 1);
	return 0;
}
size_t Strspn(const char* str, const char* chars) {
	unsigned char ta[32] = {0};
	size_t i;
	for (i = 0; chars[i]; ++i)
		ta[chars[i] >> 3] |= 0x1 << (chars[i] % 8);
	for (i = 0; ((ta[str[i] >> 3] >> (str[i] % 8)) & 0x1); ++i)
		;
	return i;
}
char* Strpbrk(const char* s, const char* accept) {
	while (*s != '\0') {
		const char* a = accept;
		while (*a != '\0')
			if (*a++ == *s) return (char*)s;
		++s;
	}

	return NULL;
}
char* Strtok(char* s, const char* delim) {
	static char* olds;
	char* token;

	if (s == NULL) s = olds;

	/* Scan leading delimiters.  */
	s += Strspn(s, delim);

	/* if *s points to the null byte \0, that means
	    we have reached the end of the string and
	    we return NULL
	*/
	if (*s == '\0') {
		olds = s;
		return (NULL);
	}

	/* Find the end of the token.  */
	token = s;
	s = Strpbrk(token, delim);
	if (s == NULL) /* This token finishes the string.  */
		olds = Strchr(token, '\0');
	else {
		/* Terminate the token and make OLDS point past it.  */
		*s = '\0';
		olds = s + 1;
	}
	return (token);
}