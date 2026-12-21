/*
 *  Based on https://github.com/sztvka/stm32-nmea-gps-hal
 *  Adapted by SQ2IPS
 */

#include "nmea.h"

#include "config.h"
#include "main.h"
#include "utils.h"

#if GPS_DEBUG
#include <stdio.h>
#endif

#define UBX_REPLY_LEN 10
#define GPS_ACK_TIMEOUT_MS 1000
#define GPS_ACK_RETRIES 3

// UBX-CFG-NAV5, dynamic model: airborne <2g
static const uint8_t GPS_airborne[44] = {0xB5, 0x62, 0x06, 0x24, 0x24, 0x00, 0x01, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                         0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                         0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x56, 0xD6};
// UBX-ACK-ACK and UBX-ACK-NAK replies to CFG-NAV5
static const uint8_t UBX_ACK_NAV5[UBX_REPLY_LEN] = {0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x24, 0x32, 0x5B};
static const uint8_t UBX_NAK_NAV5[UBX_REPLY_LEN] = {0xB5, 0x62, 0x05, 0x00, 0x02, 0x00, 0x06, 0x24, 0x31, 0x56};

#if GPS_DEBUG
#define UBX_FRAME_MAX 24 // VALGET reply with one key: 6 header + 4 + 4 key + up to 8 value + 2 checksum

typedef struct {
	uint32_t key;
	const char* name;
} UbxKey;

// Settings printed after the module configuration.
// Key IDs and values: u-blox M10 SPG 5.10 Interface Description (UBX-21035062), chapter "Configuration interface".
// Bits 30..28 of a key ID give the value size: 1 = 1 bit, 2 = 1 byte, 3 = 2 bytes, 4 = 4 bytes, 5 = 8 bytes
static const UbxKey GPS_config_keys[] = {
    // Dynamic platform model: 0 = portable, 2 = stationary, 3 = pedestrian, 4 = automotive, 5 = sea,
    // 6 = airborne <1g, 7 = airborne <2g, 8 = airborne <4g
    {0x20110021, "NAVSPG-DYNMODEL"},
    // Position fix mode: 1 = 2D only, 2 = 3D only, 3 = auto 2D/3D
    {0x20110011, "NAVSPG-FIXMODE"},
    // Time between GNSS measurements in ms: 1000 = 1 Hz, minimum 25
    {0x30210001, "RATE-MEAS [ms]"},
    // Baud rate of the module UART1 port, has to match the LPUART1 setting
    {0x40520001, "UART1-BAUDRATE"},
    // UBX protocol output on UART1: 0 = disabled, 1 = enabled
    {0x10740001, "UART1OUTPROT-UBX"},
    // NMEA protocol output on UART1: 0 = disabled, 1 = enabled
    {0x10740002, "UART1OUTPROT-NMEA"},
    // Output rate of UBX-NAV-PVT on UART1: 0 = not sent, N = once every N navigation solutions
    {0x20910007, "MSGOUT-NAV-PVT-UART1"},
};
#endif

static char data[DATA_SIZE][SENTENCE_SIZE];

static uint8_t correct = 0;
static uint16_t olddAlt = 0;
static uint32_t olddTime = 0;

static uint8_t checksum(char* nmea_frame) {
	// if you point a string with less than 5 characters the function will read
	// outside of scope and crash the mcu.
	if (Strlen(nmea_frame) < 5) return 0;
	char recv_crc[2];
	recv_crc[0] = nmea_frame[Strlen(nmea_frame) - 4];
	recv_crc[1] = nmea_frame[Strlen(nmea_frame) - 3];
	int crc = 0;
	int i;

	// exclude the CRLF plus CRC with an * from the end
	for (i = 0; i < Strlen(nmea_frame) - 5; i++) {
		crc ^= nmea_frame[i];
	}
	int receivedHash = 0;
	for (int i = 0; i < 2; i++) {
		receivedHash <<= 4; // Shift left by 4 bits (equivalent to multiplying by 16)

		if (recv_crc[i] >= '0' && recv_crc[i] <= '9') {
			receivedHash += recv_crc[i] - '0'; // Convert '0'-'9' to 0-9
		} else if (recv_crc[i] >= 'A' && recv_crc[i] <= 'F') {
			receivedHash += recv_crc[i] - 'A' + 10; // Convert 'A'-'F' to 10-15
		} else {
			return 0;
		}
	}

	if (crc == receivedHash) {
		return 1;
	} else {
		return 0;
	}
}

static uint8_t getValues(char* inputString, char values[MAX_SENTENCE_ELEMENTS][SENTENCE_ELEMENT_LEN]) {
	uint8_t pos = 0;
	uint8_t d_pos = 0;
	uint8_t cnt = 0;
	char buffer[SENTENCE_ELEMENT_LEN];
	Memset(buffer, 0, SENTENCE_ELEMENT_LEN);

	while (pos < Strlen(inputString) && inputString[pos] != '\n' && pos < SENTENCE_SIZE && cnt < MAX_SENTENCE_ELEMENTS) {
		if (inputString[pos] == ',') {
			// If the length of the value is within buffer limits
			if (pos - d_pos < SENTENCE_ELEMENT_LEN) {
				Strncpy(values[cnt], buffer,
				        pos - d_pos); // Copy the buffer into values[cnt]
				Memset(values[cnt] + (pos - d_pos), 0,
				       SENTENCE_ELEMENT_LEN - (pos - d_pos)); // Ensure null termination
				                                              // cnt++;
			}
			cnt++;
			// Reset buffer and update d_pos to start from next character
			Memset(buffer, 0, SENTENCE_ELEMENT_LEN);
			d_pos = pos + 1;
		} else {
			// Check if writing to buffer exceeds its size
			if (pos - d_pos < SENTENCE_ELEMENT_LEN - 1) { // Ensure space for null terminator
				buffer[pos - d_pos] = inputString[pos];
			}
		}
		pos++;
	}
	return cnt;
}

// https://docs.fixposition.com/fd/nmea-gp-gga
// $GNGGA,090924.00,4724.01791,N,00827.02194,E,4,12,99.99,459.4,M,,,0.3,0000*16*3A\r\n
//        ^      ^             ^ ^           ^   ^        ^
// time (hhmmss.ss(ss)): UTC time (hours, minutes and seconds)
// lat (ddmm.mmmmm(mm)): Latitude
// lat_ns (char): Latitude north (N) or south (S) indicator
// lon (dddmm.mmmmm(mm)): Longitude
// lon_ew (char): Longitude east (E) or west (W) indicator
// num_sv (decimal): Number of satellites. Range 00-12 in strict NMEA mode, 00-99 in high-precision NMEA mode
// alt (float): Altitude in meters
static bool nmea_GGA(GPS* GpsData, char* inputString) {
	char values[MAX_SENTENCE_ELEMENTS][SENTENCE_ELEMENT_LEN];
	Memset(values, 0, sizeof(values));
	uint8_t len = getValues(inputString, values);
	if (len < 9) return 0;

	uint8_t h = (values[1][0] - '0') * 10 + (values[1][1] - '0');
	uint8_t m = (values[1][2] - '0') * 10 + (values[1][3] - '0');
	uint8_t s = (values[1][4] - '0') * 10 + (values[1][5] - '0');

	if (h < 24 && m <= 60 && s <= 60) {
		GpsData->Hours = h;
		GpsData->Minutes = m;
		GpsData->Seconds = s;
	}

	GpsData->Sats = (values[7][0] - '0') * 10 + (values[7][1] - '0');

	uint8_t lonSide = values[5][0];
	uint8_t latSide = values[3][0];
	if (latSide == 'S' || latSide == 'N') {
		int deg = (values[2][0] - '0') * 10 + (values[2][1] - '0');
		double min = (values[2][2] - '0') * 10 + (values[2][3] - '0');
		double min_m;
		for (int i = 0; i < 5; i++) {
			min_m = values[2][i + 5] - '0';
			for (int j = 0; j <= i; j++)
				min_m /= 10;
			min += min_m;
		}
		float lat = deg + (min / 60.0);

		deg = (values[4][0] - '0') * 100 + (values[4][1] - '0') * 10 + (values[4][2] - '0');
		min = (values[4][3] - '0') * 10 + (values[4][4] - '0');
		for (int i = 0; i < 5; i++) {
			min_m = values[4][i + 6] - '0';
			for (int j = 0; j <= i; j++)
				min_m /= 10;
			min += min_m;
		}
		float lon = deg + (min / 60.0);

		if (lat <= 90.0 && lon <= 180.0) {
			GpsData->Lat = lat;
			GpsData->Lon = lon;
			if (latSide == 'S') GpsData->Lat *= -1;
			if (lonSide == 'W') GpsData->Lon *= -1;

			uint16_t altitude = a_strtof(values[9]);

			if (altitude != 0) {
				GpsData->Alt = altitude;
				uint32_t currentTime = h * 3600 + m * 60 + s;

				if (currentTime != 0) {
					if (olddTime == 0) {
						olddAlt = GpsData->Alt;
						olddTime = currentTime;
					}
					if ((currentTime - olddTime) < 0) {
						currentTime += 3600 * 24;
					}
					if ((currentTime - olddTime) >= AscentRateTime) {
						GpsData->AscentRate = (int16_t)Round((float)(GpsData->Alt - olddAlt) / (currentTime - olddTime) * 100);
						if ((currentTime - olddTime) < 0) {
							currentTime -= 3600 * 24;
						}
						olddAlt = GpsData->Alt;
						olddTime = currentTime;
					}
				} else {
					olddTime = 0;
				}
			}

			// GpsData->Fix = values[6][0]-'0';

			return 1;
		}
	}

	return 0;
}

// https://docs.fixposition.com/fd/nmea-gp-gsa
// $GNGSA,A,3,04,06,07,09,11,16,20,30,,,,,0.98,0.49,0.85,1*0A\r\n
//          ^
// mode_nav (int): Navigation mode: 1 (fix not available), 2 (2D) or 3 (3D)
static bool nmea_GSA(GPS* GpsData, char* inputString) {
	char values[MAX_SENTENCE_ELEMENTS][SENTENCE_ELEMENT_LEN];
	Memset(values, 0, sizeof(values));
	uint8_t len = getValues(inputString, values);
	if (len < 2) return 0;

	uint8_t fix = (values[2][0] - '0');
	if (fix <= 3) {
		GpsData->Fix = fix;
	} else {
		GpsData->Fix = 0;
		return 0;
	}

	/*int satelliteCount = 0;
	for(int i=3; i<15; i++){
	    if(values[i][0] != 0){
	        satelliteCount++;
	    }
	}
	GpsData->Sats = satelliteCount;*/
	return 1;
}

// https://docs.fixposition.com/fd/nmea-gp-gll
// $GNGLL,4724.01791,N,00827.02194,E,090924.00,A,D*62\r\n
//        ^          ^ ^           ^
// lat (ddmm.mmmmm(mm)): Latitude
// lat_ns (char): Latitude north (N) or south (S) indicator
// lon (dddmm.mmmmm(mm)): Longitude
// lon_ew (char): Longitude east (E) or west (W) indicator
static bool nmea_GLL(GPS* GpsData, char* inputString) {
	char values[MAX_SENTENCE_ELEMENTS][SENTENCE_ELEMENT_LEN];
	Memset(values, 0, sizeof(values));
	uint8_t len = getValues(inputString, values);
	if (len < 3) return 0;

	uint8_t lonSide = values[4][0];
	uint8_t latSide = values[2][0];
	if (latSide == 'S' || latSide == 'N') {
		int deg = (values[1][0] - '0') * 10 + (values[1][1] - '0');
		double min = (values[1][2] - '0') * 10 + (values[1][3] - '0');
		double min_m;
		for (int i = 0; i < 5; i++) {
			min_m = values[1][i + 5] - '0';
			for (int j = 0; j <= i; j++)
				min_m /= 10;
			min += min_m;
		}
		float lat = deg + (min / 60.0);

		deg = (values[3][0] - '0') * 100 + (values[3][1] - '0') * 10 + (values[3][2] - '0');
		min = (values[3][3] - '0') * 10 + (values[3][4] - '0');
		for (int i = 0; i < 5; i++) {
			min_m = values[3][i + 6] - '0';
			for (int j = 0; j <= i; j++)
				min_m /= 10;
			min += min_m;
		}
		float lon = deg + (min / 60.0);

		if (lat <= 90.0 && lon <= 180.0) {
			GpsData->Lat = lat;
			GpsData->Lon = lon;
			if (latSide == 'S') GpsData->Lat *= -1;
			if (lonSide == 'W') GpsData->Lon *= -1;
			return 1;
		}
	}

	return 0;
}

// https://docs.fixposition.com/fd/nmea-gp-vtg
// $GNVTG,0.0000,T,,M,0.01316,N,0.02437,K,D*3F\r\n
//                    ^ knots   ^ km/h
// sog_knot (float): Speed over ground in knots
// sog_kph (float): Speed over ground in km/h
static bool nmea_VTG(GPS* GpsData, char* inputString) {
	char values[MAX_SENTENCE_ELEMENTS][SENTENCE_ELEMENT_LEN];
	Memset(values, 0, sizeof(values));
	uint8_t len = getValues(inputString, values);
	if (len < 7) return 0;

	GpsData->Speed = a_strtof(values[7]); // 5 for knots, 7 for km/h
	return 1;
}

void ParseNMEA(GPS* GpsData, uint8_t* buffer) {
	Memset(data, 0, sizeof(data));
	char* token = Strtok((char*)buffer, "$");
	uint8_t cnt = 0;
	while (token != NULL && cnt < DATA_SIZE) {
		if (Strlen(token) < SENTENCE_SIZE) {
			Strncpy(data[cnt], token, SENTENCE_SIZE - 1);
			data[cnt][SENTENCE_SIZE - 1] = '\0';
			cnt++;
		}
		token = Strtok(NULL, "$");
	}
	correct = 0;
	for (uint8_t i = 0; i < cnt; i++) {
		if (Strstr(data[i], "GN") != NULL && Strstr(data[i], "\r\n") != NULL && checksum(data[i])) {
#if GPS_DEBUG
			printf(">%s", data[i]);
#endif
			if (Strstr(data[i], "GNGLL") != NULL) {
				if (nmea_GLL(GpsData, data[i])) correct++;
			} else if (Strstr(data[i], "GNGSA") != NULL) {
				if (nmea_GSA(GpsData, data[i])) correct++;
			} else if (Strstr(data[i], "GNGGA") != NULL) {
				if (nmea_GGA(GpsData, data[i])) correct++;
			} else if (Strstr(data[i], "GNVTG") != NULL) {
				if (nmea_VTG(GpsData, data[i])) correct++;
			}
		}
	}
}

// Returns true when the whole pattern has been received
static bool UbxMatch(const uint8_t* pattern, uint8_t* pos, uint8_t byte) {
	if (byte == pattern[*pos]) {
		(*pos)++;
	} else {
		*pos = (byte == pattern[0]) ? 1 : 0;
	}
	if (*pos < UBX_REPLY_LEN) return false;
	*pos = 0;
	return true;
}

static void GpsSend(const uint8_t* msg, uint8_t len) {
	for (uint8_t i = 0; i < len; i++) {
		while (!LL_LPUART_IsActiveFlag_TXE(LPUART1)) {
		}
		LL_LPUART_TransmitData8(LPUART1, msg[i]);
	}
	while (!LL_LPUART_IsActiveFlag_TC(LPUART1)) {
	}
}

// Polls for the reply, RX interrupt has to be disabled
static bool GpsWaitAck(void) {
	uint8_t ackPos = 0;
	uint8_t nakPos = 0;
	uint16_t elapsed = 0;
#if GPS_DEBUG
	// only count here, printing inside the loop would cause lost bytes
	uint16_t rxCount = 0;
	uint16_t oreCount = 0;
#endif

	// drop stale data
	LL_LPUART_RequestRxDataFlush(LPUART1);
	LL_LPUART_ClearFlag_ORE(LPUART1);
	(void)LL_SYSTICK_IsActiveCounterFlag(); // clear 1 ms flag

	while (elapsed < GPS_ACK_TIMEOUT_MS) {
#ifdef IWDG_ENABLE
		LL_IWDG_ReloadCounter(IWDG);
#endif
		if (LL_SYSTICK_IsActiveCounterFlag()) elapsed++;
		if (LL_LPUART_IsActiveFlag_ORE(LPUART1)) {
			LL_LPUART_ClearFlag_ORE(LPUART1);
#if GPS_DEBUG
			oreCount++;
#endif
		}
		if (LL_LPUART_IsActiveFlag_RXNE(LPUART1)) {
			uint8_t byte = LL_LPUART_ReceiveData8(LPUART1);
#if GPS_DEBUG
			rxCount++;
#endif
			if (UbxMatch(UBX_ACK_NAV5, &ackPos, byte)) {
#if GPS_DEBUG
				printf("GPS ACK after %u ms, rx %u, ore %u\r\n", elapsed, rxCount, oreCount);
#endif
				return true;
			}
			if (UbxMatch(UBX_NAK_NAV5, &nakPos, byte)) {
#if GPS_DEBUG
				printf("GPS NAK after %u ms, rx %u, ore %u\r\n", elapsed, rxCount, oreCount);
#endif
				return false;
			}
		}
	}
#if GPS_DEBUG
	printf("GPS ACK timeout, rx %u, ore %u\r\n", rxCount, oreCount);
#endif
	return false;
}

#if GPS_DEBUG
static void UbxChecksum(const uint8_t* frame, uint8_t len, uint8_t* ckA, uint8_t* ckB) {
	*ckA = 0;
	*ckB = 0;
	for (uint8_t i = 2; i < len - 2; i++) { // without sync bytes and checksum
		*ckA += frame[i];
		*ckB += *ckA;
	}
}

// Collects a UBX frame byte by byte, returns true when a frame with correct checksum is complete
static bool UbxCollect(uint8_t* frame, uint8_t* pos, uint8_t byte) {
	if ((*pos == 0 && byte != 0xB5) || (*pos == 1 && byte != 0x62)) {
		*pos = (byte == 0xB5) ? 1 : 0;
		return false;
	}
	frame[(*pos)++] = byte;
	if (*pos < 6) return false;

	uint16_t len = (uint16_t)(frame[4] | (frame[5] << 8)) + 8;
	if (len > UBX_FRAME_MAX) {
		*pos = 0;
		return false;
	}
	if (*pos < len) return false;
	*pos = 0;

	uint8_t ckA, ckB;
	UbxChecksum(frame, len, &ckA, &ckB);
	return ckA == frame[len - 2] && ckB == frame[len - 1];
}

// UBX-CFG-VALGET of a single key from RAM layer (current settings), RX interrupt has to be disabled
static bool GpsReadKey(uint32_t key, uint32_t* value) {
	uint8_t request[] = {0xB5, 0x62, 0x06, 0x8B, 0x08, 0x00, // header, payload length
	                     0x00, 0x00, 0x00, 0x00,             // version, layer RAM, position
	                     (uint8_t)key, (uint8_t)(key >> 8), (uint8_t)(key >> 16), (uint8_t)(key >> 24), 0x00, 0x00};
	UbxChecksum(request, sizeof(request), &request[sizeof(request) - 2], &request[sizeof(request) - 1]);
	GpsSend(request, sizeof(request));

	uint8_t frame[UBX_FRAME_MAX];
	uint8_t pos = 0;
	uint16_t elapsed = 0;

	LL_LPUART_RequestRxDataFlush(LPUART1);
	LL_LPUART_ClearFlag_ORE(LPUART1);
	(void)LL_SYSTICK_IsActiveCounterFlag(); // clear 1 ms flag

	while (elapsed < GPS_ACK_TIMEOUT_MS) {
#ifdef IWDG_ENABLE
		LL_IWDG_ReloadCounter(IWDG);
#endif
		if (LL_SYSTICK_IsActiveCounterFlag()) elapsed++;
		if (LL_LPUART_IsActiveFlag_ORE(LPUART1)) LL_LPUART_ClearFlag_ORE(LPUART1);
		if (!LL_LPUART_IsActiveFlag_RXNE(LPUART1)) continue;
		if (!UbxCollect(frame, &pos, LL_LPUART_ReceiveData8(LPUART1))) continue;

		uint8_t len = frame[4];
		if (frame[2] == 0x05 && frame[3] == 0x00 && frame[6] == 0x06 && frame[7] == 0x8B) return false; // NAK
		if (frame[2] != 0x06 || frame[3] != 0x8B || len <= 8) continue;
		// payload: version, layer, position, key, value (little endian)
		uint32_t rxKey = frame[10] | ((uint32_t)frame[11] << 8) | ((uint32_t)frame[12] << 16) | ((uint32_t)frame[13] << 24);
		if (rxKey != key) continue;

		*value = 0;
		for (uint8_t i = 0; i < len - 8 && i < 4; i++) {
			*value |= (uint32_t)frame[14 + i] << (8 * i);
		}
		return true;
	}
	return false; // timeout
}

static void GpsPrintConfig(void) {
	for (uint8_t i = 0; i < sizeof(GPS_config_keys) / sizeof(GPS_config_keys[0]); i++) {
		uint32_t value;
		if (GpsReadKey(GPS_config_keys[i].key, &value)) {
			printf("GPS CFG %s = %lu\r\n", GPS_config_keys[i].name, (unsigned long)value);
		} else {
			printf("GPS CFG %s: no data\r\n", GPS_config_keys[i].name);
		}
	}
}
#endif

bool GpsAirborne(void) {
	bool ok = false;
	LL_LPUART_DisableIT_RXNE(LPUART1); // reply is read by polling

	for (uint8_t attempt = 0; attempt < GPS_ACK_RETRIES && !ok; attempt++) {
#if GPS_DEBUG
		printf("GPS airborne, attempt %u\r\n", attempt + 1);
#endif
		GpsSend(GPS_airborne, sizeof(GPS_airborne));
		ok = GpsWaitAck();
	}

#if GPS_DEBUG
	printf("GPS airborne %s\r\n", ok ? "OK" : "FAILED");
	if (ok) GpsPrintConfig();
#endif
	// drop data received while the interrupt was disabled
	LL_LPUART_RequestRxDataFlush(LPUART1);
	LL_LPUART_ClearFlag_ORE(LPUART1);
	LL_LPUART_EnableIT_RXNE(LPUART1);
	return ok;
}
