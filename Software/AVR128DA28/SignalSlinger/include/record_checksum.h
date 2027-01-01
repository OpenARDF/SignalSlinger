#ifndef SIGNALSLINGER_RECORD_CHECKSUM_H
#define SIGNALSLINGER_RECORD_CHECKSUM_H

#include <stddef.h>
#include <stdint.h>

// CRC-16/CCITT-FALSE, shared by EEPROM, SRAM and the boot image check.
inline uint16_t checksumByte(uint16_t crc, uint8_t value)
{
	crc ^= (uint16_t)value << 8;
	for(uint8_t bit = 0; bit < 8; ++bit)
		crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
	return crc;
}

// All packed history records and the retained clock cover the bytes before
// their checksum with the same CRC-16. Keep the EEPROM representation stable.
template<class Record> inline uint16_t recordChecksum(const Record& record)
{
	const uint8_t *bytes = (const uint8_t *)&record;
	uint16_t crc = 0xffff;
	for(size_t i = 0; i < offsetof(Record, checksum); ++i)
		crc = checksumByte(crc, bytes[i]);
	return crc;
}
#endif
