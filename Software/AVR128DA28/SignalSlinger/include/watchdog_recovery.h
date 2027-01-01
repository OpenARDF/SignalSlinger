#ifndef SIGNALSLINGER_WATCHDOG_RECOVERY_H
#define SIGNALSLINGER_WATCHDOG_RECOVERY_H

#include "record_checksum.h"

enum WatchdogFlags : uint8_t { WATCHDOG_ARMED = 1, WATCHDOG_HOT = 2, WATCHDOG_ESTIMATED = 4, WATCHDOG_HALF_SECOND = 8 };
struct __attribute__((packed)) WatchdogStamp
{
	uint32_t epoch, start, finish;
	uint8_t days, day, flags, magic;
	uint16_t checksum;
};

// These are properties of the released BL0.13 binary, not an AVR ABI.
// It reduces the reset cause to POR/BOR in r15. Only ordinary fall-through
// leaves 1500 in r17:r16. Early R and the programming loop leave other values.
inline bool legacyStallHandoff(uint8_t flags, uint8_t button, uint8_t protocol,
                               uint8_t major, uint8_t minor, uint8_t powerFlags,
                               uint16_t elapsed, bool stalled)
{
	return !flags && !button && protocol == 1 && major == 0 && minor == 13 &&
	       !powerFlags && elapsed == 1500 && stalled;
}

inline WatchdogStamp makeWatchdogStamp(uint32_t now, uint16_t phase, uint32_t start,
                                      uint32_t finish, uint8_t days, uint8_t day, uint8_t flags)
{
	WatchdogStamp stamp = {};
	if(now <= MINIMUM_VALID_EPOCH || now > UINT32_MAX - 6U) return stamp;
	stamp.epoch = now;
	stamp.start = start;
	stamp.finish = finish;
	stamp.days = days;
	stamp.day = day;
	stamp.flags = flags | (phase >= 16384U ? WATCHDOG_HALF_SECOND : 0);
	stamp.magic = 0xD5;
	stamp.checksum = recordChecksum(stamp);
	return stamp;
}

inline bool validWatchdogStamp(const WatchdogStamp& stamp)
{
	return stamp.magic == 0xD5 && stamp.epoch > MINIMUM_VALID_EPOCH && stamp.epoch <= UINT32_MAX - 6U &&
	       stamp.checksum == recordChecksum(stamp);
}

// Direct start adds the nominal four-second watchdog interval. With BL0.13
// the additional 1.5-second wait makes six seconds the nearest whole second
// throughout the original RTC second. The RTC counts subsequent startup time.
inline uint32_t watchdogEpoch(const WatchdogStamp& stamp, bool legacy)
{
	return stamp.epoch + (legacy ? 6U : 4U + !!(stamp.flags & WATCHDOG_HALF_SECOND));
}

// After recovery the clock is an estimate. Require a fresh time sync before
// using a second estimate so successive resets cannot compound the error.
inline bool watchdogClockRecoverable(const WatchdogStamp& stamp)
{
	return validWatchdogStamp(stamp) && !(stamp.flags & WATCHDOG_ESTIMATED);
}

inline bool watchdogScheduleMatches(const WatchdogStamp& stamp, uint32_t start, uint32_t finish, uint8_t days)
{
	return watchdogClockRecoverable(stamp) && (stamp.flags & WATCHDOG_ARMED) &&
	       stamp.start == start && stamp.finish == finish && stamp.days == days &&
	       start > MINIMUM_VALID_EPOCH && finish > start && stamp.day < days;
}
#endif
