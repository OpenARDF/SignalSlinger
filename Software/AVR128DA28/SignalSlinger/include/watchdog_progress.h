#ifndef SIGNALSLINGER_WATCHDOG_PROGRESS_H
#define SIGNALSLINGER_WATCHDOG_PROGRESS_H

#include <stdint.h>

// TCB2 runs at 24 MHz / 2 / 24001, about 500 ticks per second. A stall
// lasting three seconds is unusual enough to mark before the four-second
// watchdog expires. This ISR must never feed the watchdog or touch EEPROM.
struct WatchdogProgress
{
	uint16_t remaining;
	uint16_t marker;

	void clear() volatile
	{
		remaining = 0;
		marker = 0;
	}

	void restart() volatile
	{
		marker = 0;
		remaining = 1500;
	}

	void tick() volatile
	{
		if(remaining && --remaining == 0) marker = 0xA73C;
	}

	bool stalled() const volatile
	{
		return remaining == 0 && marker == 0xA73C;
	}
};

// Shared between TCB2 and foreground. Publish or cancel with interrupts masked.
extern volatile WatchdogProgress watchdogProgress;
#endif
