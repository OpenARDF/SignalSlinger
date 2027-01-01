/* Included after the session helpers in main.cpp. Only foreground code may
 * refresh the watchdog, write EEPROM or cycle transmitter power. */
#ifndef SIGNALSLINGER_RECOVERY_RUNTIME_H
#define SIGNALSLINGER_RECOVERY_RUNTIME_H

static void invalidateWatchdogStamp()
{
	ENTER_CRITICAL(disarm_watchdog_recovery);
	watchdog_bytes[offsetof(WatchdogStamp, magic)] = 0;
	watchdogProgress.clear();
	EXIT_CRITICAL(disarm_watchdog_recovery);
}

static WatchdogStamp consumeWatchdogStamp()
{
	WatchdogStamp saved;
	for(uint8_t i = 0; i < sizeof(saved); ++i)
		((uint8_t *)&saved)[i] = watchdog_bytes[i];
	invalidateWatchdogStamp();
	return saved;
}

static void startWatchdog()
{
	while(WDT.STATUS & WDT_SYNCBUSY_bm) {}
	ccp_write_io((void *)&WDT.CTRLA, WDT_PERIOD_4KCLK_gc);
	while(WDT.STATUS & WDT_SYNCBUSY_bm) {}
}

static void serviceWatchdog(bool standby)
{
	static time_t last_tick = 0;
	static uint8_t last_flags = 0xff;
	// A blocked TCB0 also prevents RTC service. The high-priority I2C timeout
	// tick alone is never sufficient evidence of progress.
	if(!standby && !g_key_timer_ran) return;
	ENTER_CRITICAL(watchdog_sample);
	time_t now = time(null);
	bool armed = g_device_enabled && !g_event_canceled_by_user && !g_isMaster &&
	             !g_cloningInProgress && !g_defer_cloned_event_start && !g_event_launched_by_user_action &&
	             !g_evteng_run_event_until_canceled && !manualTestInProgress() && !txCalibrationCarrierActive() &&
	             (g_evteng_event_enabled || g_foreground_start_event || g_thermal_start_pending ||
	              g_session.paused() || g_sleepType == SLEEP_UNTIL_START_TIME);
	uint8_t flags = (armed ? WATCHDOG_ARMED : 0) | (g_thermal_shutdown ? WATCHDOG_HOT : 0) |
	                (g_clock_estimated ? WATCHDOG_ESTIMATED : 0);
	uint16_t phase = RTC.CNT;
	time_t start = g_event_start_epoch, finish = g_event_finish_epoch;
	uint8_t days = g_days_to_run, day = g_schedule_day_index;
	g_key_timer_ran = false;
	EXIT_CRITICAL(watchdog_sample);
	const uint8_t commit = offsetof(WatchdogStamp, magic);
	if(now == last_tick && flags == last_flags && (watchdog_bytes[commit] || now <= MINIMUM_VALID_EPOCH)) return;
	last_tick = now;
	last_flags = flags;
	WatchdogStamp stamp = makeWatchdogStamp(now, phase, start, finish, days, day, flags);
	// Publish once per tick or authorization change. If interrupted, the
	// invalid marker prevents using a half-written timestamp after reset.
	ENTER_CRITICAL(publish_watchdog);
	invalidateWatchdogStamp();
	for(uint8_t i = 0; i < sizeof(stamp); ++i)
		if(i != commit) watchdog_bytes[i] = ((const uint8_t *)&stamp)[i];
	// A frozen timer cannot provide positive evidence. Standby leaves TCB2
	// stopped and falls back to a fresh sync if the watchdog fires.
	if(!standby) watchdogProgress.restart();
	refreshHardwareWatchdog();
	watchdog_bytes[commit] = stamp.magic;
	EXIT_CRITICAL(publish_watchdog);
}

static void serviceTransmitterFault()
{
	ENTER_CRITICAL(take_fault);
	bool key_fault = takeTxKeyFault();
	bool transfer_fault = takeSi5351TransferFault();
	EXIT_CRITICAL(take_fault);
	if(!key_fault)
	{
		if(transfer_fault) recordDetectedHardwareFault(HARDWARE_FAULT_I2C);
		return;
	}

	bool calibration = txCalibrationCarrierActive();
	LEDS.setRed(OFF);
	powerToTransmitter(OFF);
	recordDetectedHardwareFault(HARDWARE_FAULT_I2C);
	if(g_go_to_sleep_now || !g_device_enabled || getDisableTransmissions() ||
	   transmitterThermallyBlocked() || g_event_canceled_by_user || g_isMaster || g_cloningInProgress)
		return;

	// One restart per 30 seconds. Never recreate a manual test carrier,
	// calibration output or a transmission that has reached its finish.
	static time_t last_attempt = 0;
	time_t now = time(null);
	if(!calibration && g_evteng_event_enabled && g_evteng_event_commenced && !manualTestInProgress() &&
	   (g_evteng_run_event_until_canceled || now < atomic_read_time(&g_evteng_loaded_finish_epoch)) &&
	   (!last_attempt || (now - last_attempt >= 30)))
	{
		last_attempt = now;
		if(powerToTransmitter(ON) && txIsInitialized()) return;
	}
	cancelManualTransientState();
	g_foreground_enable_transmitter = false;
	g_foreground_start_event = false;
	suspendEvent(REASON_DEVICE_DISABLED);
}
#endif
