/*
 *  MIT License
 *
 *  Copyright (c) 2026 DigitalConfections
 *
 *  Permission is hereby granted, free of charge, to any person obtaining a copy
 *  of this software and associated documentation files (the "Software"), to deal
 *  in the Software without restriction, including without limitation the rights
 *  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *  copies of the Software, and to permit persons to whom the Software is
 *  furnished to do so, subject to the following conditions:
 *
 *  The above copyright notice and this permission notice shall be included in all
 *  copies or substantial portions of the Software.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *  SOFTWARE.
 */

#include "serial_latency.h"
#include "atmel_start.h"
#include <avr/io.h>
#include <avr/interrupt.h>
#include <string.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include <avr/sleep.h>
#include <atomic.h>
#include <math.h>

#include "serialbus.h"
#include "transmitter.h"
#include "morse.h"
#include "adc.h"
#include "external_battery_feedback.h"
#include "util.h"
#include "eeprommanager.h"
#include "binio.h"
#include "leds.h"
#include "CircularStringBuff.h"
#include "globals.h"
#include "shared_state.h"
#include "thermal_shutdown.h"
#include "session_history.h"
#include "hardware_fault_history.h"
#include <avr/pgmspace.h>
#include "watchdog_progress.h"
#include "watchdog_recovery.h"
#include "rtc.h"
#include "rstctrl.h"

#include <cpuint.h>
#include <ccp.h>

/*
 * Main firmware orchestration for SignalSlinger.
 *
 * This module owns the top-level runtime state, interrupt handlers, event
 * engine coordination, user interaction flow, and serial command handling that
 * ties the rest of the firmware together.
 *
 * Lower-level hardware drivers and focused utility logic belong in their own
 * modules; this file is where those pieces are sequenced into device behavior.
 */

/***********************************************************************
 * Local Typedefs
 ************************************************************************/

// Do not accumulate error across successive resets without a clock sync.
static bool g_clock_estimated = false;
static volatile bool g_key_timer_ran = false;
// The application startup code leaves .noinit intact. The bootloader's
// .data and .bss must also stay below this region on both hardware targets.
static volatile uint8_t watchdog_bytes[sizeof(WatchdogStamp)] __attribute__((section(".noinit")));

volatile WatchdogProgress watchdogProgress __attribute__((section(".noinit")));

// Save the released bootloader's registers before .init4 copies .data using
// r16 and r17. The three stores fall through without changing any register.
extern "C" {
volatile uint8_t legacyEntry[3] __attribute__((section(".noinit"), used));
}
asm(".pushsection .init3,\"ax\",@progbits\n"
    "sts legacyEntry, r15\n"
    "sts legacyEntry+1, r16\n"
    "sts legacyEntry+2, r17\n"
    ".popsection\n");

// Only the published 2718-byte BL0.13 has been verified to preserve these
// registers. Refuse a differently compiled or unreadable boot section.
static bool legacyBootImageMatches()
{
	uint16_t crc = 0xffff;
	for(uint16_t i = 0; i < 2718; ++i)
		crc = checksumByte(crc, pgm_read_byte_near(i));
	return crc == 0x5ED9 && pgm_read_word_near(0x490) == 0x80F0 &&
	       pgm_read_word_near(0x4F4) == 0x7023 && pgm_read_word_near(0x4F6) == 0x2EF2;
}

static inline void refreshHardwareWatchdog()
{
	__asm__ __volatile__("wdr" ::: "memory");
}

/* Record what caused the device to wake or start running. */
typedef enum
{
	AWAKENED_INIT,
	POWER_UP_START,
	AWAKENED_BY_CLOCK,
	AWAKENED_BY_BUTTONPRESS,
	AWAKENED_BY_SERIAL_PORT
} Awakened_t;

/* Track missing hardware discovered during startup or runtime checks. */
typedef enum
{
	HARDWARE_OK,
	HARDWARE_NO_RTC = 0x01,
	HARDWARE_NO_SI5351 = 0x02
} HardwareError_t;

static bool evaluateThermalShutdownState(float processor_temperature, bool current_state);
static uint16_t adcConversionPeriodTicks(uint8_t channel_index);
static void updateTemperatureState(float temperature);
static void turnCoolingFanOffForSleep(void);
static float sampleTemperatureNow(void);
static bool resetProcessorTemperatureExtremesToCurrent(float *temperature_out);
static bool resetProcessorMaxEverTemperatureToCurrent(float *temperature_out);

/* Track the current step in the serial cloning/synchronization exchange. */
typedef enum
{
	SYNC_Searching_for_slave,
	SYNC_Waiting_for_FUN_A_reply,
	SYNC_Align_to_Second_Transition,
	SYNC_Waiting_for_CLK_T_reply,
	SYNC_Waiting_for_CLK_S_reply,
	SYNC_Waiting_for_CLK_F_reply,
	SYNC_Waiting_for_CLK_D_reply,
	SYNC_Waiting_for_ID_reply,
	SYNC_Waiting_for_ID_CodeSpeed_reply,
	SYNC_Waiting_for_Pattern_CodeSpeed_reply,
	SYNC_Waiting_for_EVT_reply,
	SYNC_Waiting_for_NoEvent_Freq_reply,
	SYNC_Waiting_for_Freq_Low_reply,
	SYNC_Waiting_for_Freq_Med_reply,
	SYNC_Waiting_for_Freq_Hi_reply,
	SYNC_Waiting_for_Freq_Beacon_reply,
	// 	SYNC_Waiting_for_PAT_A_reply,
	// 	SYNC_Waiting_for_PAT_B_reply,
	// 	SYNC_Waiting_for_PAT_C_reply,
	// 	SYNC_Waiting_for_FRE_A_reply,
	// 	SYNC_Waiting_for_FRE_B_reply,
	// 	SYNC_Waiting_for_FRE_C_reply,
	SYNC_Waiting_for_ACK
} SyncState_t;

/* Preserve the event window that should be restored after clone mode exits. */
typedef struct
{
	time_t event_start_epoch;
	time_t event_finish_epoch;
	uint8_t days_to_run;
} CloneTimingSnapshot_t;

#define PROGRAMMING_MESSAGE_TIMEOUT_PERIOD 3000
#define WAKE_AUTH_HOLD_TICKS 600
#define BOOTLOADER_WAKE_AUTH_CREDIT_TICKS 420
#define BUTTON_HOLD_PREVIEW_SAMPLE_TICKS 50
#define BUTTON_LONG_PRESS_SAMPLE_TICKS 200
#define STARTUP_SWITCH_SETTLE_SAMPLE_COUNT 12
#define STARTUP_SWITCH_SETTLE_DELAY_MS 5
#define SIGNALSLINGER_BOOT_HANDOFF_POWER_BUTTON_HELD 0x53U
#define SIGNALSLINGER_BOOT_APP_UPDATE_REQUEST 0xA5U
#define SIGNALSLINGER_BOOT_HANDOFF_INFO_MAGIC 0xB0U
#define SIGNALSLINGER_BOOT_HANDOFF_INFO_MAGIC_MASK 0xF0U
#define SIGNALSLINGER_BOOT_HANDOFF_INFO_PROTOCOL_MASK 0x0FU
#define SIGNALSLINGER_BOOT_HANDOFF_UNAVAILABLE 0xFFU

/***********************************************************************
 * Global Variables & String Constants
 *
 * Identify each global with a "g_" prefix
 * Whenever possible limit globals' scope to this file using "static"
 * Use "volatile" for globals shared between ISRs and foreground
 ************************************************************************/
#define TEMP_STRING_SIZE 50
static char g_tempStr[TEMP_STRING_SIZE + 1] = {'\0'};
static uint8_t g_bootloader_protocol = SIGNALSLINGER_BOOT_HANDOFF_UNAVAILABLE;
static uint8_t g_bootloader_version_major = SIGNALSLINGER_BOOT_HANDOFF_UNAVAILABLE;
static uint8_t g_bootloader_version_minor = SIGNALSLINGER_BOOT_HANDOFF_UNAVAILABLE;

volatile bool g_device_enabled = false;

static volatile bool g_foreground_start_event = false;
static volatile bool g_foreground_enable_transmitter = false;
static volatile int g_hardware_error = (int)HARDWARE_OK;
static volatile bool g_defer_cloned_event_start = false;

/* Variables related to the "Event Engine" which consists of two ISRs and the foreground working
together to handle event timing. Communication between ISRs and forground is most efficiently
handled using volatile global variables. */
static volatile int32_t g_evteng_on_the_air = 0;
static volatile int g_evteng_sendID_seconds_countdown = 0;
static volatile uint16_t g_evteng_code_throttle = 50;
static volatile uint16_t g_evteng_sleepshutdown_seconds = 300;
volatile uint8_t g_evteng_id_codespeed = EEPROM_ID_CODE_SPEED_DEFAULT;
volatile uint8_t g_evteng_pattern_codespeed = EEPROM_PATTERN_CODE_SPEED_DEFAULT;
volatile int16_t g_evteng_on_air_seconds = EEPROM_ON_AIR_TIME_DEFAULT;   /* amount of time to spend on the air */
volatile int16_t g_evteng_off_air_seconds = EEPROM_OFF_AIR_TIME_DEFAULT; /* amount of time to wait before returning to the air */

/**
 * Update the system clock, optionally re-zeroing the external RTC at the same time.
 *
 * The foreground uses this helper when a clock-setting operation must keep the
 * software time base and the hardware RTC aligned through one critical section.
 *
 * @param epoch New epoch value to install.
 * @param reset_rtc true to zero the RTC counter before updating system time.
 */
static inline void atomic_set_system_time(time_t epoch, bool reset_rtc)
{
	ENTER_CRITICAL(main_set_system_time);
	if(reset_rtc)
	{
		RTC_zero();
		g_clock_estimated = false;
	}
	set_system_time(epoch);
	EXIT_CRITICAL(main_set_system_time);
}
volatile int16_t g_evteng_intra_cycle_delay_time = EEPROM_INTRA_CYCLE_DELAY_TIME_DEFAULT; /* offset time into a repeating transmit cycle */
volatile int16_t g_evteng_ID_period_seconds = EEPROM_ID_TIME_INTERVAL_DEFAULT;            /* amount of time between ID/callsign transmissions */
volatile time_t g_event_start_epoch = EEPROM_START_TIME_DEFAULT;
volatile time_t g_evteng_loaded_start_epoch = 0;
volatile time_t g_event_finish_epoch = EEPROM_FINISH_TIME_DEFAULT;
volatile time_t g_evteng_loaded_finish_epoch = 0;
volatile bool g_evteng_event_enabled = EEPROM_EVENT_ENABLED_DEFAULT; /* indicates that the conditions for executing the event are set */
volatile bool g_evteng_event_commenced = false;
volatile bool g_evteng_sending_station_ID = false; /* Allows a small extension of transmissions to ensure the ID is fully sent */
static volatile bool g_evteng_run_event_until_canceled = false;
volatile bool g_evteng_initialize_event = false;

/* Various other functions handled in ISRs are most efficiently handled (with care) by volatile
globals. */
volatile float g_internal_voltage_low_threshold = EEPROM_INT_BATTERY_LOW_THRESHOLD_V;
volatile float g_internal_bat_voltage = 0.;
volatile bool g_internal_bat_detected = false;
volatile int8_t g_thermal_shutdown_threshold = EEPROM_THERMAL_SHUTDOWN_THRESHOLD_DEFAULT;
volatile bool g_thermal_shutdown_enabled = EEPROM_THERMAL_SHUTDOWN_ENABLED_DEFAULT;
volatile float g_external_voltage = 0.;
volatile float g_processor_temperature = MINIMUM_VALID_TEMP - 1.;
volatile float g_processor_min_temperature = MAXIMUM_VALID_TEMP + 1.;
volatile float g_processor_max_temperature = MINIMUM_VALID_TEMP - 1.;
volatile float g_processor_max_ever_temperature = EEPROM_PROCESSOR_MAX_EVER_TEMPERATURE_DEFAULT;
volatile bool g_restart_conversions = false;
volatile bool g_seconds_transition = false;
volatile bool g_muteAfterID = false; /* Inhibit any transmissions after the ID has been sent */
volatile uint32_t g_event_checksum = 0;
volatile uint8_t g_days_to_run = 1;
volatile uint8_t g_schedule_day_index = 0;
volatile Function_t g_function = Function_ARDF_TX;
volatile uint8_t g_foxoring_pattern_codespeed = EEPROM_FOXORING_PATTERN_CODESPEED_DEFAULT;
volatile uint16_t g_time_needed_for_ID = 0;
char g_messages_text[STATION_ID + 1][MAX_PATTERN_TEXT_LENGTH + 2];

static volatile bool g_go_to_sleep_now = false;
static volatile bool g_sleeping = false;
static volatile time_t g_time_to_wake_up = 0;
static volatile Awakened_t g_awakenedBy = POWER_UP_START;
static volatile SleepType g_sleepType = SLEEP_FOREVER;
static volatile uint8_t g_button_wake_prior_sleep_type = SLEEP_FOREVER;
static volatile bool g_button_wake_prior_event_enabled = false;
static volatile bool g_button_wake_prior_event_commenced = false;
static volatile time_t g_seconds_since_wakeup = 0;
static volatile bool g_foreground_check_for_long_wakeup_press = false;
static volatile bool g_ignore_sleep_button_wake_until_release = false;
static volatile bool g_device_wakeup_complete = false;
static volatile bool g_foreground_enable_serialbus = false;
static volatile bool g_charge_battery = false;
static volatile bool g_turn_on_fan = false;
static volatile bool g_foreground_report_settings = false;
static volatile uint16_t g_report_settings_countdown = 0;
static bool g_event_launched_by_user_action = false;
static bool g_start_event_after_keydown = false; /* Foreground-only: one-press keydown should launch a synced event afterward */

/* Foreground-only interaction helpers:
 * - g_consume_current_press_for_led_wake prevents the first press after LED timeout
 *   from being interpreted as a command.
 * - g_pending_led_revival requests that foreground restore LED indications.
 * - g_event_canceled_by_user latches cancellation of the current event window until
 *   the user explicitly restarts it or the schedule advances to a new window.
 */
static volatile bool g_consume_current_press_for_led_wake = false;
static volatile bool g_pending_led_revival = false;
static volatile bool g_event_canceled_by_user = false;
/* Calibration consumes the first debounced edge immediately so a press cannot
 * also become an event command, LED wake, multi-press, or long-hold action. */
static volatile bool g_consume_current_press_for_calibration_exit = false;
static volatile bool g_foreground_exit_calibration = false;
static volatile bool g_button_hold_preview_active = false;

/* Preserve the intent of the press even if a test expires or a scheduled start
 * arrives while the user is still holding the button. */
enum ButtonHoldIntent { BUTTON_HOLD_DEFAULT, BUTTON_HOLD_STOP_TEST, BUTTON_HOLD_SLEEP_SCHEDULE };
static volatile uint8_t g_button_hold_intent = BUTTON_HOLD_DEFAULT;
static volatile uint8_t g_long_button_hold_intent = BUTTON_HOLD_DEFAULT;

#define NUMBER_OF_POLLED_ADC_CHANNELS 3
#define ADC_CONVERSION_TIMEOUT_TICKS 10
static ADC_Active_Channel_t g_adcChannelOrder[NUMBER_OF_POLLED_ADC_CHANNELS] = {ADCInternalBatteryVoltage, ADCExternalBatteryVoltage, ADCTemperature};
// Use the normal temperature interval from startup. At 300 Hz the old
// 4000-tick delay could exhaust the ten-second freshness limit mid-slot.
static volatile uint16_t g_adcCountdownCount[NUMBER_OF_POLLED_ADC_CHANNELS] = {2000, 2000, TIMER2_0_5HZ};
static volatile uint16_t g_lastConversionResult[NUMBER_OF_POLLED_ADC_CHANNELS] = {0, 0, 0};
static ExternalBatteryFeedback g_external_battery_feedback;

/* Release only the awake measurement client, preserving charge/transmit demand.
 * Called with interrupts masked at sleep entry and by the ADC service ISR.
 */
static void cancelExternalBatteryFeedback(void)
{
	g_external_battery_feedback.reset();
	setExtBatLoadSwitch(OFF, BATTERY_MEASUREMENT);
}

static volatile bool g_thermal_shutdown = false;

volatile uint16_t g_foreground_handle_counted_presses = 0;
volatile uint16_t g_switch_presses_count = 0;
volatile bool g_long_button_press = false;
volatile uint16_t g_button_hold_countdown;

#define NUMBER_OF_TEST_FREQUENCIES (4)
uint8_t g_frequency_to_test = NUMBER_OF_TEST_FREQUENCIES;

static volatile uint16_t g_programming_countdown = 0;
static volatile uint16_t g_programming_msg_throttle = 0;
static volatile uint16_t g_send_clone_success_countdown = 0;
static SyncState_t g_programming_state = SYNC_Searching_for_slave;
static CloneTimingSnapshot_t g_clone_timing_snapshot = {0, 0, 1};
volatile bool g_cloningInProgress = false;

volatile Enunciation_t g_enunciator = LED_ONLY;
static volatile uint16_t g_key_down_countdown = 0;
static volatile bool g_foreground_reset_after_keydown = false;
static volatile uint16_t g_demo_event_countdown = 0;
static volatile bool g_foreground_reset_after_demo = false;

leds LEDS = leds();
CircularStringBuff g_text_buff(TEXT_BUFF_SIZE);

EepromManager g_ee_mgr;

volatile bool g_isMaster = false;
volatile uint16_t isMasterCountdownSeconds = 0;
Fox_t g_fox[EVENT_NUMBER_OF_EVENTS] = {FOX_1, SPRINT_S1, FOXORING_FOX1}; /* classic, sprint, foxoring */

Event_t g_event = EEPROM_EVENT_SETTING_DEFAULT;
Frequency_Hz g_frequency = EEPROM_FREQUENCY_DEFAULT;
Frequency_Hz g_frequency_low = EEPROM_FREQUENCY_LOW_DEFAULT;
Frequency_Hz g_frequency_med = EEPROM_FREQUENCY_MED_DEFAULT;
Frequency_Hz g_frequency_hi = EEPROM_FREQUENCY_HI_DEFAULT;
Frequency_Hz g_frequency_beacon = EEPROM_FREQUENCY_BEACON_DEFAULT;

int8_t g_utc_offset;
uint8_t g_unlockCode[UNLOCK_CODE_SIZE + 2];

volatile bool g_enable_manual_transmissions = true;
static volatile bool g_meshmode = false;

typedef enum
{
	FREQ_SOURCE_CURRENT,
	FREQ_SOURCE_LOW,
	FREQ_SOURCE_MED,
	FREQ_SOURCE_HIGH,
	FREQ_SOURCE_BEACON
} FrequencySource_t;

static const char *const g_fixed_fox_pattern_text[USE_CURRENT_FOX] =
    {
        "MO",
        "MOE",
        "MOI",
        "MOS",
        "MOH",
        "MO5",
        "S",
        "ME",
        "MI",
        "MS",
        "MH",
        "M5",
        "OE",
        "OI",
        "OS",
        "OH",
        "O5",
        NULL,
        NULL,
        NULL,
        NULL};

static const FrequencySource_t g_fox_frequency_source[USE_CURRENT_FOX] =
    {
        FREQ_SOURCE_BEACON,
        FREQ_SOURCE_LOW,
        FREQ_SOURCE_LOW,
        FREQ_SOURCE_LOW,
        FREQ_SOURCE_LOW,
        FREQ_SOURCE_LOW,
        FREQ_SOURCE_MED,
        FREQ_SOURCE_LOW,
        FREQ_SOURCE_LOW,
        FREQ_SOURCE_LOW,
        FREQ_SOURCE_LOW,
        FREQ_SOURCE_LOW,
        FREQ_SOURCE_HIGH,
        FREQ_SOURCE_HIGH,
        FREQ_SOURCE_HIGH,
        FREQ_SOURCE_HIGH,
        FREQ_SOURCE_HIGH,
        FREQ_SOURCE_LOW,
        FREQ_SOURCE_MED,
        FREQ_SOURCE_HIGH,
        FREQ_SOURCE_LOW};

static const char *const g_frequency_test_pattern_text[NUMBER_OF_TEST_FREQUENCIES] =
    {
        "< E<",
        "< EE<",
        "< EEE<",
        "< EEEE<"};

/***********************************************************************
 * Private Function Prototypes
 *
 * These functions are available only within this file
 ************************************************************************/
void handle_1sec_tasks(void);
bool loadedEventShouldBeEnabled(void);
void handleSerialBusMsgs(void);
uint16_t throttleValue(uint8_t speed);
bool activateEventEngineUsingCurrentSettings(time_t startTime, time_t finishTime);
bool launchLoadedEvent(void);
void reportSettings(void);
uint16_t timeNeededForID(void);
Frequency_Hz getFrequencySetting(void);
bool syncCurrentFrequencySetting(bool leaveClockOff);
bool refreshCurrentFrequencySetting(Frequency_Hz previousFrequency, bool leaveClockOff);
char *getCurrentPatternText(void);
int getPatternCodeSpeed(void);
int getFoxCodeSpeed(void);
Fox_t getFoxSetting(void);
void handleSerialCloning(void);
bool timeIsSet(void);
bool eventIsScheduledToRun(time_t *start_epoch, time_t *finish_epoch);
bool eventIsScheduledToRun(volatile time_t *start_epoch, volatile time_t *finish_epoch);
bool eventIsScheduledToRunNow(time_t start_epoch, time_t finish_epoch);
bool eventScheduledForTheFuture(time_t start_epoch, time_t finish_epoch);
bool noEventWillRun(void);
bool eventRunning(void);
void restoreStateAfterButtonWakeAuthorization(void);
static void restoreEventAfterWakeAuthorization(void);
static bool shouldRestoreTransmitterForSleepContext(SleepType sleepType);
static const char *hardwareBuildString(void);
static void sendFirmwareInfo(void);
static void recordDetectedHardwareFault(uint8_t code);
static void reportHardwareFaultHistory(void);
static inline void captureButtonWakeFromSleep(void);
static inline void clearPendingWakeInterruptFlags(void);
static inline void setWakeAuthorizationLedPinsOn(void);
static inline void bootloaderHandoffCaptureInfo(void);
static inline bool bootloaderHandoffReportedPowerButtonHeld(void);
static inline bool bootloaderHandoffInfoAvailable(void);
static inline bool coldStartLedFeedbackShouldStayOn(bool bootloader_power_button_held);
static inline uint16_t initialWakeAuthorizationTicks(bool bootloader_power_button_held);
static void serviceColdStartButtonDuringStartup(bool *button_held_closed);
static inline void setButtonHoldPreviewIndicator(bool active);
static void refreshProcessorMaxEverTemperature(void);
bool shouldPowerTransmitterAfterWake(void);
void configRedLEDforEvent(void);
bool switchIsClosed(void);
static inline bool rawSwitchIsClosed(void);
static bool switchIsClosedAtStartup(void);
static inline void configureSwitchInterruptForAwake(void);
static inline void configureSwitchInterruptForSleepWake(void);
bool allClocksSet(Settings_t location);
ConfigurationState_t clockConfigurationCheck(Settings_t location);
bool startEvent(void);
static bool foxUsesFastCodeSpeed(Event_t event, Fox_t fox);

/*******************************/
/* Hardcoded event support     */
/*******************************/
void suspendEvent(SessionReason reason = REASON_SETTINGS);
void startEventNow(bool configOverride);
void startSyncdEventNow(bool configOverride);
bool startEventUsingRTC(void);
void startTransmissionsNow(bool configOverride);
void setupForFox(Fox_t fox, EventAction_t action);
time_t validateTimeString(char *str, char *errMsg);
time_t validateTimeString(char *str, volatile time_t *epochVar, bool align5min, char *errMsh);
time_t validateTimeString(char *str, volatile time_t *epochVar, bool align5min, char *errMsg, const char *rawInput);
bool reportTimeTill(time_t from, time_t until, const char *prefix, const char *failMsg);
void reportConfigErrors(Settings_t location);
/*******************************/
/* End hardcoded event support */
/*******************************/

static void loadCurrentPatternMorse(bool *repeat, callerID_t caller);
static void loadStationIDMorse(bool *repeat, callerID_t caller);
static void refreshActiveAutomatedPattern(void);
static const char *completeTimeString_volatile(const char *partialString, volatile time_t *currentEpoch);
static bool parseClockHourMinuteOffset(const char *offsetString, uint16_t *hours, uint8_t *minutes, bool *hasMinutes);
static time_t alignEpochToNearestBoundary(time_t epoch, time_t boundary, time_t minimumEpoch);
static bool resolveClockOffsetToEpoch(const char *offsetString, time_t baseEpoch, const char *baseEpochError, bool suppressBaseEpochError, time_t hourBoundary, time_t minuteBoundary, time_t *resolvedEpoch, char *errMsg);
static void persistClockEpochValue(volatile time_t *loadedEpoch, volatile time_t *savedEpoch, time_t epoch, EE_var_t eeVar, void *eeValue);
static void acknowledgeClonedClockValue(const char *reply, time_t epoch);
static void clearCloneUiLatch(void);
static void reportUiDiagnostics(void);
static bool injectUiButtonPresses(const char *text);
static void finalizeLocalClockUpdate(void);
static void finalizeDisabledEventStartUpdate(void);
static bool eventFromSerialArg(char eventArg, Event_t *event);
static bool alignSavedClassicStartTimeIfNeeded(char *notice, size_t noticeSize);
static void persistFoxSettingForCurrentEvent(Fox_t fox);
static void persistFrequencyValue(EE_var_t eeVar, Frequency_Hz frequency);
static bool cancelManualTransientState(void);
static bool finishTimedEventIfExpired(time_t now);
static void captureCloneTimingSnapshot(void);
static void reinitializeEventEngine(void);
static void loadEventTimingForFox(Fox_t fox);
static void resumeLoadedEventAfterCloneExit(bool deferStartIfAlreadyRunning);
static bool reloadLoadedEventWindowFromSavedSettings(void);
static bool resyncLoadedEventWindowAfterClockSet(void);
static bool advanceLoadedEventWindowAfterCurrentDayCancel(void);
static inline void extendMasterModeTimeout(void);
static bool currentLoadedEventWindowCanceled(void);
static bool manualTestInProgress(void);
static uint8_t buttonHoldIntent(void);
static void cancelEventFromButton(void);
static bool handleScheduledButtonHold(void);
static void handleLongButtonPress(void);
static bool savedScheduleCanLimitManualRun(void);
static void configGreenLEDForCurrentState(bool internal_bat_error, float external_voltage);
#include "session_runtime.h"
#include "recovery_runtime.h"

// Never carry a stall indication through a deliberate reboot or update.
static void resetWithoutRecovery()
{
	DISABLE_INTERRUPTS();
	invalidateWatchdogStamp();
	RSTCTRL_reset();
}

#include "ui_bench.h"
static void reviveLedActivityForCurrentState(void);

/***********************************************************************
 * Interrupt Service Routines
 ************************************************************************/

/**
 * Advance one-second timekeeping and wake/sleep state.
 *
 * This ISR owns the coarse 1 Hz heartbeat. It updates system time,
 * nudges the event-engine on-air countdown toward zero, and either
 * runs foreground-safe once-per-second work or wakes the unit when a
 * sleep deadline has been reached.
 */
ISR(RTC_CNT_vect)
{
	SERIAL_LATENCY_SCOPE(LAT_RTC);
	uint8_t x = RTC.INTFLAGS;

	if(x & RTC_OVF_bm)
	{
		system_tick();

		if(g_evteng_on_the_air < 0)
		{
			g_evteng_on_the_air++;
		}
		else if(g_evteng_on_the_air > 0)
		{
			g_evteng_on_the_air--;
		}

		g_seconds_transition = true;
		if(g_temperature_fresh_seconds) --g_temperature_fresh_seconds;

		if(g_sleeping)
		{
			finishTimedEventIfExpired(time(null));
			if(g_sleepType != SLEEP_FOREVER)
			{
				time_t time_to_wake_up = atomic_read_time(&g_time_to_wake_up);
				if(g_sleepType == SLEEP_UNTIL_NEXT_XMSN)
				{
					if((g_evteng_on_the_air > -6) || (time_to_wake_up <= time(null))) /* Always wake up at least 5 seconds before showtime */
					{
						g_go_to_sleep_now = false;
						g_sleeping = false;
						g_awakenedBy = AWAKENED_BY_CLOCK;
					}
				}
				else if(g_sleepType == SLEEP_UNTIL_START_TIME)
				{
					if(time_to_wake_up <= time(null))
					{
						g_go_to_sleep_now = false;
						g_sleeping = false;
						g_awakenedBy = AWAKENED_BY_CLOCK;
					}
				}
			}
		}
		else
		{
			handle_1sec_tasks();
		}
	}

	if(x & RTC_OVF_bm) captureUiBenchTick();
	RTC.INTFLAGS = (RTC_OVF_bm | RTC_CMP_bm);
}

/**
 * Run high-rate event-engine and input-service work.
 *
 * This 300 Hz ISR handles Morse timing, pushbutton sampling, ADC
 * scheduling/completion, and other short-latency state updates that
 * would be too jitter-sensitive for the foreground loop.
 */
ISR(TCB0_INT_vect)
{
	SERIAL_LATENCY_SCOPE(LAT_TCB0);
	static uint8_t fiftyMS = 6;
	static bool on_air_finished = false;
	static bool transitionPrepped = false;
	static int idTimeout = 0;
	static bool id_timed_out = false;
	static uint16_t codeInc = 0;
	static bool muteAfterID = false; /* Inhibit any transmissions immediately after the ID has been sent */
	static bool key = false;

	if(g_evteng_initialize_event)
	{
		g_evteng_initialize_event = false;
		on_air_finished = false;
		transitionPrepped = false;
		idTimeout = 0;
		id_timed_out = false;
		codeInc = 0;
		muteAfterID = false;
		key = OFF;
		g_evteng_sending_station_ID = false;
	}

	uint8_t x = TCB0.INTFLAGS;
	g_key_timer_ran = true;

	if(x & TCB_CAPT_bm)
	{
		static bool conversionInProcess = false;
		static int8_t indexConversionInProcess = 0;
		static uint16_t adcConversionWaitTicks = 0;
		bool repeat, finished;
		static uint16_t switch_closures_count_period = 40;
		uint8_t holdSwitch = 0;
		static uint8_t buttonReleased = false;
		static uint8_t longPressEnabled = true;
		static uint16_t switch_closed_time = 0;
		static bool consumeHeldPreviewPress = false;
		static bool wakeAuthSwitchClosed = true;

		if(g_key_down_countdown)
		{
			g_key_down_countdown--;

			if(!g_key_down_countdown)
			{
				g_foreground_reset_after_keydown = true;
			}
		}

		if(g_button_hold_countdown)
		{
			g_button_hold_countdown--;
		}

		if(g_demo_event_countdown)
		{
			g_demo_event_countdown--;

			if(!g_demo_event_countdown)
			{
				g_foreground_reset_after_demo = true;
			}
		}

		if(g_report_settings_countdown)
		{
			g_report_settings_countdown--;

			if(!g_report_settings_countdown)
			{
				g_foreground_report_settings = true;
			}
		}

		/* Handle pushbutton press detection */

		if(g_device_wakeup_complete)
		{
			fiftyMS++;
			/* Sample the pushbutton once every 6 TCB0 periods (nominally 20 ms). */
			if(!(fiftyMS % 6))
			{
				holdSwitch = portDdebouncedVals() & (1 << SWITCH);
				debounce();
				uint8_t switchNow = portDdebouncedVals() & (1 << SWITCH);
				applyUiButtonSample(&holdSwitch, &switchNow);

				if(holdSwitch != switchNow) /* Change detected */
				{
					if(holdSwitch) /* Switch was open, so it must have just now closed */
					{
						if(txCalibrationCarrierActive())
						{
							g_consume_current_press_for_calibration_exit = true;
							g_foreground_exit_calibration = true;
							g_switch_presses_count = 0;
							buttonReleased = false;
							switch_closures_count_period = 0;
							switch_closed_time = 0;
							longPressEnabled = false;
							consumeHeldPreviewPress = false;
							setButtonHoldPreviewIndicator(false);
						}
						/* If the unit is awake but the LEDs have timed out, the first press only
						 * revives LED activity and must not be interpreted as a command. */
						else if(!g_sleeping && !LEDS.active())
						{
							g_button_hold_intent = buttonHoldIntent();
							g_consume_current_press_for_led_wake = true;
							g_pending_led_revival = true;
							g_switch_presses_count = 0;
							buttonReleased = false;
							switch_closures_count_period = 0;
							switch_closed_time = 0;
							longPressEnabled = false;
							consumeHeldPreviewPress = false;
							setButtonHoldPreviewIndicator(false);
						}
						else
						{
							g_button_hold_intent = buttonHoldIntent();
							g_switch_presses_count++;
							buttonReleased = false;
							switch_closures_count_period = 40;
							consumeHeldPreviewPress = false;
						}
					}
					else /* Switch is now open */
					{
						switch_closed_time = 0;
						buttonReleased = true;
						if(g_consume_current_press_for_calibration_exit)
						{
							g_consume_current_press_for_calibration_exit = false;
							longPressEnabled = true;
							g_switch_presses_count = 0;
							switch_closures_count_period = 0;
						}
						else if(consumeHeldPreviewPress)
						{
							setButtonHoldPreviewIndicator(false);
							consumeHeldPreviewPress = false;
							longPressEnabled = true;
							g_switch_presses_count = 0;
							switch_closures_count_period = 0;
						}
						else if(g_consume_current_press_for_led_wake)
						{
							g_consume_current_press_for_led_wake = false;
							longPressEnabled = true;
							g_switch_presses_count = 0;
							switch_closures_count_period = 0;
						}
						else
						{
							longPressEnabled = true;
						}
					}
				}
				else if(!holdSwitch) // && LEDS.active()) /* Switch closed, LEDs operating */
				{
					if(!g_consume_current_press_for_led_wake && !g_long_button_press && longPressEnabled)
					{
						if(++switch_closed_time >= BUTTON_LONG_PRESS_SAMPLE_TICKS)
						{
							setButtonHoldPreviewIndicator(false);
							consumeHeldPreviewPress = false;
							g_long_button_hold_intent = g_button_hold_intent;
							g_long_button_press = true;
							switch_closed_time = 0;
							g_switch_presses_count = 0;
							switch_closures_count_period = 0;
							longPressEnabled = false;
						}
						else if((switch_closed_time >= BUTTON_HOLD_PREVIEW_SAMPLE_TICKS) && !consumeHeldPreviewPress)
						{
							setButtonHoldPreviewIndicator(true);
							consumeHeldPreviewPress = true;
							g_switch_presses_count = 0;
							switch_closures_count_period = 0;
						}
					}
				}

				if(g_consume_current_press_for_led_wake)
				{
					g_switch_presses_count = 0;
				}
				else if(switch_closures_count_period) // Time to check if button presses have occurred
				{
					static uint8_t hold_switch_presses_count = 0;
					switch_closures_count_period--;

					if((g_switch_presses_count != 1) || buttonReleased) // Special case: the first press could be a long press if pushbutton is held long enough
					{
						if(!switch_closures_count_period) // Time's up - examine how many button presses were counted
						{
							if(g_switch_presses_count && (g_switch_presses_count <= MAXIMUM_NUM_OF_KEYPRESSES))
							{
								g_foreground_handle_counted_presses = g_switch_presses_count;
							}

							g_switch_presses_count = 0;
							hold_switch_presses_count = 0;
						}
						else if(g_switch_presses_count != hold_switch_presses_count) // New press detected - wait a while longer to see if there's another one
						{
							hold_switch_presses_count = g_switch_presses_count;
							switch_closures_count_period = 40;
						}
					}
				}
				else if(g_switch_presses_count == 1 && buttonReleased)
				{
					switch_closures_count_period = 40;
				}
				else if(g_switch_presses_count > MAXIMUM_NUM_OF_KEYPRESSES) // Too many button presses - ignore them entirely
				{
					g_switch_presses_count = 0;
				}
			}
		}
		else
		{
			if(g_foreground_check_for_long_wakeup_press)
			{
				/* Foreground can spend a while finishing wake-up or cold-start
				 * work before it reevaluates the hold-to-wake state. Keep the
				 * fast authorization blink aligned with the debounced switch
				 * during that window so releasing the button stops the blink
				 * promptly without changing whether the wake was already earned.
				 */
				debounce();
				bool switchClosed = !(portDdebouncedVals() & (1 << SWITCH));
				if(switchClosed != wakeAuthSwitchClosed)
				{
					wakeAuthSwitchClosed = switchClosed;
					LEDS.setWakeAuthorizationBlink(switchClosed);
				}
			}
			else
			{
				wakeAuthSwitchClosed = true;
			}

			clearUiButtonInjection();
			longPressEnabled = false;
			switch_closed_time = 0;
			g_switch_presses_count = 0;
			g_consume_current_press_for_led_wake = false;
			consumeHeldPreviewPress = false;
			setButtonHoldPreviewIndicator(false);
			//			switch_closures_count_period = 0;
			g_long_button_press = false;
		}

		if(g_programming_countdown > 0)
			g_programming_countdown--;
		if(g_programming_msg_throttle)
			g_programming_msg_throttle--;
		if(g_send_clone_success_countdown)
			g_send_clone_success_countdown--;

		if(idTimeout)
		{
			idTimeout--;

			if(!idTimeout)
			{
				id_timed_out = true;
			}
		}

		if(g_go_to_sleep_now)
		{
			/* A foreground shutdown request may spend a short time printing status
			 * before the later sleep-entry block deactivates the LEDs entirely.
			 * Keep the ISR from reasserting red LED/keying state during that tail.
			 */
			key = OFF;
			keyTransmitter(OFF);
			LEDS.setRed(OFF);
		}
		else if(g_evteng_event_enabled && g_evteng_event_commenced && !g_isMaster) /* Handle cycling transmissions */
		{
			if((g_evteng_on_the_air > 0) || (g_evteng_sending_station_ID && !id_timed_out) || (!g_evteng_off_air_seconds))
			{
				on_air_finished = true;

				transitionPrepped = false;

				/* Interrupt transmissions and send the ID under these conditions */
				if(!g_evteng_sending_station_ID && (!g_evteng_off_air_seconds || (g_evteng_on_the_air <= g_time_needed_for_ID)) && !g_evteng_sendID_seconds_countdown && g_time_needed_for_ID) /* Time to identify on the air */
				{
					g_evteng_code_throttle = throttleValue(g_evteng_id_codespeed);
					repeat = false;
					loadStationIDMorse(&repeat, CALLER_AUTOMATED_EVENT); /* Send only once */
					g_evteng_sending_station_ID = true;
					idTimeout = g_evteng_code_throttle << 2;
					id_timed_out = false;
					g_evteng_sendID_seconds_countdown = g_evteng_ID_period_seconds;
					codeInc = g_evteng_code_throttle;
				}

				if(codeInc)
				{
					codeInc--;

					if(!codeInc)
					{
						key = makeMorse(NULL, &repeat, &finished, CALLER_AUTOMATED_EVENT);

						if(!repeat && finished) /* ID has completed or timed out, so resume pattern */
						{
							g_evteng_code_throttle = throttleValue(getFoxCodeSpeed());
							repeat = true;
							loadCurrentPatternMorse(&repeat, CALLER_AUTOMATED_EVENT);
							muteAfterID = g_evteng_sending_station_ID && g_evteng_off_air_seconds;
							g_evteng_sending_station_ID = false;
							idTimeout = 0;
							id_timed_out = false;

							if(!g_evteng_off_air_seconds)
							{
								g_evteng_on_the_air = g_evteng_on_air_seconds;
							}
						}

						codeInc = g_evteng_code_throttle;
					}
				}
				else
				{
					codeInc = g_evteng_code_throttle;
				}

				if(muteAfterID)
				{
					key = OFF;
				}

				keyTransmitter(key);
				LEDS.setRed(key && !txKeyFaultPending());
			}
			else if(g_evteng_on_the_air < 0)
			{
				transitionPrepped = false;
			}
			else if(!g_evteng_on_the_air)
			{
				if(!transitionPrepped)
				{
					transitionPrepped = true;
					id_timed_out = false;

					if(on_air_finished)
					{
						on_air_finished = false;
						keyTransmitter(OFF);
						key = OFF;

						g_evteng_on_the_air = -g_evteng_off_air_seconds;
						/* Enable sleep during off-the-air periods */
						int32_t timeRemaining = SECONDS_24H; // Any  big number will do;
						time_t temp_time = time(null);

						if(timeIsSet() && !g_evteng_run_event_until_canceled)
						{
							time_t loaded_start_epoch;
							time_t loaded_finish_epoch;
							atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
							if((temp_time < loaded_finish_epoch) && (loaded_start_epoch != loaded_finish_epoch))
							{
								timeRemaining = timeDif(loaded_finish_epoch, temp_time);
							}
						}

						/* Don't sleep for the last cycle to ensure that the event doesn't end while
						 * the transmitter is sleeping - which can cause problems with loading the next event */
						if(timeRemaining > (g_evteng_off_air_seconds + g_evteng_on_air_seconds + 15))
						{
							//							if(timeIsSet() && (g_evteng_off_air_seconds > 15)) /* Don't bother to sleep if the off-air time is short or we don't know what time it is */
							if(g_evteng_off_air_seconds > 15) /* Don't bother to sleep if the off-air time is short */
							{
								time_t seconds_to_sleep = (time_t)(g_evteng_off_air_seconds - 10); // Wake up 10 seconds before it is time to transmit again
								g_time_to_wake_up = temp_time + seconds_to_sleep;                  // Set the time to wake up
								g_sleepType = SLEEP_UNTIL_NEXT_XMSN;
								g_go_to_sleep_now = true;
								g_evteng_sendID_seconds_countdown = MAX(0, g_evteng_ID_period_seconds - (int)seconds_to_sleep);
							}
						}

						muteAfterID = false;
						g_evteng_sending_station_ID = false;
						idTimeout = 0;
						id_timed_out = false;

						/* Resume normal pattern */
						g_evteng_code_throttle = throttleValue(getFoxCodeSpeed());
						repeat = true;
						loadCurrentPatternMorse(&repeat, CALLER_AUTOMATED_EVENT); /* Reset pattern to start */
						LEDS.setRed(OFF);
					}
					else /* Off-the-air period just finished, or the event just began while off the air */
					{
						g_evteng_on_the_air = g_evteng_on_air_seconds;
						g_evteng_code_throttle = throttleValue(getFoxCodeSpeed());
						repeat = true;
						loadCurrentPatternMorse(&repeat, CALLER_AUTOMATED_EVENT);
						codeInc = g_evteng_code_throttle;
					}
				}
			}
		}
		else if(g_enable_manual_transmissions) /* Handle single-character transmissions */
		{
			static bool charFinished = true;
			static bool idle = true;
			bool sendBuffEmpty = text_buff_empty_atomic();
			repeat = false;

			if(lastMorseCaller() != CALLER_MANUAL_TRANSMISSIONS)
			{
				text_buff_reset_atomic();
				sendBuffEmpty = true;
				charFinished = true;
				makeMorse((char *)"\0", &repeat, null, CALLER_MANUAL_TRANSMISSIONS);
			}

			if(sendBuffEmpty && charFinished)
			{
				if(!idle)
				{
					if(key)
					{
						key = OFF;
						keyTransmitter(OFF);
						LEDS.setRed(OFF);
					}

					codeInc = g_evteng_code_throttle;
					idle = true;
				}
			}
			else
			{
				idle = false;

				if(codeInc)
				{
					codeInc--;

					if(!codeInc)
					{
						key = makeMorse(null, &repeat, &charFinished, CALLER_MANUAL_TRANSMISSIONS);

						if(charFinished) /* Completed, send next char */
						{
							static char cc[2]; /* Must be static because makeMorse saves only a pointer to the character array */
							if(text_buff_try_get_atomic(&cc[0]))
							{
								g_evteng_code_throttle = throttleValue(getPatternCodeSpeed());
								cc[1] = '\0';
								makeMorse(cc, &repeat, null, CALLER_MANUAL_TRANSMISSIONS);
								key = makeMorse(null, &repeat, &charFinished, CALLER_MANUAL_TRANSMISSIONS);
							}
						}

						if(g_enunciator == LED_AND_RF)
							keyTransmitter(key);
						LEDS.setRed(key && !txKeyFaultPending());
						codeInc = g_evteng_code_throttle;
					}
				}
				else
				{
					if(g_enunciator == LED_AND_RF)
						keyTransmitter(key);
					LEDS.setRed(key && !txKeyFaultPending());
					codeInc = g_evteng_code_throttle;
				}
			}
		}

		bool priorProbe = g_external_battery_feedback.probeRequested();
		g_external_battery_feedback.tick(
		    g_device_wakeup_complete && !g_sleeping && !g_go_to_sleep_now,
		    LEDS.active(), g_enable_external_battery_control, externalBatteryPowerRequested());
		if(priorProbe != g_external_battery_feedback.probeRequested())
		{
			setExtBatLoadSwitch(g_external_battery_feedback.probeRequested(), BATTERY_MEASUREMENT);
		}

		/**
		 * Handle Periodic ADC Readings
		 * The following algorithm allows multiple ADC channel readings to be performed at different polling intervals. */
		if(!conversionInProcess || g_restart_conversions)
		{
			if(g_restart_conversions && conversionInProcess && indexConversionInProcess >= 0)
			{
				// Retry a conversion displaced by a foreground status read.
				g_adcCountdownCount[indexConversionInProcess] = 0;
			}
			/* Note: countdowns will pause while a conversion is in process. Conversions are so fast that this should not be an issue though. */
			indexConversionInProcess = -1;
			conversionInProcess = false;
			adcConversionWaitTicks = 0;
			g_restart_conversions = false;

			for(uint8_t i = 0; i < NUMBER_OF_POLLED_ADC_CHANNELS; i++)
			{
				if(g_adcChannelOrder[i] == ADCExternalBatteryVoltage)
				{
					// Reuse this scheduler and converter; never sample a disconnected supply.
					if(g_external_battery_feedback.sampleDue())
					{
						indexConversionInProcess = (int8_t)i;
						break;
					}
					continue;
				}

				if(g_adcCountdownCount[i])
				{
					g_adcCountdownCount[i]--;
				}

				if(g_adcCountdownCount[i] == 0)
				{
					indexConversionInProcess = (int8_t)i;
					break;
				}
			}

			if(indexConversionInProcess >= 0)
			{
				g_adcCountdownCount[indexConversionInProcess] = adcConversionPeriodTicks(indexConversionInProcess); /* reset the tick countdown */
				ADC0_setADCChannel(g_adcChannelOrder[indexConversionInProcess]);
				ADC0_startConversion();
				conversionInProcess = true;
				adcConversionWaitTicks = 0;
			}
		}
		else if(ADC0_conversionDone()) /* wait for conversion to complete */
		{
			uint16_t hold = ADC0_read();

			if(hold < 4090)
			{
				g_lastConversionResult[indexConversionInProcess] = hold;

				if(g_adcChannelOrder[indexConversionInProcess] == ADCInternalBatteryVoltage)
				{
					float val = (0.00725 * (float)g_lastConversionResult[indexConversionInProcess]) + 0.05;
					float delta = fabs(g_internal_bat_voltage - val);

					if(delta > .1)
					{
						g_internal_bat_voltage = val;
					}
					else
					{
						g_internal_bat_voltage = (20. * g_internal_bat_voltage + val) / 21.;
					}

					g_internal_bat_detected = (g_internal_bat_voltage > INT_BAT_PRESENT_VOLTAGE);
				}
				else if(g_adcChannelOrder[indexConversionInProcess] == ADCExternalBatteryVoltage)
				{
					if(g_external_battery_feedback.sampleDue() &&
					   (!g_enable_external_battery_control || getExtBatLSEnable()))
					{
						g_external_voltage = (0.00725 * (float)g_lastConversionResult[indexConversionInProcess]) + 0.05;
					}
				}
				else if(g_adcChannelOrder[indexConversionInProcess] == ADCTemperature)
				{
					float temp = temperatureCfromADC(hold);
					updateTemperatureState(temp);
				}
			}
			else if(g_adcChannelOrder[indexConversionInProcess] == ADCTemperature) g_temperature_fresh_seconds = 0;

			if(g_adcChannelOrder[indexConversionInProcess] == ADCExternalBatteryVoltage)
			{
				g_external_battery_feedback.complete();
				setExtBatLoadSwitch(OFF, BATTERY_MEASUREMENT);
			}

			conversionInProcess = false;
			adcConversionWaitTicks = 0;
		}
		else if(++adcConversionWaitTicks >= ADC_CONVERSION_TIMEOUT_TICKS)
		{
			if(indexConversionInProcess >= 0 && g_adcChannelOrder[indexConversionInProcess] == ADCTemperature) g_temperature_fresh_seconds = 0;
			if(indexConversionInProcess >= 0 && g_adcChannelOrder[indexConversionInProcess] == ADCExternalBatteryVoltage)
			{
				g_external_battery_feedback.complete();
				setExtBatLoadSwitch(OFF, BATTERY_MEASUREMENT);
			}
			/* A missed ADC completion must not wedge periodic temperature sampling. */
			if((indexConversionInProcess >= 0) && (indexConversionInProcess < NUMBER_OF_POLLED_ADC_CHANNELS))
			{
				g_adcCountdownCount[indexConversionInProcess] = 0;
			}
			conversionInProcess = false;
			adcConversionWaitTicks = 0;
			g_restart_conversions = true;
		}
	}

	TCB0.INTFLAGS = (TCB_CAPT_bm | TCB_OVF_bm); /* clear all interrupt flags */
}

/**
 * Handle pushbutton-driven wake and serialbus-enable requests.
 *
 * While asleep, the switch can wake the unit and restore the prior
 * sleep/event context. While awake, a press is treated as a request to
 * bring the serial interface back online.
 */
ISR(PORTD_PORT_vect)
{
	uint8_t x = VPORTD.INTFLAGS;

	if(x & (1 << SWITCH))
	{
		if(g_sleeping)
		{
			if(g_ignore_sleep_button_wake_until_release)
			{
				if(!rawSwitchIsClosed())
				{
					g_ignore_sleep_button_wake_until_release = false;
					configureSwitchInterruptForSleepWake();
				}
				else
				{
					g_ignore_sleep_button_wake_until_release = false;
					captureButtonWakeFromSleep();
				}
			}
			else if(rawSwitchIsClosed())
			{
				captureButtonWakeFromSleep();
			}
		}
		else if(!sb_enabled())
		{
			g_foreground_enable_serialbus = true;
			atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
		}
	}

	VPORTD.INTFLAGS = 0xFF; /* Clear all flags */
}

/**
 * Wake the unit when serial activity arrives during sleep.
 *
 * The RX pin interrupt is only armed while asleep. Once it fires, the
 * ISR disables the edge interrupt and lets the foreground re-enable the
 * serialbus stack after wake-up.
 */
ISR(PORTC_PORT_vect)
{
	uint8_t x = VPORTC.INTFLAGS;

	if(x & (1 << SERIAL_RX))
	{
		PORTC_pin_set_isc(SERIAL_RX, PORT_ISC_INTDISABLE_gc); // disable this interrupt

		if(g_sleeping)
		{
			g_go_to_sleep_now = false;
			g_sleeping = false;
			g_awakenedBy = AWAKENED_BY_SERIAL_PORT;
			g_foreground_enable_serialbus = true;
			atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
		}
	}

	VPORTC.INTFLAGS = 0xFF; /* Clear all flags */
}

/**
 * Initialize hardware, restore persisted settings, and run the
 * foreground control loop.
 *
 * Startup performs the one-time bring-up that is too bulky for the
 * ISRs, then the forever loop arbitrates sleep, charging, user
 * interaction, and event control.
 *
 * @return Never returns.
 */
int main(void)
{
	bool buttonHeldClosed = false;
	bool internal_bat_error = false;
	bool startup_should_behave_as_poweroff = false;
	bool bootloader_power_button_held = false;

	// BL0.13 clears all reset flags. RAM alone is never evidence of a WDT reset.
	uint8_t reset_flags = RSTCTRL_get_reset_cause();
	RSTCTRL_clear_reset_cause();
	bool stalled = watchdogProgress.stalled();
	WatchdogStamp previous = consumeWatchdogStamp();
	atmel_start_init();
	bootloaderHandoffCaptureInfo();
	bool legacy_stall = legacyStallHandoff(reset_flags, GPR.GPR0, g_bootloader_protocol,
	                                      g_bootloader_version_major, g_bootloader_version_minor,
	                                      legacyEntry[0], legacyEntry[1] | ((uint16_t)legacyEntry[2] << 8),
	                                      stalled) && legacyBootImageMatches();
	bool watchdog_reset = legacy_stall || (reset_flags == RSTCTRL_WDRF_bm && !bootloaderHandoffInfoAvailable());
	bool restore_clock = watchdog_reset && watchdogClockRecoverable(previous);
	bootloader_power_button_held = bootloaderHandoffReportedPowerButtonHeld();
	configureSwitchInterruptForAwake();
	serialbus_init(SB_BAUD, SERIALBUS_USART);
	LEDS.blink(LEDS_OFF, true);
	if(coldStartLedFeedbackShouldStayOn(bootloader_power_button_held))
	{
		setWakeAuthorizationLedPinsOn();
	}
	buttonHeldClosed = bootloader_power_button_held || switchIsClosedAtStartup();
	g_foreground_check_for_long_wakeup_press = buttonHeldClosed;

	/* Register the EEPROM-backed variables before reading persisted values. */
	g_ee_mgr.initializeEEPROMVars();

	g_ee_mgr.readNonVols();
	restoreSessionHistory();
	// Retain the five-degree clearing margin if the unit was cooling at reset.
	if(restore_clock && (previous.flags & WATCHDOG_HOT)) g_thermal_shutdown = true;
	sampleTemperatureNow();
	/* Rebuild the currently loaded event window from the saved settings. */
	reloadLoadedEventWindowFromSavedSettings();
	g_isMaster = false; /* Never start up as master */

	if(g_enable_external_battery_control)
		setExtBatLoadSwitch(ON, INITIALIZE_LS); // Enable external power

	if(g_frequency == EEPROM_FREQUENCY_DEFAULT)
	{
		g_frequency = getFrequencySetting();
		txSetFrequency(&g_frequency, true);
	}

	RTC_set_calibration(g_clock_calibration);
	// Start counting again before the 2.5 second settling delay and RTC test.
	if(restore_clock) atomic_set_system_time(watchdogEpoch(previous, legacy_stall), false);

	if(g_foreground_check_for_long_wakeup_press)
	{
		LEDS.init();
		LEDS.setWakeAuthorizationBlink(true);
		atomic_write_u16(&g_button_hold_countdown, initialWakeAuthorizationTicks(bootloader_power_button_held));
	}

	while(util_delay_ms(2500))
	{
		serviceColdStartButtonDuringStartup(&buttonHeldClosed);
	} /* Avoid possible race conditions with peripheral devices powering up */

	// Defer the recovery report until the oscillator has passed its test.
	if(!watchdog_reset) reportSettings();

	/* Check that the RTC is running */
	if(!restore_clock) atomic_set_system_time(YEAR_2000_EPOCH, false);
	time_t now = time(null);
	while((util_delay_ms(4500)) && (now == time(null)))
	{
		serviceColdStartButtonDuringStartup(&buttonHeldClosed);
	}

	if(now == time(null))
	{
		/* Keep the wake-authorization blink active through cold-start bring-up so
		 * its end still lines up with the eventual "* Awake" transition.
		 */
		if(coldStartLedFeedbackShouldStayOn(bootloader_power_button_held))
		{
			setWakeAuthorizationLedPinsOn();
		}
		else if((g_awakenedBy != POWER_UP_START) || !g_foreground_check_for_long_wakeup_press)
		{
			LEDS.blink(LEDS_GREEN_OFF); // Signal that the first attempt failed
			LEDS.blink(LEDS_RED_OFF);
		}
		while((util_delay_ms(3000)) && (now == time(null)))
		{
			serviceColdStartButtonDuringStartup(&buttonHeldClosed);
		}
	}

	// Watchdog startup reports the actual clock result after the RTC test.
	if(!watchdog_reset) sb_send_string(TEXT_RESET_OCCURRED_TXT);

	if(!g_device_enabled)
	{
		sb_send_string(TEXT_DEVICE_DISABLED_TXT);
	}

	if(now == time(null))
	{
		recordDetectedHardwareFault(HARDWARE_FAULT_RTC);
		restore_clock = false;
		atomic_set_system_time(YEAR_2000_EPOCH, false);
		RTC_init_backup();
	}

	g_clock_estimated = restore_clock;
	if(watchdog_reset)
	{
		recordDetectedHardwareFault(legacy_stall ? HARDWARE_FAULT_STALL : HARDWARE_FAULT_WATCHDOG);
		if(!restore_clock) sb_send_string((char *)"* Clock unset after restart. Sync before timed use.\n");
	}
	bool resume_schedule = restore_clock && watchdogScheduleMatches(previous, g_event_start_epoch,
	                                                              g_event_finish_epoch, g_days_to_run);
	if(resume_schedule) g_schedule_day_index = previous.day;

	// Intentional RF inhibition gives no evidence of a failed synthesizer.
	// A hot recovered schedule uses the normal cooling path below.
	if(restore_clock) sampleTemperatureNow();
	if(!transmitterThermallyBlocked() && !getDisableTransmissions())
	{
		for(uint8_t attempt = 0; attempt < 6 && !txIsInitialized(); ++attempt)
			powerToTransmitter(ON);
		if(!txIsInitialized()) recordDetectedHardwareFault(HARDWARE_FAULT_TRANSMITTER);
	}

	g_evteng_run_event_until_canceled = false;
	// Re-evaluate the window after startup. Never relaunch a manual run,
	// canceled window, expired day or settings changed since the checkpoint.
	if(restore_clock)
	{
		reloadLoadedEventWindowFromSavedSettings();
		g_event_canceled_by_user = !resume_schedule;
	}
	if(watchdog_reset) reportSettings();
	g_foreground_start_event = g_device_enabled && (!watchdog_reset || resume_schedule) &&
	                           loadedEventShouldBeEnabled();

	atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);

	/* Disable automatic ADC readings so startup can take synchronized voltage
	 * samples before the periodic conversion loop resumes.
	 */
	TCB0.INTCTRL = 0; /* Capture or Timeout: disable interrupts */
	TCB0.CTRLA = 0;   /* Disable timer */
	/* The external battery control load switch is initialized to ON, so we don't need to set it here */
	float internal_bat_voltage_startup = readVoltage(ADCInternalBatteryVoltage);
	float external_voltage_startup = readVoltage(ADCExternalBatteryVoltage);
	atomic_write_float(&g_internal_bat_voltage, internal_bat_voltage_startup);
	atomic_write_float(&g_external_voltage, external_voltage_startup);
	float internal_voltage_low_threshold_startup = atomic_read_float(&g_internal_voltage_low_threshold);

	g_internal_bat_detected = (internal_bat_voltage_startup > INT_BAT_PRESENT_VOLTAGE);

	if(g_internal_bat_detected && (internal_bat_voltage_startup < internal_voltage_low_threshold_startup) && (g_enable_external_battery_control > 0)) // An internal battery is present & not fully charged & charging from an external battery is enabled
	{
		g_charge_battery = true;
		setExtBatLoadSwitch(ON, INTERNAL_BATTERY_CHARGING);
	}

	g_restart_conversions = true;
	TIMERB_init();
	powerToTransmitter(OFF);

	/* Cold-start authorization should begin only after startup bring-up has
	 * completed. Re-arm the wake-auth blink and restart its countdown here so
	 * "fast blink stopped" means the unit is actually ready to stay awake when
	 * the button is released.
	 */
	if(g_awakenedBy == POWER_UP_START)
	{
		if(coldStartLedFeedbackShouldStayOn(bootloader_power_button_held))
		{
			setWakeAuthorizationLedPinsOn();
		}
		g_foreground_check_for_long_wakeup_press = g_foreground_check_for_long_wakeup_press || switchIsClosedAtStartup();
		if(g_foreground_check_for_long_wakeup_press)
		{
			LEDS.init();
			LEDS.setWakeAuthorizationBlink(true);
			uint16_t countdown = atomic_read_u16(&g_button_hold_countdown);
			uint16_t startup_countdown = initialWakeAuthorizationTicks(bootloader_power_button_held);
			if(countdown > startup_countdown)
			{
				atomic_write_u16(&g_button_hold_countdown, startup_countdown);
			}
		}
	}

	/* A cold start with no valid clock should fall back to the "power off"
	 * behavior once startup bring-up has completed, but only after the final
	 * startup switch sample has had a chance to recognize a held power button.
	 */
	startup_should_behave_as_poweroff = (g_awakenedBy == POWER_UP_START) && !g_foreground_check_for_long_wakeup_press && !timeIsSet();

	if(startup_should_behave_as_poweroff)
	{
		suspendEvent();
		g_go_to_sleep_now = true;
	}
	else if(restore_clock && !g_foreground_check_for_long_wakeup_press)
	{
		// A retained clock bypasses standby and its normal UART wake path.
		// Discard partial startup input before accepting complete commands.
		serialbus_set_rx_accepting_input(true);
	}

	// The startup RTC test and cold-start delays can exceed a watchdog period.
	startWatchdog();
	while(1)
	{
		serviceWatchdog(false);
		serviceTransmitterFault();
		flushSessionHistory();
		noteSessionStarted();
		refreshProcessorMaxEverTemperature();

		if(g_foreground_enable_serialbus)
		{
			g_foreground_enable_serialbus = false;
			if(!sb_enabled())
			{
				serialbus_init(SB_BAUD, SERIALBUS_USART);
				serialbus_set_rx_accepting_input(true);
			}
		}

		if(g_foreground_check_for_long_wakeup_press)
		{
			bool countdown_complete = !atomic_read_u16(&g_button_hold_countdown);
			bool button_wake_authorization_earned =
			    (g_awakenedBy == AWAKENED_BY_BUTTONPRESS) && countdown_complete;

			/* Once the authorization countdown has completed, treat the wake as
			 * successful even if the user releases the button before foreground
			 * reaches this branch again for button-wake resumes. During initial
			 * power-up, still require the button to be held at the moment we
			 * actually transition into the awake state.
			 */
			buttonHeldClosed = switchIsClosed();

			if(button_wake_authorization_earned ||
			   ((g_awakenedBy == POWER_UP_START) && countdown_complete && buttonHeldClosed)) /* Pushbutton held down long enough; power up */
			{
				g_long_button_press = false;
				g_foreground_check_for_long_wakeup_press = false;
				g_go_to_sleep_now = false;
				LEDS.setWakeAuthorizationBlink(false);

				/* Reassert the main power latch at the exact moment the wake-auth
				 * blink ends so releasing the pushbutton immediately afterward is
				 * guaranteed to leave the unit powered.
				 */
				PORTA_set_pin_dir(POWER_ENABLE, PORT_DIR_OUT);
				PORTA_set_pin_level(POWER_ENABLE, HIGH);

				if(g_enable_external_battery_control)
				{
					/* Restore only the charging client here. Any transmitter-side
					 * need is restored separately by the wake power-state logic so
					 * the shared auxiliary switch cannot remain latched on by a
					 * stale initialization request.
					 */
					setExtBatLoadSwitch(g_charge_battery, INTERNAL_BATTERY_CHARGING);
				}

				restoreEventAfterWakeAuthorization();

				atomic_write_u16(&g_demo_event_countdown, 0);
				g_foreground_reset_after_demo = false;
				atomic_write_u16(&g_key_down_countdown, 0);
				g_foreground_reset_after_keydown = false;
				serialbus_set_rx_accepting_input(true);

				reviveLedActivityForCurrentState();
				if(!g_meshmode)
				{
					sb_send_NewLine();
					sb_send_string(TEXT_NOT_SLEEPING_TXT);
				}

				if(!g_device_enabled)
				{
					sb_send_string(TEXT_DEVICE_DISABLED_TXT);
				}
#ifdef TEST_MODE_SOFTWARE
				sb_send_string(TEXT_TEST_SOFTWARE_NOTICE_TXT);
#endif

				if(!g_meshmode)
					sb_send_NewPrompt();
			}
			else if(!buttonHeldClosed) /* Pushbutton not held; go back to sleep */
			{
				g_go_to_sleep_now = true;
				g_foreground_check_for_long_wakeup_press = false;
				atomic_write_u16(&g_foreground_handle_counted_presses, 0);
				LEDS.setWakeAuthorizationBlink(false);
				LEDS.blink(LEDS_OFF);
			}
			else /* Spin your wheels waiting for above condition to test true */
			{
				LEDS.setWakeAuthorizationBlink(true);
			}
		}
		else
		{
			float internal_bat_voltage = atomic_read_float(&g_internal_bat_voltage);
			float external_voltage = atomic_read_float(&g_external_voltage);
			float internal_voltage_low_threshold = atomic_read_float(&g_internal_voltage_low_threshold);
			time_t seconds_since_wakeup = atomic_read_time(&g_seconds_since_wakeup);

			/* Decide whether the internal battery should be charged from the
			 * external source, if one is present.
			 */
			if((internal_bat_voltage > INT_BAT_PRESENT_VOLTAGE) && (external_voltage > EXT_BAT_CHARGE_SUPPORT_THRESH_LOW))
			{
				if(internal_bat_voltage < internal_voltage_low_threshold) // An adequate external voltage is present and an internal battery is present & not fully charged
				{
					g_charge_battery = true;
				}
				else if(internal_bat_voltage > INT_BAT_CHARGE_THRES_HIGH)
				{
					g_charge_battery = false;
				}
			}
			else
			{
				g_charge_battery = false;
			}

			if(g_enable_external_battery_control)
			{
				if(seconds_since_wakeup > 10)
				{
					setExtBatLoadSwitch(g_charge_battery, INTERNAL_BATTERY_CHARGING);
				}
			}

			handleThermalSession();
			if(g_thermal_shutdown) // Extremely high temperature detected
			{
#ifdef HW_TARGET_3_5
				setCoolingFanLSEnable(ON); // should already be on
#else
				if(!g_enable_external_battery_control && !getExtBatLSEnable())
				{
					setExtBatLoadSwitch(ON, INITIALIZE_LS);
				}
#endif
				/* The thermal latch clears only after a valid, cool measurement.
				 * handleThermalSession records each pause once and preserves its finish. */
			}
			else
			{
#ifdef HW_TARGET_3_5
				/* Newer hardware has a dedicated fan-control output that is independent of
				 * the auxiliary external-battery switch. */
				if(g_turn_on_fan)
				{
					setCoolingFanLSEnable(ON);
				}
				else
				{
					setCoolingFanLSEnable(OFF);
				}
#else
				/* Legacy hardware reuses the shared auxiliary switch as fan drive whenever
				 * external-battery control is disabled at runtime. */
				if(!g_enable_external_battery_control && g_turn_on_fan)
				{
					if(!getExtBatLSEnable())
					{
						setExtBatLoadSwitch(ON, INITIALIZE_LS);
					}
				}
				else if(!g_enable_external_battery_control)
				{
					if(getExtBatLSEnable())
					{
						setExtBatLoadSwitch(OFF, INITIALIZE_LS);
					}
				}
#endif
			}

			/* Handle transitions into and out of standby sleep. */
			if(g_go_to_sleep_now && !g_cloningInProgress && !sessionCooling() && !g_thermal_start_pending)
			{
				bool enterSleep = true;

				if(g_sleepType == SLEEP_AFTER_EVENT)
				{
					if(g_evteng_event_enabled)
					{
						enterSleep = false;
						g_go_to_sleep_now = false;
						atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300); // check again later
					}
				}

				if(enterSleep)
				{
					flushSessionHistory();
					if((g_sleepType == SLEEP_FOREVER) || (g_sleepType == SLEEP_POWER_OFF_OVERRIDE))
					{
						time_t loaded_start_epoch;
						time_t loaded_finish_epoch;
						atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
						if(eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch)) /* Never sleep forever if an event is scheduled to start in the future */
						{
							g_sleepType = SLEEP_UNTIL_START_TIME;
						}
						else
						{
							atomic_write_time(&g_time_to_wake_up, FOREVER_EPOCH);

							if(!timeIsSet())
							{
								if(!g_meshmode)
								{
									sb_send_NewLine();
									sb_send_string(TEXT_POWER_OFF);
									while((util_delay_ms(2000)) && serialbusTxInProgress())
										;
									while(util_delay_ms(200))
										; // Let serial xmsn finish before power off
								}

								if(!g_charge_battery)
								{
									PORTA_set_pin_level(POWER_ENABLE, LOW); /* No need to preserve current time, so power off - but if charging, keep power switch on to measure internal battery level */
								}
							}
							else if(!g_meshmode)
							{
								sb_send_NewLine();
								sb_send_string(TEXT_SLEEPING_TXT);
								while((util_delay_ms(2000)) && serialbusTxInProgress())
									;
								while(util_delay_ms(200))
									; // Let serial xmsn finish before sleep
							}
						}
					}

					if(!g_meshmode)
					{
						util_delay_ms(0);

						if(g_sleepType == SLEEP_UNTIL_START_TIME)
						{
							sb_send_NewLine();
							sb_send_string(TEXT_SLEEPING_UNTIL_START_TXT);
						}
						else if(g_sleepType == SLEEP_UNTIL_NEXT_XMSN)
						{
							sb_send_NewLine();
							sb_send_string(TEXT_SLEEPING_UNTIL_NEXT_XMSN);
						}

						while(util_delay_ms(300) && serialbusTxInProgress())
							; // Let serial  finish
						while(util_delay_ms(200))
							;
					}

					/* Sleeping until a scheduled start should leave the loaded event
					 * window intact so the wake-up path can resume normal scheduling.
					 */
					if((g_sleepType == SLEEP_UNTIL_START_TIME) || (g_sleepType == SLEEP_POWER_OFF_OVERRIDE))
					{
						g_evteng_run_event_until_canceled = false;
						g_evteng_event_commenced = false;
						g_foreground_start_event = false;

						time_t loaded_start_epoch;
						time_t loaded_finish_epoch;
						time_t saved_start_epoch;
						time_t saved_finish_epoch;
						atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
						atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &saved_start_epoch, &saved_finish_epoch);
						if(loaded_start_epoch < MINIMUM_VALID_EPOCH) // should never be true
						{
							atomic_write_time(&g_evteng_loaded_start_epoch, saved_start_epoch);
						}

						if(loaded_finish_epoch < MINIMUM_VALID_EPOCH) // should never be true
						{
							atomic_write_time(&g_evteng_loaded_finish_epoch, saved_finish_epoch);
						}
					}

					if(g_sleepType == SLEEP_POWER_OFF_OVERRIDE)
					{
						g_sleepType = SLEEP_FOREVER;
					}

					turnCoolingFanOffForSleep();
					powerToTransmitter(OFF);
					atomic_write_u16(&g_demo_event_countdown, 0);
					g_foreground_reset_after_demo = false;
					atomic_write_u16(&g_key_down_countdown, 0);
					g_foreground_reset_after_keydown = false;

					DISABLE_INTERRUPTS();
					cancelExternalBatteryFeedback();
					LEDS.deactivate();
					serialbus_disable();
					system_sleep_config();
					clearUiButtonInjection();
					g_ignore_sleep_button_wake_until_release = rawSwitchIsClosed();
					configureSwitchInterruptForSleepWake();
					clearPendingWakeInterruptFlags();
					SLPCTRL_set_sleep_mode(SLPCTRL_SMODE_STDBY_gc);
					g_sleeping = true;
					g_awakenedBy = AWAKENED_INIT;
					ENABLE_INTERRUPTS();

					/* Standby sleep happens inside this loop until an ISR clears the
					 * foreground sleep request and records the wake source.
					 */

					while(g_go_to_sleep_now)
					{
						// The RTC wakes foreground once per second even in standby.
						serviceWatchdog(true);
						flushSessionHistory();
						if((g_sleepType == SLEEP_FOREVER) || (g_sleepType == SLEEP_UNTIL_START_TIME))
						{
							volatile time_t now = time(null);
							static volatile time_t hold_now = 0;

							/* Long sleeps periodically wake just enough to refresh battery
							 * measurements and charging decisions.
							 */
							if(timeDif(now, hold_now) > 90)
							{
								hold_now = now;
								system_charging_config();
								float internal_bat_voltage = readVoltage(ADCInternalBatteryVoltage); // Throw out first result following sleep
								float external_voltage = readVoltage(ADCExternalBatteryVoltage);
								atomic_write_float(&g_internal_bat_voltage, internal_bat_voltage);
								atomic_write_float(&g_external_voltage, external_voltage);
								float internal_voltage_low_threshold = atomic_read_float(&g_internal_voltage_low_threshold);
								system_sleep_config();
								setExtBatLoadSwitch(RE_APPLY_LS_STATE); // Undo any charging configuration changes to the LS setting

								if(g_enable_external_battery_control) // Control of an external battery is enabled
								{
									if(internal_bat_voltage > INT_BAT_PRESENT_VOLTAGE) // An internal battery is present
									{
										if(internal_bat_voltage < internal_voltage_low_threshold) // An external voltage is present and an internal battery is present & not fully charged
										{
											g_charge_battery = true;
										}
										else if(internal_bat_voltage >= INT_BAT_CHARGE_THRES_HIGH)
										{
											g_charge_battery = false;

											if(now < MINIMUM_VALID_EPOCH)
											{
												PORTA_set_pin_level(POWER_ENABLE, LOW); /* No need to preserve current time, so power off */
											}
										}
									}
								}
								else
								{
									g_charge_battery = false;

									if(now < MINIMUM_VALID_EPOCH)
									{
										PORTA_set_pin_level(POWER_ENABLE, LOW); /* No need to preserve current time, so power off */
									}
								}
							}
						}

						if(g_enable_external_battery_control)
							setExtBatLoadSwitch(g_charge_battery, INTERNAL_BATTERY_CHARGING);

						set_sleep_mode(SLEEP_MODE_STANDBY);
						//					set_sleep_mode(SLEEP_MODE_PWR_DOWN);
						DISABLE_INTERRUPTS();
						configureSwitchInterruptForSleepWake();
						clearPendingWakeInterruptFlags();
						sleep_enable();
						ENABLE_INTERRUPTS();
						sleep_cpu(); /* Sleep occurs here */
						sleep_disable();
					}

					if(g_awakenedBy == AWAKENED_BY_BUTTONPRESS)
					{
						setWakeAuthorizationLedPinsOn();
					}

					CLKCTRL_init();
					/* Re-run the normal startup helpers after standby wake so the
					 * peripheral drivers and GPIO configuration are back in the
					 * awake-state configuration expected by the foreground loop.
					 * Keep the RTC running in-place so standby wake does not
					 * re-phase the 1 Hz tick and introduce accumulated clock slip.
					 */
					g_sleeping = false;
					atomic_write_time(&g_seconds_since_wakeup, 0);
					g_temperature_fresh_seconds = 0;
					system_resume_from_standby();
					sampleTemperatureNow();
					g_restart_conversions = true;
					configureSwitchInterruptForAwake();
					if(!sb_enabled())
						serialbus_init(SB_BAUD, SERIALBUS_USART);

					if(g_enable_external_battery_control)
						setExtBatLoadSwitch(g_charge_battery, INTERNAL_BATTERY_CHARGING);

					if(g_awakenedBy == AWAKENED_BY_BUTTONPRESS)
					{
						g_device_wakeup_complete = false;                // Set the flag to ignore key presses other than an initial long press
						g_foreground_check_for_long_wakeup_press = true; // Set the flag to check for an initial long keypress before waking up the device
						LEDS.init();
						LEDS.setWakeAuthorizationBlink(true);
						buttonHeldClosed = true;
						while(util_delay_ms(2000))
							;
					}

					atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);

					/* A button wake must earn authorization again before the unit is
					 * allowed to remain fully awake.
					 */
					if(g_awakenedBy == AWAKENED_BY_BUTTONPRESS)
					{
						atomic_write_u16(&g_button_hold_countdown, WAKE_AUTH_HOLD_TICKS);
						atomic_write_u16(&g_foreground_handle_counted_presses, 0);

						if((g_button_wake_prior_sleep_type == SLEEP_UNTIL_START_TIME) || (g_button_wake_prior_sleep_type == SLEEP_UNTIL_NEXT_XMSN)) /* User woke up the transmitter early, before transmissions were to start */
						{
							g_foreground_start_event = false;
							if(g_button_wake_prior_sleep_type == SLEEP_UNTIL_START_TIME)
							{
								g_evteng_event_commenced = false;
							}
						}
					}
					/* Serial-port wake resumes the user interface immediately without
					 * the long-hold authorization step used for button wakes.
					 */
					else if(g_awakenedBy == AWAKENED_BY_SERIAL_PORT)
					{
						LEDS.init();
						atomic_max_u16(&g_evteng_sleepshutdown_seconds, 300U);
						if(!g_cloningInProgress && !g_meshmode)
						{
							configRedLEDforEvent();
							LEDS.blink(LEDS_GREEN_ON_CONSTANT);
							atomic_write_u16(&g_report_settings_countdown, 100);
						}
					}
					/* Clock wake resumes the pending event window or transitions into
					 * the event's active phase, depending on the prior sleep mode.
					 */
					else
					{
						if(g_sleepType == SLEEP_UNTIL_NEXT_XMSN)
						{
							g_sleepType = SLEEP_AFTER_EVENT;
						}
						else
						{
							if(!currentLoadedEventWindowCanceled())
							{
								g_foreground_start_event = true;
							}
						}
					}
					if(g_awakenedBy != AWAKENED_BY_BUTTONPRESS)
					{
						serialbus_set_rx_accepting_input(true);
					}

					/* Restore the transmitter power state that matches the logical
					 * wake state we just transitioned into.
					 */
					bool should_power_tx = shouldPowerTransmitterAfterWake();
					if(!powerToTransmitter(should_power_tx))
					{
						if(should_power_tx)
						{
							sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
						}
					}
				}
			}
			else
			{
				g_device_wakeup_complete = true; // Set the flag to accept user key presses
			}

			if(g_pending_led_revival)
			{
				g_pending_led_revival = false;
				reviveLedActivityForCurrentState();
				atomic_max_u16(&g_evteng_sleepshutdown_seconds, 300U);
			}

			if(g_foreground_exit_calibration)
			{
				g_foreground_exit_calibration = false;
				atomic_write_u16(&g_foreground_handle_counted_presses, 0);
				g_long_button_press = false;
				if(txCalibrationCarrierActive())
				{
					if(txExitCalibrationCarrier())
						sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
					else
						sb_send_string((char *)"* RF calibration carrier exited by button\n");
				}
			}

			uint16_t counted_presses = atomic_exchange_u16(&g_foreground_handle_counted_presses, 0);
			if(counted_presses)
			{
				bool release_deferred_clone_start = false;
				if(atomic_read_u16(&g_send_clone_success_countdown) || g_cloningInProgress)
				{
					release_deferred_clone_start = atomic_read_u16(&g_send_clone_success_countdown) && g_defer_cloned_event_start;
					atomic_write_u16(&g_send_clone_success_countdown, 0);
					g_cloningInProgress = false;
					atomic_write_u16(&g_programming_msg_throttle, 0);
					resumeLoadedEventAfterCloneExit(false);
					counted_presses = 0; /* Throw out any keypresses that occurred while cloning or sending cloning success pattern */
				}

				if(release_deferred_clone_start)
				{
					g_defer_cloned_event_start = false;
					g_foreground_start_event = true;
				}

				if(g_isMaster)
				{
					if(counted_presses == 5)
					{
						if(atomic_read_u16(&g_key_down_countdown))
						{
							atomic_write_u16(&g_key_down_countdown, 0);
							LEDS.setRed(OFF);
							keyTransmitter(OFF);
							powerToTransmitter(OFF);
						}

						if(atomic_read_u16(&g_demo_event_countdown))
						{
							atomic_write_u16(&g_demo_event_countdown, 0);
							LEDS.setRed(OFF);
							keyTransmitter(OFF);
							powerToTransmitter(OFF);
						}

						atomic_write_u16(&isMasterCountdownSeconds, 0);
						sb_send_NewPrompt();
						g_isMaster = false;
						atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300); /* Resume normal slave sleep timeout */
						g_evteng_event_commenced = false;
						g_defer_cloned_event_start = false;
						g_foreground_start_event = loadedEventShouldBeEnabled();
						g_cloningInProgress = false;
						atomic_write_u16(&g_programming_countdown, 0);
						atomic_write_u16(&g_programming_msg_throttle, 0);
						atomic_write_u16(&g_send_clone_success_countdown, 0);
						LEDS.init();
						text_buff_reset_atomic();
					}
					else if(counted_presses == 9) // Perform software reset
					{
						resetWithoutRecovery();
					}
				}
				else // not Master
				{
					if(counted_presses == 1)
					{
						if(!g_cloningInProgress && g_device_enabled)
						{
							if(g_event_canceled_by_user)
							{
								startEvent();
							}
							else if(getFoxSetting() == FREQUENCY_TEST_BEACON)
							{
								atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
								if(!txIsInitialized())
								{
									if(!powerToTransmitter(g_device_enabled))
									{
										sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
									}
								}

								g_evteng_code_throttle = throttleValue(getFoxCodeSpeed());

								if(++g_frequency_to_test >= NUMBER_OF_TEST_FREQUENCIES)
									g_frequency_to_test = 0;

								if(g_frequency_to_test == 0)
								{
									txSetFrequency(&g_frequency_low, true);
								}
								else if(g_frequency_to_test == 1)
								{
									txSetFrequency(&g_frequency_med, true);
								}
								else if(g_frequency_to_test == 2)
								{
									txSetFrequency(&g_frequency_hi, true);
								}
								else if(g_frequency_to_test == 3)
								{
									txSetFrequency(&g_frequency_beacon, true);
								}

								setupForFox(USE_CURRENT_FOX, START_TRANSMISSIONS_NOW);
							}
							else
							{
								time_t loaded_start_epoch;
								time_t loaded_finish_epoch;
								bool current_window_running;
								bool future_window_only;

								g_start_event_after_keydown = false;
								atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
								current_window_running = eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch);
								future_window_only = eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch);

								if(current_window_running)
								{
									bool had_demo_countdown = atomic_read_u16(&g_demo_event_countdown);
									bool had_keydown_countdown = atomic_read_u16(&g_key_down_countdown);
									suspendEvent();

									if(had_demo_countdown)
									{
										atomic_write_u16(&g_demo_event_countdown, 0);
										g_foreground_reset_after_demo = false;
									}

									if(had_keydown_countdown)
									{
										atomic_write_u16(&g_key_down_countdown, 0);
										g_foreground_reset_after_keydown = false;
										g_event_launched_by_user_action = false;
										LEDS.init();
										startEventUsingRTC();
									}
									else if(had_demo_countdown)
									{
										g_event_launched_by_user_action = false;
										LEDS.init();
										startEventUsingRTC();
									}
									else
									{
#ifdef TEST_MODE_SOFTWARE
										atomic_write_u16(&g_key_down_countdown, 36000); // 120 seconds
#else
										atomic_write_u16(&g_key_down_countdown, 9000); // 30 seconds
#endif
										g_event_launched_by_user_action = false;
										if(syncCurrentFrequencySetting(true))
										{
											sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
										}
										if(!powerToTransmitter(g_device_enabled))
										{
											sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
										}
										LEDS.init();
										LEDS.setRed(ON);
										keyTransmitter(ON);
										g_evteng_event_enabled = false;
										g_evteng_run_event_until_canceled = true;
									}

									atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
								}
								else if(future_window_only)
								{
									/* Implement special behavior if an event is scheduled to commence in the future: have a single button press toggle between
									 * transmitting and slow blinking. But, in either case, the transmitter should eventually go to sleep and awaken at the
									 * appointed time for the future event */
									uint8_t inc = 0;
									if(atomic_read_u16(&g_key_down_countdown))
									{
										atomic_write_u16(&g_key_down_countdown, 0);
										g_foreground_reset_after_keydown = false;
										inc = 1;
									}

									if(atomic_read_u16(&g_demo_event_countdown))
									{
										atomic_write_u16(&g_demo_event_countdown, 0);
										g_foreground_reset_after_demo = false;
										inc = 2;
									}

									switch(inc)
									{
										case 0: /* 30 second keydown */
										{
											suspendEvent();
#ifdef TEST_MODE_SOFTWARE
											atomic_write_u16(&g_key_down_countdown, 36000); // 120 seconds
#else
											atomic_write_u16(&g_key_down_countdown, 9000); // 30 seconds
#endif
											if(syncCurrentFrequencySetting(true))
											{
												sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
											}
											if(!powerToTransmitter(g_device_enabled))
											{
												sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
											}
											LEDS.init();
											LEDS.setRed(ON);
											keyTransmitter(ON);
											g_evteng_event_enabled = false; // Keydown is not controlled by the Event Engine
											g_evteng_run_event_until_canceled = true;
											g_start_event_after_keydown = true;
										}
										break;

										case 1: /* 30 second demo transmission */
										{
											suspendEvent();

											if(g_evteng_on_air_seconds < 30)
											{
												atomic_write_u16(&g_demo_event_countdown, g_evteng_on_air_seconds * 300); // transmit seconds
											}
											else
											{
												atomic_write_u16(&g_demo_event_countdown, 9000); // 30 seconds
											}

											if(syncCurrentFrequencySetting(true))
											{
												sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
											}
											if(!powerToTransmitter(g_device_enabled))
											{
												sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
											}

											LEDS.init();
											startTransmissionsNow(true);
										}
										break;

										default: //	case 2: Start the event normally
										{
											startEvent();
										}
										break;
									}

									atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300); // Sleep after 5 minutes
								}
								else // No event scheduled for the future (one might be in progress, or none is scheduled at all)
								{
									suspendEvent();

									if(atomic_read_u16(&g_demo_event_countdown))
									{
										atomic_write_u16(&g_demo_event_countdown, 0);
										g_foreground_reset_after_demo = false;
										// Restore the currently relevant saved event window.
										reloadLoadedEventWindowFromSavedSettings();
									}

									if(atomic_read_u16(&g_key_down_countdown))
									{
										atomic_write_u16(&g_key_down_countdown, 0); // Cancel countdown
										g_foreground_reset_after_keydown = false;
										g_event_launched_by_user_action = true;
										LEDS.init();
#ifndef TEST_MODE_SOFTWARE
										startSyncdEventNow(true); // Immediately start the event (sync to the clock if possible)
#endif
									}
									else
									{
#ifdef TEST_MODE_SOFTWARE
										atomic_write_u16(&g_key_down_countdown, 36000); // 120 seconds
#else
										atomic_write_u16(&g_key_down_countdown, 9000); // 30 seconds
#endif
										g_start_event_after_keydown = true;
										if(syncCurrentFrequencySetting(true))
										{
											sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
										}
										if(!powerToTransmitter(g_device_enabled))
										{
											sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
										}
										LEDS.init();
										LEDS.setRed(ON);
										keyTransmitter(ON);
										g_evteng_event_enabled = false;
										g_evteng_run_event_until_canceled = true;
									}
								}
							}
						}
					}
					else if(counted_presses == 3)
					{
						cancelEventFromButton();
					}
					else if(counted_presses == 5)
					{
						bool had_transient_state = g_start_event_after_keydown || atomic_read_u16(&g_key_down_countdown) || atomic_read_u16(&g_demo_event_countdown) || g_foreground_reset_after_keydown || g_foreground_reset_after_demo;
						if(had_transient_state)
						{
							cancelManualTransientState();
							suspendEvent();
						}

						invalidateWatchdogStamp();
						g_isMaster = true;
						g_evteng_event_commenced = false;
						atomic_write_u16(&isMasterCountdownSeconds, 600);       /* Remain Master for 10 minutes */
						atomic_write_u16(&g_evteng_sleepshutdown_seconds, 720); /* Never sleep while master; slave timeout starts after master ends */

						g_cloningInProgress = false;
						atomic_write_u16(&g_programming_countdown, 0);
						atomic_write_u16(&g_send_clone_success_countdown, 0);
						LEDS.init();
						text_buff_reset_atomic();
					}
					else if(counted_presses == 7)
					{
						if(!g_device_enabled)
						{
							g_device_enabled = true;
							g_ee_mgr.updateEEPROMVar(Device_Enabled, (void *)&g_device_enabled);
							time_t now = time(null);
							now++;
							while(now >= time(null))
								;
							resetWithoutRecovery();
						}
					}
				}
			}

			if(g_foreground_start_event) // This flag instructs the foreground to "launch" the event by first configuring the interrupt settings based on user-set event settings
			{
				g_foreground_start_event = false;

				if(!g_isMaster)
				{
					// Here, we have the foreground loop launch whatever event is already loaded into the Event Engine

					g_evteng_run_event_until_canceled = false;   // Foreground auto-start is only used for scheduled event launches
					setupForFox(USE_CURRENT_FOX, START_NOTHING); // Refresh fox-specific timing before launching a loaded event
					reinitializeEventEngine();

					LEDS.init();
					if(!launchLoadedEvent())
					{
						sb_send_string((char *)"* Err: event not launched\n");
					}

					LEDS.init();
					atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
				}
			}

			if(g_foreground_enable_transmitter) // This flag to the foreground allows the transmitter to be turned on using I2C by interrupts
			{
				g_foreground_enable_transmitter = false;
				if(!powerToTransmitter(g_device_enabled))
				{
					sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
				}
			}

			if(g_foreground_report_settings)
			{
				g_foreground_report_settings = false;
				reportSettings();
				sb_send_NewLine();
				sb_send_NewPrompt();
			}

			if(g_isMaster)
			{
				handleSerialCloning();

				if(text_buff_empty_atomic())
				{
					if(!atomic_read_u16(&g_key_down_countdown) && !atomic_read_u16(&g_demo_event_countdown))
					{
						if(atomic_read_u16(&g_send_clone_success_countdown))
						{
							LEDS.sendCode((char *)"X ");
						}
						else
						{
							LEDS.sendCode((char *)"M ");
						}
					}
				}
				else /* Make sure the text buffer is being emptied */
				{
					g_enable_manual_transmissions = true; /* There is only one consumer of g_text_buff so it is always OK to enable manual transmissions */
				}

				if(!atomic_read_u16(&isMasterCountdownSeconds))
				{
					g_isMaster = false;
					atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300); /* Ensure sleep occurs */
					atomic_write_u16(&g_send_clone_success_countdown, 0);
					g_foreground_start_event = loadedEventShouldBeEnabled(); /* Start any event stored in EEPROM */
					LEDS.init();
				}
			}
			else
			{
				handleSerialBusMsgs();

				if(g_defer_cloned_event_start && !g_cloningInProgress && !atomic_read_u16(&g_send_clone_success_countdown) && !g_foreground_start_event)
				{
					resumeLoadedEventAfterCloneExit(false);
				}

				if(g_cloningInProgress && !atomic_read_u16(&g_programming_countdown)) // Cloning timed out
				{
					g_cloningInProgress = false;
					resumeLoadedEventAfterCloneExit(false);
				}

				if(text_buff_empty_atomic())
				{
					time_t seconds_since_wakeup = atomic_read_time(&g_seconds_since_wakeup);
					if((seconds_since_wakeup < 60) && (g_hardware_error & ((int)HARDWARE_NO_RTC | (int)HARDWARE_NO_SI5351)))
					{
						if(g_hardware_error & ((int)HARDWARE_NO_RTC))
						{
							LEDS.sendCode((char *)"5CLK");
						}

						if(g_hardware_error & ((int)HARDWARE_NO_SI5351))
						{
							LEDS.sendCode((char *)"5XMT");
						}
					}
					else if(!g_device_enabled)
					{
						LEDS.blink(LEDS_RED_THEN_GREEN_BLINK_SLOW, true);
					}
					else if(g_cloningInProgress || atomic_read_u16(&g_key_down_countdown))
					{
						LEDS.blink(LEDS_RED_ON_CONSTANT, true);
					}
					else if(g_foreground_start_event)
					{
						time_t loaded_start_epoch;
						time_t loaded_finish_epoch;
						atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);

						if(eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch))
						{
							LEDS.blink(LEDS_RED_OFF);
						}
						else if(eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch))
						{
							LEDS.blink(LEDS_RED_BLINK_SLOW);
						}
						else
						{
							LEDS.blink(LEDS_RED_BLINK_FAST);
						}
					}
					else if(!g_evteng_event_commenced)
					{
						if(atomic_read_u16(&g_send_clone_success_countdown))
						{
							LEDS.sendCode((char *)"X ");
						}
						else
						{
							time_t loaded_start_epoch;
							time_t loaded_finish_epoch;
							bool active_event_window;
							atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
							active_event_window = eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch) &&
							                      (g_evteng_event_enabled || g_foreground_start_event || (g_sleepType == SLEEP_AFTER_EVENT) || (g_sleepType == SLEEP_UNTIL_NEXT_XMSN));

							if(active_event_window)
							{
								LEDS.blink(LEDS_RED_OFF);
							}
							else if(noEventWillRun()) /* No event is running now, nor will one run in the future */
							{
								LEDS.blink(LEDS_RED_BLINK_FAST);
							}
							else if(eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch) ||
							        eventIsScheduledToRun(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch)) /* An event is scheduled to run in the future = OK */
							{
								LEDS.blink(LEDS_RED_BLINK_SLOW);
							}
							else /* Should not reach here, but if we do, it is an error */
							{
								LEDS.blink(LEDS_RED_BLINK_FAST);
							}
						}
					}
				}
				else /* Make sure the text buffer is being emptied */
				{
					g_enable_manual_transmissions = true; /* There is only one consumer of g_text_buff so it is always OK to enable manual transmissions */
				}
			}

			if(g_device_enabled)
			{
				float internal_bat_voltage = atomic_read_float(&g_internal_bat_voltage);
				float internal_voltage_low_threshold = atomic_read_float(&g_internal_voltage_low_threshold);
				float external_voltage = atomic_read_float(&g_external_voltage);
				internal_bat_error = (g_internal_bat_detected && (internal_bat_voltage <= internal_voltage_low_threshold));

				configGreenLEDForCurrentState(internal_bat_error, external_voltage);
			}
			else
			{
				LEDS.blink(LEDS_RED_THEN_GREEN_BLINK_SLOW, true);
			}

			if(g_long_button_press) /* Shut things down and go to sleep or power off */
			{
				handleLongButtonPress();
			}
		}

		if(g_foreground_reset_after_demo)
		{
			noteSessionStopped(REASON_TIMEOUT);
			atomic_write_u16(&g_demo_event_countdown, 0);
			g_foreground_reset_after_demo = false;

			suspendEvent();

			if(g_event_canceled_by_user)
			{
				/* Do not let a stale demo timeout resurrect an event the user canceled. */
			}
			else if(eventIsScheduledToRun(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch))
			{
				g_event_launched_by_user_action = false;
				startEventUsingRTC();
			}
			else
			{
				g_sleepType = SLEEP_FOREVER;
				startEventNow(true); // Immediately start the event
			}
		}

		if(g_foreground_reset_after_keydown)
		{
			noteSessionStopped(REASON_TIMEOUT);
			bool should_resume_scheduled_event = eventIsScheduledToRun(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch);

			atomic_write_u16(&g_key_down_countdown, 0);
			g_foreground_reset_after_keydown = false;

			suspendEvent();

			g_frequency_to_test = NUMBER_OF_TEST_FREQUENCIES;
			if(g_event_canceled_by_user)
			{
				g_start_event_after_keydown = false;
			}

#ifndef TEST_MODE_SOFTWARE
			if(!g_event_canceled_by_user && should_resume_scheduled_event)
			{
				g_event_launched_by_user_action = false;
				startEventUsingRTC();
			}
			else if(!g_event_canceled_by_user && g_start_event_after_keydown) // indicates that a keypress was used to initiate the keydown when no event was scheduled
			{
				g_sleepType = SLEEP_FOREVER;
				startSyncdEventNow(true); // Immediately start the event, synchronized to the clock if possible
			}
#endif

			g_start_event_after_keydown = false;
		}
	}
}

/***********************************************************************
 * Support Functions
 ************************************************************************/

/* Event engine state and scheduling helpers. */

/**
 * Clear any temporary manual-start or demo state and report whether a start was pending.
 *
 * This helper resets transient foreground-only launch state that should not
 * survive a clock change, clone exit, or similar control-flow reset.
 *
 * @return true if a one-shot start-after-keydown request had been pending.
 */
static bool cancelManualTransientState(void)
{
	bool pending_start_after_keydown = g_start_event_after_keydown;
	bool had_transient_state = pending_start_after_keydown || atomic_read_u16(&g_key_down_countdown) || g_foreground_reset_after_keydown || atomic_read_u16(&g_demo_event_countdown) || g_foreground_reset_after_demo;

	if(had_transient_state)
	{
		atomic_write_u16(&g_key_down_countdown, 0);
		atomic_write_u16(&g_demo_event_countdown, 0);
		g_foreground_reset_after_keydown = false;
		g_foreground_reset_after_demo = false;
		g_start_event_after_keydown = false;
		g_frequency_to_test = NUMBER_OF_TEST_FREQUENCIES;
	}

	return pending_start_after_keydown;
}

/**
 * Snapshot the event window that should be restored when serial cloning exits.
 *
 * The snapshot normally mirrors the saved event window, but if a shifted loaded
 * window is already active it preserves that currently relevant day instead.
 */
static void captureCloneTimingSnapshot(void)
{
	time_t saved_start_epoch;
	time_t saved_finish_epoch;
	time_t loaded_start_epoch;
	time_t loaded_finish_epoch;
	uint8_t total_days = g_days_to_run;
	uint8_t completed_days = g_schedule_day_index;
	uint8_t days_remaining = (completed_days < total_days) ? (total_days - completed_days) : 1;

	atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &saved_start_epoch, &saved_finish_epoch);
	atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);

	g_clone_timing_snapshot.event_start_epoch = saved_start_epoch;
	g_clone_timing_snapshot.event_finish_epoch = saved_finish_epoch;
	g_clone_timing_snapshot.days_to_run = total_days ? total_days : 1;

	bool loaded_window_is_active = eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch) || eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch);
	bool loaded_window_differs_from_saved = (loaded_start_epoch != saved_start_epoch) || (loaded_finish_epoch != saved_finish_epoch);

	if(loaded_window_is_active && loaded_window_differs_from_saved)
	{
		g_clone_timing_snapshot.event_start_epoch = loaded_start_epoch;
		g_clone_timing_snapshot.event_finish_epoch = loaded_finish_epoch;
		g_clone_timing_snapshot.days_to_run = days_remaining ? days_remaining : 1;
	}
}

/**
 * Ask the event engine to rebuild its internal state from the current globals.
 *
 * The helper sets the foreground-to-ISR initialization flag, then waits until
 * the event engine clears it after rebuilding its runtime state.
 */
static void reinitializeEventEngine(void)
{
	g_evteng_initialize_event = true;
	util_delay_ms(0);
	while(util_delay_ms(17) && g_evteng_initialize_event)
		; // Wait for event engine to initialize
}

/**
 * Load event timing parameters that correspond to the selected fox or beacon role.
 *
 * The chosen fox determines the intra-cycle offset and the on-air/off-air/ID
 * cadence that the event engine should use for the current event family.
 *
 * @param fox Fox or beacon role whose timing profile should be applied. Passing
 *            USE_CURRENT_FOX causes the current event selection to be used.
 */
static void loadEventTimingForFox(Fox_t fox)
{
	bool delayNotSet = true;

	if(fox == USE_CURRENT_FOX)
	{
		fox = getFoxSetting();
	}

	switch(fox)
	{
		case FOX_1:
		{
			delayNotSet = false;
			g_evteng_intra_cycle_delay_time = 0;
		}
		case FOX_2:
		{
			if(delayNotSet)
			{
				delayNotSet = false;
				g_evteng_intra_cycle_delay_time = 60;
			}
		}
		case FOX_3:
		{
			if(delayNotSet)
			{
				delayNotSet = false;
				g_evteng_intra_cycle_delay_time = 120;
			}
		}
		case FOX_4:
		{
			if(delayNotSet)
			{
				delayNotSet = false;
				g_evteng_intra_cycle_delay_time = 180;
			}
		}
		case FOX_5:
		{
			if(delayNotSet)
			{
				g_evteng_intra_cycle_delay_time = 240;
			}

			g_evteng_ID_period_seconds = 60;
			atomic_write_int(&g_evteng_sendID_seconds_countdown, g_evteng_ID_period_seconds);
			g_evteng_on_air_seconds = 60;
			g_evteng_off_air_seconds = 240;
		}
		break;

		case SPRINT_S1:
		{
			if(delayNotSet)
			{
				delayNotSet = false;
				g_evteng_intra_cycle_delay_time = 0;
			}
		}
		case SPRINT_S2:
		{
			if(delayNotSet)
			{
				delayNotSet = false;
				g_evteng_intra_cycle_delay_time = 12;
			}
		}
		case SPRINT_S3:
		{
			if(delayNotSet)
			{
				delayNotSet = false;
				g_evteng_intra_cycle_delay_time = 24;
			}
		}
		case SPRINT_S4:
		{
			if(delayNotSet)
			{
				delayNotSet = false;
				g_evteng_intra_cycle_delay_time = 36;
			}
		}
		case SPRINT_S5:
		{
			if(delayNotSet)
			{
				g_evteng_intra_cycle_delay_time = 48;
			}

			g_evteng_ID_period_seconds = 600;
			atomic_write_int(&g_evteng_sendID_seconds_countdown, 600);
			g_evteng_on_air_seconds = 12;
			g_evteng_off_air_seconds = 48;
		}
		break;

		case SPRINT_F1:
		{
			delayNotSet = false;
			g_evteng_intra_cycle_delay_time = 0;
		}
		case SPRINT_F2:
		{
			if(delayNotSet)
			{
				delayNotSet = false;
				g_evteng_intra_cycle_delay_time = 12;
			}
		}
		case SPRINT_F3:
		{
			if(delayNotSet)
			{
				delayNotSet = false;
				g_evteng_intra_cycle_delay_time = 24;
			}
		}
		case SPRINT_F4:
		{
			if(delayNotSet)
			{
				delayNotSet = false;
				g_evteng_intra_cycle_delay_time = 36;
			}
		}
		case SPRINT_F5:
		{
			if(delayNotSet)
			{
				g_evteng_intra_cycle_delay_time = 48;
			}

			g_evteng_ID_period_seconds = 600;
			atomic_write_int(&g_evteng_sendID_seconds_countdown, g_evteng_ID_period_seconds);
			g_evteng_on_air_seconds = 12;
			g_evteng_off_air_seconds = 48;
		}
		break;

#if SUPPORT_TEMP_AND_VOLTAGE_REPORTING
		case REPORT_BATTERY:
		{
			g_evteng_intra_cycle_delay_time = 0;
		}
		break;
#endif // SUPPORT_TEMP_AND_VOLTAGE_REPORTING

		case FOXORING_FOX1:
		case FOXORING_FOX2:
		case FOXORING_FOX3:
		{
			g_evteng_intra_cycle_delay_time = 0;
			g_evteng_ID_period_seconds = 600;
			atomic_write_int(&g_evteng_sendID_seconds_countdown, g_evteng_ID_period_seconds);
			g_evteng_on_air_seconds = 600;
			g_evteng_off_air_seconds = 0;
		}
		break;

		case FREQUENCY_TEST_BEACON:
		{
			g_evteng_intra_cycle_delay_time = 0;
			g_evteng_ID_period_seconds = 600;
			atomic_write_int(&g_evteng_sendID_seconds_countdown, g_evteng_ID_period_seconds);
			g_evteng_on_air_seconds = 600;
			g_evteng_off_air_seconds = 0;
			atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
		}
		break;

		case SPECTATOR:
		case BEACON:
		default:
		{
			g_evteng_intra_cycle_delay_time = 0;
			g_evteng_ID_period_seconds = 600;
			atomic_write_int(&g_evteng_sendID_seconds_countdown, g_evteng_ID_period_seconds);
			g_evteng_on_air_seconds = 600;
			g_evteng_off_air_seconds = 0;
		}
		break;
	}
}

/**
 * Restore the loaded event after cloning, optionally deferring the restart.
 *
 * @param deferStartIfAlreadyRunning true to defer the restart when the restored
 *                                   window is already active at clone exit.
 */
static void resumeLoadedEventAfterCloneExit(bool deferStartIfAlreadyRunning)
{
	bool should_resume_loaded_event = loadedEventShouldBeEnabled();
	time_t loaded_start_epoch;
	time_t loaded_finish_epoch;

	atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);

	if(deferStartIfAlreadyRunning && should_resume_loaded_event && eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch))
	{
		g_defer_cloned_event_start = true;
		g_foreground_start_event = false;
	}
	else
	{
		g_defer_cloned_event_start = false;
		g_foreground_start_event = should_resume_loaded_event;
	}
}

/**
 * Rebuild the currently loaded event window from saved settings and day counters.
 *
 * The helper advances the saved start/finish pair to the day that should be
 * active now, publishes the loaded window, and reports whether it is schedulable.
 *
 * @return true if the rebuilt loaded window is in the future or currently active.
 */
static bool reloadLoadedEventWindowFromSavedSettings(void)
{
	time_t saved_start_epoch;
	time_t saved_finish_epoch;
	time_t loaded_start_epoch;
	time_t loaded_finish_epoch;

	atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &saved_start_epoch, &saved_finish_epoch);

	if((g_days_to_run > 0) && (g_schedule_day_index >= g_days_to_run))
	{
		atomic_write_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, 0, 0);
		return false;
	}

	loaded_start_epoch = saved_start_epoch;
	loaded_finish_epoch = saved_finish_epoch;

	if((saved_start_epoch <= MINIMUM_VALID_EPOCH) || (saved_finish_epoch <= saved_start_epoch))
	{
		atomic_write_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, loaded_start_epoch, loaded_finish_epoch);
		return false;
	}

	uint8_t day_index = MIN(g_schedule_day_index, (uint8_t)((g_days_to_run > 0) ? (g_days_to_run - 1) : 0));
	loaded_start_epoch += ((time_t)day_index * SECONDS_24H);
	loaded_finish_epoch += ((time_t)day_index * SECONDS_24H);

	if(timeIsSet())
	{
		time_t now = time(null);
		while((loaded_finish_epoch <= now) && ((day_index + 1) < g_days_to_run))
		{
			day_index++;
			loaded_start_epoch += SECONDS_24H;
			loaded_finish_epoch += SECONDS_24H;
		}
	}

	if(timeIsSet() && loaded_finish_epoch <= time(null)) day_index = g_days_to_run;
	g_schedule_day_index = day_index;
	if(day_index >= g_days_to_run) loaded_start_epoch = loaded_finish_epoch = 0;
	atomic_write_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, loaded_start_epoch, loaded_finish_epoch);

	return eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch) || eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch);
}

/**
 * Recompute the loaded event window after the system clock changes.
 *
 * A clock update can move the firmware onto a different day of a multi-day
 * schedule, so this helper recomputes the loaded window and adjusts cancel
 * state when that happens.
 *
 * @return true if a loaded event window remains schedulable after the resync.
 */
static bool resyncLoadedEventWindowAfterClockSet(void)
{
	noteSessionStopped(REASON_CLOCK);
	g_thermal_start_pending = false;
	time_t saved_start_epoch;
	time_t saved_finish_epoch;
	time_t prior_loaded_start_epoch;
	time_t prior_loaded_finish_epoch;
	uint8_t total_days = g_days_to_run ? g_days_to_run : 1;

	atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &saved_start_epoch, &saved_finish_epoch);
	atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &prior_loaded_start_epoch, &prior_loaded_finish_epoch);

	if((saved_start_epoch <= MINIMUM_VALID_EPOCH) || (saved_finish_epoch <= saved_start_epoch))
	{
		return reloadLoadedEventWindowFromSavedSettings();
	}

	uint8_t day_index = 0;
	time_t loaded_start_epoch = saved_start_epoch;
	time_t loaded_finish_epoch = saved_finish_epoch;
	time_t now = time(null);
	bool have_schedulable_window = false;

	while((loaded_finish_epoch <= now) && ((day_index + 1) < total_days))
	{
		day_index++;
		loaded_start_epoch += SECONDS_24H;
		loaded_finish_epoch += SECONDS_24H;
	}

	if(loaded_finish_epoch <= now)
	{
		day_index = total_days;
		loaded_start_epoch = 0;
		loaded_finish_epoch = 0;
	}
	else
	{
		have_schedulable_window = eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch) ||
		                          eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch);
	}

	g_schedule_day_index = day_index;
	atomic_write_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, loaded_start_epoch, loaded_finish_epoch);

	/* A clock change can move us onto a different day's window. Only preserve the cancel
	 * latch if the resync kept us on the same loaded window and that window is still
	 * current. */
	if((prior_loaded_start_epoch != loaded_start_epoch) || (prior_loaded_finish_epoch != loaded_finish_epoch) ||
	   !eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch))
	{
		g_event_canceled_by_user = false;
	}

	return have_schedulable_window;
}

/**
 * Advance the loaded event window to the next day after canceling today's run.
 *
 * @return true if a later day exists and the loaded window was advanced.
 */
static bool advanceLoadedEventWindowAfterCurrentDayCancel(void)
{
	reloadLoadedEventWindowFromSavedSettings();
	if((g_days_to_run <= 1) || ((g_schedule_day_index + 1) >= g_days_to_run))
	{
		return false;
	}

	g_schedule_day_index++;
	return reloadLoadedEventWindowFromSavedSettings();
}

/**
 * Report whether the currently loaded event window is still latched as canceled.
 *
 * The cancellation latch only applies to the day that is currently loaded and
 * actively runnable.
 *
 * @return true if the current loaded window should still be treated as canceled.
 */
static bool currentLoadedEventWindowCanceled(void)
{
	if(!g_event_canceled_by_user)
	{
		return false;
	}

	if(!timeIsSet())
	{
		return false;
	}

	time_t loaded_start_epoch;
	time_t loaded_finish_epoch;
	atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);

	/* The latch only applies to the currently loaded event window. Once the loaded window
	 * has advanced to the future, passive wake/scheduler logic must stop treating it as
	 * canceled. */
	return eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch);
}

/** Is a temporary button/serial carrier or Morse demo still pending? */
static bool manualTestInProgress(void)
{
	return g_start_event_after_keydown || atomic_read_u16(&g_key_down_countdown) ||
	    atomic_read_u16(&g_demo_event_countdown) || g_foreground_reset_after_keydown || g_foreground_reset_after_demo;
}

/** Snapshot the meaning of an awake hold at its first debounced edge. */
static uint8_t buttonHoldIntent(void)
{
	if(manualTestInProgress()) return BUTTON_HOLD_STOP_TEST;
	time_t start, finish;
	atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &start, &finish);
	return eventScheduledForTheFuture(start, finish) ? BUTTON_HOLD_SLEEP_SCHEDULE : BUTTON_HOLD_DEFAULT;
}

/** Cancel today's event, or clear a test and re-arm a future event. */
static void cancelEventFromButton(void)
{
	uint8_t prior_day = g_schedule_day_index;
	bool was_temporary = manualTestInProgress();
	bool was_manual = g_event_launched_by_user_action || g_evteng_run_event_until_canceled;
	time_t loaded_start_epoch = 0;
	time_t loaded_finish_epoch = 0;
	bool event_is_scheduled;
	bool current_window_running = false;
	bool future_window_only = false;

	cancelManualTransientState();
	g_frequency_to_test = NUMBER_OF_TEST_FREQUENCIES;
	g_event_launched_by_user_action = false;

	event_is_scheduled = eventIsScheduledToRun(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch);
	if(event_is_scheduled)
	{
		atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
		current_window_running = eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch);
		future_window_only = eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch);
	}

	suspendEvent(REASON_USER);

	if(current_window_running)
	{
		g_event_canceled_by_user = true;
		if(advanceLoadedEventWindowAfterCurrentDayCancel())
		{
			g_event_canceled_by_user = false;
			startEventUsingRTC();
		}
		atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
	}
	else if(future_window_only) // Preserve existing future-event behavior
	{
		g_event_canceled_by_user = false;
		startEventUsingRTC();
		atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
	}
	else
	{
		g_event_canceled_by_user = false;
	}
	noteButtonAction(current_window_running && (!was_manual || was_temporary) ? BUTTON_CANCEL_DAY :
	    (was_temporary ? BUTTON_STOP_TEST : (was_manual ? BUTTON_CANCEL_MANUAL : BUTTON_REARM_SCHEDULE)), prior_day);
}

/**
 * A hold stops only a temporary test; otherwise an active calendar event uses
 * the same cancellation as three presses. Manual-run hold behavior stays below.
 */
static bool handleScheduledButtonHold(void)
{
	uint8_t prior_day = g_schedule_day_index;
	uint8_t intent = g_long_button_hold_intent;
	g_long_button_hold_intent = BUTTON_HOLD_DEFAULT;
	bool stop_test = manualTestInProgress() || intent == BUTTON_HOLD_STOP_TEST;
	if(stop_test || intent == BUTTON_HOLD_SLEEP_SCHEDULE)
	{
		bool test_still_running = manualTestInProgress();
		cancelManualTransientState();
		suspendEvent(test_still_running ? REASON_USER : REASON_SETTINGS);
		g_event_launched_by_user_action = false;
		if(reloadLoadedEventWindowFromSavedSettings() && !currentLoadedEventWindowCanceled())
		{
			startEventUsingRTC();
			time_t start, finish;
			atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &start, &finish);
			if(g_evteng_event_enabled && eventIsScheduledToRunNow(start, finish) && !transmitterThermallyBlocked())
			{
				// Retain the restored phase, waking before the next slot. If that
				// slot is already on air, the RTC resumes it on its next tick.
				int32_t on_air = atomic_read_i32(&g_evteng_on_the_air);
				time_t delay = on_air < -10 ? (time_t)(-on_air - 10) : 1;
				atomic_write_time(&g_time_to_wake_up, time(null) + delay);
				g_sleepType = SLEEP_UNTIL_NEXT_XMSN;
			}
		}
		g_foreground_enable_transmitter = false;
		keyTransmitter(OFF);
		powerToTransmitter(OFF);
		noteButtonAction(stop_test ? BUTTON_STOP_TEST : BUTTON_SLEEP_SCHEDULE, prior_day);
		return true;
	}

	time_t start, finish;
	atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &start, &finish);
	if(!g_event_launched_by_user_action && !g_evteng_run_event_until_canceled &&
	   eventIsScheduledToRunNow(start, finish))
	{
		cancelEventFromButton();
		return true;
	}
	return false;
}

/** Handle an awake long hold after the switch detector has consumed the press. */
static void handleLongButtonPress(void)
{
	bool handled_schedule = handleScheduledButtonHold();
	if(!handled_schedule && sessionCooling()) {
		noteSessionStopped(REASON_USER);
		g_evteng_event_commenced = false;
		g_event_canceled_by_user = true;
		g_thermal_start_pending = false;
	}
	else if(!handled_schedule && atomic_read_i32(&g_evteng_on_the_air) >= 0) {
		noteSessionStopped(REASON_USER);
		g_evteng_event_enabled = false;
		g_foreground_enable_transmitter = false;
		keyTransmitter(OFF);
	}
	g_long_button_press = false;
	g_foreground_check_for_long_wakeup_press = false;
	atomic_write_u16(&g_foreground_handle_counted_presses, 0);
	LEDS.blink(LEDS_OFF);
	g_isMaster = false;
	atomic_write_u16(&isMasterCountdownSeconds, 0);
	g_defer_cloned_event_start = false;
	atomic_write_u16(&g_send_clone_success_countdown, 0);
	g_cloningInProgress = false;
	atomic_write_u16(&g_programming_countdown, 0);
	atomic_write_u16(&g_programming_msg_throttle, 0);

	if(!handled_schedule)
	{
		time_t loaded_start_epoch;
		time_t loaded_finish_epoch;
		time_t now = time(null);

		finishTimedEventIfExpired(now);
		atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
		int32_t on_the_air = atomic_read_i32(&g_evteng_on_the_air);
		if(g_evteng_event_enabled && eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch) && (on_the_air < 0))
		{
			int32_t timeRemaining = SECONDS_24H; // Any big number will do

			if(timeIsSet() && !g_evteng_run_event_until_canceled && (loaded_start_epoch != loaded_finish_epoch) && (now < loaded_finish_epoch))
			{
				timeRemaining = timeDif(loaded_finish_epoch, now);
			}

			/* Match the event engine's normal off-air sleep guard so we do not wake for an
			 * extra post-finish slot after the user manually puts the unit back to sleep. */
			if((g_evteng_off_air_seconds > 15) && (timeRemaining > (g_evteng_off_air_seconds + g_evteng_on_air_seconds + 15)))
			{
				time_t seconds_to_sleep = MAX((time_t)1, (time_t)(-on_the_air - 10));
				g_evteng_event_enabled = true;
				g_evteng_event_commenced = true;
				atomic_write_time(&g_time_to_wake_up, now + seconds_to_sleep);
				ENTER_CRITICAL(main_sendid_sleep_adjust);
				g_evteng_sendID_seconds_countdown = MAX(0, g_evteng_sendID_seconds_countdown - (int)seconds_to_sleep);
				EXIT_CRITICAL(main_sendid_sleep_adjust);
				g_sleepType = SLEEP_UNTIL_NEXT_XMSN;
			}
			else if((loaded_start_epoch != loaded_finish_epoch) && (timeRemaining > 0))
			{
				/* Keep tracking the scheduled finish time, but leave transmissions disabled so
				 * a later manual wake cannot resurrect a slot that no longer fully fits before
				 * the event ends. */
				g_evteng_event_enabled = false;
				g_evteng_event_commenced = true;
				atomic_write_time(&g_time_to_wake_up, FOREVER_EPOCH);
				g_sleepType = SLEEP_AFTER_EVENT;
			}
			else
			{
				g_sleepType = SLEEP_AFTER_EVENT;
			}
		}
		else if(eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch))
		{
			g_sleepType = SLEEP_UNTIL_START_TIME;
		}
		else if(timeIsSet())
		{
			g_sleepType = SLEEP_FOREVER;
		}
		else
		{
			suspendEvent();
		}
	}

	g_go_to_sleep_now = true;
}

/** Inspect saved calendar relevance using local copies, without changing a run. */
static bool savedScheduleCanLimitManualRun(void)
{
	time_t start, finish;
	atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &start, &finish);
	return (start > MINIMUM_VALID_EPOCH) && (finish > start) && eventIsScheduledToRun(&start, &finish);
}

/**
 * Extend the temporary master role long enough for another sync/programming session.
 */
static inline void extendMasterModeTimeout(void)
{
	atomic_write_u16(&isMasterCountdownSeconds, 600); /* Remain Master for 10 minutes */
}

/**
 * End the current timed event once its loaded finish time has passed.
 *
 * The helper shuts down the active event, updates multi-day scheduling state,
 * and schedules the next wake-up when another day remains.
 *
 * @param now Current epoch time.
 * @return true if an active timed event was finished, false otherwise.
 */
static bool finishTimedEventIfExpired(time_t now)
{
	if(!(g_evteng_event_commenced && !g_evteng_run_event_until_canceled))
	{
		return false;
	}

	time_t loaded_finish_epoch = atomic_read_time(&g_evteng_loaded_finish_epoch);
	if(!loaded_finish_epoch || (now < loaded_finish_epoch))
	{
		return false;
	}

	atomic_write_i32(&g_evteng_on_the_air, 0);
	keyTransmitter(OFF);
	g_evteng_event_enabled = false;
	g_evteng_event_commenced = false;
	LEDS.init();
	noteSessionStopped(REASON_FINISH);
	g_schedule_day_index = sessionDayIndex(g_event_start_epoch, g_event_finish_epoch, g_days_to_run, now);
	atomic_write_u16(&g_evteng_sleepshutdown_seconds, 3);

	if(g_schedule_day_index < g_days_to_run)
	{
		time_t next_start_epoch = g_event_start_epoch + (time_t)g_schedule_day_index * SECONDS_24H;
		time_t next_finish_epoch = g_event_finish_epoch + (time_t)g_schedule_day_index * SECONDS_24H;
		atomic_write_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, next_start_epoch, next_finish_epoch);
		atomic_write_time(&g_time_to_wake_up, next_start_epoch - 15); /* Wake shortly before the next day's event begins. */
		g_sleepType = SLEEP_UNTIL_START_TIME;
		g_go_to_sleep_now = true;
	}
	else
	{
		g_sleepType = SLEEP_FOREVER;
		atomic_write_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, 0, 0);
	}

	return true;
}

/* Morse generation and clock-setting helpers. */

/**
 * Load the currently active automated pattern into the Morse generator safely.
 *
 * Shared pattern text is copied into a local snapshot first so the Morse
 * generator sees stable text even if other code updates the shared message slots.
 *
 * @param repeat Output flag controlling Morse repeat behavior.
 * @param caller Caller identifier forwarded to the Morse module.
 */
static void loadCurrentPatternMorse(bool *repeat, callerID_t caller)
{
	static char pattern_snapshot[MAX_PATTERN_TEXT_LENGTH + 2];
	char *pattern = getCurrentPatternText();
	if((pattern == g_messages_text[PATTERN_TEXT]) || (pattern == g_messages_text[FOXORING_PATTERN_TEXT]))
	{
		uint8_t slot = (pattern == g_messages_text[PATTERN_TEXT]) ? PATTERN_TEXT : FOXORING_PATTERN_TEXT;
		messages_text_slot_copy_atomic(slot, pattern_snapshot, sizeof(pattern_snapshot));
	}
	else
	{
		strncpy(pattern_snapshot, pattern, sizeof(pattern_snapshot) - 1);
		pattern_snapshot[sizeof(pattern_snapshot) - 1] = '\0';
	}
	makeMorse(pattern_snapshot, repeat, NULL, caller);
}

/**
 * Load the station ID text into the Morse generator using a stable snapshot.
 *
 * @param repeat Output flag controlling Morse repeat behavior.
 * @param caller Caller identifier forwarded to the Morse module.
 */
static void loadStationIDMorse(bool *repeat, callerID_t caller)
{
	static char station_id_snapshot[MAX_PATTERN_TEXT_LENGTH + 2];
	messages_text_slot_copy_atomic(STATION_ID, station_id_snapshot, sizeof(station_id_snapshot));
	makeMorse(station_id_snapshot, repeat, NULL, caller);
}

/**
 * Refresh the active automated Morse pattern when an event is running normally.
 */
static void refreshActiveAutomatedPattern(void)
{
	if(g_evteng_event_commenced && !g_evteng_sending_station_ID)
	{
		bool repeat = true;
		loadCurrentPatternMorse(&repeat, CALLER_AUTOMATED_EVENT);
	}
}

/**
 * Adapt completeTimeString() to a volatile time source by first taking a snapshot.
 *
 * @param partialString Partial time string supplied by the caller.
 * @param currentEpoch Volatile time source to snapshot.
 * @return Pointer returned by completeTimeString() for the snapped epoch value.
 */
static const char *completeTimeString_volatile(const char *partialString, volatile time_t *currentEpoch)
{
	time_t epoch = atomic_read_time(currentEpoch);
	return completeTimeString(partialString, &epoch);
}

/**
 * Parse a +HHH or +HHH:MM clock offset used by serial clock-setting commands.
 *
 * @param offsetString Offset string to parse.
 * @param hours Optional output pointer for the parsed hour component.
 * @param minutes Optional output pointer for the parsed minute component.
 * @param hasMinutes Optional output flag indicating whether a :MM suffix was supplied.
 * @return true on success, false if the string is not a valid offset.
 */
static bool parseClockHourMinuteOffset(const char *offsetString, uint16_t *hours, uint8_t *minutes, bool *hasMinutes)
{
	if(hours)
	{
		*hours = 0;
	}

	if(minutes)
	{
		*minutes = 0;
	}

	if(hasMinutes)
	{
		*hasMinutes = false;
	}

	if(!offsetString || (offsetString[0] != '+'))
	{
		return false;
	}

	const char *hours_str = offsetString + 1;
	if(!hours_str[0])
	{
		return false;
	}

	const char *colon = strchr(hours_str, ':');
	if(colon && strchr(colon + 1, ':'))
	{
		return false;
	}

	size_t hour_len = colon ? (size_t)(colon - hours_str) : strlen(hours_str);
	if(hour_len > 3)
	{
		return false;
	}

	uint16_t parsed_hours = 0;
	for(size_t i = 0; i < hour_len; i++)
	{
		if(!isdigit((unsigned char)hours_str[i]))
		{
			return false;
		}

		parsed_hours = (parsed_hours * 10) + (uint16_t)(hours_str[i] - '0');
	}

	if(parsed_hours > 480)
	{
		return false;
	}

	uint8_t parsed_minutes = 0;
	bool parsed_has_minutes = false;
	if(colon)
	{
		const char *minutes_str = colon + 1;
		size_t minute_len = strlen(minutes_str);
		if((minute_len == 0) || (minute_len > 2))
		{
			return false;
		}

		parsed_has_minutes = true;

		for(size_t i = 0; i < minute_len; i++)
		{
			if(!isdigit((unsigned char)minutes_str[i]))
			{
				return false;
			}

			parsed_minutes = (parsed_minutes * 10) + (uint8_t)(minutes_str[i] - '0');
		}

		if(parsed_minutes > 59)
		{
			return false;
		}
	}

	if(hours)
	{
		*hours = parsed_hours;
	}

	if(minutes)
	{
		*minutes = parsed_minutes;
	}

	if(hasMinutes)
	{
		*hasMinutes = parsed_has_minutes;
	}

	return true;
}

/**
 * Round an epoch to the nearest requested boundary without moving earlier than a minimum.
 *
 * @param epoch Epoch value to align.
 * @param boundary Boundary size in seconds.
 * @param minimumEpoch Minimum acceptable aligned value.
 * @return Aligned epoch value.
 */
static time_t alignEpochToNearestBoundary(time_t epoch, time_t boundary, time_t minimumEpoch)
{
	if(!boundary)
	{
		return epoch;
	}

	time_t aligned = ((epoch + (boundary / 2)) / boundary) * boundary;
	if(aligned < minimumEpoch)
	{
		aligned = ((minimumEpoch + boundary - 1) / boundary) * boundary;
	}

	return aligned;
}

/**
 * Resolve a user-supplied +hours or +hours:minutes offset into an absolute epoch.
 *
 * @param offsetString Offset string to resolve.
 * @param baseEpoch Base epoch from which the offset is applied.
 * @param baseEpochError Error text to use when the base epoch is invalid.
 * @param suppressBaseEpochError true to suppress the base-epoch error message.
 * @param hourBoundary Alignment boundary used for whole-hour offsets.
 * @param minuteBoundary Alignment boundary used for hour:minute offsets.
 * @param resolvedEpoch Optional output pointer for the resolved epoch.
 * @param errMsg Optional output buffer for a user-facing error string.
 * @return true on success, false on invalid input or invalid base time.
 */
static bool resolveClockOffsetToEpoch(const char *offsetString, time_t baseEpoch, const char *baseEpochError, bool suppressBaseEpochError, time_t hourBoundary, time_t minuteBoundary, time_t *resolvedEpoch, char *errMsg)
{
	if(resolvedEpoch)
	{
		*resolvedEpoch = 0;
	}

	if(baseEpoch < MINIMUM_VALID_EPOCH)
	{
		if(errMsg)
		{
			if(suppressBaseEpochError)
			{
				errMsg[0] = '\0';
			}
			else
			{
				strcpy(errMsg, baseEpochError ? baseEpochError : "* Err: Invalid offset!\n");
			}
		}

		return false;
	}

	uint16_t hours = 0;
	uint8_t minutes = 0;
	bool hasMinutes = false;
	if(!parseClockHourMinuteOffset(offsetString, &hours, &minutes, &hasMinutes))
	{
		if(errMsg)
		{
			strcpy(errMsg, "* Err: Invalid offset!\n");
		}

		return false;
	}

	time_t target = baseEpoch + ((time_t)hours * HOUR) + ((time_t)minutes * MINUTE);
	time_t boundary = hasMinutes ? minuteBoundary : hourBoundary;
	time_t alignedTarget = alignEpochToNearestBoundary(target, boundary, baseEpoch);

	if(resolvedEpoch)
	{
		*resolvedEpoch = alignedTarget;
	}

	if(errMsg)
	{
		if(alignedTarget != target)
		{
			strcpy(errMsg, TEXT_ALERT_TIME_ADJUSTED_TXT);
		}
		else
		{
			errMsg[0] = '\0';
		}
	}

	return true;
}

/**
 * Snap the saved Classic-event start time down to the previous 5-minute slot.
 *
 * @param notice Optional buffer that receives the user-facing adjustment notice.
 * @param noticeSize Size of the notice buffer.
 * @return true if the saved start time was changed, false otherwise.
 */
static bool alignSavedClassicStartTimeIfNeeded(char *notice, size_t noticeSize)
{
	time_t savedStartEpoch = atomic_read_time(&g_event_start_epoch);
	time_t remainder = savedStartEpoch % ((time_t)5 * MINUTE);

	if(notice && noticeSize)
	{
		notice[0] = '\0';
	}

	if((savedStartEpoch <= MINIMUM_VALID_EPOCH) || !remainder)
	{
		return false;
	}

	savedStartEpoch -= remainder;
	persistClockEpochValue(&g_evteng_loaded_start_epoch, &g_event_start_epoch, savedStartEpoch, Event_start_epoch, (void *)&g_event_start_epoch);

	if(notice && noticeSize)
	{
		strncpy(notice, TEXT_ERR_ALIGNED_TO_5MIN_TXT, noticeSize - 1);
		notice[noticeSize - 1] = '\0';
	}

	return true;
}

/**
 * Persist a clock value to both runtime state and EEPROM in one helper call.
 *
 * @param loadedEpoch Loaded-event epoch variable to update.
 * @param savedEpoch Saved epoch variable to update.
 * @param epoch New epoch value.
 * @param eeVar EEPROM field that should be updated.
 * @param eeValue Pointer to the value passed through to EEPROM storage.
 */
static void persistClockEpochValue(volatile time_t *loadedEpoch, volatile time_t *savedEpoch, time_t epoch, EE_var_t eeVar, void *eeValue)
{
	atomic_write_time_pair(loadedEpoch, savedEpoch, epoch, epoch);
	g_ee_mgr.updateEEPROMVar(eeVar, eeValue);
}

/**
 * Acknowledge a cloned clock update and fold it into the clone-session checksum.
 *
 * @param reply Reply string to send over the serial bus.
 * @param epoch Epoch value that should contribute to the checksum.
 */
static void acknowledgeClonedClockValue(const char *reply, time_t epoch)
{
	sb_send_string((char *)reply);
	atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
	g_event_checksum += epoch;
}

/**
 * Clear clone/programming UI latches without rebooting or changing settings.
 */
static void clearCloneUiLatch(void)
{
	atomic_write_u16(&g_send_clone_success_countdown, 0);
	atomic_write_u16(&g_programming_countdown, 0);
	atomic_write_u16(&g_programming_msg_throttle, 0);
	g_cloningInProgress = false;
	g_defer_cloned_event_start = false;
}

/**
 * Report compact UI and clone state for automated tests.
 */
static void reportUiDiagnostics(void)
{
	sprintf(g_tempStr, "* UI cs=%u cl=%u df=%u pc=%u pt=%u\n",
	        atomic_read_u16(&g_send_clone_success_countdown),
	        g_cloningInProgress ? 1 : 0,
	        g_defer_cloned_event_start ? 1 : 0,
	        atomic_read_u16(&g_programming_countdown),
	        atomic_read_u16(&g_programming_msg_throttle));
	sb_send_master_string(g_tempStr);

	sprintf(g_tempStr, "* UI ms=%u mc=%u ee=%u ec=%u ru=%u fs=%u\n",
	        g_isMaster ? 1 : 0,
	        atomic_read_u16(&isMasterCountdownSeconds),
	        g_evteng_event_enabled ? 1 : 0,
	        g_evteng_event_commenced ? 1 : 0,
	        g_evteng_run_event_until_canceled ? 1 : 0,
	        g_foreground_start_event ? 1 : 0);
	sb_send_master_string(g_tempStr);
}

/**
 * Queue counted button presses for the normal foreground button dispatcher.
 */
static bool injectUiButtonPresses(const char *text)
{
	if(!text || !text[0])
	{
		return false;
	}

	char *end = NULL;
	long presses = strtol(text, &end, 10);
	if((end == text) || (end && *end) || (presses < 1) || (presses > 9))
	{
		return false;
	}

	atomic_write_u16(&g_foreground_handle_counted_presses, (uint16_t)presses);
	return true;
}

/**
 * Reset day tracking and restart event scheduling after a local clock update.
 */
static void finalizeLocalClockUpdate(void)
{
	cancelManualTransientState();
	g_days_to_run = 1;
	g_schedule_day_index = 0;
	startEventUsingRTC();
}

/**
 * Stop scheduling after the user intentionally makes Start equal Finish.
 */
static void finalizeDisabledEventStartUpdate(void)
{
	cancelManualTransientState();
	g_days_to_run = 1;
	g_schedule_day_index = 0;
	suspendEvent();

	if(!g_meshmode)
		sb_send_NewLine();

	sb_send_string((char *)"* Event start disabled (Start = Finish)\n");
}

/* Serial-argument parsing and settings persistence helpers. */

/**
 * Map a single-letter serial command argument to the corresponding event enum.
 *
 * @param eventArg Serial command character.
 * @return true when the command letter names a supported event.
 */
static bool eventFromSerialArg(char eventArg, Event_t *event)
{
	if(!event)
	{
		return false;
	}

	switch(eventArg)
	{
		case 'F':
			*event = EVENT_FOXORING;
			return true;

		case 'C':
			*event = EVENT_CLASSIC;
			return true;

		case 'S':
			*event = EVENT_SPRINT;
			return true;

		default:
			return false;
	}
}

/**
 * Persist the fox setting associated with the currently selected event family.
 *
 * @param fox Fox value to persist for the current event family.
 */
static void persistFoxSettingForCurrentEvent(Fox_t fox)
{
	EE_var_t eeVar = Fox_setting_classic;

	switch(g_event)
	{
		case EVENT_CLASSIC:
			eeVar = Fox_setting_classic;
			break;

		case EVENT_SPRINT:
			eeVar = Fox_setting_sprint;
			break;

		case EVENT_FOXORING:
			eeVar = Fox_setting_foxoring;
			break;

		default:
			return;
	}

	g_ee_mgr.updateEEPROMVar(eeVar, (void *)&fox);
}

/**
 * Persist one frequency value to the matching in-memory slot and EEPROM field.
 *
 * @param eeVar EEPROM field that identifies which frequency slot is being updated.
 * @param frequency New frequency value in Hz.
 */
static void persistFrequencyValue(EE_var_t eeVar, Frequency_Hz frequency)
{
	switch(eeVar)
	{
		case Frequency_Low:
			g_frequency_low = frequency;
			break;

		case Frequency_Med:
			g_frequency_med = frequency;
			break;

		case Frequency_Hi:
			g_frequency_hi = frequency;
			break;

		case Frequency_Beacon:
			g_frequency_beacon = frequency;
			break;

		default:
			g_frequency = frequency;
			eeVar = Frequency;
			break;
	}

	g_ee_mgr.updateEEPROMVar(eeVar, (void *)&frequency);
}

/* Foreground periodic and wake helpers. `handle_1sec_tasks()` runs from the RTC ISR. */

/**
 * Perform the 1-second housekeeping work that advances the event engine.
 *
 * This helper is called from the RTC-second ISR context. It advances event
 * countdowns, starts scheduled transmissions when their time arrives, and
 * eventually requests sleep once the inactivity countdown expires.
 */
void handle_1sec_tasks(void)
{
	time_t temp_time = 0;

	g_seconds_since_wakeup++;

	if(isMasterCountdownSeconds)
		isMasterCountdownSeconds--;

	if(!g_cloningInProgress)
	{
		temp_time = time(null);
		finishTimedEventIfExpired(temp_time);

		if(g_evteng_event_enabled && !g_isMaster && !transmitterThermallyBlocked())
		{
			if(g_evteng_event_commenced) /* an event is in progress */
			{
				if(g_evteng_sendID_seconds_countdown)
				{
					g_evteng_sendID_seconds_countdown--;
				}
			}
			else if(g_evteng_run_event_until_canceled)
			{
				if(!g_foreground_enable_transmitter)
				{
					if(g_evteng_intra_cycle_delay_time)
					{
						g_evteng_on_the_air = -g_evteng_intra_cycle_delay_time;
						g_evteng_sendID_seconds_countdown = g_evteng_intra_cycle_delay_time + g_evteng_on_air_seconds - g_time_needed_for_ID;
					}
					else
					{
						g_evteng_on_the_air = g_evteng_on_air_seconds;
						g_evteng_sendID_seconds_countdown = g_evteng_on_air_seconds - g_time_needed_for_ID;
					}

					g_evteng_code_throttle = throttleValue(getFoxCodeSpeed());
					bool repeat = true;
					loadCurrentPatternMorse(&repeat, CALLER_AUTOMATED_EVENT);

					g_foreground_enable_transmitter = true;
					LEDS.init();
				}
			}
			else /* waiting for the start time to arrive */
			{
				time_t loaded_start_epoch = atomic_read_time(&g_evteng_loaded_start_epoch);
				if(loaded_start_epoch > MINIMUM_VALID_EPOCH) /* a start time has been set */
				{
					temp_time = time(null);

					if(temp_time >= loaded_start_epoch) /* Time for the event to start */
					{
						loadEventTimingForFox(USE_CURRENT_FOX);
						g_evteng_event_commenced = true;
						noteSessionStarted();
						g_evteng_initialize_event = true;
						g_sleepType = SLEEP_AFTER_EVENT;

						if(g_evteng_intra_cycle_delay_time)
						{
							g_evteng_on_the_air = -g_evteng_intra_cycle_delay_time;
							g_evteng_sendID_seconds_countdown = g_evteng_intra_cycle_delay_time + g_evteng_on_air_seconds - g_time_needed_for_ID;
						}
						else
						{
							g_evteng_on_the_air = g_evteng_on_air_seconds;
							g_evteng_sendID_seconds_countdown = g_evteng_on_air_seconds - g_time_needed_for_ID;
						}

						g_evteng_code_throttle = throttleValue(getFoxCodeSpeed());
						bool repeat = true;
						loadCurrentPatternMorse(&repeat, CALLER_AUTOMATED_EVENT);

						g_foreground_enable_transmitter = true;
						LEDS.init();
					}
				}
			}
		}
	}

	/**************************************
	 * Delay before sleep
	 ***************************************/
	if(g_evteng_sleepshutdown_seconds)
	{
		g_evteng_sleepshutdown_seconds--;

		if(!g_evteng_sleepshutdown_seconds)
		{
			if(g_isMaster || g_cloningInProgress)
			{
				atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300); /* Never sleep while cloning or while master */
			}
			else if(g_evteng_event_commenced && g_evteng_event_enabled && ((g_sleepType != SLEEP_UNTIL_NEXT_XMSN) && (g_sleepType != SLEEP_UNTIL_START_TIME)) && (getFoxSetting() != FREQUENCY_TEST_BEACON))
			{
				atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300); /* Never sleep during active transmissions */
			}
			else
			{
				if(g_sleepType == SLEEP_AFTER_EVENT)
				{
					if(noEventWillRun()) /* Event is done; fall through and request the appropriate sleep state now. */
					{
						g_sleepType = SLEEP_FOREVER;
					}
				}

				if((g_sleepType != SLEEP_AFTER_EVENT) && !g_go_to_sleep_now)
				{
					if(g_sleepType == SLEEP_FOREVER)
					{
						time_t loaded_start_epoch;
						time_t loaded_finish_epoch;
						atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
						if(eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch)) /* Should never evaluate to true here, but checking just in case */
						{
							g_sleepType = SLEEP_UNTIL_START_TIME;
						}
					}

					/* If we reach here, g_sleepType = 	SLEEP_UNTIL_START_TIME, SLEEP_UNTIL_NEXT_XMSN, or SLEEP_FOREVER */
					g_go_to_sleep_now = true;
				}
			}
		}
	}
}

/* Wake-input helper functions. */

/**
 * Read the raw wake switch level without debounce filtering.
 *
 * @return true if the switch input currently reads as closed.
 */
static inline bool rawSwitchIsClosed(void)
{
	return (PORTD_get_pin_level(SWITCH) == LOW);
}

/**
 * Capture a button wake from standby and record the state needed by foreground.
 */
static inline void captureButtonWakeFromSleep(void)
{
	PORTD_pin_set_isc(SWITCH, PORT_ISC_INTDISABLE_gc);
	setWakeAuthorizationLedPinsOn();
	g_button_wake_prior_sleep_type = (uint8_t)g_sleepType;
	g_button_wake_prior_event_enabled = g_evteng_event_enabled;
	g_button_wake_prior_event_commenced = g_evteng_event_commenced;
	g_go_to_sleep_now = false;
	g_sleeping = false;
	g_awakenedBy = AWAKENED_BY_BUTTONPRESS;
	atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
}

/**
 * Sample the wake switch during startup until its initial state settles.
 *
 * @return true if the startup samples indicate a stable closed switch.
 */
static bool switchIsClosedAtStartup(void)
{
	uint8_t closed_samples = 0;

	for(uint8_t sample = 0; sample < STARTUP_SWITCH_SETTLE_SAMPLE_COUNT; ++sample)
	{
		if(rawSwitchIsClosed())
		{
			if(++closed_samples >= 3)
			{
				return true;
			}
		}
		else
		{
			closed_samples = 0;
		}

		while(util_delay_ms(STARTUP_SWITCH_SETTLE_DELAY_MS))
			;
	}

	return false;
}

/**
 * Report whether the user switch is closed using the normal debounce path.
 *
 * @return true if the debounced switch state is closed.
 */
bool switchIsClosed(void)
{
	return debouncedSwitchIsClosed();
}

/**
 * Configure the switch interrupt for the normal awake-state behavior.
 */
static inline void configureSwitchInterruptForAwake(void)
{
	PORTD_pin_set_isc(SWITCH, PORT_ISC_FALLING_gc);
}

/**
 * Configure the switch interrupt for sleep/wake detection behavior.
 *
 * While waiting for the user to release the wake button, both edges stay armed
 * so a quick release-and-repress cannot be lost before foreground re-enters
 * sleep.
 */
static inline void configureSwitchInterruptForSleepWake(void)
{
	if(g_ignore_sleep_button_wake_until_release)
	{
		PORTD_pin_set_isc(SWITCH, PORT_ISC_BOTHEDGES_gc);
	}
	else
	{
		PORTD_pin_set_isc(SWITCH, PORT_ISC_LEVEL_gc);
	}
}

/**
 * Clear any stale wake-related interrupt flags captured before sleeping.
 */
static inline void clearPendingWakeInterruptFlags(void)
{
	/* Drop any stale edge flags captured while we were still awake so only a
	 * new button press or fresh serial activity can wake the device. */
	VPORTC.INTFLAGS = 0xFF;
	VPORTD.INTFLAGS = 0xFF;
}

/**
 * Turn on both LED pins immediately while the normal LED subsystem is offline.
 *
 * Standby button wake has to restore clocks and GPIO before foreground can
 * restart timer-driven LED blinking. This raw indication gives the user
 * feedback as soon as the switch wake is captured; LEDS takes ownership again
 * when wake authorization is armed.
 */
static inline void setWakeAuthorizationLedPinsOn(void)
{
	PORTD_set_pin_dir(LED_RED, PORT_DIR_OUT);
	PORTD_set_pin_level(LED_RED, ON);
	PORTD_set_pin_dir(LED_GREEN, PORT_DIR_OUT);
	PORTD_set_pin_level(LED_GREEN, ON);
}

/**
 * Consume the bootloader-to-app power-button handoff marker.
 *
 * BINIO_init deliberately blanks both LEDs during app bring-up, so the app
 * needs an explicit marker to know whether the bootloader saw the power
 * button still held at handoff.
 */
static inline bool bootloaderHandoffReportedPowerButtonHeld(void)
{
	bool button_held = GPR.GPR0 == SIGNALSLINGER_BOOT_HANDOFF_POWER_BUTTON_HELD;
	GPR.GPR0 = 0;
	return button_held;
}

static inline void bootloaderHandoffCaptureInfo(void)
{
	uint8_t info = GPR.GPR1;
	if((info & SIGNALSLINGER_BOOT_HANDOFF_INFO_MAGIC_MASK) == SIGNALSLINGER_BOOT_HANDOFF_INFO_MAGIC)
	{
		g_bootloader_protocol = info & SIGNALSLINGER_BOOT_HANDOFF_INFO_PROTOCOL_MASK;
		g_bootloader_version_major = GPR.GPR2;
		g_bootloader_version_minor = GPR.GPR3;
	}
	GPR.GPR1 = 0;
	GPR.GPR2 = 0;
	GPR.GPR3 = 0;
}

static inline bool bootloaderHandoffInfoAvailable(void)
{
	return (g_bootloader_protocol != SIGNALSLINGER_BOOT_HANDOFF_UNAVAILABLE) &&
	       (g_bootloader_version_major != SIGNALSLINGER_BOOT_HANDOFF_UNAVAILABLE) &&
	       (g_bootloader_version_minor != SIGNALSLINGER_BOOT_HANDOFF_UNAVAILABLE);
}

static const char *hardwareBuildString(void)
{
#ifdef HW_TARGET_3_5
	return "3.5";
#else
	return "3.4";
#endif
}

static void sendDeviceUniqueId(void)
{
	static const char hex_digits[] = "0123456789ABCDEF";
	static const char prefix[] = "* INF uid=";
	static_assert((sizeof(prefix) - 1) + 32 + 1 <= TEMP_STRING_SIZE, "Device UID report exceeds g_tempStr");
	const volatile uint8_t *serial_number = &SIGROW.SERNUM0;
	size_t output_index = 0;

	for(size_t i = 0; i < (sizeof(prefix) - 1); i++)
	{
		g_tempStr[output_index++] = prefix[i];
	}

	for(uint8_t i = 0; i < 16; i++)
	{
		const uint8_t value = serial_number[i];
		g_tempStr[output_index++] = hex_digits[value >> 4];
		g_tempStr[output_index++] = hex_digits[value & 0x0F];
	}

	g_tempStr[output_index++] = '\n';
	g_tempStr[output_index] = '\0';
	sb_send_string(g_tempStr);
}

static void sendFirmwareInfo(void)
{
	if(g_cloningInProgress || g_meshmode)
	{
		return;
	}

	sb_send_string((char *)"* INF product=SignalSlinger update=UPD\n");
	snprintf(g_tempStr, sizeof(g_tempStr), "* INF sw=%s hw=%s app=0x2000 baud=115200\n", SW_REVISION, hardwareBuildString());
	sb_send_string(g_tempStr);
	if(bootloaderHandoffInfoAvailable())
	{
		snprintf(g_tempStr, sizeof(g_tempStr), "* INF bl=BL%u.%02u proto=%u\n",
		         g_bootloader_version_major, g_bootloader_version_minor, g_bootloader_protocol);
	}
	else
	{
		snprintf(g_tempStr, sizeof(g_tempStr), "* INF bl=unknown proto=unknown\n");
	}
	sb_send_string(g_tempStr);
	sendDeviceUniqueId();
}

static void recordDetectedHardwareFault(uint8_t code)
{
	if(code == HARDWARE_FAULT_RTC) g_hardware_error |= (int)HARDWARE_NO_RTC;
	if(code == HARDWARE_FAULT_TRANSMITTER) g_hardware_error |= (int)HARDWARE_NO_SI5351;
	time_t detected_at = time(null);
	/* A clock that failed its startup test cannot provide trustworthy evidence
	 * for the time of its own failure. Preserve the condition without a date. */
	bool time_valid = code != HARDWARE_FAULT_RTC && timeIsSet();
	recordHardwareFault(code, time_valid ? (uint32_t)detected_at : 0, time_valid);
}

static void reportHardwareFaultHistory(void)
{
	HardwareFaultRecord records[HARDWARE_FAULT_MAX] = {};
	uint8_t count = readHardwareFaultHistory(records, HARDWARE_FAULT_MAX);
	snprintf(g_tempStr, sizeof(g_tempStr), "* HWF v=1 count=%u capacity=%u\n", count, hardwareFaultHistoryCapacity());
	sb_send_string(g_tempStr);
	for(uint8_t i = 0; i < count; ++i)
	{
		snprintf(g_tempStr, sizeof(g_tempStr), "* HWF v=1 code=%u at=%lu flags=%u\n",
		         records[i].code, (unsigned long)records[i].detected_at, records[i].flags);
		sb_send_string(g_tempStr);
	}
}

/**
 * Report whether cold-start LED feedback should be preserved.
 *
 * The bootloader turns both LEDs on immediately at POR/BOR. Keep that visible
 * while the app completes early startup only when the bootloader confirms the
 * user was still holding the power button at app handoff.
 */
static inline bool coldStartLedFeedbackShouldStayOn(bool bootloader_power_button_held)
{
	return (g_awakenedBy == POWER_UP_START) && bootloader_power_button_held;
}

/**
 * Pick the app-side wake authorization countdown.
 *
 * When the bootloader already saw the held button, shorten the app countdown
 * so bootloader-plus-app feedback stays near the desired total duration.
 */
static inline uint16_t initialWakeAuthorizationTicks(bool bootloader_power_button_held)
{
	if(bootloader_power_button_held && (WAKE_AUTH_HOLD_TICKS > BOOTLOADER_WAKE_AUTH_CREDIT_TICKS))
	{
		return WAKE_AUTH_HOLD_TICKS - BOOTLOADER_WAKE_AUTH_CREDIT_TICKS;
	}

	return WAKE_AUTH_HOLD_TICKS;
}

/**
 * Notice a button press that begins while cold-start initialization is still
 * inside its blocking bring-up delays.
 */
static void serviceColdStartButtonDuringStartup(bool *button_held_closed)
{
	if((g_awakenedBy != POWER_UP_START) || g_foreground_check_for_long_wakeup_press || !rawSwitchIsClosed())
	{
		return;
	}

	*button_held_closed = true;
	g_foreground_check_for_long_wakeup_press = true;
	LEDS.init();
	LEDS.setWakeAuthorizationBlink(true);
	atomic_write_u16(&g_button_hold_countdown, initialWakeAuthorizationTicks(false));
}

/**
 * Enable or disable the LED indicator used while previewing a long button hold.
 *
 * @param active true to enable the preview indicator, false to clear it.
 */
static inline void setButtonHoldPreviewIndicator(bool active)
{
	if(g_button_hold_preview_active == active)
	{
		return;
	}

	g_button_hold_preview_active = active;
	LEDS.setWakeAuthorizationBlink(active);

	if(!active)
	{
		g_pending_led_revival = true;
	}
}

/**
 * Persist a new hottest-ever processor temperature when the current session's
 * maximum exceeds the stored all-time maximum.
 */
static void refreshProcessorMaxEverTemperature(void)
{
	float processor_max_temperature = atomic_read_float(&g_processor_max_temperature);
	float processor_max_ever_temperature = atomic_read_float(&g_processor_max_ever_temperature);

	if(isValidTemp(processor_max_temperature) && (processor_max_temperature > processor_max_ever_temperature))
	{
		atomic_write_float(&g_processor_max_ever_temperature, processor_max_temperature);
		g_ee_mgr.updateEEPROMVar(Hottest_Ever_Temperature, (void *)&processor_max_temperature);
	}
}

/**
 * Apply the configured thermal-shutdown setting and hysteresis.
 *
 * @param processor_temperature Current measured processor temperature in C.
 * @param current_state Existing latched thermal shutdown state.
 * @return Updated latched thermal shutdown state.
 */
static bool evaluateThermalShutdownState(float processor_temperature, bool current_state)
{
	return evaluateThermalShutdownStateForPolicy(processor_temperature,
	                                             g_thermal_shutdown_threshold,
	                                             THERMAL_SHUTDOWN_THRESHOLD_HYSTERESIS_C,
	                                             g_thermal_shutdown_enabled,
	                                             current_state);
}

/**
 * Choose the polling interval for a periodic ADC channel.
 *
 * Temperature is sampled more aggressively as it approaches the configured
 * shutdown threshold so the thermal shutdown path has less chance to overshoot
 * between readings.
 */
static uint16_t adcConversionPeriodTicks(uint8_t channel_index)
{
	if(g_adcChannelOrder[channel_index] != ADCTemperature)
	{
		return TIMER2_0_5HZ;
	}

	float processor_temperature = g_processor_temperature;
	if(isValidTemp(processor_temperature) &&
	   (processor_temperature >= ((float)g_thermal_shutdown_threshold - (float)THERMAL_SHUTDOWN_THRESHOLD_HYSTERESIS_C)))
	{
		return TIMER2_5_8HZ;
	}

	return TIMER2_0_5HZ;
}

/**
 * Apply a temperature reading to runtime state and thermal-protection outputs.
 */
static void updateTemperatureState(float temperature)
{
	if(!isValidTemp(temperature))
	{
		g_temperature_fresh_seconds = 0;
		return;
	}
	ENTER_CRITICAL(temperature_sample);
	g_last_temperature_sample = temperature;
	g_temperature_fresh_seconds = 10;

	g_processor_temperature = isValidTemp(g_processor_temperature) ? (g_processor_temperature + temperature) / 2. : temperature;
	if(g_processor_temperature > g_processor_max_temperature)
		g_processor_max_temperature = g_processor_temperature;
	if(g_processor_temperature < g_processor_min_temperature)
		g_processor_min_temperature = g_processor_temperature;

	g_thermal_shutdown = evaluateThermalShutdownState(MAX(temperature, g_processor_temperature), g_thermal_shutdown);

	g_turn_on_fan = (g_processor_temperature > FAN_TURN_ON_TEMP) ? true : (g_processor_temperature < FAN_TURN_OFF_TEMP) ? false
	                                                                                                                    : g_turn_on_fan;
	EXIT_CRITICAL(temperature_sample);
}

/**
 * Stop any temperature-commanded fan drive before entering standby sleep.
 *
 * Sleep disables periodic temperature sampling, so a hot-state fan latch must
 * not be allowed to survive into standby and keep draining the battery after
 * the device cools.
 */
static void turnCoolingFanOffForSleep(void)
{
	g_turn_on_fan = false;

#ifdef HW_TARGET_3_5
	setCoolingFanLSEnable(OFF);
#else
	if(!g_enable_external_battery_control)
	{
		setExtBatLoadSwitch(OFF, INITIALIZE_LS);
	}
#endif
}

/**
 * Take and store a fresh temperature sample for foreground requests.
 *
 * @return The updated processor temperature after filtering, or the prior value
 * when the immediate ADC read is invalid.
 */
static float sampleTemperatureNow(void)
{
	// Foreground spot reads must not steal a conversion from the periodic ADC service.
	ENTER_CRITICAL(temperature_status_read);
	float immediate_temperature = readTemperature();
	g_restart_conversions = true;
	EXIT_CRITICAL(temperature_status_read);
	updateTemperatureState(immediate_temperature);
	float processor_temperature = atomic_read_float(&g_processor_temperature);
	float processor_max_ever_temperature = atomic_read_float(&g_processor_max_ever_temperature);
	if(isValidTemp(processor_temperature) && (!isValidTemp(processor_max_ever_temperature) || processor_temperature > processor_max_ever_temperature))
	{
		atomic_write_float(&g_processor_max_ever_temperature, processor_temperature);
		g_ee_mgr.updateEEPROMVar(Hottest_Ever_Temperature, (void *)&processor_temperature);
	}
	return processor_temperature;
}

/**
 * Reset the session high/low temperature trackers to the current reading.
 *
 * @param temperature_out Optional destination for the reading used.
 * @return true when a valid temperature was available.
 */
static bool resetProcessorTemperatureExtremesToCurrent(float *temperature_out)
{
	float processor_temperature = sampleTemperatureNow();
	if(!isValidTemp(processor_temperature))
	{
		return false;
	}

	atomic_write_float(&g_processor_max_temperature, processor_temperature);
	atomic_write_float(&g_processor_min_temperature, processor_temperature);
	if(temperature_out)
	{
		*temperature_out = processor_temperature;
	}
	return true;
}

/**
 * Reset the EEPROM-backed hottest-ever temperature and session maximum to the
 * current reading.
 *
 * @param temperature_out Optional destination for the reading used.
 * @return true when a valid temperature was available.
 */
static bool resetProcessorMaxEverTemperatureToCurrent(float *temperature_out)
{
	float processor_temperature = sampleTemperatureNow();
	if(!isValidTemp(processor_temperature))
	{
		return false;
	}

	atomic_write_float(&g_processor_max_temperature, processor_temperature);
	atomic_write_float(&g_processor_max_ever_temperature, processor_temperature);
	g_ee_mgr.updateEEPROMVar(Hottest_Ever_Temperature, (void *)&processor_temperature);
	if(temperature_out)
	{
		*temperature_out = processor_temperature;
	}
	return true;
}

/**
 * Parse a user-supplied thermal shutdown threshold from serial command text.
 *
 * @param text Null-terminated decimal string to parse.
 * @param threshold_out Receives the validated threshold on success.
 * @return true when parsing succeeded and the value is in range.
 */
static bool tryParseThermalShutdownThreshold(const char *text, int8_t *threshold_out)
{
	if(!text || !threshold_out || !text[0])
	{
		return false;
	}

	char *end = NULL;
	long parsed = strtol(text, &end, 10);
	if((end == text) || (end && *end))
	{
		return false;
	}

	if((parsed < THERMAL_SHUTDOWN_THRESHOLD_MIN_C) || (parsed > THERMAL_SHUTDOWN_THRESHOLD_MAX_C))
	{
		return false;
	}

	*threshold_out = (int8_t)parsed;
	return true;
}

/**
 * Send one labeled temperature line over the serial interface.
 *
 * @param label Label prefix to print before the temperature value.
 * @param temperature Temperature in C to report.
 */
static void sendTemperatureReportLine(const char *label, float temperature)
{
	if(isValidTemp(temperature))
	{
		int16_t integer;
		uint16_t fractional;

		if(!float_to_parts_signed(temperature, &integer, &fractional))
		{
			sprintf(g_tempStr, "* %s: %d.%uC\n", label, integer, fractional);
			sb_send_string(g_tempStr);
			return;
		}
	}

	sprintf(g_tempStr, "* %s: not available\n", label);
	sb_send_string(g_tempStr);
}

/**
 * Report the configured EEPROM-backed thermal shutdown threshold.
 */
static void sendThermalShutdownThresholdLine(void)
{
	sprintf(g_tempStr, "* Thermal shutdown threshold: %dC\n", g_thermal_shutdown_threshold);
	sb_send_string(g_tempStr);
}

/** Report whether over-temperature event suspension is enabled. */
static void sendThermalShutdownEnabledLine(void)
{
	sprintf(g_tempStr, "* Thermal shutdown: %s\n", g_thermal_shutdown_enabled ? "Enabled" : "Disabled");
	sb_send_string(g_tempStr);
}

/** Persist and immediately apply an explicit thermal-shutdown enable choice. */
static void setThermalShutdownEnabled(bool enabled)
{
	g_temperature_fresh_seconds = 0;
	g_thermal_shutdown_enabled = enabled;
	uint8_t marker = thermalShutdownMarkerForEnabled(enabled);
	g_ee_mgr.updateEEPROMVar(Thermal_Shutdown_Enabled_Marker, (void *)&marker);

	sampleTemperatureNow();
}

static void sendRfCalibrationStatus(void)
{
	const Frequency_Hz frequency_hz = txGetAppliedCalibrationFrequency();
	const int32_t correction_ppb = txGetCalibrationCorrectionPpb();
	const int32_t offset_hz = txGetCalibrationOffsetHz();
	sprintf(g_tempStr, "* FRE C=%ld Hz (%ld ppb)\n", (long)offset_hz, (long)correction_ppb);
	sb_send_string(g_tempStr);
	if(txCalibrationCarrierActive())
	{
		sprintf(g_tempStr, "* Calibration carrier active: %lu Hz\n", (unsigned long)frequency_hz);
		sb_send_string(g_tempStr);
	}
}

/* Handle the calibration-only FRE extensions before the normal 80 m parser.
 * These commands are intentionally excluded from clone traffic because both
 * the correction and its measurement carrier belong to one physical unit. */
static bool handleRfCalibrationCommand(SerialbusRxBuffer *sb_buff)
{
	const char *selector = sb_buff->fields[SB_FIELD1];
	const char *value = sb_buff->fields[SB_FIELD2];

	if(strcmp(selector, "CF") == 0)
	{
		if(*value)
		{
			Frequency_Hz frequency_hz;
			if(!rfCalibrationParseFrequencyHz(value, &frequency_hz))
			{
				sb_send_string((char *)"* Error: FRE CF requires a whole-Hz kHz or MHz value (8 kHz to 160 MHz)\n");
				return true;
			}

			if(eventRunning())
			{
				sb_send_string((char *)"* Error: Stop event before RF calibration\n");
				return true;
			}

			const Frequency_Hz previous_frequency_hz = txGetCalibrationFrequency();
			if(txSetCalibrationFrequency(frequency_hz) || txStartCalibrationCarrier())
			{
				/* A failed retune restores the prior hardware carrier internally;
				 * restore its volatile selection here as the command rollback. */
				txSetCalibrationFrequency(previous_frequency_hz);
				sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
				return true;
			}

			/* Persist only after the exact carrier was programmed successfully. */
			Frequency_Hz saved_frequency_hz = txGetCalibrationFrequency();
			g_ee_mgr.updateEEPROMVar(Calibration_Frequency, (void *)&saved_frequency_hz);
		}

		sprintf(g_tempStr, "* FRE CF=%lu Hz (saved; carrier %s)\n",
		        (unsigned long)txGetCalibrationFrequency(),
		        txCalibrationCarrierActive() ? "active" : "inactive");
		sb_send_string(g_tempStr);
		return true;
	}

	if(strcmp(selector, "C") != 0)
		return false;

	if(!*value)
	{
		sendRfCalibrationStatus();
		return true;
	}

	if(strcmp(value, "X") == 0)
	{
		if(txExitCalibrationCarrier())
			sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
		else
			sb_send_string((char *)"* RF calibration carrier exited\n");
		return true;
	}

	if(eventRunning())
	{
		sb_send_string((char *)"* Error: Stop event before RF calibration\n");
		return true;
	}

	int32_t offset_hz;
	int32_t correction_ppb;
	if(!rfCalibrationParseOffsetHz(value, &offset_hz) ||
	   !rfCalibrationCorrectionForOffsetHz(txGetCalibrationFrequency(), offset_hz, &correction_ppb))
	{
		sb_send_string((char *)"* Error: Invalid RF calibration offset\n");
		return true;
	}

	if(txApplyCalibrationOffsetHz(offset_hz))
	{
		sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
		return true;
	}

	/* Persist only after the corrected carrier was programmed successfully. */
	g_ee_mgr.updateEEPROMVar(Si5351_Correction, (void *)&correction_ppb);
	sendRfCalibrationStatus();
	return true;
}

/**
 * Consume and handle all pending serialbus commands.
 *
 * This foreground dispatcher parses each queued command message, updates
 * persistent/runtime state as requested, and emits the associated reply
 * traffic once the command has been applied.
 */
void __attribute__((optimize("O0"))) handleSerialBusMsgs()
// void handleSerialBusMsgs()
{
	SerialbusRxBuffer *sb_buff;

	while((sb_buff = nextFullSBRxBuffer()))
	{
		bool suppressResponse = false;

		/* Any live serial interaction should keep the unit awake and show that the
		 * foreground is still actively servicing commands.
		 */
		atomic_max_u16(&g_evteng_sleepshutdown_seconds, 300U);
		LEDS.blink(LEDS_NO_CHANGE, true);

		SBMessageID msg_id = sb_buff->id;

		/* Dispatch each protocol message type to the matching foreground handler. */
		switch(msg_id)
		{
			case SB_MODE_MESH:
			{
				char c1 = (sb_buff->fields[SB_FIELD1][0]);

				if(c1 == '1')
				{
					g_meshmode = true;
					serialbus_set_rx_mesh_mode(true);
				}
				else
				{
					g_meshmode = false;
					serialbus_set_rx_mesh_mode(false);
				}
			}
			break;

			case SB_MESSAGE_RESET:
			{
				resetWithoutRecovery();
			}
			break;

			case SB_MESSAGE_UPDATE:
			{
				sb_send_string((char *)"* Bootloader update mode\n");
				while(util_delay_ms(750) && serialbusTxInProgress())
				{
				}
				GPR.GPR1 = SIGNALSLINGER_BOOT_APP_UPDATE_REQUEST;
				resetWithoutRecovery();
			}
			break;

			case SB_MESSAGE_INFO:
			{
				sendFirmwareInfo();
			}
			break;

			case SB_MESSAGE_HARDWARE_FAULTS:
			{
				if(sb_buff->fields[SB_FIELD1][0] == 'C')
				{
					clearHardwareFaultHistory();
					if(g_hardware_error & (int)HARDWARE_NO_RTC) recordDetectedHardwareFault(HARDWARE_FAULT_RTC);
					if(g_hardware_error & (int)HARDWARE_NO_SI5351) recordDetectedHardwareFault(HARDWARE_FAULT_TRANSMITTER);
				}
				else if(sb_buff->fields[SB_FIELD1][0] != '\0')
				{
					sb_send_string((char *)"* Err: HWF [C]\n");
					break;
				}
				reportHardwareFaultHistory();
			}
			break;

			case SB_MESSAGE_UI_DIAGNOSTICS:
			{
				char command = sb_buff->fields[SB_FIELD1][0];
				if(handleUiBenchCommand(command, sb_buff->fields[SB_FIELD2]))
				{
					// Diagnostic command handled, including explicit argument errors.
				}
				else if(command == 'S')
				{
					reportUiDiagnostics();
				}
				else if(command == 'C')
				{
					clearCloneUiLatch();
					sb_send_master_string((char *)"* UI C\n");
				}
				else if(command == 'P')
				{
					if(injectUiButtonPresses(sb_buff->fields[SB_FIELD2]))
					{
						sb_send_master_string((char *)"* UI P\n");
					}
					else
					{
						sb_send_master_string((char *)"* Err: UI [S|C|P n|D|B samples|T [seconds]]\n");
					}
				}
				else
				{
					sb_send_master_string((char *)"* Err: UI [S|C|P n|D|B samples|T [seconds]]\n");
				}
			}
			break;

			case SB_MESSAGE_TEMPERATURE:
			{
				if(sb_buff->fields[SB_FIELD1][0] == 'H')
				{
					if(sb_buff->fields[SB_FIELD2][0] != '\0')
					{
						const char *setting = sb_buff->fields[SB_FIELD2];
						if((toupper((unsigned char)setting[0]) == 'O') &&
						   (toupper((unsigned char)setting[1]) == 'N') &&
						   (setting[2] == '\0'))
						{
							setThermalShutdownEnabled(true);
						}
						else if((toupper((unsigned char)setting[0]) == 'O') &&
						        (toupper((unsigned char)setting[1]) == 'F') &&
						        (toupper((unsigned char)setting[2]) == 'F') &&
						        (setting[3] == '\0'))
						{
							setThermalShutdownEnabled(false);
						}
						else
						{
							int8_t new_threshold = 0;
							if(!tryParseThermalShutdownThreshold(setting, &new_threshold))
							{
								if(!g_meshmode)
									sb_send_NewLine();
								sprintf(g_tempStr, "* Err: TMP H [ON|OFF|%d-%d]\n",
								        THERMAL_SHUTDOWN_THRESHOLD_MIN_C,
								        THERMAL_SHUTDOWN_THRESHOLD_MAX_C);
								sb_send_string(g_tempStr);
								break;
							}

							g_temperature_fresh_seconds = 0;
							g_thermal_shutdown_threshold = new_threshold;
							g_ee_mgr.updateEEPROMVar(Thermal_Shutdown_Threshold, (void *)&g_thermal_shutdown_threshold);

							sampleTemperatureNow();
						}
					}

					if(!g_meshmode)
						sb_send_NewLine();
					sendThermalShutdownEnabledLine();
					sendThermalShutdownThresholdLine();
				}
				else if(sb_buff->fields[SB_FIELD1][0] == 'R')
				{
					float reset_temperature = MINIMUM_VALID_TEMP - 1.;
					if(!g_meshmode)
						sb_send_NewLine();

					if(sb_buff->fields[SB_FIELD2][0] == '\0')
					{
						sb_send_string((char *)"* TMP R\n");
					}
					else if(sb_buff->fields[SB_FIELD2][0] == 'X')
					{
						if(resetProcessorTemperatureExtremesToCurrent(&reset_temperature))
						{
							sb_send_string((char *)"* Temperature extremes reset\n");
							sendTemperatureReportLine("Max Temp", reset_temperature);
							sendTemperatureReportLine("Min Temp", reset_temperature);
						}
						else
						{
							sb_send_string((char *)"* Err: temperature not available\n");
						}
					}
					else if(sb_buff->fields[SB_FIELD2][0] == 'E')
					{
						if(resetProcessorMaxEverTemperatureToCurrent(&reset_temperature))
						{
							sb_send_string((char *)"* Max Ever reset\n");
							sendTemperatureReportLine("Max Ever", reset_temperature);
							sendTemperatureReportLine("Max Temp", reset_temperature);
						}
						else
						{
							sb_send_string((char *)"* Err: temperature not available\n");
						}
					}
					else
					{
						sb_send_string((char *)"* Err: TMP R [X|E]\n");
					}
				}
				else if(sb_buff->fields[SB_FIELD1][0] != '\0')
				{
					if(!g_meshmode)
						sb_send_NewLine();
					sb_send_string((char *)"* Err: TMP [H [ON|OFF|n]|R [X|E]]\n");
				}
				else
				{
					sampleTemperatureNow();
					float processor_max_ever_temperature = atomic_read_float(&g_processor_max_ever_temperature);
					float processor_max_temperature = atomic_read_float(&g_processor_max_temperature);
					float processor_temperature = atomic_read_float(&g_processor_temperature);
					float processor_min_temperature = atomic_read_float(&g_processor_min_temperature);

					if(!g_meshmode)
						sb_send_NewLine();
					sendTemperatureReportLine("Max Ever", processor_max_ever_temperature);
					sendTemperatureReportLine("Max Temp", processor_max_temperature);
					sendTemperatureReportLine("Temp", processor_temperature);
					sendTemperatureReportLine("Min Temp", processor_min_temperature);
					sendThermalShutdownEnabledLine();
					sendThermalShutdownThresholdLine();
				}
			}
			break;

			case SB_MESSAGE_SET_FOX:
			{
				atomic_write_u16(&g_report_settings_countdown, 0);
				int c1 = (int)(sb_buff->fields[SB_FIELD1][0]);
				int c2 = (int)(sb_buff->fields[SB_FIELD1][1]);

				if(c1)
				{
					/* Interpret the compact serial FOX selector in the context of the
					 * currently selected event type.
					 */
					if(c1 == 'B')
					{
						c1 = BEACON;
					}
					else if(g_event == EVENT_FOXORING)
					{
						if((c1 == '1') && (c2 == '\0'))
						{
							c1 = FOXORING_FOX1;
						}
						else if((c1 == '2') && (c2 == '\0'))
						{
							c1 = FOXORING_FOX2;
						}
						else if((c1 == 'F') || (c1 == 'T'))
						{
							c1 = FREQUENCY_TEST_BEACON;
						}
						else
						{
							c1 = FOXORING_FOX3;
						}
					}
					else if(g_event == EVENT_SPRINT)
					{
						if((c1 == 'S') && (c2 == '\0'))
						{
							c1 = SPECTATOR;
						}
						else if(c2 == 'F')
						{
							if(c1 == '1')
							{
								c1 = SPRINT_F1;
							}
							else if(c1 == '2')
							{
								c1 = SPRINT_F2;
							}
							else if(c1 == '3')
							{
								c1 = SPRINT_F3;
							}
							else if(c1 == '4')
							{
								c1 = SPRINT_F4;
							}
							else if(c1 == '5')
							{
								c1 = SPRINT_F5;
							}
						}
						else
						{
							if(c1 == '1')
							{
								c1 = SPRINT_S1;
							}
							else if(c1 == '2')
							{
								c1 = SPRINT_S2;
							}
							else if(c1 == '3')
							{
								c1 = SPRINT_S3;
							}
							else if(c1 == '4')
							{
								c1 = SPRINT_S4;
							}
							else if(c1 == '5')
							{
								c1 = SPRINT_S5;
							}
						}
					}
					else if(g_event == EVENT_CLASSIC)
					{
						if(c1 == '1')
						{
							c1 = FOX_1;
						}
						else if(c1 == '2')
						{
							c1 = FOX_2;
						}
						else if(c1 == '3')
						{
							c1 = FOX_3;
						}
						else if(c1 == '4')
						{
							c1 = FOX_4;
						}
						else if(c1 == '5')
						{
							c1 = FOX_5;
						}
					}
					else
					{
						c1 = USE_CURRENT_FOX;
					}

					if((c1 >= BEACON) && (c1 < USE_CURRENT_FOX))
					{
						Fox_t holdFox = (Fox_t)c1;
						persistFoxSettingForCurrentEvent(holdFox);

						if(holdFox != getFoxSetting())
						{
							if(!g_cloningInProgress)
							{
								cancelManualTransientState();
							}

							fox_setting_current_slot_write_atomic(holdFox);
							setupForFox(holdFox, START_EVENT_WITH_STARTFINISH_TIMES);

							if(!g_cloningInProgress)
							{
								/* If an event is already active, apply the new fox selection
								 * immediately instead of waiting for the next scheduled start.
								 */
								if(g_evteng_event_enabled) // try to update an event already in progress
								{
									if(eventIsScheduledToRun(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch))
									{
										g_event_launched_by_user_action = false;
										startEventUsingRTC();
									}
									else
									{
										g_sleepType = SLEEP_FOREVER;
										startEventNow(true); // Immediately start the event
									}
								}
							}
						}
					}
				} /* if(c1) */

				if(!fox2Text(g_tempStr, getFoxSetting()))
				{
					char buf[TEMP_STRING_SIZE];
					strncpy(buf, g_tempStr, TEMP_STRING_SIZE);
					sprintf(g_tempStr, "* Fox:%s\n", buf);

					if(!g_meshmode)
					{
						sb_send_NewLine();
					}

					sb_send_string(g_tempStr);
				}
			}
			break;

			case SB_MESSAGE_SLP:
			{
				atomic_write_u16(&g_report_settings_countdown, 0);
				if(sb_buff->fields[SB_FIELD1][0])
				{
					if(sb_buff->fields[SB_FIELD1][0] == '0')
					{
						g_sleepType = SLEEP_AFTER_EVENT;
					}
					else if(sb_buff->fields[SB_FIELD1][0] == '1')
					{
						g_evteng_event_enabled = loadedEventShouldBeEnabled(); // Set sleep type based on current event settings
					}
					else
					{
						//						g_sleepType = SLEEP_FOREVER;
						atomic_write_u16(&g_evteng_sleepshutdown_seconds, 3);
					}
				}
				else
				{
					//					g_sleepType = SLEEP_FOREVER;
					g_go_to_sleep_now = true;
				}
			}
			break;

			case SB_MESSAGE_TX_FREQ:
			{
				uint8_t printFreq = 0;
				atomic_write_u16(&g_report_settings_countdown, 0);
				if(!g_cloningInProgress && handleRfCalibrationCommand(sb_buff))
					break;

				char freqTier = sb_buff->fields[SB_FIELD1][0];
				char buf[TEMP_STRING_SIZE];
				Frequency_Hz previousFrequency = getFrequencySetting();

				if(freqTier)
				{
					Frequency_Hz f;
					if(g_cloningInProgress)
					{
						/* Clone traffic names the destination frequency slot explicitly in
						 * field 1 and sends the normalized frequency text in field 2.
						 */
						if(!frequencyVal(sb_buff->fields[SB_FIELD2], &f))
						{
							if(freqTier == 'L')
							{
								persistFrequencyValue(Frequency_Low, f);
							}
							else if(freqTier == 'M')
							{
								persistFrequencyValue(Frequency_Med, f);
							}
							else if(freqTier == 'H')
							{
								persistFrequencyValue(Frequency_Hi, f);
							}
							else if(freqTier == 'B')
							{
								persistFrequencyValue(Frequency_Beacon, f);
							}
							else
							{
								persistFrequencyValue(Frequency, f);
							}

							g_event_checksum += f;
							refreshCurrentFrequencySetting(previousFrequency, true);

							sb_send_string((char *)"FRE\n");
							atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
						}
					}
					else if(!frequencyVal(sb_buff->fields[SB_FIELD2], &f)) // set freq based on first argument
					{
						/* Local interactive commands can target an explicit slot such as
						 * low/med/high/beacon.
						 */
						if((freqTier == '1') || (freqTier == 'L'))
						{
							persistFrequencyValue(Frequency_Low, f);
							printFreq = 1;
						}
						else if((freqTier == '2') || (freqTier == 'M'))
						{
							persistFrequencyValue(Frequency_Med, f);
							printFreq = 2;
						}
						else if((freqTier == '3') || (freqTier == 'H'))
						{
							persistFrequencyValue(Frequency_Hi, f);
							printFreq = 3;
						}
						else if(freqTier == 'B')
						{
							persistFrequencyValue(Frequency_Beacon, f);
							printFreq = 4;
						}

						if(printFreq && refreshCurrentFrequencySetting(previousFrequency, true))
						{
							sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
						}
					}
					else if(!frequencyVal(sb_buff->fields[SB_FIELD1], &f)) // set freq based on current EVT and FOX
					{
						/* A single-argument FRE command applies to whichever stored
						 * frequency is currently relevant to the active event/fox.
						 */
						if(getFoxSetting() == BEACON)
						{
							persistFrequencyValue(Frequency_Beacon, f);
							printFreq = 4;
						}
						else if(g_event == EVENT_FOXORING)
						{
							if(getFoxSetting() == FOXORING_FOX1)
							{
								persistFrequencyValue(Frequency_Low, f);
								printFreq = 1;
							}
							else if(getFoxSetting() == FOXORING_FOX2)
							{
								persistFrequencyValue(Frequency_Med, f);
								printFreq = 2;
							}
							else if(getFoxSetting() == FOXORING_FOX3)
							{
								persistFrequencyValue(Frequency_Hi, f);
								printFreq = 3;
							}
						}
						else if(g_event == EVENT_SPRINT)
						{
							if((getFoxSetting() >= SPRINT_S1) && (getFoxSetting() <= SPRINT_S5))
							{
								persistFrequencyValue(Frequency_Low, f);
								printFreq = 1;
							}
							else if(getFoxSetting() == SPECTATOR)
							{
								persistFrequencyValue(Frequency_Med, f);
								printFreq = 2;
							}
							else if((getFoxSetting() >= SPRINT_F1) && (getFoxSetting() <= SPRINT_F5))
							{
								persistFrequencyValue(Frequency_Hi, f);
								printFreq = 3;
							}
						}
						else if(g_event == EVENT_CLASSIC)
						{
							persistFrequencyValue(Frequency_Low, f);
							printFreq = 1;
						}
						else // No event set
						{
							persistFrequencyValue(Frequency, f);
							printFreq = 5;
						}

						if(printFreq && refreshCurrentFrequencySetting(previousFrequency, true))
						{
							sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
						}
					}
					else // neither field contains a valid frequency
					{
						if(!sb_buff->fields[SB_FIELD2][0]) // no second argument
						{
							if((freqTier == '1') || (freqTier == 'L'))
							{
								printFreq = 1;
							}
							else if((freqTier == '2') || (freqTier == 'M'))
							{
								printFreq = 2;
							}
							else if((freqTier == '3') || (freqTier == 'H'))
							{
								printFreq = 3;
							}
							else // if(freqTier == 'B')
							{
								printFreq = 4;
							}
						}
						else
						{
							printFreq = 6;
						}
					}
				}
				else
				{
					printFreq = 5;
				}

				if(!g_cloningInProgress)
				{
					if(printFreq && !g_meshmode)
						sb_send_NewLine();

					switch(printFreq)
					{
						case 0:
						{
						}
						break;

						case 1:
						{
							frequencyString(buf, g_frequency_low);
							sprintf(g_tempStr, "* FRE 1=%s\n", buf);
						}
						break;

						case 2:
						{
							frequencyString(buf, g_frequency_med);
							sprintf(g_tempStr, "* FRE 2=%s\n", buf);
						}
						break;

						case 3:
						{
							frequencyString(buf, g_frequency_hi);
							sprintf(g_tempStr, "* FRE 3=%s\n", buf);
						}
						break;

						case 4:
						{
							frequencyString(buf, g_frequency_beacon);
							sprintf(g_tempStr, "* FRE B=%s\n", buf);
						}
						break;

						case 5:
						{
							frequencyString(buf, getFrequencySetting());
							sprintf(g_tempStr, "* FRE=%s\n", buf);
						}
						break;

						default:
						{
							sprintf(g_tempStr, "* 3500 kHz < FRE < 4000 kHz\n");
						}
					}

					sb_send_string(g_tempStr);
				}
			}
			break;

			case SB_MESSAGE_PATTERN:
			{
				atomic_write_u16(&g_report_settings_countdown, 0);
				if(g_cloningInProgress)
				{
					/* Clone-mode pattern payloads contribute to the running checksum and
					 * are acknowledged immediately as part of the multi-message clone exchange.
					 */
					if(sb_buff->fields[SB_FIELD1][0] && sb_buff->fields[SB_FIELD2][0])
					{
						int len = MIN(MAX_PATTERN_TEXT_LENGTH, strlen(sb_buff->fields[SB_FIELD2]));

						for(int i = 0; i < len; i++)
						{
							g_event_checksum += sb_buff->fields[SB_FIELD2][i];
						}

						sb_send_string((char *)"PAT\n");
						atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					}
				}
				else
				{
					/* Outside clone mode, PAT only edits or reports the foxoring pattern
					 * text stored in EEPROM.
					 */
					if(!g_meshmode)
						sb_send_NewLine();

					if(sb_buff->fields[SB_FIELD1][0])
					{
						if(strlen(sb_buff->fields[SB_FIELD1]) <= MAX_PATTERN_TEXT_LENGTH)
						{
							if(g_event == EVENT_FOXORING)
							{
								strncpy(g_tempStr, sb_buff->fields[SB_FIELD1], MAX_PATTERN_TEXT_LENGTH);
								messages_text_slot_write_atomic(FOXORING_PATTERN_TEXT, g_tempStr, strlen(g_tempStr));
								g_ee_mgr.updateEEPROMVar(Foxoring_pattern_text, g_messages_text[FOXORING_PATTERN_TEXT]);

								Fox_t fox = getFoxSetting();
								if((fox == FOXORING_FOX1) || (fox == FOXORING_FOX2) || (fox == FOXORING_FOX3))
								{
									refreshActiveAutomatedPattern();
								}

								sb_send_string((char *)"* PAT:");
								sb_send_string(g_tempStr);
								sb_send_NewLine();
							}
							else
							{
								sb_send_string((char *)"* Ignored. Must set EVT F\n");
							}
						}
						else
						{
							sb_send_string((char *)"* Illegal pattern\n");
						}
					}
					else
					{
						strncpy(g_tempStr, g_messages_text[FOXORING_PATTERN_TEXT], MAX_PATTERN_TEXT_LENGTH);
						sb_send_string((char *)"* PAT:");
						sb_send_string(g_tempStr);
						sb_send_NewLine();
					}
				}
			}
			break;

			case SB_MESSAGE_KEY:
			{
				atomic_write_u16(&g_report_settings_countdown, 0);

				if(g_device_enabled)
				{
					if(sb_buff->fields[SB_FIELD1][0])
					{
						if(sb_buff->fields[SB_FIELD1][0] == '0')
						{
							noteSessionStopped(REASON_USER);
							cancelManualTransientState();
							atomic_write_u16(&g_key_down_countdown, 0);
							g_foreground_reset_after_keydown = true;
							if(!g_meshmode)
								sb_send_NewLine();
							sb_send_string((char *)"* KEY UP\n");
						}
						else if(sb_buff->fields[SB_FIELD1][0] == '1')
						{
							cancelManualTransientState();
							setupForFox(USE_CURRENT_FOX, START_NOTHING); // Stop any running event

							if(syncCurrentFrequencySetting(true))
							{
								sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
							}

							if(!txIsInitialized())
							{
								if(!powerToTransmitter(g_device_enabled))
								{
									sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
								}
							}

							atomic_write_u16(&g_key_down_countdown, 9000);
							LEDS.init();
							LEDS.setRed(ON);
							keyTransmitter(ON);
							if(!g_meshmode)
								sb_send_NewLine();
							sb_send_string((char *)"* KEY DOWN\n");

							atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300); // Shut things down after 5 minutes
						}
					}
				}
				else
				{
					sb_send_string(TEXT_DEVICE_DISABLED_TXT);
				}
			}
			break;

			case SB_MESSAGE_GO:
			{
				if(g_cloningInProgress || g_isMaster)
					break;

				atomic_write_u16(&g_report_settings_countdown, 0);

				if(g_device_enabled)
				{
					char arg = sb_buff->fields[SB_FIELD1][0];

					if(arg)
					{
						/* GO commands that take immediate control should cancel any
						 * temporary key/demo/manual state first.
						 */
						if((arg == '0') || (arg == '1') || (arg == '2'))
						{
							cancelManualTransientState();
						}

						/* GO manipulates only the currently loaded event window; it does not
						 * rewrite the saved EEPROM event definition.
						 */
						if(arg == '0') /* Stop an event in progress. Resume countdown to any future event */
						{
							suspendEvent(REASON_USER); // Stop any running event and initialize loaded event engine settings
							setupForFox(USE_CURRENT_FOX, START_NOTHING);
							g_frequency_to_test = NUMBER_OF_TEST_FREQUENCIES;
							g_event_launched_by_user_action = false;
							atomic_write_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, 0, 0); // Allow the transmitter to sleep forever
						}
						else if(arg == '1') /* Start the event, syncing to the top of the hour */
						{
							g_event_canceled_by_user = false;
							g_event_launched_by_user_action = true;
							suspendEvent(); // Stop any running event and initialize loaded event engine settings
							startSyncdEventNow(true);
						}
						else if(arg == '2') /* Start the event at the programmed start time */
						{
							g_event_canceled_by_user = false;
							g_event_launched_by_user_action = false;
							suspendEvent();                 // Stop any running event and initialize loaded event engine settings
							g_evteng_event_enabled = false; /* Disable an event currently underway */
							startEventUsingRTC();
						}
						// 						else if(arg == '3')  /* Start the event immediately with transmissions starting now */
						// 						{
						// 							g_event_launched_by_user_action = true;
						// 							suspendEvent(); // Stop any running event and initialize loaded event engine settings
						// 							if(!powerToTransmitter(g_device_enabled))
						// 							{
						// 								sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
						// 							}
						//  							setupForFox(USE_CURRENT_FOX, START_TRANSMISSIONS_NOW);
						// 						}
						else
						{
							sb_send_string((char *)"*err\n");
						}
					}

					char c[12];
					event2Text(c, g_event);
					if(!arg)
						arg = '?';

					if(eventRunning())
					{
						if(g_evteng_run_event_until_canceled)
						{
							sprintf(g_tempStr, "* GO %c:%s; Running Forever", arg, c);
						}
						else
						{
							sprintf(g_tempStr, "* GO %c:%s; %s", arg, c, g_foreground_start_event ? "Starting" : "Running");
						}
					}
					else
					{
						time_t loaded_start_epoch;
						time_t loaded_finish_epoch;
						atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
						if(eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch))
						{
							sprintf(g_tempStr, "* GO %c:%s; Scheduled", arg, c);
						}
						else
						{
							sprintf(g_tempStr, "* GO %c:%s; Stopped", arg, c);
						}
					}

					if(!g_meshmode)
					{
						sb_send_NewLine();
					}

					sb_send_string(g_tempStr);
					sb_send_NewLine();
				}
				else
				{
					sb_send_string(TEXT_DEVICE_DISABLED_TXT);
				}
			}
			break;

			case SB_MESSAGE_SET_STATION_ID:
			{
				atomic_write_u16(&g_report_settings_countdown, 0);
				if(sb_buff->fields[SB_FIELD1][0])
				{
					int len = 0;

					/* The stored ID keeps a leading space so normal playback inserts a
					 * clean word break before the station identifier.
					 */
					if((sb_buff->fields[SB_FIELD1][0] == '\"') && (sb_buff->fields[SB_FIELD1][1] == '\"')) /* "" */
					{
						messages_text_slot_clear_atomic(STATION_ID);
					}
					else
					{
						strcpy(g_tempStr, " "); /* Add a Space before ID gets sent */
						strcat(g_tempStr, sb_buff->fields[SB_FIELD1]);

						if(sb_buff->fields[SB_FIELD2][0])
						{
							strcat(g_tempStr, " ");
							strcat(g_tempStr, sb_buff->fields[SB_FIELD2]);
						}

						len = MIN(MAX_PATTERN_TEXT_LENGTH, strlen(g_tempStr));
						messages_text_slot_write_atomic(STATION_ID, g_tempStr, len);
					}

					if(g_cloningInProgress)
					{
						for(int i = 0; i < len; i++)
						{
							g_event_checksum += g_messages_text[STATION_ID][i];
						}
					}
				}

				g_ee_mgr.updateEEPROMVar(StationID_text, g_messages_text[STATION_ID]);

				if(g_messages_text[STATION_ID][0])
				{
					atomic_write_u16(&g_time_needed_for_ID, timeNeededForID());
				}

				if(g_cloningInProgress)
				{
					sb_send_string((char *)"ID\n");
					atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
				}
				else
				{
					sprintf(g_tempStr, "* ID:%s\n", g_messages_text[STATION_ID]);

					if(!g_meshmode)
					{
						sb_send_NewLine();
					}

					sb_send_string(g_tempStr);
				}
			}
			break;

			case SB_MESSAGE_CODE_SETTINGS:
			{
				atomic_write_u16(&g_report_settings_countdown, 0);
				char c = sb_buff->fields[SB_FIELD1][0];
				char x = sb_buff->fields[SB_FIELD2][0];

				if(c)
				{
					if(isdigit(x))
					{
						uint8_t speed = atol(sb_buff->fields[SB_FIELD2]);

						/* Different code-speed slots apply to different Morse sources:
						 * station ID, normal event pattern, or foxoring pattern text.
						 */
						if(c == 'I')
						{
							g_evteng_id_codespeed = speed;
							g_ee_mgr.updateEEPROMVar(Id_codespeed, (void *)&g_evteng_id_codespeed);

							if(g_messages_text[STATION_ID][0])
							{
								atomic_write_u16(&g_time_needed_for_ID, timeNeededForID());
							}

							if(g_cloningInProgress)
							{
								g_event_checksum += speed;
								sb_send_string((char *)"SPD I\n");
							}
						}
						else if((c == 'F') && !g_cloningInProgress)
						{
							g_foxoring_pattern_codespeed = speed;
							g_ee_mgr.updateEEPROMVar(Foxoring_Pattern_Code_Speed, (void *)&g_foxoring_pattern_codespeed);
							if(g_evteng_event_commenced)
								g_evteng_code_throttle = throttleValue(getPatternCodeSpeed());
						}
						else if(c == 'F')
						{
							/* Clone sessions may still exchange SPD F for checksum/accounting,
							 * but they must not overwrite the target's locally stored foxoring speed.
							 */
							if(g_cloningInProgress)
							{
								g_event_checksum += speed;
								sb_send_string((char *)"SPD F\n");
							}
						}
						else if(c == 'P')
						{
							g_evteng_pattern_codespeed = speed;
							g_ee_mgr.updateEEPROMVar(Pattern_Code_Speed, (void *)&g_evteng_pattern_codespeed);

							if(g_evteng_event_commenced && !g_evteng_sending_station_ID && (g_event != EVENT_FOXORING))
							{
								g_evteng_code_throttle = throttleValue(getFoxCodeSpeed());
							}

							if(g_cloningInProgress)
							{
								g_event_checksum += speed;
								sb_send_string((char *)"SPD P\n");
							}
						}
						else
						{
							c = '\0';
							sprintf(g_tempStr, "* err\n");
						}
					}

					if(!g_cloningInProgress && c)
					{
						if(!g_meshmode)
						{
							sb_send_NewLine();
						}

						if(c == 'I')
						{
							sprintf(g_tempStr, "* ID SPD:%u WPM\n", g_evteng_id_codespeed);
						}
						else if(c == 'P')
						{
							sprintf(g_tempStr, "* PAT SPD:%u WPM\n", getFoxCodeSpeed());
						}
						else if(c == 'F')
						{
							sprintf(g_tempStr, "* FOX-O SPD:%u WPM\n", g_foxoring_pattern_codespeed);
						}

						sb_send_string(g_tempStr);
					}
				}
				else
				{
					sprintf(g_tempStr, "* err\n");
				}
			}
			break;

			case SB_MESSAGE_MASTER:
			{
				if(!g_meshmode)
				{
					/* MASTER is used both for explicit master-mode control and for the
					 * clone handshake between source and target units.
					 */
					if(sb_buff->fields[SB_FIELD1][0] == 'P') // Target receives clone command from source
					{
						/* Ignore repeated clone probes once a timed event has already been launched so an idle
						 * master cannot suspend and overwrite a target that is already running. */
						if(!atomic_read_u16(&g_send_clone_success_countdown) && !g_evteng_event_commenced)
						{
							if(!g_cloningInProgress)
							{
								invalidateWatchdogStamp();
								g_cloningInProgress = true;
								g_defer_cloned_event_start = false;
								cancelManualTransientState();
								suspendEvent();
								g_event_checksum = 0;
							}
							else
							{
								/* A duplicate discovery probe can arrive while the source is still
								 * waiting for our MAS S reply. Re-acknowledge without resetting the
								 * in-progress checksum or clone session state.
								 */
							}

							atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
							sb_send_string((char *)"MAS S\n");
						}
					}
					else if((sb_buff->fields[SB_FIELD1][0] == 'Q') && g_cloningInProgress)
					{
						uint32_t sum = atol(sb_buff->fields[SB_FIELD2]);
						if(sum == atomic_read_u32(&g_event_checksum))
						{
							/* Acknowledge the clone before restarting the event so the target
							 * stays in clone-safe parsing mode until the transfer fully completes. */
							sb_send_string((char *)"MAS ACK\n");
							atomic_write_u16(&g_send_clone_success_countdown, 18000);
							resumeLoadedEventAfterCloneExit(true);
						}
						else
						{
							resumeLoadedEventAfterCloneExit(false);
							sb_send_string((char *)"MAS NAK\n");
						}

						g_cloningInProgress = false;
						atomic_write_u16(&g_programming_countdown, 0);
					}
					else
					{
						if(sb_buff->fields[SB_FIELD1][0])
						{
							if((sb_buff->fields[SB_FIELD1][0] == 'M') || (sb_buff->fields[SB_FIELD1][0] == '1'))
							{
								invalidateWatchdogStamp();
								g_isMaster = true;
								atomic_write_u16(&g_evteng_sleepshutdown_seconds, 720); /* Never sleep while master; slave timeout starts after master ends */
								atomic_write_u16(&isMasterCountdownSeconds, 600);       /* Remain Master for 10 minutes */
							}
						}
					}
				}
			}
			break;

			case SB_MESSAGE_EVENT:
			{
				atomic_write_u16(&g_report_settings_countdown, 0);
				char eventNotice[TEMP_STRING_SIZE + 1];
				eventNotice[0] = '\0';
				if(g_cloningInProgress)
				{
					/* During cloning, the incoming event selector is validated before
					 * being acknowledged as part of the rolling checksum exchange.
					 */
					char c = sb_buff->fields[SB_FIELD1][0];
					Event_t requestedEvent;
					if(eventFromSerialArg(c, &requestedEvent))
					{
						g_event = requestedEvent;
						g_ee_mgr.updateEEPROMVar(Event_setting, (void *)&g_event);
						atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
						g_event_checksum += c;
						sb_send_string((char *)"EVT\n");
					}
					else
					{
						sb_send_string((char *)"* Err: EVT [C|F|S]\n");
					}
				}
				else
				{
					bool validArg = false;
					Event_t previousEvent = g_event;
					Event_t requestedEvent = g_event;

					if(sb_buff->fields[SB_FIELD1][0])
					{
						validArg = eventFromSerialArg(sb_buff->fields[SB_FIELD1][0], &requestedEvent);
					}

					if(validArg)
					{
						g_event = requestedEvent;
						/* Changing the event outside clone mode rebuilds the loaded event
						 * window and the active fox/pattern selection immediately.
						 */
						cancelManualTransientState();
						g_ee_mgr.updateEEPROMVar(Event_setting, (void *)&g_event);
						if((previousEvent != EVENT_CLASSIC) && (g_event == EVENT_CLASSIC))
						{
							alignSavedClassicStartTimeIfNeeded(eventNotice, sizeof(eventNotice));
						}
						if(!powerToTransmitter(g_device_enabled))
						{
							sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
						}
						reinitializeEventEngine();
						setupForFox(getFoxSetting(), START_EVENT_WITH_STARTFINISH_TIMES);
					}
					else if(sb_buff->fields[SB_FIELD1][0])
					{
						sb_send_string((char *)"* Err: EVT [C|F|S]\n");
					}
				}

				if(!g_cloningInProgress)
				{
					char buf[TEMP_STRING_SIZE];
					if(!g_meshmode)
					{
						sb_send_NewLine();
					}

					if(eventNotice[0])
					{
						sb_send_string(eventNotice);
					}

					if(!event2Text(g_tempStr, g_event))
					{
						strncpy(buf, g_tempStr, TEMP_STRING_SIZE);
						sprintf(g_tempStr, "* Event:%s\n", buf);
					}
					else
					{
						sprintf(g_tempStr, "* Event:err\n");
					}

					sb_send_string(g_tempStr);

					time_t now = time(null);
					if(g_event_launched_by_user_action)
					{
						if(!reportManualEventOutcome())
						{
							time_t loaded_finish_epoch = atomic_read_time(&g_evteng_loaded_finish_epoch);
							sb_send_string((char *)"* User launched. \n");
							if(g_evteng_run_event_until_canceled)
							{
								sb_send_string((char *)"* Running forever.\n");
							}
							else if(loaded_finish_epoch > now)
							{
								reportTimeTill(now, loaded_finish_epoch, "* Time remaining: ", NULL);
							}
							else
							{
								sb_send_string((char *)"* Config err 1\n");
							}

							int32_t on_the_air = atomic_read_i32(&g_evteng_on_the_air);
							if(on_the_air > 0)
							{
								sb_send_string((char *)"* On the air.\n");
							}
							else
							{
								sprintf(g_tempStr, "* On the air in %d seconds.\n", (int)-on_the_air);
								sb_send_string(g_tempStr);
							}

							if(!g_evteng_event_enabled)
							{
								sb_send_string((char *)"* Event interrupted!\n");
							}
						}
					}
					else if(eventIsScheduledToRun(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch))
					{
						time_t loaded_start_epoch = atomic_read_time(&g_evteng_loaded_start_epoch);
						time_t loaded_finish_epoch = atomic_read_time(&g_evteng_loaded_finish_epoch);
						reportTimeTill(now, loaded_start_epoch, "* Starts in: ", "* In progress\n");
						reportTimeTill(loaded_start_epoch, loaded_finish_epoch, "* Lasts: ", null);
						if(loaded_start_epoch < now)
						{
							reportTimeTill(now, loaded_finish_epoch, "* Time Remaining: ", NULL);
						}

						if(!g_evteng_event_enabled)
						{
							sb_send_string((char *)"* Event interrupted!\n");
						}
					}
					else
					{
						sb_send_string((char *)"* Not scheduled\n");
					}
					reportSessionHistory();
				}
			}
			break;

			case SB_MESSAGE_FUNCTION:
			{
				atomic_write_u16(&g_report_settings_countdown, 0);
				char fun = sb_buff->fields[SB_FIELD1][0];

				if(fun)
				{
					// 					if((fun == 'A') || (fun == (uint8_t)Function_ARDF_TX) || g_cloningInProgress)
					// 					{
					// 						g_function = Function_ARDF_TX;
					// 						g_ee_mgr.updateEEPROMVar(Function, (void*)&g_function);
					// 					}
					// 					else if((fun == 'Q') || (fun == (uint8_t)Function_QRP_TX))
					// 					{
					// 						g_function = Function_QRP_TX;
					// 						g_ee_mgr.updateEEPROMVar(Function, (void*)&g_function);
					// 					}
					// 					else if((fun == 'S') || (fun == (uint8_t)Function_Signal_Gen))
					// 					{
					// 						g_function = Function_Signal_Gen;
					// 						g_ee_mgr.updateEEPROMVar(Function, (void*)&g_function);
					//					}

					g_function = Function_ARDF_TX;
					g_ee_mgr.updateEEPROMVar(Function, (void *)&g_function);
				}

				if(g_cloningInProgress)
				{
					atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					g_event_checksum += 'A';
					sprintf(g_tempStr, "FUN A\n");
					sb_send_string(g_tempStr);
				}
				else
				{
					if(!g_meshmode)
						reportSettings();
				}
			}
			break;

			case SB_MESSAGE_CLOCK:
			{
				atomic_write_u16(&g_report_settings_countdown, 0);
				char f1 = sb_buff->fields[SB_FIELD1][0];

				/* CLK T is the primary wall-clock set/query command. */
				if(!f1 || f1 == 'T') /* Current time format "YYMMDDhhmmss" */
				{
					if((f1 == 'T') && sb_buff->fields[SB_FIELD2][0])
					{
						strncpy(g_tempStr, sb_buff->fields[SB_FIELD2], 12);
						time_t t;

						if(g_cloningInProgress)
						{
							t = atol(g_tempStr);
						}
						else
						{
							g_tempStr[12] = '\0';
							const char *tmp = completeTimeString(g_tempStr, null);
							if(tmp)
								strncpy(g_tempStr, tmp, 13);

							t = validateTimeString(g_tempStr, g_tempStr);

							if(!t)
							{
								sb_send_NewLine();
								sb_send_string(g_tempStr);
							}
						}

						if(t)
						{
							atomic_set_system_time(t, true);

							if(g_cloningInProgress)
							{
								atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
								g_event_checksum += t;
								sprintf(g_tempStr, "CLK T %lu\n", t);
								sb_send_string(g_tempStr);
							}
							else
							{
								/* A local clock correction can move the active event window
								 * backward or forward in time, so clear transient manual
								 * activity and then rebuild the loaded schedule against the
								 * corrected wall clock.
								 */
								bool pending_start_after_keydown = cancelManualTransientState();
								bool had_active_or_pending_event = g_evteng_event_commenced || g_evteng_event_enabled || pending_start_after_keydown;
								bool should_resume_loaded_event = resyncLoadedEventWindowAfterClockSet();

								if(had_active_or_pending_event)
								{
									/* CLK T should re-sync immediately, not after a stale keydown/demo timeout expires. */
									suspendEvent();
								}

								/* Re-sync the loaded event window to the new clock time, including backward
								 * corrections, so the scheduled multi-day window follows the corrected clock. */
								if(should_resume_loaded_event && !currentLoadedEventWindowCanceled())
								{
									startEventUsingRTC();
								}
								else if(had_active_or_pending_event && !currentLoadedEventWindowCanceled()) // keydown can imply a pending synced event start
								{
									startSyncdEventNow(true);
								}
								else
								{
									suspendEvent();
								}
							}
						}
					}

					if(!g_cloningInProgress)
					{
						char buf[TEMP_STRING_SIZE];
						if(!g_meshmode)
							sb_send_NewLine();

						time_t t = time(null);

						if(t < MINIMUM_VALID_EPOCH)
						{
							sprintf(g_tempStr, "* Time:not set\n");
						}
						else
						{
							sprintf(g_tempStr, "* Time:%s\n", convertEpochToTimeString(t, buf, TEMP_STRING_SIZE));
						}

						sb_send_string(g_tempStr);

						if(!f1)
						{
							char buf[TEMP_STRING_SIZE];
							time_t saved_start_epoch;
							time_t saved_finish_epoch;
							time_t loaded_start_epoch;
							time_t loaded_finish_epoch;
							atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &saved_start_epoch, &saved_finish_epoch);
							atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
							uint8_t days_remaining = scheduledDaysRemaining();
							bool effective_window_scheduled = false;
							bool show_effective_window = false;

							if(g_days_to_run > 1)
							{
								effective_window_scheduled = eventIsScheduledToRun(&loaded_start_epoch, &loaded_finish_epoch);
								show_effective_window = effective_window_scheduled &&
								                        ((loaded_start_epoch != saved_start_epoch) || (loaded_finish_epoch != saved_finish_epoch));
							}
							//							if(!g_meshmode) sb_send_NewLine();

							if(saved_start_epoch < MINIMUM_VALID_EPOCH)
							{
								sprintf(g_tempStr, "* Start:not set\n");
							}
							else
							{
								sprintf(g_tempStr, "* Start:%s\n", convertEpochToTimeString(saved_start_epoch, buf, TEMP_STRING_SIZE));
							}

							sb_send_string(g_tempStr);

							//							if(!g_meshmode) sb_send_NewLine();

							if(saved_finish_epoch < MINIMUM_VALID_EPOCH)
							{
								sprintf(g_tempStr, "* Finish:not set\n");
							}
							else
							{
								sprintf(g_tempStr, "* Finish:%s\n", convertEpochToTimeString(saved_finish_epoch, buf, TEMP_STRING_SIZE));
							}

							sb_send_string(g_tempStr);

							//							if(!g_meshmode) sb_send_NewLine();
							sprintf(g_tempStr, "* Days to run: %d\n", g_days_to_run);
							sb_send_string(g_tempStr);

							if(g_days_to_run > 1)
							{
								sprintf(g_tempStr, "* Days remaining: %d\n", days_remaining);
								sb_send_string(g_tempStr);

								if(show_effective_window)
								{
									sprintf(g_tempStr, "* Current window start:%s\n", convertEpochToTimeString(loaded_start_epoch, buf, TEMP_STRING_SIZE));
									sb_send_string(g_tempStr);
									sprintf(g_tempStr, "* Current window finish:%s\n", convertEpochToTimeString(loaded_finish_epoch, buf, TEMP_STRING_SIZE));
									sb_send_string(g_tempStr);
								}
								else if(!effective_window_scheduled && timeIsSet())
								{
									sb_send_string((char *)"* No remaining scheduled day window at the current time\n");
								}
							}
						}
					}
				}
				else if(f1 == 'S') /* Event start time */
				{
					bool explicitMirrorToFinish = false;

					if(sb_buff->fields[SB_FIELD2][0])
					{
						strncpy(g_tempStr, sb_buff->fields[SB_FIELD2], 12);
						time_t s;
						bool setSequalF = false;
						bool offsetFromCurrentTime = false;

						if(g_cloningInProgress)
						{
							s = atol(g_tempStr);
						}
						else
						{
							char msg[TEMP_STRING_SIZE + 1];
							char rawStartInput[13];
							msg[0] = '\0';
							strncpy(rawStartInput, g_tempStr, sizeof(rawStartInput) - 1);
							rawStartInput[sizeof(rawStartInput) - 1] = '\0';
							g_tempStr[12] = '\0';
							g_tempStr[11] = '0'; // start time seconds are always zero
							g_tempStr[10] = '0';

							if(g_tempStr[0] == '=')
							{
								s = atomic_read_time(&g_event_finish_epoch);
								setSequalF = true;
								explicitMirrorToFinish = true;
							}
							else if(g_tempStr[0] == '+')
							{
								offsetFromCurrentTime = true;
								s = time(null);
								resolveClockOffsetToEpoch(g_tempStr, s, null, true, HOUR, ((time_t)5 * MINUTE), &s, msg);
							}
							else
							{
								const char *tmp = completeTimeString_volatile(g_tempStr, &g_evteng_loaded_start_epoch);
								if(tmp)
									strncpy(g_tempStr, tmp, 13);
								s = validateTimeString(g_tempStr, &g_event_start_epoch, (g_event == EVENT_CLASSIC), msg, rawStartInput);
							}

							if(msg[0] != '\0')
							{
								sb_send_NewLine();
								sb_send_string(msg);
							}
						}

						if(s || g_cloningInProgress || explicitMirrorToFinish)
						{
							/* Updating the saved start time also refreshes the currently
							 * loaded event window used by the event engine.
							 */
							persistClockEpochValue(&g_evteng_loaded_start_epoch, &g_event_start_epoch, s, Event_start_epoch, (void *)&g_event_start_epoch);

							if(g_cloningInProgress)
							{
								acknowledgeClonedClockValue("CLK S\n", s);
							}
							else
							{
								/* If the user set a new start without explicitly setting a
								 * finish, preserve or synthesize a finish at least 24 hours
								 * later so the saved window remains valid.
								 */
								if(!setSequalF)
								{
									time_t event_start_epoch;
									time_t event_finish_epoch;
									atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &event_start_epoch, &event_finish_epoch);
									time_t new_finish_epoch = offsetFromCurrentTime ? (event_start_epoch + SECONDS_24H) : MAX(event_finish_epoch, (event_start_epoch + SECONDS_24H));
									persistClockEpochValue(&g_evteng_loaded_finish_epoch, &g_event_finish_epoch, new_finish_epoch, Event_finish_epoch, (void *)&g_event_finish_epoch);
								}

								if(explicitMirrorToFinish)
								{
									finalizeDisabledEventStartUpdate();
								}
								else
								{
									finalizeLocalClockUpdate();
								}
							}
						}
					}

					if(!g_cloningInProgress && !explicitMirrorToFinish)
					{
						char buf[TEMP_STRING_SIZE];
						time_t event_start_epoch = atomic_read_time(&g_event_start_epoch);
						if(!g_meshmode)
							sb_send_NewLine();

						if(event_start_epoch < MINIMUM_VALID_EPOCH)
						{
							sprintf(g_tempStr, "* Start:not set\n");
						}
						else
						{
							sprintf(g_tempStr, "* Start:%s\n", convertEpochToTimeString(event_start_epoch, buf, TEMP_STRING_SIZE));
						}

						sb_send_string(g_tempStr);
					}
				}
				else if(f1 == 'F') /* Event finish time */
				{
					bool explicitMirrorToStart = false;

					if(sb_buff->fields[SB_FIELD2][0])
					{
						strncpy(g_tempStr, sb_buff->fields[SB_FIELD2], 12);
						time_t f;

						if(g_cloningInProgress)
						{
							f = atol(g_tempStr);
						}
						else
						{
							g_tempStr[12] = '\0';

							if(g_tempStr[0] == '=')
							{
								f = atomic_read_time(&g_event_start_epoch);
								explicitMirrorToStart = true;
							}
							else if(g_tempStr[0] == '+')
							{
								resolveClockOffsetToEpoch(g_tempStr, atomic_read_time(&g_event_start_epoch), "* Err: Start not set!\n", false, 0, 0, &f, g_tempStr);
							}
							else
							{
								g_tempStr[11] = '0'; // finish time seconds are always zero
								g_tempStr[10] = '0';
								const char *tmp = completeTimeString_volatile(g_tempStr, &g_event_finish_epoch);
								if(tmp)
									strncpy(g_tempStr, tmp, 13);
								f = validateTimeString(g_tempStr, &g_event_finish_epoch, false, g_tempStr);
							}

							if(!f)
							{
								sb_send_NewLine();
								sb_send_string(g_tempStr);
							}
						}

						if(f || g_cloningInProgress || explicitMirrorToStart)
						{
							/* Finish-time changes update both the saved event definition and
							 * the currently loaded event-engine window.
							 */
							persistClockEpochValue(&g_evteng_loaded_finish_epoch, &g_event_finish_epoch, f, Event_finish_epoch, (void *)&g_event_finish_epoch);

							if(g_cloningInProgress)
							{
								acknowledgeClonedClockValue("CLK F\n", f);
							}
							else
							{
								if(explicitMirrorToStart)
								{
									finalizeDisabledEventStartUpdate();
								}
								else
								{
									finalizeLocalClockUpdate();
								}
							}
						}
					}

					if(!g_cloningInProgress && !explicitMirrorToStart)
					{
						char buf[TEMP_STRING_SIZE];
						time_t event_finish_epoch = atomic_read_time(&g_event_finish_epoch);
						if(!g_meshmode)
							sb_send_NewLine();

						if(event_finish_epoch < MINIMUM_VALID_EPOCH)
						{
							sprintf(g_tempStr, "* Finish:not set\n");
						}
						else
						{
							sprintf(g_tempStr, "* Finish:%s\n", convertEpochToTimeString(event_finish_epoch, buf, TEMP_STRING_SIZE));
						}

						sb_send_string(g_tempStr);
					}
				}
				else if(f1 == 'D') /* Run the event multiple days */
				{
					if(sb_buff->fields[SB_FIELD2][0])
					{
						strncpy(g_tempStr, sb_buff->fields[SB_FIELD2], 12);
						uint8_t days;

						if(only_digits((char *)g_tempStr))
						{
							days = atoi(g_tempStr);
						}
						else
						{
							days = g_days_to_run;
						}

						if(days > 1)
						{
							g_days_to_run = days;
						}
						else
						{
							g_days_to_run = 1;
						}

						/* Reset the day counter whenever the programmed multi-day length
						 * changes so scheduling restarts from day one of the new window.
						 */
						g_schedule_day_index = 0;

						g_ee_mgr.updateEEPROMVar(Days_to_run, (void *)&g_days_to_run);

						if(g_cloningInProgress)
						{
							sb_send_string((char *)"CLK D\n");
							atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
							g_event_checksum += g_days_to_run;
						}
						else
						{
							/* Changing the number of scheduled days can invalidate or move the
							 * current loaded window, so rebuild it and resume only if it still
							 * lands on a runnable day.
							 */
							bool pending_start_after_keydown = cancelManualTransientState();
							bool had_active_or_pending_event = g_evteng_event_commenced || g_evteng_event_enabled || pending_start_after_keydown;
							time_t event_start_epoch;
							time_t event_finish_epoch;
							atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &event_start_epoch, &event_finish_epoch);
							atomic_write_time(&g_event_finish_epoch, MIN(event_start_epoch + DAY - HOUR, event_finish_epoch));

							g_ee_mgr.updateEEPROMVar(Event_start_epoch, (void *)&g_event_start_epoch);
							g_ee_mgr.updateEEPROMVar(Event_finish_epoch, (void *)&g_event_finish_epoch);

							atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &event_start_epoch, &event_finish_epoch);
							bool should_resume_loaded_event = eventIsScheduledToRun(&event_start_epoch, &event_finish_epoch);
							atomic_write_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, event_start_epoch, event_finish_epoch);

							if(should_resume_loaded_event && !currentLoadedEventWindowCanceled())
							{
								startEventUsingRTC();
							}
							else if(had_active_or_pending_event || !should_resume_loaded_event)
							{
								suspendEvent();
							}
						}
					}

					if(!g_cloningInProgress)
					{
						if(!g_meshmode)
							sb_send_NewLine();
						sprintf(g_tempStr, "* Days to run: %d\n", g_days_to_run);
						sb_send_string(g_tempStr);
					}
				}
				else if(f1 == 'C' && !g_cloningInProgress) /* Clock calibration */
				{
					/* CLK C adjusts the RTC calibration trim without changing wall-clock time. */
					strncpy(g_tempStr, sb_buff->fields[SB_FIELD2], 12);
					uint16_t cal;

					cal = atoi(g_tempStr);
					RTC_set_calibration(cal);
				}
			}
			break;

			case SB_MESSAGE_BATTERY:
			{
				atomic_write_u16(&g_report_settings_countdown, 0);
				char txt[6];

				if(sb_buff->fields[SB_FIELD1][0] == 'T')
				{
					float v = atof(sb_buff->fields[SB_FIELD2]);

					if((v >= INT_BAT_CHARGE_THRESH_LOW_MIN) && (v <= INT_BAT_CHARGE_THRESH_LOW_MAX))
					{
						g_internal_voltage_low_threshold = v;
						g_ee_mgr.updateEEPROMVar(Voltage_threshold, (void *)&g_internal_voltage_low_threshold);
					}
					else
					{
						int16_t d1, d2;
						uint16_t f1, f2;
						float_to_parts_signed(INT_BAT_CHARGE_THRESH_LOW_MIN, &d1, &f1);
						float_to_parts_signed(INT_BAT_CHARGE_THRESH_LOW_MAX, &d2, &f2);
						sprintf(g_tempStr, "\n* Err: %d.%u V < thresh < %d.%u V\n", d1, f1, d2, f2);
						sb_send_string(g_tempStr);
					}
				}
				else if(sb_buff->fields[SB_FIELD1][0] == 'X')
				{
					char c = (char)sb_buff->fields[SB_FIELD2][0];
					bool updateStoredValue = false;
					bool should_reapply_controlled_power =
					    g_device_enabled &&
					    (g_foreground_enable_transmitter ||
					     get_V3V3_enable() ||
					     get_fet_driver() ||
					     txIsInitialized() ||
					     (g_evteng_event_enabled && (g_evteng_event_commenced || g_evteng_run_event_until_canceled)));

					/* BAT X selects how the external source is used: fully managed for
					 * transmit + charge, charge-only, or disabled/repurposed.
					 */
					if(c == '1') // Control the external battery to connect it for transmissions and internal battery charging
					{
						setDisableTransmissions(false);
						g_enable_external_battery_control = true;
						updateStoredValue = true;
					}
					else if(c == '2') // Control the external battery to connect it for charging the internal battery, but disable transmissions
					{
						noteSessionStopped(REASON_DEVICE_DISABLED);
						setDisableTransmissions(true);
						g_enable_external_battery_control = true;
						updateStoredValue = true;
					}
					else if(c != '\0') // On legacy hardware, repurpose the shared auxiliary switch for fan control instead of external-battery control.
					{
						setDisableTransmissions(false);
						g_enable_external_battery_control = false;
						updateStoredValue = true;
					}

					if(updateStoredValue)
					{
						ENTER_CRITICAL(battery_mode_change);
						cancelExternalBatteryFeedback();
						g_restart_conversions = true;
						setExtBatLoadSwitch(OFF, INITIALIZE_LS);
						EXIT_CRITICAL(battery_mode_change);
						g_ee_mgr.updateEEPROMVar(Enable_External_Battery_Control, (void *)&g_enable_external_battery_control);

						/* Reapply any active load-switch-controlled power path using the
						 * newly selected control policy.
						 */
						if(g_enable_external_battery_control && should_reapply_controlled_power)
						{
							powerToTransmitter(ON);
						}
					}
				}
				// 				else if(sb_buff->fields[SB_FIELD1][0] == 'B')
				// 				{
				// 					bool v = ((char)sb_buff->fields[SB_FIELD2][0] == '1');
				// 					g_enable_boost_regulator = v;
				// 					g_ee_mgr.updateEEPROMVar(Enable_Boost_Regulator, (void*)&g_enable_boost_regulator);
				// 				}

				// 				sprintf(g_tempStr, "\nBoost: %sabled\n", g_enable_boost_regulator ? "En":"Dis");
				// 				sb_send_string(g_tempStr);
				// A status request must not replace the last confirmed external-battery
				// measurement with zero while that battery is deliberately disconnected.
				// Keep its acquisition in the awake scheduler (including probe settling).
				ENTER_CRITICAL(battery_status_read);
				float internal_bat_voltage = readVoltage(ADCInternalBatteryVoltage);
				g_restart_conversions = true;
				float external_voltage = g_external_voltage;
				g_internal_bat_voltage = internal_bat_voltage;
				EXIT_CRITICAL(battery_status_read);
				float internal_voltage_low_threshold = atomic_read_float(&g_internal_voltage_low_threshold);

				if(!g_meshmode)
					sb_send_NewLine();

				dtostrf(internal_bat_voltage, 5, 1, txt);
				txt[5] = '\0';
				sprintf(g_tempStr, "* Int. Bat =%s Volts\n", txt);
				sb_send_string(g_tempStr);

				if(!g_meshmode)
				{
					dtostrf(internal_voltage_low_threshold, 5, 1, txt);
					txt[5] = '\0';
					sprintf(g_tempStr, "* thresh   =%s Volts\n", txt);
					sb_send_string(g_tempStr);
				}

				dtostrf(external_voltage, 5, 1, txt);
				txt[5] = '\0';
				sprintf(g_tempStr, "* Ext. Bat =%s Volts\n", txt);
				sb_send_string(g_tempStr);

				if(!g_meshmode)
				{
					sprintf(g_tempStr, "* Ext. Bat. Ctrl = %s\n", g_enable_external_battery_control ? "ON" : "OFF");
					sb_send_string(g_tempStr);
					sprintf(g_tempStr, "* Transmitter = %s\n", getDisableTransmissions() ? "Disabled" : "Enabled");
					sb_send_string(g_tempStr);
				}
			}
			break;

			case SB_MESSAGE_VER:
			{
				atomic_write_u16(&g_report_settings_countdown, 0);
				if(!g_cloningInProgress)
				{
					if(!g_meshmode)
					{
						sb_send_NewLine();
						sb_send_string((char *)"* ");
						sb_send_string((char *)PRODUCT_NAME_LONG);
						sb_send_NewLine();
					}

					sprintf(g_tempStr, "* SW Ver: %s HW Build: %s\n", SW_REVISION, hardwareBuildString());

					sb_send_string(g_tempStr);
					if(bootloaderHandoffInfoAvailable())
					{
						snprintf(g_tempStr, sizeof(g_tempStr), "* Bootloader: BL%u.%02u protocol %u\n",
						         g_bootloader_version_major, g_bootloader_version_minor, g_bootloader_protocol);
					}
					else
					{
						snprintf(g_tempStr, sizeof(g_tempStr), "* Bootloader: unknown\n");
					}
					sb_send_string(g_tempStr);
				}
			}
			break;

			case SB_MESSAGE_HELP:
			{
				atomic_write_u16(&g_report_settings_countdown, 0);
				if(!g_cloningInProgress && !g_meshmode)
				{
					reportSettings();
					sb_send_string(HELP_TEXT_TXT);
				}
			}
			break;

			case SB_CR_NO_DATA:
			{
				if(!g_cloningInProgress && !g_meshmode)
				{
					atomic_write_u16(&g_report_settings_countdown, 100);
				}
			}
			break;

			case SB_RX_CORRUPT:
			{
				sb_send_string((char *)"* Err: serial receive error; command ignored\n");
			}
			break;

			case SB_RX_IDLE_TIMEOUT:
			{
				suppressResponse = true;
				if(!g_cloningInProgress && !g_meshmode)
				{
					sb_send_NewLine();
					sb_send_NewPrompt();
				}
			}
			break;

			default:
			{
				if(!g_cloningInProgress && !atomic_read_u16(&g_report_settings_countdown) && !g_meshmode)
				{
					sb_send_string(HELP_TEXT_TXT);
				}

				atomic_write_u16(&g_report_settings_countdown, 0);
			}
			break;
		}

		sb_buff->id = SB_MESSAGE_EMPTY;
		/* Emit a fresh prompt after ordinary command handling once any deferred
		 * settings report has finished.
		 */
		if(!g_cloningInProgress && !suppressResponse && !atomic_read_u16(&g_report_settings_countdown) && !g_meshmode)
		{
			sb_send_NewLine();
			sb_send_NewPrompt();
		}
	}
}

/* Event activation, wake restoration, and LED-state helpers. */

/**
 * Decide whether the currently loaded event should be enabled right now.
 *
 * The helper inspects the loaded event window, current sleep plan, and any
 * user-cancel latch to decide whether the event engine should stay active and
 * what sleep state should be prepared next.
 *
 * @return true if the loaded event should remain enabled, false otherwise.
 */
bool __attribute__((optimize("O0"))) loadedEventShouldBeEnabled()
{
	if(transmitterThermallyBlocked()) {
		g_thermal_start_pending = !g_evteng_run_event_until_canceled && !g_event_launched_by_user_action;
		return false;
	}
	time_t loaded_start_epoch;
	time_t loaded_finish_epoch;
	time_t time_to_wake_up;

	if(g_evteng_run_event_until_canceled)
	{
		g_sleepType = SLEEP_AFTER_EVENT;
		return (true);
	}

	g_go_to_sleep_now = false;

	if(!eventIsScheduledToRun(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch)) /* A future event has not been set, and no event is scheduled to run right now */
	{
		g_sleepType = SLEEP_FOREVER;
		atomic_write_time(&g_time_to_wake_up, FOREVER_EPOCH);
		atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
		return (false);
	}

	loaded_start_epoch = atomic_read_time(&g_evteng_loaded_start_epoch);
	loaded_finish_epoch = atomic_read_time(&g_evteng_loaded_finish_epoch);
	time_to_wake_up = atomic_read_time(&g_time_to_wake_up);

	if(currentLoadedEventWindowCanceled())
	{
		if(eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch))
		{
			g_sleepType = SLEEP_AFTER_EVENT;
			atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
			return false;
		}
	}

	time_t now = time(null);
	int32_t dif = timeDif(now, loaded_start_epoch);

	/* If the device is already asleep between transmissions, avoid disturbing the
	 * established wake-up schedule for the next on-air slot.
	 */
	if(eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch))
	{
		if(g_sleepType == SLEEP_UNTIL_NEXT_XMSN)
		{
			if(time_to_wake_up > now)
			{
				return (true);
			}
		}
	}

	/* Wake slightly before the scheduled start so the transmitter can power up
	 * and settle before the event should begin.
	 */
	atomic_write_time(&g_time_to_wake_up, loaded_start_epoch - 15);

	if(dif >= -30)
	{
		if(!txIsInitialized() && !powerToTransmitter(g_device_enabled))
		{
			sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
			suspendEvent(REASON_DEVICE_DISABLED);
			return false;
		}
		g_sleepType = SLEEP_AFTER_EVENT;
		atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
		return (true);
	}

	g_sleepType = SLEEP_UNTIL_START_TIME;
	return (true);
}

/**
 * Convert a Morse speed in WPM into the event engine's throttle timing value.
 *
 * @param speed Morse speed in words per minute.
 * @return Throttle value used by the event engine timing loop.
 */
uint16_t throttleValue(uint8_t speed)
{
	float temp;
	speed = CLAMP(5, (int8_t)speed, 20);
	temp = (3544L / (uint16_t)speed) / 10L; /* tune numerator to achieve "PARIS " sent 8 times in 60 seconds at 8 WPM */
	return ((uint16_t)temp);
}

/**
 * Launch the currently loaded event window using its stored start/finish times.
 *
 * @return true if the event engine was launched successfully, false otherwise.
 */
bool __attribute__((optimize("O0"))) launchLoadedEvent(void)
{
	time_t loaded_start_epoch = atomic_read_time(&g_evteng_loaded_start_epoch);
	time_t loaded_finish_epoch = atomic_read_time(&g_evteng_loaded_finish_epoch);
	bool launched = activateEventEngineUsingCurrentSettings(loaded_start_epoch, loaded_finish_epoch);

	if(launched && !g_evteng_run_event_until_canceled && time(null) >= loaded_finish_epoch) {
		finishTimedEventIfExpired(time(null));
		return false;
	}
	if(launched)
	{
		g_evteng_event_enabled = loadedEventShouldBeEnabled();
		configRedLEDforEvent();
	}

	return launched && g_evteng_event_enabled;
}

/**
 * Activate the event engine using the supplied start and finish times.
 *
 * The helper validates the current timing, pattern, and frequency state, then
 * synchronizes the transmitter and event-engine countdowns so execution begins
 * either immediately or at the correct point within the current cycle.
 *
 * @param startTime Event start epoch.
 * @param finishTime Event finish epoch.
 * @return true if the event engine was configured successfully, false on invalid settings.
 */
bool activateEventEngineUsingCurrentSettings(time_t startTime, time_t finishTime)
{
	if(transmitterThermallyBlocked()) {
		g_thermal_start_pending = !g_evteng_run_event_until_canceled && !g_event_launched_by_user_action;
		return false;
	}
	time_t now = time(null);

	/* Make sure everything has been sanely initialized */
	if(!g_evteng_run_event_until_canceled)
	{
		if(now >= finishTime) return false;
		if(now < MINIMUM_VALID_EPOCH) /* The RTC has not been set */
		{
			return false;
		}

		if(!startTime)
		{
			return false;
		}

		if(startTime >= finishTime) /* Finish must be later than start */
		{
			return false;
		}
	}

	if(!g_evteng_on_air_seconds)
	{
		return false;
	}

	if(g_evteng_intra_cycle_delay_time > (g_evteng_off_air_seconds + g_evteng_on_air_seconds))
	{
		return false;
	}

	char *c = getCurrentPatternText();
	if(c[0] == '\0')
	{
		return false;
	}

	if((g_evteng_pattern_codespeed < MIN_CODE_SPEED_WPM) || (g_evteng_pattern_codespeed > MAX_CODE_SPEED_WPM))
	{
		return false;
	}

	if(g_messages_text[STATION_ID][0] != '\0')
	{
		if((!g_evteng_id_codespeed || !g_evteng_ID_period_seconds))
		{
			return false;
		}

		atomic_write_u16(&g_time_needed_for_ID, timeNeededForID());
	}
	else
	{
		atomic_write_u16(&g_time_needed_for_ID, 0);
	}

	if(syncCurrentFrequencySetting(true))
	{
		sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
	}

	if(getFoxSetting() == FREQUENCY_TEST_BEACON)
	{
		if(!powerToTransmitter(g_device_enabled))
		{
			sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
		}
		atomic_write_i32(&g_evteng_on_the_air, g_evteng_on_air_seconds);
		LEDS.init();
	}
	else if(!g_evteng_run_event_until_canceled && (finishTime < now)) /* the event has already finished */
	{
	}
	else
	{
		g_evteng_code_throttle = throttleValue(getFoxCodeSpeed());
		bool repeat = true;
		loadCurrentPatternMorse(&repeat, CALLER_AUTOMATED_EVENT);

		if(g_evteng_run_event_until_canceled)
		{
			/* "Run forever" mode enters the on-air phase immediately instead of
			 * waiting for a scheduled slot.
			 */
			atomic_write_i32(&g_evteng_on_the_air, g_evteng_on_air_seconds);
			atomic_write_int(&g_evteng_sendID_seconds_countdown, g_evteng_on_air_seconds - atomic_read_u16(&g_time_needed_for_ID));
			LEDS.blink(LEDS_RED_OFF);
			/* Publish the initialized immediate phase before the RTC can see an
			 * enabled run and replace it with the scheduled fox offset. */
			g_evteng_event_commenced = true;
			g_evteng_event_enabled = true;
			if(!powerToTransmitter(g_device_enabled))
			{
				sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
			}
		}
		else
		{
			int32_t dif = timeDif(now, startTime); /* returns arg1 - arg2 */

			if(dif >= 0)
			{
				bool turnOnTransmitter = false;
				int cyclePeriod = g_evteng_on_air_seconds + g_evteng_off_air_seconds;
				int secondsIntoCycle = dif % cyclePeriod;
				int timeTillTransmit = g_evteng_intra_cycle_delay_time - secondsIntoCycle;

				g_evteng_event_commenced = true;

				/* Align the event engine to the correct point within the current
				 * transmit/off-air cycle when the requested start time is already
				 * in the past.
				 */
				if(timeTillTransmit <= 0)
				{
					if(g_evteng_on_air_seconds <= -timeTillTransmit)
					{
						int32_t on_the_air = -(cyclePeriod + timeTillTransmit);
						atomic_write_i32(&g_evteng_on_the_air, on_the_air);
						if(!g_evteng_event_enabled)
						{
							atomic_write_int(&g_evteng_sendID_seconds_countdown, (g_evteng_on_air_seconds - on_the_air) - atomic_read_u16(&g_time_needed_for_ID));
						}
					}
					else
					{
						int32_t on_the_air = g_evteng_on_air_seconds + timeTillTransmit;
						atomic_write_i32(&g_evteng_on_the_air, on_the_air);
						turnOnTransmitter = true;

						if(!g_evteng_event_enabled)
						{
							uint16_t time_needed_for_id = atomic_read_u16(&g_time_needed_for_ID);
							if(time_needed_for_id < on_the_air)
							{
								atomic_write_int(&g_evteng_sendID_seconds_countdown, on_the_air - time_needed_for_id);
							}
						}
					}
				}
				else
				{
					atomic_write_i32(&g_evteng_on_the_air, -timeTillTransmit);
					if(!g_evteng_event_enabled)
					{
						atomic_write_int(&g_evteng_sendID_seconds_countdown, timeTillTransmit + g_evteng_on_air_seconds - atomic_read_u16(&g_time_needed_for_ID));
					}
				}

				/* Stay awake through the first resumed cycle once the event engine
				 * has been aligned to "now".
				 */
				atomic_write_time(&g_time_to_wake_up, now);
				g_sleepType = SLEEP_AFTER_EVENT;

				atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);

				if(!powerToTransmitter(turnOnTransmitter))
				{
					sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
					suspendEvent(REASON_DEVICE_DISABLED);
					return false;
				}

				atomic_write_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, startTime, finishTime);
				LEDS.init();
			}
			else
			{
				keyTransmitter(OFF);
				powerToTransmitter(OFF);
				atomic_write_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, startTime, finishTime);
				g_evteng_event_commenced = false;
				/* For a future start, keep the transmitter off and sleep until the
				 * normal pre-start wake-up point.
				 */
				atomic_write_time(&g_time_to_wake_up, (time_t)(startTime - 15));
				g_sleepType = SLEEP_UNTIL_START_TIME;
				atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
			}
		}
	}

	return true;
}

/**
 * Stop the current event immediately and leave the device in a non-running state.
 */
void suspendEvent(SessionReason reason)
{
	// A stop must take effect even if the next bus operation stalls.
	invalidateWatchdogStamp();
	noteSessionStopped(reason);
	g_thermal_start_pending = false;
	keyTransmitter(OFF);
	setupForFox(USE_CURRENT_FOX, START_NOTHING); // Stop any running event
	LEDS.setRed(OFF);
	g_evteng_event_enabled = false;            /* get things stopped immediately */
	atomic_write_i32(&g_evteng_on_the_air, 0); /* stop transmitting */
	g_evteng_event_commenced = false;          /* get things stopped immediately */
	g_evteng_run_event_until_canceled = false;
	atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
	reloadLoadedEventWindowFromSavedSettings();
	powerToTransmitter(OFF);
	g_sleepType = SLEEP_FOREVER; /* Prevent the clock from restarting an event that is in progress */
	configRedLEDforEvent();
}

/**
 * Start transmissions immediately without requiring the full timed-event schedule.
 *
 * @param configOverride true to bypass configuration-error blocking.
 */
void startTransmissionsNow(bool configOverride)
{
	ConfigurationState_t conf = clockConfigurationCheck(LOADED_SETTINGS);

	if(configOverride || (conf != CONFIGURATION_ERROR))
	{
		reinitializeEventEngine();

		setupForFox(USE_CURRENT_FOX, START_TRANSMISSIONS_NOW); /* Let the RTC start the event */
	}

	configRedLEDforEvent();
}

/**
 * Start an event immediately and keep it running until canceled.
 *
 * @param configOverride true to bypass configuration-error blocking.
 */
void startEventNow(bool configOverride)
{
	ConfigurationState_t conf = clockConfigurationCheck(LOADED_SETTINGS);

	if(configOverride || (conf != CONFIGURATION_ERROR))
	{
		reinitializeEventEngine();

		setupForFox(USE_CURRENT_FOX, START_EVENT_NOW_AND_RUN_FOREVER); /* Let the RTC start the event */
	}

	configRedLEDforEvent();
}

/**
 * Start a synchronized timed event immediately.
 *
 * @param configOverride true to bypass configuration-error blocking.
 */
void startSyncdEventNow(bool configOverride)
{
	ConfigurationState_t conf = clockConfigurationCheck(LOADED_SETTINGS);

	if(configOverride || (conf != CONFIGURATION_ERROR))
	{
		reinitializeEventEngine();

		setupForFox(USE_CURRENT_FOX, START_EVENT_NOW_AND_RUN_AS_TIMED_EVENT); /* Let the RTC start the event */
	}

	configRedLEDforEvent();
}

/**
 * Start or schedule the currently loaded event using the RTC-based event window.
 *
 * @return true on configuration error, false on success.
 */
bool startEventUsingRTC(void)
{
	bool err = false;
	ConfigurationState_t conf = clockConfigurationCheck(LOADED_SETTINGS);

	if(conf != CONFIGURATION_ERROR)
	{
		reinitializeEventEngine();

		setupForFox(USE_CURRENT_FOX, START_EVENT_WITH_STARTFINISH_TIMES);
		{
			time_t loaded_start_epoch;
			time_t loaded_finish_epoch;
			atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
			if(eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch))
			{
				powerToTransmitter(OFF);
			}
			else
			{
				if(!powerToTransmitter(g_device_enabled))
				{
					sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
				}
			}
		}
	}
	else
	{
		err = true;
		reportConfigErrors(LOADED_SETTINGS);
	}

	configRedLEDforEvent();

	return err;
}

/**
 * Complete event restoration only after wake authorization has been earned.
 * Manual runs own their loaded window; calendar checks can mutate that window
 * and must not apply an exhausted saved schedule to an independent manual run.
 */
static void restoreEventAfterWakeAuthorization(void)
{
	bool button_wake = g_awakenedBy == AWAKENED_BY_BUTTONPRESS;
	if(button_wake) captureButtonWakeDiagnostic(false);
	bool restoring_mid_event_button_wake =
	    (g_awakenedBy == AWAKENED_BY_BUTTONPRESS) &&
	    (g_button_wake_prior_sleep_type == SLEEP_UNTIL_NEXT_XMSN) &&
	    g_button_wake_prior_event_commenced;

	if(!g_event_launched_by_user_action && !g_evteng_run_event_until_canceled && !restoring_mid_event_button_wake) // re-initialize event engine with stored event start and stop if it might be needed
	{
		reloadLoadedEventWindowFromSavedSettings();
	}

	// If the event loaded into the event engine is disabled, set it to start.
	if(!g_event_launched_by_user_action && !g_evteng_run_event_until_canceled &&
	   eventIsScheduledToRun(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch) && !g_evteng_event_enabled && !g_foreground_start_event &&
	   !currentLoadedEventWindowCanceled())
	{
		g_foreground_start_event = true;
	}

	if((g_awakenedBy == AWAKENED_BY_BUTTONPRESS) && !g_foreground_start_event)
	{
		restoreStateAfterButtonWakeAuthorization();
	}
	if(button_wake) captureButtonWakeDiagnostic(true);
}

/**
 * Restore the event and sleep state after the user wakes the device with the button.
 *
 * This helper reconstructs the correct post-authorization state from the sleep
 * mode that was active before the button wake, while also respecting any event
 * window that has expired or been explicitly canceled in the meantime.
 */
void restoreStateAfterButtonWakeAuthorization(void)
{
	time_t loaded_start_epoch;
	time_t loaded_finish_epoch;
	time_t now = time(null);
	atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);

	/* Resume an already-running manual session in place. Do not re-arm a session
	 * stopped during wake authorization, and do not require calendar timestamps
	 * for an indefinite run (including Start == Finish or an unset clock).
	 */
	if((g_event_launched_by_user_action || g_evteng_run_event_until_canceled) &&
	   ((g_button_wake_prior_sleep_type == SLEEP_UNTIL_NEXT_XMSN) ||
	    (g_button_wake_prior_sleep_type == SLEEP_AFTER_EVENT)))
	{
		if(!g_button_wake_prior_event_enabled || !g_button_wake_prior_event_commenced ||
		   !g_evteng_event_enabled || !g_evteng_event_commenced || g_event_canceled_by_user ||
		   !g_device_enabled || getDisableTransmissions() || transmitterThermallyBlocked() || sessionCooling())
		{
			g_evteng_event_enabled = false;
			return;
		}

		if(finishTimedEventIfExpired(now)) return;
		if(g_evteng_run_event_until_canceled || eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch))
		{
			g_sleepType = SLEEP_AFTER_EVENT;
			return;
		}
	}

	if(currentLoadedEventWindowCanceled() && eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch))
	{
		g_evteng_event_enabled = false;
		g_evteng_event_commenced = false;
		g_sleepType = SLEEP_AFTER_EVENT;
		return;
	}

	switch((SleepType)g_button_wake_prior_sleep_type)
	{
		case SLEEP_UNTIL_NEXT_XMSN:
		{
			g_evteng_event_enabled = g_button_wake_prior_event_enabled;
			g_evteng_event_commenced = g_button_wake_prior_event_commenced;

			if(finishTimedEventIfExpired(now))
			{
				break;
			}

			if(eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch))
			{
				g_sleepType = SLEEP_AFTER_EVENT;
				g_evteng_event_enabled = true;
				g_evteng_event_commenced = true;
			}
			else if(eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch))
			{
				g_sleepType = SLEEP_UNTIL_START_TIME;
				g_evteng_event_enabled = true;
				g_evteng_event_commenced = false;
			}
			else
			{
				g_sleepType = SLEEP_FOREVER;
				g_evteng_event_enabled = false;
				g_evteng_event_commenced = false;
			}
		}
		break;

		case SLEEP_UNTIL_START_TIME:
		{
			if(eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch))
			{
				g_sleepType = SLEEP_UNTIL_START_TIME;
				g_evteng_event_commenced = false;
			}
			else if(g_evteng_event_enabled && eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch))
			{
				g_sleepType = SLEEP_AFTER_EVENT;
			}
			else
			{
				g_sleepType = SLEEP_FOREVER;
			}
		}
		break;

		case SLEEP_AFTER_EVENT:
		{
			g_evteng_event_enabled = g_button_wake_prior_event_enabled;
			g_evteng_event_commenced = g_button_wake_prior_event_commenced;

			if(finishTimedEventIfExpired(now))
			{
				break;
			}

			if(eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch))
			{
				g_sleepType = SLEEP_AFTER_EVENT;
				if(g_button_wake_prior_event_enabled)
				{
					g_evteng_event_enabled = true;
					g_evteng_event_commenced = true;
				}
			}
			else if(eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch))
			{
				g_sleepType = SLEEP_UNTIL_START_TIME;
				g_evteng_event_enabled = true;
				g_evteng_event_commenced = false;
			}
			else
			{
				g_sleepType = SLEEP_FOREVER;
				g_evteng_event_enabled = false;
				g_evteng_event_commenced = false;
			}
		}
		break;

		case SLEEP_FOREVER:
		case SLEEP_POWER_OFF_OVERRIDE:
		default:
		{
			g_sleepType = SLEEP_FOREVER;
		}
		break;
	}
}

/**
 * Decide whether transmitter power should be re-applied after waking.
 *
 * Button wakes are more conservative than other wake sources, because the user
 * may only be inspecting or authorizing wake without intending to resume RF
 * output immediately.
 *
 * @return true if transmitter power should be restored after wake.
 */
bool shouldPowerTransmitterAfterWake(void)
{
	if(g_awakenedBy == AWAKENED_BY_SERIAL_PORT)
	{
		/* A serial wake should only restore transmitter/external-device power when
		 * the interrupted sleep state actually depended on it.
		 */
		return shouldRestoreTransmitterForSleepContext(g_sleepType);
	}

	if(g_awakenedBy != AWAKENED_BY_BUTTONPRESS)
	{
		return g_device_enabled;
	}

	return shouldRestoreTransmitterForSleepContext((SleepType)g_button_wake_prior_sleep_type);
}

/**
 * Decide whether a wake should restore transmitter/external-device power for the prior sleep context.
 *
 * This helper is used for button and serial wakes, where the user interrupted a
 * preexisting sleep state and we only want to restore power when the prior sleep
 * context actually depended on the transmitter-side power path.
 *
 * @param sleepType Sleep mode active before the wake occurred.
 * @return true if the transmitter-side power path should be restored.
 */
static bool shouldRestoreTransmitterForSleepContext(SleepType sleepType)
{
	switch(sleepType)
	{
		case SLEEP_UNTIL_NEXT_XMSN:
		{
			return (g_device_enabled && g_evteng_event_enabled);
		}

		case SLEEP_AFTER_EVENT:
		{
			return (g_device_enabled && g_evteng_event_enabled && g_evteng_event_commenced);
		}

		case SLEEP_UNTIL_START_TIME:
		case SLEEP_FOREVER:
		case SLEEP_POWER_OFF_OVERRIDE:
		default:
		{
			return false;
		}
	}
}

/**
 * Update the red LED to reflect the current event/schedule state.
 *
 * Red is used to communicate whether an event window is active, pending, or no
 * further event will run, unless a higher-priority wake/sleep interaction is
 * temporarily controlling the LEDs.
 */
void configRedLEDforEvent(void)
{
	if(g_foreground_check_for_long_wakeup_press || g_go_to_sleep_now)
	{
		return;
	}

	time_t loaded_start_epoch;
	time_t loaded_finish_epoch;
	bool active_event_window;

	atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
	active_event_window = eventIsScheduledToRunNow(loaded_start_epoch, loaded_finish_epoch) &&
	                      (g_evteng_event_enabled || g_foreground_start_event || (g_sleepType == SLEEP_AFTER_EVENT) || (g_sleepType == SLEEP_UNTIL_NEXT_XMSN));

	if(active_event_window)
	{
		LEDS.blink(LEDS_RED_OFF);
	}
	else if(noEventWillRun())
	{
		if(!g_evteng_run_event_until_canceled)
			LEDS.blink(LEDS_RED_BLINK_FAST, true);
	}
	else if(!g_evteng_event_commenced)
	{
		LEDS.blink(LEDS_RED_BLINK_SLOW, true);
	}
	else
	{
		LEDS.blink(LEDS_RED_OFF); // Foreground will handle blinking chores
	}
}

/**
 * Update the green LED to reflect the current power and battery state.
 *
 * @param internal_bat_error true if the internal battery is present and at or below its threshold.
 * @param external_voltage Most recent confirmed external-source voltage.
 */
static void configGreenLEDForCurrentState(bool internal_bat_error, float external_voltage)
{
	if(g_foreground_check_for_long_wakeup_press || g_go_to_sleep_now)
	{
		return;
	}

	/* Warn about a low internal battery only when external power is below
	 * the presence threshold, independently of the charging request.
	 */
	if(internal_bat_error && (external_voltage < EXT_BAT_PRESENT_VOLTAGE))
	{
		LEDS.blink(LEDS_GREEN_BLINK_FAST);
		return;
	}

	if(external_voltage <= EXT_BAT_PRESENT_VOLTAGE)
	{
		LEDS.blink(LEDS_GREEN_BLINK_SLOW);
		return;
	}

	/* Green should continue to report power status throughout an active event.
	 * Red already tracks Morse keying separately, so there is no need to blank
	 * green while the transmitter is on the air.
	 */
	LEDS.blink(LEDS_GREEN_ON_CONSTANT);
}

/**
 * Restore the current logical LED indication after a temporary suppression period.
 *
 * This helper is used when wake-authorization or timeout handling has blanked
 * or repurposed the LEDs and the normal state display should be resumed.
 */
static void reviveLedActivityForCurrentState(void)
{
	if(g_foreground_check_for_long_wakeup_press || g_go_to_sleep_now)
	{
		return;
	}

	float internal_bat_voltage = atomic_read_float(&g_internal_bat_voltage);
	float internal_voltage_low_threshold = atomic_read_float(&g_internal_voltage_low_threshold);
	float external_voltage = atomic_read_float(&g_external_voltage);

	bool internal_bat_error = (g_internal_bat_detected && (internal_bat_voltage <= internal_voltage_low_threshold));

	/* Re-arm LED timeout and restore the current logical indication state. */
	LEDS.init();

	if(!g_device_enabled)
	{
		LEDS.blink(LEDS_RED_THEN_GREEN_BLINK_SLOW, true);
		return;
	}

	configRedLEDforEvent();
	configGreenLEDForCurrentState(internal_bat_error, external_voltage);
}

/**
 * Prepare the event engine and runtime state for the requested fox/action combination.
 *
 * This helper is the main foreground entry point for switching fox timing and
 * choosing whether the result should stop, start immediately, transmit
 * immediately, or remain scheduled against saved start/finish times.
 *
 * @param fox Fox role whose timing/pattern state should be loaded.
 * @param action High-level action to take after applying that fox configuration.
 */
void setupForFox(Fox_t fox, EventAction_t action)
{
	noteSessionStopped(REASON_SETTINGS);
	g_evteng_run_event_until_canceled = false;
	atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);

	g_evteng_event_enabled = false;
	g_evteng_event_commenced = false;
	loadEventTimingForFox(fox);

	g_foreground_enable_transmitter = false;
	g_foreground_start_event = false;

	if(action == START_NOTHING)
	{
		g_evteng_event_commenced = false;
		g_evteng_event_enabled = false;
		powerToTransmitter(OFF);
	}
	else if((action == START_EVENT_NOW_AND_RUN_FOREVER) || (action == START_EVENT_NOW_AND_RUN_AS_TIMED_EVENT))
	{
		if(timeIsSet() && (action != START_EVENT_NOW_AND_RUN_FOREVER))
		{
			time_t now = time(null);
			time_t time_since_midnight = now % SECONDS_24H;
			time_t top_of_last_midnight = timeDif(now, time_since_midnight);
			time_t newFinish = FOREVER_EPOCH;
			bool forceForever = false;

			if(allClocksSet(SAVED_SETTINGS) && savedScheduleCanLimitManualRun())
			{
				time_t event_start_epoch;
				time_t event_finish_epoch;
				atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &event_start_epoch, &event_finish_epoch);
				newFinish = now + timeDif(event_finish_epoch, event_start_epoch);
			}
			else
			{
				/* Unset or exhausted schedules must not limit a new manual run.
				 * Keep clock alignment, but run until explicitly canceled.
				 */
				forceForever = true;
			}

			/* A synchronized immediate start anchors the event to the top of the
			 * current day so the running cycle matches the saved schedule.
			 */
			activateEventEngineUsingCurrentSettings(top_of_last_midnight, newFinish);

			if(forceForever)
			{
				g_evteng_run_event_until_canceled = true;
				time_t event_start_epoch;
				time_t event_finish_epoch;
				atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &event_start_epoch, &event_finish_epoch);
				if(event_start_epoch == event_finish_epoch)
				{
					/* Preserve the sentinel "start == finish" meaning when the saved
					 * schedule intentionally disables timed auto-start.
					 */
					atomic_write_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, event_start_epoch, event_start_epoch);
				}
			}
		}
		else
		{
			g_evteng_run_event_until_canceled = true;
			if(!launchLoadedEvent())
			{
				sb_send_string((char *)"* Err: event not launched\n");
			}

			LEDS.init();
		}

		g_evteng_event_commenced = true;
		g_evteng_event_enabled = true;

		if(!powerToTransmitter(g_device_enabled))
		{
			sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
		}

		loadCurrentPatternMorse(NULL, CALLER_AUTOMATED_EVENT);
		atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);

		g_event_launched_by_user_action = true;
		LEDS.blink(LEDS_RED_OFF);
	}
	else if(action == START_TRANSMISSIONS_NOW)
	{
		g_evteng_run_event_until_canceled = true;
		/* This mode bypasses schedule alignment and begins in the on-air phase
		 * immediately.
		 */
		atomic_write_i32(&g_evteng_on_the_air, g_evteng_on_air_seconds);
		atomic_write_int(&g_evteng_sendID_seconds_countdown, g_evteng_intra_cycle_delay_time + g_evteng_on_air_seconds - atomic_read_u16(&g_time_needed_for_ID));
		LEDS.blink(LEDS_RED_OFF);
		g_event_launched_by_user_action = true;

		loadCurrentPatternMorse(NULL, CALLER_AUTOMATED_EVENT);
		if(!powerToTransmitter(g_device_enabled))
		{
			sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
		}

		g_evteng_event_commenced = true;
		g_evteng_event_enabled = true;

		atomic_write_u16(&g_evteng_sleepshutdown_seconds, 300);
	}
	else
	{
		g_event_launched_by_user_action = false;
		g_evteng_event_commenced = false;
		g_evteng_event_enabled = false;
		keyTransmitter(OFF);
		powerToTransmitter(OFF);

		if(allClocksSet(SAVED_SETTINGS))
		{
			reloadLoadedEventWindowFromSavedSettings();
			time_t loaded_start_epoch;
			time_t loaded_finish_epoch;
			atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);
			g_evteng_run_event_until_canceled = false;
			if(activateEventEngineUsingCurrentSettings(loaded_start_epoch, loaded_finish_epoch))
			{
				g_evteng_event_enabled = true;
			}
			LEDS.blink(LEDS_RED_OFF);
		}
	}
}

/* Time validation and configuration reporting helpers. */

/**
 * Validate a time string using the default "current time" rules.
 *
 * @param str Mutable time string to validate.
 * @param errMsg Optional output buffer for a user-facing error string.
 * @return Validated epoch value, or 0 on failure.
 */
time_t validateTimeString(char *str, char *errMsg)
{
	return validateTimeString(str, null, false, errMsg, null);
}

/**
 * Validate a time string relative to a specific event epoch variable.
 *
 * @param str Mutable time string to validate.
 * @param epochVar Optional event epoch used to choose start/finish validation rules.
 * @param align5min true to align successful results to a 5-minute boundary.
 * @param errMsg Optional output buffer for a user-facing error string.
 * @return Validated epoch value, or 0 on failure.
 */
time_t validateTimeString(char *str, volatile time_t *epochVar, bool align5min, char *errMsg)
{
	return validateTimeString(str, epochVar, align5min, errMsg, null);
}

/**
 * Validate and normalize a YYMMDDhhmmss-style time string into an epoch value.
 *
 * The helper supports partial input expansion, start/finish specific validation
 * rules, and optional 5-minute alignment for commands that require it.
 *
 * @param str Mutable time string to validate and normalize.
 * @param epochVar Optional event epoch used to choose start/finish validation rules.
 * @param align5min true to align successful results to a 5-minute boundary.
 * @param errMsg Optional output buffer for a user-facing error string.
 * @param rawInput Optional raw user input used when retrying partial start-time expansion.
 * @return Validated epoch value, or 0 on failure.
 */
time_t validateTimeString(char *str, volatile time_t *epochVar, bool align5min, char *errMsg, const char *rawInput)
{
	time_t valid = 0;
	int len = strlen(str);
	time_t minimumEpoch = MINIMUM_VALID_EPOCH;
	uint8_t validationType = 0;
	time_t now = time(NULL);

	/* Choose validation rules based on whether the input is being used for the
	 * current clock, an event start, or an event finish.
	 */
	if(epochVar == &g_event_start_epoch)
	{
		minimumEpoch = MAX(now, MINIMUM_VALID_EPOCH);
		validationType = 1;
	}
	else if(epochVar == &g_event_finish_epoch)
	{
		minimumEpoch = MAX(atomic_read_time(&g_event_start_epoch), now);
		validationType = 2;
	}

	/* Accept YYMMDDhhmm input by normalizing the omitted seconds to `00`. */
	if(len == 10)
	{
		str[10] = '0';
		str[11] = '0';
		str[12] = '\0';
		len = 12;
	}

	if((len == 12) && (only_digits(str)))
	{
		time_t ep = String2Epoch(NULL, str);

		if((validationType == 1) && (ep < minimumEpoch) && rawInput && rawInput[0] && only_digits((char *)rawInput))
		{
			/* A partial start-time edit during an active event may have been
			 * expanded against yesterday's date. Retry against the current day
			 * before rejecting it as "in the past".
			 */
			const char *retry = completeTimeString(rawInput, &now);
			if(retry)
			{
				time_t retryEpoch = String2Epoch(NULL, (char *)retry);
				if(retryEpoch >= minimumEpoch)
				{
					strncpy(str, retry, 13);
					ep = retryEpoch;
				}
			}
		}

		if(ep >= minimumEpoch)
		{
			if(align5min)
			{
				/* Commands that schedule recurring event windows use the previous
				 * 5-minute boundary rather than rounding upward.
				 */
				time_t tt = ep % 300;

				if(tt)
				{
					ep -= tt;
					if(errMsg)
					{
						sprintf(errMsg, TEXT_ERR_ALIGNED_TO_5MIN_TXT);
					}
				}
			}

			valid = ep;
		}
		else
		{
			if(validationType == 1)
			{
				if(errMsg)
				{
					sprintf(errMsg, TEXT_ERR_START_IN_PAST_TXT);
				}
			}
			else if(validationType == 2)
			{
				if(ep < time(NULL))
				{
					if(errMsg)
					{
						sprintf(errMsg, TEXT_ERR_FINISH_IN_PAST_TXT);
					}
				}
				else
				{
					if(errMsg)
					{
						sprintf(errMsg, TEXT_ERR_FINISH_BEFORE_START_TXT);
					}
				}
			}
			else
			{
				if(errMsg)
				{
					sprintf(errMsg, TEXT_ERR_TIME_IN_PAST_TXT);
				}
			}
		}
	}
	else if(len)
	{
		if(errMsg)
		{
			sprintf(errMsg, TEXT_ERR_INVALID_TIME_TXT);
		}
	}

	return (valid);
}

/**
 * Report the positive time difference between two epochs in human-readable form.
 *
 * @param from Starting epoch.
 * @param until Ending epoch.
 * @param prefix Optional text printed before the formatted time difference.
 * @param failMsg Optional text printed when until is not later than from.
 * @return true if the interval was non-positive, false on successful reporting.
 */
bool reportTimeTill(time_t from, time_t until, const char *prefix, const char *failMsg)
{
	bool failure = false;

	if(from >= until)
	{
		failure = true;

		if(failMsg)
		{
			sb_send_string((char *)failMsg);
		}
	}
	else
	{
		if(prefix)
		{
			sb_send_string((char *)prefix);
		}

		time_t dif = until - from;
		uint16_t years = dif / YEAR;
		time_t hold = dif - (years * YEAR);
		uint16_t days = hold / DAY;
		hold -= (days * DAY);
		uint16_t hours = hold / HOUR;
		hold -= (hours * HOUR);
		uint16_t minutes = hold / MINUTE;
		uint16_t seconds = hold - (minutes * MINUTE);

		g_tempStr[0] = '\0';

		if(years)
		{
			sprintf(g_tempStr, "%d yrs ", years);
			sb_send_string(g_tempStr);
		}

		if(days)
		{
			sprintf(g_tempStr, "%d days ", days);
			sb_send_string(g_tempStr);
		}

		if(hours)
		{
			sprintf(g_tempStr, "%d hrs ", hours);
			sb_send_string(g_tempStr);
		}

		if(minutes)
		{
			sprintf(g_tempStr, "%d min ", minutes);
			sb_send_string(g_tempStr);
		}

		if(seconds)
		{
			sprintf(g_tempStr, "%d sec", seconds);
			sb_send_string(g_tempStr);
		}

		sb_send_NewLine();
		g_tempStr[0] = '\0';
	}

	return failure;
}

/**
 * Report whether the saved or loaded event clocks are currently usable.
 *
 * @param location Selects whether the saved or loaded event window is checked.
 * @return true if both start and finish times are valid and ordered correctly.
 */
bool allClocksSet(Settings_t location)
{
	time_t now = time(null);
	time_t start_epoch;
	time_t finish_epoch;

	if(location == SAVED_SETTINGS)
	{
		atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &start_epoch, &finish_epoch);
	}
	else
	{
		atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &start_epoch, &finish_epoch);
	}

	if((finish_epoch <= MINIMUM_VALID_EPOCH) || (start_epoch <= MINIMUM_VALID_EPOCH) || (now <= MINIMUM_VALID_EPOCH))
	{
		return (false);
	}

	if(finish_epoch <= start_epoch)
	{
		return (false);
	}

	return (true);
}

/**
 * Classify the current event clock configuration for saved or loaded settings.
 *
 * @param location Selects whether the saved or loaded event window is checked.
 * @return Configuration state describing whether the event is valid, running, or impossible.
 */
ConfigurationState_t clockConfigurationCheck(Settings_t location)
{
	time_t start_epoch;
	time_t finish_epoch;

	if(!allClocksSet(location))
	{
		return (CONFIGURATION_ERROR);
	}

	time_t now = time(null);

	if(location == SAVED_SETTINGS)
	{
		atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &start_epoch, &finish_epoch);
	}
	else
	{
		atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &start_epoch, &finish_epoch);
	}

	if(now > finish_epoch)
	{
		return (CONFIGURATION_ERROR);
	}

	if(location == LOADED_SETTINGS)
	{
		if(now > start_epoch)
		{
			if(!g_evteng_event_enabled)
			{
				return (SCHEDULED_EVENT_DID_NOT_START);
			}
			else
			{
				return (EVENT_IN_PROGRESS);
			}
		}
		else if(!g_evteng_event_enabled)
		{
			return (SCHEDULED_EVENT_WILL_NEVER_RUN);
		}
	}

	return (WAITING_FOR_START);
}

/**
 * Report the configuration actions still needed before an event can run correctly.
 *
 * @param location Selects whether the saved or loaded event window is inspected.
 */
void reportConfigErrors(Settings_t location)
{
	time_t now = time(null);
	time_t start_epoch;
	time_t finish_epoch;

	if(g_meshmode)
		return;

	if(g_messages_text[STATION_ID][0] == '\0')
	{
		sb_send_string(TEXT_SET_ID_TXT);
	}

	if(now <= MINIMUM_VALID_EPOCH)
	{
		sb_send_string(TEXT_SET_TIME_TXT);
	}

	if(location == SAVED_SETTINGS)
	{
		atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &start_epoch, &finish_epoch);
	}
	else
	{
		atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &start_epoch, &finish_epoch);
	}

	if(finish_epoch <= MINIMUM_VALID_EPOCH)
	{
		sb_send_string(TEXT_SET_FINISH_TXT);

		if(start_epoch < MINIMUM_VALID_EPOCH)
		{
			sb_send_string(TEXT_SET_START_TXT);
		}
	}
	else if(finish_epoch <= now)
	{
		if(start_epoch < now)
		{
			sb_send_string(TEXT_SET_START_TXT);
		}

		sb_send_string(TEXT_SET_FINISH_TXT);
	}
	else if(start_epoch < now)
	{
		if(start_epoch < MINIMUM_VALID_EPOCH)
		{
			sb_send_string(TEXT_SET_START_TXT);
		}
		else if(eventIsScheduledToRun(&start_epoch, &finish_epoch) && (!g_evteng_event_enabled && !g_foreground_start_event))
		{
			sb_send_string((char *)"* Start with > GO 1 or > GO 2\n");
		}
		else
		{
			sb_send_string((char *)"* None: Event running.\n");
		}
	}
	else if(start_epoch == finish_epoch)
	{
		sb_send_string((char *)"* Event start disabled (Start = Finish)\n");
	}
}

/**
 * Report the current firmware, event, and hardware status over the serial interface.
 *
 * The report includes version information, current temperatures, event settings,
 * current or effective event windows, and any actions still required before the
 * schedule can run.
 */
void reportSettings(void)
{
	if(g_cloningInProgress)
		return;

	char buf[TEMP_STRING_SIZE];
	time_t now = time(NULL);
	time_t loaded_start_epoch = atomic_read_time(&g_evteng_loaded_start_epoch);
	time_t loaded_finish_epoch = atomic_read_time(&g_evteng_loaded_finish_epoch);
	time_t event_start_epoch = atomic_read_time(&g_event_start_epoch);
	time_t event_finish_epoch = atomic_read_time(&g_event_finish_epoch);
	float processor_temperature = atomic_read_float(&g_processor_temperature);
	float processor_max_temperature = atomic_read_float(&g_processor_max_temperature);
	float processor_min_temperature = atomic_read_float(&g_processor_min_temperature);
	bool show_effective_window = false;
	bool exhausted_multiday_schedule = false;

	/* Multi-day events may have a currently effective window that differs from
	 * the originally saved start/finish pair.
	 */
	if((g_days_to_run > 1) && (g_schedule_day_index > 0))
	{
		time_t effective_start_epoch = loaded_start_epoch;
		time_t effective_finish_epoch = loaded_finish_epoch;
		if(eventIsScheduledToRun(&effective_start_epoch, &effective_finish_epoch) &&
		   ((effective_start_epoch != event_start_epoch) || (effective_finish_epoch != event_finish_epoch)))
		{
			show_effective_window = true;
			loaded_start_epoch = effective_start_epoch;
			loaded_finish_epoch = effective_finish_epoch;
		}
	}

	sb_send_string((char *)PRODUCT_NAME_LONG);

	sprintf(g_tempStr, "\n* SW Ver: %s HW Build: %s\n", SW_REVISION, hardwareBuildString());
	sb_send_string(g_tempStr);
	sendDeviceUniqueId();

	if(g_clock_estimated)
	{
		sb_send_string((char *)"* Clock estimated after restart. Sync when possible.\n");
	}

	if(g_hardware_error & (int)HARDWARE_NO_RTC)
	{
		sb_send_string(TEXT_RTC_NOT_RESPONDING_TXT);
	}

	if(g_hardware_error & (int)HARDWARE_NO_SI5351)
	{
		sb_send_string(TEXT_TX_NOT_RESPONDING_TXT);
	}

	if(g_thermal_shutdown)
	{
		sb_send_string(TEXT_EXCESSIVE_TEMPERATURE);
	}

	if(isValidTemp(processor_temperature))
	{
		int16_t integer;
		uint16_t fractional;

		if(!float_to_parts_signed(processor_temperature, &integer, &fractional))
		{
			sprintf(g_tempStr, "\n*   Cur Temp: %d.%dC\n", integer, fractional);
			sb_send_string(g_tempStr);
		}
	}

	if(isValidTemp(processor_max_temperature))
	{
		int16_t integer;
		uint16_t fractional;

		if(!float_to_parts_signed(processor_max_temperature, &integer, &fractional))
		{
			sprintf(g_tempStr, "*   Max Temp: %d.%dC\n", integer, fractional);
			sb_send_string(g_tempStr);
		}
	}

	if(isValidTemp(processor_min_temperature))
	{
		int16_t integer;
		uint16_t fractional;

		if(!float_to_parts_signed(processor_min_temperature, &integer, &fractional))
		{
			sprintf(g_tempStr, "*   Min Temp: %d.%dC\n", integer, fractional);
			sb_send_string(g_tempStr);
		}
	}

	if(!function2Text(g_tempStr, g_function))
	{
		strncpy(buf, g_tempStr, TEMP_STRING_SIZE);
		sprintf(g_tempStr, "\n*   Function: %s\n", buf);
		sb_send_string(g_tempStr);
	}

	sb_send_string(TEXT_CURRENT_SETTINGS_TXT);
	sprintf(g_tempStr, "*   Time: %s\n", convertEpochToTimeString(now, buf, TEMP_STRING_SIZE));
	sb_send_string(g_tempStr);

	if(!event2Text(g_tempStr, g_event))
	{
		strncpy(buf, g_tempStr, TEMP_STRING_SIZE);
		sprintf(g_tempStr, "*   Event: %s\n", buf);
	}
	else
	{
		sprintf(g_tempStr, "*   Event: err\n");
	}
	sb_send_string(g_tempStr);

	Fox_t f = getFoxSetting();
	if(!fox2Text(g_tempStr, f))
	{
		strncpy(buf, g_tempStr, TEMP_STRING_SIZE);
		sprintf(g_tempStr, "*   Fox: %s\n", buf);
	}
	else
	{
		sprintf(g_tempStr, "*   Fox: %u\n", (uint16_t)f);
	}
	sb_send_string(g_tempStr);

	if(g_messages_text[STATION_ID][0])
	{
		sprintf(g_tempStr, "*   Callsign: %s\n", g_messages_text[STATION_ID]);
		sb_send_string(g_tempStr);
	}
	else
	{
		sb_send_string((char *)"*   Callsign: None\n");
	}

	sprintf(g_tempStr, "*   Callsign WPM: %d\n", g_evteng_id_codespeed);
	sb_send_string(g_tempStr);

	sprintf(g_tempStr, "*   Xmit Pattern: %s\n", getCurrentPatternText());
	sb_send_string(g_tempStr);
	sprintf(g_tempStr, "*   Xmit Pattern WPM: %u\n", getFoxCodeSpeed());
	sb_send_string(g_tempStr);

	Frequency_Hz transmitter_freq = getFrequencySetting();
	if(transmitter_freq)
	{
		if(!frequencyString(buf, transmitter_freq))
		{
			sprintf(g_tempStr, "*   Freq: %s\n", buf);
		}
		else
		{
			sprintf(g_tempStr, "*   Freq: %lu\n", transmitter_freq);
		}
		sb_send_string(g_tempStr);
	}
	else
	{
		sb_send_string((char *)"*   Freq: None set\n");
	}

	sprintf(g_tempStr, "*   RF calibration: %ld ppb\n", (long)txGetCalibrationCorrectionPpb());
	sb_send_string(g_tempStr);
	if(txCalibrationCarrierActive())
	{
		sprintf(g_tempStr, "*   WARNING calibration carrier: %lu Hz\n",
		        (unsigned long)txGetAppliedCalibrationFrequency());
		sb_send_string(g_tempStr);
	}

	if(g_days_to_run > 1)
	{
		uint8_t days_remaining = scheduledDaysRemaining();
		sprintf(g_tempStr, "\n*   == Configured for %d days ==\n", g_days_to_run);
		sb_send_string(g_tempStr);
		sprintf(g_tempStr, "*   Days remaining: %d\n", days_remaining);
		sb_send_string(g_tempStr);
		exhausted_multiday_schedule = timeIsSet() && (days_remaining == 0);
	}

	sprintf(g_tempStr, "*   Start:  %s\n", convertEpochToTimeString(event_start_epoch, buf, TEMP_STRING_SIZE));
	sb_send_string(g_tempStr);
	sprintf(g_tempStr, "*   Finish: %s\n", convertEpochToTimeString(event_finish_epoch, buf, TEMP_STRING_SIZE));
	sb_send_string(g_tempStr);
	if(event_finish_epoch == event_start_epoch)
	{
		sprintf(g_tempStr, "*   Event start disabled (Start = Finish)\n");
		sb_send_string(g_tempStr);
	}

	if(show_effective_window)
	{
		sprintf(g_tempStr, "*   Current window start:  %s\n", convertEpochToTimeString(loaded_start_epoch, buf, TEMP_STRING_SIZE));
		sb_send_string(g_tempStr);
		sprintf(g_tempStr, "*   Current window finish: %s\n", convertEpochToTimeString(loaded_finish_epoch, buf, TEMP_STRING_SIZE));
		sb_send_string(g_tempStr);
	}
	else if((g_days_to_run > 1) && timeIsSet() && (g_schedule_day_index >= g_days_to_run))
	{
		sb_send_string((char *)"*   No remaining scheduled day window at the current time\n");
	}

	sb_send_string(TEXT_EVENT_SETTINGS_TXT);

	if(frequencyString(buf, g_frequency_low))
	{
		sprintf(g_tempStr, "*   [FRE 1] Freq Low: Error\n");
	}
	else
	{
		sprintf(g_tempStr, "*   [FRE 1] Freq Low: %s\n", buf);
		sb_send_string(g_tempStr);
	}

	if(g_event != EVENT_CLASSIC)
	{
		if(frequencyString(buf, g_frequency_med))
		{
			sprintf(g_tempStr, "*   [FRE 2] Error\n");
		}
		else
		{
			sprintf(g_tempStr, "*   [FRE 2] Freq Med: %s\n", buf);
			sb_send_string(g_tempStr);
		}

		if(frequencyString(buf, g_frequency_hi))
		{
			sprintf(g_tempStr, "*   [FRE 3] Error\n");
		}
		else
		{
			sprintf(g_tempStr, "*   [FRE 3] Freq High: %s\n", buf);
			sb_send_string(g_tempStr);
		}
	}

	if(frequencyString(buf, g_frequency_beacon))
	{
		sprintf(g_tempStr, "*   [FRE B] Error\n");
	}
	else
	{
		sprintf(g_tempStr, "*   [FRE B] Beacon Freq: %s\n", buf);
		sb_send_string(g_tempStr);
	}

	ConfigurationState_t cfg = WAITING_FOR_START;
	if(!show_effective_window)
	{
		cfg = clockConfigurationCheck(SAVED_SETTINGS);
	}

	if(exhausted_multiday_schedule)
	{
		/* The report above already explained that the configured multi-day event has no
		 * remaining day window. Suppress stale timing/status output below. */
	}
	else if(!show_effective_window && (cfg != WAITING_FOR_START) && (cfg != EVENT_IN_PROGRESS) && (cfg != SCHEDULED_EVENT_WILL_NEVER_RUN))
	{
		sb_send_string((char *)"\n* Needed Actions:\n");
		reportConfigErrors(SAVED_SETTINGS);
	}
	else
	{
		reportTimeTill(now, loaded_start_epoch, "\n*   Starts in: ", "\n*   In progress\n");
		reportTimeTill(loaded_start_epoch, loaded_finish_epoch, "*   Lasts: ", NULL);
		if(loaded_start_epoch < now)
		{
			reportTimeTill(now, loaded_finish_epoch, "*   Time Remaining: ", NULL);
		}

		bool needs_manual_start = show_effective_window
		                              ? (!eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch) && !g_evteng_event_enabled && !g_foreground_start_event)
		                              : (eventIsScheduledToRun(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch) && !g_evteng_event_enabled && !g_foreground_start_event);

		if(needs_manual_start)
		{
			sb_send_string((char *)"\n* Needed Action:\n");
			sb_send_string((char *)"\n*  Start with > GO 1, or GO 2\n");
		}
	}

	if(!g_device_enabled)
	{
		sb_send_string(TEXT_DEVICE_DISABLED_TXT);
	}
	else
	{
		/* BAT X can leave the unit awake and configured but with RF output
		 * intentionally disabled.
		 */
		if(getDisableTransmissions())
		{
			sprintf(g_tempStr, "\n* WARNING: TRANSMIT DISABLED");
			sb_send_string(g_tempStr);
			sprintf(g_tempStr, "\n* Re-enable with > BAT X 1\n");
			sb_send_string(g_tempStr);
		}
	}

#ifdef TEST_MODE_SOFTWARE
	sb_send_string(TEXT_TEST_SOFTWARE_NOTICE_TXT);
#endif
}

/* Pattern, frequency, and cloning helpers. */

/**
 * Calculate how long the current station ID Morse message will take to send.
 *
 * @return Time required to send the station ID at the configured ID code speed.
 */
uint16_t timeNeededForID(void)
{
	return ((uint16_t)(((float)timeRequiredToSendStrAtWPM((char *)g_messages_text[STATION_ID], g_evteng_id_codespeed)) / 1000.));
}

/**
 * Return the fox setting that applies to the current event family.
 *
 * @return Current fox selection for g_event.
 */
Fox_t getFoxSetting(void)
{
	return fox_setting_current_atomic();
}

/**
 * Return the code speed used for the currently active pattern.
 *
 * @return Code speed in WPM for the current fox/pattern selection.
 */
int getFoxCodeSpeed(void)
{
	Fox_t fox;
	Event_t event_snapshot;
	event_and_fox_current_atomic(&event_snapshot, &fox);

	if(event_snapshot == EVENT_FOXORING)
	{
		return (g_foxoring_pattern_codespeed);
	}

	if(foxUsesFastCodeSpeed(event_snapshot, fox)) /* Does not return a valid value for foxoring */
	{
		return FAST_FOX_CODE_SPEED_WPM;
	}

	if(fox == BEACON)
	{
		return (g_evteng_pattern_codespeed);
	}

	return (g_evteng_pattern_codespeed);
}

/**
 * Return the code speed the foreground should currently display or use.
 *
 * @return Pattern code speed in WPM.
 */
int getPatternCodeSpeed(void)
{
	if(!g_evteng_event_commenced)
	{
		return ENUNCIATION_BLINK_WPM;
	}

	return (getFoxCodeSpeed());
}

/**
 * Return the pattern text that should currently be transmitted.
 *
 * Fixed fox roles map to built-in pattern strings, while foxoring and editable
 * patterns return the appropriate shared message buffer.
 *
 * @return Pointer to the active pattern string.
 */
char *getCurrentPatternText(void)
{
	Fox_t fox = getFoxSetting();

	if((fox >= 0) && (fox < USE_CURRENT_FOX))
	{
		if((fox == FOXORING_FOX1) || (fox == FOXORING_FOX2) || (fox == FOXORING_FOX3))
		{
			return g_messages_text[FOXORING_PATTERN_TEXT];
		}

		if(fox == FREQUENCY_TEST_BEACON)
		{
			uint8_t test_index = MIN(g_frequency_to_test, (uint8_t)(NUMBER_OF_TEST_FREQUENCIES - 1));
			return (char *)g_frequency_test_pattern_text[test_index];
		}

		if(g_fixed_fox_pattern_text[fox])
		{
			return (char *)g_fixed_fox_pattern_text[fox];
		}
	}

	return g_messages_text[PATTERN_TEXT];
}

/**
 * Determine whether the selected fox role uses the fixed fast-code profile.
 *
 * Only Sprint fast foxes use the fast pattern speed setting
 *
 * @param event Current event family.
 * @param fox Current fox selection.
 * @return true when the role should use FAST_FOX_CODE_SPEED_WPM.
 */
static bool foxUsesFastCodeSpeed(Event_t event, Fox_t fox)
{
	uint8_t fox_index = (uint8_t)fox;

	if(event != EVENT_SPRINT)
	{
		return false;
	}

	if((fox_index >= SPRINT_F1) && (fox_index <= SPRINT_F5))
	{
		return true;
	}

	return false;
}

/**
 * Return the transmitter frequency that applies to the current fox/event selection.
 *
 * @return Active frequency in Hz.
 */
Frequency_Hz getFrequencySetting(void)
{
	Fox_t fox = getFoxSetting();

	if((fox >= 0) && (fox < USE_CURRENT_FOX))
	{
		switch(g_fox_frequency_source[fox])
		{
			case FREQ_SOURCE_LOW:
				return g_frequency_low;
			case FREQ_SOURCE_MED:
				return g_frequency_med;
			case FREQ_SOURCE_HIGH:
				return g_frequency_hi;
			case FREQ_SOURCE_BEACON:
				return g_frequency_beacon;
			case FREQ_SOURCE_CURRENT:
			default:
				break;
		}
	}

	return g_frequency;
}

/**
 * Synchronize the transmitter hardware to the current logical frequency selection.
 *
 * @param leaveClockOff true to keep the Si5351 output disabled after retuning.
 * @return true on failure, false on success.
 */
bool syncCurrentFrequencySetting(bool leaveClockOff)
{
	bool txReady = txIsInitialized();
	g_frequency = getFrequencySetting();
	bool err = txSetFrequency(&g_frequency, leaveClockOff);
	return txReady && err;
}

/**
 * Refresh the transmitter frequency only when the logical setting has changed.
 *
 * @param previousFrequency Previously applied frequency in Hz.
 * @param leaveClockOff true to keep the Si5351 output disabled after retuning.
 * @return true on failure, false on success or when no retune was needed.
 */
bool refreshCurrentFrequencySetting(Frequency_Hz previousFrequency, bool leaveClockOff)
{
	if((getFrequencySetting() != previousFrequency) || txCalibrationCarrierActive())
	{
		return syncCurrentFrequencySetting(leaveClockOff);
	}

	return false;
}

/**
 * Handle the foreground side of serial cloning between master and slave devices.
 *
 * The helper advances the cloning state machine, exchanges configuration over
 * the serial link, and coordinates any temporary event pause or restore needed
 * while the clone session is active.
 */
void handleSerialCloning(void)
{
	if(atomic_read_u16(&g_programming_countdown) == 0)
	{
		g_programming_state = SYNC_Searching_for_slave;
		g_cloningInProgress = false;
		atomic_write_u16(&g_programming_countdown, (uint16_t)-1);
	}

	SerialbusRxBuffer *sb_buff = nextFullSBRxBuffer();
	SBMessageID msg_id;

	if(sb_buff)
	{
		/* Any clone traffic should keep the status LEDs awake long enough for the
		 * user to see cloning activity.
		 */
		LEDS.init();
	}

	if(!atomic_read_u16(&g_programming_msg_throttle))
	{
		if(!g_cloningInProgress)
		{
			/* Periodically probe for a slave until one acknowledges clone mode. */
			sb_send_master_string((char *)"MAS P\n");
			atomic_write_u16(&g_programming_msg_throttle, 600);
			g_programming_state = SYNC_Searching_for_slave;
		}
	}

	switch(g_programming_state)
	{
		case SYNC_Searching_for_slave:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if((msg_id == SB_MESSAGE_MASTER) && (sb_buff->fields[SB_FIELD1][0] == 'S'))
				{
					extendMasterModeTimeout();
					invalidateWatchdogStamp();
					g_cloningInProgress = true;
					captureCloneTimingSnapshot();
					if(g_evteng_event_enabled && g_evteng_event_commenced &&
					   eventIsScheduledToRunNow(g_clone_timing_snapshot.event_start_epoch, g_clone_timing_snapshot.event_finish_epoch))
					{
						/* Pause an actively running timed event on the master while cloning so we can isolate
						 * whether the live event engine state is contributing to clone-time clock skew. */
						suspendEvent();
					}
					g_event_checksum = 0;
					/* Reset the slave into the firmware's supported function before
					 * sending the rest of the cloned settings.
					 */
					sprintf(g_tempStr, "FUN A\n");
					sb_send_master_string(g_tempStr);
					g_programming_state = SYNC_Waiting_for_FUN_A_reply;
					atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
				}
			}
		}
		break;

		case SYNC_Waiting_for_FUN_A_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_FUNCTION)
				{
					extendMasterModeTimeout();
					g_event_checksum += 'A';
					g_seconds_transition = false;
					g_programming_state = SYNC_Align_to_Second_Transition;
					atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
				}
			}
		}
		break;

		case SYNC_Align_to_Second_Transition:
		{
			if(g_seconds_transition)
			{
				time_t now = time(null);
				g_event_checksum += now;
				/* Send the RTC value immediately after a local second transition so
				 * the master and slave stay aligned as closely as possible.
				 */
				sprintf(g_tempStr, "CLK T %lu\n", now);
				sb_send_master_string(g_tempStr);
				g_programming_state = SYNC_Waiting_for_CLK_T_reply;
				atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
				atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
			}
		}
		break;

		case SYNC_Waiting_for_CLK_T_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_CLOCK)
				{
					if(sb_buff->fields[SB_FIELD1][0] == 'T')
					{
						extendMasterModeTimeout();
						time_t event_start_epoch = g_clone_timing_snapshot.event_start_epoch;
						g_event_checksum += event_start_epoch;
						g_programming_state = SYNC_Waiting_for_CLK_S_reply;
						sprintf(g_tempStr, "CLK S %lu\n", event_start_epoch);
						sb_send_master_string(g_tempStr);
						atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
						atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					}
				}
			}
		}
		break;

		case SYNC_Waiting_for_CLK_S_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_CLOCK)
				{
					if(sb_buff->fields[SB_FIELD1][0] == 'S')
					{
						extendMasterModeTimeout();
						time_t event_finish_epoch = g_clone_timing_snapshot.event_finish_epoch;
						g_event_checksum += event_finish_epoch;
						g_programming_state = SYNC_Waiting_for_CLK_F_reply;
						sprintf(g_tempStr, "CLK F %lu\n", event_finish_epoch);
						sb_send_master_string(g_tempStr);
						atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
						atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					}
				}
			}
		}
		break;

		case SYNC_Waiting_for_CLK_F_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_CLOCK)
				{
					if(sb_buff->fields[SB_FIELD1][0] == 'F')
					{
						extendMasterModeTimeout();
						g_event_checksum += g_clone_timing_snapshot.days_to_run;
						g_programming_state = SYNC_Waiting_for_CLK_D_reply;
						sprintf(g_tempStr, "CLK D %d\n", g_clone_timing_snapshot.days_to_run);
						sb_send_master_string(g_tempStr);
						atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
						atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					}
				}
			}
		}
		break;

		case SYNC_Waiting_for_CLK_D_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_CLOCK)
				{
					if(sb_buff->fields[SB_FIELD1][0] == 'D')
					{
						extendMasterModeTimeout();
						atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
						g_programming_state = SYNC_Waiting_for_ID_reply;

						char *ptr1 = NULL;
						char *ptr2 = NULL;
						int ch = ' ';

						for(uint8_t i = 0; i < strlen(g_messages_text[STATION_ID]); i++)
						{
							g_event_checksum += g_messages_text[STATION_ID][i];
						}

						ptr1 = strchr(g_messages_text[STATION_ID], ch);

						if(ptr1)
						{
							ptr1++;
							ptr2 = strchr((const char *)ptr1, ch);

							if(ptr2)
							{
								*ptr2 = '\0';
								ptr2++;

								sprintf(g_tempStr, "ID %s %s\n", ptr1, ptr2);
							}
							else
							{
								sprintf(g_tempStr, "ID %s\n", ptr1);
							}
						}
						else
						{
							strncpy(g_tempStr, "ID \"\"\n", TEMP_STRING_SIZE);
						}

						sb_send_master_string(g_tempStr);
						atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					}
				}
			}
		}
		break;

		case SYNC_Waiting_for_ID_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_SET_STATION_ID)
				{
					extendMasterModeTimeout();
					g_event_checksum += g_evteng_id_codespeed;
					g_programming_state = SYNC_Waiting_for_ID_CodeSpeed_reply;
					sprintf(g_tempStr, "SPD I %u\n", g_evteng_id_codespeed);
					sb_send_master_string(g_tempStr);
					atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
				}
			}
		}
		break;

		case SYNC_Waiting_for_ID_CodeSpeed_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_CODE_SETTINGS)
				{
					if(sb_buff->fields[SB_FIELD1][0] == 'I')
					{
						extendMasterModeTimeout();
						char speed_slot = (g_event == EVENT_FOXORING) ? 'F' : 'P';
						uint8_t pattern_speed = (speed_slot == 'F') ? g_foxoring_pattern_codespeed : g_evteng_pattern_codespeed;
						sprintf(g_tempStr, "SPD %c %u\n", speed_slot, pattern_speed);

						g_event_checksum += pattern_speed;
						sb_send_master_string(g_tempStr);
						g_programming_state = SYNC_Waiting_for_Pattern_CodeSpeed_reply;
						atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
						atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					}
				}
			}
		}
		break;

		case SYNC_Waiting_for_Pattern_CodeSpeed_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_CODE_SETTINGS)
				{
					char expected_speed_slot = (g_event == EVENT_FOXORING) ? 'F' : 'P';
					if(sb_buff->fields[SB_FIELD1][0] == expected_speed_slot)
					{
						extendMasterModeTimeout();
						char c = '\0';

						if(g_event == EVENT_CLASSIC)
						{
							c = 'C';
						}
						else if(g_event == EVENT_FOXORING)
						{
							c = 'F';
						}
						else if(g_event == EVENT_SPRINT)
						{
							c = 'S';
						}
						else
						{
							c = 'C';
						}

						g_event_checksum += c;
						/* Clone the event selector after the pattern speeds so the slave
						 * can map subsequent frequency slots against the correct event type.
						 */
						sprintf(g_tempStr, "EVT %c\n", c);
						sb_send_master_string(g_tempStr);
						g_programming_state = SYNC_Waiting_for_EVT_reply;
						atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
						atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					}
				}
			}
		}
		break;

		case SYNC_Waiting_for_EVT_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_EVENT)
				{
					extendMasterModeTimeout();
					g_event_checksum += g_frequency;
					g_programming_state = SYNC_Waiting_for_NoEvent_Freq_reply;
					sprintf(g_tempStr, "FRE X %lu\n", g_frequency);
					sb_send_master_string(g_tempStr);
					atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
				}
			}
		}
		break;

		case SYNC_Waiting_for_NoEvent_Freq_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_TX_FREQ)
				{
					extendMasterModeTimeout();
					g_event_checksum += g_frequency_low;
					g_programming_state = SYNC_Waiting_for_Freq_Low_reply;
					sprintf(g_tempStr, "FRE L %lu\n", g_frequency_low);
					sb_send_master_string(g_tempStr);
					atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
				}
			}
		}
		break;

		case SYNC_Waiting_for_Freq_Low_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_TX_FREQ)
				{
					extendMasterModeTimeout();
					g_event_checksum += g_frequency_med;
					g_programming_state = SYNC_Waiting_for_Freq_Med_reply;
					sprintf(g_tempStr, "FRE M %lu\n", g_frequency_med);
					sb_send_master_string(g_tempStr);
					atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
				}
			}
		}
		break;

		case SYNC_Waiting_for_Freq_Med_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_TX_FREQ)
				{
					extendMasterModeTimeout();
					g_event_checksum += g_frequency_hi;
					g_programming_state = SYNC_Waiting_for_Freq_Hi_reply;
					sprintf(g_tempStr, "FRE H %lu\n", g_frequency_hi);
					sb_send_master_string(g_tempStr);
					atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
				}
			}
		}
		break;

		case SYNC_Waiting_for_Freq_Hi_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_TX_FREQ)
				{
					extendMasterModeTimeout();
					g_event_checksum += g_frequency_beacon;
					g_programming_state = SYNC_Waiting_for_Freq_Beacon_reply;
					sprintf(g_tempStr, "FRE B %lu\n", g_frequency_beacon);
					sb_send_master_string(g_tempStr);
					atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
				}
			}
		}
		break;

		case SYNC_Waiting_for_Freq_Beacon_reply:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_TX_FREQ)
				{
					extendMasterModeTimeout();
					g_programming_state = SYNC_Waiting_for_ACK;
					sprintf(g_tempStr, "MAS Q %lu\n", atomic_read_u32(&g_event_checksum));
					sb_send_master_string(g_tempStr);
					atomic_write_u16(&g_programming_msg_throttle, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
					atomic_write_u16(&g_programming_countdown, PROGRAMMING_MESSAGE_TIMEOUT_PERIOD);
				}
			}
		}
		break;

		case SYNC_Waiting_for_ACK:
		{
			if(sb_buff)
			{
				msg_id = sb_buff->id;
				if(msg_id == SB_MESSAGE_MASTER)
				{
					extendMasterModeTimeout();
					if(sb_buff->fields[SB_FIELD1][0] == 'A')
					{
						/* Keep the success indicator active briefly after the clone
						 * completes so the user gets visible confirmation. */
						atomic_write_u16(&g_send_clone_success_countdown, 18000);
					}
					else
					{
						atomic_write_u16(&g_programming_msg_throttle, 0);
						g_cloningInProgress = false;
					}

					g_programming_state = SYNC_Searching_for_slave;
				}
			}
		}
		break;
	}

	if(sb_buff)
		sb_buff->id = SB_MESSAGE_EMPTY;
}

/* Event-state queries and user-triggered start helpers. */

/**
 * Report whether no scheduled event remains that the firmware intends to run.
 *
 * @return true if no future/current event window remains runnable.
 */
bool noEventWillRun(void)
{
	time_t saved_start_epoch;
	time_t saved_finish_epoch;
	time_t loaded_start_epoch;
	time_t loaded_finish_epoch;

	atomic_read_time_pair(&g_event_start_epoch, &g_event_finish_epoch, &saved_start_epoch, &saved_finish_epoch);
	atomic_read_time_pair(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch, &loaded_start_epoch, &loaded_finish_epoch);

	/* Saved settings where Start == Finish disable scheduled event start entirely. Treat
	 * that as "no event will run" even if the loaded window is stale. */
	if(!g_evteng_run_event_until_canceled &&
	   (saved_start_epoch > MINIMUM_VALID_EPOCH) &&
	   (saved_finish_epoch == saved_start_epoch))
	{
		return true;
	}

	bool event_is_scheduled = eventIsScheduledToRun(&loaded_start_epoch, &loaded_finish_epoch);

	return !event_is_scheduled || (!eventScheduledForTheFuture(loaded_start_epoch, loaded_finish_epoch) && !g_evteng_event_enabled);
}

/**
 * Report whether an event is currently running with transmitter support initialized.
 *
 * @return true if an event is currently in progress.
 */
bool eventRunning(void)
{
	bool result;

	result = ((g_evteng_event_enabled && (g_evteng_run_event_until_canceled || g_evteng_event_commenced)) && txIsInitialized());

	return result;
}

/**
 * Report whether the supplied event window should be running at the current time.
 *
 * @param start_epoch Event start epoch.
 * @param finish_epoch Event finish epoch.
 * @return true if the event window currently contains now.
 */
bool eventIsScheduledToRunNow(time_t start_epoch, time_t finish_epoch)
{
	time_t now = time(null);
	bool result = false;

	if(timeIsSet() && (start_epoch > MINIMUM_VALID_EPOCH))
	{
		result = ((start_epoch < now) && (finish_epoch > now));
	}

	return (result);
}

/**
 * Report whether the supplied event window lies entirely in the future.
 *
 * @param start_epoch Event start epoch.
 * @param finish_epoch Event finish epoch.
 * @return true if the window is valid and starts after now.
 */
bool eventScheduledForTheFuture(time_t start_epoch, time_t finish_epoch)
{
	time_t now = time(null);
	bool result = false;

	if(timeIsSet())
	{
		result = ((start_epoch > now) && (finish_epoch > start_epoch));
	}

	return (result);
}

/**
 * Determine whether a volatile loaded/saved event window is still schedulable.
 *
 * The helper snapshots the volatile start/finish pair, runs the scheduling
 * logic on local copies, then writes back any adjusted multi-day window.
 *
 * @param start_epoch Pointer to the start epoch to inspect and possibly update.
 * @param finish_epoch Pointer to the finish epoch to inspect and possibly update.
 * @return true if a current or future event window remains schedulable.
 */
bool eventIsScheduledToRun(volatile time_t *start_epoch, volatile time_t *finish_epoch)
{
	time_t start_local = 0;
	time_t finish_local = 0;
	bool result;

	if(!start_epoch || !finish_epoch)
	{
		return false;
	}

	ENTER_CRITICAL(main_event_sched_read);
	start_local = *start_epoch;
	finish_local = *finish_epoch;
	EXIT_CRITICAL(main_event_sched_read);

	result = eventIsScheduledToRun(&start_local, &finish_local);

	ENTER_CRITICAL(main_event_sched_write);
	*start_epoch = start_local;
	*finish_epoch = finish_local;
	EXIT_CRITICAL(main_event_sched_write);

	return result;
}

/**
 * Determine whether a start/finish pair is schedulable, accounting for multi-day events.
 *
 * @param start_epoch Pointer to the start epoch to inspect and possibly update.
 * @param finish_epoch Pointer to the finish epoch to inspect and possibly update.
 * @return true if the event should still run now or in the future.
 */
bool eventIsScheduledToRun(time_t *start_epoch, time_t *finish_epoch)
{
	bool result = false;

	if(!start_epoch || !finish_epoch || (*start_epoch == *finish_epoch))
	{
		return false;
	}

	if((g_days_to_run > 0) && (g_schedule_day_index >= g_days_to_run))
	{
		*start_epoch = 0;
		*finish_epoch = 0;
		return false;
	}

	time_t now = time(null);

	if(timeIsSet())
	{
		result = eventScheduledForTheFuture(*start_epoch, *finish_epoch) || eventIsScheduledToRunNow(*start_epoch, *finish_epoch);

		if(!result)
		{
			if(g_days_to_run > 1)
			{
				if((*start_epoch > MINIMUM_VALID_EPOCH) && (*finish_epoch > *start_epoch))
				{
					time_t s = *start_epoch;
					time_t f = *finish_epoch;
					time_t saved_start_epoch = atomic_read_time(&g_event_start_epoch);
					time_t earliest_remaining_start = saved_start_epoch;
					uint8_t minimum_day_offset = MIN(g_schedule_day_index, (uint8_t)(g_days_to_run - 1));

					if(saved_start_epoch > MINIMUM_VALID_EPOCH)
					{
						earliest_remaining_start += ((time_t)minimum_day_offset * SECONDS_24H);
						if(s < earliest_remaining_start)
						{
							time_t delta = earliest_remaining_start - s;
							s += delta;
							f += delta;
						}
					}

					uint8_t day_offset = 0;
					if((saved_start_epoch > MINIMUM_VALID_EPOCH) && (s >= saved_start_epoch))
					{
						time_t delta = s - saved_start_epoch;
						day_offset = MIN((uint8_t)(delta / SECONDS_24H), (uint8_t)(g_days_to_run - 1));
					}

					/* Advance the loaded window by whole-day increments until it lands
					 * on the next remaining runnable day, if any.
					 */
					uint8_t shifts_remaining = ((g_days_to_run - 1) > day_offset) ? ((g_days_to_run - 1) - day_offset) : 0;
					while((f <= now) && shifts_remaining)
					{
						s += SECONDS_24H;
						f += SECONDS_24H;
						shifts_remaining--;
					}

					if(eventScheduledForTheFuture(s, f) || eventIsScheduledToRunNow(s, f))
					{
						*start_epoch = s;
						*finish_epoch = f;
						result = true;
					}
				}
			}
		}
	}

	return (result);
}

/**
 * Report whether the system clock has been set to a plausible post-2021 value.
 *
 * @return true if the current time is beyond the minimum valid epoch.
 */
bool timeIsSet(void)
{
	time_t now = time(null);
	return (now > MINIMUM_VALID_EPOCH);
}

/**
 * Start the configured event, using the scheduled window when one exists.
 *
 * If no schedulable window remains, the helper falls back to immediately
 * starting the event and leaving it running until canceled.
 *
 * @return true on failure, false on success.
 */
bool startEvent(void)
{
	bool error = true;

	g_event_canceled_by_user = false;
	cancelManualTransientState();
	suspendEvent();
	g_event_launched_by_user_action = false;
	reloadLoadedEventWindowFromSavedSettings();

	if(eventIsScheduledToRun(&g_evteng_loaded_start_epoch, &g_evteng_loaded_finish_epoch))
	{
		error = startEventUsingRTC();
	}
	else
	{
		g_sleepType = SLEEP_FOREVER;
		/* With no schedulable window left, treat the user request as an immediate
		 * manual start instead of a timed launch.
		 */
		startEventNow(true);
		error = false;
	}

	return error;
}
