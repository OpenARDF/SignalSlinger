# Watchdog and timed event recovery

SignalSlinger 2.1.1 supports HW 3.4 and HW 3.5 with the released BL0.13.
SerialSlinger programs the application and leaves the bootloader, fuses
and EEPROM layout in place. The update itself requires a fresh clock sync.

## Program a unit

1. Save the settings and check the reported hardware revision and bootloader.
   Load the unit in SerialSlinger and choose **Update SignalSlinger**.
2. On Android, choose **Specific Version** and enter `2.1.1` to request
   this release from GitHub. For a desktop local update, extract the
   matching HW 3.4 or HW 3.5 ZIP, choose **Choose Local File** and select
   the release info JSON. The HEX file next to it starts at `0x2000`.
3. Keep the Configuration Cable connected through programming, clock sync
   and readback. Confirm SW 2.1.1, BL0.13, the time and the event settings.
   If programming is interrupted, desktop **Recovery Update SignalSlinger**
   can use the same hardware revision and extracted JSON.

For development builds with a letter suffix, use desktop SerialSlinger.
To produce an unpublished test package from such a build, run
`just avr-test-update-hw 3.4` or `just avr-test-update-hw 3.5` with the
reference toolchain. The recipe builds the bootloader for comparison only.
The ZIP under `release-packages/test-updates/` contains a single firmware
image. The normal release checks still require a numeric release version.

## What happens on a failed key or unkey

The Si5351 driver still tries each read or write up to four times. If a
transition fails, the interrupt handler cuts the FET driver immediately,
blocks new keying and leaves a fault for the main loop. This avoids waiting
in an interrupt for a timer that cannot run until the interrupt returns.

The main loop removes synthesizer power and records the failure. An eligible
running event gets one restart attempt. The synthesizer must initialize
unkeyed before the next Morse element can key RF. A failed restart or another
keying failure within 30 seconds suspends the event. Check the fault history
and transmitter before starting it again. A successful fourth bus attempt
does not trigger recovery.

## Timing and restart rules

After startup, only foreground code refreshes the hardware watchdog. Awake
operation requires progress from the keying timer. The standby loop services
the watchdog on RTC wakes. The I²C timeout interrupt cannot keep a stalled
program alive.

Each refresh saves an 18-byte, CRC-protected checkpoint in retained SRAM.
When awake, a separate TCB2 countdown marks a stall after about three
seconds without a refresh. The watchdog normally expires at four seconds.
Deliberate application resets and update requests discard the checkpoint.

BL0.13 clears the AVR reset cause before starting the application. The
application therefore checks the stall marker and the bootloader handoff
together. Early startup saves three registers before C initialization.
In the released BL0.13, r15 retains the power-on and brownout bits, and
r17:r16 holds 1500 after the normal serial wait. Recovery requires both
power bits clear, the normal wait, the expected protocol and version, no
button indication, and a matching boot image CRC and instruction words.
These register values are specific to the released binary. A different or
unreadable image, an unmarked reset or a programming handoff leaves the
clock unset.

This is an inference. An external reset during the roughly one second
between the stall marker and watchdog expiry can look identical. If
interrupts stop before the marker is written, or the watchdog trips in
standby with TCB2 stopped, a fresh clock sync is required.

For a qualifying stall the application adds six seconds to the saved whole
second, allowing for the watchdog and BL0.13's 1.5-second wait. A standalone
application at address zero can check the watchdog flag directly and adds
four seconds plus rounding for the saved RTC phase. The RTC counts the
settling delay and remaining startup. **Time off air and clock error differ.**
Measure oscillator variation, restart latency and power-latch behavior on
both boards before relying on a one- or two-second timing tolerance.

Recovery requires an intact checkpoint from a set clock and a working RTC.
The normal scheduler checks the saved start,
finish, day count and current day, then uses the remaining time in the
original slot. It skips elapsed windows. A canceled run, manual test,
calibration carrier or cloning session cannot authorize automatic restart.
Thermal protection still requires fresh temperature data and honors the
cooling threshold.

The settings report says `Clock estimated after restart. Sync when possible.`
A fresh clock sync removes the warning and allows a future recovery.
A second watchdog reset before synchronization leaves the clock unset to
avoid accumulating timing error. Power loss and brownouts also require
synchronization. Holding the button at watchdog reset still
selects the bootloader on units equipped with it.

## Fault history

Read `HWF` before clearing history. [The existing EEPROM slots](EEPROM_MAP.md#hardware-fault-region)
retain the first occurrence of each code. Code 3 means a confirmed watchdog
reset. Code 4 means a Si5351 transfer exhausted all retries, including during
initialization. Code 5 means BL0.13 passed the stall checks. It cannot
confirm the precise reset cause or whether the clock was restored.
A zero timestamp with the time-valid flag clear means the clock was
unavailable. After clock recovery,
the reset record dates detection at startup using the estimated time.
Older SerialSlinger clients may show the numeric hardware fault code.

## Verification and remaining bench work

The host tests exercise time rounding, checkpoint corruption, reset causes,
standby, cancellation, expiry, cooling, repeated faults and failed startup.
In a simulated second-day slot starting 120 seconds into a five-minute cycle,
a checkpoint at the slot boundary plus six seconds of estimated time and
three seconds of startup left 51 seconds of the original 60-second slot.

The AVR instruction simulator ran the relocated images for both board
revisions. For an unkey with the red LED and driver initially on, the fourth
failed read or write cleared both outputs, set both fault latches and reached
the interrupt return. Success on the fourth attempt kept the transmitter
initialized. With the released BL0.13, only the marked stall with an eligible
checkpoint and normal handoff restored time across 12 cases per board.
Simulated SerialSlinger transfers verified the application pages and wrote
the reset page last. These tests model hardware inputs and serial replies.
They cannot measure physical RF or drift.

### HW 3.4 bench results

A USB-connected HW 3.4 unit running BL0.13 and driving a dummy load exposed
two startup problems. Restoring time bypassed the normal wake path that opens
serial input. The first scheduled temperature conversion could also take
4,000 timer ticks, about 13.3 seconds, while a reading remains valid for ten
seconds. The corrected firmware accepts commands after recovery and uses
the regular eight-second interval for the first temperature conversion.
The ten-second freshness limit and temperature thresholds are unchanged.

An isolated 2.1.0f diagnostic build stopped the foreground with interrupts
running. During an active slot the first post-reset state check showed 37
seconds remaining in the original minute. The measured clock gain was
about 0.23 seconds. Between slots on the second day the gain was about
0.45 seconds. The unit stayed unkeyed before the boundary and keyed in
the first scheduled second. All 31 samples spanning the boundary showed
the event enabled. Clock gain compares elapsed device time, including RTC
phase, with elapsed monotonic host time across the reset.

The diagnostic build also simulated four short I²C reads in the Si5351
driver. Keying resumed after the first failure. A repeat within 30 seconds
stopped the event and driver while the red LED returned to its idle blink.
These observations come from serial state and GPIO readback. The test
did not interrupt the physical bus or measure radiated power. The 2.1.0g
application omits the diagnostic commands and fault injection.

### Additional field qualification

Test each board with a dummy load and an independent clock.

1. Verify normal startup, long standby, wake, cloning and serial updates.
   Check for unexpected watchdog resets.
2. Interrupt Si5351 communications during a mark and a space. Check RF cutoff,
   the red LED, button and serial responsiveness, and code 4. Repeat within
   30 seconds and verify RF stays off.
3. In a bench build, stop foreground progress during a scheduled slot, between
   slots and just before the final finish. Measure the reset interval, clock
   offset and first and last RF edges against the original plan. Check code 5
   on BL0.13 and code 3 on a standalone unit.
4. Repeat while cooling, during manual operation and after cancellation.
   Check for unintended RF. Repeat a reset before and after a fresh sync.
5. Verify battery-only and external-power behavior. Removing and restoring
   power must leave the clock unset, even if RAM still contains a checkpoint.
6. Repeat with interrupts blocked before the marker, then with normal update
   entry. Verify the unit requires a fresh sync in each case.
