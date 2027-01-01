#!/usr/bin/env python3
"""Check watchdog handoff and exercise the retained clock with simulated resets."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
boot = (root / "bootloader/src/main.cpp").read_text()
main = (root / "SignalSlinger/main.cpp").read_text()
timer = (root / "SignalSlinger/src/tcb.cpp").read_text()
assert "watchdogProgress.tick()" in timer, "no independent stall evidence before BL0.13 clears RSTFR"
assert ".init3" in main and "r15" in main, "must save BL0.13 state before C startup"
assert "SIGNALSLINGER_BOOT_HANDOFF_WATCHDOG" not in boot, "an application update must work with unmodified BL0.13"
assert main.count("RSTCTRL_reset();") == 1 and "resetWithoutRecovery" in main
assert "legacyBootImageMatches" in main and "pgm_read_byte_near" in main
assert "serviceWatchdog" in main, "foreground does not service a watchdog"
# A recovered clock skips the normal sleep/wake path that opens UART input.
# Exercise the actual cold-start decision, including held-button authorization.
startup = main[main.index("if(startup_should_behave_as_poweroff)"):main.index("startWatchdog();")]
assert "serialbus_set_rx_accepting_input(true)" in startup, "watchdog recovery leaves serial commands disabled"
assert "if(!watchdog_reset) sb_send_string(TEXT_RESET_OCCURRED_TXT);" in main, "conflicting unset clock warning on recovery"
report = main[main.index("void reportSettings(void)\n{"):]
assert "if(g_clock_estimated)" in report and "Clock estimated after restart. Sync when possible." in report, "clock warning must not claim a confirmed watchdog reset on BL0.13"
assert "Clock unset after restart. Sync before timed use." in main
assert "g_clock_estimated = false;" in main[main.index("RTC_zero();"):main.index("set_system_time(epoch);")]
tests = r'''
#include <cassert>
#define MINIMUM_VALID_EPOCH 1609459200UL
#include "watchdog_recovery.h"
static bool suspended, accepting;
void suspendEvent() { suspended=true; }
void serialbus_set_rx_accepting_input(bool on) { accepting=on; }
void checkStartup(bool restore_clock, bool g_foreground_check_for_long_wakeup_press) {
    bool startup_should_behave_as_poweroff = !restore_clock && !g_foreground_check_for_long_wakeup_press;
    bool g_go_to_sleep_now = false;
    suspended=accepting=false;
''' + startup + r'''
    assert(accepting == (restore_clock && !g_foreground_check_for_long_wakeup_press));
    assert(suspended == startup_should_behave_as_poweroff && g_go_to_sleep_now == suspended);
}
int main() {
    for(bool restored: {false,true}) for(bool held: {false,true}) checkStartup(restored,held);
    WatchdogStamp stamp = {};
    assert(!validWatchdogStamp(stamp));
    const uint32_t base = 1798724700;
    stamp = makeWatchdogStamp(base+121, 0, base, base+3600, 1, 0, WATCHDOG_ARMED);
    assert(validWatchdogStamp(stamp) && watchdogEpoch(stamp,false)==base+125 && watchdogEpoch(stamp,true)==base+127);
    assert(watchdogScheduleMatches(stamp, base, base+3600, 1));
    assert(!watchdogScheduleMatches(stamp, base+1, base+3600, 1));
    assert(!watchdogScheduleMatches(stamp, base, base+3600, 2));
    assert(!watchdogScheduleMatches(stamp, base, base+3599, 1));
    auto late = makeWatchdogStamp(base, 24576, base, base+3600, 1, 0, 0);
    assert(watchdogEpoch(late,false)==base+5 && watchdogEpoch(late,true)==base+6);
    assert(!validWatchdogStamp(makeWatchdogStamp(UINT32_MAX-5, 0, base, base+3600, 1, 0, 0)));
    for(unsigned i=0;i<sizeof(stamp);++i) {
        WatchdogStamp bad=stamp;
        reinterpret_cast<uint8_t*>(&bad)[i] ^= 1;
        assert(!validWatchdogStamp(bad));
    }
    for(uint32_t epoch : {uint32_t(0),uint32_t(946684800),uint32_t(0xffffffff)}) {
        assert(!validWatchdogStamp(makeWatchdogStamp(epoch, 0, base, base+3600, 1, 0, WATCHDOG_ARMED)));
    }
    stamp=makeWatchdogStamp(base, 0, base, base+3600, 1, 0, 0);
    assert(validWatchdogStamp(stamp) && !watchdogScheduleMatches(stamp, base, base+3600, 1));
}
'''
with tempfile.TemporaryDirectory() as tmp:
    binary = Path(tmp) / "test-watchdog"
    subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-x", "c++",
                    "-I", root / "SignalSlinger/include", "-", "-o", binary],
                   input="#include <initializer_list>\n" + tests, text=True, check=True)
    subprocess.run([binary], check=True)
print("PASS watchdog checkpoint timing, integrity, schedule identity and authorization")
