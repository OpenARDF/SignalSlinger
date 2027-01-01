#!/usr/bin/env python3
"""Inject failed bus transfers in the production Si5351 and keying paths."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
src = (root / "SignalSlinger/src/transmitter.cpp").read_text()
synth = (root / "SignalSlinger/src/si5351.cpp").read_text()
key = src[src.index("bool takeTxKeyFault(void)\n{"):src.index("bool txIsKeyed(void)")]
transfers = (synth[synth.index("static volatile bool transferFaultPending"):synth.index("void si5351_shutdown_comms")] +
             synth[synth.index("bool si5351_write_bulk(uint8_t regAddr"):synth.index("#ifdef SUPPORT_STATUS_READS", synth.index("bool si5351_read_bulk(uint8_t regAddr"))] +
             synth[synth.index("bool si5351_clock_enable(Si5351_clock clk"):synth.index("/**\n * Set the configured output drive strength")])
stubs = r'''
#include <cassert>
#include <cstdint>
#define SERIAL_LATENCY_SCOPE(x)
using Si5351_clock = int;
enum { OFF=0, ON=1, TX_CLOCK_HF_0=0, SI5351_CLK_ENABLED=1, SI5351_CLK_DISABLED=0,
       SI5351_OUTPUT_ENABLE_CTRL=3, SI5351_I2C_SLAVE_ADDR=96 };
static bool g_tx_initialized=true, g_transmitter_keyed=true, g_tx_key_fault=false;
static bool driver=true, blocked=false, badEnable=false;
static unsigned reads=0, writes=0, failReads=0, failWrites=0;
static uint8_t outputs=0;
bool transmitterThermallyBlocked() { return blocked; }
void fet_driver(bool on) { driver=on; }
int I2C_0_GetData(int,int,uint8_t *data,int count) {
    if(++reads<=failReads) return 0;
    data[0]=outputs; return count;
}
int I2C_0_SendData(int,int,uint8_t *data,int count) {
    if(++writes<=failWrites) {
        if(driver && !(data[0]&1)) badEnable=true;
        return 0;
    }
    outputs=data[0]; return count;
}
'''
tests = r'''
int main() {
    // Exhaust either side of the read-modify-write, both key and unkey.
    for(int on=0; on<=1; ++on) for(int write=0; write<=1; ++write) {
        g_tx_initialized=true; g_transmitter_keyed=driver=!on;
        outputs=on; reads=writes=0; failReads=write?0:4; failWrites=write?4:0;
        assert(!keyTransmitter(on));
        assert(!driver && !g_tx_initialized && txKeyFaultPending() && !badEnable);
        assert(!keyTransmitter(true) && !driver);
        assert(reads==(write?1u:4u) && writes==(write?4u:0u));
        assert(takeSi5351TransferFault() && !takeSi5351TransferFault());
        assert(takeTxKeyFault() && !takeTxKeyFault());
    }
    g_tx_initialized=true;
    reads=writes=0; failReads=failWrites=3;
    assert(keyTransmitter(true) && driver && outputs==0);
    assert(keyTransmitter(true) && reads==4 && writes==4);
    assert(!takeSi5351TransferFault() && !takeTxKeyFault());
    blocked=true;
    assert(!keyTransmitter(true) && outputs==1 && !g_transmitter_keyed);
}
'''
with tempfile.TemporaryDirectory() as tmp:
    binary = Path(tmp) / "test-key"
    subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-x", "c++",
                    "-", "-o", binary], input=stubs + transfers + key + tests, text=True, check=True)
    subprocess.run([binary], check=True)
print("PASS failed reads/writes cut RF on key and unkey, fourth-attempt success stays healthy")
