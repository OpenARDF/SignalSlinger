# SignalSlinger roadmap

## Bench tests

- [ ] **Measure 80m RF output and efficiency versus supply voltage.** Check whether
  the reported drop from 5.5 W at 11.5 V to 4.8 W at 11.4 V repeats on one
  transmitter and whether efficiency improves at higher output power.

### Test setup and measurements

1. Use one standard high-power SignalSlinger, an adjustable DC bench supply,
   an RF power meter and a 50 Ω dummy load. Record the hardware revision and
   hold the frequency, cables, key-down duration and cooling interval constant.
2. Sweep from 11.8 V down to 10.5 V in 0.1 V steps, then back up. Repeat the
   11.5 V and 11.4 V readings to check how much they vary.
3. During each steady key-down interval, record the loaded voltage at the
   transmitter power jack, DC input current and RF output power together.
   Use the measured voltage for the calculations.

### Analysis

Expect a curved power versus voltage plot. At a fixed load, use the square-law
estimate `P_expected = P_ref × (V / V_ref)²`, with the first measured 11.8 V
point as the reference. If that point is 5.9 W, the estimate at 11.4 V is
about 5.5 W. Compare both sweeps with this curve.

Calculate overall transmitter efficiency at each point as
`100 × P_RF / (V × I)` percent, using watts, volts and amperes. Save the data
and plots with a conclusion on whether the dip exceeds the variation between
repeat readings and how efficiency changes with RF output.
