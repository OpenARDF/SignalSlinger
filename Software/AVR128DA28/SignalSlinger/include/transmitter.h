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

/*
 * RF transmitter control helpers.
 *
 * This module contains support functions for:
 * - initializing and restarting the Si5351-backed transmit clock path
 * - enabling or disabling RF-related power rails and support hardware
 * - keying, unkeying, and retuning the transmitter
 *
 * Event scheduling and higher-level transmit policy belong elsewhere.
 */


#ifndef TRANSMITTER_H_
#define TRANSMITTER_H_

#include "defs.h"
#include "include/si5351.h"
#include "include/rf_calibration.h"

typedef int16_t Attenuation;

#define MAX_TX_POWER_80M_MW (uint16_t)5000

/*
 * Define clock pins
 */
#define TX_CLOCK_VHF_FM SI5351_CLK2
#define TX_CLOCK_HF_0 SI5351_CLK1
#define TX_CLOCK_VHF SI5351_CLK0

#define BIAS_DELAY_PERIOD_TICKS 100

#define EEPROM_RTTY_OFFSET_FREQUENCY_DEFAULT 170
#define EEPROM_TX_80M_POWER_MW_DEFAULT 500

#define MAX_80M_PWR_SETTING (uint16_t)1024 /* maximum safe DAC setting */

#define BUCK_9V 175
#define BUCK_8V 150
#define BUCK_7V 125
#define BUCK_6V 100
#define BUCK_5V 75
#define BUCK_0V 0
                             /*  0,10,100, 200, 300, 400, 500, 600, 800, 1000, 1500, 2000, 2500, 3000, 4000, 5000 */
#define DEFAULT_80M_POWER_TABLE {0, 8, 80, 160, 216, 248, 280, 312, 365,  402,  522,  586,  650,  713,  776,  840 }

#define TX_MINIMUM_FREQUENCY (uint32_t)3500000
#define TX_MAXIMUM_FREQUENCY (uint32_t)4000000
	
/**
 * Indicates whether the transmitter hardware has been configured.
 */
bool txIsInitialized(void);
/** Logical key state. A failed transition forces this false and cuts the driver. */
bool txIsKeyed(void);
/** Pending key faults inhibit RF until the main loop owns the recovery. */
bool txKeyFaultPending(void);
bool takeTxKeyFault(void);

/**
 * Program a new transmit frequency into the active clock generator.
 *
 * @param freq Pointer to the desired transmit frequency in Hertz.
 * @param leaveClockOff true to leave the programmed clock disabled after retuning.
 * @return true on error, false on success.
 */
bool txSetFrequency(Frequency_Hz *freq, bool leaveClockOff);

/** Select the volatile carrier used only by RF calibration commands. */
bool txSetCalibrationFrequency(Frequency_Hz frequency);
Frequency_Hz txGetCalibrationFrequency(void);
Frequency_Hz txGetAppliedCalibrationFrequency(void);

/** Power/key the selected calibration carrier using the stored correction. */
bool txStartCalibrationCarrier(void);
/** Power/key the selected calibration carrier and apply an absolute Hz offset. */
bool txApplyCalibrationOffsetHz(int32_t offset_hz);
/** Exit calibration and restore the transmitter power/key state seen on entry. */
bool txExitCalibrationCarrier(void);
bool txCalibrationCarrierActive(void);

/** Restore/query the unit-specific persistent Si5351 reference correction. */
bool txRestoreCalibrationCorrectionPpb(int32_t correction_ppb);
int32_t txGetCalibrationCorrectionPpb(void);
int32_t txGetCalibrationOffsetHz(void);

/**
 * Return the current transmit frequency in Hertz.
 */
//  Frequency_Hz txGetFrequency(void);
	
/**
 * Return the programmed RF output power in milliwatts.
 */
//  uint16_t txGetPowerMw(void);

/**
 * Key or unkey the transmitter output stage.
 *
 * @param on true to key the transmitter, false to unkey it.
 * @return true when the transmitter ends in the keyed state.
 */
bool keyTransmitter(bool on);

/**
 * Apply or remove power from the transmitter hardware.
 *
 * @param on true to power the transmitter path, false to shut it down.
 * @return true when the requested state is reached successfully.
 */
bool powerToTransmitter(bool on);

/**
 * Globally enable or disable any RF transmissions.
 *
 * @param disabled true to block transmissions and power down the RF path.
 */
void setDisableTransmissions(bool disabled);

/**
 * Query whether transmissions are currently disabled.
 *
 * @return true when RF transmissions are globally disabled.
 */
bool getDisableTransmissions(void);


#endif  /* TRANSMITTER_H_ */
