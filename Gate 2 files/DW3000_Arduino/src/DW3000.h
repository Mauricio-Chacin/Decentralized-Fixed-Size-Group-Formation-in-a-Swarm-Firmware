/*
 * Copyright (c) 2023 by Philipp Hafkemeyer
 * Qorvo DW3000 library for Arduino
 *
 * This project is licensed under the GNU GPL v3.0 License.
 * you may not use this file except in compliance with the License.
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * STM32F103 / AI-Thinker BU04 port:
 *  - SPI1 on PA5/PA6/PA7, CS PA4, RST PA0, IRQ PB5, WAKEUP PB0
 *  - explicit SPISettings (MODE0, MSB first), 2.25 MHz until PLL lock, 18 MHz after
 *  - 40-bit timestamp math done in uint64_t with wrap masking
 *  - fixed-width register writes where a partial write left stale bytes
*/

#ifndef DW3000_H
#define DW3000_H

#include "Arduino.h"
#include "DW3000Constants.h"

// ESP32 sketches mark ISRs with IRAM_ATTR; it does not exist on STM32duino.
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif

class DW3000Class {
public:
	static int config[9];

	// Chip Setup
	static void spiSelect(uint8_t cs);

	static void begin();
	static void init();

	static void writeSysConfig();
	static void configureAsTX();
	static void setupGPIO();

	// SPI clock control (slow before PLL lock, fast after)
	static void setSPISlow();
	static void setSPIFast();
	static bool isSPIFast();

	// Logging (runtime switch; library prints can stall reply windows on a 115200 baud UART)
	static void setLogOutput(Print& out);
	static void setVerbose(bool verbose);

	// Double-Sided Ranging
	static void ds_sendFrame(int stage);
	static void ds_sendRTInfo(uint32_t t_roundB, uint32_t t_replyB);
	static int  ds_processRTInfo(uint32_t t_roundA, uint32_t t_replyA, uint32_t t_roundB, uint32_t t_replyB, int clock_offset);
	static int32_t ds_calcToFAsym(uint32_t t_roundA, uint32_t t_replyA, uint32_t t_roundB, uint32_t t_replyB);
	static int  ds_getStage();
	static bool ds_isErrorFrame();
	static void ds_sendErrorFrame();

	// Radio Settings
	static void setChannel(uint8_t data);
	static void setPreambleLength(uint8_t data);
	static void setPreambleCode(uint8_t data);
	static void setPACSize(uint8_t data);
	static void setDatarate(uint8_t data);
	static void setPHRMode(uint8_t data);
	static void setPHRRate(uint8_t data);

	// Protocol Settings
	static void setMode(int mode);
	static void setTXFrame(unsigned long long frame_data);
	static void setFrameLength(int frame_len);
	static void setTXAntennaDelay(int delay);
	static void setSenderID(int senderID);
	static void setDestinationID(int destID);

	// Status Checks
	static int receivedFrameSucc();
	static int sentFrameSucc();
	static int getSenderID();
	static int getDestinationID();
	static bool checkForIDLE();
	static bool checkSPI();
	static uint32_t readDevID();

	// Radio Analytics
	static double getSignalStrength();
	static double getFirstPathSignalStrength();
	static int getTXAntennaDelay();
	static long double getClockOffset();
	static long double getClockOffset(int32_t ext_clock_offset);
	static int getRawClockOffset();
	static float getTempInC();

	// PDoA / Angle of Arrival (needs DW3120/DW3220, e.g. BU04)
	// Call enablePDoA() after init() on BOTH devices (the transmitter must send an STS).
	static bool  isPDoACapable();
	static bool  isPDoAEnabled();
	static bool  enablePDoA();
	static void  disablePDoA();
	static int16_t getRawPDoA();
	static bool  readPDoA(float& pdoa_rad);
	static bool  readAoA(float& angle_deg);
	static float pdoaToAoA(float pdoa_rad);
	static float calibratePDoAOffset(uint16_t samples, uint32_t timeout_ms);
	static void  setAntennaSpacing(float spacing_mm);
	static void  setPDoAOffset(float offset_rad);
	static float getPDoAOffset();
	static void  setAoAInverted(bool inverted);
	static float wrapAngle(float rad);

	// 40-bit timestamps (units of ~15.65 ps)
	static unsigned long long readRXTimestamp();
	static unsigned long long readTXTimestamp();
	static uint64_t tsDiff(uint64_t later, uint64_t earlier); // wrap-safe (later - earlier) mod 2^40

	// Chip Interaction
	static uint32_t write(int base, int sub, uint32_t data, int data_len);
	static uint32_t write(int base, int sub, uint32_t data);

	static uint32_t read(int base, int sub);
	static uint8_t read8bit(int base, int sub);
	static uint32_t readOTP(uint8_t addr);

	// Delayed Sending Settings
	static void writeTXDelay(uint32_t delay);
	static void prepareDelayedTX();

	// Radio Stage Settings / Transfer and Receive Modes
	// delayedTX*/ return false if the chip reported the start time had already passed
	// (HPDWARN); the transceiver is then switched off instead of firing ~17 s later.
	static bool delayedTXThenRX();
	static bool delayedTX();
	static void standardTX();
	static void standardRX();
	static void TXInstantRX();
	static void forceTRXOff();
	static uint32_t getLateTXCount();

	// DW3000 Firmware Interaction
	static void softReset();
	static void hardReset();
	static void clearSystemStatus();

	// Hardware Status Information
	static void pullLEDHigh(int led);
	static void pullLEDLow(int led);

	// Calculation and Conversion
	static double convertToCM(int dw3000_ps_units);
	static void calculateTXRXdiff();

	// Printing
	static void printRoundTripInformation();
	static void printDouble(double val, unsigned int precision, bool linebreak);

private:
	// Single Bit Settings
	static void setBit(int reg_addr, int sub_addr, int shift, bool b);
	static void setBitLow(int reg_addr, int sub_addr, int shift);
	static void setBitHigh(int reg_addr, int sub_addr, int shift);

	// Fast Commands
	static void writeFastCommand(int cmd);

	// SPI Interaction
	static uint32_t readOrWriteFullAddress(uint32_t base, uint32_t sub, uint32_t data, uint32_t data_len, uint32_t readWriteBit);
	static uint32_t sendBytes(const uint8_t b[], int lenB, int recLen);

	//Soft Reset Helper Method
	static void clearAONConfig();

	// Other Helper Methods
	static unsigned int countBits(unsigned int number);
	static int checkForDevID();
	static void printU64(uint64_t v, bool linebreak);
};

extern DW3000Class DW3000;
#endif