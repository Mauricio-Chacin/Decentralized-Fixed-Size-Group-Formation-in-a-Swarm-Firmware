#ifndef _DW3000CONSTANTS_H_INCLUDED
#define _DW3000CONSTANTS_H_INCLUDED

// ##### Pin / SPI setup #####
#if defined(ARDUINO_ARCH_STM32) || defined(STM32F1xx)
	// AI-Thinker BU04 (STM32F103 + DW3120). Source: BU04 specification V1.0.0, pin table.
#define RST_PIN PA0          // DW_RSTN. Open-drain style: drive LOW or float. NEVER drive HIGH / pull up.
#define CHIP_SELECT_PIN PA4  // SPI_CSN (software CS, do NOT hand it to SPI.setSSEL())
#define IRQ_PIN PB5          // DW3000 GPIO8/IRQ, active high. Library polls; ISR optional.
#define WAKEUP_PIN PB0       // DW3000 WAKEUP, active high. Must be driven LOW, never left floating.
#define DW_SPI_SCK_PIN PA5   // SPI1
#define DW_SPI_MISO_PIN PA6
#define DW_SPI_MOSI_PIN PA7
#elif defined(ESP32) //Define for the Makerfabs DW3000 solution
#define RST_PIN 27
#define CHIP_SELECT_PIN 4
#else //Define for any other chip, e.g. the DWM3000EVB shield with the Arduino Uno
#define RST_PIN 27
#define CHIP_SELECT_PIN 10
#endif

// SPI clocks. DW3000 must be accessed slowly while on the RC oscillator (INIT_RC / IDLE_RC)
// and may only go fast after the PLL has locked (IDLE_PLL).
// STM32F103 SPI1 sits on APB2 = 72 MHz; STM32duino picks the fastest prescaler <= the request:
// 36 / 18 / 9 / 4.5 / 2.25 / 1.125 MHz. These values land exactly on 2.25 MHz and 18 MHz.
#ifndef DW3000_SPI_SLOW_HZ
#define DW3000_SPI_SLOW_HZ 2250000UL
#endif
#ifndef DW3000_SPI_FAST_HZ
#define DW3000_SPI_FAST_HZ 18000000UL
#endif

// 40-bit device time (15.65 ps ticks, wraps every ~17.2 s)
#define DW3000_TS_MASK 0xFFFFFFFFFFULL

#define LEN_RX_CAL_CONF 4
#define LEN_TX_FCTRL_CONF 6
#define LEN_AON_DIG_CFG_CONF 3

#define PMSC_STATE_IDLE 0x3

#define FCS_LEN 2

#define STDRD_SYS_CONFIG 0x188
#define DTUNE0_CONFIG 0x0F

#define SYS_STATUS_FRAME_RX_SUCC 0x2000
#define SYS_STATUS_RX_ERR 0x4279000

#define SYS_STATUS_FRAME_TX_SUCC 0x80
#define SYS_STATUS_CPLOCK 0x2           // bit 1, PLL locked
#define SYS_STATUS_HPDWARN 0x8000000    // bit 27, delayed TX/RX time already passed

// Fast commands (DW3000 user manual, chapter 9)
#define CMD_TXRXOFF 0x00
#define CMD_TX 0x01
#define CMD_RX 0x02
#define CMD_DTX 0x03
#define CMD_TX_W4R 0x0C
#define CMD_DTX_W4R 0x0D
#define CMD_DTX_RS_W4R 0x0F // used by delayedTXThenRX(), same as the ESP32 original

#define PREAMBLE_32 4
#define PREAMBLE_64 8
#define PREAMBLE_128 5
#define PREAMBLE_256 9
#define PREAMBLE_512 11
#define PREAMBLE_1024 2
#define PREAMBLE_2048 10
#define PREAMBLE_4096 3
#define PREAMBLE_1536 6

#define CHANNEL_5 0x0
#define CHANNEL_9 0x1

#define PAC4 0x03
#define PAC8 0x00
#define PAC16 0x01
#define PAC32 0x02

#define DATARATE_6_8MB 0x1
#define DATARATE_850KB 0x0

#define PHR_MODE_STANDARD 0x0
#define PHR_MODE_LONG 0x1

#define PHR_RATE_6_8MB 0x1
#define PHR_RATE_850KB 0x0


//Masks
#define SPIRDY_MASK 0x80
#define RCINIT_MASK 0x100
#define BIAS_CTRL_BIAS_MASK 0x1F

//Registers
#define GEN_CFG_AES_LOW_REG 0x00
#define GEN_CFG_AES_HIGH_REG 0x01
#define STS_CFG_REG 0x2
#define RX_TUNE_REG 0x3
#define EXT_SYNC_REG 0x4
#define GPIO_CTRL_REG 0x5
#define DRX_REG 0x6
#define RF_CONF_REG 0x7
#define RF_CAL_REG 0x8
#define FS_CTRL_REG 0x9
#define AON_REG 0xA
#define OTP_IF_REG 0xB
#define CIA_REG1 0xC
#define CIA_REG2 0xD
#define CIA_REG3 0xE
#define DIG_DIAG_REG 0xF
#define PMSC_REG 0x11
#define RX_BUFFER_0_REG 0x12
#define RX_BUFFER_1_REG 0x13
#define TX_BUFFER_REG 0x14
#define ACC_MEM_REG 0x15
#define SCRATCH_RAM_REG 0x16
#define AES_RAM_REG 0x17
#define SET_1_2_REG 0x18
#define INDIRECT_PTR_A_REG 0x1D
#define INDIRECT_PTR_B_REG 0x1E
#define IN_PTR_CFG_REG 0x1F

#define TRANSMIT_DELAY 0x3B9ACA00ULL // 1e9 ticks = 15.65 ms. MCU must issue delayedTX() before this expires.

#define TRANSMIT_DIFF 0x1FFULL

#define NS_UNIT 4.0064102564102564  //ns
#define PS_UNIT 15.6500400641025641 //ps

#define SPEED_OF_LIGHT 0.029979245800 //in centimetres per picosecond

#define CLOCK_OFFSET_CHAN_5_CONSTANT -0.5731e-3f
#define CLOCK_OFFSET_CHAN_9_CONSTANT -0.1252e-3f

//Offsets 
#define NO_OFFSET 0x0




// ##### PDoA / Angle of Arrival (DW3120 / DW3220, e.g. AI-Thinker BU04) #####
#define DEV_ID_PDOA 0xDECA0312UL        // DW3x20: two RF ports, PDoA capable
#define DEV_ID_NO_PDOA 0xDECA0302UL     // DW3x10: single RF port
#define DEV_ID_FAMILY_MASK 0xFFFFFF00UL // RIDTAG + MODEL; ignores VER/REV nibbles
#define DEV_ID_FAMILY 0xDECA0300UL
#define DEV_ID_VER_MASK 0xF0UL          // VER nibble: 1 = PDoA-capable (DW3x20)

#define PDOA_MODE_OFF 0x0
#define PDOA_MODE_1 0x1                 // RF1 receives preamble, RF2 receives STS

// SYS_CFG (0x00:0x10) fields
#define SYS_CFG_CP_SPC_SHIFT 12         // STS packet configuration (1 = STS after SFD)
#define SYS_CFG_CP_SPC_MASK 0x3000
#define SYS_CFG_CP_SDC_MASK 0x8000      // STS deterministic code (no AES key needed)
#define SYS_CFG_PDOA_MODE_SHIFT 16
#define SYS_CFG_PDOA_MODE_MASK 0x30000

// SYS_STATUS (0x00:0x44) bits used for PDoA validity
#define SYS_STATUS_CIA_DONE 0x400       // bit 10
#define SYS_STATUS_CIA_ERR 0x40000      // bit 18
#define SYS_STATUS_CP_ERR 0x10000000    // bit 28, STS error

#define PDOA_STS_LEN 64                 // STS length in symbols
#define PDOA_STS_MAN_TH 16              // CIA STS lower bound for PDoA mode 1 + STS 64 (Qorvo formula)
#define STS_MAN_TH_MASK 0x7F0000        // bits 22:16 of STS_CONF_0 (0x0E:0x12)

#define PDOA_CIA_TIMEOUT_US 2000        // max wait for CIA after a frame is received
#define PDOA_REJECT_STS_ERRORS 1        // set to 0 if every reading gets rejected

#define LAMBDA_CH5_MM 46.196f           // c / 6489.6 MHz
#define LAMBDA_CH9_MM 37.534f           // c / 7987.2 MHz
#define PDOA_DEFAULT_ANTENNA_SPACING_MM 23.1f  // lambda/2 on channel 5; MEASURE YOUR BOARD

#endif