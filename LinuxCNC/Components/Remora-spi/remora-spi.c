/********************************************************************
* Description:  remora-spi.c
*               This file, 'remora-rpispi.c', is a HAL component that
*               provides and SPI connection to a external STM32 running Remora PRU firmware.
*  				
*		Initially developed for RaspberryPi -> Arduino Due.
*		Further developed for RaspberryPi -> Smoothieboard and clones (LPC1768).
                Even further developed for RaspberryPi -> STM32 boards
*
* Author: Scott Alford
* License: GPL Version 3
*
*		Credit to GP Orcullo and PICnc V2 which originally inspired this
*		and portions of this code is based on stepgen.c by John Kasunich
*		and hm2_rpspi.c by Matsche
*
* Copyright (c) 2024	All rights reserved.
*
* Last change: updated for RPi5 with RP1 southbridge
********************************************************************/


#ifndef UNIT_TEST
#include "rtapi.h"		/* RTAPI realtime OS API */
#include "rtapi_app.h"		/* RTAPI realtime module decls */
#include "hal.h"		/* HAL public API decls */
#endif

#include <math.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <stdio.h>
#include <string.h>
#ifdef UNIT_TEST
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#endif


// Include these in the source directory when using "halcompile --install remora-spi.c"

#ifndef UNIT_TEST
// Other boards (e.g. BigTreeTech CB1) use the Linux spidev and GPIO character devices
#include "gspi.h"
#include "gspi.c"

// Using BCM2835 driver library by Mike McCauley, why reinvent the wheel!
// http://www.airspayce.com/mikem/bcm2835/index.html
#include "bcm2835.h"
#include "bcm2835.c"

// Raspberry Pi 5 uses the RP1
#include "rp1lib.h"
#include "rp1lib.c"
#include "gpiochip_rp1.h"
#include "gpiochip_rp1.c"
#include "spi-dw.h"
#include "spi-dw.c"

#include "dtcboards.h"
#else
#ifndef GSPI_DEFAULT_GPIOCHIP
#define GSPI_DEFAULT_GPIOCHIP "/dev/gpiochip0"
#endif
#endif

#include "remora.h"

#define MODNAME "remora-spi"
#define PREFIX "remora"

#ifndef UNIT_TEST
MODULE_AUTHOR("Scott Alford AKA scotta");
MODULE_DESCRIPTION("Driver for Remora STM32 control boards")
MODULE_LICENSE("GPL v3");
#endif

#define RPI5_RP1_PERI_BASE 0x7c000000

/***********************************************************************
*                STRUCTURES AND GLOBAL VARIABLES                       *
************************************************************************/

typedef struct {
	hal_bit_t		*SPIenable;
	hal_bit_t		*SPIreset;
	hal_bit_t		*PRUreset;
	bool			SPIresetOld;
	hal_bit_t		*SPIstatus;
	hal_bit_t		*PRUovertemp;		// the board shut down on MCU over temperature (latched until it sends data again)
	hal_u32_t		*badHeader;			// header of the last rejected reply from the board
	hal_u32_t		*badCount;			// rejected replies since LinuxCNC started
	hal_u32_t		*xferErrors;		// transfers the host SPI driver could not complete (timeout, ioctl error)
	hal_u32_t		*badRunMax;			// longest run of consecutive bad replies since LinuxCNC started
	hal_u32_t		*crcErrors;			// replies rejected by CRC-8
	hal_bit_t 		*stepperEnable[JOINTS];
	int				pos_mode[JOINTS];
	hal_float_t 	*pos_cmd[JOINTS];			// pin: position command (position units)
	hal_float_t 	*vel_cmd[JOINTS];			// pin: velocity command (position units/sec)
	hal_float_t 	*pos_fb[JOINTS];			// pin: position feedback (position units)
	hal_s32_t		*count[JOINTS];				// pin: psition feedback (raw counts)
	hal_float_t 	pos_scale[JOINTS];			// param: steps per position unit
	float 			freq[JOINTS];				// param: frequency command sent to PRU
	hal_float_t 	*freq_cmd[JOINTS];			// pin: frequency command monitoring, available in LinuxCNC
	hal_float_t 	maxvel[JOINTS];				// param: max velocity, (pos units/sec)
	hal_float_t 	maxaccel[JOINTS];			// param: max accel (pos units/sec^2)
	hal_float_t		*pgain[JOINTS];
	hal_float_t		*ff1gain[JOINTS];
	hal_float_t		*deadband[JOINTS];
	//float 			old_pos_cmd[JOINTS];		// previous position command (counts)
	//float 			old_pos_cmd_raw[JOINTS];		// previous position command (counts)
	float 			old_scale[JOINTS];			// stored scale value
	float 			scale_recip[JOINTS];		// reciprocal value used for scaling
	float			prev_cmd[JOINTS];
	float			cmd_d[JOINTS];					// command derivative
	double			cmd_hist[JOINTS][8];			// recent pos_cmd ring buffer for feedback-delay matching
	uint8_t			cmd_hist_head[JOINTS];
	uint8_t			cmd_hist_init[JOINTS];
	hal_float_t 	*setPoint[VARIABLES];
	hal_float_t 	*processVariable[VARIABLES];
	hal_bit_t   	*outputs[DIGITAL_OUTPUTS];
	hal_bit_t   	*inputs[DIGITAL_INPUTS*2];
} data_t;

static data_t *data;

#pragma pack(push, 1)

typedef union
{
  // this allow structured access to the outgoing SPI data without having to move it
  // this is the same structure as the PRU rxData structure
  struct
  {
    uint8_t txBuffer[SPIBUFSIZE];
  };
  struct
  {
	int32_t header;
    int32_t jointFreqCmd[JOINTS];
    float 	setPoint[VARIABLES];
	uint8_t jointEnable;
	uint16_t outputs;
    uint8_t crc;
  };
} txData_t;

static txData_t txData;


typedef union
{
  // this allow structured access to the incoming SPI data without having to move it
  // this is the same structure as the PRU txData structure
  struct
  {
    uint8_t rxBuffer[SPIBUFSIZE];
  };
  struct
  {
    int32_t header;
    int32_t jointFeedback[JOINTS];
    float 	processVariable[VARIABLES];
    uint16_t inputs;
    uint8_t pad;
    uint8_t crc;
  };
} rxData_t;

#pragma pack(pop)
static rxData_t rxData;



/* other globals */
static int 			comp_id;				// component ID
static const char 	*modname = MODNAME;
static const char 	*prefix = PREFIX;

static bool			bcm;					// use BCM2835 driver
static bool			rp1;					// use RP1 driver
static bool			gspi;					// use the generic Linux spidev driver
static int			gspi_registers;			// generic driver: frames on the Allwinner SPI registers (GSPI_REGISTERS_*)

static int 			num_chan = 0;			// number of step generators configured
static long 		old_dtns;				// update_freq function period in nsec - (THIS IS RUNNING IN THE PI)
static double		dt;						// update_freq period in seconds  - (THIS IS RUNNING IN THE PI)
static double 		recip_dt;				// recprocal of period, avoids divides

static int64_t 		accum[JOINTS] = { 0 };
static int32_t 		count[JOINTS] = { 0 };
static int32_t 		old_count[JOINTS] = { 0 };
static int8_t		filter_count[JOINTS] = { 0 };
static int32_t		accum_diff = 0;

typedef enum CONTROL { POSITION, VELOCITY, INVALID } CONTROL;

char *ctrl_type[JOINTS] = { "p" };
RTAPI_MP_ARRAY_STRING(ctrl_type,JOINTS,"control type (pos or vel)");

int PRU_base_freq = -1;
RTAPI_MP_INT(PRU_base_freq, "PRU base thread frequency");

// for BCM based SPI (Raspberry Pi 5)
int SPI_clk_div = -1;
RTAPI_MP_INT(SPI_clk_div, "SPI clock divider");

// for RP1 based SPI (Raspberry Pi 5)
int SPI_num = -1;
RTAPI_MP_INT(SPI_num, "SPI number");

int CS_num = -1;
RTAPI_MP_INT(CS_num, "CS number");

int32_t SPI_freq = -1;
RTAPI_MP_INT(SPI_freq, "SPI frequency");

// for the generic Linux driver (boards other than the Raspberry Pi, e.g. BigTreeTech CB1)
char *spi_backend = "auto";
RTAPI_MP_STRING(spi_backend, "SPI driver: auto (Raspberry Pi drivers on a Pi, SPI registers on Allwinner, spidev otherwise), sunxi (Allwinner SPI registers or fail) or spidev");

char *spi_dev = "";
RTAPI_MP_STRING(spi_dev, "spidev device for the generic driver, default: first /dev/spidevB.C found");

char *reset_pin = "";
RTAPI_MP_STRING(reset_pin, "PRU reset GPIO for the generic driver, line number or port name like PH9");

char *reset_chip = GSPI_DEFAULT_GPIOCHIP;
RTAPI_MP_STRING(reset_chip, "gpiochip of reset_pin for the generic driver");

char *spi_cs_pin = "";
RTAPI_MP_STRING(spi_cs_pin, "chip select GPIO for the generic driver when the SPI CS is not on the header (CB1), line number or port name like PC10");

char *spi_cs_chip = GSPI_DEFAULT_GPIOCHIP;
RTAPI_MP_STRING(spi_cs_chip, "gpiochip of spi_cs_pin for the generic driver");

// One SPI frame per servo period instead of a READ and a WRITE about 0.1 ms apart. A slow board
// (STM32G0 under base thread load) handles the frame end in an interrupt that can be later than
// that gap: the second frame then lands on an SPI/DMA that is not re-armed yet and the replies
// come back shifted or as zeros. Costs one servo period of command latency.
int single_frame = 1;
RTAPI_MP_INT(single_frame, "1 (default): one WRITE frame per servo period, its reply is the feedback; 0: separate READ and WRITE frames");

// Feedback pipeline delay (servo periods) between pos_cmd and the matching jointFeedback reply.
// single_frame=1 + MCU prepareTxFrame() snapshot in rearm() = 3 periods; single_frame=0 = 2 periods.
// Matching error = cmd[k - delay] - fb[k] eliminates the L*v steady-state lead and decel overshoot.
int fb_delay_cycles = -1;
RTAPI_MP_INT(fb_delay_cycles, "servo periods of SPI feedback delay for error matching (-1 auto: 3 for single_frame=1, 2 for single_frame=0; 0 off)");

static int reset_gpio_pin = 25;				// RPI GPIO pin number used to force watchdog reset of the PRU 




/***********************************************************************
*                  LOCAL FUNCTION DECLARATIONS                         *
************************************************************************/
#ifndef UNIT_TEST
static int rt_peripheral_init(void);
static int rt_bcm2835_init(void);
static int rt_rp1lib_init(void);
#endif

static void update_freq(void *arg, long period);
static void spi_write();
static void spi_read();
static int spi_transfer();

// CRC-8/SMBUS (poly 0x07, init 0x00, no reflect, xorout 0x00)
static uint8_t remora_crc8(const uint8_t *buf, size_t len)
{
	uint8_t crc = 0x00;
	size_t i;
	int bit;
	for (i = 0; i < len; i++)
	{
		crc ^= buf[i];
		for (bit = 0; bit < 8; bit++)
		{
			crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
		}
	}
	return crc;
}

// consecutive failed host transfers tolerated before the link counts as lost: a single one is a
// late or preempted thread on the host, not the board (the board drops the partial frame)
#define XFER_FAIL_MAX	3
static int xfer_fail_run = 0;

// consecutive replies with an unknown header tolerated while the link is up (the board's own
// E-stop and over temperature headers act at once). The board keeps receiving the commands
// while only its reply is broken (M8P: rejected=0 while the host sees zeros / 0xffffffff for a
// few frames), so during such a run the feedback is dead-reckoned from the commanded step
// rate instead of being frozen. Module parameter bad_reply_max, default 10 (10 ms at 1 kHz).
int bad_reply_max = 10;
RTAPI_MP_INT(bad_reply_max, "consecutive bad replies tolerated before SPI-status drops (default 10, min 1)");
static int bad_reply_run = 0;

// while a reply is unusable: advance the position feedback by what the board was told to step
static void dead_reckon(void)
{
	int i;
	for (i = 0; i < JOINTS; i++)
	{
		{ double d = data->freq[i] * dt; count[i] += (int32_t)(d >= 0 ? d + 0.5 : d - 0.5); }
		old_count[i] = count[i];
		*(data->count[i]) = count[i];
		*(data->pos_fb[i]) = (float)(count[i]) / data->pos_scale[i];
	}
}
static CONTROL parse_ctrl_type(const char *ctrl);

/***********************************************************************
*                       INIT AND EXIT CODE                             *
************************************************************************/

#ifndef UNIT_TEST
int rtapi_app_main(void)
{
    char name[HAL_NAME_LEN + 1];
	int n, retval;

	for (n = 0; n < JOINTS; n++) {
		if(parse_ctrl_type(ctrl_type[n]) == INVALID) {
			rtapi_print_msg(RTAPI_MSG_ERR,
					"STEPGEN: ERROR: bad control type '%s' for axis %i (must be 'p' or 'v')\n",
					ctrl_type[n], n);
			return -1;
		}
    }

	
	// check to see PRU chip type has been set at the command line
	/*
	if (!strcmp(chip_type, "LPC") || !strcmp(chip_type, "lpc"))
	{
		rtapi_print_msg(RTAPI_MSG_INFO,"PRU: Chip type set to LPC\n");
		chip = LPC;
	}
	else if (!strcmp(chip_type, "STM") || !strcmp(chip_type, "stm"))
	{
		rtapi_print_msg(RTAPI_MSG_INFO,"PRU: Chip type set to STM\n");
		chip = STM;
	}
	else
	{
		rtapi_print_msg(RTAPI_MSG_ERR, "ERROR: PRU chip type (must be 'LPC' or 'STM')\n");
		return -1;
	}
	*/
	
	// check to see if the PRU base frequency has been set at the command line
	if (PRU_base_freq != -1)
	{
		if ((PRU_base_freq < 10000) || (PRU_base_freq > 240000))	// STM32G0 boards run 20 kHz with 5 stepgens
		{
			rtapi_print_msg(RTAPI_MSG_ERR, "ERROR: PRU base frequency incorrect\n");
			return -1;
		}
	}
	else
	{
		PRU_base_freq = PRU_BASEFREQ;
	}
	

    // connect to the HAL, initialise the driver
    comp_id = hal_init(modname);
    if (comp_id < 0)
	{
		rtapi_print_msg(RTAPI_MSG_ERR, "%s ERROR: hal_init() failed \n", modname);
		return -1;
    }

	// allocate shared memory
	data = hal_malloc(sizeof(data_t));
	if (data == 0) {
		rtapi_print_msg(RTAPI_MSG_ERR,
			"%s: ERROR: hal_malloc() failed\n", modname);
		hal_exit(comp_id);
		return -1;
	}
	
	bcm = false;
	rp1 = false;
	gspi = false;

	// initialise the gpio and spi peripherals
	if(!rt_peripheral_init())
	{
	  rtapi_print_msg(RTAPI_MSG_ERR,"rt_peripheral_init failed.\n");
	  hal_exit(comp_id);
      return -1;
		
	}

	// export remoraPRU SPI enable and status bits
	retval = hal_pin_bit_newf(HAL_IN, &(data->SPIenable),
			comp_id, "%s.SPI-enable", prefix);
	if (retval != 0) goto error;
	
	retval = hal_pin_bit_newf(HAL_IN, &(data->SPIreset),
			comp_id, "%s.SPI-reset", prefix);
	if (retval != 0) goto error;

	retval = hal_pin_bit_newf(HAL_OUT, &(data->SPIstatus),
			comp_id, "%s.SPI-status", prefix);
	if (retval != 0) goto error;

	retval = hal_pin_bit_newf(HAL_OUT, &(data->PRUovertemp),
			comp_id, "%s.PRU-overtemp", prefix);
	if (retval != 0) goto error;
	*(data->PRUovertemp) = 0;

	// the last rejected reply, readable with halcmd whatever the rtapi logging does
	retval = hal_pin_u32_newf(HAL_OUT, &(data->badHeader),
			comp_id, "%s.SPI-bad-header", prefix);
	if (retval != 0) goto error;
	*(data->badHeader) = 0;

	retval = hal_pin_u32_newf(HAL_OUT, &(data->badCount),
			comp_id, "%s.SPI-bad-count", prefix);
	if (retval != 0) goto error;
	*(data->badCount) = 0;

	retval = hal_pin_u32_newf(HAL_OUT, &(data->xferErrors),
			comp_id, "%s.SPI-transfer-errors", prefix);
	if (retval != 0) goto error;
	*(data->xferErrors) = 0;

	retval = hal_pin_u32_newf(HAL_OUT, &(data->badRunMax),
			comp_id, "%s.SPI-bad-run-max", prefix);
	if (retval != 0) goto error;
	*(data->badRunMax) = 0;

	retval = hal_pin_u32_newf(HAL_OUT, &(data->crcErrors),
			comp_id, "%s.SPI-crc-errors", prefix);
	if (retval != 0) goto error;
	*(data->crcErrors) = 0;

	if (bcm == true)
	{
		bcm2835_gpio_fsel(reset_gpio_pin, BCM2835_GPIO_FSEL_OUTP);

	}
	else if (rp1 == true)
	{
		gpio_set_fsel(reset_gpio_pin, GPIO_FSEL_OUTPUT);
	}
	
	retval = hal_pin_bit_newf(HAL_IN, &(data->PRUreset),
			comp_id, "%s.PRU-reset", prefix);
	if (retval != 0) goto error;

    // export all the variables for each joint
    for (n = 0; n < JOINTS; n++) {
		// export pins

		data->pos_mode[n] = (parse_ctrl_type(ctrl_type[n]) == POSITION);
/*
This is throwing errors from axis.py for some reason...
		
		if (data->pos_mode[n]){
			rtapi_print_msg(RTAPI_MSG_ERR, "Creating pos_mode[%d] = %d\n", n, data->pos_mode[n]);
			retval = hal_pin_float_newf(HAL_IN, &(data->pos_cmd[n]),
					comp_id, "%s.joint.%01d.pos-cmd", prefix, n);
			if (retval < 0) goto error;
			*(data->pos_cmd[n]) = 0.0;
		} else {
			rtapi_print_msg(RTAPI_MSG_ERR, "Creating vel_mode[%d] = %d\n", n, data->pos_mode[n]);
			retval = hal_pin_float_newf(HAL_IN, &(data->vel_cmd[n]),
					comp_id, "%s.joint.%01d.vel-cmd", prefix, n);
			if (retval < 0) goto error;
			*(data->vel_cmd[n]) = 0.0;			
		}
*/

		retval = hal_pin_bit_newf(HAL_IN, &(data->stepperEnable[n]),
				comp_id, "%s.joint.%01d.enable", prefix, n);
		if (retval != 0) goto error;

		retval = hal_pin_float_newf(HAL_IN, &(data->pos_cmd[n]),
				comp_id, "%s.joint.%01d.pos-cmd", prefix, n);
		if (retval < 0) goto error;
		*(data->pos_cmd[n]) = 0.0;
		
		if (data->pos_mode[n] == 0){
			retval = hal_pin_float_newf(HAL_IN, &(data->vel_cmd[n]),
					comp_id, "%s.joint.%01d.vel-cmd", prefix, n);
			if (retval < 0) goto error;
			*(data->vel_cmd[n]) = 0.0;			
		}

		retval = hal_pin_float_newf(HAL_OUT, &(data->freq_cmd[n]),
		        comp_id, "%s.joint.%01d.freq-cmd", prefix, n);
		if (retval < 0) goto error;
		*(data->freq_cmd[n]) = 0.0;

		retval = hal_pin_float_newf(HAL_OUT, &(data->pos_fb[n]),
		        comp_id, "%s.joint.%01d.pos-fb", prefix, n);
		if (retval < 0) goto error;
		*(data->pos_fb[n]) = 0.0;
		
		retval = hal_param_float_newf(HAL_RW, &(data->pos_scale[n]),
		        comp_id, "%s.joint.%01d.scale", prefix, n);
		if (retval < 0) goto error;
		data->pos_scale[n] = 1.0;

		retval = hal_pin_s32_newf(HAL_OUT, &(data->count[n]),
		        comp_id, "%s.joint.%01d.counts", prefix, n);
		if (retval < 0) goto error;
		*(data->count[n]) = 0;
		
		retval = hal_pin_float_newf(HAL_IN, &(data->pgain[n]),
				comp_id, "%s.joint.%01d.pgain", prefix, n);
		if (retval < 0) goto error;
		*(data->pgain[n]) = 0.0;
		
		retval = hal_pin_float_newf(HAL_IN, &(data->ff1gain[n]),
				comp_id, "%s.joint.%01d.ff1gain", prefix, n);
		if (retval < 0) goto error;
		*(data->ff1gain[n]) = 0.0;
		
		retval = hal_pin_float_newf(HAL_IN, &(data->deadband[n]),
				comp_id, "%s.joint.%01d.deadband", prefix, n);
		if (retval < 0) goto error;
		*(data->deadband[n]) = 0.0;
		
		retval = hal_param_float_newf(HAL_RW, &(data->maxaccel[n]),
		        comp_id, "%s.joint.%01d.maxaccel", prefix, n);
		if (retval < 0) goto error;
		data->maxaccel[n] = 1.0;
	}

	for (n = 0; n < VARIABLES; n++) {
	// export pins

		retval = hal_pin_float_newf(HAL_IN, &(data->setPoint[n]),
		        comp_id, "%s.SP.%01d", prefix, n);
		if (retval < 0) goto error;
		*(data->setPoint[n]) = 0.0;

		retval = hal_pin_float_newf(HAL_OUT, &(data->processVariable[n]),
		        comp_id, "%s.PV.%01d", prefix, n);
		if (retval < 0) goto error;
		*(data->processVariable[n]) = 0.0;
	}

	for (n = 0; n < DIGITAL_OUTPUTS; n++) {
		retval = hal_pin_bit_newf(HAL_IN, &(data->outputs[n]),
				comp_id, "%s.output.%02d", prefix, n);
		if (retval != 0) goto error;
		*(data->outputs[n])=0;
	}

	for (n = 0; n < DIGITAL_INPUTS; n++) {
		retval = hal_pin_bit_newf(HAL_OUT, &(data->inputs[n]),
				comp_id, "%s.input.%02d", prefix, n);
		if (retval != 0) goto error;
		*(data->inputs[n])=0;
			
		retval = hal_pin_bit_newf(HAL_OUT, &(data->inputs[n+DIGITAL_INPUTS]),
				comp_id, "%s.input.%02d.not", prefix, n);
		if (retval != 0) goto error;
		*(data->inputs[n+DIGITAL_INPUTS])=1;   
	}

	error:
	if (retval < 0) {
		rtapi_print_msg(RTAPI_MSG_ERR,
		        "%s: ERROR: pin export failed with err=%i\n",
		        modname, retval);
		hal_exit(comp_id);
		return -1;
	}


	// Export functions
	rtapi_snprintf(name, sizeof(name), "%s.update-freq", prefix);
	retval = hal_export_funct(name, update_freq, data, 1, 0, comp_id);
	if (retval < 0) {
		rtapi_print_msg(RTAPI_MSG_ERR,
		        "%s: ERROR: update function export failed\n", modname);
		hal_exit(comp_id);
		return -1;
	}

	rtapi_snprintf(name, sizeof(name), "%s.write", prefix);
	/* converts float/double HAL pins into the TX frame */
	retval = hal_export_funct(name, spi_write, 0, 1, 0, comp_id);
	if (retval < 0) {
		rtapi_print_msg(RTAPI_MSG_ERR,
		        "%s: ERROR: write function export failed\n", modname);
		hal_exit(comp_id);
		return -1;
	}

	rtapi_snprintf(name, sizeof(name), "%s.read", prefix);
	retval = hal_export_funct(name, spi_read, data, 1, 0, comp_id);
	if (retval < 0) {
		rtapi_print_msg(RTAPI_MSG_ERR,
		        "%s: ERROR: read function export failed\n", modname);
		hal_exit(comp_id);
		return -1;
	}

	rtapi_print_msg(RTAPI_MSG_INFO, "%s: installed driver\n", modname);
	hal_ready(comp_id);
    return 0;
}

// SPI0's chip selects GPIO8 (CE0) / GPIO7 (CE1) are driven by the kernel as GPIOs (cs-gpios in the
// device tree, Raspberry Pi OS since kernel 5.4). Without that property they are the SPI's own pins.
#define RPI_SPI0_CS_GPIOS	"/proc/device-tree/soc/spi@7e204000/cs-gpios"

void rtapi_app_exit(void)
{
	if (bcm == true && access(RPI_SPI0_CS_GPIOS, F_OK) == 0)
	{
		// bcm2835_spi_begin() switched the chip selects to SPI0's own function (ALT0). The kernel's
		// spidev (remora-upload at the next LinuxCNC start) toggles them as GPIOs, which a pin in ALT0
		// no longer follows: the board is never selected and every byte reads 0xFF until the Pi
		// reboots. Give them back as the kernel had them: outputs, high (not selected). MISO, MOSI
		// and SCLK stay in ALT0, spidev needs them there (bcm2835_spi_end() would make them inputs)
		bcm2835_gpio_set(RPI_GPIO_P1_24);
		bcm2835_gpio_set(RPI_GPIO_P1_26);
		bcm2835_gpio_fsel(RPI_GPIO_P1_24, BCM2835_GPIO_FSEL_OUTP);
		bcm2835_gpio_fsel(RPI_GPIO_P1_26, BCM2835_GPIO_FSEL_OUTP);
	}

	if (gspi == true)
	{
		gspi_reset_close();
		gspi_cs_close();
		gspi_close();
	}

    hal_exit(comp_id);
}


/***********************************************************************
*                   LOCAL FUNCTION DEFINITIONS                         *
************************************************************************/

int rt_peripheral_init(void)
{
	FILE *fp;
    int i, j;
    char buf[256];
    size_t buflen;
    char *cptr;
    const int DTC_MAX = 8;
    const char *dtcs[DTC_MAX + 1];
    
    // assume were only running on >RPi3
    
    if ((fp = fopen("/proc/device-tree/compatible" , "rb"))){

        // Read the 'compatible' string-list from the device-tree
        buflen = fread(buf, 1, sizeof(buf) - 1, fp);
        fclose(fp);
        if(buflen == 0) {
            rtapi_print_msg(RTAPI_MSG_ERR,"Failed to read platform identity.\n");
            return 0;
        }
        buf[buflen] = '\0';

        // Decompose the device-tree buffer into a string-list with the pointers to
        // each string in dtcs. Don't go beyond the buffer's size.
        memset(dtcs, 0, sizeof(dtcs));
        for(i = 0, cptr = buf; i < DTC_MAX && cptr; i++) {
            dtcs[i] = cptr;
            j = strlen(cptr);
            if((size_t)((cptr - buf) + j + 1) < buflen)
                cptr += j + 1;
            else
                cptr = NULL;
        }

        // check every entry, the board model is not always the first one
        for(i = 0; dtcs[i] != NULL; i++) {
            if(        !strcmp(dtcs[i], DTC_RPI_MODEL_4B)
                ||    !strcmp(dtcs[i], DTC_RPI_MODEL_4CM)
                ||    !strcmp(dtcs[i], DTC_RPI_MODEL_400)
                ||    !strcmp(dtcs[i], DTC_RPI_MODEL_3BP)
                ||    !strcmp(dtcs[i], DTC_RPI_MODEL_3AP)
                ||    !strcmp(dtcs[i], DTC_RPI_MODEL_3B)) {
                rtapi_print_msg(RTAPI_MSG_ERR, "Raspberry Pi 3 or 4, using BCM2835 driver\n");
                bcm = true;
                break;    // Found our supported board
            } else if(!strcmp(dtcs[i], DTC_RPI_MODEL_5B) || !strcmp(dtcs[i], DTC_RPI_MODEL_5CM)) {
                rtapi_print_msg(RTAPI_MSG_ERR, "Raspberry Pi 5, using rp1 driver\n");
                rp1 = true;
                break;    // Found our supported board
            }
        }

        if (!bcm && !rp1) {
            rtapi_print_msg(RTAPI_MSG_ERR, "No supported Raspberry Pi detected (%s), using the generic spidev driver\n",
                            dtcs[0] ? dtcs[0] : "unknown board");
        }
        fclose(fp);
    } else {
        rtapi_print_msg(RTAPI_MSG_ERR,"Cannot open '/proc/device-tree/compatible' for read.\n");
    }

    gspi_registers = GSPI_REGISTERS_AUTO;
    if (!strcmp(spi_backend, "spidev")) {
        if (bcm || rp1) {
            rtapi_print_msg(RTAPI_MSG_ERR, "spi_backend=spidev, using the generic spidev driver instead of the Raspberry Pi driver\n");
        }
        bcm = false;
        rp1 = false;
        gspi_registers = GSPI_REGISTERS_NEVER;
    } else if (!strcmp(spi_backend, "sunxi")) {
        if (bcm || rp1) {
            rtapi_print_msg(RTAPI_MSG_ERR, "ERROR: spi_backend=sunxi is for Allwinner boards, not a Raspberry Pi\n");
            return 0;
        }
        gspi_registers = GSPI_REGISTERS_REQUIRED;
    } else if (strcmp(spi_backend, "auto")) {
        rtapi_print_msg(RTAPI_MSG_ERR, "ERROR: spi_backend must be 'auto', 'sunxi' or 'spidev'\n");
        return 0;
    }

    gspi = !bcm && !rp1;

	if (bcm == true)
	{
		// Map the RPi BCM2835 peripherals - uses "rtapi_open_as_root" in place of "open"
		if (!rt_bcm2835_init())
		{
		  rtapi_print_msg(RTAPI_MSG_ERR,"rt_bcm2835_init failed. Are you running with root privlages??\n");
		  return 0;
		}

		// Set the SPI0 pins to the Alt 0 function to enable SPI0 access, setup CS register
		// and clear TX and RX fifos
		if (!bcm2835_spi_begin())
		{
		  rtapi_print_msg(RTAPI_MSG_ERR,"bcm2835_spi_begin failed. Are you running with root privlages??\n");
		  return 0;
		}

		// Configure SPI0
		bcm2835_spi_setBitOrder(BCM2835_SPI_BIT_ORDER_MSBFIRST);      // The default
		bcm2835_spi_setDataMode(BCM2835_SPI_MODE0);                   // The default

		//bcm2835_spi_setClockDivider(BCM2835_SPI_CLOCK_DIVIDER_128);		// 3.125MHz on RPI3
		//bcm2835_spi_setClockDivider(BCM2835_SPI_CLOCK_DIVIDER_64);		// 6.250MHz on RPI3
		//bcm2835_spi_setClockDivider(BCM2835_SPI_CLOCK_DIVIDER_32);		// 12.5MHz on RPI3
		//bcm2835_spi_setClockDivider(BCM2835_SPI_CLOCK_DIVIDER_16);		// 25MHz on RPI3
		
		// check if the default SPI clock divider has been overriden at the command line
		if (SPI_clk_div != -1)
		{
			// check that the setting is a power of 2
			if ((SPI_clk_div & (SPI_clk_div - 1)) == 0)
			{
				bcm2835_spi_setClockDivider(SPI_clk_div);
				rtapi_print_msg(RTAPI_MSG_INFO,"PRU: SPI clk divider overridden and set to %d\n", SPI_clk_div);			
			}
			else
			{
				// it's not a power of 2
				rtapi_print_msg(RTAPI_MSG_ERR,"ERROR: PRU SPI clock divider incorrect\n");
				return 0;
			}	
		}
		else
		{
			bcm2835_spi_setClockDivider(BCM2835_SPI_CLOCK_DIVIDER_16);
			rtapi_print_msg(RTAPI_MSG_INFO,"PRU: SPI default clk divider set to 16\n");
		}

		bcm2835_spi_chipSelect(BCM2835_SPI_CS0);                      // The default
		bcm2835_spi_setChipSelectPolarity(BCM2835_SPI_CS0, LOW);      // the default


		/* RPI_GPIO_P1_19        = 10 		MOSI when SPI0 in use
		 * RPI_GPIO_P1_21        =  9 		MISO when SPI0 in use
		 * RPI_GPIO_P1_23        = 11 		CLK when SPI0 in use
		 * RPI_GPIO_P1_24        =  8 		CE0 when SPI0 in use
		 * RPI_GPIO_P1_26        =  7 		CE1 when SPI0 in use
		 */

		// Configure pullups on SPI0 pins - source termination and CS high (does this allows for higher clock frequencies??? wiring is more important here)
		bcm2835_gpio_set_pud(RPI_GPIO_P1_19, BCM2835_GPIO_PUD_DOWN);	// MOSI
		bcm2835_gpio_set_pud(RPI_GPIO_P1_21, BCM2835_GPIO_PUD_DOWN);	// MISO
		bcm2835_gpio_set_pud(RPI_GPIO_P1_24, BCM2835_GPIO_PUD_UP);		// CS0			
	}
	else if (rp1 == true)
	{
		if (rt_rp1lib_init() != 1)                                // returns -1 or errno on failure
		{
			rtapi_print_msg(RTAPI_MSG_ERR,"rt_rp1_init failed.\n");
			return 0;
		}

		if (SPI_num == -1) SPI_num = 0; // default to SPI0
		if (CS_num == -1) CS_num = 0; // default to CS0
		if (SPI_freq == -1) SPI_freq = 20000000; // default to 20MHz
		
		if (rp1spi_init(SPI_num, CS_num, SPI_MODE_0, SPI_freq) != 1)  // SPIx, CSx, mode, freq, returns -1 on failure
		{
			rtapi_print_msg(RTAPI_MSG_ERR,"rp1spi_init failed.\n");
			return 0;
		}
	}
	else if (gspi == true)
	{
		const char *dev = spi_dev[0] ? spi_dev : gspi_find_device();

		if (dev == NULL)
		{
			rtapi_print_msg(RTAPI_MSG_ERR, "remora-spi: no /dev/spidev device found, enable spidev with a device tree overlay\n");
			return 0;
		}

		if (SPI_freq == -1) SPI_freq = GSPI_DEFAULT_FREQ;

		if (!gspi_init(dev, SPI_freq, gspi_registers))
		{
			return 0;
		}

		// chip select on a GPIO, for boards without the SPI CS on the header (CB1)
		if (spi_cs_pin[0])
		{
			if (!gspi_cs_init(spi_cs_chip, spi_cs_pin))
			{
				gspi_close();
				return 0;
			}
		}

		// the PRU reset pin is optional, only used when the firmware config has a "Reset Pin" module
		if (reset_pin[0])
		{
			if (!gspi_reset_init(reset_chip, reset_pin))
			{
				gspi_cs_close();
				gspi_close();
				return 0;
			}
		}
		else
		{
			rtapi_print_msg(RTAPI_MSG_ERR, "remora-spi: no reset_pin set, %s.PRU-reset has no effect\n", prefix);
		}
	}
	else
	{
		return 0;
	}

	return 1;
}

// This is the same as the standard bcm2835 library except for the use of
// "rtapi_open_as_root" in place of "open"

int rt_bcm2835_init(void)
{
    int  memfd;
    int  ok;
    FILE *fp;

    if (debug) 
    {
        bcm2835_peripherals = (uint32_t*)BCM2835_PERI_BASE;

	bcm2835_pads = bcm2835_peripherals + BCM2835_GPIO_PADS/4;
	bcm2835_clk  = bcm2835_peripherals + BCM2835_CLOCK_BASE/4;
	bcm2835_gpio = bcm2835_peripherals + BCM2835_GPIO_BASE/4;
	bcm2835_pwm  = bcm2835_peripherals + BCM2835_GPIO_PWM/4;
	bcm2835_spi0 = bcm2835_peripherals + BCM2835_SPI0_BASE/4;
	bcm2835_bsc0 = bcm2835_peripherals + BCM2835_BSC0_BASE/4;
	bcm2835_bsc1 = bcm2835_peripherals + BCM2835_BSC1_BASE/4;
	bcm2835_st   = bcm2835_peripherals + BCM2835_ST_BASE/4;
	bcm2835_aux  = bcm2835_peripherals + BCM2835_AUX_BASE/4;
	bcm2835_spi1 = bcm2835_peripherals + BCM2835_SPI1_BASE/4;

	return 1; /* Success */
    }

    /* Figure out the base and size of the peripheral address block
    // using the device-tree. Required for RPi2/3/4, optional for RPi 1
    */
    if ((fp = fopen(BMC2835_RPI2_DT_FILENAME , "rb")))
    {
        unsigned char buf[16];
        uint32_t base_address;
        uint32_t peri_size;
        if (fread(buf, 1, sizeof(buf), fp) >= 8)
        {
            base_address = (buf[4] << 24) |
              (buf[5] << 16) |
              (buf[6] << 8) |
              (buf[7] << 0);
            
            peri_size = (buf[8] << 24) |
              (buf[9] << 16) |
              (buf[10] << 8) |
              (buf[11] << 0);
            
            if (!base_address)
            {
                /* looks like RPI 4 */
                base_address = (buf[8] << 24) |
                      (buf[9] << 16) |
                      (buf[10] << 8) |
                      (buf[11] << 0);
                      
                peri_size = (buf[12] << 24) |
                (buf[13] << 16) |
                (buf[14] << 8) |
                (buf[15] << 0);
            }
            /* check for valid known range formats */
            if ((buf[0] == 0x7e) &&
                    (buf[1] == 0x00) &&
                    (buf[2] == 0x00) &&
                    (buf[3] == 0x00) &&
                    ((base_address == BCM2835_PERI_BASE) || (base_address == BCM2835_RPI2_PERI_BASE) || (base_address == BCM2835_RPI4_PERI_BASE)))
            {
                bcm2835_peripherals_base = (off_t)base_address;
                bcm2835_peripherals_size = (size_t)peri_size;
                if( base_address == BCM2835_RPI4_PERI_BASE )
                {
                    pud_type_rpi4 = 1;
                }
            }
        
        }
        
	fclose(fp);
    }
    /* else we are prob on RPi 1 with BCM2835, and use the hardwired defaults */

    /* Now get ready to map the peripherals block 
     * If we are not root, try for the new /dev/gpiomem interface and accept
     * the fact that we can only access GPIO
     * else try for the /dev/mem interface and get access to everything
     */
    memfd = -1;
    ok = 0;
    if ((memfd = rtapi_open_as_root("/dev/mem", O_RDWR | O_SYNC)) >= 0)
    {
      /* Base of the peripherals block is mapped to VM */
      bcm2835_peripherals = mapmem("gpio", bcm2835_peripherals_size, memfd, bcm2835_peripherals_base);
      if (bcm2835_peripherals == MAP_FAILED) goto exit;
      
      /* Now compute the base addresses of various peripherals, 
      // which are at fixed offsets within the mapped peripherals block
      // Caution: bcm2835_peripherals is uint32_t*, so divide offsets by 4
      */
      bcm2835_gpio = bcm2835_peripherals + BCM2835_GPIO_BASE/4;
      bcm2835_pwm  = bcm2835_peripherals + BCM2835_GPIO_PWM/4;
      bcm2835_clk  = bcm2835_peripherals + BCM2835_CLOCK_BASE/4;
      bcm2835_pads = bcm2835_peripherals + BCM2835_GPIO_PADS/4;
      bcm2835_spi0 = bcm2835_peripherals + BCM2835_SPI0_BASE/4;
      bcm2835_bsc0 = bcm2835_peripherals + BCM2835_BSC0_BASE/4; /* I2C */
      bcm2835_bsc1 = bcm2835_peripherals + BCM2835_BSC1_BASE/4; /* I2C */
      bcm2835_st   = bcm2835_peripherals + BCM2835_ST_BASE/4;
      bcm2835_aux  = bcm2835_peripherals + BCM2835_AUX_BASE/4;
      bcm2835_spi1 = bcm2835_peripherals + BCM2835_SPI1_BASE/4;

      ok = 1;
    }
    else
    {
      /* Fallback: try /dev/gpiomem (GPIO only) */
      if ((memfd = open("/dev/gpiomem", O_RDWR | O_SYNC) ) < 0) 
	{
	  fprintf(stderr, "bcm2835_init: Unable to open /dev/mem or /dev/gpiomem: %s\n",
		  strerror(errno)) ;
	  goto exit;
	}
      
      /* Base of the peripherals block is mapped to VM */
      bcm2835_peripherals_base = 0;
      bcm2835_peripherals = mapmem("gpio", bcm2835_peripherals_size, memfd, bcm2835_peripherals_base);
      if (bcm2835_peripherals == MAP_FAILED) goto exit;
      bcm2835_gpio = bcm2835_peripherals;
      ok = 1;
    }

exit:
    if (memfd >= 0)
        close(memfd);

    if (!ok)
	bcm2835_close();

    return ok;
}

int rt_rp1lib_init(void)
{
    uint64_t phys_addr = RP1_BAR1;

    DEBUG_PRINT("Initialising RP1 library: %s\n", __func__);

    // rp1_chip is declared in gpiochip_rp1.c
    chip = &rp1_chip;

    inst = rp1_create_instance(chip, phys_addr, NULL);
    if (!inst)
        return -1;

    inst->phys_addr = phys_addr;

    // map memory
    inst->mem_fd = rtapi_open_as_root("/dev/mem", O_RDWR | O_SYNC);
    if (inst->mem_fd < 0)
        return -1;

    inst->priv = mmap(
        NULL,
        RP1_BAR1_LEN,
        PROT_READ | PROT_WRITE,
        MAP_SHARED,
        inst->mem_fd,
        inst->phys_addr
        );

    DEBUG_PRINT("Base address: %11lx, size: %lx, mapped at address: %p\n", inst->phys_addr, RP1_BAR1_LEN, inst->priv);

    if (inst->priv == MAP_FAILED) {
        close(inst->mem_fd);
        inst->mem_fd = -1;
        return -1;
    }

    return 1;
}
#endif


void update_freq(void *arg, long period)
{
	int i;
	data_t *data = (data_t *)arg;
	double max_ac, vel_cmd, dv, new_vel, max_freq, desired_freq;
		   
	double error, command, feedback;
	double periodfp, periodrecip;
	float pgain, ff1gain, deadband;

	// precalculate timing constants
    periodfp = period * 0.000000001;
    periodrecip = 1.0 / periodfp;

    // calc constants related to the period of this function (LinuxCNC SERVO_THREAD)
    // only recalc constants if period changes
    if (period != old_dtns) 			// Note!! period = LinuxCNC SERVO_PERIOD
	{
		old_dtns = period;				// get ready to detect future period changes
		dt = period * 0.000000001; 		// dt is the period of this thread, used for the position loop
		recip_dt = 1.0 / dt;			// calc the reciprocal once here, to avoid multiple divides later
    }

    // loop through generators
	for (i = 0; i < JOINTS; i++)
	{
		// check for scale change
		if (data->pos_scale[i] != data->old_scale[i])
		{
			data->old_scale[i] = data->pos_scale[i];		// get ready to detect future scale changes
			// scale must not be 0
			if ((data->pos_scale[i] < 1e-20) && (data->pos_scale[i] > -1e-20))	// validate the new scale value
				data->pos_scale[i] = 1.0;										// value too small, divide by zero is a bad thing
				// we will need the reciprocal, and the accum is fixed point with
				//fractional bits, so we precalc some stuff
			data->scale_recip[i] = (1.0 / STEP_MASK) / data->pos_scale[i];
		}

		// calculate frequency limit
		//max_freq = PRU_BASEFREQ/(2.0); 	
		max_freq = PRU_base_freq; // step pulses now happen in a single base thread interval


		// check for user specified frequency limit parameter
		if (data->maxvel[i] <= 0.0)
		{
			// set to zero if negative
			data->maxvel[i] = 0.0;
		}
		else
		{
			// parameter is non-zero, compare to max_freq
			desired_freq = data->maxvel[i] * fabs(data->pos_scale[i]);

			if (desired_freq > max_freq)
			{
				// parameter is too high, limit it
				data->maxvel[i] = max_freq / fabs(data->pos_scale[i]);
			}
			else
			{
				// lower max_freq to match parameter
				max_freq = data->maxvel[i] * fabs(data->pos_scale[i]);
			}
		}
		
		/* set internal accel limit to its absolute max, which is
		zero to full speed in one thread period */
		max_ac = max_freq * recip_dt;
		
		// check for user specified accel limit parameter
		if (data->maxaccel[i] <= 0.0)
		{
			// set to zero if negative
			data->maxaccel[i] = 0.0;
		}
		else 
		{
			// parameter is non-zero, compare to max_ac
			if ((data->maxaccel[i] * fabs(data->pos_scale[i])) > max_ac)
			{
				// parameter is too high, lower it
				data->maxaccel[i] = max_ac / fabs(data->pos_scale[i]);
			}
			else
			{
				// lower limit to match parameter
				max_ac = data->maxaccel[i] * fabs(data->pos_scale[i]);
			}
		}

		/* at this point, all scaling, limits, and other parameter
		changes have been handled - time for the main control */

		

		if (data->pos_mode[i]) {

			/* POSITION CONTROL MODE */

			// use Proportional control with feed forward (pgain, ff1gain and deadband)
			
			if (*(data->pgain[i]) != 0)
			{
				pgain = *(data->pgain[i]);
			}
			else
			{
				// 20 s^-1: 20x faster error decay than legacy 1.0 while staying overdamped
				// (0% overshoot, >30x gain margin) with 1-2 ms SPI loop delay at 1 kHz
				pgain = 20.0;
			}
			
			if (*(data->ff1gain[i]) != 0)
			{
				ff1gain = *(data->ff1gain[i]);
			}
			else
			{
				ff1gain = 1.0;
			}
			
			if (*(data->deadband[i]) != 0)
			{
				deadband = *(data->deadband[i]);
			}
			else
			{
				deadband = 1 / fabs(data->pos_scale[i]);
			}	

			// read the command and feedback
			command = *(data->pos_cmd[i]);
			feedback = *(data->pos_fb[i]);

			// Match the reference command to the SPI feedback pipeline delay so the
			// P term does not drive the motor L*v ahead of command and overshoot at
			// deceleration / print borders.
			{
				int delay = fb_delay_cycles >= 0 ? fb_delay_cycles : (single_frame ? 3 : 2);
				if (delay > 7) delay = 7;
				if (!data->cmd_hist_init[i]) {
					int k;
					for (k = 0; k < 8; k++) data->cmd_hist[i][k] = data->prev_cmd[i];
					data->cmd_hist_head[i] = 0;
					data->cmd_hist_init[i] = 1;
				}
				data->cmd_hist_head[i] = (uint8_t)((data->cmd_hist_head[i] + 1) & 7);
				data->cmd_hist[i][data->cmd_hist_head[i]] = command;
				double ref = data->cmd_hist[i][(data->cmd_hist_head[i] - delay) & 7];
				error = ref - feedback;
			}
			
			// apply the deadband
			if (error > deadband)
			{
				error -= deadband;
			}
			else if (error < -deadband)
			{
				error += deadband;
			}
			else
			{
				error = 0;
			}
			
			// calcuate command and derivatives
			data->cmd_d[i] = (command - data->prev_cmd[i]) * periodrecip;
			
			// save old values
			data->prev_cmd[i] = command;
				
			// calculate the output value
			vel_cmd = pgain * error + data->cmd_d[i] * ff1gain;
		
		} else {

			/* VELOCITY CONTROL MODE */
			
			// calculate velocity command in counts/sec
			vel_cmd = *(data->vel_cmd[i]);
		}	
			
		vel_cmd = vel_cmd * data->pos_scale[i];
			
		// apply frequency limit
		if (vel_cmd > max_freq) 
		{
			vel_cmd = max_freq;
		} 
		else if (vel_cmd < -max_freq) 
		{
			vel_cmd = -max_freq;
		}
		
		// calc max change in frequency in one period
		dv = max_ac * dt;
		
		// apply accel limit
		if ( vel_cmd > (data->freq[i] + dv) )
		{
			new_vel = data->freq[i] + dv;
		} 
		else if ( vel_cmd < (data->freq[i] - dv) ) 
		{
			new_vel = data->freq[i] - dv;
		}
		else
		{
			new_vel = vel_cmd;
		}
		
		// test for disabled stepgen
		if (*(data->stepperEnable[i]) == 0) {
			// set velocity to zero
			new_vel = 0;
			data->cmd_hist_init[i] = 0;
		}
		
		data->freq[i] = new_vel;		// to be sent to the PRU
		*(data->freq_cmd[i]) = data->freq[i];	// feedback to LinuxCNC
	}

}


void spi_read()
{
	int i;
	double curr_pos;
	
	// following error spike filter pramaters
	int n = 2;
	int M = 250;

	// Data header. single_frame: the one frame of the cycle is a WRITE carrying the commands
	// spi_write() prepared last cycle; the board answers every frame with its feedback, so this
	// frame is the READ as well. Otherwise the classic READ here and a separate WRITE in spi_write().
	txData.header = single_frame ? PRU_WRITE : PRU_READ;
	if (txData.header != PRU_UPLOAD)
	{
		txData.crc = remora_crc8(txData.txBuffer, SPIBUFSIZE - 1);
	}

	// update the PRUreset output
	// TODO: fix this up to include RP1

#ifndef UNIT_TEST
	if (*(data->PRUreset))
	{ 
		if (bcm == true)
		{
			bcm2835_gpio_set(reset_gpio_pin);
		}
		else if (rp1 == true)
		{
			gpio_set(reset_gpio_pin);
		}
		else if (gspi == true)
		{
			gspi_reset_set(1);
		}
    }
	else
	{
		if (bcm == true)
		{
			bcm2835_gpio_clr(reset_gpio_pin);
		}
		else if (rp1 == true)
		{
			gpio_clear(reset_gpio_pin);
		}
		else if (gspi == true)
		{
			gspi_reset_set(0);
		}
    }
#endif
	
	
	if (*(data->SPIenable))
	{
		if( (*(data->SPIreset) && !(data->SPIresetOld)) || *(data->SPIstatus) )
		{
			// reset rising edge detected, try SPI transfer and reset OR PRU running
			
			// Transfer to and from the PRU
			if (!spi_transfer())
			{
				// the host driver did not complete the frame, rxData holds zeros, not a reply:
				// skip this cycle, the next one tries again
				*(data->xferErrors) += 1;
				if (++xfer_fail_run >= XFER_FAIL_MAX)
				{
					*(data->SPIstatus) = 0;
					rtapi_print_msg(RTAPI_MSG_ERR, "%s: %d SPI transfers in a row failed on the host\n",
									modname, xfer_fail_run);
					xfer_fail_run = 0;
				}
				else if (*(data->SPIstatus))
				{
					dead_reckon();
				}
				data->SPIresetOld = *(data->SPIreset);
				return;
			}
			xfer_fail_run = 0;

			// Verify CRC-8 on all CRC-8-protected replies (PRU_UPLOAD uses CRC-32 at bytes 60..63 and is exempted)
			if ((rxData.header == PRU_DATA || rxData.header == PRU_OVERTEMP || rxData.header == PRU_ESTOP) &&
				remora_crc8(rxData.rxBuffer, SPIBUFSIZE - 1) != rxData.crc)
			{
				*(data->crcErrors) += 1;
				rtapi_print("Bad SPI CRC: header=%x got=%02x expected=%02x\n",
							rxData.header, rxData.crc, remora_crc8(rxData.rxBuffer, SPIBUFSIZE - 1));
				goto bad_reply;
			}

			switch (rxData.header)		// only process valid SPI payloads. This rejects bad payloads
			{
				case PRU_DATA:
					// we have received a GOOD payload from the PRU
					bad_reply_run = 0;
					*(data->SPIstatus) = 1;
					*(data->PRUovertemp) = 0;

					for (i = 0; i < JOINTS; i++)
					{
						// the PRU DDS accumulator uses 32 bit counter, this code converts that counter into 64 bits */
						old_count[i] = count[i];
						count[i] = rxData.jointFeedback[i];
						int64_t diff64 = (int64_t)count[i] - (int64_t)old_count[i];
						accum_diff = (int32_t)diff64;
						
						// spike filter
						if ((diff64 > M || diff64 < -M) && filter_count[i] < n)
						{
							// recent big change: hold previous value
							++filter_count[i];
							count[i] = old_count[i];
							rtapi_print("Spike filter active[%d][%d]: %d\n", i, filter_count[i], accum_diff);
						}
						else
						{
							// normal operation, or else the big change must be real after all
							filter_count[i] = 0;
						}

						
						*(data->count[i]) = count[i];
						*(data->pos_fb[i]) = (float)(count[i]) / data->pos_scale[i];

					}

					// Feedback
					for (i = 0; i < VARIABLES; i++)
					{
						*(data->processVariable[i]) = rxData.processVariable[i]; 
					}

					// Inputs
					for (i = 0; i < DIGITAL_INPUTS; i++)
					{
						if (((uint32_t)rxData.inputs & (1u << i)) != 0)
						{
							*(data->inputs[i]) = 1; 		// input is high
							*(data->inputs[i+DIGITAL_INPUTS]) = 0;  // inverted
						}
						else
						{
							*(data->inputs[i]) = 0;			// input is low
							*(data->inputs[i+DIGITAL_INPUTS]) = 1;  // inverted
						}
					}
					break;
					
				case PRU_OVERTEMP:
					// the board shut itself down on MCU over temperature: outputs off, drivers disabled,
					// until it is reset. E-stop here; the process variables still arrive (MCU temperature)
					*(data->SPIstatus) = 0;
					if (!*(data->PRUovertemp))
					{
						rtapi_print_msg(RTAPI_MSG_ERR, "%s: MCU OVER TEMPERATURE - the board switched all outputs off, "
										"let it cool down, then reset or power cycle it\n", modname);
					}
					*(data->PRUovertemp) = 1;
					for (i = 0; i < VARIABLES; i++)
					{
						*(data->processVariable[i]) = rxData.processVariable[i];
					}
					break;

				case PRU_ESTOP:
					// we have an eStop notification from the PRU
					*(data->SPIstatus) = 0;
					rtapi_print_msg(RTAPI_MSG_ERR, "An E-stop is active");
					*(data->badHeader) = (uint32_t)rxData.header;
					*(data->badCount) += 1;
					break;

				default:
					rtapi_print("Bad SPI payload = %x\n", rxData.header);
				bad_reply:
					// we have received a BAD payload from the PRU: the reply is unusable, this cycle
					// dead-reckons the feedback. A short run is a broken reply while the board still
					// takes the commands; bad_reply_max in a row and the link counts as lost.
					// On a reset attempt (SPI-status low) it stays low.
					*(data->badHeader) = (uint32_t)rxData.header;
					*(data->badCount) += 1;
					++bad_reply_run;
					if ((uint32_t)bad_reply_run > *(data->badRunMax)) *(data->badRunMax) = bad_reply_run;
					if (bad_reply_run >= (bad_reply_max < 1 ? 1 : bad_reply_max) || !*(data->SPIstatus))
					{
						*(data->SPIstatus) = 0;
						bad_reply_run = 0;
					}
					else
					{
						dead_reckon();
					}
					//for (i = 0; i < SPIBUFSIZE; i++) {
					//	rtapi_print("%d\n",rxData.rxBuffer[i]);
					//}
					break;
			}
		}
	}
	else
	{
		*(data->SPIstatus) = 0;
	}
	
	data->SPIresetOld = *(data->SPIreset);
}


void spi_write()
{
	int i;

	// Data header
	txData.header = PRU_WRITE;

	// Joint frequency commands
	for (i = 0; i < JOINTS; i++)
	{
		txData.jointFreqCmd[i] = data->freq[i];
	}

	for (i = 0; i < JOINTS; i++)
	{
		if (*(data->stepperEnable[i]) == 1)
		{
			txData.jointEnable |= (1 << i);		
		}
		else
		{
			txData.jointEnable &= ~(1 << i);	
		}
	}

	// Set points
	for (i = 0; i < VARIABLES; i++)
	{
		txData.setPoint[i] = *(data->setPoint[i]);
	}

	// Outputs
	for (i = 0; i < DIGITAL_OUTPUTS; i++)
	{
		if (*(data->outputs[i]) == 1)
		{
			txData.outputs |= (1 << i);		// output is high
		}
		else
		{
			txData.outputs &= ~(1 << i);	// output is low
		}
	}

	if (txData.header != PRU_UPLOAD)
	{
		txData.crc = remora_crc8(txData.txBuffer, SPIBUFSIZE - 1);
	}

	// single_frame: the commands go out with the next spi_read() frame, no second frame here
	if( *(data->SPIstatus) && !single_frame )
	{
		// Transfer to and from the PRU
		if (!spi_transfer()) *(data->xferErrors) += 1;
	}

}


#ifndef UNIT_TEST
int spi_transfer()
{
	// send and receive data to and from the Remora PRU concurrently
	// returns 0 when the host driver could not complete the frame (gspi: timeout or ioctl error)

	if (bcm == true)
	{
		bcm2835_spi_transfernb(txData.txBuffer, rxData.rxBuffer, SPIBUFSIZE);
	}
	else if (rp1 == true)
	{
		rp1spi_transfer((uint8_t)SPI_num, txData.txBuffer, rxData.rxBuffer, SPIBUFSIZE);
	}
	else if (gspi == true)
	{
		return gspi_transfer(txData.txBuffer, rxData.rxBuffer, SPIBUFSIZE);
	}
	return 1;
}
#endif

static CONTROL parse_ctrl_type(const char *ctrl)
{
    if(!ctrl || !*ctrl || *ctrl == 'p' || *ctrl == 'P') return POSITION;
    if(*ctrl == 'v' || *ctrl == 'V') return VELOCITY;
    return INVALID;
}
