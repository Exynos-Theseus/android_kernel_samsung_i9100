// SPDX-License-Identifier: GPL-2.0-only
// Yamaha YMU823 (MC-1N2) audio codec driver
//
// Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
//
// Supports the "AB" silicon revision (hardware ID 0x79): one I2S port
// (port 0), the DAC and ADC, three microphone inputs and the headphone,
// speaker and earpiece outputs.  Ports 1 and 2, the line inputs/outputs,
// the digital microphone interface and the effect engine are not handled.
//
// There is no public datasheet.  The register layout and the power
// sequences follow Samsung's kernel source release for the GT-I9100 (the
// "mc1n2" driver) and were checked on that phone.  Register names are this
// driver's own; the downstream (MCI_*) names are given next to the
// definitions.

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/tlv.h>

/*
 * Register map.
 *
 * The chip has a small set of directly addressed registers.  Everything
 * else lives in banks which are reached through a pair of direct registers:
 * the index is written to the bank's pointer register and the data is then
 * read from or written to the bank's data register.
 *
 * A register number used with the regmap is (bank << 8) | index.
 */
#define YMU823_BANK_DIRECT	0
#define YMU823_BANK_BASE	1
#define YMU823_BANK_MIXER	2
#define YMU823_BANK_CODEC	3
#define YMU823_BANK_ANALOG	4
#define YMU823_NUM_BANKS	5
#define YMU823_BANK_SIZE	256

#define YMU823_REG(bank, idx)	(((bank) << 8) | (idx))
#define YMU823_REG_BANK(reg)	((reg) >> 8)
#define YMU823_REG_IDX(reg)	((reg) & 0xff)

#define YMU823_DIRECT(i)	YMU823_REG(YMU823_BANK_DIRECT, i)
#define YMU823_BASE(i)		YMU823_REG(YMU823_BANK_BASE, i)
#define YMU823_MIXER(i)		YMU823_REG(YMU823_BANK_MIXER, i)
#define YMU823_CODEC(i)		YMU823_REG(YMU823_BANK_CODEC, i)
#define YMU823_ANALOG(i)	YMU823_REG(YMU823_BANK_ANALOG, i)

/* Directly addressed registers */
#define YMU823_SOFT_RESET		YMU823_DIRECT(0x00)	/* MCI_RST */
#define YMU823_DEVICE_ID		YMU823_DIRECT(0x08)	/* MCI_HW_ID */
#define YMU823_DEVICE_ID_AA		0x78
#define YMU823_DEVICE_ID_AB		0x79

/* Base bank: digital power, pads */
#define YMU823_DIG_RESET		YMU823_BASE(0x00)	/* MCI_RSTB */
#define YMU823_DIG_RESET_HOLD		BIT(4)
#define YMU823_CORE_PD			YMU823_BASE(0x01)	/* MCI_PWM_DIGITAL */
#define YMU823_CORE_PD_ALL		0x06
#define YMU823_BLOCK_PD			YMU823_BASE(0x03)	/* MCI_PWM_DIGITAL_1 */
#define YMU823_BLOCK_PD_MIX		BIT(0)
#define YMU823_BLOCK_PD_PORT0		BIT(1)
#define YMU823_BLOCK_PD_PORT1		BIT(2)
#define YMU823_BLOCK_PD_PORT2		BIT(3)
#define YMU823_BLOCK_PD_DMIC		BIT(4)
#define YMU823_BLOCK_PD_IO		(YMU823_BLOCK_PD_PORT0 | YMU823_BLOCK_PD_PORT1 | \
					 YMU823_BLOCK_PD_PORT2 | YMU823_BLOCK_PD_DMIC)
#define YMU823_DATA_PAD_12		YMU823_BASE(0x09)	/* MCI_SD_MSK */
#define YMU823_DATA_PAD_12_IDLE		0x99	/* masked, outputs drive low */
#define YMU823_DATA_PAD_0		YMU823_BASE(0x0a)	/* MCI_SD_MSK_1 */
#define YMU823_DATA_PAD_IN_MASK		BIT(7)
#define YMU823_DATA_PAD_OUT_EN		BIT(4)
#define YMU823_CLOCK_PAD_12		YMU823_BASE(0x0b)	/* MCI_BCLK_MSK */
#define YMU823_CLOCK_PAD_12_IDLE	0xaa	/* masked, high impedance */
#define YMU823_CLOCK_PAD_0		YMU823_BASE(0x0c)	/* MCI_BCLK_MSK_1 */
#define YMU823_CLOCK_PAD_BCLK_MASK	BIT(7)
#define YMU823_CLOCK_PAD_BCLK_OUT	BIT(6)
#define YMU823_CLOCK_PAD_LRCK_MASK	BIT(5)
#define YMU823_CLOCK_PAD_LRCK_OUT	BIT(4)
#define YMU823_CLOCK_PAD_PCM_HIZ	0x0e
#define YMU823_BCLK_INVERT		YMU823_BASE(0x0d)	/* MCI_BCKP */

/* Mixer bank: digital volumes, routing, audio ports */
#define YMU823_BUSY_PORT_TX_L		YMU823_MIXER(0x00)	/* MCI_DIT_INVFLAGL */
#define YMU823_BUSY_PORT_TX_R		YMU823_MIXER(0x01)	/* MCI_DIT_INVFLAGR */
#define YMU823_BUSY_PORT_RX_L		YMU823_MIXER(0x02)	/* MCI_DIR_VFLAGL */
#define YMU823_BUSY_PORT_RX_R		YMU823_MIXER(0x03)	/* MCI_DIR_VFLAGR */
#define YMU823_BUSY_ADC_L		YMU823_MIXER(0x04)	/* MCI_AD_VFLAGL */
#define YMU823_BUSY_ADC_R		YMU823_MIXER(0x05)	/* MCI_AD_VFLAGR */
#define YMU823_BUSY_ADC			BIT(7)
#define YMU823_BUSY_MIX_IN_L		YMU823_MIXER(0x06)	/* MCI_AFLAGL */
#define YMU823_BUSY_MIX_IN_R		YMU823_MIXER(0x07)	/* MCI_AFLAGR */
#define YMU823_BUSY_DAC_L		YMU823_MIXER(0x0a)	/* MCI_DAC_FLAGL */
#define YMU823_BUSY_DAC_R		YMU823_MIXER(0x0b)	/* MCI_DAC_FLAGR */
#define YMU823_BUSY_DAC_TRIM		BIT(1)
#define YMU823_BUSY_VOL_RAMP		BIT(5)
/* Flags of the volume stages that ramp, per busy register pair */
#define YMU823_BUSY_PORT_TX_RAMPS	0x38
#define YMU823_BUSY_PORT_RX_RAMPS	0xb8
#define YMU823_BUSY_ADC_RAMPS		0xa0
#define YMU823_BUSY_MIX_IN_RAMPS	0x74
#define YMU823_BUSY_DAC_RAMPS		0xd2
#define YMU823_PORT0_TX_VOL_L		YMU823_MIXER(0x0c)	/* MCI_DIT0_INVOLL */
#define YMU823_PORT0_RX_VOL_L		YMU823_MIXER(0x1c)	/* MCI_DIR0_VOLL */
#define YMU823_ADC_DIG_VOL_L		YMU823_MIXER(0x28)	/* MCI_ADC_VOLL */
#define YMU823_ADC_POST_VOL_L		YMU823_MIXER(0x2c)	/* MCI_AENG6_VOLL */
#define YMU823_MIX_ADC_VOL_L		YMU823_MIXER(0x36)	/* MCI_ADC_ATTL */
#define YMU823_MIX_PORT0_VOL_L		YMU823_MIXER(0x38)	/* MCI_DIR0_ATTL */
#define YMU823_DAC_MAIN_VOL_L		YMU823_MIXER(0x4f)	/* MCI_MASTER_OUTL */
#define YMU823_DAC_TRIM_VOL_L		YMU823_MIXER(0x59)	/* MCI_DAC_ATTL */
#define YMU823_DAC_SOURCE		YMU823_MIXER(0x6e)	/* MCI_SOURCE */
#define YMU823_DAC_CHANNEL_MODE		YMU823_MIXER(0x6f)	/* MCI_SWP */
#define YMU823_PORT01_TX_SOURCE		YMU823_MIXER(0x70)	/* MCI_SRC_SOURCE */
#define YMU823_PORT0_MODE		YMU823_MIXER(0x82)	/* MCI_DIMODE0 */
#define YMU823_PORT0_RX_RATIO_H		YMU823_MIXER(0x83)	/* MCI_DIRSRC_RATE0_MSB */
#define YMU823_PORT0_RX_RATIO_L		YMU823_MIXER(0x84)	/* MCI_DIRSRC_RATE0_LSB */
#define YMU823_PORT0_TX_RATIO_H		YMU823_MIXER(0x85)	/* MCI_DITSRC_RATE0_MSB */
#define YMU823_PORT0_TX_RATIO_L		YMU823_MIXER(0x86)	/* MCI_DITSRC_RATE0_LSB */
#define YMU823_PORT0_RATE		YMU823_MIXER(0x87)	/* MCI_DI_FS0 */
#define YMU823_PORT0_RATE_BCLK		GENMASK(6, 4)
#define YMU823_PORT0_RATE_FS		GENMASK(3, 0)
#define YMU823_PORT0_RATIO_CTRL		YMU823_MIXER(0x88)	/* MCI_DI0_SRC */
#define YMU823_PORT0_RATIO_MANUAL	BIT(0)
#define YMU823_PORT0_RUN		YMU823_MIXER(0x89)	/* MCI_DIX0_START */
#define YMU823_PORT0_RUN_TIMING		BIT(6)
#define YMU823_PORT0_RUN_RX		0x0c
#define YMU823_PORT0_RUN_TX		0x03
#define YMU823_PORT0_FORMAT		YMU823_MIXER(0x8e)	/* MCI_DIX0_FMT */
#define YMU823_PORT0_FORMAT_ALIGN	GENMASK(3, 2)
#define YMU823_PORT0_FORMAT_WIDTH	GENMASK(1, 0)
#define YMU823_PORT0_FORMAT_TX_SHIFT	4
#define YMU823_PORT0_RX_CHANNELS	YMU823_MIXER(0x8f)	/* MCI_DIR0_CH */
#define YMU823_PORT0_TX_SLOTS		YMU823_MIXER(0x90)	/* MCI_DIT0_SLOT */

/* Codec bank: clocking, converters */
#define YMU823_CLOCK_PD			YMU823_CODEC(0x01)	/* MCI_DPADIF */
#define YMU823_CLOCK_PD_IN0		BIT(0)
#define YMU823_CLOCK_PD_IN1		BIT(3)
#define YMU823_CLOCK_PD_ADC_IF		BIT(4)
#define YMU823_PLL_RESET		YMU823_CODEC(0x0f)	/* MCI_PLL_RST */
#define YMU823_PLL_RESET_HOLD		BIT(0)
#define YMU823_PLL0_DIV_R		YMU823_CODEC(0x10)	/* MCI_DIVR0 */
#define YMU823_PLL0_DIV_F		YMU823_CODEC(0x11)	/* MCI_DIVF0 */
#define YMU823_PLL1_DIV_R		YMU823_CODEC(0x12)	/* MCI_DIVR1 */
#define YMU823_PLL1_DIV_F		YMU823_CODEC(0x13)	/* MCI_DIVF1 */
#define YMU823_ADC_AGC			YMU823_CODEC(0x46)	/* MCI_AD_AGC */
#define YMU823_ADC_RUN			YMU823_CODEC(0x48)	/* MCI_AD_START */
#define YMU823_ADC_RUN_START		BIT(0)
#define YMU823_DAC_CTRL			YMU823_CODEC(0x4e)	/* MCI_DAC_CONFIG */
#define YMU823_DAC_CTRL_RUN		BIT(0)
#define YMU823_DAC_CTRL_SHAPER_MUTE	BIT(1)
#define YMU823_DAC_LIMITER		YMU823_CODEC(0x4f)	/* MCI_DCL */
#define YMU823_DAC_LIMITER_12DB		0x20	/* gain code of the downstream i9100 setting */

/* Analogue bank */
#define YMU823_ANA_RESET		YMU823_ANALOG(0x00)	/* MCI_ANA_RST */
#define YMU823_ANA_PD_REF		YMU823_ANALOG(0x02)	/* MCI_PWM_ANALOG_0 */
#define YMU823_ANA_PD_REF_VREF		BIT(0)
#define YMU823_ANA_PD_REF_PUMP		BIT(1)
#define YMU823_ANA_PD_REF_EXT		BIT(2)
#define YMU823_ANA_PD_REF_LDO		BIT(3)
#define YMU823_ANA_PD_REF_ALL		0x0f
#define YMU823_ANA_PD_OUT		YMU823_ANALOG(0x03)	/* MCI_PWM_ANALOG_1 */
#define YMU823_ANA_PD_OUT_SPK_L		0	/* bits 0 and 1 */
#define YMU823_ANA_PD_OUT_SPK_R		2	/* bits 2 and 3 */
#define YMU823_ANA_PD_OUT2		YMU823_ANALOG(0x04)	/* MCI_PWM_ANALOG_2 */
#define YMU823_ANA_PD_OUT2_EAR		4	/* bits 4 and 5 */
#define YMU823_ANA_PD_CONV		YMU823_ANALOG(0x05)	/* MCI_PWM_ANALOG_3 */
#define YMU823_ANA_PD_IN		YMU823_ANALOG(0x06)	/* MCI_PWM_ANALOG_4 */
#define YMU823_ANA_BUSY_L		YMU823_ANALOG(0x0c)	/* MCI_BUSY1 */
#define YMU823_ANA_BUSY_R		YMU823_ANALOG(0x0d)	/* MCI_BUSY2 */
#define YMU823_ANA_BUSY_SPK		BIT(3)
#define YMU823_ANA_BUSY_HP		BIT(4)
#define YMU823_ANA_BUSY_EAR		BIT(5)
#define YMU823_ANA_MANUAL_PM		YMU823_ANALOG(0x10)	/* MCI_APMOFF */
#define YMU823_ANA_MANUAL_PM_ALL	0x07
#define YMU823_ANA_LINE_MODE		YMU823_ANALOG(0x18)	/* MCI_DIF_LINE */
#define YMU823_ADC_ANA_VOL_L		YMU823_ANALOG(0x20)	/* MCI_ADVOL_L */
#define YMU823_HP_VOL_L			YMU823_ANALOG(0x23)	/* MCI_HPVOL_L */
#define YMU823_SPK_VOL_L		YMU823_ANALOG(0x25)	/* MCI_SPVOL_L */
#define YMU823_EAR_VOL			YMU823_ANALOG(0x27)	/* MCI_RCVOL */
#define YMU823_SPK_MODE			YMU823_ANALOG(0x2c)	/* MCI_SP_MODE */
#define YMU823_MIC12_GAIN		YMU823_ANALOG(0x2d)	/* MCI_MC_GAIN */
#define YMU823_MIC3_GAIN		YMU823_ANALOG(0x2e)	/* MCI_MC3_GAIN */
#define YMU823_ANA_STATUS		YMU823_ANALOG(0x2f)	/* MCI_RDY_FLAG */
#define YMU823_ANA_STATUS_PUMP_IDLE	BIT(1)
#define YMU823_ADC_L_MIX		YMU823_ANALOG(0x32)	/* MCI_ADL_MIX */
#define YMU823_ADC_R_MIX		YMU823_ANALOG(0x34)	/* MCI_ADR_MIX */
#define YMU823_HP_L_MIX			YMU823_ANALOG(0x3d)	/* MCI_HPL_MIX */
#define YMU823_HP_L_MONO		YMU823_ANALOG(0x3e)	/* MCI_HPL_MONO */
#define YMU823_HP_R_MIX			YMU823_ANALOG(0x3f)	/* MCI_HPR_MIX */
#define YMU823_SPK_L_MIX		YMU823_ANALOG(0x40)	/* MCI_SPL_MIX */
#define YMU823_SPK_L_MONO		YMU823_ANALOG(0x41)	/* MCI_SPL_MONO */
#define YMU823_SPK_R_MIX		YMU823_ANALOG(0x42)	/* MCI_SPR_MIX */
#define YMU823_SPK_R_MONO		YMU823_ANALOG(0x43)	/* MCI_SPR_MONO */
#define YMU823_EAR_MIX			YMU823_ANALOG(0x45)	/* MCI_RC_MIX */
#define YMU823_PUMP_MODE		YMU823_ANALOG(0x48)	/* MCI_CPMOD */
#define YMU823_HP_GAIN			YMU823_ANALOG(0x4d)	/* MCI_HP_GAIN */
#define YMU823_ANA_LEVEL		YMU823_ANALOG(0x4f)	/* MCI_LEV */
#define YMU823_ANA_LEVEL_DEFAULT	0x24

/* Source codes shared by all digital source selectors */
#define YMU823_SRC_NONE			0
#define YMU823_SRC_ADC			1
#define YMU823_SRC_PORT0		3
#define YMU823_SRC_MIX			7

/* Delays, in microseconds */
#define YMU823_MCLK_SETTLE_US		10000
#define YMU823_PLL_SETTLE_US		2000
#define YMU823_LDO_SETTLE_US		1000
#define YMU823_VREF_SETTLE_US		15000
#define YMU823_PUMP_SETTLE_US		300
#define YMU823_STAGE_SETTLE_US		150
#define YMU823_HP_READY_US		9000
#define YMU823_SPK_READY_US		13000
#define YMU823_MIC_SETTLE_US		25000
#define YMU823_POLL_US			1000
#define YMU823_POLL_TIMEOUT_US		1000000

/*
 * Digital volumes: 7-bit code, 1 dB per step, code 96 is 0 dB and the
 * highest usable code is 114 (+18 dB).  Control value 0 is mute; value 1 is
 * code YMU823_DIG_BASE + 1 (-74 dB).
 */
#define YMU823_DIG_BASE			21
#define YMU823_DIG_MAX			93

/*
 * The downstream driver sets the DAC limiter (DCL) of this board to +12 dB
 * of gain and compensates the volume codes for it; this driver does the
 * same, so that 0 dB on a control is 0 dB for the whole path: the port 0
 * receive and ADC digital volumes use codes 12 lower, the port 0 transmit
 * volume codes 12 higher.  Each of those controls therefore has 12
 * steps fewer: receive and ADC digital run from -62 dB to +18 dB, transmit
 * from -74 dB to +6 dB.  Every control value maps to its own code.
 */
#define YMU823_LIMITER_GAIN_DB		12

enum ymu823_volume {
	YMU823_VOL_PORT0_TX,
	YMU823_VOL_PORT0_RX,
	YMU823_VOL_ADC_DIG,
	YMU823_VOL_ADC_POST,
	YMU823_VOL_MIX_ADC,
	YMU823_VOL_MIX_PORT0,
	YMU823_VOL_DAC_MAIN,
	YMU823_VOL_DAC_TRIM,
	YMU823_VOL_ADC_ANA,
	YMU823_VOL_HP,
	YMU823_VOL_HP_GAIN,
	YMU823_VOL_SPK,
	YMU823_VOL_EAR,
	YMU823_VOL_COUNT
};

#define YMU823_VOL_F_STEREO	BIT(0)	/* left register followed by right */
#define YMU823_VOL_F_DIGITAL	BIT(1)	/* 7-bit code, 1 dB steps */

/* Channel bits used for gating */
#define YMU823_CH_L		BIT(0)
#define YMU823_CH_R		BIT(1)
#define YMU823_CH_BOTH		(YMU823_CH_L | YMU823_CH_R)

/**
 * struct ymu823_volume_desc - one gated volume
 * @reg: left (or only) register; the right one follows it
 * @mask: volume field
 * @latch: bit in the left register that defers it until the right is written
 * @fixed: bits that are always set in the left register
 * @base: digital volumes only: register code of control value 0 (so control
 *	value 1 is code @base + 1)
 * @busy: flag that stays set while a mute ramp is running
 * @max: highest control value
 * @def: initial control value
 * @flags: YMU823_VOL_F_* flags
 */
struct ymu823_volume_desc {
	unsigned int reg;
	u8 mask;
	u8 latch;
	u8 fixed;
	u8 base;
	u8 busy;
	u8 max;
	u8 def;
	u8 flags;
};

static const struct ymu823_volume_desc ymu823_volumes[YMU823_VOL_COUNT] = {
	[YMU823_VOL_PORT0_TX] = {
		.reg = YMU823_PORT0_TX_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE + YMU823_LIMITER_GAIN_DB,
		.max = YMU823_DIG_MAX - YMU823_LIMITER_GAIN_DB, .def = 75,
		.flags = YMU823_VOL_F_STEREO | YMU823_VOL_F_DIGITAL,
	},
	[YMU823_VOL_PORT0_RX] = {
		.reg = YMU823_PORT0_RX_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE,
		.max = YMU823_DIG_MAX - YMU823_LIMITER_GAIN_DB,
		.def = 75 - YMU823_LIMITER_GAIN_DB,
		.flags = YMU823_VOL_F_STEREO | YMU823_VOL_F_DIGITAL,
	},
	[YMU823_VOL_ADC_DIG] = {
		.reg = YMU823_ADC_DIG_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE,
		.max = YMU823_DIG_MAX - YMU823_LIMITER_GAIN_DB,
		.def = 75 - YMU823_LIMITER_GAIN_DB,
		.flags = YMU823_VOL_F_STEREO | YMU823_VOL_F_DIGITAL,
	},
	[YMU823_VOL_ADC_POST] = {
		.reg = YMU823_ADC_POST_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE, .max = YMU823_DIG_MAX, .def = 75,
		.flags = YMU823_VOL_F_STEREO | YMU823_VOL_F_DIGITAL,
	},
	[YMU823_VOL_MIX_ADC] = {
		.reg = YMU823_MIX_ADC_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE, .max = YMU823_DIG_MAX, .def = 75,
		.flags = YMU823_VOL_F_STEREO | YMU823_VOL_F_DIGITAL,
	},
	[YMU823_VOL_MIX_PORT0] = {
		.reg = YMU823_MIX_PORT0_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE, .max = YMU823_DIG_MAX, .def = 75,
		.flags = YMU823_VOL_F_STEREO | YMU823_VOL_F_DIGITAL,
	},
	[YMU823_VOL_DAC_MAIN] = {
		.reg = YMU823_DAC_MAIN_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE, .max = YMU823_DIG_MAX, .def = 75,
		.flags = YMU823_VOL_F_STEREO | YMU823_VOL_F_DIGITAL,
	},
	[YMU823_VOL_DAC_TRIM] = {
		.reg = YMU823_DAC_TRIM_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE, .max = YMU823_DIG_MAX, .def = 75,
		.flags = YMU823_VOL_F_STEREO | YMU823_VOL_F_DIGITAL,
	},
	[YMU823_VOL_ADC_ANA] = {
		.reg = YMU823_ADC_ANA_VOL_L, .mask = 0x1f, .latch = BIT(6),
		.max = 31, .def = 19,
		.flags = YMU823_VOL_F_STEREO,
	},
	[YMU823_VOL_HP] = {
		.reg = YMU823_HP_VOL_L, .mask = 0x1f, .latch = BIT(6),
		.fixed = BIT(5), .busy = YMU823_ANA_BUSY_HP,
		.max = 31, .def = 15,
		.flags = YMU823_VOL_F_STEREO,
	},
	[YMU823_VOL_HP_GAIN] = {
		.reg = YMU823_HP_GAIN, .mask = 0x03, .max = 3, .def = 0,
	},
	[YMU823_VOL_SPK] = {
		.reg = YMU823_SPK_VOL_L, .mask = 0x1f, .latch = BIT(6),
		.fixed = BIT(5), .busy = YMU823_ANA_BUSY_SPK,
		.max = 31, .def = 26,
		.flags = YMU823_VOL_F_STEREO,
	},
	[YMU823_VOL_EAR] = {
		.reg = YMU823_EAR_VOL, .mask = 0x1f,
		.fixed = BIT(5), .busy = YMU823_ANA_BUSY_EAR,
		.max = 31, .def = 31,
	},
};

struct ymu823_pll_setting {
	unsigned long rate;
	u8 div_r;
	u8 div_f;
};

/*
 * The PLL has to produce 73.728 MHz (1536 * 48 kHz) from the master clock;
 * its output is input * F / R (inferred).  The 24 MHz setting is the one of
 * the GT-I9100 and has been tested; the 20 MHz one comes from the downstream
 * configuration of other boards and has not.
 */
static const struct ymu823_pll_setting ymu823_pll_settings[] = {
	{ 24000000, 41, 126 },
	{ 20000000, 19, 70 },
};

/* Inputs of the digital mixer, opened by their volumes */
#define YMU823_MIX_IN_PORT0	BIT(0)
#define YMU823_MIX_IN_ADC	BIT(1)

struct ymu823 {
	struct device *dev;
	struct i2c_client *i2c;
	struct regmap *regmap;
	struct clk *mclk;
	const struct ymu823_pll_setting *pll;
	bool mclk_on;

	/*
	 * Protects the domain flags and the pending map, which the regmap
	 * callbacks use: a register that needs a domain that is down is only
	 * cached, marked pending and written once the domain comes up.
	 */
	struct mutex io_lock;
	DECLARE_BITMAP(pending[YMU823_NUM_BANKS], YMU823_BANK_SIZE);
	bool digital_on;
	bool vref_on;

	/* Protects the volume and stream state below */
	struct mutex lock;
	u8 vol_user[YMU823_VOL_COUNT][2];
	u8 vol_on[YMU823_VOL_COUNT];
	unsigned int mix_inputs;
	bool mixer_on;
	unsigned int adc_running;

	bool clock_provider;
	bool bclk_invert;
	u8 align;
	unsigned int bclk_ratio;
};

/* Register values after reset; everything not listed reads as zero */
static const struct reg_default ymu823_reset_values[] = {
	{ YMU823_BASE(0x00), 0x10 }, { YMU823_BASE(0x01), 0x06 },
	{ YMU823_BASE(0x03), 0x1f }, { YMU823_BASE(0x06), 0x01 },
	{ YMU823_BASE(0x09), 0x88 }, { YMU823_BASE(0x0a), 0x80 },
	{ YMU823_BASE(0x0b), 0xaa }, { YMU823_BASE(0x0c), 0xa0 },
	{ YMU823_BASE(0x1a), 0x88 },
	{ YMU823_MIXER(0x32), 0x38 }, { YMU823_MIXER(0x33), 0xb8 },
	{ YMU823_MIXER(0x34), 0xa0 }, { YMU823_MIXER(0x48), 0x74 },
	{ YMU823_MIXER(0x4c), 0xf4 }, { YMU823_MIXER(0x5d), 0xd2 },
	{ YMU823_MIXER(0x8f), 0x10 }, { YMU823_MIXER(0x90), 0x10 },
	{ YMU823_MIXER(0x92), 0x80 }, { YMU823_MIXER(0x94), 0x80 },
	{ YMU823_MIXER(0x95), 0x10 },
	{ YMU823_MIXER(0xa3), 0x10 }, { YMU823_MIXER(0xa4), 0x10 },
	{ YMU823_MIXER(0xa6), 0x80 }, { YMU823_MIXER(0xa8), 0x80 },
	{ YMU823_MIXER(0xa9), 0x10 },
	{ YMU823_MIXER(0xb7), 0x10 }, { YMU823_MIXER(0xb8), 0x10 },
	{ YMU823_MIXER(0xba), 0x80 }, { YMU823_MIXER(0xbc), 0x80 },
	{ YMU823_MIXER(0xbd), 0x10 },
	{ YMU823_MIXER(0xc1), 0xe4 }, { YMU823_MIXER(0xc2), 0xe4 },
	{ YMU823_MIXER(0xc8), 0x03 }, { YMU823_MIXER(0xcd), 0x40 },
	{ YMU823_MIXER(0xcf), 0x3f }, { YMU823_MIXER(0xd0), 0xea },
	{ YMU823_MIXER(0xd1), 0x94 },
	{ YMU823_CODEC(0x01), 0x19 }, { YMU823_CODEC(0x0f), 0x01 },
	{ YMU823_CODEC(0x10), 0x0d }, { YMU823_CODEC(0x11), 0x55 },
	{ YMU823_CODEC(0x12), 0x02 }, { YMU823_CODEC(0x13), 0x48 },
	{ YMU823_CODEC(0x46), 0x03 }, { YMU823_CODEC(0x4e), 0x02 },
	{ YMU823_CODEC(0x50), 0x10 }, { YMU823_CODEC(0x51), 0xc4 },
	{ YMU823_CODEC(0x52), 0x50 }, { YMU823_CODEC(0x53), 0x12 },
	{ YMU823_CODEC(0x54), 0xc4 }, { YMU823_CODEC(0x55), 0x40 },
	{ YMU823_CODEC(0x56), 0x02 }, { YMU823_CODEC(0x57), 0xa9 },
	{ YMU823_CODEC(0x58), 0x60 }, { YMU823_CODEC(0x59), 0xed },
	{ YMU823_CODEC(0x5a), 0x3b }, { YMU823_CODEC(0x5b), 0xc0 },
	{ YMU823_CODEC(0x5c), 0xfc }, { YMU823_CODEC(0x5d), 0x92 },
	{ YMU823_CODEC(0x5e), 0x40 }, { YMU823_CODEC(0x5f), 0x21 },
	{ YMU823_ANALOG(0x02), 0x0f }, { YMU823_ANALOG(0x03), 0xff },
	{ YMU823_ANALOG(0x04), 0x3f }, { YMU823_ANALOG(0x05), 0x1f },
	{ YMU823_ANALOG(0x06), 0xf0 },
	{ YMU823_ANALOG(0x23), 0x20 }, { YMU823_ANALOG(0x25), 0x20 },
	{ YMU823_ANALOG(0x27), 0x20 }, { YMU823_ANALOG(0x4f), 0x24 },
	{ YMU823_ANALOG(0x52), 0x23 }, { YMU823_ANALOG(0x53), 0x50 },
	{ YMU823_ANALOG(0x54), 0x54 }, { YMU823_ANALOG(0x55), 0x23 },
	{ YMU823_ANALOG(0x56), 0x50 }, { YMU823_ANALOG(0x57), 0x54 },
	{ YMU823_ANALOG(0x58), 0x23 }, { YMU823_ANALOG(0x59), 0x50 },
	{ YMU823_ANALOG(0x5a), 0x54 },
};

static const unsigned int ymu823_bank_size[YMU823_NUM_BANKS] = {
	[YMU823_BANK_DIRECT] = 26,
	[YMU823_BANK_BASE] = 32,
	[YMU823_BANK_MIXER] = 218,
	[YMU823_BANK_CODEC] = 128,
	[YMU823_BANK_ANALOG] = 128,
};

/* Pointer and data register of each indirect bank */
static const u8 ymu823_bank_pointer[YMU823_NUM_BANKS] = {
	[YMU823_BANK_BASE] = 1,
	[YMU823_BANK_MIXER] = 16,
	[YMU823_BANK_CODEC] = 14,
	[YMU823_BANK_ANALOG] = 12,
};

/* ------------------------------------------------------------------------
 * Bus access
 *
 * A direct register is addressed with its index shifted left by one; bit 0
 * of the address byte selects burst mode and is never set here.
 *
 * Most of the mixer and codec banks can only be accessed while the digital
 * core is clocked and powered, and the output stage registers of the
 * analogue bank need the voltage reference.  Every register but the status
 * and reset registers is cached; a write to a register whose domain is down
 * only reaches the cache and is sent when the domain comes up.
 */

static bool ymu823_valid_reg(struct device *dev, unsigned int reg)
{
	unsigned int bank = YMU823_REG_BANK(reg);

	return bank < YMU823_NUM_BANKS &&
	       YMU823_REG_IDX(reg) < ymu823_bank_size[bank];
}

static bool ymu823_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case YMU823_SOFT_RESET:
	case YMU823_DEVICE_ID:
	case YMU823_BUSY_PORT_TX_L ... YMU823_BUSY_DAC_R:
	case YMU823_ANA_RESET:
	case YMU823_ANA_BUSY_L:
	case YMU823_ANA_BUSY_R:
	case YMU823_ANA_STATUS:
		return true;
	default:
		return false;
	}
}

/* Registers of the mixer and codec banks that work without the core */
static bool ymu823_needs_digital(unsigned int reg)
{
	unsigned int idx = YMU823_REG_IDX(reg);

	switch (YMU823_REG_BANK(reg)) {
	case YMU823_BANK_MIXER:
		if (idx == 0x6f || idx == 0xc8 || idx == 0xcd)
			return false;
		if (idx >= 0x82 && idx < 0xbe) {
			/* Three ports with the same layout, 20 apart */
			idx = (idx - 0x82) % 20;
			if (idx <= 2 || idx == 5 || idx == 6 ||
			    (idx >= 12 && idx <= 19))
				return false;
		}
		return true;
	case YMU823_BANK_CODEC:
		switch (idx) {
		case 0x01:
		case 0x08:
		case 0x0f ... 0x13:
		case 0x46:
		case 0x4d:
		case 0x4f ... 0x5e:
			return false;
		default:
			return true;
		}
	default:
		return false;
	}
}

static bool ymu823_needs_vref(unsigned int reg)
{
	switch (reg) {
	case YMU823_ANA_MANUAL_PM:
	case YMU823_HP_VOL_L ... YMU823_EAR_VOL:
	case YMU823_HP_L_MIX ... YMU823_SPK_R_MONO:
	case YMU823_EAR_MIX:
		return true;
	default:
		return false;
	}
}

static bool ymu823_deferred(struct ymu823 *priv, unsigned int reg)
{
	return (!priv->digital_on && ymu823_needs_digital(reg)) ||
	       (!priv->vref_on && ymu823_needs_vref(reg));
}

static int ymu823_bus_write(struct ymu823 *priv, unsigned int reg, u8 val)
{
	unsigned int bank = YMU823_REG_BANK(reg);
	u8 pointer = ymu823_bank_pointer[bank];
	u8 buf[4];
	int ret;

	if (bank == YMU823_BANK_DIRECT)
		return i2c_smbus_write_byte_data(priv->i2c,
						 YMU823_REG_IDX(reg) << 1, val);

	/* Pointer and data in one transfer */
	buf[0] = pointer << 1;
	buf[1] = YMU823_REG_IDX(reg);
	buf[2] = (pointer + 1) << 1;
	buf[3] = val;

	ret = i2c_master_send(priv->i2c, buf, sizeof(buf));
	if (ret < 0)
		return ret;

	return ret == sizeof(buf) ? 0 : -EIO;
}

static int ymu823_bus_read(struct ymu823 *priv, unsigned int reg)
{
	unsigned int bank = YMU823_REG_BANK(reg);
	u8 pointer = ymu823_bank_pointer[bank];
	int ret;

	if (bank == YMU823_BANK_DIRECT)
		return i2c_smbus_read_byte_data(priv->i2c,
						YMU823_REG_IDX(reg) << 1);

	ret = i2c_smbus_write_byte_data(priv->i2c, pointer << 1,
					YMU823_REG_IDX(reg));
	if (ret < 0)
		return ret;

	return i2c_smbus_read_byte_data(priv->i2c, (pointer + 1) << 1);
}

static int ymu823_reg_write(void *context, unsigned int reg, unsigned int val)
{
	struct ymu823 *priv = context;
	unsigned int bank = YMU823_REG_BANK(reg);
	unsigned int idx = YMU823_REG_IDX(reg);
	int ret = 0;

	mutex_lock(&priv->io_lock);

	if (ymu823_deferred(priv, reg)) {
		set_bit(idx, priv->pending[bank]);
	} else {
		ret = ymu823_bus_write(priv, reg, val);
		/*
		 * The cache already holds the new value: keep a failed write
		 * pending, so that the next domain switch sends it again.
		 */
		if (ret)
			set_bit(idx, priv->pending[bank]);
		else
			clear_bit(idx, priv->pending[bank]);
	}

	mutex_unlock(&priv->io_lock);

	return ret;
}

/*
 * Only volatile registers are read from the chip.  Any other register gets
 * here only if it has never been written since the reset at probe and is not
 * in ymu823_reset_values[], so it still holds its reset value of zero.
 */
static int ymu823_reg_read(void *context, unsigned int reg, unsigned int *val)
{
	struct ymu823 *priv = context;
	int ret = 0;

	if (!ymu823_volatile_reg(priv->dev, reg)) {
		*val = 0;
		return 0;
	}

	mutex_lock(&priv->io_lock);

	if (ymu823_deferred(priv, reg)) {
		/* Flags of an unpowered block: nothing can be in progress */
		*val = 0;
	} else {
		ret = ymu823_bus_read(priv, reg);
		if (ret >= 0) {
			*val = ret;
			ret = 0;
		}
	}

	mutex_unlock(&priv->io_lock);

	return ret;
}

/*
 * Send the cached values of the pending registers.  A register whose domain
 * is still down stays pending, and so does one whose write fails.
 */
static int ymu823_flush_pending(struct ymu823 *priv)
{
	unsigned long pending[YMU823_NUM_BANKS][BITS_TO_LONGS(YMU823_BANK_SIZE)];
	unsigned int bank, idx, reg;
	int ret, err = 0;

	mutex_lock(&priv->io_lock);
	memcpy(pending, priv->pending, sizeof(pending));
	mutex_unlock(&priv->io_lock);

	for (bank = 0; bank < YMU823_NUM_BANKS; bank++) {
		for_each_set_bit(idx, pending[bank], YMU823_BANK_SIZE) {
			reg = YMU823_REG(bank, idx);
			/* Write the cached value back, under the regmap lock */
			ret = regmap_write_bits(priv->regmap, reg, 0, 0);
			if (ret) {
				dev_err(priv->dev,
					"deferred write to %#x failed: %d\n",
					reg, ret);
				err = err ?: ret;
			}
		}
	}

	return err;
}

static int ymu823_set_digital_domain(struct ymu823 *priv, bool on)
{
	mutex_lock(&priv->io_lock);
	priv->digital_on = on;
	mutex_unlock(&priv->io_lock);

	return on ? ymu823_flush_pending(priv) : 0;
}

static int ymu823_set_vref_domain(struct ymu823 *priv, bool on)
{
	mutex_lock(&priv->io_lock);
	priv->vref_on = on;
	/* Make sure the outputs stay under manual power control */
	if (on)
		set_bit(YMU823_REG_IDX(YMU823_ANA_MANUAL_PM),
			priv->pending[YMU823_BANK_ANALOG]);
	mutex_unlock(&priv->io_lock);

	return on ? ymu823_flush_pending(priv) : 0;
}

static const struct regmap_config ymu823_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = YMU823_REG(YMU823_NUM_BANKS - 1, 0xff),
	.readable_reg = ymu823_valid_reg,
	.writeable_reg = ymu823_valid_reg,
	.volatile_reg = ymu823_volatile_reg,
	.reg_read = ymu823_reg_read,
	.reg_write = ymu823_reg_write,
	.reg_defaults = ymu823_reset_values,
	.num_reg_defaults = ARRAY_SIZE(ymu823_reset_values),
	.cache_type = REGCACHE_MAPLE,
};

/* Write a whole register unless it already holds the value */
static int ymu823_set(struct ymu823 *priv, unsigned int reg, u8 val)
{
	return regmap_update_bits(priv->regmap, reg, 0xff, val);
}

static int ymu823_wait_clear(struct ymu823 *priv, unsigned int reg, u8 mask)
{
	unsigned int val;
	int ret;

	ret = regmap_read_poll_timeout(priv->regmap, reg, val, !(val & mask),
				       YMU823_POLL_US, YMU823_POLL_TIMEOUT_US);
	if (ret)
		dev_err(priv->dev, "flags %#x in %#x did not clear: %d\n",
			mask, reg, ret);

	return ret;
}

static int ymu823_wait_set(struct ymu823 *priv, unsigned int reg, u8 mask)
{
	unsigned int val;
	int ret;

	ret = regmap_read_poll_timeout(priv->regmap, reg, val,
				       (val & mask) == mask,
				       YMU823_POLL_US, YMU823_POLL_TIMEOUT_US);
	if (ret)
		dev_err(priv->dev, "flags %#x in %#x did not set: %d\n",
			mask, reg, ret);

	return ret;
}

/* ------------------------------------------------------------------------
 * Volumes
 *
 * A volume only reaches its register while the stage it belongs to is
 * powered; otherwise the register is held at mute (code 0).  Stages are
 * therefore always switched on and off muted, and the chip ramps the
 * volume by itself.
 */

static u8 ymu823_volume_code(const struct ymu823_volume_desc *desc, u8 user)
{
	int code;

	if (!(desc->flags & YMU823_VOL_F_DIGITAL))
		return user;

	if (!user)
		return 0;

	code = desc->base + user;

	/* The descriptors keep every value in range; this only guards them */
	return min(code, YMU823_DIG_BASE + YMU823_DIG_MAX);
}

static int ymu823_volume_apply(struct ymu823 *priv, enum ymu823_volume id)
{
	const struct ymu823_volume_desc *desc = &ymu823_volumes[id];
	bool stereo = desc->flags & YMU823_VOL_F_STEREO;
	unsigned int cur_l, cur_r = 0;
	u8 on = priv->vol_on[id];
	bool set_l, set_r = false;
	u8 left, right = 0;
	int ret;

	lockdep_assert_held(&priv->lock);

	left = (on & YMU823_CH_L) ?
		ymu823_volume_code(desc, priv->vol_user[id][0]) : 0;
	ret = regmap_read(priv->regmap, desc->reg, &cur_l);
	if (ret)
		return ret;
	cur_l &= desc->mask;
	set_l = left != cur_l;

	if (stereo) {
		right = (on & YMU823_CH_R) ?
			ymu823_volume_code(desc, priv->vol_user[id][1]) : 0;
		ret = regmap_read(priv->regmap, desc->reg + 1, &cur_r);
		if (ret)
			return ret;
		cur_r &= desc->mask;
		set_r = right != cur_r;
	}

	if (set_l) {
		u8 val = desc->fixed | left;

		/* Hold the left value back until the right one arrives */
		if (set_r)
			val |= desc->latch;

		ret = regmap_write(priv->regmap, desc->reg, val);
		if (ret)
			return ret;
	}

	if (set_r) {
		ret = regmap_write(priv->regmap, desc->reg + 1, right);
		if (ret)
			return ret;
	}

	/*
	 * The latch only applies to the write above.  Store the left value
	 * without it, so that the cache never holds a latched value that a
	 * later sync would write without the right channel.  The chip already
	 * holds this value, so the write changes nothing there.
	 */
	if (set_l && set_r && desc->latch) {
		ret = regmap_write(priv->regmap, desc->reg, desc->fixed | left);
		if (ret)
			return ret;
	}

	/* Wait for the ramp of an output that has just been muted */
	if (desc->busy) {
		if (set_l && !left) {
			ret = ymu823_wait_clear(priv, YMU823_ANA_BUSY_L,
						desc->busy);
			if (ret)
				return ret;
		}
		if (set_r && !right) {
			ret = ymu823_wait_clear(priv, YMU823_ANA_BUSY_R,
						desc->busy);
			if (ret)
				return ret;
		}
	}

	return 0;
}

static int ymu823_volume_gate(struct ymu823 *priv, enum ymu823_volume id,
			      u8 channels, bool on)
{
	int ret;

	mutex_lock(&priv->lock);

	if (on)
		priv->vol_on[id] |= channels;
	else
		priv->vol_on[id] &= ~channels;

	ret = ymu823_volume_apply(priv, id);

	mutex_unlock(&priv->lock);

	return ret;
}

static int ymu823_volume_info(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_info *uinfo)
{
	const struct ymu823_volume_desc *desc =
		&ymu823_volumes[kcontrol->private_value];

	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = (desc->flags & YMU823_VOL_F_STEREO) ? 2 : 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = desc->max;

	return 0;
}

static int ymu823_volume_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct ymu823 *priv = snd_soc_component_get_drvdata(component);
	unsigned int id = kcontrol->private_value;

	mutex_lock(&priv->lock);
	ucontrol->value.integer.value[0] = priv->vol_user[id][0];
	if (ymu823_volumes[id].flags & YMU823_VOL_F_STEREO)
		ucontrol->value.integer.value[1] = priv->vol_user[id][1];
	mutex_unlock(&priv->lock);

	return 0;
}

static int ymu823_volume_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct ymu823 *priv = snd_soc_component_get_drvdata(component);
	unsigned int id = kcontrol->private_value;
	const struct ymu823_volume_desc *desc = &ymu823_volumes[id];
	unsigned int channels = (desc->flags & YMU823_VOL_F_STEREO) ? 2 : 1;
	unsigned int i;
	int changed = 0;
	int ret;

	for (i = 0; i < channels; i++) {
		long val = ucontrol->value.integer.value[i];

		if (val < 0 || val > desc->max)
			return -EINVAL;
	}

	mutex_lock(&priv->lock);

	for (i = 0; i < channels; i++) {
		u8 val = ucontrol->value.integer.value[i];

		if (priv->vol_user[id][i] != val) {
			priv->vol_user[id][i] = val;
			changed = 1;
		}
	}

	ret = changed ? ymu823_volume_apply(priv, id) : 0;

	mutex_unlock(&priv->lock);

	return ret ?: changed;
}

#define YMU823_VOLUME(xname, xid, xtlv) \
{	.iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = xname, \
	.access = SNDRV_CTL_ELEM_ACCESS_TLV_READ | \
		  SNDRV_CTL_ELEM_ACCESS_READWRITE, \
	.tlv.p = (xtlv), .info = ymu823_volume_info, \
	.get = ymu823_volume_get, .put = ymu823_volume_put, \
	.private_value = (xid) }

/* Digital: 0 is mute, then -74 dB to +18 dB in 1 dB steps */
static const DECLARE_TLV_DB_SCALE(ymu823_digital_tlv, -7500, 100, 1);
/* Digital, compensated for the limiter: 0 is mute, then -62 dB to +18 dB */
static const DECLARE_TLV_DB_SCALE(ymu823_digital_boost_tlv,
				  -7500 + YMU823_LIMITER_GAIN_DB * 100, 100, 1);
/* ADC input: 0 is mute, then -27 dB to +18 dB in 1.5 dB steps */
static const DECLARE_TLV_DB_SCALE(ymu823_adc_tlv, -2850, 150, 1);
/* Microphone amplifiers: +15 dB to +30 dB in 5 dB steps */
static const DECLARE_TLV_DB_SCALE(ymu823_mic_tlv, 1500, 500, 0);
/* Headphone, speaker and earpiece: 0 is mute, uneven steps up to 0 dB */
static const DECLARE_TLV_DB_RANGE(ymu823_output_tlv,
	0, 1, TLV_DB_SCALE_ITEM(-4400, 800, 1),
	2, 3, TLV_DB_SCALE_ITEM(-2800, 400, 0),
	4, 7, TLV_DB_SCALE_ITEM(-2200, 200, 0),
	8, 15, TLV_DB_SCALE_ITEM(-1500, 100, 0),
	16, 31, TLV_DB_SCALE_ITEM(-750, 50, 0)
);
/* Headphone amplifier gain: 0, +1.5, +3 and +6 dB */
static const DECLARE_TLV_DB_RANGE(ymu823_hp_gain_tlv,
	0, 2, TLV_DB_SCALE_ITEM(0, 150, 0),
	3, 3, TLV_DB_SCALE_ITEM(600, 0, 0)
);

static const char * const ymu823_channel_mode_text[] = {
	"Stereo", "Swapped", "Mute", "Centre Removed",
	"Mono", "Mono Half", "Left", "Right",
};

static SOC_ENUM_SINGLE_DECL(ymu823_dac_channel_mode_enum,
			    YMU823_DAC_CHANNEL_MODE, 4,
			    ymu823_channel_mode_text);

static const struct snd_kcontrol_new ymu823_controls[] = {
	YMU823_VOLUME("Headphone Playback Volume", YMU823_VOL_HP,
		      ymu823_output_tlv),
	YMU823_VOLUME("Headphone Boost Playback Volume", YMU823_VOL_HP_GAIN,
		      ymu823_hp_gain_tlv),
	YMU823_VOLUME("Speaker Playback Volume", YMU823_VOL_SPK,
		      ymu823_output_tlv),
	YMU823_VOLUME("Earpiece Playback Volume", YMU823_VOL_EAR,
		      ymu823_output_tlv),
	YMU823_VOLUME("DAC Playback Volume", YMU823_VOL_DAC_TRIM,
		      ymu823_digital_tlv),
	YMU823_VOLUME("DAC Main Playback Volume", YMU823_VOL_DAC_MAIN,
		      ymu823_digital_tlv),
	YMU823_VOLUME("Port 0 Playback Volume", YMU823_VOL_PORT0_RX,
		      ymu823_digital_boost_tlv),
	YMU823_VOLUME("Digital Mixer Port 0 Volume", YMU823_VOL_MIX_PORT0,
		      ymu823_digital_tlv),
	YMU823_VOLUME("Digital Mixer ADC Volume", YMU823_VOL_MIX_ADC,
		      ymu823_digital_tlv),
	YMU823_VOLUME("Port 0 Capture Volume", YMU823_VOL_PORT0_TX,
		      ymu823_digital_tlv),
	YMU823_VOLUME("ADC Post Capture Volume", YMU823_VOL_ADC_POST,
		      ymu823_digital_tlv),
	YMU823_VOLUME("ADC Digital Capture Volume", YMU823_VOL_ADC_DIG,
		      ymu823_digital_boost_tlv),
	YMU823_VOLUME("ADC Capture Volume", YMU823_VOL_ADC_ANA,
		      ymu823_adc_tlv),
	SOC_SINGLE_TLV("Mic 1 Capture Volume", YMU823_MIC12_GAIN, 0, 3, 0,
		       ymu823_mic_tlv),
	SOC_SINGLE_TLV("Mic 2 Capture Volume", YMU823_MIC12_GAIN, 4, 3, 0,
		       ymu823_mic_tlv),
	SOC_SINGLE_TLV("Mic 3 Capture Volume", YMU823_MIC3_GAIN, 0, 3, 0,
		       ymu823_mic_tlv),
	SOC_ENUM("DAC Channel Mode", ymu823_dac_channel_mode_enum),
};

/* ------------------------------------------------------------------------
 * Power sequencing
 *
 * Power-up steps stop at the first error.  Power-down steps carry on after
 * an error, so that as much as possible ends up off, and report the first
 * one.
 */

static int ymu823_clock_on(struct ymu823 *priv)
{
	int ret;

	ret = clk_prepare_enable(priv->mclk);
	if (ret) {
		dev_err(priv->dev, "failed to enable the master clock: %d\n",
			ret);
		return ret;
	}
	priv->mclk_on = true;
	fsleep(YMU823_MCLK_SETTLE_US);

	/* Open clock input 0, release the PLL, then power the core */
	ret = regmap_clear_bits(priv->regmap, YMU823_CLOCK_PD,
				YMU823_CLOCK_PD_IN0);
	if (ret)
		return ret;
	ret = ymu823_set(priv, YMU823_PLL_RESET, 0);
	if (ret)
		return ret;
	fsleep(YMU823_PLL_SETTLE_US);
	ret = ymu823_set(priv, YMU823_CORE_PD, 0);
	if (ret)
		return ret;
	ret = ymu823_set(priv, YMU823_DIG_RESET, 0);
	if (ret)
		return ret;
	ret = regmap_clear_bits(priv->regmap, YMU823_BLOCK_PD,
				YMU823_BLOCK_PD_MIX);
	if (ret)
		return ret;

	return ymu823_set_digital_domain(priv, true);
}

static int ymu823_clock_off(struct ymu823 *priv)
{
	static const struct {
		unsigned int reg;
		u8 mask;
	} ramps[] = {
		{ YMU823_BUSY_PORT_TX_L, YMU823_BUSY_PORT_TX_RAMPS },
		{ YMU823_BUSY_PORT_TX_R, YMU823_BUSY_PORT_TX_RAMPS },
		{ YMU823_BUSY_PORT_RX_L, YMU823_BUSY_PORT_RX_RAMPS },
		{ YMU823_BUSY_PORT_RX_R, YMU823_BUSY_PORT_RX_RAMPS },
		{ YMU823_BUSY_ADC_L, YMU823_BUSY_ADC_RAMPS },
		{ YMU823_BUSY_ADC_R, YMU823_BUSY_ADC_RAMPS },
		{ YMU823_BUSY_MIX_IN_L, YMU823_BUSY_MIX_IN_RAMPS },
		{ YMU823_BUSY_MIX_IN_R, YMU823_BUSY_MIX_IN_RAMPS },
		{ YMU823_BUSY_DAC_L, YMU823_BUSY_DAC_RAMPS },
		{ YMU823_BUSY_DAC_R, YMU823_BUSY_DAC_RAMPS },
	};
	unsigned int i;
	int ret, err = 0;

	/* Let every digital volume finish ramping down first */
	for (i = 0; i < ARRAY_SIZE(ramps); i++) {
		ret = ymu823_wait_clear(priv, ramps[i].reg, ramps[i].mask);
		err = err ?: ret;
	}

	ymu823_set_digital_domain(priv, false);

	/* The mixer block must not go down in the same write as the ports */
	ret = regmap_set_bits(priv->regmap, YMU823_BLOCK_PD,
			      YMU823_BLOCK_PD_IO);
	err = err ?: ret;
	ret = regmap_set_bits(priv->regmap, YMU823_BLOCK_PD,
			      YMU823_BLOCK_PD_MIX);
	err = err ?: ret;
	ret = ymu823_set(priv, YMU823_CORE_PD, YMU823_CORE_PD_ALL);
	err = err ?: ret;
	ret = ymu823_set(priv, YMU823_PLL_RESET, YMU823_PLL_RESET_HOLD);
	err = err ?: ret;
	ret = regmap_set_bits(priv->regmap, YMU823_CLOCK_PD,
			      YMU823_CLOCK_PD_IN0 | YMU823_CLOCK_PD_IN1);
	err = err ?: ret;

	if (priv->mclk_on) {
		clk_disable_unprepare(priv->mclk);
		priv->mclk_on = false;
	}

	return err;
}

static int ymu823_vref_on(struct ymu823 *priv)
{
	int ret;

	/* Internal regulator first, then the reference */
	ret = regmap_clear_bits(priv->regmap, YMU823_ANA_PD_REF,
				YMU823_ANA_PD_REF_LDO);
	if (ret)
		return ret;
	fsleep(YMU823_LDO_SETTLE_US);
	ret = regmap_clear_bits(priv->regmap, YMU823_ANA_PD_REF,
				YMU823_ANA_PD_REF_VREF);
	if (ret)
		return ret;
	fsleep(YMU823_VREF_SETTLE_US);

	return ymu823_set_vref_domain(priv, true);
}

static int ymu823_vref_off(struct ymu823 *priv)
{
	ymu823_set_vref_domain(priv, false);

	return ymu823_set(priv, YMU823_ANA_PD_REF, YMU823_ANA_PD_REF_ALL);
}

static struct ymu823 *ymu823_from_widget(struct snd_soc_dapm_widget *w)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);

	return snd_soc_component_get_drvdata(component);
}

static int ymu823_mclk_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		return ymu823_clock_on(priv);
	case SND_SOC_DAPM_POST_PMD:
		return ymu823_clock_off(priv);
	}

	return 0;
}

static int ymu823_vref_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		return ymu823_vref_on(priv);
	case SND_SOC_DAPM_POST_PMD:
		return ymu823_vref_off(priv);
	}

	return 0;
}

static int ymu823_pump_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		fsleep(YMU823_PUMP_SETTLE_US);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		/* The pump may only stop once it reports being idle */
		return ymu823_wait_set(priv, YMU823_ANA_STATUS,
				       YMU823_ANA_STATUS_PUMP_IDLE);
	}

	return 0;
}

/*
 * Port 0 block and clock pads.  As clock consumer (CBC_CFC) the block is
 * left as the downstream driver leaves it; that mode has not been tested.
 */
static int ymu823_port_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);
	u8 pads = YMU823_CLOCK_PAD_PCM_HIZ;
	int ret, err;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		if (priv->clock_provider) {
			ret = regmap_clear_bits(priv->regmap, YMU823_BLOCK_PD,
						YMU823_BLOCK_PD_PORT0);
			if (ret)
				return ret;
			pads |= YMU823_CLOCK_PAD_BCLK_OUT |
				YMU823_CLOCK_PAD_LRCK_OUT;
		}
		return ymu823_set(priv, YMU823_CLOCK_PAD_0, pads);
	case SND_SOC_DAPM_POST_PMD:
		pads |= YMU823_CLOCK_PAD_BCLK_MASK | YMU823_CLOCK_PAD_LRCK_MASK;
		err = ymu823_set(priv, YMU823_CLOCK_PAD_0, pads);
		ret = regmap_set_bits(priv->regmap, YMU823_BLOCK_PD,
				      YMU823_BLOCK_PD_PORT0);
		return err ?: ret;
	}

	return 0;
}

static int ymu823_port_run(struct ymu823 *priv, u8 bits, bool on)
{
	unsigned int val;
	int ret;

	mutex_lock(&priv->lock);

	ret = regmap_read(priv->regmap, YMU823_PORT0_RUN, &val);
	if (ret)
		goto out;

	if (on) {
		val |= bits;
		if (priv->clock_provider)
			val |= YMU823_PORT0_RUN_TIMING;
	} else {
		val &= ~bits;
		if (!(val & (YMU823_PORT0_RUN_RX | YMU823_PORT0_RUN_TX)))
			val &= ~YMU823_PORT0_RUN_TIMING;
	}
	ret = ymu823_set(priv, YMU823_PORT0_RUN, val);

out:
	mutex_unlock(&priv->lock);

	return ret;
}

static int ymu823_port_rx_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);
	int ret, err;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		ret = regmap_clear_bits(priv->regmap, YMU823_DATA_PAD_0,
					YMU823_DATA_PAD_IN_MASK);
		if (ret)
			return ret;
		ret = ymu823_port_run(priv, YMU823_PORT0_RUN_RX, true);
		if (ret)
			return ret;
		return ymu823_volume_gate(priv, YMU823_VOL_PORT0_RX,
					  YMU823_CH_BOTH, true);
	case SND_SOC_DAPM_PRE_PMD:
		err = ymu823_volume_gate(priv, YMU823_VOL_PORT0_RX,
					 YMU823_CH_BOTH, false);
		ret = ymu823_wait_clear(priv, YMU823_BUSY_PORT_RX_L,
					YMU823_BUSY_VOL_RAMP);
		err = err ?: ret;
		ret = ymu823_wait_clear(priv, YMU823_BUSY_PORT_RX_R,
					YMU823_BUSY_VOL_RAMP);
		err = err ?: ret;
		ret = ymu823_port_run(priv, YMU823_PORT0_RUN_RX, false);
		err = err ?: ret;
		ret = regmap_set_bits(priv->regmap, YMU823_DATA_PAD_0,
				      YMU823_DATA_PAD_IN_MASK);
		return err ?: ret;
	}

	return 0;
}

static int ymu823_port_tx_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);
	int ret, err;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		ret = ymu823_port_run(priv, YMU823_PORT0_RUN_TX, true);
		if (ret)
			return ret;
		return ymu823_volume_gate(priv, YMU823_VOL_PORT0_TX,
					  YMU823_CH_BOTH, true);
	case SND_SOC_DAPM_PRE_PMD:
		err = ymu823_volume_gate(priv, YMU823_VOL_PORT0_TX,
					 YMU823_CH_BOTH, false);
		ret = ymu823_wait_clear(priv, YMU823_BUSY_PORT_TX_L,
					YMU823_BUSY_VOL_RAMP);
		err = err ?: ret;
		ret = ymu823_wait_clear(priv, YMU823_BUSY_PORT_TX_R,
					YMU823_BUSY_VOL_RAMP);
		err = err ?: ret;
		ret = ymu823_port_run(priv, YMU823_PORT0_RUN_TX, false);
		return err ?: ret;
	}

	return 0;
}

/* The inputs of the digital mixer are opened by their volumes */
static int ymu823_mixer_apply(struct ymu823 *priv)
{
	bool on;
	int ret;

	lockdep_assert_held(&priv->lock);

	on = priv->mixer_on && (priv->mix_inputs & YMU823_MIX_IN_PORT0);
	priv->vol_on[YMU823_VOL_MIX_PORT0] = on ? YMU823_CH_BOTH : 0;
	ret = ymu823_volume_apply(priv, YMU823_VOL_MIX_PORT0);
	if (ret)
		return ret;

	on = priv->mixer_on && (priv->mix_inputs & YMU823_MIX_IN_ADC);
	priv->vol_on[YMU823_VOL_MIX_ADC] = on ? YMU823_CH_BOTH : 0;

	return ymu823_volume_apply(priv, YMU823_VOL_MIX_ADC);
}

static int ymu823_mixer_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);
	int ret;

	mutex_lock(&priv->lock);
	priv->mixer_on = event == SND_SOC_DAPM_POST_PMU;
	ret = ymu823_mixer_apply(priv);
	mutex_unlock(&priv->lock);

	return ret;
}

static int ymu823_mixer_input_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol,
				  unsigned int input)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_dapm(kcontrol);
	struct snd_soc_component *component = snd_soc_dapm_to_component(dapm);
	struct ymu823 *priv = snd_soc_component_get_drvdata(component);
	int changed, ret;

	changed = snd_soc_dapm_put_volsw(kcontrol, ucontrol);
	if (changed <= 0)
		return changed;

	mutex_lock(&priv->lock);
	if (ucontrol->value.integer.value[0])
		priv->mix_inputs |= input;
	else
		priv->mix_inputs &= ~input;
	ret = ymu823_mixer_apply(priv);
	mutex_unlock(&priv->lock);

	return ret ?: changed;
}

static int ymu823_mixer_port0_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	return ymu823_mixer_input_put(kcontrol, ucontrol, YMU823_MIX_IN_PORT0);
}

static int ymu823_mixer_adc_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	return ymu823_mixer_input_put(kcontrol, ucontrol, YMU823_MIX_IN_ADC);
}

static int ymu823_dac_enable_event(struct snd_soc_dapm_widget *w,
				   struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);
	int ret, err;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* Start the modulator with its noise shaper muted */
		ret = ymu823_set(priv, YMU823_DAC_CTRL,
				 YMU823_DAC_CTRL_SHAPER_MUTE);
		if (ret)
			return ret;
		ret = ymu823_set(priv, YMU823_DAC_CTRL,
				 YMU823_DAC_CTRL_SHAPER_MUTE |
				 YMU823_DAC_CTRL_RUN);
		if (ret)
			return ret;
		return ymu823_set(priv, YMU823_DAC_CTRL, YMU823_DAC_CTRL_RUN);
	case SND_SOC_DAPM_POST_PMD:
		err = ymu823_wait_clear(priv, YMU823_BUSY_DAC_L,
					YMU823_BUSY_DAC_TRIM);
		ret = ymu823_wait_clear(priv, YMU823_BUSY_DAC_R,
					YMU823_BUSY_DAC_TRIM);
		err = err ?: ret;
		ret = ymu823_set(priv, YMU823_DAC_CTRL,
				 YMU823_DAC_CTRL_SHAPER_MUTE);
		return err ?: ret;
	}

	return 0;
}

static int ymu823_dac_power(struct ymu823 *priv, u8 channel, int event)
{
	bool on = event == SND_SOC_DAPM_POST_PMU;
	int ret;

	ret = ymu823_volume_gate(priv, YMU823_VOL_DAC_MAIN, channel, on);
	if (ret)
		return ret;

	return ymu823_volume_gate(priv, YMU823_VOL_DAC_TRIM, channel, on);
}

static int ymu823_dac_left_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	return ymu823_dac_power(ymu823_from_widget(w), YMU823_CH_L, event);
}

static int ymu823_dac_right_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kcontrol, int event)
{
	return ymu823_dac_power(ymu823_from_widget(w), YMU823_CH_R, event);
}

static int ymu823_adc_power(struct ymu823 *priv, u8 channel, int event)
{
	bool start = false, stop = false;
	int ret, err;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		mutex_lock(&priv->lock);
		start = !priv->adc_running++;
		mutex_unlock(&priv->lock);

		if (start) {
			ret = regmap_set_bits(priv->regmap, YMU823_ADC_RUN,
					      YMU823_ADC_RUN_START);
			if (ret)
				return ret;
		}

		ret = ymu823_volume_gate(priv, YMU823_VOL_ADC_ANA, channel,
					 true);
		if (ret)
			return ret;
		ret = ymu823_volume_gate(priv, YMU823_VOL_ADC_DIG, channel,
					 true);
		if (ret)
			return ret;
		return ymu823_volume_gate(priv, YMU823_VOL_ADC_POST, channel,
					  true);
	case SND_SOC_DAPM_PRE_PMD:
		err = ymu823_volume_gate(priv, YMU823_VOL_ADC_POST, channel,
					 false);
		ret = ymu823_volume_gate(priv, YMU823_VOL_ADC_DIG, channel,
					 false);
		err = err ?: ret;
		ret = ymu823_volume_gate(priv, YMU823_VOL_ADC_ANA, channel,
					 false);
		err = err ?: ret;

		mutex_lock(&priv->lock);
		stop = !--priv->adc_running;
		mutex_unlock(&priv->lock);

		if (stop) {
			ret = regmap_clear_bits(priv->regmap, YMU823_ADC_RUN,
						YMU823_ADC_RUN_START);
			err = err ?: ret;
			ret = ymu823_wait_clear(priv, YMU823_BUSY_ADC_L,
						YMU823_BUSY_ADC);
			err = err ?: ret;
			ret = ymu823_wait_clear(priv, YMU823_BUSY_ADC_R,
						YMU823_BUSY_ADC);
			err = err ?: ret;
		}
		return err;
	}

	return 0;
}

static int ymu823_adc_left_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	return ymu823_adc_power(ymu823_from_widget(w), YMU823_CH_L, event);
}

static int ymu823_adc_right_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kcontrol, int event)
{
	return ymu823_adc_power(ymu823_from_widget(w), YMU823_CH_R, event);
}

static int ymu823_mic_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	/* Let the input coupling capacitor charge */
	fsleep(YMU823_MIC_SETTLE_US);

	return 0;
}

static int ymu823_hp_power(struct ymu823 *priv, u8 channel, int event)
{
	int ret = 0, err;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		fsleep(YMU823_HP_READY_US);
		ret = ymu823_volume_gate(priv, YMU823_VOL_HP_GAIN,
					 YMU823_CH_L, true);
		if (ret)
			return ret;
		return ymu823_volume_gate(priv, YMU823_VOL_HP, channel, true);
	case SND_SOC_DAPM_PRE_PMD:
		err = ymu823_volume_gate(priv, YMU823_VOL_HP, channel, false);
		mutex_lock(&priv->lock);
		if (!priv->vol_on[YMU823_VOL_HP]) {
			priv->vol_on[YMU823_VOL_HP_GAIN] = 0;
			ret = ymu823_volume_apply(priv, YMU823_VOL_HP_GAIN);
		}
		mutex_unlock(&priv->lock);
		return err ?: ret;
	}

	return 0;
}

static int ymu823_hp_left_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	return ymu823_hp_power(ymu823_from_widget(w), YMU823_CH_L, event);
}

static int ymu823_hp_right_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	return ymu823_hp_power(ymu823_from_widget(w), YMU823_CH_R, event);
}

/*
 * The speaker and earpiece amplifiers have two stages, controlled by two
 * adjacent power-down bits; the first stage has to settle before the second
 * one is switched on.
 */
static int ymu823_two_stage_on(struct ymu823 *priv, unsigned int reg,
			       unsigned int first)
{
	int ret;

	ret = regmap_clear_bits(priv->regmap, reg, BIT(first));
	if (ret)
		return ret;
	fsleep(YMU823_STAGE_SETTLE_US);

	return regmap_clear_bits(priv->regmap, reg, BIT(first + 1));
}

static int ymu823_two_stage_off(struct ymu823 *priv, unsigned int reg,
				unsigned int first)
{
	return regmap_set_bits(priv->regmap, reg, 0x3 << first);
}

static int ymu823_spk_power(struct ymu823 *priv, unsigned int first,
			    u8 channel, int event)
{
	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		return ymu823_two_stage_on(priv, YMU823_ANA_PD_OUT, first);
	case SND_SOC_DAPM_POST_PMU:
		fsleep(YMU823_SPK_READY_US);
		return ymu823_volume_gate(priv, YMU823_VOL_SPK, channel, true);
	case SND_SOC_DAPM_PRE_PMD:
		return ymu823_volume_gate(priv, YMU823_VOL_SPK, channel, false);
	case SND_SOC_DAPM_POST_PMD:
		return ymu823_two_stage_off(priv, YMU823_ANA_PD_OUT, first);
	}

	return 0;
}

static int ymu823_spk_left_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	return ymu823_spk_power(ymu823_from_widget(w), YMU823_ANA_PD_OUT_SPK_L,
				YMU823_CH_L, event);
}

static int ymu823_spk_right_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kcontrol, int event)
{
	return ymu823_spk_power(ymu823_from_widget(w), YMU823_ANA_PD_OUT_SPK_R,
				YMU823_CH_R, event);
}

static int ymu823_ear_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		return ymu823_two_stage_on(priv, YMU823_ANA_PD_OUT2,
					   YMU823_ANA_PD_OUT2_EAR);
	case SND_SOC_DAPM_POST_PMU:
		return ymu823_volume_gate(priv, YMU823_VOL_EAR, YMU823_CH_L,
					  true);
	case SND_SOC_DAPM_PRE_PMD:
		return ymu823_volume_gate(priv, YMU823_VOL_EAR, YMU823_CH_L,
					  false);
	case SND_SOC_DAPM_POST_PMD:
		return ymu823_two_stage_off(priv, YMU823_ANA_PD_OUT2,
					    YMU823_ANA_PD_OUT2_EAR);
	}

	return 0;
}

/* ------------------------------------------------------------------------
 * Routing
 */

static const char * const ymu823_source_text[] = {
	"Off", "ADC", "Port 0", "Mixer",
};

static const unsigned int ymu823_source_values[] = {
	YMU823_SRC_NONE, YMU823_SRC_ADC, YMU823_SRC_PORT0, YMU823_SRC_MIX,
};

static SOC_VALUE_ENUM_SINGLE_DECL(ymu823_dac_source_enum, YMU823_DAC_SOURCE,
				  4, 0x7, ymu823_source_text,
				  ymu823_source_values);
static const struct snd_kcontrol_new ymu823_dac_source_mux =
	SOC_DAPM_ENUM("DAC Source", ymu823_dac_source_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(ymu823_capture_source_enum,
				  YMU823_PORT01_TX_SOURCE, 4, 0x7,
				  ymu823_source_text, ymu823_source_values);
static const struct snd_kcontrol_new ymu823_capture_source_mux =
	SOC_DAPM_ENUM("Capture Source", ymu823_capture_source_enum);

/* The mixer inputs have no register of their own: see ymu823_mixer_apply() */
static const struct snd_kcontrol_new ymu823_digital_mixer_controls[] = {
	SOC_SINGLE_EXT("Port 0 Switch", SND_SOC_NOPM, 0, 1, 0,
		       snd_soc_dapm_get_volsw, ymu823_mixer_port0_put),
	SOC_SINGLE_EXT("ADC Switch", SND_SOC_NOPM, 0, 1, 0,
		       snd_soc_dapm_get_volsw, ymu823_mixer_adc_put),
};

static const struct snd_kcontrol_new ymu823_adc_l_mixer_controls[] = {
	SOC_DAPM_SINGLE("Mic 1 Switch", YMU823_ADC_L_MIX, 3, 1, 0),
	SOC_DAPM_SINGLE("Mic 2 Switch", YMU823_ADC_L_MIX, 4, 1, 0),
	SOC_DAPM_SINGLE("Mic 3 Switch", YMU823_ADC_L_MIX, 5, 1, 0),
};

static const struct snd_kcontrol_new ymu823_adc_r_mixer_controls[] = {
	SOC_DAPM_SINGLE("Mic 1 Switch", YMU823_ADC_R_MIX, 3, 1, 0),
	SOC_DAPM_SINGLE("Mic 2 Switch", YMU823_ADC_R_MIX, 4, 1, 0),
	SOC_DAPM_SINGLE("Mic 3 Switch", YMU823_ADC_R_MIX, 5, 1, 0),
};

/* Outputs that can take either their own DAC channel or the mono sum */
static const char * const ymu823_left_mode_text[] = { "Left", "Mono" };
static const char * const ymu823_right_mode_text[] = { "Right", "Mono" };

static SOC_ENUM_SINGLE_DECL(ymu823_hp_l_mode_enum, YMU823_HP_L_MONO, 6,
			    ymu823_left_mode_text);
static const struct snd_kcontrol_new ymu823_hp_l_mode_mux =
	SOC_DAPM_ENUM("Headphone Left DAC", ymu823_hp_l_mode_enum);

static SOC_ENUM_SINGLE_DECL(ymu823_spk_l_mode_enum, YMU823_SPK_L_MONO, 6,
			    ymu823_left_mode_text);
static const struct snd_kcontrol_new ymu823_spk_l_mode_mux =
	SOC_DAPM_ENUM("Speaker Left DAC", ymu823_spk_l_mode_enum);

static SOC_ENUM_SINGLE_DECL(ymu823_spk_r_mode_enum, YMU823_SPK_R_MONO, 6,
			    ymu823_right_mode_text);
static const struct snd_kcontrol_new ymu823_spk_r_mode_mux =
	SOC_DAPM_ENUM("Speaker Right DAC", ymu823_spk_r_mode_enum);

static const struct snd_kcontrol_new ymu823_hp_l_mixer_controls[] = {
	SOC_DAPM_SINGLE("DAC Switch", YMU823_HP_L_MIX, 6, 1, 0),
};

static const struct snd_kcontrol_new ymu823_hp_r_mixer_controls[] = {
	SOC_DAPM_SINGLE("DAC Switch", YMU823_HP_R_MIX, 6, 1, 0),
};

static const struct snd_kcontrol_new ymu823_spk_l_mixer_controls[] = {
	SOC_DAPM_SINGLE("DAC Switch", YMU823_SPK_L_MIX, 6, 1, 0),
};

static const struct snd_kcontrol_new ymu823_spk_r_mixer_controls[] = {
	SOC_DAPM_SINGLE("DAC Switch", YMU823_SPK_R_MIX, 6, 1, 0),
};

static const struct snd_kcontrol_new ymu823_ear_mixer_controls[] = {
	SOC_DAPM_SINGLE("DAC Left Switch", YMU823_EAR_MIX, 7, 1, 0),
	SOC_DAPM_SINGLE("DAC Right Switch", YMU823_EAR_MIX, 6, 1, 0),
};

static const struct snd_soc_dapm_widget ymu823_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("MIC1"),
	SND_SOC_DAPM_INPUT("MIC2"),
	SND_SOC_DAPM_INPUT("MIC3"),
	SND_SOC_DAPM_OUTPUT("HPL"),
	SND_SOC_DAPM_OUTPUT("HPR"),
	SND_SOC_DAPM_OUTPUT("SPL"),
	SND_SOC_DAPM_OUTPUT("SPR"),
	SND_SOC_DAPM_OUTPUT("RCV"),

	/* Supplies, in the order they have to come up */
	SND_SOC_DAPM_SUPPLY_S("MCLK", 0, SND_SOC_NOPM, 0, 0,
			      ymu823_mclk_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("Port 0 Power", 1, SND_SOC_NOPM, 0, 0,
			      ymu823_port_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("VREF", 2, SND_SOC_NOPM, 0, 0,
			      ymu823_vref_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("Charge Pump", 3, YMU823_ANA_PD_REF, 1, 1,
			      ymu823_pump_event,
			      SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_SUPPLY_S("DAC Enable", 3, SND_SOC_NOPM, 0, 0,
			      ymu823_dac_enable_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("ADC Interface", 3, YMU823_CLOCK_PD, 4, 1,
			      NULL, 0),

	/* Digital side */
	SND_SOC_DAPM_AIF_IN_E("Port 0 RX", "Port 0 Playback", 0,
			      SND_SOC_NOPM, 0, 0, ymu823_port_rx_event,
			      SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_AIF_OUT_E("Port 0 TX", "Port 0 Capture", 0,
			       SND_SOC_NOPM, 0, 0, ymu823_port_tx_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_MIXER_E("Digital Mixer", SND_SOC_NOPM, 0, 0,
			     ymu823_digital_mixer_controls,
			     ARRAY_SIZE(ymu823_digital_mixer_controls),
			     ymu823_mixer_event,
			     SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_MUX("DAC Source", SND_SOC_NOPM, 0, 0,
			 &ymu823_dac_source_mux),
	SND_SOC_DAPM_MUX("Capture Source", SND_SOC_NOPM, 0, 0,
			 &ymu823_capture_source_mux),
	SND_SOC_DAPM_PGA("ADC", SND_SOC_NOPM, 0, 0, NULL, 0),

	/* Converters */
	SND_SOC_DAPM_DAC_E("DAC Left", NULL, YMU823_ANA_PD_CONV, 3, 1,
			   ymu823_dac_left_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_DAC_E("DAC Right", NULL, YMU823_ANA_PD_CONV, 4, 1,
			   ymu823_dac_right_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_ADC_E("ADC Left", NULL, YMU823_ANA_PD_OUT, 6, 1,
			   ymu823_adc_left_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_ADC_E("ADC Right", NULL, YMU823_ANA_PD_OUT, 7, 1,
			   ymu823_adc_right_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),

	/* Inputs */
	SND_SOC_DAPM_PGA_E("Mic 1 Amp", YMU823_ANA_PD_IN, 4, 1, NULL, 0,
			   ymu823_mic_event, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_PGA_E("Mic 2 Amp", YMU823_ANA_PD_IN, 5, 1, NULL, 0,
			   ymu823_mic_event, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_PGA_E("Mic 3 Amp", YMU823_ANA_PD_IN, 6, 1, NULL, 0,
			   ymu823_mic_event, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER("ADC Left Mixer", SND_SOC_NOPM, 0, 0,
			   ymu823_adc_l_mixer_controls,
			   ARRAY_SIZE(ymu823_adc_l_mixer_controls)),
	SND_SOC_DAPM_MIXER("ADC Right Mixer", SND_SOC_NOPM, 0, 0,
			   ymu823_adc_r_mixer_controls,
			   ARRAY_SIZE(ymu823_adc_r_mixer_controls)),

	/* Outputs */
	SND_SOC_DAPM_MIXER("DAC Mono", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MUX("Headphone Left DAC", SND_SOC_NOPM, 0, 0,
			 &ymu823_hp_l_mode_mux),
	SND_SOC_DAPM_MUX("Speaker Left DAC", SND_SOC_NOPM, 0, 0,
			 &ymu823_spk_l_mode_mux),
	SND_SOC_DAPM_MUX("Speaker Right DAC", SND_SOC_NOPM, 0, 0,
			 &ymu823_spk_r_mode_mux),
	SND_SOC_DAPM_MIXER("Headphone Left Mixer", SND_SOC_NOPM, 0, 0,
			   ymu823_hp_l_mixer_controls,
			   ARRAY_SIZE(ymu823_hp_l_mixer_controls)),
	SND_SOC_DAPM_MIXER("Headphone Right Mixer", SND_SOC_NOPM, 0, 0,
			   ymu823_hp_r_mixer_controls,
			   ARRAY_SIZE(ymu823_hp_r_mixer_controls)),
	SND_SOC_DAPM_MIXER("Speaker Left Mixer", SND_SOC_NOPM, 0, 0,
			   ymu823_spk_l_mixer_controls,
			   ARRAY_SIZE(ymu823_spk_l_mixer_controls)),
	SND_SOC_DAPM_MIXER("Speaker Right Mixer", SND_SOC_NOPM, 0, 0,
			   ymu823_spk_r_mixer_controls,
			   ARRAY_SIZE(ymu823_spk_r_mixer_controls)),
	SND_SOC_DAPM_MIXER("Earpiece Mixer", SND_SOC_NOPM, 0, 0,
			   ymu823_ear_mixer_controls,
			   ARRAY_SIZE(ymu823_ear_mixer_controls)),
	SND_SOC_DAPM_OUT_DRV_E("Headphone Left Amp", YMU823_ANA_PD_OUT, 4, 1,
			       NULL, 0, ymu823_hp_left_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUT_DRV_E("Headphone Right Amp", YMU823_ANA_PD_OUT, 5, 1,
			       NULL, 0, ymu823_hp_right_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUT_DRV_E("Speaker Left Amp", SND_SOC_NOPM, 0, 0,
			       NULL, 0, ymu823_spk_left_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			       SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUT_DRV_E("Speaker Right Amp", SND_SOC_NOPM, 0, 0,
			       NULL, 0, ymu823_spk_right_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			       SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUT_DRV_E("Earpiece Amp", SND_SOC_NOPM, 0, 0,
			       NULL, 0, ymu823_ear_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			       SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
};

static const struct snd_soc_dapm_route ymu823_dapm_routes[] = {
	/* Supplies */
	{ "Port 0 RX", NULL, "MCLK" },
	{ "Port 0 RX", NULL, "Port 0 Power" },
	{ "Port 0 TX", NULL, "MCLK" },
	{ "Port 0 TX", NULL, "Port 0 Power" },
	{ "DAC Left", NULL, "MCLK" },
	{ "DAC Left", NULL, "VREF" },
	{ "DAC Left", NULL, "DAC Enable" },
	{ "DAC Right", NULL, "MCLK" },
	{ "DAC Right", NULL, "VREF" },
	{ "DAC Right", NULL, "DAC Enable" },
	{ "ADC Left", NULL, "MCLK" },
	{ "ADC Left", NULL, "VREF" },
	{ "ADC Left", NULL, "ADC Interface" },
	{ "ADC Right", NULL, "MCLK" },
	{ "ADC Right", NULL, "VREF" },
	{ "ADC Right", NULL, "ADC Interface" },
	{ "Mic 1 Amp", NULL, "VREF" },
	{ "Mic 2 Amp", NULL, "VREF" },
	{ "Mic 3 Amp", NULL, "VREF" },
	{ "Headphone Left Amp", NULL, "VREF" },
	{ "Headphone Left Amp", NULL, "Charge Pump" },
	{ "Headphone Right Amp", NULL, "VREF" },
	{ "Headphone Right Amp", NULL, "Charge Pump" },
	{ "Speaker Left Amp", NULL, "VREF" },
	{ "Speaker Right Amp", NULL, "VREF" },
	{ "Earpiece Amp", NULL, "VREF" },

	/* Capture */
	{ "Mic 1 Amp", NULL, "MIC1" },
	{ "Mic 2 Amp", NULL, "MIC2" },
	{ "Mic 3 Amp", NULL, "MIC3" },
	{ "ADC Left Mixer", "Mic 1 Switch", "Mic 1 Amp" },
	{ "ADC Left Mixer", "Mic 2 Switch", "Mic 2 Amp" },
	{ "ADC Left Mixer", "Mic 3 Switch", "Mic 3 Amp" },
	{ "ADC Right Mixer", "Mic 1 Switch", "Mic 1 Amp" },
	{ "ADC Right Mixer", "Mic 2 Switch", "Mic 2 Amp" },
	{ "ADC Right Mixer", "Mic 3 Switch", "Mic 3 Amp" },
	{ "ADC Left", NULL, "ADC Left Mixer" },
	{ "ADC Right", NULL, "ADC Right Mixer" },
	{ "ADC", NULL, "ADC Left" },
	{ "ADC", NULL, "ADC Right" },
	{ "Capture Source", "ADC", "ADC" },
	{ "Capture Source", "Port 0", "Port 0 RX" },
	{ "Capture Source", "Mixer", "Digital Mixer" },
	{ "Port 0 TX", NULL, "Capture Source" },

	/* Digital mixer */
	{ "Digital Mixer", "Port 0 Switch", "Port 0 RX" },
	{ "Digital Mixer", "ADC Switch", "ADC" },

	/* Playback */
	{ "DAC Source", "ADC", "ADC" },
	{ "DAC Source", "Port 0", "Port 0 RX" },
	{ "DAC Source", "Mixer", "Digital Mixer" },
	{ "DAC Left", NULL, "DAC Source" },
	{ "DAC Right", NULL, "DAC Source" },
	{ "DAC Mono", NULL, "DAC Left" },
	{ "DAC Mono", NULL, "DAC Right" },

	{ "Headphone Left DAC", "Left", "DAC Left" },
	{ "Headphone Left DAC", "Mono", "DAC Mono" },
	{ "Headphone Left Mixer", "DAC Switch", "Headphone Left DAC" },
	{ "Headphone Right Mixer", "DAC Switch", "DAC Right" },
	{ "Headphone Left Amp", NULL, "Headphone Left Mixer" },
	{ "Headphone Right Amp", NULL, "Headphone Right Mixer" },
	{ "HPL", NULL, "Headphone Left Amp" },
	{ "HPR", NULL, "Headphone Right Amp" },

	{ "Speaker Left DAC", "Left", "DAC Left" },
	{ "Speaker Left DAC", "Mono", "DAC Mono" },
	{ "Speaker Right DAC", "Right", "DAC Right" },
	{ "Speaker Right DAC", "Mono", "DAC Mono" },
	{ "Speaker Left Mixer", "DAC Switch", "Speaker Left DAC" },
	{ "Speaker Right Mixer", "DAC Switch", "Speaker Right DAC" },
	{ "Speaker Left Amp", NULL, "Speaker Left Mixer" },
	{ "Speaker Right Amp", NULL, "Speaker Right Mixer" },
	{ "SPL", NULL, "Speaker Left Amp" },
	{ "SPR", NULL, "Speaker Right Amp" },

	{ "Earpiece Mixer", "DAC Left Switch", "DAC Left" },
	{ "Earpiece Mixer", "DAC Right Switch", "DAC Right" },
	{ "Earpiece Amp", NULL, "Earpiece Mixer" },
	{ "RCV", NULL, "Earpiece Amp" },
};

/* ------------------------------------------------------------------------
 * Audio port
 */

static int ymu823_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct ymu823 *priv = snd_soc_component_get_drvdata(dai->component);

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_CBP_CFP:
		priv->clock_provider = true;
		break;
	case SND_SOC_DAIFMT_CBC_CFC:
		/* Not tested on hardware */
		priv->clock_provider = false;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_LEFT_J:
		priv->align = 0;
		break;
	case SND_SOC_DAIFMT_I2S:
		priv->align = 1;
		break;
	case SND_SOC_DAIFMT_RIGHT_J:
		priv->align = 2;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		priv->bclk_invert = false;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		priv->bclk_invert = true;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int ymu823_set_bclk_ratio(struct snd_soc_dai *dai, unsigned int ratio)
{
	struct ymu823 *priv = snd_soc_component_get_drvdata(dai->component);

	switch (ratio) {
	case 0:
	case 32:
	case 48:
	case 64:
		priv->bclk_ratio = ratio;
		return 0;
	default:
		return -EINVAL;
	}
}

static int ymu823_rate_code(unsigned int rate)
{
	switch (rate) {
	case 48000:
		return 0;
	case 44100:
		return 1;
	case 32000:
		return 2;
	case 24000:
		return 4;
	case 22050:
		return 5;
	case 16000:
		return 6;
	case 12000:
		return 8;
	case 11025:
		return 9;
	case 8000:
		return 10;
	default:
		return -EINVAL;
	}
}

static int ymu823_hw_params(struct snd_pcm_substream *substream,
			    struct snd_pcm_hw_params *params,
			    struct snd_soc_dai *dai)
{
	struct ymu823 *priv = snd_soc_component_get_drvdata(dai->component);
	unsigned int rate = params_rate(params);
	unsigned int width = params_width(params);
	unsigned int ratio = priv->bclk_ratio;
	unsigned int width_code, ratio_code, word;
	unsigned int old_rate, old_format, run = 0;
	u8 format, rate_reg;
	int rate_code, ret;

	rate_code = ymu823_rate_code(rate);
	if (rate_code < 0)
		return rate_code;

	switch (width) {
	case 16:
		width_code = 0;
		break;
	case 20:
		width_code = 1;
		break;
	case 24:
		width_code = 2;
		break;
	default:
		return -EINVAL;
	}

	/* By default one slot per sample container */
	if (!ratio)
		ratio = 2 * params_physical_width(params);
	if (ratio < 2 * width)
		return -EINVAL;

	switch (ratio) {
	case 64:
		ratio_code = 0;
		break;
	case 48:
		ratio_code = 1;
		break;
	case 32:
		ratio_code = 2;
		break;
	default:
		return -EINVAL;
	}

	/* Both directions share the alignment and word length settings */
	format = FIELD_PREP(YMU823_PORT0_FORMAT_ALIGN, priv->align) |
		 FIELD_PREP(YMU823_PORT0_FORMAT_WIDTH, width_code);
	format |= format << YMU823_PORT0_FORMAT_TX_SHIFT;
	rate_reg = FIELD_PREP(YMU823_PORT0_RATE_BCLK, ratio_code) |
		   FIELD_PREP(YMU823_PORT0_RATE_FS, rate_code);

	mutex_lock(&priv->lock);

	/*
	 * The port may still be running from a stream that has just been
	 * closed.  It only picks up a new rate or format when it is
	 * restarted.
	 */
	ret = regmap_read(priv->regmap, YMU823_PORT0_RATE, &old_rate);
	if (ret)
		goto out;
	ret = regmap_read(priv->regmap, YMU823_PORT0_FORMAT, &old_format);
	if (ret)
		goto out;
	if (old_rate != rate_reg || old_format != format) {
		ret = regmap_read(priv->regmap, YMU823_PORT0_RUN, &run);
		if (ret)
			goto out;
		if (run) {
			ret = ymu823_set(priv, YMU823_PORT0_RUN, 0);
			if (ret)
				goto out;
		}
	}

	ret = ymu823_set(priv, YMU823_PORT0_MODE, 0);
	if (ret)
		goto out;
	ret = ymu823_set(priv, YMU823_PORT0_RATE, rate_reg);
	if (ret)
		goto out;
	ret = regmap_update_bits(priv->regmap, YMU823_PORT0_RATIO_CTRL,
				 YMU823_PORT0_RATIO_MANUAL,
				 priv->clock_provider ? 0 :
				 YMU823_PORT0_RATIO_MANUAL);
	if (ret)
		goto out;
	ret = regmap_update_bits(priv->regmap, YMU823_BCLK_INVERT, BIT(0),
				 priv->bclk_invert ? BIT(0) : 0);
	if (ret)
		goto out;
	ret = ymu823_set(priv, YMU823_PORT0_FORMAT, format);
	if (ret)
		goto out;

	/*
	 * The port resamples to and from the internal 48 kHz rate.  The
	 * ratio words are 32768 * fs / 48000 towards the chip and
	 * 4096 * 48000 / fs out of it.
	 */
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		word = DIV_ROUND_CLOSEST(32768 * rate, 48000);
		ret = ymu823_set(priv, YMU823_PORT0_RX_RATIO_H, word >> 8);
		if (!ret)
			ret = ymu823_set(priv, YMU823_PORT0_RX_RATIO_L,
					 word & 0xff);
		/* Mono: feed both channels from the first slot */
		if (!ret)
			ret = ymu823_set(priv, YMU823_PORT0_RX_CHANNELS,
					 params_channels(params) == 1 ?
					 0x00 : 0x10);
	} else {
		word = DIV_ROUND_CLOSEST(4096 * 48000, rate);
		ret = ymu823_set(priv, YMU823_PORT0_TX_RATIO_H, word >> 8);
		if (!ret)
			ret = ymu823_set(priv, YMU823_PORT0_TX_RATIO_L,
					 word & 0xff);
		if (!ret)
			ret = ymu823_set(priv, YMU823_PORT0_TX_SLOTS, 0x10);
	}
	if (ret)
		goto out;

	if (run)
		ret = ymu823_set(priv, YMU823_PORT0_RUN, run);

out:
	mutex_unlock(&priv->lock);

	return ret;
}

static const struct snd_soc_dai_ops ymu823_dai_ops = {
	.set_fmt = ymu823_set_fmt,
	.set_bclk_ratio = ymu823_set_bclk_ratio,
	.hw_params = ymu823_hw_params,
};

#define YMU823_RATES	(SNDRV_PCM_RATE_8000_48000 | SNDRV_PCM_RATE_12000 | \
			 SNDRV_PCM_RATE_24000)
#define YMU823_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S20_3LE | \
			 SNDRV_PCM_FMTBIT_S24_3LE | SNDRV_PCM_FMTBIT_S24_LE)

static struct snd_soc_dai_driver ymu823_dai = {
	.name = "ymu823-port0",
	.playback = {
		.stream_name = "Port 0 Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = YMU823_RATES,
		.formats = YMU823_FORMATS,
	},
	.capture = {
		.stream_name = "Port 0 Capture",
		.channels_min = 2,
		.channels_max = 2,
		.rates = YMU823_RATES,
		.formats = YMU823_FORMATS,
	},
	.ops = &ymu823_dai_ops,
	.symmetric_rate = 1,
	.symmetric_sample_bits = 1,
};

/* ------------------------------------------------------------------------
 * Initialisation
 */

/* Settings that never change, written after the cache has been restored */
static const struct reg_sequence ymu823_pad_setup[] = {
	/*
	 * Unused data outputs drive low, unused clock pins float.  All
	 * inputs stay masked until a port is started.
	 */
	{ YMU823_DATA_PAD_12, YMU823_DATA_PAD_12_IDLE },
	{ YMU823_DATA_PAD_0, YMU823_DATA_PAD_IN_MASK | YMU823_DATA_PAD_OUT_EN },
	{ YMU823_CLOCK_PAD_12, YMU823_CLOCK_PAD_12_IDLE },
	{ YMU823_CLOCK_PAD_0, YMU823_CLOCK_PAD_BCLK_MASK |
			      YMU823_CLOCK_PAD_LRCK_MASK |
			      YMU823_CLOCK_PAD_PCM_HIZ },
};

/*
 * Board settings of the GT-I9100, as the downstream driver makes them.  None
 * of these registers is reachable through a control, so writing them after
 * the cache has been restored loses no user setting.
 */
static const struct reg_sequence ymu823_analog_setup[] = {
	/* Limiter +12 dB, compensated in the volume codes */
	{ YMU823_DAC_LIMITER, YMU823_DAC_LIMITER_12DB },
	/* Single-ended stereo lines */
	{ YMU823_ANA_LINE_MODE, 0 },
	{ YMU823_SPK_MODE, 0 },
	{ YMU823_PUMP_MODE, 1 },
	{ YMU823_ANA_LEVEL, YMU823_ANA_LEVEL_DEFAULT },
};

/*
 * Reset the chip, put back what the cache holds and program the settings
 * that never change: pads, PLL and the static analogue configuration.
 * Everything is powered down again at the end.
 */
static int ymu823_hw_init(struct ymu823 *priv)
{
	unsigned int i;
	int ret, err;

	ret = regmap_write(priv->regmap, YMU823_SOFT_RESET, 1);
	if (ret)
		return ret;
	ret = regmap_write(priv->regmap, YMU823_SOFT_RESET, 0);
	if (ret)
		return ret;
	ret = regmap_write(priv->regmap, YMU823_ANA_RESET, 1);
	if (ret)
		return ret;
	ret = regmap_write(priv->regmap, YMU823_ANA_RESET, 0);
	if (ret)
		return ret;

	mutex_lock(&priv->io_lock);
	priv->digital_on = false;
	priv->vref_on = false;
	for (i = 0; i < YMU823_NUM_BANKS; i++)
		bitmap_zero(priv->pending[i], YMU823_BANK_SIZE);
	mutex_unlock(&priv->io_lock);

	/*
	 * The digital core is held in reset until the clocks run (see
	 * ymu823_clock_on()); keep the cache in line with the chip.
	 */
	ret = regmap_write(priv->regmap, YMU823_DIG_RESET,
			   YMU823_DIG_RESET_HOLD);
	if (ret)
		return ret;

	regcache_mark_dirty(priv->regmap);
	ret = regcache_sync(priv->regmap);
	if (ret)
		return ret;

	ret = regmap_multi_reg_write(priv->regmap, ymu823_pad_setup,
				     ARRAY_SIZE(ymu823_pad_setup));
	if (ret)
		return ret;

	ret = ymu823_set(priv, YMU823_PLL0_DIV_R, priv->pll->div_r);
	if (!ret)
		ret = ymu823_set(priv, YMU823_PLL0_DIV_F, priv->pll->div_f);
	if (!ret)
		ret = ymu823_set(priv, YMU823_PLL1_DIV_R, priv->pll->div_r);
	if (!ret)
		ret = ymu823_set(priv, YMU823_PLL1_DIV_F, priv->pll->div_f);
	if (ret)
		return ret;

	ret = ymu823_clock_on(priv);
	if (ret)
		goto clock_off;

	ret = regmap_multi_reg_write(priv->regmap, ymu823_analog_setup,
				     ARRAY_SIZE(ymu823_analog_setup));
	if (ret)
		goto clock_off;

	/* Take the outputs out of automatic power management */
	ret = ymu823_vref_on(priv);
	if (!ret)
		ret = ymu823_set(priv, YMU823_ANA_MANUAL_PM,
				 YMU823_ANA_MANUAL_PM_ALL);
	err = ymu823_vref_off(priv);
	ret = ret ?: err;

clock_off:
	err = ymu823_clock_off(priv);

	return ret ?: err;
}

static int ymu823_component_probe(struct snd_soc_component *component)
{
	struct ymu823 *priv = snd_soc_component_get_drvdata(component);
	unsigned int i;

	for (i = 0; i < YMU823_VOL_COUNT; i++) {
		priv->vol_user[i][0] = ymu823_volumes[i].def;
		priv->vol_user[i][1] = ymu823_volumes[i].def;
	}

	return ymu823_hw_init(priv);
}

/*
 * ASoC only suspends the component when it is fully powered down, so the
 * chip holds nothing that the cache cannot restore.
 */
static int ymu823_component_resume(struct snd_soc_component *component)
{
	struct ymu823 *priv = snd_soc_component_get_drvdata(component);

	return ymu823_hw_init(priv);
}

static const struct snd_soc_component_driver ymu823_component_driver = {
	.probe			= ymu823_component_probe,
	.resume			= ymu823_component_resume,
	.controls		= ymu823_controls,
	.num_controls		= ARRAY_SIZE(ymu823_controls),
	.dapm_widgets		= ymu823_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(ymu823_dapm_widgets),
	.dapm_routes		= ymu823_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(ymu823_dapm_routes),
	.use_pmdown_time	= 1,
	.endianness		= 1,
};

static int ymu823_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct ymu823 *priv;
	unsigned int id;
	unsigned long rate;
	unsigned int i;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->i2c = i2c;
	priv->align = 1;
	i2c_set_clientdata(i2c, priv);

	ret = devm_mutex_init(dev, &priv->io_lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &priv->lock);
	if (ret)
		return ret;

	priv->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->mclk))
		return dev_err_probe(dev, PTR_ERR(priv->mclk),
				     "failed to get the master clock\n");

	/* The PLL settings are only known for these input clocks */
	rate = clk_get_rate(priv->mclk);
	for (i = 0; i < ARRAY_SIZE(ymu823_pll_settings); i++) {
		if (ymu823_pll_settings[i].rate == rate)
			priv->pll = &ymu823_pll_settings[i];
	}
	if (!priv->pll)
		return dev_err_probe(dev, -EINVAL,
				     "unsupported master clock rate %lu\n",
				     rate);

	priv->regmap = devm_regmap_init(dev, NULL, priv, &ymu823_regmap_config);
	if (IS_ERR(priv->regmap))
		return dev_err_probe(dev, PTR_ERR(priv->regmap),
				     "failed to set up the regmap\n");

	ret = regmap_read(priv->regmap, YMU823_DEVICE_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the device ID\n");
	if (id != YMU823_DEVICE_ID_AB)
		return dev_err_probe(dev, -ENODEV,
				     "unsupported device ID %#x\n", id);

	return devm_snd_soc_register_component(dev, &ymu823_component_driver,
					       &ymu823_dai, 1);
}

static const struct of_device_id ymu823_of_match[] = {
	{ .compatible = "yamaha,ymu823" },
	{ }
};
MODULE_DEVICE_TABLE(of, ymu823_of_match);

static const struct i2c_device_id ymu823_i2c_id[] = {
	{ "ymu823" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ymu823_i2c_id);

static struct i2c_driver ymu823_i2c_driver = {
	.driver = {
		.name = "ymu823",
		.of_match_table = ymu823_of_match,
	},
	.probe = ymu823_i2c_probe,
	.id_table = ymu823_i2c_id,
};
module_i2c_driver(ymu823_i2c_driver);

MODULE_DESCRIPTION("Yamaha YMU823 (MC-1N2) audio codec driver");
MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_LICENSE("GPL");
