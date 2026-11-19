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
// driver's own.

#include <linux/bitmap.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/slab.h>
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
#define YMU823_BANK_SOFT	5	/* driver state only, never on the bus */
#define YMU823_NUM_BANKS	6
#define YMU823_BANK_SIZE	256

#define YMU823_REG(bank, idx)	(((bank) << 8) | (idx))
#define YMU823_REG_BANK(reg)	((reg) >> 8)
#define YMU823_REG_IDX(reg)	((reg) & 0xff)

#define DIRECT(i)	YMU823_REG(YMU823_BANK_DIRECT, i)
#define BASE(i)		YMU823_REG(YMU823_BANK_BASE, i)
#define MIXER(i)	YMU823_REG(YMU823_BANK_MIXER, i)
#define CODEC(i)	YMU823_REG(YMU823_BANK_CODEC, i)
#define ANALOG(i)	YMU823_REG(YMU823_BANK_ANALOG, i)
#define SOFT(i)		YMU823_REG(YMU823_BANK_SOFT, i)

/* Directly addressed registers */
#define YMU823_SOFT_RESET		DIRECT(0)
#define YMU823_DEVICE_ID		DIRECT(8)
#define YMU823_DEVICE_ID_AA		0x78
#define YMU823_DEVICE_ID_AB		0x79

/* Base bank: digital power, pads */
#define YMU823_DIG_RESET		BASE(0)
#define YMU823_DIG_RESET_HOLD		BIT(4)
#define YMU823_CORE_PD			BASE(1)
#define YMU823_CORE_PD_ALL		0x06
#define YMU823_BLOCK_PD			BASE(3)
#define YMU823_BLOCK_PD_MIX		BIT(0)
#define YMU823_BLOCK_PD_PORT0		BIT(1)
#define YMU823_BLOCK_PD_PORT1		BIT(2)
#define YMU823_BLOCK_PD_PORT2		BIT(3)
#define YMU823_BLOCK_PD_DMIC		BIT(4)
#define YMU823_BLOCK_PD_IO		0x1e
#define YMU823_DATA_PAD_12		BASE(9)
#define YMU823_DATA_PAD_0		BASE(10)
#define YMU823_DATA_PAD_IN_MASK		BIT(7)
#define YMU823_DATA_PAD_OUT_EN		BIT(4)
#define YMU823_CLOCK_PAD_12		BASE(11)
#define YMU823_CLOCK_PAD_0		BASE(12)
#define YMU823_CLOCK_PAD_BCLK_MASK	BIT(7)
#define YMU823_CLOCK_PAD_BCLK_OUT	BIT(6)
#define YMU823_CLOCK_PAD_LRCK_MASK	BIT(5)
#define YMU823_CLOCK_PAD_LRCK_OUT	BIT(4)
#define YMU823_CLOCK_PAD_PCM_HIZ	0x0e
#define YMU823_BCLK_INVERT		BASE(13)

/* Mixer bank: digital volumes, routing, audio ports */
#define YMU823_BUSY_PORT_TX_L		MIXER(0)
#define YMU823_BUSY_PORT_TX_R		MIXER(1)
#define YMU823_BUSY_PORT_RX_L		MIXER(2)
#define YMU823_BUSY_PORT_RX_R		MIXER(3)
#define YMU823_BUSY_ADC_L		MIXER(4)
#define YMU823_BUSY_ADC_R		MIXER(5)
#define YMU823_BUSY_ADC			BIT(7)
#define YMU823_BUSY_MIX_IN_L		MIXER(6)
#define YMU823_BUSY_MIX_IN_R		MIXER(7)
#define YMU823_BUSY_DAC_L		MIXER(10)
#define YMU823_BUSY_DAC_R		MIXER(11)
#define YMU823_BUSY_DAC_TRIM		BIT(1)
#define YMU823_PORT0_TX_VOL_L		MIXER(12)
#define YMU823_PORT0_RX_VOL_L		MIXER(28)
#define YMU823_ADC_DIG_VOL_L		MIXER(40)
#define YMU823_ADC_POST_VOL_L		MIXER(44)
#define YMU823_MIX_ADC_VOL_L		MIXER(54)
#define YMU823_MIX_PORT0_VOL_L		MIXER(56)
#define YMU823_DAC_MAIN_VOL_L		MIXER(79)
#define YMU823_DAC_TRIM_VOL_L		MIXER(89)
#define YMU823_DAC_SOURCE		MIXER(110)
#define YMU823_DAC_CHANNEL_MODE		MIXER(111)
#define YMU823_PORT01_TX_SOURCE		MIXER(112)
#define YMU823_PORT0_MODE		MIXER(130)
#define YMU823_PORT0_RX_RATIO_H		MIXER(131)
#define YMU823_PORT0_RX_RATIO_L		MIXER(132)
#define YMU823_PORT0_TX_RATIO_H		MIXER(133)
#define YMU823_PORT0_TX_RATIO_L		MIXER(134)
#define YMU823_PORT0_RATE		MIXER(135)
#define YMU823_PORT0_RATIO_CTRL		MIXER(136)
#define YMU823_PORT0_RATIO_MANUAL	BIT(0)
#define YMU823_PORT0_RUN		MIXER(137)
#define YMU823_PORT0_RUN_TIMING		BIT(6)
#define YMU823_PORT0_RUN_RX		0x0c
#define YMU823_PORT0_RUN_TX		0x03
#define YMU823_PORT0_FORMAT		MIXER(142)
#define YMU823_PORT0_RX_CHANNELS	MIXER(143)
#define YMU823_PORT0_TX_SLOTS		MIXER(144)

/* Codec bank: clocking, converters */
#define YMU823_CLOCK_PD			CODEC(1)
#define YMU823_CLOCK_PD_IN0		BIT(0)
#define YMU823_CLOCK_PD_IN1		BIT(3)
#define YMU823_CLOCK_PD_ADC_IF		BIT(4)
#define YMU823_PLL_RESET		CODEC(15)
#define YMU823_PLL_RESET_HOLD		BIT(0)
#define YMU823_PLL0_DIV_R		CODEC(16)
#define YMU823_PLL0_DIV_F		CODEC(17)
#define YMU823_PLL1_DIV_R		CODEC(18)
#define YMU823_PLL1_DIV_F		CODEC(19)
#define YMU823_ADC_AGC			CODEC(70)
#define YMU823_ADC_RUN			CODEC(72)
#define YMU823_ADC_RUN_START		BIT(0)
#define YMU823_DAC_CTRL			CODEC(78)
#define YMU823_DAC_CTRL_RUN		BIT(0)
#define YMU823_DAC_CTRL_SHAPER_MUTE	BIT(1)
#define YMU823_DAC_LIMITER		CODEC(79)

/* Analogue bank */
#define YMU823_ANA_RESET		ANALOG(0)
#define YMU823_ANA_PD_REF		ANALOG(2)
#define YMU823_ANA_PD_REF_VREF		BIT(0)
#define YMU823_ANA_PD_REF_PUMP		BIT(1)
#define YMU823_ANA_PD_REF_EXT		BIT(2)
#define YMU823_ANA_PD_REF_LDO		BIT(3)
#define YMU823_ANA_PD_REF_ALL		0x0f
#define YMU823_ANA_PD_OUT		ANALOG(3)
#define YMU823_ANA_PD_OUT2		ANALOG(4)
#define YMU823_ANA_PD_CONV		ANALOG(5)
#define YMU823_ANA_PD_IN		ANALOG(6)
#define YMU823_ANA_BUSY_L		ANALOG(12)
#define YMU823_ANA_BUSY_R		ANALOG(13)
#define YMU823_ANA_BUSY_SPK		BIT(3)
#define YMU823_ANA_BUSY_HP		BIT(4)
#define YMU823_ANA_BUSY_EAR		BIT(5)
#define YMU823_ANA_MANUAL_PM		ANALOG(16)
#define YMU823_ANA_MANUAL_PM_ALL	0x07
#define YMU823_ANA_LINE_MODE		ANALOG(24)
#define YMU823_ADC_ANA_VOL_L		ANALOG(32)
#define YMU823_HP_VOL_L			ANALOG(35)
#define YMU823_SPK_VOL_L		ANALOG(37)
#define YMU823_EAR_VOL			ANALOG(39)
#define YMU823_SPK_MODE			ANALOG(44)
#define YMU823_MIC12_GAIN		ANALOG(45)
#define YMU823_MIC3_GAIN		ANALOG(46)
#define YMU823_ANA_STATUS		ANALOG(47)
#define YMU823_ANA_STATUS_PUMP_IDLE	BIT(1)
#define YMU823_ADC_L_MIX		ANALOG(50)
#define YMU823_ADC_R_MIX		ANALOG(52)
#define YMU823_HP_L_MIX			ANALOG(61)
#define YMU823_HP_L_MONO		ANALOG(62)
#define YMU823_HP_R_MIX			ANALOG(63)
#define YMU823_SPK_L_MIX		ANALOG(64)
#define YMU823_SPK_L_MONO		ANALOG(65)
#define YMU823_SPK_R_MIX		ANALOG(66)
#define YMU823_SPK_R_MONO		ANALOG(67)
#define YMU823_EAR_MIX			ANALOG(69)
#define YMU823_PUMP_MODE		ANALOG(72)
#define YMU823_HP_GAIN			ANALOG(77)
#define YMU823_ANA_LEVEL		ANALOG(79)

/* Driver-only state: digital mixer input switches */
#define YMU823_SOFT_MIX_IN		SOFT(0)
#define YMU823_SOFT_MIX_IN_PORT0	0
#define YMU823_SOFT_MIX_IN_ADC		1

/* Source codes shared by all digital source selectors */
#define YMU823_SRC_NONE			0
#define YMU823_SRC_ADC			1
#define YMU823_SRC_PORT0		3
#define YMU823_SRC_MIX			7

/* Internal clock the PLL has to produce: 1536 * 48 kHz */
#define YMU823_PLL_TARGET		73728000

/* Delays, in microseconds */
#define YMU823_MCLK_SETTLE_US		10000
#define YMU823_PLL_SETTLE_US		2000
#define YMU823_LDO_SETTLE_US		1000
#define YMU823_VREF_SETTLE_MS		15
#define YMU823_PUMP_SETTLE_US		300
#define YMU823_STAGE_SETTLE_US		150
#define YMU823_HP_READY_MS		9
#define YMU823_SPK_READY_MS		13
#define YMU823_MIC_SETTLE_MS		25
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
 * The digital path has a fixed +12 dB stage (the limiter, DCL).  The codes
 * are compensated so that 0 dB on a control is 0 dB for the whole path: the
 * port 0 receive and ADC digital volumes use codes 12 lower, the port 0
 * transmit volume codes 12 higher.  Each of those controls therefore has 12
 * steps fewer: receive and ADC digital run from -62 dB to +18 dB, transmit
 * from -74 dB to +6 dB.  Every control value maps to its own code.
 */
#define YMU823_LIMITER_GAIN_DB		12

enum ymu823_volume {
	VOL_PORT0_TX,
	VOL_PORT0_RX,
	VOL_ADC_DIG,
	VOL_ADC_POST,
	VOL_MIX_ADC,
	VOL_MIX_PORT0,
	VOL_DAC_MAIN,
	VOL_DAC_TRIM,
	VOL_ADC_ANA,
	VOL_HP,
	VOL_HP_GAIN,
	VOL_SPK,
	VOL_EAR,
	VOL_COUNT
};

#define VOL_F_STEREO	BIT(0)	/* left register followed by right register */
#define VOL_F_DIGITAL	BIT(1)	/* 7-bit code, 1 dB steps, 0 dB at 96 */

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
 * @flags: VOL_F_* flags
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

static const struct ymu823_volume_desc ymu823_volumes[VOL_COUNT] = {
	[VOL_PORT0_TX] = {
		.reg = YMU823_PORT0_TX_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE + YMU823_LIMITER_GAIN_DB,
		.max = YMU823_DIG_MAX - YMU823_LIMITER_GAIN_DB, .def = 75,
		.flags = VOL_F_STEREO | VOL_F_DIGITAL,
	},
	[VOL_PORT0_RX] = {
		.reg = YMU823_PORT0_RX_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE,
		.max = YMU823_DIG_MAX - YMU823_LIMITER_GAIN_DB,
		.def = 75 - YMU823_LIMITER_GAIN_DB,
		.flags = VOL_F_STEREO | VOL_F_DIGITAL,
	},
	[VOL_ADC_DIG] = {
		.reg = YMU823_ADC_DIG_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE,
		.max = YMU823_DIG_MAX - YMU823_LIMITER_GAIN_DB,
		.def = 75 - YMU823_LIMITER_GAIN_DB,
		.flags = VOL_F_STEREO | VOL_F_DIGITAL,
	},
	[VOL_ADC_POST] = {
		.reg = YMU823_ADC_POST_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE, .max = YMU823_DIG_MAX, .def = 75,
		.flags = VOL_F_STEREO | VOL_F_DIGITAL,
	},
	[VOL_MIX_ADC] = {
		.reg = YMU823_MIX_ADC_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE, .max = YMU823_DIG_MAX, .def = 75,
		.flags = VOL_F_STEREO | VOL_F_DIGITAL,
	},
	[VOL_MIX_PORT0] = {
		.reg = YMU823_MIX_PORT0_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE, .max = YMU823_DIG_MAX, .def = 75,
		.flags = VOL_F_STEREO | VOL_F_DIGITAL,
	},
	[VOL_DAC_MAIN] = {
		.reg = YMU823_DAC_MAIN_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE, .max = YMU823_DIG_MAX, .def = 75,
		.flags = VOL_F_STEREO | VOL_F_DIGITAL,
	},
	[VOL_DAC_TRIM] = {
		.reg = YMU823_DAC_TRIM_VOL_L, .mask = 0x7f, .latch = BIT(7),
		.base = YMU823_DIG_BASE, .max = YMU823_DIG_MAX, .def = 75,
		.flags = VOL_F_STEREO | VOL_F_DIGITAL,
	},
	[VOL_ADC_ANA] = {
		.reg = YMU823_ADC_ANA_VOL_L, .mask = 0x1f, .latch = BIT(6),
		.max = 31, .def = 19,
		.flags = VOL_F_STEREO,
	},
	[VOL_HP] = {
		.reg = YMU823_HP_VOL_L, .mask = 0x1f, .latch = BIT(6),
		.fixed = BIT(5), .busy = YMU823_ANA_BUSY_HP,
		.max = 31, .def = 15,
		.flags = VOL_F_STEREO,
	},
	[VOL_HP_GAIN] = {
		.reg = YMU823_HP_GAIN, .mask = 0x03, .max = 3, .def = 0,
	},
	[VOL_SPK] = {
		.reg = YMU823_SPK_VOL_L, .mask = 0x1f, .latch = BIT(6),
		.fixed = BIT(5), .busy = YMU823_ANA_BUSY_SPK,
		.max = 31, .def = 26,
		.flags = VOL_F_STEREO,
	},
	[VOL_EAR] = {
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

/* PLL output = input * F / R; known-good settings per input clock */
static const struct ymu823_pll_setting ymu823_pll_settings[] = {
	{ 24000000, 41, 126 },
	{ 20000000, 19, 70 },
};

struct ymu823 {
	struct device *dev;
	struct i2c_client *i2c;
	struct regmap *regmap;
	struct clk *mclk;
	const struct ymu823_pll_setting *pll;

	/* Protects the shadow, the dirty maps and the domain flags */
	struct mutex io_lock;
	u8 shadow[YMU823_NUM_BANKS][YMU823_BANK_SIZE];
	DECLARE_BITMAP(dirty[YMU823_NUM_BANKS], YMU823_BANK_SIZE);
	bool digital_on;
	bool vref_on;

	/* Protects the volume and stream state below */
	struct mutex lock;
	u8 vol_user[VOL_COUNT][2];
	u8 vol_on[VOL_COUNT];
	bool mixer_on;
	unsigned int adc_running;

	bool clock_provider;
	bool bclk_invert;
	u8 align;
	unsigned int bclk_ratio;
};

struct ymu823_reg_default {
	unsigned int reg;
	u8 val;
};

/* Register values after reset; everything not listed reads as zero */
static const struct ymu823_reg_default ymu823_reset_values[] = {
	{ DIRECT(0), 0x01 },
	{ BASE(0), 0x10 }, { BASE(1), 0x06 }, { BASE(3), 0x1f },
	{ BASE(6), 0x01 }, { BASE(9), 0x88 }, { BASE(10), 0x80 },
	{ BASE(11), 0xaa }, { BASE(12), 0xa0 }, { BASE(26), 0x88 },
	{ MIXER(50), 0x38 }, { MIXER(51), 0xb8 }, { MIXER(52), 0xa0 },
	{ MIXER(72), 0x74 }, { MIXER(76), 0xf4 }, { MIXER(93), 0xd2 },
	{ MIXER(143), 0x10 }, { MIXER(144), 0x10 }, { MIXER(146), 0x80 },
	{ MIXER(148), 0x80 }, { MIXER(149), 0x10 },
	{ MIXER(163), 0x10 }, { MIXER(164), 0x10 }, { MIXER(166), 0x80 },
	{ MIXER(168), 0x80 }, { MIXER(169), 0x10 },
	{ MIXER(183), 0x10 }, { MIXER(184), 0x10 }, { MIXER(186), 0x80 },
	{ MIXER(188), 0x80 }, { MIXER(189), 0x10 },
	{ MIXER(193), 0xe4 }, { MIXER(194), 0xe4 }, { MIXER(200), 0x03 },
	{ MIXER(205), 0x40 }, { MIXER(207), 0x3f }, { MIXER(208), 0xea },
	{ MIXER(209), 0x94 },
	{ CODEC(1), 0x19 }, { CODEC(15), 0x01 }, { CODEC(16), 0x0d },
	{ CODEC(17), 0x55 }, { CODEC(18), 0x02 }, { CODEC(19), 0x48 },
	{ CODEC(70), 0x03 }, { CODEC(78), 0x02 },
	{ CODEC(80), 0x10 }, { CODEC(81), 0xc4 }, { CODEC(82), 0x50 },
	{ CODEC(83), 0x12 }, { CODEC(84), 0xc4 }, { CODEC(85), 0x40 },
	{ CODEC(86), 0x02 }, { CODEC(87), 0xa9 }, { CODEC(88), 0x60 },
	{ CODEC(89), 0xed }, { CODEC(90), 0x3b }, { CODEC(91), 0xc0 },
	{ CODEC(92), 0xfc }, { CODEC(93), 0x92 }, { CODEC(94), 0x40 },
	{ CODEC(95), 0x21 },
	{ ANALOG(0), 0x01 }, { ANALOG(2), 0x0f }, { ANALOG(3), 0xff },
	{ ANALOG(4), 0x3f }, { ANALOG(5), 0x1f }, { ANALOG(6), 0xf0 },
	{ ANALOG(35), 0x20 }, { ANALOG(37), 0x20 }, { ANALOG(39), 0x20 },
	{ ANALOG(79), 0x24 }, { ANALOG(82), 0x23 }, { ANALOG(83), 0x50 },
	{ ANALOG(84), 0x54 }, { ANALOG(85), 0x23 }, { ANALOG(86), 0x50 },
	{ ANALOG(87), 0x54 }, { ANALOG(88), 0x23 }, { ANALOG(89), 0x50 },
	{ ANALOG(90), 0x54 },
};

static const unsigned int ymu823_bank_size[YMU823_NUM_BANKS] = {
	[YMU823_BANK_DIRECT] = 26,
	[YMU823_BANK_BASE] = 32,
	[YMU823_BANK_MIXER] = 218,
	[YMU823_BANK_CODEC] = 128,
	[YMU823_BANK_ANALOG] = 128,
	[YMU823_BANK_SOFT] = 1,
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
 * analogue bank need the voltage reference.  Writes to those registers
 * while their domain is down are kept in the shadow and sent when the
 * domain comes up.  Reads of ordinary registers always return the shadow;
 * only the status registers are read from the chip.
 */

static bool ymu823_valid_reg(struct device *dev, unsigned int reg)
{
	unsigned int bank = YMU823_REG_BANK(reg);

	return bank < YMU823_NUM_BANKS &&
	       YMU823_REG_IDX(reg) < ymu823_bank_size[bank];
}

static bool ymu823_status_reg(unsigned int reg)
{
	switch (reg) {
	case YMU823_DEVICE_ID:
	case MIXER(0) ... MIXER(11):
	case YMU823_ANA_BUSY_L:
	case YMU823_ANA_BUSY_R:
	case YMU823_ANA_STATUS:
		return true;
	default:
		return false;
	}
}

static bool ymu823_needs_digital(unsigned int reg)
{
	unsigned int idx = YMU823_REG_IDX(reg);

	switch (YMU823_REG_BANK(reg)) {
	case YMU823_BANK_MIXER:
		if (idx == 111 || idx == 200 || idx == 205)
			return false;
		if (idx >= 130 && idx < 190) {
			/* Three ports with the same layout, 20 apart */
			idx = (idx - 130) % 20;
			if (idx <= 2 || idx == 5 || idx == 6 ||
			    (idx >= 12 && idx <= 19))
				return false;
		}
		return true;
	case YMU823_BANK_CODEC:
		switch (idx) {
		case 1:
		case 8:
		case 15 ... 19:
		case 70:
		case 77:
		case 79 ... 94:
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
	case ANALOG(35) ... ANALOG(39):
	case ANALOG(61) ... ANALOG(67):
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

	if (bank == YMU823_BANK_SOFT) {
		priv->shadow[bank][idx] = val;
	} else if (ymu823_deferred(priv, reg)) {
		priv->shadow[bank][idx] = val;
		set_bit(idx, priv->dirty[bank]);
	} else {
		ret = ymu823_bus_write(priv, reg, val);
		if (!ret) {
			priv->shadow[bank][idx] = val;
			clear_bit(idx, priv->dirty[bank]);
		}
	}

	mutex_unlock(&priv->io_lock);

	return ret;
}

static int ymu823_reg_read(void *context, unsigned int reg, unsigned int *val)
{
	struct ymu823 *priv = context;
	int ret = 0;

	mutex_lock(&priv->io_lock);

	if (!ymu823_status_reg(reg)) {
		*val = priv->shadow[YMU823_REG_BANK(reg)][YMU823_REG_IDX(reg)];
	} else if (ymu823_deferred(priv, reg)) {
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

/* Send the writes that were held back while a domain was down */
static void ymu823_flush_deferred(struct ymu823 *priv)
{
	unsigned int bank, idx, reg;
	int ret;

	lockdep_assert_held(&priv->io_lock);

	for (bank = 0; bank < YMU823_NUM_BANKS; bank++) {
		for_each_set_bit(idx, priv->dirty[bank], YMU823_BANK_SIZE) {
			reg = YMU823_REG(bank, idx);
			if (ymu823_deferred(priv, reg))
				continue;

			ret = ymu823_bus_write(priv, reg,
					       priv->shadow[bank][idx]);
			if (ret)
				dev_err(priv->dev,
					"deferred write to %#x failed: %d\n",
					reg, ret);
			clear_bit(idx, priv->dirty[bank]);
		}
	}
}

static void ymu823_set_digital_domain(struct ymu823 *priv, bool on)
{
	mutex_lock(&priv->io_lock);
	priv->digital_on = on;
	if (on)
		ymu823_flush_deferred(priv);
	mutex_unlock(&priv->io_lock);
}

static void ymu823_set_vref_domain(struct ymu823 *priv, bool on)
{
	mutex_lock(&priv->io_lock);
	priv->vref_on = on;
	if (on) {
		/* Make sure the outputs stay under manual power control */
		set_bit(YMU823_REG_IDX(YMU823_ANA_MANUAL_PM),
			priv->dirty[YMU823_BANK_ANALOG]);
		ymu823_flush_deferred(priv);
	}
	mutex_unlock(&priv->io_lock);
}

static const struct regmap_config ymu823_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = YMU823_REG(YMU823_NUM_BANKS - 1, 0xff),
	.readable_reg = ymu823_valid_reg,
	.writeable_reg = ymu823_valid_reg,
	.reg_read = ymu823_reg_read,
	.reg_write = ymu823_reg_write,
	.cache_type = REGCACHE_NONE,
};

/* Write a whole register unless it already holds the value */
static int ymu823_set(struct ymu823 *priv, unsigned int reg, u8 val)
{
	return regmap_update_bits(priv->regmap, reg, 0xff, val);
}

static void ymu823_wait_clear(struct ymu823 *priv, unsigned int reg, u8 mask)
{
	unsigned int val;
	int ret;

	if (!mask)
		return;

	ret = regmap_read_poll_timeout(priv->regmap, reg, val, !(val & mask),
				       YMU823_POLL_US, YMU823_POLL_TIMEOUT_US);
	if (ret)
		dev_warn(priv->dev, "flags %#x in %#x did not clear: %d\n",
			 mask, reg, ret);
}

static void ymu823_wait_set(struct ymu823 *priv, unsigned int reg, u8 mask)
{
	unsigned int val;
	int ret;

	ret = regmap_read_poll_timeout(priv->regmap, reg, val,
				       (val & mask) == mask,
				       YMU823_POLL_US, YMU823_POLL_TIMEOUT_US);
	if (ret)
		dev_warn(priv->dev, "flags %#x in %#x did not set: %d\n",
			 mask, reg, ret);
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

	if (!(desc->flags & VOL_F_DIGITAL))
		return user;

	if (!user)
		return 0;

	code = desc->base + user;

	/* The descriptors keep every value in range; this only guards them */
	return min(code, YMU823_DIG_BASE + YMU823_DIG_MAX);
}

static void ymu823_volume_apply(struct ymu823 *priv, enum ymu823_volume id)
{
	const struct ymu823_volume_desc *desc = &ymu823_volumes[id];
	bool stereo = desc->flags & VOL_F_STEREO;
	unsigned int cur_l = 0, cur_r = 0;
	u8 on = priv->vol_on[id];
	u8 left, right = 0;

	lockdep_assert_held(&priv->lock);

	left = (on & BIT(0)) ?
		ymu823_volume_code(desc, priv->vol_user[id][0]) : 0;
	regmap_read(priv->regmap, desc->reg, &cur_l);

	if (stereo) {
		right = (on & BIT(1)) ?
			ymu823_volume_code(desc, priv->vol_user[id][1]) : 0;
		regmap_read(priv->regmap, desc->reg + 1, &cur_r);
	}

	if (left != (cur_l & desc->mask)) {
		u8 val = desc->fixed | left;

		/* Hold the left value back until the right one arrives */
		if (stereo && right != cur_r)
			val |= desc->latch;

		regmap_write(priv->regmap, desc->reg, val);
	}

	if (stereo && right != cur_r)
		regmap_write(priv->regmap, desc->reg + 1, right);

	/* Wait for the ramp of an output that has just been muted */
	if (desc->busy) {
		if (!left && (cur_l & desc->mask))
			ymu823_wait_clear(priv, YMU823_ANA_BUSY_L, desc->busy);
		if (stereo && !right && cur_r)
			ymu823_wait_clear(priv, YMU823_ANA_BUSY_R, desc->busy);
	}
}

static void ymu823_volume_gate(struct ymu823 *priv, enum ymu823_volume id,
			       u8 channels, bool on)
{
	mutex_lock(&priv->lock);

	if (on)
		priv->vol_on[id] |= channels;
	else
		priv->vol_on[id] &= ~channels;

	ymu823_volume_apply(priv, id);

	mutex_unlock(&priv->lock);
}

static int ymu823_volume_info(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_info *uinfo)
{
	const struct ymu823_volume_desc *desc =
		&ymu823_volumes[kcontrol->private_value];

	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = (desc->flags & VOL_F_STEREO) ? 2 : 1;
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
	if (ymu823_volumes[id].flags & VOL_F_STEREO)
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
	unsigned int channels = (desc->flags & VOL_F_STEREO) ? 2 : 1;
	unsigned int i;
	int changed = 0;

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

	if (changed)
		ymu823_volume_apply(priv, id);

	mutex_unlock(&priv->lock);

	return changed;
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
	YMU823_VOLUME("HP Playback Volume", VOL_HP, ymu823_output_tlv),
	YMU823_VOLUME("HP Gain Playback Volume", VOL_HP_GAIN,
		      ymu823_hp_gain_tlv),
	YMU823_VOLUME("Speaker Playback Volume", VOL_SPK, ymu823_output_tlv),
	YMU823_VOLUME("Earpiece Playback Volume", VOL_EAR,
		      ymu823_output_tlv),
	YMU823_VOLUME("DAC Playback Volume", VOL_DAC_TRIM, ymu823_digital_tlv),
	YMU823_VOLUME("DAC Main Playback Volume", VOL_DAC_MAIN,
		      ymu823_digital_tlv),
	YMU823_VOLUME("Port 0 Playback Volume", VOL_PORT0_RX,
		      ymu823_digital_boost_tlv),
	YMU823_VOLUME("Mixer Port 0 Volume", VOL_MIX_PORT0,
		      ymu823_digital_tlv),
	YMU823_VOLUME("Mixer ADC Volume", VOL_MIX_ADC, ymu823_digital_tlv),
	YMU823_VOLUME("Port 0 Capture Volume", VOL_PORT0_TX,
		      ymu823_digital_tlv),
	YMU823_VOLUME("ADC Post Capture Volume", VOL_ADC_POST,
		      ymu823_digital_tlv),
	YMU823_VOLUME("ADC Digital Capture Volume", VOL_ADC_DIG,
		      ymu823_digital_boost_tlv),
	YMU823_VOLUME("ADC Capture Volume", VOL_ADC_ANA, ymu823_adc_tlv),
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
	usleep_range(YMU823_MCLK_SETTLE_US, YMU823_MCLK_SETTLE_US + 1000);

	/* Open clock input 0, release the PLL, then power the core */
	regmap_clear_bits(priv->regmap, YMU823_CLOCK_PD, YMU823_CLOCK_PD_IN0);
	ymu823_set(priv, YMU823_PLL_RESET, 0);
	usleep_range(YMU823_PLL_SETTLE_US, YMU823_PLL_SETTLE_US + 500);
	ymu823_set(priv, YMU823_CORE_PD, 0);
	ymu823_set(priv, YMU823_DIG_RESET, 0);
	regmap_clear_bits(priv->regmap, YMU823_BLOCK_PD, YMU823_BLOCK_PD_MIX);

	ymu823_set_digital_domain(priv, true);

	return 0;
}

static void ymu823_clock_off(struct ymu823 *priv)
{
	/* Let every digital volume finish ramping down first */
	ymu823_wait_clear(priv, YMU823_BUSY_PORT_TX_L, 0x38);
	ymu823_wait_clear(priv, YMU823_BUSY_PORT_TX_R, 0x38);
	ymu823_wait_clear(priv, YMU823_BUSY_PORT_RX_L, 0xb8);
	ymu823_wait_clear(priv, YMU823_BUSY_PORT_RX_R, 0xb8);
	ymu823_wait_clear(priv, YMU823_BUSY_ADC_L, 0xa0);
	ymu823_wait_clear(priv, YMU823_BUSY_ADC_R, 0xa0);
	ymu823_wait_clear(priv, YMU823_BUSY_MIX_IN_L, 0x74);
	ymu823_wait_clear(priv, YMU823_BUSY_MIX_IN_R, 0x74);
	ymu823_wait_clear(priv, YMU823_BUSY_DAC_L, 0xd2);
	ymu823_wait_clear(priv, YMU823_BUSY_DAC_R, 0xd2);

	ymu823_set_digital_domain(priv, false);

	/* The mixer block must not go down in the same write as the ports */
	regmap_set_bits(priv->regmap, YMU823_BLOCK_PD, YMU823_BLOCK_PD_IO);
	regmap_set_bits(priv->regmap, YMU823_BLOCK_PD, YMU823_BLOCK_PD_MIX);
	ymu823_set(priv, YMU823_CORE_PD, YMU823_CORE_PD_ALL);
	ymu823_set(priv, YMU823_PLL_RESET, YMU823_PLL_RESET_HOLD);
	regmap_set_bits(priv->regmap, YMU823_CLOCK_PD,
			YMU823_CLOCK_PD_IN0 | YMU823_CLOCK_PD_IN1);

	clk_disable_unprepare(priv->mclk);
}

static void ymu823_vref_on(struct ymu823 *priv)
{
	/* Internal regulator first, then the reference */
	regmap_clear_bits(priv->regmap, YMU823_ANA_PD_REF,
			  YMU823_ANA_PD_REF_LDO);
	usleep_range(YMU823_LDO_SETTLE_US, YMU823_LDO_SETTLE_US + 200);
	regmap_clear_bits(priv->regmap, YMU823_ANA_PD_REF,
			  YMU823_ANA_PD_REF_VREF);
	msleep(YMU823_VREF_SETTLE_MS);

	ymu823_set_vref_domain(priv, true);
}

static void ymu823_vref_off(struct ymu823 *priv)
{
	ymu823_set_vref_domain(priv, false);
	ymu823_set(priv, YMU823_ANA_PD_REF, YMU823_ANA_PD_REF_ALL);
}

static struct ymu823 *ymu823_from_widget(struct snd_soc_dapm_widget *w)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);

	return snd_soc_component_get_drvdata(component);
}

static int ymu823_clock_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		return ymu823_clock_on(priv);
	case SND_SOC_DAPM_POST_PMD:
		ymu823_clock_off(priv);
		break;
	}

	return 0;
}

static int ymu823_vref_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		ymu823_vref_on(priv);
		break;
	case SND_SOC_DAPM_POST_PMD:
		ymu823_vref_off(priv);
		break;
	}

	return 0;
}

static int ymu823_pump_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		usleep_range(YMU823_PUMP_SETTLE_US,
			     YMU823_PUMP_SETTLE_US + 100);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		/* The pump may only stop once it reports being idle */
		ymu823_wait_set(priv, YMU823_ANA_STATUS,
				YMU823_ANA_STATUS_PUMP_IDLE);
		break;
	}

	return 0;
}

static int ymu823_port_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);
	u8 pads = YMU823_CLOCK_PAD_PCM_HIZ;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		if (priv->clock_provider) {
			regmap_clear_bits(priv->regmap, YMU823_BLOCK_PD,
					  YMU823_BLOCK_PD_PORT0);
			pads |= YMU823_CLOCK_PAD_BCLK_OUT |
				YMU823_CLOCK_PAD_LRCK_OUT;
		}
		ymu823_set(priv, YMU823_CLOCK_PAD_0, pads);
		break;
	case SND_SOC_DAPM_POST_PMD:
		pads |= YMU823_CLOCK_PAD_BCLK_MASK | YMU823_CLOCK_PAD_LRCK_MASK;
		ymu823_set(priv, YMU823_CLOCK_PAD_0, pads);
		regmap_set_bits(priv->regmap, YMU823_BLOCK_PD,
				YMU823_BLOCK_PD_PORT0);
		break;
	}

	return 0;
}

static void ymu823_port_run(struct ymu823 *priv, u8 bits, bool on)
{
	unsigned int val;

	mutex_lock(&priv->lock);

	regmap_read(priv->regmap, YMU823_PORT0_RUN, &val);
	if (on) {
		val |= bits;
		if (priv->clock_provider)
			val |= YMU823_PORT0_RUN_TIMING;
	} else {
		val &= ~bits;
		if (!(val & (YMU823_PORT0_RUN_RX | YMU823_PORT0_RUN_TX)))
			val &= ~YMU823_PORT0_RUN_TIMING;
	}
	ymu823_set(priv, YMU823_PORT0_RUN, val);

	mutex_unlock(&priv->lock);
}

static int ymu823_port_rx_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		regmap_clear_bits(priv->regmap, YMU823_DATA_PAD_0,
				  YMU823_DATA_PAD_IN_MASK);
		ymu823_port_run(priv, YMU823_PORT0_RUN_RX, true);
		ymu823_volume_gate(priv, VOL_PORT0_RX, 3, true);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		ymu823_volume_gate(priv, VOL_PORT0_RX, 3, false);
		ymu823_wait_clear(priv, YMU823_BUSY_PORT_RX_L, BIT(5));
		ymu823_wait_clear(priv, YMU823_BUSY_PORT_RX_R, BIT(5));
		ymu823_port_run(priv, YMU823_PORT0_RUN_RX, false);
		regmap_set_bits(priv->regmap, YMU823_DATA_PAD_0,
				YMU823_DATA_PAD_IN_MASK);
		break;
	}

	return 0;
}

static int ymu823_port_tx_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		ymu823_port_run(priv, YMU823_PORT0_RUN_TX, true);
		ymu823_volume_gate(priv, VOL_PORT0_TX, 3, true);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		ymu823_volume_gate(priv, VOL_PORT0_TX, 3, false);
		ymu823_wait_clear(priv, YMU823_BUSY_PORT_TX_L, BIT(5));
		ymu823_wait_clear(priv, YMU823_BUSY_PORT_TX_R, BIT(5));
		ymu823_port_run(priv, YMU823_PORT0_RUN_TX, false);
		break;
	}

	return 0;
}

/* The inputs of the digital mixer are opened by their volumes */
static void ymu823_mixer_sync(struct ymu823 *priv)
{
	unsigned int inputs;
	bool on;

	mutex_lock(&priv->lock);

	regmap_read(priv->regmap, YMU823_SOFT_MIX_IN, &inputs);

	on = priv->mixer_on && (inputs & BIT(YMU823_SOFT_MIX_IN_PORT0));
	priv->vol_on[VOL_MIX_PORT0] = on ? 3 : 0;
	ymu823_volume_apply(priv, VOL_MIX_PORT0);

	on = priv->mixer_on && (inputs & BIT(YMU823_SOFT_MIX_IN_ADC));
	priv->vol_on[VOL_MIX_ADC] = on ? 3 : 0;
	ymu823_volume_apply(priv, VOL_MIX_ADC);

	mutex_unlock(&priv->lock);
}

static int ymu823_mixer_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);

	mutex_lock(&priv->lock);
	priv->mixer_on = event == SND_SOC_DAPM_POST_PMU;
	mutex_unlock(&priv->lock);

	ymu823_mixer_sync(priv);

	return 0;
}

static int ymu823_mixer_input_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_dapm(kcontrol);
	struct snd_soc_component *component = snd_soc_dapm_to_component(dapm);
	struct ymu823 *priv = snd_soc_component_get_drvdata(component);
	int ret;

	ret = snd_soc_dapm_put_volsw(kcontrol, ucontrol);
	if (ret > 0)
		ymu823_mixer_sync(priv);

	return ret;
}

static int ymu823_dac_enable_event(struct snd_soc_dapm_widget *w,
				   struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* Start the modulator with its noise shaper muted */
		ymu823_set(priv, YMU823_DAC_CTRL, YMU823_DAC_CTRL_SHAPER_MUTE);
		ymu823_set(priv, YMU823_DAC_CTRL, YMU823_DAC_CTRL_SHAPER_MUTE |
						  YMU823_DAC_CTRL_RUN);
		ymu823_set(priv, YMU823_DAC_CTRL, YMU823_DAC_CTRL_RUN);
		break;
	case SND_SOC_DAPM_POST_PMD:
		ymu823_wait_clear(priv, YMU823_BUSY_DAC_L,
				  YMU823_BUSY_DAC_TRIM);
		ymu823_wait_clear(priv, YMU823_BUSY_DAC_R,
				  YMU823_BUSY_DAC_TRIM);
		ymu823_set(priv, YMU823_DAC_CTRL, YMU823_DAC_CTRL_SHAPER_MUTE);
		break;
	}

	return 0;
}

static int ymu823_dac_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);
	u8 channel = BIT(w->shift - 3);
	bool on = event == SND_SOC_DAPM_POST_PMU;

	ymu823_volume_gate(priv, VOL_DAC_MAIN, channel, on);
	ymu823_volume_gate(priv, VOL_DAC_TRIM, channel, on);

	return 0;
}

static int ymu823_adc_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);
	u8 channel = BIT(w->shift - 6);
	bool start = false, stop = false;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		mutex_lock(&priv->lock);
		start = !priv->adc_running++;
		mutex_unlock(&priv->lock);

		if (start)
			regmap_set_bits(priv->regmap, YMU823_ADC_RUN,
					YMU823_ADC_RUN_START);

		ymu823_volume_gate(priv, VOL_ADC_ANA, channel, true);
		ymu823_volume_gate(priv, VOL_ADC_DIG, channel, true);
		ymu823_volume_gate(priv, VOL_ADC_POST, channel, true);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		ymu823_volume_gate(priv, VOL_ADC_POST, channel, false);
		ymu823_volume_gate(priv, VOL_ADC_DIG, channel, false);
		ymu823_volume_gate(priv, VOL_ADC_ANA, channel, false);

		mutex_lock(&priv->lock);
		stop = !--priv->adc_running;
		mutex_unlock(&priv->lock);

		if (stop) {
			regmap_clear_bits(priv->regmap, YMU823_ADC_RUN,
					  YMU823_ADC_RUN_START);
			ymu823_wait_clear(priv, YMU823_BUSY_ADC_L,
					  YMU823_BUSY_ADC);
			ymu823_wait_clear(priv, YMU823_BUSY_ADC_R,
					  YMU823_BUSY_ADC);
		}
		break;
	}

	return 0;
}

static int ymu823_mic_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	/* Let the input coupling capacitor charge */
	msleep(YMU823_MIC_SETTLE_MS);

	return 0;
}

static int ymu823_hp_event(struct snd_soc_dapm_widget *w,
			   struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);
	u8 channel = BIT(w->shift - 4);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		msleep(YMU823_HP_READY_MS);
		ymu823_volume_gate(priv, VOL_HP_GAIN, 1, true);
		ymu823_volume_gate(priv, VOL_HP, channel, true);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		ymu823_volume_gate(priv, VOL_HP, channel, false);
		mutex_lock(&priv->lock);
		if (!priv->vol_on[VOL_HP]) {
			priv->vol_on[VOL_HP_GAIN] = 0;
			ymu823_volume_apply(priv, VOL_HP_GAIN);
		}
		mutex_unlock(&priv->lock);
		break;
	}

	return 0;
}

/*
 * The speaker and earpiece amplifiers have two stages; the first one has to
 * settle before the second is switched on.  w->shift is the bit of the first
 * stage, the second stage is the next bit up.
 */
static void ymu823_two_stage_on(struct ymu823 *priv, unsigned int reg, u8 bit)
{
	regmap_clear_bits(priv->regmap, reg, BIT(bit));
	usleep_range(YMU823_STAGE_SETTLE_US, YMU823_STAGE_SETTLE_US + 50);
	regmap_clear_bits(priv->regmap, reg, BIT(bit + 1));
}

static int ymu823_spk_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);
	u8 channel = BIT(w->shift / 2);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		ymu823_two_stage_on(priv, YMU823_ANA_PD_OUT, w->shift);
		break;
	case SND_SOC_DAPM_POST_PMU:
		msleep(YMU823_SPK_READY_MS);
		ymu823_volume_gate(priv, VOL_SPK, channel, true);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		ymu823_volume_gate(priv, VOL_SPK, channel, false);
		break;
	case SND_SOC_DAPM_POST_PMD:
		regmap_set_bits(priv->regmap, YMU823_ANA_PD_OUT,
				0x3 << w->shift);
		break;
	}

	return 0;
}

static int ymu823_ear_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct ymu823 *priv = ymu823_from_widget(w);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		ymu823_two_stage_on(priv, YMU823_ANA_PD_OUT2, w->shift);
		break;
	case SND_SOC_DAPM_POST_PMU:
		ymu823_volume_gate(priv, VOL_EAR, 1, true);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		ymu823_volume_gate(priv, VOL_EAR, 1, false);
		break;
	case SND_SOC_DAPM_POST_PMD:
		regmap_set_bits(priv->regmap, YMU823_ANA_PD_OUT2,
				0x3 << w->shift);
		break;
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

static const struct snd_kcontrol_new ymu823_digital_mixer_controls[] = {
	SOC_SINGLE_EXT("Port 0 Switch", YMU823_SOFT_MIX_IN,
		       YMU823_SOFT_MIX_IN_PORT0, 1, 0,
		       snd_soc_dapm_get_volsw, ymu823_mixer_input_put),
	SOC_SINGLE_EXT("ADC Switch", YMU823_SOFT_MIX_IN,
		       YMU823_SOFT_MIX_IN_ADC, 1, 0,
		       snd_soc_dapm_get_volsw, ymu823_mixer_input_put),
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
	SND_SOC_DAPM_SUPPLY_S("Clock", 0, SND_SOC_NOPM, 0, 0,
			      ymu823_clock_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("Port 0", 1, SND_SOC_NOPM, 0, 0,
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
	SND_SOC_DAPM_REGULATOR_SUPPLY("MICBIAS1", 0, 0),
	SND_SOC_DAPM_REGULATOR_SUPPLY("MICBIAS2", 0, 0),
	SND_SOC_DAPM_REGULATOR_SUPPLY("MICBIAS3", 0, 0),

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
			   ymu823_dac_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_DAC_E("DAC Right", NULL, YMU823_ANA_PD_CONV, 4, 1,
			   ymu823_dac_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_ADC_E("ADC Left", NULL, YMU823_ANA_PD_OUT, 6, 1,
			   ymu823_adc_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_ADC_E("ADC Right", NULL, YMU823_ANA_PD_OUT, 7, 1,
			   ymu823_adc_event,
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
			       NULL, 0, ymu823_hp_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUT_DRV_E("Headphone Right Amp", YMU823_ANA_PD_OUT, 5, 1,
			       NULL, 0, ymu823_hp_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUT_DRV_E("Speaker Left Amp", SND_SOC_NOPM, 0, 0,
			       NULL, 0, ymu823_spk_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			       SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUT_DRV_E("Speaker Right Amp", SND_SOC_NOPM, 2, 0,
			       NULL, 0, ymu823_spk_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			       SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUT_DRV_E("Earpiece Amp", SND_SOC_NOPM, 4, 0,
			       NULL, 0, ymu823_ear_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			       SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
};

static const struct snd_soc_dapm_route ymu823_dapm_routes[] = {
	/* Supplies */
	{ "Port 0 RX", NULL, "Clock" },
	{ "Port 0 RX", NULL, "Port 0" },
	{ "Port 0 TX", NULL, "Clock" },
	{ "Port 0 TX", NULL, "Port 0" },
	{ "DAC Left", NULL, "Clock" },
	{ "DAC Left", NULL, "VREF" },
	{ "DAC Left", NULL, "DAC Enable" },
	{ "DAC Right", NULL, "Clock" },
	{ "DAC Right", NULL, "VREF" },
	{ "DAC Right", NULL, "DAC Enable" },
	{ "ADC Left", NULL, "Clock" },
	{ "ADC Left", NULL, "VREF" },
	{ "ADC Left", NULL, "ADC Interface" },
	{ "ADC Right", NULL, "Clock" },
	{ "ADC Right", NULL, "VREF" },
	{ "ADC Right", NULL, "ADC Interface" },
	{ "Mic 1 Amp", NULL, "VREF" },
	{ "Mic 1 Amp", NULL, "MICBIAS1" },
	{ "Mic 2 Amp", NULL, "VREF" },
	{ "Mic 2 Amp", NULL, "MICBIAS2" },
	{ "Mic 3 Amp", NULL, "VREF" },
	{ "Mic 3 Amp", NULL, "MICBIAS3" },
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

static int ymu823_hw_params(struct snd_pcm_substream *substream,
			    struct snd_pcm_hw_params *params,
			    struct snd_soc_dai *dai)
{
	struct ymu823 *priv = snd_soc_component_get_drvdata(dai->component);
	unsigned int rate = params_rate(params);
	unsigned int ratio = priv->bclk_ratio;
	unsigned int rate_code, ratio_code, width_code, word;
	unsigned int old_rate, old_format, run = 0;
	u8 format, rate_reg;

	switch (rate) {
	case 48000:
		rate_code = 0;
		break;
	case 44100:
		rate_code = 1;
		break;
	case 32000:
		rate_code = 2;
		break;
	case 24000:
		rate_code = 4;
		break;
	case 22050:
		rate_code = 5;
		break;
	case 16000:
		rate_code = 6;
		break;
	case 12000:
		rate_code = 8;
		break;
	case 11025:
		rate_code = 9;
		break;
	case 8000:
		rate_code = 10;
		break;
	default:
		return -EINVAL;
	}

	switch (params_width(params)) {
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

	if (!ratio)
		ratio = params_width(params) == 16 ? 32 : 48;
	if (ratio < 2 * params_width(params))
		return -EINVAL;

	switch (ratio) {
	case 64:
		ratio_code = 0;
		break;
	case 48:
		ratio_code = 1;
		break;
	default:
		ratio_code = 2;
		break;
	}

	/* Both directions share the alignment and word length settings */
	format = (priv->align << 2) | width_code;
	format |= format << 4;
	rate_reg = (ratio_code << 4) | rate_code;

	/*
	 * The port may still be running from a stream that has just been
	 * closed.  It only picks up a new rate or format when it is
	 * restarted.
	 */
	mutex_lock(&priv->lock);
	regmap_read(priv->regmap, YMU823_PORT0_RATE, &old_rate);
	regmap_read(priv->regmap, YMU823_PORT0_FORMAT, &old_format);
	if (old_rate != rate_reg || old_format != format) {
		regmap_read(priv->regmap, YMU823_PORT0_RUN, &run);
		if (run)
			ymu823_set(priv, YMU823_PORT0_RUN, 0);
	}

	ymu823_set(priv, YMU823_PORT0_MODE, 0);
	ymu823_set(priv, YMU823_PORT0_RATE, rate_reg);
	regmap_update_bits(priv->regmap, YMU823_PORT0_RATIO_CTRL,
			   YMU823_PORT0_RATIO_MANUAL,
			   priv->clock_provider ? 0 :
			   YMU823_PORT0_RATIO_MANUAL);
	regmap_update_bits(priv->regmap, YMU823_BCLK_INVERT, BIT(0),
			   priv->bclk_invert ? BIT(0) : 0);
	ymu823_set(priv, YMU823_PORT0_FORMAT, format);

	/*
	 * The port resamples to and from the internal 48 kHz rate.  The
	 * ratio words are 32768 * fs / 48000 towards the chip and
	 * 4096 * 48000 / fs out of it.
	 */
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		word = DIV_ROUND_CLOSEST(32768 * rate, 48000);
		ymu823_set(priv, YMU823_PORT0_RX_RATIO_H, word >> 8);
		ymu823_set(priv, YMU823_PORT0_RX_RATIO_L, word & 0xff);
		/* Mono: feed both channels from the first slot */
		ymu823_set(priv, YMU823_PORT0_RX_CHANNELS,
			   params_channels(params) == 1 ? 0x00 : 0x10);
	} else {
		word = DIV_ROUND_CLOSEST(4096 * 48000, rate);
		ymu823_set(priv, YMU823_PORT0_TX_RATIO_H, word >> 8);
		ymu823_set(priv, YMU823_PORT0_TX_RATIO_L, word & 0xff);
		ymu823_set(priv, YMU823_PORT0_TX_SLOTS, 0x10);
	}

	if (run)
		ymu823_set(priv, YMU823_PORT0_RUN, run);
	mutex_unlock(&priv->lock);

	return 0;
}

static const struct snd_soc_dai_ops ymu823_dai_ops = {
	.set_fmt = ymu823_set_fmt,
	.set_bclk_ratio = ymu823_set_bclk_ratio,
	.hw_params = ymu823_hw_params,
};

#define YMU823_RATES	(SNDRV_PCM_RATE_8000_48000)
#define YMU823_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S20_3LE | \
			 SNDRV_PCM_FMTBIT_S24_3LE)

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

static void ymu823_load_reset_values(struct ymu823 *priv)
{
	unsigned int i;

	mutex_lock(&priv->io_lock);

	/* The soft bank holds user settings and survives a chip reset */
	memset(priv->shadow, 0,
	       YMU823_BANK_SOFT * sizeof(priv->shadow[0]));
	for (i = 0; i < YMU823_NUM_BANKS; i++)
		bitmap_zero(priv->dirty[i], YMU823_BANK_SIZE);

	for (i = 0; i < ARRAY_SIZE(ymu823_reset_values); i++) {
		unsigned int reg = ymu823_reset_values[i].reg;

		priv->shadow[YMU823_REG_BANK(reg)][YMU823_REG_IDX(reg)] =
			ymu823_reset_values[i].val;
	}

	priv->digital_on = false;
	priv->vref_on = false;

	mutex_unlock(&priv->io_lock);
}

/*
 * Reset the chip and program the settings that never change: pads, PLL and
 * the static analogue configuration.  Everything is powered down again at
 * the end.
 */
static int ymu823_hw_init(struct ymu823 *priv)
{
	int ret;

	ymu823_load_reset_values(priv);

	ret = regmap_write(priv->regmap, YMU823_SOFT_RESET, 1);
	if (ret)
		return ret;
	regmap_write(priv->regmap, YMU823_SOFT_RESET, 0);
	regmap_write(priv->regmap, YMU823_ANA_RESET, 1);
	regmap_write(priv->regmap, YMU823_ANA_RESET, 0);

	/*
	 * Unused data outputs drive low, unused clock pins float.  All
	 * inputs stay masked until a port is started.
	 */
	ymu823_set(priv, YMU823_DATA_PAD_12, 0x99);
	ymu823_set(priv, YMU823_DATA_PAD_0,
		   YMU823_DATA_PAD_IN_MASK | YMU823_DATA_PAD_OUT_EN);
	ymu823_set(priv, YMU823_CLOCK_PAD_12, 0xaa);
	ymu823_set(priv, YMU823_CLOCK_PAD_0,
		   YMU823_CLOCK_PAD_BCLK_MASK | YMU823_CLOCK_PAD_LRCK_MASK |
		   YMU823_CLOCK_PAD_PCM_HIZ);

	ymu823_set(priv, YMU823_PLL0_DIV_R, priv->pll->div_r);
	ymu823_set(priv, YMU823_PLL0_DIV_F, priv->pll->div_f);
	ymu823_set(priv, YMU823_PLL1_DIV_R, priv->pll->div_r);
	ymu823_set(priv, YMU823_PLL1_DIV_F, priv->pll->div_f);

	ret = ymu823_clock_on(priv);
	if (ret)
		return ret;

	/* Limiter gain +12 dB (compensated in the volume codes), no limit */
	ymu823_set(priv, YMU823_DAC_LIMITER, 0x20);
	/* Single-ended stereo lines, differential microphones */
	ymu823_set(priv, YMU823_ANA_LINE_MODE, 0);
	ymu823_set(priv, YMU823_SPK_MODE, 0);
	ymu823_set(priv, YMU823_MIC12_GAIN, 0);
	ymu823_set(priv, YMU823_MIC3_GAIN, 0);
	ymu823_set(priv, YMU823_PUMP_MODE, 1);
	ymu823_set(priv, YMU823_ANA_LEVEL, 0x24);

	/* Take the outputs out of automatic power management */
	ymu823_vref_on(priv);
	ymu823_set(priv, YMU823_ANA_MANUAL_PM, YMU823_ANA_MANUAL_PM_ALL);

	ymu823_vref_off(priv);
	ymu823_clock_off(priv);

	return 0;
}

static int ymu823_component_probe(struct snd_soc_component *component)
{
	struct ymu823 *priv = snd_soc_component_get_drvdata(component);
	unsigned int i;

	for (i = 0; i < VOL_COUNT; i++) {
		priv->vol_user[i][0] = ymu823_volumes[i].def;
		priv->vol_user[i][1] = ymu823_volumes[i].def;
	}

	return ymu823_hw_init(priv);
}

static int ymu823_component_resume(struct snd_soc_component *component)
{
	struct ymu823 *priv = snd_soc_component_get_drvdata(component);
	u8 (*saved)[YMU823_BANK_SIZE];
	unsigned int bank, idx;
	int ret;

	/* Everything is powered down at this point; only settings remain */
	saved = kmemdup(priv->shadow, sizeof(priv->shadow), GFP_KERNEL);
	if (!saved)
		return -ENOMEM;

	ret = ymu823_hw_init(priv);
	if (ret)
		goto out;

	for (bank = YMU823_BANK_BASE; bank < YMU823_BANK_SOFT; bank++) {
		for (idx = 0; idx < ymu823_bank_size[bank]; idx++) {
			unsigned int reg = YMU823_REG(bank, idx);

			if (ymu823_status_reg(reg) ||
			    saved[bank][idx] == priv->shadow[bank][idx])
				continue;

			regmap_write(priv->regmap, reg, saved[bank][idx]);
		}
	}

out:
	kfree(saved);

	return ret;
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
	unsigned long rate;
	unsigned int i;
	int id;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->i2c = i2c;
	priv->align = 1;
	mutex_init(&priv->io_lock);
	mutex_init(&priv->lock);
	i2c_set_clientdata(i2c, priv);

	priv->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->mclk))
		return dev_err_probe(dev, PTR_ERR(priv->mclk),
				     "failed to get the master clock\n");

	rate = clk_get_rate(priv->mclk);
	for (i = 0; i < ARRAY_SIZE(ymu823_pll_settings); i++) {
		if (ymu823_pll_settings[i].rate == rate)
			priv->pll = &ymu823_pll_settings[i];
	}
	if (!priv->pll)
		return dev_err_probe(dev, -EINVAL,
				     "unsupported master clock rate %lu\n",
				     rate);

	id = i2c_smbus_read_byte_data(i2c, YMU823_REG_IDX(YMU823_DEVICE_ID) << 1);
	if (id < 0)
		return dev_err_probe(dev, id, "failed to read the device ID\n");
	if (id != YMU823_DEVICE_ID_AB)
		return dev_err_probe(dev, -ENODEV,
				     "unsupported device ID %#x\n", id);

	priv->regmap = devm_regmap_init(dev, NULL, priv,
					&ymu823_regmap_config);
	if (IS_ERR(priv->regmap))
		return PTR_ERR(priv->regmap);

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
