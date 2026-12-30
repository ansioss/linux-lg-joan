// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESS Technology ES9218P "Sabre" headphone DAC/amplifier
 *
 * Found on the LG V30 (msm8998, joan) as the "Quad DAC", sitting on BLSP1 QUP1
 * at I2C 0x48, downstream of the WCD9340 codec on the headphone path, clocked
 * by a dedicated local 45.1584 MHz (1024 * 44.1 kHz) audio crystal oscillator.
 *
 * ASoC component driver written for mainline Linux, with register sequences
 * and per-channel THD tables derived from LG's GPL-2.0 downstream es9218p.c:
 *  - True HiFi1 (1.0 Vrms, Reg #32 = 0x02, Reg #47 = 0x78) and HiFi2
 *    (2.0 Vrms, Reg #32 = 0x03, Reg #47 = 0x7f with SHTINB power-switch staging)
 *  - Automatic headphone impedance gain & per-channel C2/C3 THD compensation
 *    via ASoC jack notification + WCD934x MBHC impedance controls (< 60 Ohm
 *    Low-Z IEM @ -14 dB AVC, 60..799 Ohm High-Z 2.0 Vrms @ 0 dB AVC, >= 800 Ohm
 *    Aux Line-Out @ -6 dB AVC), with manual ALSA mixer override
 *  - All 8 native ESS oversampling digital filters, analog volume attenuator
 *    (0..-24 dB in 1 dB steps), automatic vs full 45.1584 MHz (M/1) clock gear,
 *    and PCM playback up to 384 kHz / 32-bit I2S frames
 *  - ESS corner-sample double RESETb + soft-reset hardening and pop-free
 *    JOAN Low-Power-Bypass transitions
 *
 * Copyright (C) 2026 Lance <Gero3977@gmail.com>
 * Copyright (C) 2026 AnsiOSS <ansioss@posteo.de>
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <sound/control.h>
#include <sound/jack.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define ES9218P_SYSTEM_REG		0x00
#define ES9218P_SOFT_RESET		BIT(0)

#define ES9218P_INPUT_SELECT		0x01
#define ES9218P_AUTOMUTE_CONFIG		0x02
#define ES9218P_ANALOG_VOL_CTRL		0x03
#define ES9218P_AUTOMUTE_TIME		0x04
#define ES9218P_AUTOMUTE_LEVEL		0x05
#define ES9218P_DOP_VOL_RAMP_RATE	0x06
#define ES9218P_FILTER_BAND_SYSTEM_MUTE	0x07
#define ES9218P_GPIO1_2_CONFIG		0x08
#define ES9218P_MASTERMODE_SYNC_CONFIG	0x0a
#define ES9218P_OVERCURRENT_PROTECT	0x0b
#define ES9218P_DPLL_BANDWIDTH		0x0c
#define ES9218P_THD_COMP_MONO_MODE	0x0d
#define ES9218P_SOFT_START_CONFIG	0x0e
#define ES9218P_VOL1_CTRL		0x0f
#define ES9218P_VOL2_CTRL		0x10
#define ES9218P_MASTERTRIM_4		0x11
#define ES9218P_MASTERTRIM_3		0x12
#define ES9218P_MASTERTRIM_2		0x13
#define ES9218P_MASTERTRIM_1		0x14
#define ES9218P_GPIO_INPUT_SEL		0x15
#define ES9218P_THD_C2_L_LSB		0x16	/* register 22 */
#define ES9218P_THD_C2_L_MSB		0x17	/* register 23 */
#define ES9218P_THD_C3_L_LSB		0x18	/* register 24 */
#define ES9218P_THD_C3_L_MSB		0x19	/* register 25 */
#define ES9218P_CP_SS_DELAY		0x1a	/* register 26: charge pump soft-start */
#define ES9218P_GEN_CONFIG		0x1b	/* register 27: general config (0xc4) */
#define ES9218P_AUTO_CLK_GEAR		0x1d	/* register 29: 0x00 = M/1, 0x06 = auto M/4 */
#define ES9218P_CP_CLOCK_2		0x1e	/* register 30 */
#define ES9218P_CP_CLOCK_1		0x1f	/* register 31 */
#define ES9218P_AMP_CONFIG		0x20	/* register 32 */
#define ES9218P_AMP_MODE_CORE_ON	0x00
#define ES9218P_AMP_MODE_HIFI1		0x02
#define ES9218P_AMP_MODE_HIFI2		0x03

#define ES9218P_FIR_CONFIG		0x2c	/* register 44 */
#define ES9218P_FIR_CUSTOM_EN		BIT(0)

/*
 * Analog output & charge-pump override block (registers 45..48).
 */
#define ES9218P_ANALOG_OVERRIDE		0x2d	/* register 45 */
#define ES9218P_APDB			BIT(2)
#define ES9218P_CPH_WEAK		BIT(3)
#define ES9218P_CPH_STRONG		BIT(4)
#define ES9218P_ENHPA			BIT(5)
#define ES9218P_AREG_PDB		BIT(6)

#define ES9218P_DIGITAL_OVERRIDE	0x2e	/* register 46 */
#define ES9218P_SHTINB			BIT(0)	/* release amp input shunt */
#define ES9218P_SHTOUTB			BIT(1)	/* release amp output shunt */
#define ES9218P_SEL1V			BIT(2)	/* external LDO */
#define ES9218P_OVERRIDE_EN		BIT(7)

#define ES9218P_CP_OVERRIDE		0x2f	/* register 47 */
#define ES9218P_SEL3V3_CPH		BIT(0)	/* HiFi2 3.3 V CPH rail select */
#define ES9218P_ENSM_PS			BIT(1)	/* HiFi2 strong power switch */
#define ES9218P_SEL3V3_PS		BIT(2)	/* HiFi2 3.3 V power switch */
#define ES9218P_CPL_WEAK		BIT(3)
#define ES9218P_CPL_STRONG		BIT(4)
#define ES9218P_ENAUX_OE		BIT(5)
#define ES9218P_ENCP_OE			BIT(6)

#define ES9218P_HPA_CTRL		0x30	/* register 48 */
#define ES9218P_STATE3_CTRL_SEL		0x07	/* min FSM delay + separate L/R THD */
#define ES9218P_HPAHIQ			BIT(3)
#define ES9218P_ENHPA_OUT		BIT(6)

#define ES9218P_THD_C2_R_LSB		0x35	/* register 53 */
#define ES9218P_THD_C2_R_MSB		0x36	/* register 54 */
#define ES9218P_THD_C3_R_LSB		0x37	/* register 55 */
#define ES9218P_THD_C3_R_MSB		0x38	/* register 56 */

/* ATC (analog volume) floor used while the output stage is brought up/down. */
#define ES9218P_ATC_MIN			0x18
#define ES9218P_AVC_0DB			0x40	/* 0 dB (2.0 Vrms in HiFi2, 1.0 Vrms in HiFi1) */
#define ES9218P_AVC_NEG6DB		0x46	/* -6 dB (Aux line-out default) */
#define ES9218P_AVC_NEG14DB		0x4e	/* -14 dB (sensitive low-Z IEM default) */
#define ES9218P_AVC_RESET_NEG24DB	0x58	/* -24 dB hardware reset default */
#define ES9218P_AVC_MAX_ATTEN_STEPS	24	/* 0x40 .. 0x58 (0 dB .. -24 dB) */
#define ES9218P_VOL_RESET_NEG40DB	0x50	/* -40 dB hardware reset default */

#define ES9218P_DPLL_BW_SHIFT		4
#define ES9218P_DPLL_BW_LOW_NIB		0x0a
/*
 * Low-jitter DPLL loop bandwidth (2 -> Reg #12 = 0x2a): on MSM8998, LPASS
 * derives 44.1 kHz 64*fs BCLK (2.8224 MHz) from the 19.2 MHz SoC XO via a
 * fractional M/N:D divider (1000/147), which induces ~61 ppm dpll_num
 * tracking jitter at LG's wide bandwidth 8 (0x8a). Bandwidth 2 attenuates
 * incoming SoC clock jitter 64x (< 1 ppm) against JOAN's local 45.1584 MHz
 * audio crystal while locking reliably across 44.1..384 kHz.
 */
#define ES9218P_DPLL_BW_DEFAULT		2	/* 0x2a */
#define ES9218P_MASTER_TRIM_STEPS	40	/* -20.0 .. 0.0 dB in 0.5 dB steps */
#define ES9218P_MAX_VALID_OHMS		100000U

/* Read-only status registers, ESS ES9218P Datasheet pp. 86-88. */
#define ES9218P_CHIP_ID			0x40	/* register 64 */
#define ES9218P_LOCK_STATUS		BIT(0)
#define ES9218P_GPIO_READBACK		0x41	/* register 65 */
#define ES9218P_CLK_GEAR_RB_MASK	GENMASK(3, 2)
#define ES9218P_DPLL_NUM		0x42	/* registers 66..69, LSB first */
#define ES9218P_XO_HZ			45158400U
#define ES9218P_MAX_REGISTER		0x45

/* ES9218P_INPUT_SELECT */
#define ES9218P_SERIAL_LEN_16		0x00
#define ES9218P_SERIAL_LEN_32		0x80

/* ES9218P_FILTER_BAND_SYSTEM_MUTE */
#define ES9218P_SYSTEM_MUTE		BIT(0)
#define ES9218P_384K_BW_EN		BIT(3)
#define ES9218P_FILTER_SHAPE_SHIFT	5
#define ES9218P_FILTER_SHAPE_MASK	GENMASK(7, 5)

/*
 * Ignore transient 3.5mm contact micro-bounces (< 1.5 s) while moving the
 * device during active playback: when dac_on is true, ES9218P's analog bypass
 * switch is open so WCD934x MBHC reads its isolated ~17 kOhm / floating input
 * rather than the headphone load. Preserve the verified tier across brief
 * contact chatter.
 */
#define ES9218P_UNPLUG_HOLD_MS		1500LL
#define ES9218P_HIGH_Z_MIN_OHMS		60U
#define ES9218P_AUX_MIN_OHMS		800U

enum es9218p_mode {
	ES9218P_MODE_HIFI = 0,
	ES9218P_MODE_LOWFI,
	ES9218P_MODE_LPB,
	ES9218P_MODE_STANDBY,
};

enum es9218p_gain_profile {
	ES9218P_GAIN_AUTO = 0,
	ES9218P_GAIN_LOW_1VRMS,
	ES9218P_GAIN_HIGH_2VRMS,
	ES9218P_GAIN_AUX,
};

enum es9218p_hw_tier {
	ES9218P_TIER_NORMAL = 0,	/* HiFi1 1.0 Vrms, -14 dB AVC */
	ES9218P_TIER_ADVANCED,		/* HiFi2 2.0 Vrms,   0 dB AVC */
	ES9218P_TIER_AUX,		/* HiFi1 1.0 Vrms,  -6 dB AVC */
};

enum es9218p_clk_gear {
	ES9218P_CLK_GEAR_AUTO = 0,
	ES9218P_CLK_GEAR_FULL_M1,
};

struct es9218p_priv {
	struct regmap *regmap;
	struct snd_soc_component *component;
	struct snd_soc_jack *jack;
	struct notifier_block jack_nb;
	struct mutex lock; /* serializes power transitions, jack events and mixer writes */
	bool internal_ldo;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *power_gpio;
	struct gpio_desc *hph_sw_gpio;
	unsigned int mode;
	unsigned int gain_profile;
	enum es9218p_hw_tier active_tier;
	unsigned int avc_atten_db;	/* 0 .. 24 dB -> reg 0x40 .. 0x58 */
	unsigned int filter_shape;	/* 0 .. 7 -> reg 0x07 bits [7:5] */
	bool filter_headroom;		/* LG's per-filter master trim */
	unsigned int clk_gear;		/* Auto (0x06) vs Full 45.1584 MHz M/1 (0x00) */
	unsigned int dpll_bw;		/* 1 .. 15 -> reg 0x0c bits [7:4] */
	unsigned int master_trim_idx;	/* 0 .. 40 (-20.0 .. 0.0 dB) -> regs 17..20 */
	unsigned int sample_rate;
	unsigned int word_len;
	u32 detected_ohms;
	u32 last_valid_ohms;
	ktime_t last_unplug_kt;
	bool hpa_hiq;
	bool user_muted;
	bool stream_muted;
	bool jack_inserted;
	bool dac_on;
};

/*
 * Per-channel C2/C3 harmonic distortion (THD) compensation tables calibrated
 * by LG/ESS specifically for the LG V30 (joan / H930) PCB output stage.
 */
struct es9218p_thd_cfg {
	u8 left[4];	/* regs 22..25 */
	u8 right[4];	/* regs 53..56 */
};

static const struct es9218p_thd_cfg es9218p_thd_tables[] = {
	[ES9218P_TIER_NORMAL] = {
		.left	= { 0x18, 0x00, 0x90, 0xfc },
		.right	= { 0x28, 0x00, 0x90, 0xfc },
	},
	[ES9218P_TIER_ADVANCED] = {
		.left	= { 0x1c, 0x02, 0x46, 0x00 },
		.right	= { 0xea, 0x01, 0x64, 0x00 },
	},
	[ES9218P_TIER_AUX] = {
		.left	= { 0x18, 0x01, 0x11, 0xfe },
		.right	= { 0x18, 0x01, 0x11, 0xfe },
	},
};

static const unsigned int es9218p_tier_default_atten_db[] = {
	[ES9218P_TIER_NORMAL]	= 14,	/* -14 dB (0x4e) */
	[ES9218P_TIER_ADVANCED]	= 0,	/*   0 dB (0x40) */
	[ES9218P_TIER_AUX]	= 6,	/*  -6 dB (0x46) */
};

/*
 * Hardware reset register values per ESS ES9218P Datasheet v2.0 (pp. 41-56).
 * Keeping exact silicon reset defaults here ensures regcache_sync() never skips
 * writing 0 dB (0x00) to VOL1/VOL2 (reset 0x50 = -40 dB) or target AVC to #03
 * (reset 0x58 = -24 dB) after a RESETb wakeup from Low Power Bypass.
 */
static const struct reg_default es9218p_reg_defaults[] = {
	{ ES9218P_SYSTEM_REG,			0x00 },
	{ ES9218P_INPUT_SELECT,			0x8c },
	{ ES9218P_ANALOG_VOL_CTRL,		ES9218P_AVC_RESET_NEG24DB },
	{ ES9218P_FILTER_BAND_SYSTEM_MUTE,	0x80 },
	{ ES9218P_DPLL_BANDWIDTH,		0x5a },
	{ ES9218P_VOL1_CTRL,			ES9218P_VOL_RESET_NEG40DB },
	{ ES9218P_VOL2_CTRL,			ES9218P_VOL_RESET_NEG40DB },
	{ ES9218P_MASTERTRIM_4,			0xff },
	{ ES9218P_MASTERTRIM_3,			0xff },
	{ ES9218P_MASTERTRIM_2,			0xff },
	{ ES9218P_MASTERTRIM_1,			0x7f },
	{ ES9218P_FIR_CONFIG,			0x00 },
};

/* 32-bit signed Q31 Master Trim table: -20.0 dB .. 0.0 dB in 0.5 dB steps. */
static const u32 es9218p_master_trim_tbl[ES9218P_MASTER_TRIM_STEPS + 1] = {
	0x0ccccccd, 0x0d8ef66d, 0x0e5ca14c, 0x0f367bed, 0x101d3f2d,
	0x1111aeda, 0x12149a5f, 0x1326dd70, 0x144960c5, 0x157d1ae1,
	0x16c310e3, 0x181c5761, 0x198a1357, 0x1b0d7b1b, 0x1ca7d767,
	0x1e5a8471, 0x2026f30f, 0x220ea9f3, 0x241346f5, 0x26368073,
	0x287a26c4, 0x2ae025c2, 0x2d6a866f, 0x301b70a7, 0x32f52cfe,
	0x35fa26a9, 0x392ced8d, 0x3c90386f, 0x4026e73c, 0x43f4057e,
	0x47faccef, 0x4c3ea838, 0x50c335d3, 0x558c4b21, 0x5a9df7aa,
	0x5ffc888f, 0x65ac8c2e, 0x6bb2d603, 0x721482bf, 0x78d6fc9d,
	0x7fffffff,
};

static bool es9218p_volatile_reg(struct device *dev, unsigned int reg)
{
	return reg >= ES9218P_CHIP_ID;
}

static const struct regmap_config es9218p_regmap_config = {
	.reg_bits		= 8,
	.val_bits		= 8,
	.max_register		= ES9218P_MAX_REGISTER,
	.reg_defaults		= es9218p_reg_defaults,
	.num_reg_defaults	= ARRAY_SIZE(es9218p_reg_defaults),
	.volatile_reg		= es9218p_volatile_reg,
	.cache_type		= REGCACHE_MAPLE,
};

static const DECLARE_TLV_DB_SCALE(es9218p_vol_tlv, -12750, 50, 1);
static const DECLARE_TLV_DB_SCALE(es9218p_avc_tlv, -2400, 100, 0);
static const DECLARE_TLV_DB_SCALE(es9218p_trim_tlv, -2000, 50, 0);

static const char * const es9218p_mode_text[] = {
	"HiFi", "LowFi", "Low Power Bypass", "Standby",
};

static SOC_ENUM_SINGLE_EXT_DECL(es9218p_mode_enum, es9218p_mode_text);

static const char * const es9218p_gain_text[] = {
	"Auto",
	"Low Impedance (1Vrms)",
	"High Impedance (2Vrms)",
	"Aux Line-Out",
};

static SOC_ENUM_SINGLE_EXT_DECL(es9218p_gain_enum, es9218p_gain_text);

static const char * const es9218p_filter_text[] = {
	"Linear Phase Fast Roll-Off",
	"Linear Phase Slow Roll-Off",
	"Minimum Phase Fast Roll-Off",
	"Minimum Phase Slow Roll-Off",
	"Apodizing Fast Roll-Off 1",
	"Apodizing Fast Roll-Off 2",
	"Hybrid Fast Roll-Off",
	"Brick Wall",
};

static SOC_ENUM_SINGLE_EXT_DECL(es9218p_filter_enum, es9218p_filter_text);

static const char * const es9218p_clk_gear_text[] = {
	"Auto",
	"Full 45.1584 MHz (M/1)",
};

static SOC_ENUM_SINGLE_EXT_DECL(es9218p_clk_gear_enum, es9218p_clk_gear_text);

/* { reset gpiod value (active-low), hph-sw/GPIO2 gpiod value } per mode. */
static const u8 es9218p_mode_pins[][2] = {
	[ES9218P_MODE_HIFI]	= { 0, 0 },
	[ES9218P_MODE_LOWFI]	= { 0, 1 },
	[ES9218P_MODE_LPB]	= { 1, 1 },
	[ES9218P_MODE_STANDBY]	= { 1, 0 },
};

static int es9218p_restore_after_reset(struct es9218p_priv *es9218p);
static int es9218p_amp_power_down(struct es9218p_priv *es9218p);

static int es9218p_sync_mute_locked(struct es9218p_priv *es9218p)
{
	unsigned int mute_bit = (es9218p->user_muted || es9218p->stream_muted) ?
				ES9218P_SYSTEM_MUTE : 0;

	return regmap_update_bits(es9218p->regmap,
				  ES9218P_FILTER_BAND_SYSTEM_MUTE,
				  ES9218P_SYSTEM_MUTE, mute_bit);
}

static unsigned int es9218p_mute_ramp_ms(const struct es9218p_priv *es9218p)
{
	/* Reg #06 volume_rate (4 at 48 kHz, else 3): 2^rate * fs / 512 dB/s. */
	unsigned int rate = es9218p->sample_rate == 48000 ? 4 : 3;
	unsigned int db_per_s = ((1U << rate) * es9218p->sample_rate) / 512;

	/* Time to fall 60 dB, bounded so a control write stays responsive. */
	return clamp(DIV_ROUND_UP(60000U, max(db_per_s, 1U)), 5U, 200U);
}

/* Mute a running, audible output and let the volume ramp finish. */
static void es9218p_soft_mute_wait(struct es9218p_priv *es9218p)
{
	if (!es9218p->dac_on || es9218p->user_muted || es9218p->stream_muted)
		return;

	regmap_update_bits(es9218p->regmap, ES9218P_FILTER_BAND_SYSTEM_MUTE,
			   ES9218P_SYSTEM_MUTE, ES9218P_SYSTEM_MUTE);
	msleep(es9218p_mute_ramp_ms(es9218p));
}

/*
 * LG's mute_work_function() pairs each filter with a master trim: "Short"
 * (Apodizing Fast 2, shape 5) 0 dB, "Sharp" (Linear Phase Fast, shape 0) -2 dB,
 * everything else -1 dB.  Returned in 0.5 dB steps below the user's trim.
 */
static unsigned int es9218p_filter_trim_steps(const struct es9218p_priv *es9218p)
{
	if (!es9218p->filter_headroom)
		return 0;

	switch (es9218p->filter_shape) {
	case 5:
		return 0;
	case 0:
		return 4;
	default:
		return 2;
	}
}

static int es9218p_write_master_trim(struct es9218p_priv *es9218p)
{
	unsigned int steps = es9218p_filter_trim_steps(es9218p);
	unsigned int idx = es9218p->master_trim_idx > steps ?
			   es9218p->master_trim_idx - steps : 0;
	u32 trim = es9218p_master_trim_tbl[idx];
	const struct reg_sequence seq[] = {
		{ ES9218P_MASTERTRIM_4, trim & 0xff },
		{ ES9218P_MASTERTRIM_3, (trim >> 8) & 0xff },
		{ ES9218P_MASTERTRIM_2, (trim >> 16) & 0xff },
		{ ES9218P_MASTERTRIM_1, (trim >> 24) & 0x7f },
	};

	return regmap_multi_reg_write(es9218p->regmap, seq, ARRAY_SIZE(seq));
}

static enum es9218p_hw_tier es9218p_resolve_tier(const struct es9218p_priv *es9218p)
{
	switch (es9218p->gain_profile) {
	case ES9218P_GAIN_LOW_1VRMS:
		return ES9218P_TIER_NORMAL;
	case ES9218P_GAIN_HIGH_2VRMS:
		return ES9218P_TIER_ADVANCED;
	case ES9218P_GAIN_AUX:
		return ES9218P_TIER_AUX;
	case ES9218P_GAIN_AUTO:
	default:
		if (es9218p->detected_ohms >= ES9218P_AUX_MIN_OHMS)
			return ES9218P_TIER_AUX;
		if (es9218p->detected_ohms >= ES9218P_HIGH_Z_MIN_OHMS)
			return ES9218P_TIER_ADVANCED;
		return ES9218P_TIER_NORMAL;
	}
}

static int es9218p_write_thd(struct es9218p_priv *es9218p,
			     enum es9218p_hw_tier tier)
{
	const struct es9218p_thd_cfg *thd = &es9218p_thd_tables[tier];
	const struct reg_sequence seq[] = {
		{ ES9218P_THD_C2_L_LSB, thd->left[0] },
		{ ES9218P_THD_C2_L_MSB, thd->left[1] },
		{ ES9218P_THD_C3_L_LSB, thd->left[2] },
		{ ES9218P_THD_C3_L_MSB, thd->left[3] },
		{ ES9218P_THD_C2_R_LSB, thd->right[0] },
		{ ES9218P_THD_C2_R_MSB, thd->right[1] },
		{ ES9218P_THD_C3_R_LSB, thd->right[2] },
		{ ES9218P_THD_C3_R_MSB, thd->right[3] },
	};

	return regmap_multi_reg_write(es9218p->regmap, seq, ARRAY_SIZE(seq));
}

static int es9218p_apply_filter(struct es9218p_priv *es9218p)
{
	struct regmap *rm = es9218p->regmap;
	bool hi_rate = es9218p->sample_rate > 192000;
	unsigned int shape = es9218p->filter_shape;
	int ret;

	ret = regmap_write(rm, ES9218P_FIR_CONFIG, 0x00);
	if (ret)
		return ret;

	return regmap_update_bits(rm, ES9218P_FILTER_BAND_SYSTEM_MUTE,
				  ES9218P_FILTER_SHAPE_MASK | ES9218P_384K_BW_EN,
				  (shape << ES9218P_FILTER_SHAPE_SHIFT) |
				  (hi_rate ? ES9218P_384K_BW_EN : 0));
}

static int es9218p_apply_stream_params(struct es9218p_priv *es9218p)
{
	struct regmap *rm = es9218p->regmap;
	bool hi_rate = es9218p->sample_rate > 192000;
	unsigned int gear, ramp;
	int ret;

	/* Reg #01: I2S word length (0x00 = 16-bit, 0x80 = 24/32-bit). */
	ret = regmap_write(rm, ES9218P_INPUT_SELECT, es9218p->word_len);
	if (ret)
		return ret;

	/* Reg #06: Volume ramp rate tuned per downstream es9218p_set_volume_rate(). */
	ramp = (es9218p->sample_rate == 48000) ? 0x44 : 0x43;
	ret = regmap_write(rm, ES9218P_DOP_VOL_RAMP_RATE, ramp);
	if (ret)
		return ret;

	/*
	 * Reg #29: Automatic clock gearing off the local 45.1584 MHz crystal.
	 * 0x00 disables auto-gearing (full M/1 = 45.1584 MHz, mandatory for
	 * 352.8 / 384 kHz); 0x06 allows auto-gearing down to M/4 at <= 192 kHz.
	 */
	gear = (hi_rate || es9218p->clk_gear == ES9218P_CLK_GEAR_FULL_M1) ?
	       0x00 : 0x06;
	ret = regmap_write(rm, ES9218P_AUTO_CLK_GEAR, gear);
	if (ret)
		return ret;

	/* Reg #12: DPLL bandwidth [7:4] + ASRC low nibble 0x0a. */
	ret = regmap_write(rm, ES9218P_DPLL_BANDWIDTH,
			   (es9218p->dpll_bw << ES9218P_DPLL_BW_SHIFT) |
			   ES9218P_DPLL_BW_LOW_NIB);
	if (ret)
		return ret;

	/* Reg #17..#20: 32-bit signed Q31 Master Trim (little-endian). */
	ret = es9218p_write_master_trim(es9218p);
	if (ret)
		return ret;

	/* Reg #07 filter preset and OSF bypass, Reg #44 FIR RAM off. */
	ret = es9218p_apply_filter(es9218p);
	if (ret)
		return ret;

	return es9218p_sync_mute_locked(es9218p);
}

/*
 * Wake the ES9218P from Low Power Bypass using ESS's corner-sample double
 * RESETb pulse + soft-reset sequence while keeping GPIO2 (hph-sw) HIGH so the
 * part wakes cleanly into Core-On / LowFi without passing through Standby.
 */
static int es9218p_wake_from_lpb(struct es9218p_priv *es9218p)
{
	unsigned int chipid;
	int ret;

	gpiod_set_value_cansleep(es9218p->hph_sw_gpio, 1);
	gpiod_set_value_cansleep(es9218p->reset_gpio, 0);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(es9218p->reset_gpio, 1);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(es9218p->reset_gpio, 0);
	/*
	 * JOAN's local 45.1584 MHz 3rd-overtone crystal oscillator powers down
	 * while RESETb is asserted in Low Power Bypass and requires ~11 ms
	 * after RESETb release before the ES9218P I2C slave can ACK reliably
	 * on cold wakeup.
	 */
	usleep_range(11000, 13000);

	regcache_cache_only(es9218p->regmap, false);

	/*
	 * Writing SOFT_RESET resets the ES9218P I2C slave mid-transaction and
	 * may return -ENXIO on the 9th clock; verify live bus communication and
	 * valid ESS Sabre silicon family ID via CHIP_ID readback instead.
	 */
	regmap_write(es9218p->regmap, ES9218P_SYSTEM_REG, ES9218P_SOFT_RESET);
	usleep_range(1500, 2000);

	ret = regmap_read(es9218p->regmap, ES9218P_CHIP_ID, &chipid);
	if (!ret && (chipid & 0xf8) != 0xd0 && (chipid & 0xf0) != 0xe0)
		ret = -ENODEV;
	if (ret) {
		regcache_cache_only(es9218p->regmap, true);
		gpiod_set_value_cansleep(es9218p->reset_gpio, 1);
	}

	return ret;
}

static int es9218p_enter_hifi_locked(struct es9218p_priv *es9218p)
{
	int ret;

	ret = es9218p_wake_from_lpb(es9218p);
	if (ret)
		return ret;

	ret = es9218p_restore_after_reset(es9218p);
	if (ret)
		es9218p_amp_power_down(es9218p);

	return ret;
}

static int es9218p_mode_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	if (!es9218p->reset_gpio || !es9218p->hph_sw_gpio)
		return -ENODEV;

	guard(mutex)(&es9218p->lock);
	ucontrol->value.enumerated.item[0] = es9218p->mode;

	return 0;
}

static int es9218p_enter_lowfi_locked(struct es9218p_priv *es9218p);

static int es9218p_mode_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	unsigned int mode = ucontrol->value.enumerated.item[0];
	struct snd_soc_dapm_context *dapm;
	unsigned int target;
	int rst, sw, err;

	if (mode >= ARRAY_SIZE(es9218p_mode_pins))
		return -EINVAL;

	if (!es9218p->reset_gpio || !es9218p->hph_sw_gpio)
		return -ENODEV;

	scoped_guard(mutex, &es9218p->lock) {
		if (mode == es9218p->mode)
			return 0;

		if (es9218p->dac_on &&
		    (mode == ES9218P_MODE_LOWFI ||
		     mode == ES9218P_MODE_STANDBY))
			return -EBUSY;

		rst = gpiod_get_value_cansleep(es9218p->reset_gpio);
		if (rst < 0)
			return rst;
		sw = gpiod_get_value_cansleep(es9218p->hph_sw_gpio);
		if (sw < 0)
			return sw;

		target = mode;
		if (mode == ES9218P_MODE_HIFI && !es9218p->dac_on)
			target = ES9218P_MODE_LPB;

		if (target == ES9218P_MODE_LPB && rst == 0) {
			es9218p_amp_power_down(es9218p);
		} else if (target == ES9218P_MODE_HIFI && rst == 1) {
			err = es9218p_enter_hifi_locked(es9218p);
			if (err)
				return err;
		} else if (target == ES9218P_MODE_LOWFI && rst == 1) {
			err = es9218p_enter_lowfi_locked(es9218p);
			if (err)
				return err;
		} else if (es9218p_mode_pins[target][0] != rst ||
			   es9218p_mode_pins[target][1] != sw) {
			if (es9218p_mode_pins[target][0] == 1 && rst == 0) {
				regmap_write(es9218p->regmap,
					     ES9218P_AMP_CONFIG, 0);
				gpiod_set_value_cansleep(es9218p->hph_sw_gpio,
							 es9218p_mode_pins[target][1]);
				msleep(100);
				gpiod_set_value_cansleep(es9218p->reset_gpio, 1);
				regcache_cache_only(es9218p->regmap, true);
			} else {
				gpiod_set_value_cansleep(es9218p->reset_gpio,
							 es9218p_mode_pins[target][0]);
				gpiod_set_value_cansleep(es9218p->hph_sw_gpio,
							 es9218p_mode_pins[target][1]);
				usleep_range(1000, 2000);
			}
		}

		es9218p->mode = mode;
	}

	dapm = snd_soc_component_to_dapm(component);
	if (mode == ES9218P_MODE_HIFI) {
		snd_soc_dapm_force_enable_pin(dapm, "HPOUTL");
		snd_soc_dapm_force_enable_pin(dapm, "HPOUTR");
	} else {
		snd_soc_dapm_disable_pin(dapm, "HPOUTL");
		snd_soc_dapm_disable_pin(dapm, "HPOUTR");
	}
	snd_soc_dapm_sync(dapm);

	return 1;
}

static int es9218p_reconfigure_live_tier(struct es9218p_priv *es9218p,
					 enum es9218p_hw_tier new_tier)
{
	unsigned int new_atten = es9218p_tier_default_atten_db[new_tier];
	bool old_hifi2 = (es9218p->active_tier == ES9218P_TIER_ADVANCED);
	bool new_hifi2 = (new_tier == ES9218P_TIER_ADVANCED);
	bool restage = es9218p->dac_on && old_hifi2 != new_hifi2;
	int ret;

	/*
	 * Switching between HiFi1 (1.0 Vrms) and HiFi2 (2.0 Vrms) requires
	 * restaging the 3.3 V charge-pump rails (Reg #32 and Reg #47) through
	 * Low Power Bypass so the output stage never pops. Fade out and power
	 * down first while the old tier's analog volume still applies so a
	 * +14 dB jump never hits a live output stage.
	 */
	if (restage) {
		es9218p_soft_mute_wait(es9218p);
		es9218p_amp_power_down(es9218p);
	} else if (es9218p->dac_on) {
		es9218p_soft_mute_wait(es9218p);
	}

	ret = regmap_write(es9218p->regmap, ES9218P_ANALOG_VOL_CTRL,
			   ES9218P_AVC_0DB + new_atten);
	if (ret)
		return ret;

	es9218p->active_tier = new_tier;
	es9218p->avc_atten_db = new_atten;

	if (!es9218p->dac_on)
		return 0;

	if (restage) {
		ret = es9218p_enter_hifi_locked(es9218p);
		if (ret)
			es9218p->dac_on = false;
		return ret;
	}

	ret = es9218p_write_thd(es9218p, new_tier);
	if (ret)
		return ret;

	return es9218p_sync_mute_locked(es9218p);
}

static int es9218p_gain_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	guard(mutex)(&es9218p->lock);
	ucontrol->value.enumerated.item[0] = es9218p->gain_profile;

	return 0;
}

static int es9218p_gain_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	unsigned int profile = ucontrol->value.enumerated.item[0];
	enum es9218p_hw_tier tier;

	if (profile >= ARRAY_SIZE(es9218p_gain_text))
		return -EINVAL;

	guard(mutex)(&es9218p->lock);
	if (profile == es9218p->gain_profile)
		return 0;

	unsigned int old_profile = es9218p->gain_profile;
	int ret;

	es9218p->gain_profile = profile;
	tier = es9218p_resolve_tier(es9218p);
	ret = es9218p_reconfigure_live_tier(es9218p, tier);
	if (ret) {
		es9218p->gain_profile = old_profile;
		return ret;
	}

	return 1;
}

static int es9218p_avc_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	guard(mutex)(&es9218p->lock);
	ucontrol->value.integer.value[0] =
		ES9218P_AVC_MAX_ATTEN_STEPS - es9218p->avc_atten_db;

	return 0;
}

static int es9218p_avc_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	long val = ucontrol->value.integer.value[0];
	unsigned int atten_db;

	if (val < 0 || val > ES9218P_AVC_MAX_ATTEN_STEPS)
		return -EINVAL;

	atten_db = ES9218P_AVC_MAX_ATTEN_STEPS - (unsigned int)val;

	guard(mutex)(&es9218p->lock);
	if (atten_db == es9218p->avc_atten_db)
		return 0;

	int ret = regmap_write(es9218p->regmap, ES9218P_ANALOG_VOL_CTRL,
			       ES9218P_AVC_0DB + atten_db);
	if (ret)
		return ret;

	es9218p->avc_atten_db = atten_db;

	return 1;
}

static int es9218p_filter_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	guard(mutex)(&es9218p->lock);
	ucontrol->value.enumerated.item[0] = es9218p->filter_shape;

	return 0;
}

static int es9218p_filter_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	unsigned int shape = ucontrol->value.enumerated.item[0];
	unsigned int old;
	int ret, err;

	if (shape >= ARRAY_SIZE(es9218p_filter_text))
		return -EINVAL;

	guard(mutex)(&es9218p->lock);
	old = es9218p->filter_shape;
	if (shape == old)
		return 0;

	es9218p->filter_shape = shape;
	if (!es9218p->dac_on) {
		ret = es9218p_write_master_trim(es9218p);
		if (ret) {
			es9218p->filter_shape = old;
			return ret;
		}
		return 1;
	}

	/* Fade out, swap filter and filter headroom trim, then fade back in. */
	es9218p_soft_mute_wait(es9218p);
	ret = es9218p_apply_filter(es9218p);
	if (!ret)
		ret = es9218p_write_master_trim(es9218p);
	if (ret) {
		es9218p->filter_shape = old;
		es9218p_apply_filter(es9218p);
		es9218p_write_master_trim(es9218p);
	}
	err = es9218p_sync_mute_locked(es9218p);
	if (ret)
		return ret;

	return err ? err : 1;
}

static int es9218p_filter_headroom_get(struct snd_kcontrol *kcontrol,
				       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	guard(mutex)(&es9218p->lock);
	ucontrol->value.integer.value[0] = es9218p->filter_headroom;

	return 0;
}

static int es9218p_filter_headroom_put(struct snd_kcontrol *kcontrol,
				       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	bool on = !!ucontrol->value.integer.value[0];
	int ret;

	guard(mutex)(&es9218p->lock);
	if (on == es9218p->filter_headroom)
		return 0;

	es9218p->filter_headroom = on;
	ret = es9218p_write_master_trim(es9218p);
	if (ret) {
		es9218p->filter_headroom = !on;
		return ret;
	}

	return 1;
}

static int es9218p_dpll_lock_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	unsigned int status = 0;
	int ret = 0;

	guard(mutex)(&es9218p->lock);
	if (es9218p->dac_on)
		ret = regmap_read(es9218p->regmap, ES9218P_CHIP_ID, &status);
	ucontrol->value.integer.value[0] = !!(status & ES9218P_LOCK_STATUS);

	return ret;
}

/*
 * FSR = dpll_num * CLK / 2^32 (datasheet Reg #66..#69), with CLK the geared
 * clock reported in Reg #65.  Returned in mHz so sub-ppm offset vs the local
 * 45.1584 MHz crystal is directly observable.
 */
static int es9218p_dpll_rate_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	unsigned int status, gear;
	u8 num[4];
	int ret;

	guard(mutex)(&es9218p->lock);
	ucontrol->value.integer.value[0] = 0;
	if (!es9218p->dac_on)
		return 0;

	ret = regmap_read(es9218p->regmap, ES9218P_CHIP_ID, &status);
	if (ret || !(status & ES9218P_LOCK_STATUS))
		return ret;

	ret = regmap_read(es9218p->regmap, ES9218P_GPIO_READBACK, &gear);
	if (ret)
		return ret;

	/* Reading the LSB latches all four bytes, so read them in one burst. */
	ret = regmap_raw_read(es9218p->regmap, ES9218P_DPLL_NUM, num,
			      sizeof(num));
	if (ret)
		return ret;

	gear = FIELD_GET(ES9218P_CLK_GEAR_RB_MASK, gear);
	ucontrol->value.integer.value[0] =
		mul_u64_u32_shr((u64)(ES9218P_XO_HZ >> gear) * 1000,
				get_unaligned_le32(num), 32);

	return 0;
}

static int es9218p_clk_gear_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	guard(mutex)(&es9218p->lock);
	ucontrol->value.enumerated.item[0] = es9218p->clk_gear;

	return 0;
}

static int es9218p_clk_gear_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	unsigned int gear_sel = ucontrol->value.enumerated.item[0];
	unsigned int reg_val;

	if (gear_sel >= ARRAY_SIZE(es9218p_clk_gear_text))
		return -EINVAL;

	guard(mutex)(&es9218p->lock);
	if (gear_sel == es9218p->clk_gear)
		return 0;

	es9218p->clk_gear = gear_sel;
	if (es9218p->dac_on) {
		reg_val = (es9218p->sample_rate > 192000 ||
			   gear_sel == ES9218P_CLK_GEAR_FULL_M1) ? 0x00 : 0x06;
		regmap_write(es9218p->regmap, ES9218P_AUTO_CLK_GEAR, reg_val);
	}

	return 1;
}

static int es9218p_mute_sw_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	guard(mutex)(&es9218p->lock);
	ucontrol->value.integer.value[0] = !es9218p->user_muted;

	return 0;
}

static int es9218p_mute_sw_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	bool want_muted = !ucontrol->value.integer.value[0];
	int ret;

	guard(mutex)(&es9218p->lock);
	if (want_muted == es9218p->user_muted)
		return 0;

	es9218p->user_muted = want_muted;
	ret = es9218p_sync_mute_locked(es9218p);
	if (ret)
		return ret;

	return 1;
}

static int es9218p_master_trim_get(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	guard(mutex)(&es9218p->lock);
	ucontrol->value.integer.value[0] = es9218p->master_trim_idx;

	return 0;
}

static int es9218p_master_trim_put(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	long val = ucontrol->value.integer.value[0];
	int ret;

	if (val < 0 || val > ES9218P_MASTER_TRIM_STEPS)
		return -EINVAL;

	guard(mutex)(&es9218p->lock);
	if ((unsigned int)val == es9218p->master_trim_idx)
		return 0;

	es9218p->master_trim_idx = (unsigned int)val;
	ret = es9218p_write_master_trim(es9218p);
	if (ret)
		return ret;

	return 1;
}

static int es9218p_dpll_bw_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	guard(mutex)(&es9218p->lock);
	ucontrol->value.integer.value[0] = es9218p->dpll_bw;

	return 0;
}

static int es9218p_dpll_bw_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	long val = ucontrol->value.integer.value[0];
	int ret;

	if (val < 1 || val > 15)
		return -EINVAL;

	guard(mutex)(&es9218p->lock);
	if ((unsigned int)val == es9218p->dpll_bw)
		return 0;

	es9218p->dpll_bw = (unsigned int)val;
	ret = regmap_write(es9218p->regmap, ES9218P_DPLL_BANDWIDTH,
			   (es9218p->dpll_bw << ES9218P_DPLL_BW_SHIFT) |
			   ES9218P_DPLL_BW_LOW_NIB);
	if (ret)
		return ret;

	return 1;
}

static int es9218p_hpa_hiq_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	guard(mutex)(&es9218p->lock);
	ucontrol->value.integer.value[0] = es9218p->hpa_hiq;

	return 0;
}

static int es9218p_hpa_hiq_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	bool hiq = !!ucontrol->value.integer.value[0];
	int ret;

	guard(mutex)(&es9218p->lock);
	if (hiq == es9218p->hpa_hiq)
		return 0;

	es9218p->hpa_hiq = hiq;
	if (es9218p->dac_on) {
		ret = regmap_update_bits(es9218p->regmap, ES9218P_HPA_CTRL,
					 ES9218P_HPAHIQ,
					 hiq ? ES9218P_HPAHIQ : 0);
		if (ret)
			return ret;
	}

	return 1;
}

static int es9218p_impedance_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	guard(mutex)(&es9218p->lock);
	ucontrol->value.integer.value[0] = es9218p->detected_ohms;

	return 0;
}

#define ES9218P_RO_ACCESS \
	(SNDRV_CTL_ELEM_ACCESS_READ | SNDRV_CTL_ELEM_ACCESS_VOLATILE)

#define ES9218P_RO_INT(xname, xmax, xget) \
{	.iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = xname, \
	.access = ES9218P_RO_ACCESS, \
	.info = snd_soc_info_volsw, .get = xget, \
	.private_value = SOC_SINGLE_VALUE(SND_SOC_NOPM, 0, 0, xmax, 0, 0) }

static const struct snd_kcontrol_new es9218p_snd_controls[] = {
	SOC_DOUBLE_R_TLV("Headphone Playback Volume",
			 ES9218P_VOL1_CTRL, ES9218P_VOL2_CTRL,
			 0, 0xff, 1, es9218p_vol_tlv),
	SOC_SINGLE_BOOL_EXT("Headphone Playback Switch", 0,
			    es9218p_mute_sw_get, es9218p_mute_sw_put),
	SOC_SINGLE_EXT_TLV("Headphone Analog Volume",
			   SND_SOC_NOPM, 0, ES9218P_AVC_MAX_ATTEN_STEPS, 0,
			   es9218p_avc_get, es9218p_avc_put, es9218p_avc_tlv),
	SOC_SINGLE_EXT_TLV("DAC Master Trim Volume",
			   SND_SOC_NOPM, 0, ES9218P_MASTER_TRIM_STEPS, 0,
			   es9218p_master_trim_get, es9218p_master_trim_put,
			   es9218p_trim_tlv),
	SOC_ENUM_EXT("Headphone Mode", es9218p_mode_enum,
		     es9218p_mode_get, es9218p_mode_put),
	SOC_ENUM_EXT("Headphone Gain Profile", es9218p_gain_enum,
		     es9218p_gain_get, es9218p_gain_put),
	SOC_ENUM_EXT("DAC Digital Filter", es9218p_filter_enum,
		     es9218p_filter_get, es9218p_filter_put),
	SOC_SINGLE_BOOL_EXT("DAC Filter Headroom Switch", 0,
			    es9218p_filter_headroom_get,
			    es9218p_filter_headroom_put),
	SOC_SINGLE_BOOL_EXT_ACC("DAC DPLL Lock", 0, es9218p_dpll_lock_get, NULL,
				ES9218P_RO_ACCESS),
	ES9218P_RO_INT("DAC Measured Rate mHz", INT_MAX, es9218p_dpll_rate_get),
	SOC_ENUM_EXT("DAC Clock Gear", es9218p_clk_gear_enum,
		     es9218p_clk_gear_get, es9218p_clk_gear_put),
	SOC_SINGLE_EXT("DAC DPLL Bandwidth", SND_SOC_NOPM, 0, 15, 0,
		       es9218p_dpll_bw_get, es9218p_dpll_bw_put),
	SOC_SINGLE_BOOL_EXT("DAC High-Q Amp Bias Switch", 0,
			    es9218p_hpa_hiq_get, es9218p_hpa_hiq_put),
	SOC_SINGLE_EXT("Detected Impedance Ohms", SND_SOC_NOPM, 0,
		       ES9218P_MAX_VALID_OHMS, 0,
		       es9218p_impedance_get, NULL),
};

static int es9218p_dac_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kc, int event);

static const struct snd_soc_dapm_widget es9218p_dapm_widgets[] = {
	SND_SOC_DAPM_DAC_E("DAC", NULL, SND_SOC_NOPM, 0, 0,
			   es9218p_dac_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("HPOUTL"),
	SND_SOC_DAPM_OUTPUT("HPOUTR"),
};

static const struct snd_soc_dapm_route es9218p_dapm_routes[] = {
	{ "DAC", NULL, "Playback" },
	{ "HPOUTL", NULL, "DAC" },
	{ "HPOUTR", NULL, "DAC" },
};

static int es9218p_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(dai->component);
	unsigned int len;

	switch (params_width(params)) {
	case 16:
		len = ES9218P_SERIAL_LEN_16;
		break;
	case 24:
	case 32:
		len = ES9218P_SERIAL_LEN_32;
		break;
	default:
		return -EINVAL;
	}

	guard(mutex)(&es9218p->lock);
	es9218p->word_len = len;
	es9218p->sample_rate = params_rate(params);

	if (!es9218p->dac_on)
		return regmap_write(es9218p->regmap, ES9218P_INPUT_SELECT, len);

	return es9218p_apply_stream_params(es9218p);
}

static int es9218p_mute_stream(struct snd_soc_dai *dai, int mute, int direction)
{
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(dai->component);

	guard(mutex)(&es9218p->lock);
	es9218p->stream_muted = !!mute;
	return es9218p_sync_mute_locked(es9218p);
}

static int es9218p_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) !=
	    SND_SOC_DAIFMT_CBC_CFC)
		return -EINVAL;

	return 0;
}

/*
 * Common + PCM register init from LG's es9218_common_init_registers and
 * es9218_PCM_init_register (Reg #27 = ES9218P_GEN_CONFIG = 0xc4 and
 * Reg #29 = ES9218P_AUTO_CLK_GEAR = 0x00 for full M/1 45.1584 MHz clock).
 */
static const struct reg_sequence es9218p_init_seq[] = {
	{ ES9218P_OVERCURRENT_PROTECT,		0x90 },
	{ ES9218P_THD_COMP_MONO_MODE,		0x00 },
	{ ES9218P_SOFT_START_CONFIG,		0x07 },
	{ ES9218P_GPIO_INPUT_SEL,		0x0f },
	{ ES9218P_GEN_CONFIG,			0xc4 },
	{ ES9218P_CP_CLOCK_2,			0x37 },
	{ ES9218P_CP_CLOCK_1,			0x30 },

	/* PCM slave mode defaults; rate/filter/gear/DPLL/trim refined right after. */
	{ ES9218P_SYSTEM_REG,			0x00 },
	{ ES9218P_AUTOMUTE_CONFIG,		0x34 },
	{ ES9218P_AUTOMUTE_TIME,		0x00 },
	{ ES9218P_DOP_VOL_RAMP_RATE,		0x43 },
	{ ES9218P_MASTERMODE_SYNC_CONFIG,	0x02 },
	{ ES9218P_AUTO_CLK_GEAR,		0x00 },
};

static int es9218p_amp_power_up(struct es9218p_priv *es9218p);

static int es9218p_enter_lowfi_locked(struct es9218p_priv *es9218p)
{
	int ret;

	ret = es9218p_wake_from_lpb(es9218p);
	if (ret)
		return ret;

	regcache_mark_dirty(es9218p->regmap);
	ret = regmap_multi_reg_write(es9218p->regmap, es9218p_init_seq,
				     ARRAY_SIZE(es9218p_init_seq));
	if (!ret)
		ret = regmap_write(es9218p->regmap, ES9218P_AMP_CONFIG,
				   ES9218P_AMP_MODE_CORE_ON);
	if (!ret)
		ret = regcache_sync(es9218p->regmap);
	if (!ret)
		ret = es9218p_apply_stream_params(es9218p);
	if (ret) {
		regcache_cache_only(es9218p->regmap, true);
		gpiod_set_value_cansleep(es9218p->reset_gpio, 1);
	}

	return ret;
}

static int es9218p_restore_after_reset(struct es9218p_priv *es9218p)
{
	int ret;

	regcache_mark_dirty(es9218p->regmap);

	ret = regmap_multi_reg_write(es9218p->regmap, es9218p_init_seq,
				     ARRAY_SIZE(es9218p_init_seq));
	if (ret)
		return ret;

	ret = regcache_sync(es9218p->regmap);
	if (ret)
		return ret;

	ret = es9218p_write_thd(es9218p, es9218p->active_tier);
	if (ret)
		return ret;

	ret = es9218p_apply_stream_params(es9218p);
	if (ret)
		return ret;

	return es9218p_amp_power_up(es9218p);
}

/*
 * Bring the headphone amplifier up into either HiFi1 (1.0 Vrms, Reg #32 = 0x02,
 * Reg #47 = 0x78) or HiFi2 (2.0 Vrms, Reg #32 = 0x03, Reg #47 = 0x7f), matching
 * LG's JOAN es9218p_sabre_amp_start() + es9218p_sabre_lpb2hifione/two().
 *
 * On JOAN, GPIO2 (hph-sw) is pulsed LOW across the override sequence and
 * returned HIGH once Reg #32 holds HiFi1/HiFi2, so subsequent teardown
 * (Reg #32 = 0x00) enters LowFi cleanly without a GPIO2 switching glitch.
 */
static int es9218p_amp_power_up(struct es9218p_priv *es9218p)
{
	struct regmap *rm = es9218p->regmap;
	bool hifi2 = (es9218p->active_tier == ES9218P_TIER_ADVANCED);
	unsigned int r46 = ES9218P_OVERRIDE_EN;
	unsigned int r47 = ES9218P_CPL_WEAK;
	unsigned int avc = ES9218P_AVC_0DB + es9218p->avc_atten_db;
	int ret;

	if (!es9218p->internal_ldo)
		r46 |= ES9218P_SEL1V;

	gpiod_set_value_cansleep(es9218p->hph_sw_gpio, 0);

	/* Minimum state-machine delay + separate L/R THD; toggle HPAHiQ. */
	ret = regmap_write(rm, ES9218P_HPA_CTRL,
			   ES9218P_HPAHIQ | ES9218P_STATE3_CTRL_SEL);
	if (!ret)
		ret = regmap_write(rm, ES9218P_HPA_CTRL,
				   ES9218P_STATE3_CTRL_SEL);
	/* Manual override with both input and output shunts engaged. */
	if (!ret)
		ret = regmap_write(rm, ES9218P_DIGITAL_OVERRIDE, r46);
	if (!ret)
		ret = regmap_write(rm, ES9218P_AMP_CONFIG,
				   hifi2 ? ES9218P_AMP_MODE_HIFI2 :
					   ES9218P_AMP_MODE_HIFI1);
	if (!ret)
		ret = regmap_write(rm, ES9218P_ANALOG_VOL_CTRL,
				   ES9218P_ATC_MIN);

	/* Charge pumps: weak first, then override-enable, then strong. */
	if (!ret)
		ret = regmap_write(rm, ES9218P_CP_OVERRIDE, r47);
	if (!ret)
		ret = regmap_write(rm, ES9218P_ANALOG_OVERRIDE,
				   ES9218P_CPH_WEAK);
	r47 |= ES9218P_ENCP_OE | ES9218P_ENAUX_OE;
	if (!ret)
		ret = regmap_write(rm, ES9218P_CP_OVERRIDE, r47);
	if (!ret)
		ret = regmap_write(rm, ES9218P_ANALOG_OVERRIDE,
				   ES9218P_CPH_WEAK | ES9218P_APDB |
				   ES9218P_CPH_STRONG);
	r47 |= ES9218P_CPL_STRONG;
	if (!ret)
		ret = regmap_write(rm, ES9218P_CP_OVERRIDE, r47);
	if (ret)
		goto restore_sw;

	/* Vref (APDB) must settle for 5 ms before AVCC_DAC (AREG_PDB). */
	usleep_range(5000, 6000);

	ret = regmap_write(rm, ES9218P_ANALOG_OVERRIDE,
			   ES9218P_CPH_WEAK | ES9218P_APDB |
			   ES9218P_CPH_STRONG | ES9218P_AREG_PDB |
			   ES9218P_ENHPA);
	if (!ret) {
		usleep_range(100, 150);
		ret = regmap_write(rm, ES9218P_DIGITAL_OVERRIDE,
				   r46 | ES9218P_SHTINB);
	}
	if (!ret)
		ret = regmap_write(rm, ES9218P_HPA_CTRL,
				   ES9218P_STATE3_CTRL_SEL |
				   ES9218P_ENHPA_OUT |
				   (es9218p->hpa_hiq ? ES9218P_HPAHIQ : 0));

	/*
	 * Extra HiFi2 2.0 Vrms power-switch staging (es9218p_sabre_lpb2hifitwo):
	 * briefly re-engage input shunt while switching CPH & power switch to
	 * the 3.3 V rails, disengage input shunt, then enable strong SMPS mode
	 * (Reg #47 = 0x7f).
	 */
	if (!ret && hifi2) {
		ret = regmap_write(rm, ES9218P_DIGITAL_OVERRIDE, r46);
		r47 |= ES9218P_SEL3V3_CPH | ES9218P_SEL3V3_PS;
		if (!ret)
			ret = regmap_write(rm, ES9218P_CP_OVERRIDE, r47);
		if (!ret)
			ret = regmap_write(rm, ES9218P_DIGITAL_OVERRIDE,
					   r46 | ES9218P_SHTINB);
		r47 |= ES9218P_ENSM_PS;
		if (!ret)
			ret = regmap_write(rm, ES9218P_CP_OVERRIDE, r47);
	}

	/* Restore target analog volume for the active impedance tier. */
	if (!ret)
		ret = regmap_write(rm, ES9218P_ANALOG_VOL_CTRL, avc);
	/* Release output shunt and hand amp hold over to Reg #32. */
	if (!ret)
		ret = regmap_write(rm, ES9218P_DIGITAL_OVERRIDE,
				   (r46 & ES9218P_SEL1V) | ES9218P_SHTINB |
				   ES9218P_SHTOUTB);

restore_sw:
	gpiod_set_value_cansleep(es9218p->hph_sw_gpio, 1);
	return ret;
}

static int es9218p_amp_power_down(struct es9218p_priv *es9218p)
{
	struct regmap *rm = es9218p->regmap;
	unsigned int r46 = ES9218P_OVERRIDE_EN;

	if (!es9218p->internal_ldo)
		r46 |= ES9218P_SEL1V;

	/* Soft-mute and drop ATC to floor before engaging shunts. */
	regmap_update_bits(rm, ES9218P_FILTER_BAND_SYSTEM_MUTE,
			   ES9218P_SYSTEM_MUTE, ES9218P_SYSTEM_MUTE);
	regmap_write(rm, ES9218P_ANALOG_VOL_CTRL, ES9218P_ATC_MIN);

	/* Engage output shunt first while input shunt discharges cleanly. */
	regmap_write(rm, ES9218P_DIGITAL_OVERRIDE, r46 | ES9218P_SHTINB);
	usleep_range(2000, 2500);
	regmap_write(rm, ES9218P_DIGITAL_OVERRIDE, r46);

	regmap_write(rm, ES9218P_HPA_CTRL, ES9218P_STATE3_CTRL_SEL);
	regmap_write(rm, ES9218P_ANALOG_OVERRIDE, 0);
	regmap_write(rm, ES9218P_CP_OVERRIDE, 0);
	regmap_write(rm, ES9218P_AMP_CONFIG, ES9218P_AMP_MODE_CORE_ON);

	/*
	 * GPIO2 (hph-sw) is already HIGH; wait JOAN's 100 ms LowFi settle
	 * before asserting RESETb to return glitch-free to Low Power Bypass.
	 */
	gpiod_set_value_cansleep(es9218p->hph_sw_gpio, 1);
	msleep(100);
	gpiod_set_value_cansleep(es9218p->reset_gpio, 1);

	regcache_cache_only(rm, true);
	/* Restore effective mute & target AVC in cache for the next stream. */
	es9218p_sync_mute_locked(es9218p);
	regmap_write(rm, ES9218P_ANALOG_VOL_CTRL,
		     ES9218P_AVC_0DB + es9218p->avc_atten_db);

	return 0;
}

static int es9218p_dac_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(comp);
	int ret;

	guard(mutex)(&es9218p->lock);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		ret = es9218p_enter_hifi_locked(es9218p);
		if (!ret)
			es9218p->dac_on = true;
		return ret;
	case SND_SOC_DAPM_PRE_PMD:
		es9218p->dac_on = false;
		ret = es9218p_amp_power_down(es9218p);
		if (!es9218p->jack_inserted &&
		    es9218p->gain_profile == ES9218P_GAIN_HIGH_2VRMS)
			es9218p->gain_profile = ES9218P_GAIN_AUTO;
		/* Apply any tier downgrade deferred on unplug once idle. */
		if (es9218p->gain_profile == ES9218P_GAIN_AUTO) {
			enum es9218p_hw_tier tier = es9218p_resolve_tier(es9218p);

			if (tier != es9218p->active_tier)
				es9218p_reconfigure_live_tier(es9218p, tier);
		}
		return ret;
	}

	return 0;
}

static u32 es9218p_read_card_kctl_u32(struct snd_soc_card *card,
				      const char *name)
{
	struct snd_kcontrol *kctl;
	struct snd_ctl_elem_value *uctl;
	u32 val = 0;

	if (!card || !card->snd_card)
		return 0;

	kctl = snd_soc_card_get_kcontrol(card, name);
	if (!kctl || !kctl->get)
		return 0;

	uctl = kzalloc_obj(*uctl);
	if (!uctl)
		return 0;

	if (kctl->get(kctl, uctl) == 0 &&
	    uctl->value.integer.value[0] > 0)
		val = (u32)uctl->value.integer.value[0];

	kfree(uctl);
	return val;
}

static u32 es9218p_sanitize_ohms(u32 raw)
{
	/* wcd934x MBHC returns 0x0ffffffe for an open / floating contact. */
	return (raw > 0 && raw < ES9218P_MAX_VALID_OHMS) ? raw : 0;
}

static int es9218p_jack_notifier(struct notifier_block *nb,
				 unsigned long status, void *data)
{
	struct es9218p_priv *es9218p =
		container_of(nb, struct es9218p_priv, jack_nb);
	struct snd_soc_jack *jack = data;
	const unsigned long plug_mask = SND_JACK_HEADPHONE | SND_JACK_HEADSET |
					SND_JACK_LINEOUT;
	bool inserted = (status & plug_mask) != 0;
	enum es9218p_hw_tier new_tier;
	bool held_bounce = false;
	bool was_inserted;
	u32 zl = 0, zr = 0, z = 0;

	if (inserted && jack && jack->card) {
		zl = es9218p_sanitize_ohms(
			es9218p_read_card_kctl_u32(jack->card, "HPHL Impedance"));
		zr = es9218p_sanitize_ohms(
			es9218p_read_card_kctl_u32(jack->card, "HPHR Impedance"));
		/*
		 * Require valid stereo measurements on both channels before
		 * allowing Auto high-impedance 2.0 Vrms selection.
		 */
		if (zl > 2 && zr > 2)
			z = min(zl, zr);
	}

	guard(mutex)(&es9218p->lock);
	was_inserted = es9218p->jack_inserted;

	/*
	 * While ES9218P is actively driving the jack (dac_on == true, out of
	 * Low Power Bypass), its internal analog bypass switch to WCD934x is
	 * open, so WCD934x MBHC measures its own isolated input (~17 kOhm or
	 * floating) rather than the headphone load on an electrical headset
	 * update or a brief 3.5mm contact micro-bounce while moving the phone.
	 * Never take an open-switch WCD reading as the load; preserve the
	 * verified load impedance across in-place updates and brief (< 1.5 s)
	 * active-playback contact chatter, and expire it after a genuine unplug.
	 */
	if (es9218p->dac_on)
		z = 0;

	if (inserted) {
		s64 unplug_ms = es9218p->last_unplug_kt ?
			ktime_ms_delta(ktime_get_boottime(),
				       es9218p->last_unplug_kt) :
			ES9218P_UNPLUG_HOLD_MS;

		if (z > 0) {
			es9218p->last_valid_ohms = z;
		} else if (was_inserted && es9218p->detected_ohms > 0) {
			z = es9218p->detected_ohms;
			held_bounce = true;
		} else if (es9218p->dac_on && es9218p->last_valid_ohms > 0 &&
			   unplug_ms >= 0 &&
			   unplug_ms < ES9218P_UNPLUG_HOLD_MS) {
			z = es9218p->last_valid_ohms;
			held_bounce = true;
		} else {
			es9218p->last_valid_ohms = 0;
			if (!was_inserted &&
			    es9218p->gain_profile == ES9218P_GAIN_HIGH_2VRMS)
				es9218p->gain_profile = ES9218P_GAIN_AUTO;
		}
	} else if (was_inserted) {
		es9218p->last_unplug_kt = ktime_get_boottime();
		if (!es9218p->dac_on &&
		    es9218p->gain_profile == ES9218P_GAIN_HIGH_2VRMS)
			es9218p->gain_profile = ES9218P_GAIN_AUTO;
		if (es9218p->dac_on)
			regmap_update_bits(es9218p->regmap,
					   ES9218P_FILTER_BAND_SYSTEM_MUTE,
					   ES9218P_SYSTEM_MUTE,
					   ES9218P_SYSTEM_MUTE);
	}

	es9218p->jack_inserted = inserted;
	es9218p->detected_ohms = z;

	if (es9218p->component)
		dev_info(es9218p->component->dev,
			 "jack %s: HPHL=%u Ohm, HPHR=%u Ohm -> Z=%u Ohm\n",
			 inserted ? "inserted" : "removed", zl, zr, z);

	if (es9218p->gain_profile == ES9218P_GAIN_AUTO) {
		new_tier = es9218p_resolve_tier(es9218p);
		if (new_tier != es9218p->active_tier) {
			/*
			 * Only power-cycle a running output stage on plug-in;
			 * on unplug, PRE_PMD updates cached defaults once idle
			 * instead of restaging charge pumps into an empty jack.
			 */
			if (inserted || !es9218p->dac_on)
				es9218p_reconfigure_live_tier(es9218p, new_tier);
		} else if (inserted && !was_inserted) {
			unsigned int def = es9218p_tier_default_atten_db[new_tier];

			/*
			 * Clamp any hotter analog volume restored by alsactl or
			 * left over from a previous headphone down to the newly
			 * inserted headphone's safe tier default.
			 */
			if (!held_bounce && es9218p->avc_atten_db < def) {
				if (!regmap_write(es9218p->regmap,
						  ES9218P_ANALOG_VOL_CTRL,
						  ES9218P_AVC_0DB + def))
					es9218p->avc_atten_db = def;
			}
			if (es9218p->dac_on)
				es9218p_sync_mute_locked(es9218p);
		}
	} else if (inserted && !was_inserted && es9218p->dac_on) {
		es9218p_sync_mute_locked(es9218p);
	}

	return NOTIFY_OK;
}

static int es9218p_set_jack(struct snd_soc_component *component,
			    struct snd_soc_jack *jack, void *data)
{
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	if (es9218p->jack) {
		snd_soc_jack_notifier_unregister(es9218p->jack,
						 &es9218p->jack_nb);
		guard(mutex)(&es9218p->lock);
		es9218p->jack = NULL;
		es9218p->jack_inserted = false;
		es9218p->detected_ohms = 0;
		es9218p->last_valid_ohms = 0;
		es9218p->last_unplug_kt = 0;
		if (es9218p->gain_profile == ES9218P_GAIN_AUTO &&
		    !es9218p->dac_on) {
			es9218p->active_tier = ES9218P_TIER_NORMAL;
			es9218p->avc_atten_db =
				es9218p_tier_default_atten_db[ES9218P_TIER_NORMAL];
		}
	}

	if (jack) {
		es9218p->jack = jack;
		snd_soc_jack_notifier_register(jack, &es9218p->jack_nb);
	}

	return 0;
}

static int es9218p_component_probe(struct snd_soc_component *component)
{
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);
	struct snd_soc_dapm_context *dapm =
		snd_soc_component_to_dapm(component);

	es9218p->component = component;

	/*
	 * Arm the HiFi DAPM endpoints by default while keeping the physical
	 * mode pins in Low Power Bypass so WCD934x MBHC detects insertions
	 * whenever no stream is active.
	 */
	snd_soc_dapm_force_enable_pin(dapm, "HPOUTL");
	snd_soc_dapm_force_enable_pin(dapm, "HPOUTR");
	snd_soc_dapm_sync(dapm);

	return 0;
}

static void es9218p_component_remove(struct snd_soc_component *component)
{
	struct es9218p_priv *es9218p = snd_soc_component_get_drvdata(component);

	es9218p_set_jack(component, NULL, NULL);
	es9218p->component = NULL;
}

static const struct snd_soc_dai_ops es9218p_dai_ops = {
	.hw_params	= es9218p_hw_params,
	.mute_stream	= es9218p_mute_stream,
	.set_fmt	= es9218p_set_fmt,
	.no_capture_mute = 1,
};

#define ES9218P_RATES	SNDRV_PCM_RATE_8000_384000
#define ES9218P_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE | \
			 SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver es9218p_dai = {
	.name = "es9218p-hifi",
	.playback = {
		.stream_name	= "Playback",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= ES9218P_RATES,
		.formats	= ES9218P_FORMATS,
	},
	.ops = &es9218p_dai_ops,
};

static const struct snd_soc_component_driver es9218p_component_driver = {
	.probe			= es9218p_component_probe,
	.remove			= es9218p_component_remove,
	.set_jack		= es9218p_set_jack,
	.controls		= es9218p_snd_controls,
	.num_controls		= ARRAY_SIZE(es9218p_snd_controls),
	.dapm_widgets		= es9218p_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(es9218p_dapm_widgets),
	.dapm_routes		= es9218p_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(es9218p_dapm_routes),
	.idle_bias_on		= 1,
	.use_pmdown_time	= 1,
	.endianness		= 1,
};

static void es9218p_power_off(void *data)
{
	struct es9218p_priv *es9218p = data;

	gpiod_set_value_cansleep(es9218p->hph_sw_gpio, 0);
	gpiod_set_value_cansleep(es9218p->reset_gpio, 1);
	gpiod_set_value_cansleep(es9218p->power_gpio, 0);
}

static int es9218p_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct es9218p_priv *es9218p;
	unsigned int chipid, val;
	int ret;

	es9218p = devm_kzalloc(dev, sizeof(*es9218p), GFP_KERNEL);
	if (!es9218p)
		return -ENOMEM;

	mutex_init(&es9218p->lock);
	es9218p->jack_nb.notifier_call = es9218p_jack_notifier;
	es9218p->mode = ES9218P_MODE_HIFI;
	es9218p->gain_profile = ES9218P_GAIN_AUTO;
	es9218p->active_tier = ES9218P_TIER_NORMAL;
	es9218p->avc_atten_db = es9218p_tier_default_atten_db[ES9218P_TIER_NORMAL];
	es9218p->filter_shape = 5; /* Apodizing Fast Roll-Off 2 (LG ess_filter=9, 0xa0) */
	es9218p->filter_headroom = true;
	es9218p->clk_gear = ES9218P_CLK_GEAR_FULL_M1; /* Full 45.1584 MHz (M/1) */
	es9218p->dpll_bw = ES9218P_DPLL_BW_DEFAULT;
	es9218p->master_trim_idx = ES9218P_MASTER_TRIM_STEPS; /* 0.0 dB (0x7fffffff) */
	es9218p->hpa_hiq = true; /* High-Q amp bias ON (#48 = 0x4f) */
	es9218p->sample_rate = 48000;
	es9218p->word_len = ES9218P_SERIAL_LEN_32;

	i2c_set_clientdata(i2c, es9218p);

	es9218p->power_gpio = devm_gpiod_get_optional(dev, "power",
						      GPIOD_OUT_LOW);
	if (IS_ERR(es9218p->power_gpio))
		return dev_err_probe(dev, PTR_ERR(es9218p->power_gpio),
				     "failed to get power GPIO\n");

	es9218p->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						      GPIOD_OUT_HIGH);
	if (IS_ERR(es9218p->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(es9218p->reset_gpio),
				     "failed to get reset GPIO\n");

	es9218p->hph_sw_gpio = devm_gpiod_get_optional(dev, "hph-sw",
						       GPIOD_OUT_LOW);
	if (IS_ERR(es9218p->hph_sw_gpio))
		return dev_err_probe(dev, PTR_ERR(es9218p->hph_sw_gpio),
				     "failed to get hph-sw GPIO\n");

	gpiod_set_value_cansleep(es9218p->power_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(es9218p->hph_sw_gpio, 1);
	gpiod_set_value_cansleep(es9218p->reset_gpio, 0);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(es9218p->reset_gpio, 1);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(es9218p->reset_gpio, 0);
	usleep_range(11000, 13000);

	ret = devm_add_action_or_reset(dev, es9218p_power_off, es9218p);
	if (ret)
		return ret;

	es9218p->regmap = devm_regmap_init_i2c(i2c, &es9218p_regmap_config);
	if (IS_ERR(es9218p->regmap))
		return dev_err_probe(dev, PTR_ERR(es9218p->regmap),
				     "failed to init regmap\n");

	regmap_write(es9218p->regmap, ES9218P_SYSTEM_REG, ES9218P_SOFT_RESET);
	usleep_range(1500, 2000);

	ret = regmap_read(es9218p->regmap, ES9218P_CHIP_ID, &chipid);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip id\n");
	if ((chipid & 0xf8) != 0xd0 && (chipid & 0xf0) != 0xe0)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected chip id 0x%02x\n", chipid);

	dev_info(dev, "ES9218P chip id 0x%02x\n", chipid);

	es9218p->internal_ldo = device_property_read_bool(dev,
							  "ess,internal-ldo");

	ret = regmap_multi_reg_write(es9218p->regmap, es9218p_init_seq,
				     ARRAY_SIZE(es9218p_init_seq));
	if (ret)
		return dev_err_probe(dev, ret, "failed to apply init sequence\n");

	/* Seed regcache away from silicon -40 dB / -24 dB reset defaults. */
	regmap_write(es9218p->regmap, ES9218P_VOL1_CTRL, 0x00);
	regmap_write(es9218p->regmap, ES9218P_VOL2_CTRL, 0x00);
	regmap_write(es9218p->regmap, ES9218P_ANALOG_VOL_CTRL,
		     ES9218P_AVC_0DB + es9218p->avc_atten_db);
	regmap_write(es9218p->regmap, ES9218P_FILTER_BAND_SYSTEM_MUTE,
		     es9218p->filter_shape << ES9218P_FILTER_SHAPE_SHIFT);
	regmap_write(es9218p->regmap, ES9218P_DPLL_BANDWIDTH,
		     (es9218p->dpll_bw << ES9218P_DPLL_BW_SHIFT) |
		     ES9218P_DPLL_BW_LOW_NIB);
	es9218p_write_master_trim(es9218p);

	ret = regmap_read(es9218p->regmap, ES9218P_FILTER_BAND_SYSTEM_MUTE,
			  &val);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read system mute\n");

	/* Park hardware in Low Power Bypass (GPIO2=H, RESETb=L) until stream start. */
	regmap_write(es9218p->regmap, ES9218P_AMP_CONFIG,
		     ES9218P_AMP_MODE_CORE_ON);
	gpiod_set_value_cansleep(es9218p->hph_sw_gpio, 1);
	msleep(100);
	gpiod_set_value_cansleep(es9218p->reset_gpio, 1);
	regcache_cache_only(es9218p->regmap, true);

	return devm_snd_soc_register_component(dev, &es9218p_component_driver,
					       &es9218p_dai, 1);
}

static const struct of_device_id es9218p_of_match[] = {
	{ .compatible = "ess,es9218p" },
	{ }
};
MODULE_DEVICE_TABLE(of, es9218p_of_match);

static const struct i2c_device_id es9218p_i2c_id[] = {
	{ "es9218p" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, es9218p_i2c_id);

static struct i2c_driver es9218p_i2c_driver = {
	.driver = {
		.name		= "es9218p",
		.of_match_table	= es9218p_of_match,
	},
	.probe		= es9218p_i2c_probe,
	.id_table	= es9218p_i2c_id,
};
module_i2c_driver(es9218p_i2c_driver);

MODULE_AUTHOR("Lance <Gero3977@gmail.com>");
MODULE_AUTHOR("AnsiOSS <ansioss@posteo.de>");
MODULE_DESCRIPTION("ASoC ES9218P Sabre Hi-Fi DAC/amplifier driver");
MODULE_LICENSE("GPL");
