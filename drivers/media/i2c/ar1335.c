// SPDX-License-Identifier: GPL-2.0
/*
 * onsemi AR1335 image sensor driver
 *
 * Copyright (C) 2026 IMD Technologies Ltd
 *
 * Based on the AR1335 driver from AMD:
 * Copyright (C) 2024 Advanced Micro Devices, Inc.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/container_of.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#include "ccs/ccs-regs.h"

#define AR1335_CHIP_ID				0x0153

#define AR1335_EXTCLK_MIN			(6 * HZ_PER_MHZ)
#define AR1335_EXTCLK_MAX			(48 * HZ_PER_MHZ)
#define AR1335_INIT_EXTCLK_CYCLES		15000

#define AR1335_PLL_MIN				(320 * HZ_PER_MHZ)
#define AR1335_PLL_MAX				(1200 * HZ_PER_MHZ)
#define AR1335_PRE_PLL_DIV_MAX			63
#define AR1335_PLL_MULT_MIN			32
#define AR1335_PLL_MULT_MAX			254

/* The sensor outputs RAW10 and reads out two pixels per VT pixel clock */
#define AR1335_BPP				10
#define AR1335_VT_PIXELS_PER_CLK		2

/* Pixel array, including the 8 pixel border around the active area */
#define AR1335_NATIVE_WIDTH			4240
#define AR1335_NATIVE_HEIGHT			3152
#define AR1335_PIXEL_ARRAY_LEFT			8
#define AR1335_PIXEL_ARRAY_TOP			8
#define AR1335_PIXEL_ARRAY_WIDTH		4224
#define AR1335_PIXEL_ARRAY_HEIGHT		3136
#define AR1335_ACTIVE_LEFT			16
#define AR1335_ACTIVE_TOP			16
#define AR1335_ACTIVE_WIDTH			4208
#define AR1335_ACTIVE_HEIGHT			3120

/* RAW10 output lines must be a multiple of 16 pixels, windows of 8 */
#define AR1335_WIDTH_MIN			320
#define AR1335_WIDTH_ALIGN			16
#define AR1335_HEIGHT_MIN			8
#define AR1335_HEIGHT_ALIGN			8

#define AR1335_HBLANK_MIN			464
#define AR1335_HBLANK_STEP			2
#define AR1335_LINE_LENGTH_MIN			4672
#define AR1335_LINE_LENGTH_MAX			65532
#define AR1335_VBLANK_MIN			30
#define AR1335_FRAME_LENGTH_MAX			65535
#define AR1335_EXPOSURE_MIN			1
#define AR1335_EXPOSURE_MARGIN			1

/* Analogue gain code: coarse gain in bits 6:4, fine gain in bits 3:0 */
#define AR1335_ANA_GAIN_MIN			0x10
#define AR1335_ANA_GAIN_MAX			0x3f
#define AR1335_ANA_GAIN_DEFAULT			AR1335_ANA_GAIN_MIN

/* Digital gain in 3.6 fixed point */
#define AR1335_DIG_GAIN_MAX			511
#define AR1335_DIG_GAIN_DEFAULT			64

#define AR1335_TEST_DATA_MAX			1023

/* Values for the standard CCS registers */
#define AR1335_CSI_DATA_FORMAT_RAW10		(AR1335_BPP << 8 | AR1335_BPP)
/* Both PLLs are programmed with the same divider and multiplier */
#define AR1335_PLL_PAIR(x)			((x) * 0x0101)

/* Manufacturer specific registers */
#define AR1335_REG_COARSE_INTEGRATION_TIME	CCI_REG16(0x3012)
#define AR1335_REG_ROW_SPEED			CCI_REG16(0x3016)
#define AR1335_ROW_SPEED_OP_SPEED_1		BIT(8)
#define AR1335_ROW_SPEED_RESERVED		BIT(4)
#define AR1335_REG_RESET			CCI_REG16(0x301a)
#define AR1335_RESET_MASK_BAD			BIT(9)
#define AR1335_RESET_LPF_ENABLE			BIT(5)
#define AR1335_RESET_STANDBY			0x0018
#define AR1335_RESET_STREAM			BIT(2)
#define AR1335_RESET_DEFAULTS			(AR1335_RESET_STANDBY | \
						 AR1335_RESET_MASK_BAD | \
						 AR1335_RESET_LPF_ENABLE)
#define AR1335_REG_GLOBAL_GAIN			CCI_REG16(0x305e)
#define AR1335_GLOBAL_GAIN_DIGITAL_SHIFT	7
#define AR1335_REG_HISPI_TEST_MODE		CCI_REG16(0x3066)
#define AR1335_HISPI_LANE_MASK(n)		GENMASK(5 + (n), 6)
#define AR1335_HISPI_TEST_MODE_LP11		BIT(2)
#define AR1335_REG_TEST_PATTERN_MODE		CCI_REG16(0x3070)
#define AR1335_REG_TEST_DATA_RED		CCI_REG16(0x3072)
#define AR1335_REG_TEST_DATA_GREENR		CCI_REG16(0x3074)
#define AR1335_REG_TEST_DATA_BLUE		CCI_REG16(0x3076)
#define AR1335_REG_TEST_DATA_GREENB		CCI_REG16(0x3078)
#define AR1335_REG_SERIAL_FORMAT		CCI_REG16(0x31ae)
#define AR1335_SERIAL_FORMAT_MIPI		0x0200
#define AR1335_REG_FRAME_PREAMBLE		CCI_REG16(0x31b0)
#define AR1335_REG_LINE_PREAMBLE		CCI_REG16(0x31b2)
#define AR1335_REG_MIPI_TIMING_0		CCI_REG16(0x31b4)
#define AR1335_REG_MIPI_TIMING_1		CCI_REG16(0x31b6)
#define AR1335_REG_MIPI_TIMING_2		CCI_REG16(0x31b8)
#define AR1335_REG_MIPI_TIMING_3		CCI_REG16(0x31ba)
#define AR1335_REG_MIPI_TIMING_4		CCI_REG16(0x31bc)
#define AR1335_REG_HISPI_CONTROL_STATUS		CCI_REG16(0x31c6)

/* Recommended MIPI timing for a 1104 Mbps lane rate */
static const struct cci_reg_sequence ar1335_init_regs[] = {
	{ AR1335_REG_FRAME_PREAMBLE, 0x005c },
	{ AR1335_REG_LINE_PREAMBLE, 0x002d },
	{ AR1335_REG_MIPI_TIMING_0, 0x2412 },
	{ AR1335_REG_MIPI_TIMING_1, 0x142a },
	{ AR1335_REG_MIPI_TIMING_2, 0x2413 },
	{ AR1335_REG_MIPI_TIMING_3, 0x1c70 },
	{ AR1335_REG_MIPI_TIMING_4, 0x868b },
	{ CCS_R_CSI_DATA_FORMAT, AR1335_CSI_DATA_FORMAT_RAW10 },
};

/* In power up order */
static const char * const ar1335_supply_names[] = {
	"vddio",
	"vdd",
	"vaa",
};

/* The MIPI timing above is only valid around this link frequency */
static const s64 ar1335_link_freq_menu[] = {
	550 * HZ_PER_MHZ,
};

static const u32 ar1335_mbus_codes[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
};

static const char * const ar1335_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"100% Color Bars",
	"Fade to Gray Color Bars",
	"Walking 1s (10-bit)",
	"Walking 1s (8-bit)",
};

static const u16 ar1335_test_pattern_val[] = {
	0x000, 0x001, 0x002, 0x003, 0x100, 0x101,
};

struct ar1335 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *extclk;
	unsigned long extclk_freq;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ar1335_supply_names)];
	struct gpio_desc *reset_gpio;
	unsigned int lanes;
	unsigned long link_freq_bitmap;
	u16 pll_pre_div;
	u16 pll_mult;
	u64 pixel_rate;

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *analogue_gain;
	struct v4l2_ctrl *digital_gain;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct ar1335 *to_ar1335(struct v4l2_subdev *sd)
{
	return container_of_const(sd, struct ar1335, sd);
}

/* The Bayer order follows the flips */
static u32 ar1335_get_mbus_code(struct ar1335 *ar1335)
{
	unsigned int index = (ar1335->vflip->val << 1) | ar1335->hflip->val;

	return ar1335_mbus_codes[index];
}

/* Pick the PLL dividers for a VCO of twice the link frequency */
static int ar1335_calc_pll(struct ar1335 *ar1335, s64 link_freq)
{
	u64 vco = 2 * link_freq;
	u64 best = AR1335_PLL_MAX + 1;
	unsigned int div;

	for (div = 1; div <= AR1335_PRE_PLL_DIV_MAX; div++) {
		u64 mult = DIV_ROUND_UP_ULL(vco * div, ar1335->extclk_freq);
		u64 pll = ar1335->extclk_freq * mult;

		if (mult < AR1335_PLL_MULT_MIN)
			continue;
		if (mult > AR1335_PLL_MULT_MAX)
			break;
		if (pll < (u64)AR1335_PLL_MIN * div)
			continue;
		if (pll > (u64)AR1335_PLL_MAX * div)
			break;

		pll = DIV_ROUND_UP_ULL(pll, div);
		if (pll < best) {
			best = pll;
			ar1335->pll_pre_div = div;
			ar1335->pll_mult = mult;
		}
	}

	if (best > AR1335_PLL_MAX)
		return -EINVAL;

	/* VT clock is PLL / (bpp / 2), slowed down on 2 lanes */
	ar1335->pixel_rate = DIV_ROUND_CLOSEST_ULL((u64)ar1335->extclk_freq *
						   ar1335->pll_mult *
						   AR1335_VT_PIXELS_PER_CLK,
						   ar1335->pll_pre_div *
						   (AR1335_BPP / 2) *
						   (4 / ar1335->lanes));

	return 0;
}

static unsigned int ar1335_hblank_min(u32 width)
{
	return max(AR1335_HBLANK_MIN, AR1335_LINE_LENGTH_MIN - width);
}

static void ar1335_get_crop(u32 width, u32 height, struct v4l2_rect *crop)
{
	crop->width = width;
	crop->height = height;
	crop->left = AR1335_PIXEL_ARRAY_LEFT +
		     (AR1335_PIXEL_ARRAY_WIDTH - width) / 2;
	crop->top = AR1335_PIXEL_ARRAY_TOP +
		    (AR1335_PIXEL_ARRAY_HEIGHT - height) / 2;
}

static int ar1335_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ar1335 *ar1335 = container_of_const(ctrl->handler, struct ar1335,
						   ctrl_handler);
	struct v4l2_subdev_state *state;
	struct v4l2_mbus_framefmt *format;
	int ret = 0;

	state = v4l2_subdev_get_locked_active_state(&ar1335->sd);
	format = v4l2_subdev_state_get_format(state, 0);

	switch (ctrl->id) {
	case V4L2_CID_VBLANK: {
		int exposure_max = format->height + ctrl->val -
				   AR1335_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(ar1335->exposure,
					       ar1335->exposure->minimum,
					       exposure_max,
					       ar1335->exposure->step,
					       exposure_max);
		if (ret)
			return ret;
		break;
	}
	case V4L2_CID_HFLIP:
		/* Keep the format code in step with the Bayer order */
		format->code = ar1335_get_mbus_code(ar1335);
		break;
	}

	if (!pm_runtime_get_if_active(ar1335->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(ar1335->regmap, AR1335_REG_GLOBAL_GAIN,
			  ar1335->digital_gain->val <<
			  AR1335_GLOBAL_GAIN_DIGITAL_SHIFT |
			  ar1335->analogue_gain->val, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(ar1335->regmap, AR1335_REG_COARSE_INTEGRATION_TIME,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_HBLANK:
		cci_write(ar1335->regmap, CCS_R_LINE_LENGTH_PCK,
			  format->width + ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(ar1335->regmap, CCS_R_FRAME_LENGTH_LINES,
			  format->height + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
		cci_write(ar1335->regmap, CCS_R_IMAGE_ORIENTATION,
			  (ar1335->hflip->val ?
			   CCS_IMAGE_ORIENTATION_HORIZONTAL_MIRROR : 0) |
			  (ar1335->vflip->val ?
			   CCS_IMAGE_ORIENTATION_VERTICAL_FLIP : 0), &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(ar1335->regmap, AR1335_REG_TEST_PATTERN_MODE,
			  ar1335_test_pattern_val[ctrl->val], &ret);
		break;
	case V4L2_CID_TEST_PATTERN_RED:
		cci_write(ar1335->regmap, AR1335_REG_TEST_DATA_RED,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN_GREENR:
		cci_write(ar1335->regmap, AR1335_REG_TEST_DATA_GREENR,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN_BLUE:
		cci_write(ar1335->regmap, AR1335_REG_TEST_DATA_BLUE,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN_GREENB:
		cci_write(ar1335->regmap, AR1335_REG_TEST_DATA_GREENB,
			  ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(ar1335->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ar1335_ctrl_ops = {
	.s_ctrl = ar1335_set_ctrl,
};

static int ar1335_init_controls(struct ar1335 *ar1335)
{
	struct v4l2_ctrl_handler *hdl = &ar1335->ctrl_handler;
	const struct v4l2_ctrl_ops *ops = &ar1335_ctrl_ops;
	struct v4l2_fwnode_device_properties props;
	unsigned int hblank_min, exposure_max;
	struct v4l2_ctrl *link_freq;
	int ret;

	ret = v4l2_fwnode_device_parse(ar1335->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 16);

	ar1335->analogue_gain = v4l2_ctrl_new_std(hdl, ops,
						  V4L2_CID_ANALOGUE_GAIN,
						  AR1335_ANA_GAIN_MIN,
						  AR1335_ANA_GAIN_MAX, 1,
						  AR1335_ANA_GAIN_DEFAULT);
	ar1335->digital_gain = v4l2_ctrl_new_std(hdl, ops,
						 V4L2_CID_DIGITAL_GAIN, 0,
						 AR1335_DIG_GAIN_MAX, 1,
						 AR1335_DIG_GAIN_DEFAULT);

	exposure_max = AR1335_ACTIVE_HEIGHT + AR1335_VBLANK_MIN -
		       AR1335_EXPOSURE_MARGIN;
	ar1335->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE,
					     AR1335_EXPOSURE_MIN, exposure_max,
					     1, exposure_max);

	hblank_min = ar1335_hblank_min(AR1335_ACTIVE_WIDTH);
	ar1335->hblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HBLANK,
					   hblank_min,
					   AR1335_LINE_LENGTH_MAX -
					   AR1335_ACTIVE_WIDTH,
					   AR1335_HBLANK_STEP, hblank_min);
	ar1335->vblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VBLANK,
					   AR1335_VBLANK_MIN,
					   AR1335_FRAME_LENGTH_MAX -
					   AR1335_ACTIVE_HEIGHT, 1,
					   AR1335_VBLANK_MIN);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
					   ARRAY_SIZE(ar1335_link_freq_menu) -
					   1, __ffs(ar1335->link_freq_bitmap),
					   ar1335_link_freq_menu);
	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, ar1335->pixel_rate,
			  ar1335->pixel_rate, 1, ar1335->pixel_rate);

	ar1335->hflip = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	ar1335->vflip = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VFLIP, 0, 1, 1, 0);

	v4l2_ctrl_new_std_menu_items(hdl, ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(ar1335_test_pattern_menu) - 1,
				     0, 0, ar1335_test_pattern_menu);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_TEST_PATTERN_RED, 0,
			  AR1335_TEST_DATA_MAX, 1, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_TEST_PATTERN_GREENR, 0,
			  AR1335_TEST_DATA_MAX, 1, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_TEST_PATTERN_BLUE, 0,
			  AR1335_TEST_DATA_MAX, 1, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_TEST_PATTERN_GREENB, 0,
			  AR1335_TEST_DATA_MAX, 1, 0);

	v4l2_ctrl_new_fwnode_properties(hdl, ops, &props);

	if (hdl->error)
		return v4l2_ctrl_handler_free(hdl);

	link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ar1335->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;
	ar1335->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	/* Each pair shares a register */
	v4l2_ctrl_cluster(2, &ar1335->analogue_gain);
	v4l2_ctrl_cluster(2, &ar1335->hflip);

	ar1335->sd.ctrl_handler = hdl;

	return 0;
}

static int ar1335_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ar1335 *ar1335 = to_ar1335(sd);
	unsigned int i;
	int ret;

	/* Bring up 1.8 V, then 1.2 V and 2.7 V, at least 1 ms apart */
	for (i = 0; i < ARRAY_SIZE(ar1335->supplies); i++) {
		ret = regulator_enable(ar1335->supplies[i].consumer);
		if (ret) {
			dev_err(dev, "failed to enable %s supply: %d\n",
				ar1335->supplies[i].supply, ret);
			goto err_regulators;
		}

		fsleep(1000);
	}

	ret = clk_prepare_enable(ar1335->extclk);
	if (ret) {
		dev_err(dev, "failed to enable extclk: %d\n", ret);
		goto err_regulators;
	}

	fsleep(1000);
	gpiod_set_value_cansleep(ar1335->reset_gpio, 0);

	/* Wait for the internal initialisation, then 1 ms before using I2C */
	fsleep(1000 + DIV_ROUND_UP_ULL((u64)AR1335_INIT_EXTCLK_CYCLES *
				       USEC_PER_SEC, ar1335->extclk_freq));

	/* Hold the lanes in LP-11 until streaming starts */
	ret = cci_multi_reg_write(ar1335->regmap, ar1335_init_regs,
				  ARRAY_SIZE(ar1335_init_regs), NULL);
	cci_write(ar1335->regmap, AR1335_REG_SERIAL_FORMAT,
		  AR1335_SERIAL_FORMAT_MIPI | ar1335->lanes, &ret);
	cci_write(ar1335->regmap, AR1335_REG_HISPI_TEST_MODE,
		  AR1335_HISPI_LANE_MASK(ar1335->lanes) |
		  AR1335_HISPI_TEST_MODE_LP11, &ret);
	cci_write(ar1335->regmap, AR1335_REG_ROW_SPEED,
		  AR1335_ROW_SPEED_OP_SPEED_1 | AR1335_ROW_SPEED_RESERVED |
		  (4 / ar1335->lanes), &ret);
	if (ret)
		goto err_clk;

	return 0;

err_clk:
	gpiod_set_value_cansleep(ar1335->reset_gpio, 1);
	clk_disable_unprepare(ar1335->extclk);
err_regulators:
	while (i--)
		regulator_disable(ar1335->supplies[i].consumer);

	return ret;
}

static int ar1335_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ar1335 *ar1335 = to_ar1335(sd);

	gpiod_set_value_cansleep(ar1335->reset_gpio, 1);
	clk_disable_unprepare(ar1335->extclk);

	/* Turn 1.8 V off last */
	regulator_bulk_disable(ARRAY_SIZE(ar1335->supplies), ar1335->supplies);

	return 0;
}

static int ar1335_set_framefmt(struct ar1335 *ar1335,
			       struct v4l2_subdev_state *state)
{
	const struct v4l2_mbus_framefmt *format;
	const struct v4l2_rect *crop;
	int ret = 0;

	format = v4l2_subdev_state_get_format(state, 0);
	crop = v4l2_subdev_state_get_crop(state, 0);

	cci_write(ar1335->regmap, CCS_R_X_ADDR_START, crop->left, &ret);
	cci_write(ar1335->regmap, CCS_R_Y_ADDR_START, crop->top, &ret);
	cci_write(ar1335->regmap, CCS_R_X_ADDR_END,
		  crop->left + crop->width - 1, &ret);
	cci_write(ar1335->regmap, CCS_R_Y_ADDR_END,
		  crop->top + crop->height - 1, &ret);
	cci_write(ar1335->regmap, CCS_R_X_OUTPUT_SIZE, format->width,
		  &ret);
	cci_write(ar1335->regmap, CCS_R_Y_OUTPUT_SIZE, format->height,
		  &ret);

	return ret;
}

static int ar1335_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct ar1335 *ar1335 = to_ar1335(sd);
	int ret;

	ret = pm_runtime_resume_and_get(ar1335->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(ar1335->regmap, AR1335_REG_RESET,
			AR1335_RESET_DEFAULTS, NULL);
	cci_write(ar1335->regmap, CCS_R_VT_PIX_CLK_DIV, AR1335_BPP / 2,
		  &ret);
	cci_write(ar1335->regmap, CCS_R_VT_SYS_CLK_DIV, 1, &ret);
	cci_write(ar1335->regmap, CCS_R_PRE_PLL_CLK_DIV,
		  AR1335_PLL_PAIR(ar1335->pll_pre_div), &ret);
	cci_write(ar1335->regmap, CCS_R_PLL_MULTIPLIER,
		  AR1335_PLL_PAIR(ar1335->pll_mult), &ret);
	cci_write(ar1335->regmap, CCS_R_OP_PIX_CLK_DIV, AR1335_BPP, &ret);
	cci_write(ar1335->regmap, CCS_R_OP_SYS_CLK_DIV, 1, &ret);
	if (ret)
		goto err_rpm_put;

	ret = ar1335_set_framefmt(ar1335, state);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(ar1335->sd.ctrl_handler);
	if (ret)
		goto err_rpm_put;

	/* Leave LP-11 and start streaming */
	ret = cci_write(ar1335->regmap, AR1335_REG_HISPI_CONTROL_STATUS, 0,
			NULL);
	cci_write(ar1335->regmap, AR1335_REG_RESET,
		  AR1335_RESET_DEFAULTS | AR1335_RESET_STREAM, &ret);
	if (ret)
		goto err_rpm_put;

	/* The flips cannot change while streaming */
	__v4l2_ctrl_grab(ar1335->hflip, true);
	__v4l2_ctrl_grab(ar1335->vflip, true);

	return 0;

err_rpm_put:
	pm_runtime_put_autosuspend(ar1335->dev);

	return ret;
}

static int ar1335_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ar1335 *ar1335 = to_ar1335(sd);
	int ret;

	ret = cci_write(ar1335->regmap, AR1335_REG_RESET,
			AR1335_RESET_DEFAULTS, NULL);

	__v4l2_ctrl_grab(ar1335->hflip, false);
	__v4l2_ctrl_grab(ar1335->vflip, false);

	pm_runtime_put_autosuspend(ar1335->dev);

	return ret;
}

static int ar1335_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct ar1335 *ar1335 = to_ar1335(sd);

	if (code->index)
		return -EINVAL;

	code->code = ar1335_get_mbus_code(ar1335);

	return 0;
}

static int ar1335_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct ar1335 *ar1335 = to_ar1335(sd);

	if (fse->index || fse->code != ar1335_get_mbus_code(ar1335))
		return -EINVAL;

	fse->min_width = AR1335_WIDTH_MIN;
	fse->max_width = AR1335_PIXEL_ARRAY_WIDTH;
	fse->min_height = AR1335_HEIGHT_MIN;
	fse->max_height = AR1335_PIXEL_ARRAY_HEIGHT;

	return 0;
}

static int ar1335_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct ar1335 *ar1335 = to_ar1335(sd);
	struct v4l2_mbus_framefmt *format;
	unsigned int hblank_min;
	int exposure_max;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	fmt->format.width = clamp(ALIGN(fmt->format.width, AR1335_WIDTH_ALIGN),
				  AR1335_WIDTH_MIN, AR1335_PIXEL_ARRAY_WIDTH);
	fmt->format.height = clamp(ALIGN(fmt->format.height,
					 AR1335_HEIGHT_ALIGN),
				   AR1335_HEIGHT_MIN,
				   AR1335_PIXEL_ARRAY_HEIGHT);
	fmt->format.code = ar1335_get_mbus_code(ar1335);
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		hblank_min = ar1335_hblank_min(fmt->format.width);
		ret = __v4l2_ctrl_modify_range(ar1335->hblank, hblank_min,
					       AR1335_LINE_LENGTH_MAX -
					       fmt->format.width,
					       AR1335_HBLANK_STEP, hblank_min);
		if (ret)
			return ret;

		ret = __v4l2_ctrl_s_ctrl(ar1335->hblank, hblank_min);
		if (ret)
			return ret;

		ret = __v4l2_ctrl_modify_range(ar1335->vblank,
					       AR1335_VBLANK_MIN,
					       AR1335_FRAME_LENGTH_MAX -
					       fmt->format.height, 1,
					       AR1335_VBLANK_MIN);
		if (ret)
			return ret;

		ret = __v4l2_ctrl_s_ctrl(ar1335->vblank, AR1335_VBLANK_MIN);
		if (ret)
			return ret;

		exposure_max = fmt->format.height + AR1335_VBLANK_MIN -
			       AR1335_EXPOSURE_MARGIN;
		ret = __v4l2_ctrl_modify_range(ar1335->exposure,
					       AR1335_EXPOSURE_MIN,
					       exposure_max, 1, exposure_max);
		if (ret)
			return ret;
	}

	format = v4l2_subdev_state_get_format(state, 0);
	*format = fmt->format;
	ar1335_get_crop(format->width, format->height,
			v4l2_subdev_state_get_crop(state, 0));

	return 0;
}

static int ar1335_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = AR1335_NATIVE_WIDTH;
		sel->r.height = AR1335_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = AR1335_PIXEL_ARRAY_LEFT;
		sel->r.top = AR1335_PIXEL_ARRAY_TOP;
		sel->r.width = AR1335_PIXEL_ARRAY_WIDTH;
		sel->r.height = AR1335_PIXEL_ARRAY_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = AR1335_ACTIVE_LEFT;
		sel->r.top = AR1335_ACTIVE_TOP;
		sel->r.width = AR1335_ACTIVE_WIDTH;
		sel->r.height = AR1335_ACTIVE_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int ar1335_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = AR1335_ACTIVE_WIDTH,
			.height = AR1335_ACTIVE_HEIGHT,
		},
	};

	return ar1335_set_pad_format(sd, NULL, state, &fmt);
}

static const struct v4l2_subdev_core_ops ar1335_core_ops = {
	.log_status = v4l2_ctrl_subdev_log_status,
};

static const struct v4l2_subdev_video_ops ar1335_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ar1335_pad_ops = {
	.enum_mbus_code = ar1335_enum_mbus_code,
	.enum_frame_size = ar1335_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ar1335_set_pad_format,
	.get_selection = ar1335_get_selection,
	.enable_streams = ar1335_enable_streams,
	.disable_streams = ar1335_disable_streams,
};

static const struct v4l2_subdev_ops ar1335_subdev_ops = {
	.core = &ar1335_core_ops,
	.video = &ar1335_video_ops,
	.pad = &ar1335_pad_ops,
};

static const struct v4l2_subdev_internal_ops ar1335_internal_ops = {
	.init_state = ar1335_init_state,
};

static int ar1335_identify_module(struct ar1335 *ar1335)
{
	u64 chip_id;
	int ret;

	ret = cci_read(ar1335->regmap, CCS_R_MODULE_MODEL_ID, &chip_id, NULL);
	if (ret)
		return dev_err_probe(ar1335->dev, ret,
				     "failed to read chip id\n");

	if (chip_id != AR1335_CHIP_ID)
		return dev_err_probe(ar1335->dev, -ENODEV,
				     "chip id mismatch: 0x%04x != 0x%04llx\n",
				     AR1335_CHIP_ID, chip_id);

	return 0;
}

static int ar1335_parse_endpoint(struct ar1335 *ar1335)
{
	struct v4l2_fwnode_endpoint ep = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *endpoint;
	int ret;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(ar1335->dev),
						   0, 0, 0);
	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep);
	fwnode_handle_put(endpoint);
	if (ret)
		return dev_err_probe(ar1335->dev, ret,
				     "failed to parse endpoint\n");

	ar1335->lanes = ep.bus.mipi_csi2.num_data_lanes;
	if (ar1335->lanes != 2 && ar1335->lanes != 4) {
		v4l2_fwnode_endpoint_free(&ep);
		return dev_err_probe(ar1335->dev, -EINVAL,
				     "only 2 or 4 data lanes are supported\n");
	}

	ret = v4l2_link_freq_to_bitmap(ar1335->dev, ep.link_frequencies,
				       ep.nr_of_link_frequencies,
				       ar1335_link_freq_menu,
				       ARRAY_SIZE(ar1335_link_freq_menu),
				       &ar1335->link_freq_bitmap);
	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int ar1335_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ar1335 *ar1335;
	unsigned int i;
	s64 link_freq;
	int ret;

	ar1335 = devm_kzalloc_obj(dev, *ar1335);
	if (!ar1335)
		return -ENOMEM;

	ar1335->dev = dev;
	v4l2_i2c_subdev_init(&ar1335->sd, client, &ar1335_subdev_ops);

	ret = ar1335_parse_endpoint(ar1335);
	if (ret)
		return ret;

	ar1335->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ar1335->regmap))
		return dev_err_probe(dev, PTR_ERR(ar1335->regmap),
				     "failed to initialize CCI\n");

	ar1335->extclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(ar1335->extclk))
		return dev_err_probe(dev, PTR_ERR(ar1335->extclk),
				     "failed to get extclk\n");

	ar1335->extclk_freq = clk_get_rate(ar1335->extclk);
	if (ar1335->extclk_freq < AR1335_EXTCLK_MIN ||
	    ar1335->extclk_freq > AR1335_EXTCLK_MAX)
		return dev_err_probe(dev, -EINVAL,
				     "extclk frequency %lu Hz not supported\n",
				     ar1335->extclk_freq);

	link_freq = ar1335_link_freq_menu[__ffs(ar1335->link_freq_bitmap)];
	ret = ar1335_calc_pll(ar1335, link_freq);
	if (ret)
		return dev_err_probe(dev, ret,
				     "no PLL setting for the link frequency\n");

	for (i = 0; i < ARRAY_SIZE(ar1335->supplies); i++)
		ar1335->supplies[i].supply = ar1335_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ar1335->supplies),
				      ar1335->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	ar1335->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(ar1335->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ar1335->reset_gpio),
				     "failed to get reset gpio\n");

	ret = ar1335_power_on(dev);
	if (ret)
		return ret;

	ret = ar1335_identify_module(ar1335);
	if (ret)
		goto err_power_off;

	ret = ar1335_init_controls(ar1335);
	if (ret)
		goto err_power_off;

	ar1335->sd.internal_ops = &ar1335_internal_ops;
	ar1335->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ar1335->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ar1335->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&ar1335->sd.entity, 1, &ar1335->pad);
	if (ret)
		goto err_free_ctrls;

	ar1335->sd.state_lock = ar1335->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&ar1335->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init subdev\n");
		goto err_entity_cleanup;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&ar1335->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto err_subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

err_subdev_cleanup:
	v4l2_subdev_cleanup(&ar1335->sd);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
err_entity_cleanup:
	media_entity_cleanup(&ar1335->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&ar1335->ctrl_handler);
err_power_off:
	ar1335_power_off(dev);

	return ret;
}

static void ar1335_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ar1335 *ar1335 = to_ar1335(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ar1335->ctrl_handler);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev)) {
		ar1335_power_off(&client->dev);
		pm_runtime_set_suspended(&client->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(ar1335_pm_ops, ar1335_power_off,
				 ar1335_power_on, NULL);

static const struct of_device_id ar1335_of_match[] = {
	{ .compatible = "onnn,ar1335" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ar1335_of_match);

static struct i2c_driver ar1335_i2c_driver = {
	.driver = {
		.name = "ar1335",
		.of_match_table = ar1335_of_match,
		.pm = pm_ptr(&ar1335_pm_ops),
	},
	.probe = ar1335_probe,
	.remove = ar1335_remove,
};
module_i2c_driver(ar1335_i2c_driver);

MODULE_AUTHOR("William Bright <william.bright@imd-tec.com>");
MODULE_DESCRIPTION("onsemi AR1335 image sensor driver");
MODULE_LICENSE("GPL");
