// SPDX-License-Identifier: GPL-2.0-only
/*
 * Espressif ESP32-S31 on-chip temperature sensor.
 *
 * The sensor delivers an 8-bit code in TSENS_OUT. With the factors of
 * ESP-IDF (temperature_sensor_ll.h), the same as in the technical reference
 * manual, chapter "Temperature Sensor":
 *
 *	T = 0.4386 * OUT - 27.88 * offset - 20.52	(degrees Celsius)
 *
 * offset is the measurement range, -2 to 2, selected by a 4-bit DAC value
 * in an analog register (block I2C_SARADC, register 6) that is reached
 * through the analog I2C master ("regi2c"), not through the bus. ESP-IDF
 * then subtracts a per-chip correction from eFuse (tenths of a degree).
 *
 * The radio libraries use the sensor as well: the PHY powers it up, reads it
 * and selects the range with code of its own in the mask ROM
 * (phy_tsens_temp_read_local, phy_tsens_dac_cal). That code reads the range
 * register before every conversion and moves the range when the result lies
 * outside the range in use. This driver does the same, with the same limits,
 * so either side may move the range and the other follows: the range in use
 * is read before every conversion, and a result outside it selects the range
 * that covers it (as ESP-IDF's temperature_sensor_hal_get_degree() does).
 * Without that the default range ends at code 255, 91 degrees before the
 * eFuse correction.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/hwmon.h>
#include <linux/hwmon-sysfs.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/espressif/esp32s31-crit.h>
#include <linux/soc/espressif/esp32s31-radio.h>
#include <linux/thermal.h>

/* Sensor block */
#define TSENS_CTRL			0x00
#define TSENS_CTRL_OUT			GENMASK(7, 0)
#define TSENS_CTRL_POWER_UP		BIT(22)

/* LP_PERI_CLKRST */
#define LP_PERICLKRST_TSENS_CTRL	0x30
#define LP_TSENS_CLK_EN			BIT(30)
#define LP_TSENS_RST_EN			BIT(31)

/* eFuse */
#define EFUSE_RD_SYS_PART1_DATA4	0x78
#define EFUSE_TEMP_CALIBRATION		GENMASK(9, 0)
#define EFUSE_TEMP_CALIBRATION_SIGN	BIT(9)

/* PMU */
#define PMU_ANA_PERI_PWR_CTRL		0x208
#define PMU_XPD_PERIF_I2C		BIT(30)
#define PMU_RSTB_PERIF_I2C		BIT(31)

/* MODEM_LPCON */
#define MODEM_LPCON_CLK_CONF		0x18
#define MODEM_LPCON_CLK_I2C_MST_EN	BIT(2)

/* Analog I2C master */
#define I2C_ANA_MST_I2C_CTRL(n)		(0x00 + 4 * (n))
#define I2C_ANA_MST_ANA_CONF1		0x1c
#define I2C_ANA_MST_ANA_CONF2		0x20
#define REGI2C_SLAVE_ID			GENMASK(7, 0)
#define REGI2C_ADDR			GENMASK(15, 8)
#define REGI2C_DATA			GENMASK(23, 16)
#define REGI2C_WR			BIT(24)
#define REGI2C_BUSY			BIT(25)
#define REGI2C_CONF1_MASK		GENMASK(23, 0)
#define REGI2C_CONF1_SLAVE_SEL_SHIFT	2
#define REGI2C_CONF2_SLAVE_SEL_SHIFT	4
#define REGI2C_PERIF_BIT		BIT(9)

#define I2C_SARADC			0x69
#define I2C_SARADC_TSENS_DAC		0x06
#define I2C_SARADC_TSENS_DAC_MASK	GENMASK(3, 0)

/* Time for the output to settle after power-up or a range change (ESP-IDF). */
#define TSENS_SETTLE_US			300

struct esp32s31_tsens_range {
	s8 offset;
	u8 dac;
	s16 min, max;	/* degrees Celsius, for the stated accuracy */
};

/* temperature_sensor_attributes[] of ESP-IDF */
static const struct esp32s31_tsens_range esp32s31_tsens_ranges[] = {
	{ -2,  5,  50, 125 },
	{ -1,  7,  20, 100 },
	{  0, 15, -10,  80 },
	{  1, 11, -30,  50 },
	{  2, 10, -40,  20 },
};

#define TSENS_DEFAULT_RANGE		2

struct esp32s31_tsens {
	struct device *dev;
	void __iomem *base;
	void __iomem *regi2c;
	struct regmap *clkrst;
	struct regmap *pmu;
	struct regmap *lpcon;
	struct mutex lock;	/* serialises conversions */
	int calib;		/* eFuse correction, tenths of a degree */
	int range;		/* index of the range last seen or set */
	u8 dac;			/* DAC value last read */
	bool fixed_range;	/* test: the range was written by hand, keep it */
	unsigned int range_changes;
	bool dac_unknown_warned;
};

/*
 * One transfer on the analog I2C master, the sequence of ESP-IDF's
 * regi2c_impl.c for this chip. Caller holds the critical section.
 */
static int esp32s31_regi2c_xfer(struct esp32s31_tsens *t, u8 reg, bool write, u8 *data)
{
	void __iomem *ctrl;
	u32 lpcon, val, cmd;
	int ret;

	/* The master's registers are only accessible with its clock on. */
	regmap_read(t->lpcon, MODEM_LPCON_CLK_CONF, &lpcon);
	if (!(lpcon & MODEM_LPCON_CLK_I2C_MST_EN))
		regmap_write(t->lpcon, MODEM_LPCON_CLK_CONF,
			     lpcon | MODEM_LPCON_CLK_I2C_MST_EN);

	/* Which of the two masters serves the slave, then select the slave. */
	val = readl(t->regi2c + I2C_ANA_MST_ANA_CONF2);
	val &= REGI2C_PERIF_BIT << REGI2C_CONF2_SLAVE_SEL_SHIFT;
	ctrl = t->regi2c + I2C_ANA_MST_I2C_CTRL(val ? 0 : 1);
	writel(~(REGI2C_PERIF_BIT << REGI2C_CONF1_SLAVE_SEL_SHIFT) & REGI2C_CONF1_MASK,
	       t->regi2c + I2C_ANA_MST_ANA_CONF1);

	ret = readl_poll_timeout_atomic(ctrl, val, !(val & REGI2C_BUSY), 1, 500);
	if (ret)
		goto out;
	cmd = FIELD_PREP(REGI2C_SLAVE_ID, I2C_SARADC) | FIELD_PREP(REGI2C_ADDR, reg);
	if (write)
		cmd |= REGI2C_WR | FIELD_PREP(REGI2C_DATA, *data);
	writel(cmd, ctrl);
	ret = readl_poll_timeout_atomic(ctrl, val, !(val & REGI2C_BUSY), 1, 500);
	if (!ret && !write)
		*data = FIELD_GET(REGI2C_DATA, val);
out:
	if (!(lpcon & MODEM_LPCON_CLK_I2C_MST_EN))
		regmap_write(t->lpcon, MODEM_LPCON_CLK_CONF, lpcon);
	return ret;
}

static int esp32s31_tsens_dac_to_range(u8 dac)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(esp32s31_tsens_ranges); i++)
		if (esp32s31_tsens_ranges[i].dac == dac)
			return i;
	return -EINVAL;
}

/* Degrees Celsius before the eFuse correction, as the ranges are stated. */
static int esp32s31_tsens_degrees(u32 raw, int range)
{
	return (4386 * (int)raw - 278800 * esp32s31_tsens_ranges[range].offset -
		205200) / 10000;
}

/* The range for a temperature outside the range in use: the ROM's choice. */
static int esp32s31_tsens_range_for(int deg)
{
	if (deg >= esp32s31_tsens_ranges[1].max)
		return 0;
	if (deg >= esp32s31_tsens_ranges[2].max)
		return 1;
	if (deg > esp32s31_tsens_ranges[2].min)
		return 2;
	if (deg > esp32s31_tsens_ranges[3].min)
		return 3;
	return 4;
}

/* Caller holds the critical section. */
static int esp32s31_tsens_write_dac(struct esp32s31_tsens *t, u8 dac)
{
	u8 reg;
	int ret;

	ret = esp32s31_regi2c_xfer(t, I2C_SARADC_TSENS_DAC, false, &reg);
	if (ret)
		return ret;
	reg = (reg & ~I2C_SARADC_TSENS_DAC_MASK) | dac;
	return esp32s31_regi2c_xfer(t, I2C_SARADC_TSENS_DAC, true, &reg);
}

/*
 * Power the sensor up the way ESP-IDF's temperature_sensor_power_acquire()
 * does. Only called when it is found powered down, so nobody else is using
 * it. Returns with the default range selected.
 */
static int esp32s31_tsens_power_up(struct esp32s31_tsens *t)
{
	u8 dac;
	u32 pmu;
	int ret;

	esp32s31_crit_enter();

	/* The analog I2C slave that holds the range register. */
	regmap_read(t->pmu, PMU_ANA_PERI_PWR_CTRL, &pmu);
	if ((pmu & (PMU_XPD_PERIF_I2C | PMU_RSTB_PERIF_I2C)) !=
	    (PMU_XPD_PERIF_I2C | PMU_RSTB_PERIF_I2C)) {
		regmap_clear_bits(t->pmu, PMU_ANA_PERI_PWR_CTRL, PMU_RSTB_PERIF_I2C);
		udelay(1);
		regmap_set_bits(t->pmu, PMU_ANA_PERI_PWR_CTRL, PMU_XPD_PERIF_I2C);
		regmap_set_bits(t->pmu, PMU_ANA_PERI_PWR_CTRL, PMU_RSTB_PERIF_I2C);
	}

	regmap_set_bits(t->clkrst, LP_PERICLKRST_TSENS_CTRL, LP_TSENS_CLK_EN);
	regmap_set_bits(t->clkrst, LP_PERICLKRST_TSENS_CTRL, LP_TSENS_RST_EN);
	regmap_clear_bits(t->clkrst, LP_PERICLKRST_TSENS_CTRL, LP_TSENS_RST_EN);

	writel(readl(t->base + TSENS_CTRL) | TSENS_CTRL_POWER_UP, t->base + TSENS_CTRL);

	dac = esp32s31_tsens_ranges[TSENS_DEFAULT_RANGE].dac;
	ret = esp32s31_tsens_write_dac(t, dac);

	esp32s31_crit_exit();

	if (ret)
		return ret;
	t->dac = dac;
	t->range = TSENS_DEFAULT_RANGE;
	usleep_range(TSENS_SETTLE_US, 2 * TSENS_SETTLE_US);
	return 0;
}

/* One reading of the range and the code. Updates t->dac and t->range. */
static int esp32s31_tsens_sample(struct esp32s31_tsens *t, u32 *raw)
{
	u32 ctrl;
	u8 reg;
	int ret, range;

	ctrl = readl(t->base + TSENS_CTRL);
	if (!(ctrl & TSENS_CTRL_POWER_UP)) {
		/* Never powered, or the radio switched it off. */
		ret = esp32s31_tsens_power_up(t);
		if (ret)
			return ret;
	}

	/*
	 * Range and code are read in one critical section, so the pair is
	 * consistent even if the PHY changes the range.
	 */
	esp32s31_crit_enter();
	ret = esp32s31_regi2c_xfer(t, I2C_SARADC_TSENS_DAC, false, &reg);
	ctrl = readl(t->base + TSENS_CTRL);
	esp32s31_crit_exit();

	if (ret) {
		dev_warn_ratelimited(t->dev, "range register not readable (%d)\n", ret);
		return ret;
	}
	t->dac = FIELD_GET(I2C_SARADC_TSENS_DAC_MASK, reg);
	range = esp32s31_tsens_dac_to_range(t->dac);
	if (range < 0) {
		if (!t->dac_unknown_warned)
			dev_warn(t->dev, "unknown range setting %u, assuming offset %d\n",
				 t->dac, esp32s31_tsens_ranges[t->range].offset);
		t->dac_unknown_warned = true;
	} else {
		t->range = range;
	}
	*raw = FIELD_GET(TSENS_CTRL_OUT, ctrl);
	return 0;
}

/*
 * Returns the raw code and updates t->dac and t->range. A result outside the
 * range in use moves the range and is taken again.
 */
static int esp32s31_tsens_convert(struct esp32s31_tsens *t, u32 *raw)
{
	int ret, deg, range;

	ret = esp32s31_tsens_sample(t, raw);
	if (ret || t->fixed_range)
		return ret;
	deg = esp32s31_tsens_degrees(*raw, t->range);
	if (deg >= esp32s31_tsens_ranges[t->range].min &&
	    deg <= esp32s31_tsens_ranges[t->range].max)
		return 0;
	range = esp32s31_tsens_range_for(deg);
	if (range == t->range)
		return 0;

	esp32s31_crit_enter();
	ret = esp32s31_tsens_write_dac(t, esp32s31_tsens_ranges[range].dac);
	esp32s31_crit_exit();
	if (ret)
		return ret;
	dev_dbg(t->dev, "code %u is %d C: range offset %d to %d\n", *raw, deg,
		esp32s31_tsens_ranges[t->range].offset, esp32s31_tsens_ranges[range].offset);
	t->range_changes++;
	usleep_range(TSENS_SETTLE_US, 2 * TSENS_SETTLE_US);
	return esp32s31_tsens_sample(t, raw);
}

/* Millidegrees Celsius, eFuse correction applied. */
static int esp32s31_tsens_millicelsius(struct esp32s31_tsens *t, long *val)
{
	u32 raw;
	int ret;

	mutex_lock(&t->lock);
	ret = esp32s31_tsens_convert(t, &raw);
	if (!ret)
		/*
		 * (4386 * OUT - 278800 * offset - 205200) / 10000 degrees and
		 * minus calib / 10 degrees, in millidegrees. ESP-IDF rounds
		 * the first term to whole degrees; this does not.
		 */
		*val = (4386 * (long)raw -
			278800L * esp32s31_tsens_ranges[t->range].offset -
			205200) / 10 - 100 * t->calib;
	mutex_unlock(&t->lock);
	return ret;
}

static int esp32s31_tsens_read(struct device *dev, enum hwmon_sensor_types type,
			       u32 attr, int channel, long *val)
{
	if (type != hwmon_temp || attr != hwmon_temp_input)
		return -EOPNOTSUPP;
	return esp32s31_tsens_millicelsius(dev_get_drvdata(dev), val);
}

static int esp32s31_tsens_get_temp(struct thermal_zone_device *tz, int *temp)
{
	long val;
	int ret = esp32s31_tsens_millicelsius(thermal_zone_device_priv(tz), &val);

	if (!ret)
		*temp = val;
	return ret;
}

/*
 * Critical trip. An orderly poweroff does not cut the supply of these
 * boards and takes seconds, so the radio, the one large source of heat that
 * software controls, is switched off first. Then the kernel's default: an
 * orderly poweroff, which ends with both CPUs waiting for an interrupt that
 * does not come.
 */
static void esp32s31_tsens_critical(struct thermal_zone_device *tz)
{
	esp32s31_radio_thermal_off();
	thermal_zone_device_critical(tz);
}

static const struct thermal_zone_device_ops esp32s31_tsens_tz_ops = {
	.get_temp = esp32s31_tsens_get_temp,
	.critical = esp32s31_tsens_critical,
};

static umode_t esp32s31_tsens_is_visible(const void *data, enum hwmon_sensor_types type,
					 u32 attr, int channel)
{
	return type == hwmon_temp && attr == hwmon_temp_input ? 0444 : 0;
}

static const struct hwmon_channel_info * const esp32s31_tsens_info[] = {
	HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT),
	NULL
};

static const struct hwmon_ops esp32s31_tsens_ops = {
	.is_visible = esp32s31_tsens_is_visible,
	.read = esp32s31_tsens_read,
};

static const struct hwmon_chip_info esp32s31_tsens_chip_info = {
	.ops = &esp32s31_tsens_ops,
	.info = esp32s31_tsens_info,
};

/* The raw code and the range setting, for checking the conversion. */
static ssize_t raw_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct esp32s31_tsens *t = dev_get_drvdata(dev);
	u32 raw;
	int ret;

	mutex_lock(&t->lock);
	ret = esp32s31_tsens_convert(t, &raw);
	if (!ret)
		ret = sysfs_emit(buf, "%u %u %d %d %u%s\n", raw, t->dac,
				 esp32s31_tsens_ranges[t->range].offset, t->calib,
				 t->range_changes, t->fixed_range ? " fixed" : "");
	mutex_unlock(&t->lock);
	return ret;
}

/*
 * For checking the ranges against each other: an offset (-2 to 2) selects
 * that range and keeps it, "auto" gives the choice back to the driver. The
 * PHY may still move a fixed range; the driver then follows it.
 */
static ssize_t raw_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct esp32s31_tsens *t = dev_get_drvdata(dev);
	int offset, i, ret = -EINVAL;
	u32 raw;

	mutex_lock(&t->lock);
	if (sysfs_streq(buf, "auto")) {
		t->fixed_range = false;
		ret = 0;
	} else if (!kstrtoint(buf, 10, &offset)) {
		for (i = 0; i < ARRAY_SIZE(esp32s31_tsens_ranges); i++) {
			if (esp32s31_tsens_ranges[i].offset != offset)
				continue;
			/* Powers the sensor up if need be. */
			ret = esp32s31_tsens_sample(t, &raw);
			if (ret)
				break;
			esp32s31_crit_enter();
			ret = esp32s31_tsens_write_dac(t, esp32s31_tsens_ranges[i].dac);
			esp32s31_crit_exit();
			if (!ret) {
				t->fixed_range = true;
				usleep_range(TSENS_SETTLE_US, 2 * TSENS_SETTLE_US);
			}
			break;
		}
	}
	mutex_unlock(&t->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(raw);

static struct attribute *esp32s31_tsens_attrs[] = {
	&dev_attr_raw.attr,
	NULL
};
ATTRIBUTE_GROUPS(esp32s31_tsens);

static int esp32s31_tsens_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct esp32s31_tsens *t;
	struct regmap *efuse;
	struct resource *res;
	struct thermal_zone_device *tz;
	struct device *hwmon;
	u32 ctrl, clk, pmu, val, raw;
	int ret;

	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->dev = dev;
	t->range = TSENS_DEFAULT_RANGE;
	mutex_init(&t->lock);

	t->base = devm_platform_ioremap_resource_byname(pdev, "tsens");
	if (IS_ERR(t->base))
		return PTR_ERR(t->base);
	/* Shared with the radio libraries: mapped, not claimed. */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "regi2c");
	if (!res)
		return -EINVAL;
	t->regi2c = devm_ioremap(dev, res->start, resource_size(res));
	if (!t->regi2c)
		return -ENOMEM;

	t->clkrst = syscon_regmap_lookup_by_phandle(np, "esp,lp-peri-clkrst");
	if (IS_ERR(t->clkrst))
		return dev_err_probe(dev, PTR_ERR(t->clkrst), "no LP_PERI_CLKRST\n");
	t->pmu = syscon_regmap_lookup_by_phandle(np, "esp,pmu");
	if (IS_ERR(t->pmu))
		return dev_err_probe(dev, PTR_ERR(t->pmu), "no PMU\n");
	t->lpcon = syscon_regmap_lookup_by_phandle(np, "esp,modem-lpcon");
	if (IS_ERR(t->lpcon))
		return dev_err_probe(dev, PTR_ERR(t->lpcon), "no MODEM_LPCON\n");
	efuse = syscon_regmap_lookup_by_phandle(np, "esp,efuse");
	if (IS_ERR(efuse))
		return dev_err_probe(dev, PTR_ERR(efuse), "no eFuse\n");

	/* 10 bits, sign and magnitude: temperature_sensor_ll_load_calib_param() */
	regmap_read(efuse, EFUSE_RD_SYS_PART1_DATA4, &val);
	val = FIELD_GET(EFUSE_TEMP_CALIBRATION, val);
	t->calib = val & ~EFUSE_TEMP_CALIBRATION_SIGN;
	if (val & EFUSE_TEMP_CALIBRATION_SIGN)
		t->calib = -t->calib;

	ctrl = readl(t->base + TSENS_CTRL);
	regmap_read(t->clkrst, LP_PERICLKRST_TSENS_CTRL, &clk);
	regmap_read(t->pmu, PMU_ANA_PERI_PWR_CTRL, &pmu);

	platform_set_drvdata(pdev, t);
	ret = esp32s31_tsens_convert(t, &raw);
	if (ret)
		return dev_err_probe(dev, ret, "sensor does not answer\n");

	dev_info(dev,
		 "found ctrl %08x clk %08x pmu %08x (%s); range dac %u offset %d, calibration %d (0.1 C)%s, code %u\n",
		 ctrl, clk, pmu,
		 ctrl & TSENS_CTRL_POWER_UP ? "already powered" : "powered up here",
		 t->dac, esp32s31_tsens_ranges[t->range].offset, t->calib,
		 t->calib ? "" : " [none in eFuse]", raw);

	hwmon = devm_hwmon_device_register_with_info(dev, "esp32s31_tsens", t,
						     &esp32s31_tsens_chip_info,
						     esp32s31_tsens_groups);
	if (IS_ERR(hwmon))
		return PTR_ERR(hwmon);

	/* A thermal zone, if the device tree has one for this sensor. */
	if (IS_ENABLED(CONFIG_THERMAL_OF)) {
		tz = devm_thermal_of_zone_register(dev, 0, t, &esp32s31_tsens_tz_ops);
		if (IS_ERR(tz) && PTR_ERR(tz) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(tz), "thermal zone\n");
	}
	return 0;
}

static const struct of_device_id esp32s31_tsens_of_match[] = {
	{ .compatible = "esp,esp32s31-tsens" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp32s31_tsens_of_match);

static struct platform_driver esp32s31_tsens_driver = {
	.probe = esp32s31_tsens_probe,
	.driver = {
		.name = "esp32s31-tsens",
		.of_match_table = esp32s31_tsens_of_match,
	},
};
module_platform_driver(esp32s31_tsens_driver);

MODULE_DESCRIPTION("Espressif ESP32-S31 temperature sensor");
MODULE_LICENSE("GPL");
