// SPDX-License-Identifier: GPL-2.0
/*
 * Crestron UC-Pxx PoE class and USB-C current limit
 *
 * The board's PoE front end reports the PSE detection (two lines) and an
 * 802.3at grant (one line, low = granted). A GPIO selects the current
 * limit of the switch that feeds the USB-C VBUS: low = the lower limit
 * (500 mA in the vendor firmware), high = the higher limit (1000 mA).
 *
 * The vendor firmware (Grandstream "gs_poe_det") sets the higher limit
 * unless the unit runs from an 802.3af PSE (a detection without an 802.3at
 * grant). This driver reads the class once at probe and sets the limit by
 * the same rule. The class cannot change without a power cycle.
 */

#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>

static int uc_pxx_poe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_descs *det;
	struct gpio_desc *at, *cur;
	bool detected = false, high;
	const char *class;
	unsigned int i;
	int val;

	det = devm_gpiod_get_array(dev, "pse-det", GPIOD_IN);
	if (IS_ERR(det))
		return dev_err_probe(dev, PTR_ERR(det), "pse-det GPIOs\n");

	at = devm_gpiod_get(dev, "poe-at", GPIOD_IN);
	if (IS_ERR(at))
		return dev_err_probe(dev, PTR_ERR(at), "poe-at GPIO\n");

	for (i = 0; i < det->ndescs; i++) {
		val = gpiod_get_value_cansleep(det->desc[i]);
		if (val < 0)
			return dev_err_probe(dev, val, "pse-det %u read\n", i);
		detected |= val;
	}

	val = gpiod_get_value_cansleep(at);
	if (val < 0)
		return dev_err_probe(dev, val, "poe-at read\n");

	if (!detected) {
		class = "no PSE detection";
		high = true;
	} else if (val) {
		class = "PoE+ (802.3at)";
		high = true;
	} else {
		class = "PoE (802.3af)";
		high = false;
	}

	cur = devm_gpiod_get(dev, "usb-current",
			     high ? GPIOD_OUT_HIGH : GPIOD_OUT_LOW);
	if (IS_ERR(cur))
		return dev_err_probe(dev, PTR_ERR(cur), "usb-current GPIO\n");

	dev_info(dev, "%s: USB-C current limit %s\n", class,
		 high ? "high" : "low");

	return 0;
}

static const struct of_device_id uc_pxx_poe_of_match[] = {
	{ .compatible = "crestron,uc-pxx-poe" },
	{ }
};
MODULE_DEVICE_TABLE(of, uc_pxx_poe_of_match);

static struct platform_driver uc_pxx_poe_driver = {
	.probe = uc_pxx_poe_probe,
	.driver = {
		.name = "uc-pxx-poe",
		.of_match_table = uc_pxx_poe_of_match,
	},
};
module_platform_driver(uc_pxx_poe_driver);

MODULE_DESCRIPTION("Crestron UC-Pxx PoE class and USB-C current limit");
MODULE_LICENSE("GPL");
