// SPDX-License-Identifier: GPL-2.0
/*
 * Crestron UC-Pxx PoE class and USB-C current limit
 *
 * The board's PoE front end drives two PSE detection lines (PSE_DET1,
 * PSE_DET2) and an 802.3at line (POE_802_3AT). One GPIO (USB_CURRENT)
 * selects the current limit of the switch that feeds the USB-C VBUS: low
 * is the lower limit (500 mA in the vendor firmware), high the higher one
 * (1000 mA).
 *
 * The vendor firmware (Grandstream "gs_poe_det", 1.0.6.20) reads the raw
 * levels every second and names a class: both detection lines low is
 * "Private" (here: no PSE class detected), else the 802.3at line low is
 * "PoE+", else "PoE". It sets the lower limit only for "PoE" (802.3af),
 * and it acts only when two polls in a row give the same class.
 *
 * This driver uses the same classes (the line polarity comes from the
 * device tree) and fails low:
 *  - The probe drives USB_CURRENT low, then reads the lines 3 times,
 *    100 ms apart. It drives the line high only if the 3 reads are equal
 *    and name PoE+ or no PSE class.
 *  - After that it reads the lines every second. The line goes high only
 *    after 3 equal reads of PoE+ or no PSE class, and low after 2 reads
 *    in a row of the class PoE, whatever their raw levels (the vendor's
 *    rule: it compares classes).
 *  - A read error drives the line low at once. An error to get an input
 *    line keeps the line low until the next boot.
 *  - The pinctrl state of the device pulls USB_CURRENT down, so the line
 *    is low also before the probe and when the probe fails.
 */

#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/sprintf.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#define UC_PXX_POE_MAX_DET	2
#define UC_PXX_POE_READS	3	/* reads at probe */
#define UC_PXX_POE_READ_MS	100	/* between the reads at probe */
#define UC_PXX_POE_POLL_MS	1000
#define UC_PXX_POE_HIGH_COUNT	3	/* equal reads to go high */
#define UC_PXX_POE_LOW_COUNT	2	/* PoE (802.3af) reads to go low */
#define UC_PXX_POE_BUF		48	/* "det -517 -517 at -517" fits */

enum uc_pxx_poe_class {
	UC_PXX_POE_ERROR,	/* a line could not be read */
	UC_PXX_POE_AF,		/* a detection without 802.3at (vendor "PoE") */
	UC_PXX_POE_AT,		/* 802.3at (vendor "PoE+") */
	UC_PXX_POE_NONE,	/* no PSE class detected (vendor "Private") */
};

/* One read of the lines: raw levels, or a negative error code. */
struct uc_pxx_poe_sample {
	int det[UC_PXX_POE_MAX_DET];
	int at;
};

struct uc_pxx_poe_state {
	struct uc_pxx_poe_sample last;
	unsigned int same;	/* reads in a row equal to last; 0 = none */
	unsigned int af;	/* reads in a row of the class PoE (802.3af) */
	bool high;		/* the level of USB_CURRENT */
};

struct uc_pxx_poe {
	struct device *dev;
	struct gpio_descs *det;
	struct gpio_desc *at;
	struct gpio_desc *cur;
	struct delayed_work work;
	struct uc_pxx_poe_state st;
};

static const char *uc_pxx_poe_class_name(enum uc_pxx_poe_class c)
{
	switch (c) {
	case UC_PXX_POE_AF:
		return "PoE (802.3af)";
	case UC_PXX_POE_AT:
		return "PoE+ (802.3at)";
	case UC_PXX_POE_NONE:
		return "no PSE class detected";
	default:
		return "read error";
	}
}

/*
 * The class of one read. @ndet detection lines; @det_low and @at_low are
 * the active-low flags of the device tree. A line is asserted when its raw
 * level differs from its active-low flag.
 */
static enum uc_pxx_poe_class
uc_pxx_poe_classify(const struct uc_pxx_poe_sample *s, unsigned int ndet,
		    const bool *det_low, bool at_low)
{
	bool detected = false;
	unsigned int i;

	if (s->at < 0)
		return UC_PXX_POE_ERROR;
	for (i = 0; i < ndet; i++) {
		if (s->det[i] < 0)
			return UC_PXX_POE_ERROR;
		detected |= !!s->det[i] != det_low[i];
	}

	if (!detected)
		return UC_PXX_POE_NONE;
	if (!!s->at != at_low)
		return UC_PXX_POE_AT;
	return UC_PXX_POE_AF;
}

static bool uc_pxx_poe_class_high(enum uc_pxx_poe_class c)
{
	return c == UC_PXX_POE_AT || c == UC_PXX_POE_NONE;
}

static bool uc_pxx_poe_sample_eq(const struct uc_pxx_poe_sample *a,
				 const struct uc_pxx_poe_sample *b,
				 unsigned int ndet)
{
	unsigned int i;

	for (i = 0; i < ndet; i++)
		if (a->det[i] != b->det[i])
			return false;
	return a->at == b->at;
}

/*
 * Feed one read @s of class @c to the state. Returns true if the level of
 * USB_CURRENT changes. The rise counts reads with equal raw levels; the
 * fall counts reads of the class PoE, as the vendor firmware does, so a
 * detection line that changes between two PoE reads still lowers the
 * limit.
 */
static bool uc_pxx_poe_step(struct uc_pxx_poe_state *st,
			    const struct uc_pxx_poe_sample *s,
			    enum uc_pxx_poe_class c, unsigned int ndet)
{
	bool old = st->high;

	if (c == UC_PXX_POE_ERROR) {
		st->same = 0;
		st->af = 0;
		st->high = false;
		return st->high != old;
	}

	if (st->same && uc_pxx_poe_sample_eq(&st->last, s, ndet)) {
		if (st->same < UC_PXX_POE_HIGH_COUNT)
			st->same++;
	} else {
		st->last = *s;
		st->same = 1;
	}

	if (c == UC_PXX_POE_AF) {
		if (st->af < UC_PXX_POE_LOW_COUNT)
			st->af++;
	} else {
		st->af = 0;
	}

	if (uc_pxx_poe_class_high(c)) {
		if (st->same >= UC_PXX_POE_HIGH_COUNT)
			st->high = true;
	} else if (st->af >= UC_PXX_POE_LOW_COUNT) {
		st->high = false;
	}

	return st->high != old;
}

static void uc_pxx_poe_read(struct uc_pxx_poe *poe,
			    struct uc_pxx_poe_sample *s)
{
	unsigned int i;

	for (i = 0; i < UC_PXX_POE_MAX_DET; i++)
		s->det[i] = i < poe->det->ndescs ?
			gpiod_get_raw_value_cansleep(poe->det->desc[i]) : 0;
	s->at = gpiod_get_raw_value_cansleep(poe->at);
}

static enum uc_pxx_poe_class
uc_pxx_poe_class_of(struct uc_pxx_poe *poe, const struct uc_pxx_poe_sample *s)
{
	bool det_low[UC_PXX_POE_MAX_DET];
	unsigned int i;

	for (i = 0; i < poe->det->ndescs; i++)
		det_low[i] = gpiod_is_active_low(poe->det->desc[i]);

	return uc_pxx_poe_classify(s, poe->det->ndescs, det_low,
				   gpiod_is_active_low(poe->at));
}

/* "det 0 1 at 0": the raw levels (or error codes) of one read. */
static void uc_pxx_poe_fmt(char *buf, struct uc_pxx_poe *poe,
			   const struct uc_pxx_poe_sample *s)
{
	int n = scnprintf(buf, UC_PXX_POE_BUF, "det");
	unsigned int i;

	for (i = 0; i < poe->det->ndescs; i++)
		n += scnprintf(buf + n, UC_PXX_POE_BUF - n, " %d", s->det[i]);
	scnprintf(buf + n, UC_PXX_POE_BUF - n, " at %d", s->at);
}

static void uc_pxx_poe_drive_low(void *data)
{
	struct uc_pxx_poe *poe = data;

	gpiod_set_value_cansleep(poe->cur, 0);
}

static void uc_pxx_poe_work(struct work_struct *work)
{
	struct uc_pxx_poe *poe = container_of(to_delayed_work(work),
					      struct uc_pxx_poe, work);
	struct uc_pxx_poe_sample s;
	enum uc_pxx_poe_class c;
	char buf[UC_PXX_POE_BUF];

	uc_pxx_poe_read(poe, &s);
	c = uc_pxx_poe_class_of(poe, &s);
	if (uc_pxx_poe_step(&poe->st, &s, c, poe->det->ndescs)) {
		gpiod_set_value_cansleep(poe->cur, poe->st.high);
		uc_pxx_poe_fmt(buf, poe, &s);
		dev_info(poe->dev, "raw %s: %s: USB-C current limit %s\n", buf,
			 uc_pxx_poe_class_name(c),
			 poe->st.high ? "high" : "low");
	} else if (c == UC_PXX_POE_ERROR) {
		uc_pxx_poe_fmt(buf, poe, &s);
		dev_warn_ratelimited(poe->dev, "raw %s: read error\n", buf);
	}

	queue_delayed_work(system_freezable_wq, &poe->work,
			   msecs_to_jiffies(UC_PXX_POE_POLL_MS));
}

static int uc_pxx_poe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	char buf[UC_PXX_POE_READS][UC_PXX_POE_BUF];
	enum uc_pxx_poe_class c = UC_PXX_POE_ERROR;
	struct uc_pxx_poe_sample s;
	struct uc_pxx_poe *poe;
	const char *why;
	bool error = false;
	unsigned int i;
	int ret;

	poe = devm_kzalloc(dev, sizeof(*poe), GFP_KERNEL);
	if (!poe)
		return -ENOMEM;
	poe->dev = dev;

	/* Low first: the lower limit until the class is known. */
	poe->cur = devm_gpiod_get(dev, "usb-current", GPIOD_OUT_LOW);
	if (IS_ERR(poe->cur))
		return dev_err_probe(dev, PTR_ERR(poe->cur),
				     "usb-current GPIO (left at its pull-down)\n");

	ret = devm_add_action_or_reset(dev, uc_pxx_poe_drive_low, poe);
	if (ret)
		return ret;

	poe->det = devm_gpiod_get_array(dev, "pse-det", GPIOD_IN);
	if (IS_ERR(poe->det)) {
		ret = PTR_ERR(poe->det);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_err(dev, "pse-det GPIOs: error %d: USB-C current limit low\n",
			ret);
		return 0;
	}
	if (poe->det->ndescs > UC_PXX_POE_MAX_DET) {
		dev_err(dev, "%u pse-det GPIOs: USB-C current limit low\n",
			poe->det->ndescs);
		return 0;
	}

	poe->at = devm_gpiod_get(dev, "poe-at", GPIOD_IN);
	if (IS_ERR(poe->at)) {
		ret = PTR_ERR(poe->at);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_err(dev, "poe-at GPIO: error %d: USB-C current limit low\n",
			ret);
		return 0;
	}

	for (i = 0; i < UC_PXX_POE_READS; i++) {
		if (i)
			msleep(UC_PXX_POE_READ_MS);
		uc_pxx_poe_read(poe, &s);
		c = uc_pxx_poe_class_of(poe, &s);
		error |= c == UC_PXX_POE_ERROR;
		uc_pxx_poe_step(&poe->st, &s, c, poe->det->ndescs);
		uc_pxx_poe_fmt(buf[i], poe, &s);
	}

	gpiod_set_value_cansleep(poe->cur, poe->st.high);
	if (error)
		why = uc_pxx_poe_class_name(UC_PXX_POE_ERROR);
	else if (!poe->st.high && uc_pxx_poe_class_high(c))
		why = "the reads differ";
	else
		why = uc_pxx_poe_class_name(c);
	dev_info(dev, "raw %s, %s, %s: %s: USB-C current limit %s\n",
		 buf[0], buf[1], buf[2], why, poe->st.high ? "high" : "low");

	ret = devm_delayed_work_autocancel(dev, &poe->work, uc_pxx_poe_work);
	if (ret)
		return ret;
	queue_delayed_work(system_freezable_wq, &poe->work,
			   msecs_to_jiffies(UC_PXX_POE_POLL_MS));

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
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		/* Keep USB_CURRENT claimed: no unbind from user space. */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(uc_pxx_poe_driver);

MODULE_AUTHOR("unex <7575866+unex@users.noreply.github.com>");
MODULE_DESCRIPTION("Crestron UC-Pxx PoE class and USB-C current limit");
MODULE_LICENSE("GPL");
