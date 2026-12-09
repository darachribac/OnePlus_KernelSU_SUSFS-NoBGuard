// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * QVADJ voltage-adjust driver - OnePlus 13s (SoC sun / PMK8550) variant.
 *
 * The stock OnePlus device tree carries no "qcom,vadj*" OF node, so the
 * upstream platform_driver probe would never run. This variant registers
 * itself and exposes the debugfs interface the userspace voltage-adjust
 * tooling expects:
 *
 *   /sys/kernel/debug/qcom_voltage_adj/get_overrides
 *   /sys/kernel/debug/qcom_voltage_adj/set_overrides
 *   /sys/kernel/debug/qcom_voltage_adj/info
 *
 * Two things make attaching to the PMIC non-trivial here and both are
 * handled explicitly:
 *
 *  - Node naming: this kernel has no PMIC node literally named
 *    "qcom,pmk8550", so the lookup goes through compatibles first and
 *    falls back to walking the whole flattened device tree for any node
 *    that already has an SPMI device bound to it. That works regardless
 *    of node names and unit addresses.
 *
 *  - Timing: the SPMI arbiter and the PMIC MFD are vendor modules on this
 *    kernel, so no SPMI device exists when vmlinux initcalls finish. The
 *    debugfs nodes are created up front and every access re-checks the
 *    PMIC, with a bounded deferred retry that covers module loading.
 *
 * The driver is fail-safe by construction: its initcall never fails, no
 * code path panics, and every lookup result is logged.
 */

#include <linux/array_size.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spmi.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include <soc/qcom/qcom_voltage_adj.h>

/*
 * Same register map shape as drivers/mfd/qcom-spmi-pmic.c: the SDAM2
 * peripheral lives at 0x7100, so its registers are only reachable through
 * the 16-bit "ext" SPMI register space. No .name on purpose: regmap then
 * names its debugfs directory after the SPMI device (e.g. "0-00"), which
 * is what a userspace 0x7151 cross-check looks for.
 */
static struct regmap_config qvadj_spmi_regmap_config = {
	.reg_bits	= 16,
	.val_bits	= 8,
	.max_register	= 0xffff,
	.fast_io	= true,
};

/*
 * Master PMIC compatibles. reg cell 0 (usid 0) is tried first: SDAM2
 * 0x7100 - 0x717f belongs to the master PMIC peripheral.
 */
static const char *const qvadj_pmiv_compat[] = {
	"qcom,pmk8550",
	"qcom,pm8550",
	"qcom,pmk8850",
	"qcom,spmi-pmic",
};

/* Fallback for DTs that only match the upstream QVADJ bindings by name. */
static const char *const qvadj_pmiv_names[] = {
	"qcom,vadj",
	"qcom,voltage-adj",
	"pmic@0",
};

static DEFINE_MUTEX(qvadj_attach_lock);
static struct delayed_work qvadj_attach_work;
static unsigned int qvadj_attempts;
static bool qvadj_gave_up;
static bool qvadj_logged_no_device;
static bool qvadj_logged_no_regmap;
static struct regmap *qvadj_ext_map;

/* First attempt after ~1s, settling at 30s: covers slow vendor module loading. */
static const unsigned int qvadj_retry_delay_ms[] = {
	1000, 2000, 3000, 5000, 10000, 20000, 30000,
};

#define QVADJ_MAX_ATTEMPTS 30
/*
 * Only build our own PMIC regmap once the vendor PMIC MFD has had time to
 * probe (its driver is usually a module loaded after this initcall). That
 * avoids a second regmap and a duplicate regmap debugfs directory when the
 * vendor one does show up.
 */
#define QVADJ_SELF_MAP_AFTER 8
#define QVADJ_MAX_WALK_DEPTH 16

static unsigned int qvadj_next_delay_ms(unsigned int attempt)
{
	unsigned int i = attempt;

	if (i >= ARRAY_SIZE(qvadj_retry_delay_ms))
		i = ARRAY_SIZE(qvadj_retry_delay_ms) - 1;

	return qvadj_retry_delay_ms[i];
}

static void qvadj_log_attempt(int err)
{
	/* Log the first failure of each kind, then every 10th attempt. */
	if (err == -ENODEV) {
		if (qvadj_logged_no_device && (qvadj_attempts % 10))
			return;
		qvadj_logged_no_device = true;
	} else if (qvadj_logged_no_regmap && (qvadj_attempts % 10)) {
		return;
	} else {
		qvadj_logged_no_regmap = true;
	}

	pr_info("qvadj: attach attempt %u failed: %d (no SPMI PMIC device, no regmap, or SDAM2 unreadable)\n",
		qvadj_attempts, err);
}

static bool qvadj_node_reg_is_zero(struct device_node *np)
{
	u32 reg;

	return !of_property_read_u32_index(np, "reg", 0, &reg) && reg == 0;
}

static struct spmi_device *qvadj_scan_compat(const char *compat, bool reg0_only)
{
	struct device_node *np = NULL, *next;
	struct spmi_device *sdev;

	while ((next = of_find_compatible_node(np, NULL, compat))) {
		of_node_put(np);
		np = next;

		if (reg0_only && !qvadj_node_reg_is_zero(np))
			continue;

		sdev = spmi_device_from_of(np);
		if (sdev) {
			pr_info("qvadj: matched %s via compatible \"%s\" -> SPMI device %s\n",
				of_node_full_name(np), compat, dev_name(&sdev->dev));
			of_node_put(np);
			return sdev;
		}
	}

	of_node_put(np);
	return NULL;
}

static struct spmi_device *qvadj_scan_names(void)
{
	struct spmi_device *sdev = NULL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(qvadj_pmiv_names) && !sdev; i++) {
		struct device_node *np = of_find_node_by_name(NULL, qvadj_pmiv_names[i]);

		if (!np)
			continue;

		sdev = spmi_device_from_of(np);
		if (sdev)
			pr_info("qvadj: matched %s via node name \"%s\" -> SPMI device %s\n",
				of_node_full_name(np), qvadj_pmiv_names[i],
				dev_name(&sdev->dev));
		of_node_put(np);
	}

	return sdev;
}

struct qvadj_walk_result {
	struct spmi_device *sdev;
	u8 usid;
};

/*
 * Last resort: walk the whole flattened device tree. Only real SPMI
 * peripheral nodes have an SPMI device bound to them, so a node that
 * yields one is a PMIC regardless of what it is called. usid 0 wins
 * because that is the master PMIC holding SDAM2.
 */
static void qvadj_walk_node(struct device_node *parent, struct qvadj_walk_result *best,
			   unsigned int depth)
{
	struct device_node *np;

	if (depth > QVADJ_MAX_WALK_DEPTH)
		return;

	for_each_child_of_node(parent, np) {
		struct spmi_device *sdev;

		sdev = spmi_device_from_of(np);
		if (sdev) {
			if (!best->sdev || sdev->usid < best->usid) {
				if (best->sdev)
					spmi_device_put(best->sdev);
				best->sdev = sdev;
				best->usid = sdev->usid;
			} else {
				spmi_device_put(sdev);
			}
		} else {
			qvadj_walk_node(np, best, depth + 1);
		}
	}
}

static struct spmi_device *qvadj_scan_allnodes(void)
{
	struct device_node *root;
	struct qvadj_walk_result best = { NULL, 0xff };

	root = of_find_node_by_path("/");
	if (!root) {
		pr_err("qvadj: no device tree root, cannot look for the PMIC\n");
		return NULL;
	}

	qvadj_walk_node(root, &best, 1);
	of_node_put(root);

	if (best.sdev)
		pr_info("qvadj: matched SPMI device %s (usid %u) by scanning the device tree\n",
			dev_name(&best.sdev->dev), best.usid);

	return best.sdev;
}

static struct spmi_device *qvadj_find_pmic(void)
{
	struct spmi_device *sdev = NULL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(qvadj_pmiv_compat) && !sdev; i++)
		sdev = qvadj_scan_compat(qvadj_pmiv_compat[i], true);

	for (i = 0; i < ARRAY_SIZE(qvadj_pmiv_compat) && !sdev; i++)
		sdev = qvadj_scan_compat(qvadj_pmiv_compat[i], false);

	if (!sdev)
		sdev = qvadj_scan_names();

	if (!sdev)
		sdev = qvadj_scan_allnodes();

	return sdev;
}

/* Read SDAM2 once so attach only succeeds on a map that can really reach it. */
static int qvadj_probe_sdam(struct regmap *regmap)
{
	int ret;
	u32 val = 0;

	ret = regmap_read(regmap, SDAM2_MEM17, &val);
	if (ret < 0)
		pr_info("qvadj: SDAM2 0x%04x read failed: %d\n", SDAM2_MEM17, ret);
	else
		pr_info("qvadj: SDAM2 0x%04x reads 0x%02x\n", SDAM2_MEM17, val);

	return ret;
}

/* Called with qvadj_attach_lock held. */
static int qvadj_try_attach_locked(const char *why)
{
	struct spmi_device *sdev;
	struct regmap *regmap;
	int ret;

	if (pd && pd->regmap)
		return 0;

	if (!pd) {
		pr_err("qvadj: not initialised, cannot attach\n");
		return -ENODEV;
	}

	sdam_reg = SDAM2_MEM17;

	sdev = qvadj_find_pmic();
	if (!sdev) {
		pr_info_ratelimited("qvadj: no SPMI PMIC device yet (%s)\n", why);
		return -ENODEV;
	}

	/*
	 * Once we built our own map we stick with it across retries. Otherwise
	 * prefer the regmap the vendor PMIC MFD already set up: no second map, no
	 * second debugfs directory, and the stock vadc/pon/rtc children of that
	 * MFD stay untouched. Our own map is only created after
	 * QVADJ_SELF_MAP_AFTER attempts, by which time a vendor PMIC MFD - if this
	 * device has one at all - has had time to probe.
	 */
	regmap = qvadj_ext_map;

	if (!regmap)
		regmap = dev_get_regmap(&sdev->dev, NULL);

	if (!regmap && qvadj_attempts >= QVADJ_SELF_MAP_AFTER) {
		/*
		 * Left unnamed on purpose: regmap then names its debugfs directory
		 * after the device ("0-00"), which is also what the userspace SDAM
		 * 0x7151 cross-check looks for.
		 */
		regmap = devm_regmap_init_spmi_ext(sdev, &qvadj_spmi_regmap_config);
		if (IS_ERR(regmap)) {
			pr_err("qvadj: ext regmap init on %s failed: %ld\n",
				dev_name(&sdev->dev), PTR_ERR(regmap));
			spmi_device_put(sdev);
			return PTR_ERR(regmap);
		}
		qvadj_ext_map = regmap;
		pr_info("qvadj: created ext regmap for SPMI device %s\n",
			dev_name(&sdev->dev));
	}

	/*
	 * Only treat ourselves as attached once SDAM2 really is readable, so a
	 * dead map never produces a get_overrides that the app cannot parse. A
	 * failing read is retried on the next attempt and always logged.
	 */
	ret = qvadj_probe_sdam(regmap);
	if (ret < 0) {
		spmi_device_put(sdev);
		return ret;
	}

	/*
	 * The reference taken for this SPMI device is kept for the lifetime of
	 * the driver, pinning the device (and through it the controller) that the
	 * regmap talks to. The regmap itself stays owned by whoever created it.
	 */
	pd->regmap = regmap;
	pr_info("qvadj: attached (SPMI device %s, SDAM2 register 0x%04x)\n",
		dev_name(&sdev->dev), sdam_reg);

	return 0;
}
static int qvadj_ensure_attached(void)
{
	int ret;

	if (pd && pd->regmap)
		return 0;

	mutex_lock(&qvadj_attach_lock);
	ret = qvadj_try_attach_locked("on demand");
	if (ret && qvadj_attempts < QVADJ_MAX_ATTEMPTS) {
		qvadj_attempts++;
		schedule_delayed_work(&qvadj_attach_work,
			msecs_to_jiffies(qvadj_next_delay_ms(qvadj_attempts)));
	}
	mutex_unlock(&qvadj_attach_lock);

	return ret;
}

static void qvadj_attach_work_fn(struct work_struct *work)
{
	int ret;

	mutex_lock(&qvadj_attach_lock);
	ret = qvadj_try_attach_locked("deferred");
	if (ret && qvadj_attempts < QVADJ_MAX_ATTEMPTS) {
		qvadj_attempts++;
		qvadj_log_attempt(ret);
		schedule_delayed_work(&qvadj_attach_work,
			msecs_to_jiffies(qvadj_next_delay_ms(qvadj_attempts)));
	} else if (ret && !qvadj_gave_up) {
		qvadj_gave_up = true;
		pr_err("qvadj: giving up after %u attempts; SDAM2 0x%04x overrides unavailable\n",
			qvadj_attempts, sdam_reg);
	}
	mutex_unlock(&qvadj_attach_lock);
}

int qvadj_get_cur_voltage_overrides(u8 *global_rails_index, u8 *cpu_rails_index, u32 sdam_reg)
{
	int ret;
	u32 current_index = 0;

	if (!global_rails_index || !cpu_rails_index)
		return -EINVAL;

	if (!pd || !pd->regmap)
		return -ENODEV;

	mutex_lock(&pd->lock);
	ret = regmap_read(pd->regmap, sdam_reg, &current_index);
	if (ret < 0)
		pr_err("qvadj: read SDAM2 0x%04x failed: %d\n", sdam_reg, ret);
	mutex_unlock(&pd->lock);

	if (!(current_index & GLOBAL_VALID_MASK)) {
		*global_rails_index = 0;
		if (ret >= 0)
			pr_info_ratelimited("qvadj: no global rails override in SDAM2 0x%04x (byte 0x%02x)\n",
				sdam_reg, current_index);
	} else {
		*global_rails_index = (u8)(current_index & GLOBAL_MASK);
	}

	if (!(current_index & CPU_VALID_MASK)) {
		*cpu_rails_index = 0;
		if (ret >= 0)
			pr_info_ratelimited("qvadj: no CPUSS rails override in SDAM2 0x%04x (byte 0x%02x)\n",
				sdam_reg, current_index);
	} else {
		*cpu_rails_index = (u8)((current_index & CPU_MASK) >> CPU_SHFT);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(qvadj_get_cur_voltage_overrides);

int qvadj_set_next_voltage_overrides(u8 global_rails_index, u8 cpu_rails_index, u32 sdam_reg)
{
	int ret;
	u32 current_index;

	if ((global_rails_index > MAX_IDX) || (cpu_rails_index > MAX_IDX)) {
		pr_err("qvadj: set rejected, invalid index (global %u cpu %u)\n",
			global_rails_index, cpu_rails_index);
		return -EINVAL;
	}

	if (!pd || !pd->regmap)
		return -ENODEV;

	current_index = global_rails_index | (cpu_rails_index << CPU_SHFT);
	current_index |= VALID_MASK;

	mutex_lock(&pd->lock);
	ret = regmap_write(pd->regmap, sdam_reg, current_index);
	if (ret < 0)
		pr_err("qvadj: write SDAM2 0x%04x failed: %d\n", sdam_reg, ret);
	mutex_unlock(&pd->lock);

	if (!ret)
		pr_info("qvadj: wrote 0x%02x to SDAM2 0x%04x (CPUSS index %u, global index %u)\n",
			current_index, sdam_reg, cpu_rails_index, global_rails_index);

	return ret;
}
EXPORT_SYMBOL_GPL(qvadj_set_next_voltage_overrides);

static int qvadj_get_overrides_show(struct seq_file *s, void *data)
{
	u8 global_rails_index = 0;
	u8 cpu_rails_index = 0;
	int ret;

	ret = qvadj_ensure_attached();
	if (ret) {
		seq_printf(s, "qvadj: PMIC regmap unavailable (%d), SDAM2 0x%04x not reachable\n",
			 ret, sdam_reg);
		return 0;
	}

	ret = qvadj_get_cur_voltage_overrides(&global_rails_index, &cpu_rails_index, sdam_reg);
	if (ret < 0) {
		/*
		 * Report honestly rather than inventing indices: userspace treats a
		 * missing SDAM2 read as "interface not usable" instead of silently
		 * believing the PMIC is at index 0.
		 */
		seq_printf(s, "qvadj: SDAM2 0x%04x read failed (%d)\n", sdam_reg, ret);
		return 0;
	}

	seq_printf(s, "CPUSS rails index: %u\n", cpu_rails_index);
	seq_printf(s, "Global rails index: %u\n", global_rails_index);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(qvadj_get_overrides);

static int qvadj_set_overrides(void *data, u64 val)
{
	int ret;

	ret = qvadj_ensure_attached();
	if (ret) {
		pr_err("qvadj: set_overrides rejected, PMIC regmap unavailable (%d)\n", ret);
		return ret;
	}

	if (val > 0xff) {
		pr_err("qvadj: set_overrides rejected, value %llu out of range\n", val);
		return -EINVAL;
	}

	return qvadj_set_next_voltage_overrides((u8)val & GLOBAL_MASK,
			((u8)val & CPU_MASK) >> CPU_SHFT, sdam_reg);
}

DEFINE_DEBUGFS_ATTRIBUTE(qvadj_set_overrides_fops, NULL, qvadj_set_overrides, "%llu\n");

static int qvadj_info_show(struct seq_file *s, void *data)
{
	int ret = qvadj_ensure_attached();

	seq_printf(s, "attached: %s\n", (pd && pd->regmap) ? "yes" : "no");
	seq_printf(s, "attach_error: %d\n", ret);
	seq_printf(s, "attempts: %u\n", qvadj_attempts);
	seq_printf(s, "gave_up: %s\n", qvadj_gave_up ? "yes" : "no");
	seq_printf(s, "sdam_reg: 0x%04x\n", sdam_reg);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(qvadj_info);

static int __init qvadj_init(void)
{
	struct dentry *root;
	int ret;

	pd = kzalloc(sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;

	mutex_init(&pd->lock);
	mutex_init(&qvadj_attach_lock);
	sdam_reg = SDAM2_MEM17;
	INIT_DELAYED_WORK(&qvadj_attach_work, qvadj_attach_work_fn);

	/*
	 * The interface exists as soon as debugfs does, even before the PMIC
	 * lookup succeeds; reads then report why they cannot answer.
	 */
	root = debugfs_create_dir("qcom_voltage_adj", NULL);
	if (IS_ERR(root)) {
		pr_err("qvadj: debugfs dir creation failed: %ld\n", PTR_ERR(root));
		kfree(pd);
		pd = NULL;
		return 0;
	}

	debugfs_create_file("get_overrides", 0400, root, NULL, &qvadj_get_overrides_fops);
	debugfs_create_file("set_overrides", 0600, root, NULL, &qvadj_set_overrides_fops);
	debugfs_create_file("info", 0400, root, NULL, &qvadj_info_fops);
	pd->root = root;

	pr_info("qvadj: initialised, looking for the master PMIC (SDAM2 0x%04x)\n", sdam_reg);

	mutex_lock(&qvadj_attach_lock);
	ret = qvadj_try_attach_locked("init");
	if (ret) {
		qvadj_attempts = 1;
		qvadj_log_attempt(ret);
		schedule_delayed_work(&qvadj_attach_work,
			msecs_to_jiffies(qvadj_next_delay_ms(qvadj_attempts)));
	}
	mutex_unlock(&qvadj_attach_lock);

	/* Never fail the initcall: this must not taint or slow down the boot. */
	return 0;
}

static void __exit qvadj_exit(void)
{
	cancel_delayed_work_sync(&qvadj_attach_work);

	if (pd) {
		debugfs_remove_recursive(pd->root);
		kfree(pd);
		pd = NULL;
	}
}

late_initcall_sync(qvadj_init);
module_exit(qvadj_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Qualcomm Technologies, Inc. (QTI) QVADJ driver (sun self-register)");