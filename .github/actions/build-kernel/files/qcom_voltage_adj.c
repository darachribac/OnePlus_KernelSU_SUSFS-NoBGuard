// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * QVADJ voltage-adjust driver - OnePlus 13s (SoC sun / PMK8550) variant.
 *
 * The stock OnePlus device tree does not carry a "qcom,vadj*" OF node, so
 * the upstream platform_driver probe would never run. This variant
 * self-registers at late init: it locates the PMK8550 SPMI PMIC, obtains
 * (or creates) its regmap and exposes the debugfs interface directly,
 * requiring no device tree change.
 */

#include <linux/debugfs.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spmi.h>
#include <linux/types.h>

#include <soc/qcom/qcom_voltage_adj.h>

/*
 * Same register map shape as drivers/mfd/qcom-spmi-pmic.c: the SDAM2
 * peripheral lives at 0x7100, so its registers are only reachable through
 * the 16-bit "ext" SPMI register space.
 */
static const struct regmap_config qvadj_spmi_regmap_config = {
	.reg_bits	= 16,
	.val_bits	= 8,
	.max_register	= 0xffff,
	.fast_io	= true,
};

int qvadj_get_cur_voltage_overrides(u8 *global_rails_index, u8 *cpu_rails_index, u32 sdam_reg)
{
	int ret;
	u32 current_index = 0;

	if (!global_rails_index || !cpu_rails_index)
		return -EINVAL;

	mutex_lock(&pd->lock);
	ret = regmap_read(pd->regmap, sdam_reg, &current_index);
	if (ret < 0)
		pr_err("get current voltage overrides failed: %d\n", ret);
	mutex_unlock(&pd->lock);

	if (!(current_index & GLOBAL_VALID_MASK)) {
		*global_rails_index = 0;
		pr_err("get global rails overrides failed\n");
	} else {
		*global_rails_index = (u8)(current_index & GLOBAL_MASK);
	}

	if (!(current_index & CPU_VALID_MASK)) {
		*cpu_rails_index = 0;
		pr_err("get cpu rails overrides failed\n");
	} else {
		*cpu_rails_index = (u8)((current_index & CPU_MASK) >> CPU_SHFT);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(qvadj_get_cur_voltage_overrides);

int qvadj_set_next_voltage_overrides(u8 global_rails_index, u8 cpu_rails_index, u32 sdam_reg)
{
	int ret;
	u32 current_index = 0;

	if ((global_rails_index > MAX_IDX) || (cpu_rails_index > MAX_IDX)) {
		pr_err("set next voltage overrides failed. Invalid argument\n");
		return -EINVAL;
	}

	current_index = global_rails_index | (cpu_rails_index << CPU_SHFT);
	current_index |= VALID_MASK;

	mutex_lock(&pd->lock);
	ret = regmap_write(pd->regmap, sdam_reg, current_index);
	if (ret < 0)
		pr_err("set next voltage overrides failed: %d\n", ret);
	mutex_unlock(&pd->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(qvadj_set_next_voltage_overrides);

static int qvadj_get_overrides_show(struct seq_file *s, void *data)
{
	u8 global_rails_index = 0;
	u8 cpu_rails_index = 0;

	qvadj_get_cur_voltage_overrides(&global_rails_index, &cpu_rails_index, sdam_reg);

	seq_printf(s, "CPUSS rails index: %u\n", cpu_rails_index);
	seq_printf(s, "Global rails index: %u\n", global_rails_index);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(qvadj_get_overrides);

static int qvadj_set_overrides(void *data, u64 val)
{
	u8 global_rails_index = (u8)val & GLOBAL_MASK;
	u8 cpu_rails_index = ((u8)val & CPU_MASK) >> CPU_SHFT;

	qvadj_set_next_voltage_overrides(global_rails_index, cpu_rails_index, sdam_reg);

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(qvadj_set_overrides_fops, NULL, qvadj_set_overrides, "%llu\n");

static int __init qvadj_init(void)
{
	struct device_node *np;
	struct spmi_device *sdev;
	struct regmap *regmap;
	struct dentry *root;

	np = of_find_node_by_name(NULL, "qcom,pmk8550");
	if (!np) {
		pr_info("qvadj: pmk8550 node not found, driver disabled\n");
		return -ENODEV;
	}

	sdev = spmi_device_from_of(np);
	of_node_put(np);
	if (!sdev) {
		pr_info("qvadj: no SPMI device for pmk8550, driver disabled\n");
		return -ENODEV;
	}

	regmap = dev_get_regmap(&sdev->dev, NULL);
	if (!regmap) {
		regmap = devm_regmap_init_spmi_ext(sdev, &qvadj_spmi_regmap_config);
		if (IS_ERR(regmap)) {
			pr_err("qvadj: regmap init failed: %ld\n", PTR_ERR(regmap));
			return PTR_ERR(regmap);
		}
	}

	pd = kzalloc(sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;

	sdam_reg = SDAM2_MEM17;
	mutex_init(&pd->lock);
	pd->regmap = regmap;

	root = debugfs_create_dir("qcom_voltage_adj", NULL);
	debugfs_create_file("get_overrides", 0400, root, NULL, &qvadj_get_overrides_fops);
	debugfs_create_file("set_overrides", 0600, root, NULL, &qvadj_set_overrides_fops);
	pd->root = root;

	pr_info("qvadj: PMK8550 voltage-adjust ready (sdam_reg=0x%x)\n", sdam_reg);
	return 0;
}

static void __exit qvadj_exit(void)
{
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
