// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2013-2014, The Linux Foundation. All rights reserved.
 */

#include <linux/export.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/platform_device.h>
#include <linux/clk-provider.h>
#include <linux/interconnect-clk.h>
#include <linux/reset-controller.h>
#include <linux/of.h>

#include "common.h"
#include "clk-branch.h"
#include "clk-rcg.h"
#include "clk-regmap.h"
#include "clk-regmap-divider.h"
#include "clk-regmap-mux.h"
#include "reset.h"
#include "gdsc.h"

struct qcom_cc {
	struct qcom_reset_controller reset;
	struct clk_regmap **rclks;
	size_t num_rclks;
};

const
struct freq_tbl *qcom_find_freq(const struct freq_tbl *f, unsigned long rate)
{
	if (!f)
		return NULL;

	if (!f->freq)
		return f;

	for (; f->freq; f++)
		if (rate <= f->freq)
			return f;

	/* Default to our fastest rate */
	return f - 1;
}
EXPORT_SYMBOL_GPL(qcom_find_freq);

const struct freq_multi_tbl *qcom_find_freq_multi(const struct freq_multi_tbl *f,
						  unsigned long rate)
{
	if (!f)
		return NULL;

	if (!f->freq)
		return f;

	for (; f->freq; f++)
		if (rate <= f->freq)
			return f;

	/* Default to our fastest rate */
	return f - 1;
}
EXPORT_SYMBOL_GPL(qcom_find_freq_multi);

const struct freq_tbl *qcom_find_freq_floor(const struct freq_tbl *f,
					    unsigned long rate)
{
	const struct freq_tbl *best = NULL;

	for ( ; f->freq; f++) {
		if (rate >= f->freq)
			best = f;
		else
			break;
	}

	return best;
}
EXPORT_SYMBOL_GPL(qcom_find_freq_floor);

int qcom_find_src_index(struct clk_hw *hw, const struct parent_map *map, u8 src)
{
	int i, num_parents = clk_hw_get_num_parents(hw);

	for (i = 0; i < num_parents; i++)
		if (src == map[i].src)
			return i;

	return -ENOENT;
}
EXPORT_SYMBOL_GPL(qcom_find_src_index);

int qcom_find_cfg_index(struct clk_hw *hw, const struct parent_map *map, u8 cfg)
{
	int i, num_parents = clk_hw_get_num_parents(hw);

	for (i = 0; i < num_parents; i++)
		if (cfg == map[i].cfg)
			return i;

	return -ENOENT;
}
EXPORT_SYMBOL_GPL(qcom_find_cfg_index);

struct regmap *
qcom_cc_map(struct platform_device *pdev, const struct qcom_cc_desc *desc)
{
	void __iomem *base;
	struct device *dev = &pdev->dev;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return ERR_CAST(base);

	return devm_regmap_init_mmio(dev, base, desc->config);
}
EXPORT_SYMBOL_GPL(qcom_cc_map);

void
qcom_pll_set_fsm_mode(struct regmap *map, u32 reg, u8 bias_count, u8 lock_count)
{
	u32 val;
	u32 mask;

	/* De-assert reset to FSM */
	regmap_update_bits(map, reg, PLL_VOTE_FSM_RESET, 0);

	/* Program bias count and lock count */
	val = bias_count << PLL_BIAS_COUNT_SHIFT |
		lock_count << PLL_LOCK_COUNT_SHIFT;
	mask = PLL_BIAS_COUNT_MASK << PLL_BIAS_COUNT_SHIFT;
	mask |= PLL_LOCK_COUNT_MASK << PLL_LOCK_COUNT_SHIFT;
	regmap_update_bits(map, reg, mask, val);

	/* Enable PLL FSM voting */
	regmap_update_bits(map, reg, PLL_VOTE_FSM_ENA, PLL_VOTE_FSM_ENA);
}
EXPORT_SYMBOL_GPL(qcom_pll_set_fsm_mode);

static void qcom_cc_gdsc_unregister(void *data)
{
	gdsc_unregister(data);
}

/*
 * Backwards compatibility with old DTs. Register a pass-through factor 1/1
 * clock to translate 'path' clk into 'name' clk and register the 'path'
 * clk as a fixed rate clock if it isn't present.
 */
static int _qcom_cc_register_board_clk(struct device *dev, const char *path,
				       const char *name, unsigned long rate,
				       bool add_factor)
{
	struct device_node *node = NULL;
	struct device_node *clocks_node;
	struct clk_fixed_factor *factor;
	struct clk_fixed_rate *fixed;
	struct clk_init_data init_data = { };
	int ret;

	clocks_node = of_find_node_by_path("/clocks");
	if (clocks_node) {
		node = of_get_child_by_name(clocks_node, path);
		of_node_put(clocks_node);
	}

	if (!node) {
		fixed = devm_kzalloc(dev, sizeof(*fixed), GFP_KERNEL);
		if (!fixed)
			return -EINVAL;

		fixed->fixed_rate = rate;
		fixed->hw.init = &init_data;

		init_data.name = path;
		init_data.ops = &clk_fixed_rate_ops;

		ret = devm_clk_hw_register(dev, &fixed->hw);
		if (ret)
			return ret;
	}
	of_node_put(node);

	if (add_factor) {
		factor = devm_kzalloc(dev, sizeof(*factor), GFP_KERNEL);
		if (!factor)
			return -EINVAL;

		factor->mult = factor->div = 1;
		factor->hw.init = &init_data;

		init_data.name = name;
		init_data.parent_names = &path;
		init_data.num_parents = 1;
		init_data.flags = 0;
		init_data.ops = &clk_fixed_factor_ops;

		ret = devm_clk_hw_register(dev, &factor->hw);
		if (ret)
			return ret;
	}

	return 0;
}

int qcom_cc_register_board_clk(struct device *dev, const char *path,
			       const char *name, unsigned long rate)
{
	bool add_factor = true;

	/*
	 * TODO: The RPM clock driver currently does not support the xo clock.
	 * When xo is added to the RPM clock driver, we should change this
	 * function to skip registration of xo factor clocks.
	 */

	return _qcom_cc_register_board_clk(dev, path, name, rate, add_factor);
}
EXPORT_SYMBOL_GPL(qcom_cc_register_board_clk);

int qcom_cc_register_sleep_clk(struct device *dev)
{
	return _qcom_cc_register_board_clk(dev, "sleep_clk", "sleep_clk_src",
					   32768, true);
}
EXPORT_SYMBOL_GPL(qcom_cc_register_sleep_clk);

/* Drop 'protected-clocks' from the list of clocks to register */
static void qcom_cc_drop_protected(struct device *dev, struct qcom_cc *cc)
{
	struct device_node *np = dev->of_node;
	u32 i;

	of_property_for_each_u32(np, "protected-clocks", i) {
		if (i >= cc->num_rclks)
			continue;

		cc->rclks[i] = NULL;
	}
}

static struct clk_hw *qcom_cc_clk_hw_get(struct of_phandle_args *clkspec,
					 void *data)
{
	struct qcom_cc *cc = data;
	unsigned int idx = clkspec->args[0];

	if (idx >= cc->num_rclks) {
		pr_err("%s: invalid index %u\n", __func__, idx);
		return ERR_PTR(-EINVAL);
	}

	return cc->rclks[idx] ? &cc->rclks[idx]->hw : NULL;
}

static int qcom_cc_icc_register(struct device *dev,
				const struct qcom_cc_desc *desc)
{
	struct icc_clk_data *icd;
	struct clk_hw *hws;
	int i;

	if (!IS_ENABLED(CONFIG_INTERCONNECT_CLK))
		return 0;

	if (!desc->icc_hws)
		return 0;

	icd = devm_kcalloc(dev, desc->num_icc_hws, sizeof(*icd), GFP_KERNEL);
	if (!icd)
		return -ENOMEM;

	for (i = 0; i < desc->num_icc_hws; i++) {
		icd[i].master_id = desc->icc_hws[i].master_id;
		icd[i].slave_id = desc->icc_hws[i].slave_id;
		hws = &desc->clks[desc->icc_hws[i].clk_id]->hw;
		icd[i].clk = devm_clk_hw_get_clk(dev, hws, "icc");
		if (IS_ERR(icd[i].clk))
			return dev_err_probe(dev, PTR_ERR(icd[i].clk),
					     "(%d) clock entry is null\n", i);
		icd[i].name = clk_hw_get_name(hws);
	}

	return devm_icc_clk_register(dev, desc->icc_first_node_id,
						     desc->num_icc_hws, icd);
}

int qcom_cc_really_probe(struct device *dev,
			 const struct qcom_cc_desc *desc, struct regmap *regmap)
{
	int i, ret;
	struct qcom_reset_controller *reset;
	struct qcom_cc *cc;
	struct gdsc_desc *scd;
	size_t num_clks = desc->num_clks;
	struct clk_regmap **rclks = desc->clks;
	size_t num_clk_hws = desc->num_clk_hws;
	struct clk_hw **clk_hws = desc->clk_hws;

	cc = devm_kzalloc(dev, sizeof(*cc), GFP_KERNEL);
	if (!cc)
		return -ENOMEM;

	reset = &cc->reset;
	reset->rcdev.of_node = dev->of_node;
	reset->rcdev.ops = &qcom_reset_ops;
	reset->rcdev.owner = dev->driver->owner;
	reset->rcdev.nr_resets = desc->num_resets;
	reset->regmap = regmap;
	reset->reset_map = desc->resets;

	ret = devm_reset_controller_register(dev, &reset->rcdev);
	if (ret)
		return ret;

	if (desc->gdscs && desc->num_gdscs) {
		scd = devm_kzalloc(dev, sizeof(*scd), GFP_KERNEL);
		if (!scd)
			return -ENOMEM;
		scd->dev = dev;
		scd->scs = desc->gdscs;
		scd->num = desc->num_gdscs;
		ret = gdsc_register(scd, &reset->rcdev, regmap);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, qcom_cc_gdsc_unregister,
					       scd);
		if (ret)
			return ret;
	}

	cc->rclks = rclks;
	cc->num_rclks = num_clks;

	qcom_cc_drop_protected(dev, cc);

	for (i = 0; i < num_clk_hws; i++) {
		ret = devm_clk_hw_register(dev, clk_hws[i]);
		if (ret)
			return ret;
	}

	for (i = 0; i < num_clks; i++) {
		if (!rclks[i])
			continue;

		ret = devm_clk_register_regmap(dev, rclks[i]);
		if (ret)
			return ret;
	}

	ret = devm_of_clk_add_hw_provider(dev, qcom_cc_clk_hw_get, cc);
	if (ret)
		return ret;

	return qcom_cc_icc_register(dev, desc);
}
EXPORT_SYMBOL_GPL(qcom_cc_really_probe);

struct qcom_cc_clkr_type {
	const struct clk_ops *ops;
	size_t size;
	size_t offset;
};

#define QCOM_CC_CLKR_TYPE(_ops, _type)				\
	{ .ops = &(_ops), .size = sizeof(_type), .offset = offsetof(_type, clkr) }

/* Clock types which can be cloned by qcom_cc_really_probe_multi() */
static const struct qcom_cc_clkr_type qcom_cc_clkr_types[] = {
	QCOM_CC_CLKR_TYPE(clk_branch_ops, struct clk_branch),
	QCOM_CC_CLKR_TYPE(clk_branch2_ops, struct clk_branch),
	QCOM_CC_CLKR_TYPE(clk_branch2_aon_ops, struct clk_branch),
	QCOM_CC_CLKR_TYPE(clk_branch2_prepare_ops, struct clk_branch),
	QCOM_CC_CLKR_TYPE(clk_branch_simple_ops, struct clk_branch),
	QCOM_CC_CLKR_TYPE(clk_rcg2_ops, struct clk_rcg2),
	QCOM_CC_CLKR_TYPE(clk_rcg2_prepare_ops, struct clk_rcg2),
	QCOM_CC_CLKR_TYPE(clk_rcg2_floor_ops, struct clk_rcg2),
	QCOM_CC_CLKR_TYPE(clk_rcg2_fm_ops, struct clk_rcg2),
	QCOM_CC_CLKR_TYPE(clk_rcg2_fm_prepare_ops, struct clk_rcg2),
	QCOM_CC_CLKR_TYPE(clk_rcg2_mux_closest_ops, struct clk_rcg2),
	QCOM_CC_CLKR_TYPE(clk_regmap_div_ops, struct clk_regmap_div),
	QCOM_CC_CLKR_TYPE(clk_regmap_div_ro_ops, struct clk_regmap_div),
	QCOM_CC_CLKR_TYPE(clk_regmap_mux_closest_ops, struct clk_regmap_mux),
};

static const struct qcom_cc_clkr_type *
qcom_cc_find_clkr_type(const struct clk_regmap *clkr)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(qcom_cc_clkr_types); i++)
		if (qcom_cc_clkr_types[i].ops == clkr->hw.init->ops)
			return &qcom_cc_clkr_types[i];

	return NULL;
}

static struct clk_hw *qcom_cc_clone_parent(const struct qcom_cc_desc *desc,
					   struct clk_regmap **clks,
					   const struct clk_hw *parent)
{
	size_t i;

	for (i = 0; i < desc->num_clks; i++)
		if (desc->clks[i] && parent == &desc->clks[i]->hw)
			return &clks[i]->hw;

	return NULL;
}

/*
 * The parent name of the clock in the clock table is prefixed with the device
 * name as the duplicated clock, the parent name of the external clock is kept.
 */
static const char *qcom_cc_clone_parent_name(struct device *dev,
					     const struct qcom_cc_desc *desc,
					     const char *name)
{
	size_t i;

	for (i = 0; i < desc->num_clks; i++)
		if (desc->clks[i] && !strcmp(name, desc->clks[i]->hw.init->name))
			return devm_kasprintf(dev, GFP_KERNEL, "%s::%s",
					      dev_name(dev), name);

	return name;
}

static int qcom_cc_clone_parents(struct device *dev,
				 const struct qcom_cc_desc *desc,
				 struct clk_regmap **clks,
				 struct clk_init_data *init)
{
	const struct clk_init_data *src = init;
	struct clk_parent_data *data;
	const struct clk_hw **hws;
	const char **names;
	size_t i;

	if (src->parent_hws) {
		hws = devm_kcalloc(dev, src->num_parents, sizeof(*hws),
				   GFP_KERNEL);
		if (!hws)
			return -ENOMEM;

		for (i = 0; i < src->num_parents; i++) {
			if (!src->parent_hws[i])
				continue;

			hws[i] = qcom_cc_clone_parent(desc, clks,
						      src->parent_hws[i]);
			if (!hws[i])
				goto err_parent;
		}

		init->parent_hws = hws;
	} else if (src->parent_data) {
		/* The .index and .fw_name are resolved from the device node */
		data = devm_kmemdup(dev, src->parent_data,
				    src->num_parents * sizeof(*data),
				    GFP_KERNEL);
		if (!data)
			return -ENOMEM;

		for (i = 0; i < src->num_parents; i++) {
			if (data[i].hw) {
				data[i].hw = qcom_cc_clone_parent(desc, clks,
								  data[i].hw);
				if (!data[i].hw)
					goto err_parent;
			}

			if (data[i].name) {
				data[i].name = qcom_cc_clone_parent_name(dev, desc,
									 data[i].name);
				if (!data[i].name)
					return -ENOMEM;
			}
		}

		init->parent_data = data;
	} else if (src->parent_names) {
		names = devm_kcalloc(dev, src->num_parents, sizeof(*names),
				     GFP_KERNEL);
		if (!names)
			return -ENOMEM;

		for (i = 0; i < src->num_parents; i++) {
			if (!src->parent_names[i])
				continue;

			names[i] = qcom_cc_clone_parent_name(dev, desc,
							     src->parent_names[i]);
			if (!names[i])
				return -ENOMEM;
		}

		init->parent_names = names;
	}

	return 0;

err_parent:
	dev_err(dev, "Parent %u of %s is not in the clock table\n",
		(unsigned int)i, init->name);
	return -EINVAL;
}

/*
 * Duplicate the clocks of the descriptor for one device instance, the clock
 * names are prefixed with the device name and the parents in the clock table
 * are remapped to the duplicated clocks.
 */
static struct clk_regmap **qcom_cc_clone_clks(struct device *dev,
					      const struct qcom_cc_desc *desc)
{
	struct clk_regmap **tmpl = desc->clks;
	const struct qcom_cc_clkr_type *type;
	const struct clk_init_data *src;
	struct clk_init_data *init;
	struct clk_regmap **clks;
	size_t i;
	void *clk;
	int ret;

	clks = devm_kcalloc(dev, desc->num_clks, sizeof(*clks), GFP_KERNEL);
	if (!clks)
		return ERR_PTR(-ENOMEM);

	for (i = 0; i < desc->num_clks; i++) {
		if (!tmpl[i])
			continue;

		if (!tmpl[i]->hw.init)
			return ERR_PTR(-EINVAL);

		type = qcom_cc_find_clkr_type(tmpl[i]);
		if (!type) {
			dev_err(dev, "Unsupported clock type of %s\n",
				tmpl[i]->hw.init->name);
			return ERR_PTR(-EINVAL);
		}

		clk = devm_kmemdup(dev, (void *)tmpl[i] - type->offset,
				   type->size, GFP_KERNEL);
		if (!clk)
			return ERR_PTR(-ENOMEM);

		clks[i] = clk + type->offset;
	}

	for (i = 0; i < desc->num_clks; i++) {
		if (!clks[i])
			continue;

		src = tmpl[i]->hw.init;
		init = devm_kmemdup(dev, src, sizeof(*init), GFP_KERNEL);
		if (!init)
			return ERR_PTR(-ENOMEM);

		init->name = devm_kasprintf(dev, GFP_KERNEL, "%s::%s",
					    dev_name(dev), src->name);
		if (!init->name)
			return ERR_PTR(-ENOMEM);

		ret = qcom_cc_clone_parents(dev, desc, clks, init);
		if (ret)
			return ERR_PTR(ret);

		clks[i]->hw.init = init;
	}

	return clks;
}

/**
 * qcom_cc_really_probe_multi() - register a clock controller with multiple instances
 * @dev: the clock controller device
 * @desc: the clock controller descriptor, whose clocks are used as templates
 * @regmap: the regmap of this clock controller instance
 *
 * Same as qcom_cc_really_probe(), but the clocks of @desc are duplicated for
 * each device, so that the same descriptor can be registered by multiple
 * devices, such as the clock controllers of multiple ethernet switches on the
 * MDIO bus. The clock names are prefixed with the device name.
 *
 * The parents are remapped to the duplicated clocks of the same device:
 *  - The parent_hws and parent_data.hw must point to the clocks of @desc,
 *    the external clock referenced by struct clk_hw is not supported.
 *  - The parent_names and parent_data.name of the clocks of @desc are
 *    prefixed with the device name, the other names are kept as the
 *    external clocks.
 *  - The parent_data.index and parent_data.fw_name are kept, since they
 *    are resolved from the device node of each instance.
 *
 * Return: 0 on success, negative errno on failure.
 */
int qcom_cc_really_probe_multi(struct device *dev,
			       const struct qcom_cc_desc *desc,
			       struct regmap *regmap)
{
	struct qcom_cc_desc cc_desc = *desc;
	struct clk_regmap **clks;

	/* The clk_hws, GDSCs and interconnect clocks are not cloned */
	if (desc->num_clk_hws || desc->num_gdscs || desc->num_icc_hws)
		return -EINVAL;

	clks = qcom_cc_clone_clks(dev, desc);
	if (IS_ERR(clks))
		return PTR_ERR(clks);

	cc_desc.clks = clks;

	return qcom_cc_really_probe(dev, &cc_desc, regmap);
}
EXPORT_SYMBOL_GPL(qcom_cc_really_probe_multi);

int qcom_cc_probe(struct platform_device *pdev, const struct qcom_cc_desc *desc)
{
	struct regmap *regmap;

	regmap = qcom_cc_map(pdev, desc);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	return qcom_cc_really_probe(&pdev->dev, desc, regmap);
}
EXPORT_SYMBOL_GPL(qcom_cc_probe);

int qcom_cc_probe_by_index(struct platform_device *pdev, int index,
			   const struct qcom_cc_desc *desc)
{
	struct regmap *regmap;
	void __iomem *base;

	base = devm_platform_ioremap_resource(pdev, index);
	if (IS_ERR(base))
		return PTR_ERR(base);

	regmap = devm_regmap_init_mmio(&pdev->dev, base, desc->config);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	return qcom_cc_really_probe(&pdev->dev, desc, regmap);
}
EXPORT_SYMBOL_GPL(qcom_cc_probe_by_index);

MODULE_LICENSE("GPL v2");
