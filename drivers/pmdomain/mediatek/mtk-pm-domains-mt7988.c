// SPDX-License-Identifier: GPL-2.0-only
/*
 * Power domains of the MT7988 TOPS cluster (the NPU of the netsys)
 *
 * Copyright (c) 2025 MediaTek Inc.
 *
 * Taken from the MediaTek SDK (999-pmdomain-01 of mtk-openwrt-feeds), with
 * its own MMIO window instead of the topmisc syscon, so that the topmisc
 * offsets used by mtk_eth_soc and the xsphy stay as they are.
 */
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>

#include <dt-bindings/power/mediatek,mt7988-power.h>

#define MTK_POLL_DELAY_US		30
#define MTK_POLL_TIMEOUT		USEC_PER_SEC

#define MTK_SCPD_ACTIVE_WAKEUP		BIT(0)
#define MTK_SCPD_KEEP_DEFAULT_OFF	BIT(3)
#define MTK_SCPD_CAPS(_scpd, _x)	((_scpd)->data->caps & (_x))

/**
 * struct scpsys_domain_data - power on/off data of one domain
 * @name: genpd name
 * @sta_mask: power status bit
 * @sta_2nd_mask: second power status bit
 * @pwr_sta_offs: register holding @sta_mask
 * @pwr_sta_2nd_offs: register holding @sta_2nd_mask
 * @pwr_on_bit: power on bit
 * @pwr_on_2nd_bit: second power on bit
 * @pwr_on_offs: register holding @pwr_on_bit, @pwr_clamp_bit, @pwr_rst_bit
 * @pwr_on_2nd_offs: register holding @pwr_on_2nd_bit
 * @pwr_clamp_bit: isolation clamp, cleared after power on
 * @pwr_rst_bit: reset release bit (active low reset)
 * @sram_pdn_bit: SRAM power down bit
 * @sram_pdn_ack_bit: SRAM power down acknowledge bit
 * @sram_clk_iso_bit: SRAM clock isolation bit
 * @sram_ctrl_offs: register holding the SRAM bits
 * @sram_2nd_pdn_bit: second SRAM power down bit
 * @sram_2nd_pdn_ack_bit: second SRAM power down acknowledge bit
 * @sram_2nd_clk_iso_bit: second SRAM clock isolation bit
 * @sram_2nd_clk_dis_bit: second SRAM clock disable bit
 * @sram_2nd_ctrl_offs: register holding the second SRAM bits
 * @caps: MTK_SCPD_* flags
 */
struct scpsys_domain_data {
	const char *name;
	u32 sta_mask;
	u32 sta_2nd_mask;
	u32 pwr_sta_offs;
	u32 pwr_sta_2nd_offs;
	u32 pwr_on_bit;
	u32 pwr_on_2nd_bit;
	u32 pwr_on_offs;
	u32 pwr_on_2nd_offs;
	u32 pwr_clamp_bit;
	u32 pwr_rst_bit;
	u32 sram_pdn_bit;
	u32 sram_pdn_ack_bit;
	u32 sram_clk_iso_bit;
	u32 sram_ctrl_offs;
	u32 sram_2nd_pdn_bit;
	u32 sram_2nd_pdn_ack_bit;
	u32 sram_2nd_clk_iso_bit;
	u32 sram_2nd_clk_dis_bit;
	u32 sram_2nd_ctrl_offs;
	u8 caps;
};

struct scpsys_soc_data {
	const struct scpsys_domain_data *domains_data;
	int num_domains;
};

struct scpsys_domain {
	const struct scpsys_domain_data *data;
	struct generic_pm_domain genpd;
	struct scpsys *scpsys;
};

struct scpsys {
	struct device *dev;
	struct regmap *base;
	const struct scpsys_soc_data *soc_data;
	struct genpd_onecell_data pd_data;
	struct generic_pm_domain *domains[];
};

static const struct scpsys_domain_data scpsys_domain_data_mt7988[] = {
	[MT7988_POWER_DOMAIN_TOPS0] = {
		.name = "tops0",
		.sta_mask = BIT(30),
		.sta_2nd_mask = BIT(31),
		.pwr_sta_offs = 0x040,
		.pwr_sta_2nd_offs = 0x040,
		.pwr_on_bit = BIT(1),
		.pwr_on_2nd_bit = BIT(2),
		.pwr_on_offs = 0x040,
		.pwr_on_2nd_offs = 0x040,
		.pwr_clamp_bit = BIT(4),
		.pwr_rst_bit = BIT(0),
		.sram_pdn_bit = BIT(2),
		.sram_pdn_ack_bit = BIT(28),
		.sram_clk_iso_bit = BIT(0),
		.sram_ctrl_offs = 0x048,
		.sram_2nd_pdn_bit = BIT(8),
		.sram_2nd_pdn_ack_bit = BIT(24),
		.sram_2nd_clk_iso_bit = BIT(5),
		.sram_2nd_clk_dis_bit = BIT(3),
		.sram_2nd_ctrl_offs = 0x040,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT7988_POWER_DOMAIN_TOPS1] = {
		.name = "tops1",
		.sta_mask = BIT(30),
		.sta_2nd_mask = BIT(31),
		.pwr_sta_offs = 0x044,
		.pwr_sta_2nd_offs = 0x044,
		.pwr_on_bit = BIT(1),
		.pwr_on_2nd_bit = BIT(2),
		.pwr_on_offs = 0x044,
		.pwr_on_2nd_offs = 0x044,
		.pwr_clamp_bit = BIT(4),
		.pwr_rst_bit = BIT(0),
		.sram_pdn_bit = BIT(6),
		.sram_pdn_ack_bit = BIT(30),
		.sram_clk_iso_bit = BIT(4),
		.sram_ctrl_offs = 0x048,
		.sram_2nd_pdn_bit = BIT(8),
		.sram_2nd_pdn_ack_bit = BIT(24),
		.sram_2nd_clk_iso_bit = BIT(5),
		.sram_2nd_clk_dis_bit = BIT(3),
		.sram_2nd_ctrl_offs = 0x044,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
};

static const struct scpsys_soc_data mt7988_scpsys_data = {
	.domains_data = scpsys_domain_data_mt7988,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt7988),
};

static bool scpsys_domain_is_on(struct scpsys_domain *pd)
{
	struct scpsys *scpsys = pd->scpsys;
	u32 status = 0, status2 = 0;

	regmap_read(scpsys->base, pd->data->pwr_sta_offs, &status);
	status &= pd->data->sta_mask;

	regmap_read(scpsys->base, pd->data->pwr_sta_2nd_offs, &status2);
	status2 &= pd->data->sta_2nd_mask;

	/* A domain is on when both status bits are set. */
	return status && status2;
}

static int scpsys_sram_enable(struct scpsys_domain *pd)
{
	const struct scpsys_domain_data *d = pd->data;
	struct regmap *map = pd->scpsys->base;
	u32 tmp = 0;
	int ret;

	if (d->sram_pdn_bit) {
		regmap_clear_bits(map, d->sram_ctrl_offs, d->sram_pdn_bit);
		ret = regmap_read_poll_timeout(map, d->sram_ctrl_offs, tmp,
					       !(tmp & d->sram_pdn_ack_bit),
					       MTK_POLL_DELAY_US,
					       MTK_POLL_TIMEOUT);
		if (ret)
			return ret;
	}

	if (d->sram_2nd_pdn_bit) {
		regmap_clear_bits(map, d->sram_2nd_ctrl_offs, d->sram_2nd_pdn_bit);
		ret = regmap_read_poll_timeout(map, d->sram_2nd_ctrl_offs, tmp,
					       !(tmp & d->sram_2nd_pdn_ack_bit),
					       MTK_POLL_DELAY_US,
					       MTK_POLL_TIMEOUT);
		if (ret)
			return ret;
	}

	if (d->sram_clk_iso_bit)
		regmap_clear_bits(map, d->sram_ctrl_offs, d->sram_clk_iso_bit);
	if (d->sram_2nd_clk_iso_bit)
		regmap_clear_bits(map, d->sram_2nd_ctrl_offs,
				  d->sram_2nd_clk_iso_bit);
	if (d->sram_2nd_clk_dis_bit)
		regmap_clear_bits(map, d->sram_2nd_ctrl_offs,
				  d->sram_2nd_clk_dis_bit);

	return 0;
}

static void scpsys_sram_disable(struct scpsys_domain *pd)
{
	const struct scpsys_domain_data *d = pd->data;
	struct regmap *map = pd->scpsys->base;

	if (d->sram_2nd_clk_dis_bit)
		regmap_set_bits(map, d->sram_2nd_ctrl_offs,
				d->sram_2nd_clk_dis_bit);
	if (d->sram_clk_iso_bit) {
		regmap_set_bits(map, d->sram_ctrl_offs, d->sram_clk_iso_bit);
		udelay(1);
	}
	if (d->sram_pdn_bit)
		regmap_set_bits(map, d->sram_ctrl_offs, d->sram_pdn_bit);
	if (d->sram_2nd_clk_iso_bit) {
		regmap_set_bits(map, d->sram_2nd_ctrl_offs,
				d->sram_2nd_clk_iso_bit);
		udelay(1);
	}
	if (d->sram_2nd_pdn_bit)
		regmap_set_bits(map, d->sram_2nd_ctrl_offs, d->sram_2nd_pdn_bit);
}

static int scpsys_power_on(struct generic_pm_domain *genpd)
{
	struct scpsys_domain *pd = container_of(genpd, struct scpsys_domain,
						genpd);
	const struct scpsys_domain_data *d = pd->data;
	struct regmap *map = pd->scpsys->base;
	bool tmp;
	int ret;

	regmap_set_bits(map, d->pwr_on_offs, d->pwr_on_bit);
	regmap_set_bits(map, d->pwr_on_2nd_offs, d->pwr_on_2nd_bit);

	/* wait until both power acknowledge bits are set */
	ret = readx_poll_timeout(scpsys_domain_is_on, pd, tmp, tmp,
				 MTK_POLL_DELAY_US, MTK_POLL_TIMEOUT);
	if (ret)
		return ret;

	udelay(30);

	if (d->pwr_clamp_bit) {
		regmap_clear_bits(map, d->pwr_on_offs, d->pwr_clamp_bit);
		udelay(30);
	}

	if (d->pwr_rst_bit)
		regmap_set_bits(map, d->pwr_on_offs, d->pwr_rst_bit);

	ret = scpsys_sram_enable(pd);
	if (ret)
		scpsys_sram_disable(pd);

	return ret;
}

static int scpsys_power_off(struct generic_pm_domain *genpd)
{
	struct scpsys_domain *pd = container_of(genpd, struct scpsys_domain,
						genpd);
	const struct scpsys_domain_data *d = pd->data;
	struct regmap *map = pd->scpsys->base;

	scpsys_sram_disable(pd);

	if (d->pwr_clamp_bit) {
		regmap_set_bits(map, d->pwr_on_offs, d->pwr_clamp_bit);
		udelay(30);
	}

	if (d->pwr_rst_bit)
		regmap_clear_bits(map, d->pwr_on_offs, d->pwr_rst_bit);

	regmap_clear_bits(map, d->pwr_on_offs, d->pwr_on_bit);
	regmap_clear_bits(map, d->pwr_on_2nd_offs, d->pwr_on_2nd_bit);

	return 0;
}

static int scpsys_domain_init(struct scpsys *scpsys, u32 id)
{
	const struct scpsys_domain_data *domain_data;
	struct scpsys_domain *pd;
	bool off = true;
	int ret;

	domain_data = &scpsys->soc_data->domains_data[id];
	if (!domain_data->sta_mask) {
		dev_err(scpsys->dev, "undefined domain id %u\n", id);
		return -EINVAL;
	}

	pd = devm_kzalloc(scpsys->dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;

	pd->data = domain_data;
	pd->scpsys = scpsys;

	/*
	 * Domains without MTK_SCPD_KEEP_DEFAULT_OFF are powered here so that
	 * they work without CONFIG_PM; genpd switches the unused ones off at
	 * late_init. The TOPS domains stay as the boot loader left them.
	 */
	if (MTK_SCPD_CAPS(pd, MTK_SCPD_KEEP_DEFAULT_OFF)) {
		if (scpsys_domain_is_on(pd))
			dev_warn(scpsys->dev,
				 "%s: default off power domain is on\n",
				 domain_data->name);
	} else {
		ret = scpsys_power_on(&pd->genpd);
		if (ret < 0) {
			dev_err(scpsys->dev, "%s: power on failed: %d\n",
				domain_data->name, ret);
			return ret;
		}
		off = false;
	}

	pd->genpd.name = domain_data->name;
	pd->genpd.power_off = scpsys_power_off;
	pd->genpd.power_on = scpsys_power_on;

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_ACTIVE_WAKEUP))
		pd->genpd.flags |= GENPD_FLAG_ACTIVE_WAKEUP;

	ret = pm_genpd_init(&pd->genpd, NULL, off);
	if (ret)
		return ret;

	scpsys->domains[id] = &pd->genpd;

	return 0;
}

static void scpsys_domains_cleanup(struct scpsys *scpsys)
{
	struct scpsys_domain *pd;
	int i;

	for (i = scpsys->soc_data->num_domains - 1; i >= 0; i--) {
		if (!scpsys->domains[i])
			continue;

		pd = container_of(scpsys->domains[i], struct scpsys_domain,
				  genpd);
		if (scpsys_domain_is_on(pd))
			scpsys_power_off(&pd->genpd);
		pm_genpd_remove(&pd->genpd);
	}
}

static const struct regmap_config scpsys_regmap_config = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x80,
};

static const struct of_device_id scpsys_of_match[] = {
	{
		.compatible = "mediatek,mt7988-power-controller",
		.data = &mt7988_scpsys_data,
	},
	{ }
};

static int scpsys_probe(struct platform_device *pdev)
{
	const struct scpsys_soc_data *soc_data;
	struct device *dev = &pdev->dev;
	struct scpsys *scpsys;
	void __iomem *base;
	int ret;
	int i;

	soc_data = of_device_get_match_data(dev);
	if (!soc_data)
		return -EINVAL;

	scpsys = devm_kzalloc(dev, struct_size(scpsys, domains,
					       soc_data->num_domains),
			      GFP_KERNEL);
	if (!scpsys)
		return -ENOMEM;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	scpsys->base = devm_regmap_init_mmio(dev, base, &scpsys_regmap_config);
	if (IS_ERR(scpsys->base))
		return PTR_ERR(scpsys->base);

	scpsys->dev = dev;
	scpsys->soc_data = soc_data;
	for (i = 0; i < soc_data->num_domains; i++) {
		ret = scpsys_domain_init(scpsys, i);
		if (ret)
			goto err;
	}

	scpsys->pd_data.domains = scpsys->domains;
	scpsys->pd_data.num_domains = soc_data->num_domains;
	ret = of_genpd_add_provider_onecell(dev->of_node, &scpsys->pd_data);
	if (ret)
		goto err;

	return 0;

err:
	scpsys_domains_cleanup(scpsys);

	return ret;
}

static struct platform_driver scpsys_mt7988_pm_domain_driver = {
	.probe = scpsys_probe,
	.driver = {
		.name = "mtk-power-controller-mt7988",
		.suppress_bind_attrs = true,
		.of_match_table = scpsys_of_match,
	},
};
builtin_platform_driver(scpsys_mt7988_pm_domain_driver);
