// SPDX-License-Identifier: GPL-2.0-only
/*
 *
 *   Copyright (C) 2009-2016 John Crispin <blogic@openwrt.org>
 *   Copyright (C) 2009-2016 Felix Fietkau <nbd@openwrt.org>
 *   Copyright (C) 2013-2016 Michael Lee <igvtee@gmail.com>
 */

#include <linux/of.h>
#include <linux/of_mdio.h>
#include <linux/of_net.h>
#include <linux/of_address.h>
#include <linux/mfd/syscon.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/clk.h>
#include <linux/pm_runtime.h>
#include <linux/if_vlan.h>
#include <linux/reset.h>
#include <linux/tcp.h>
#include <linux/inetdevice.h>
#include <linux/interrupt.h>
#include <linux/pinctrl/devinfo.h>
#include <linux/phylink.h>
#include <linux/pcs/pcs-mtk-lynxi.h>
#include <linux/pcs/pcs.h>
#include <linux/phy/phy.h>
#include <linux/jhash.h>
#include <linux/bitfield.h>
#include <linux/iopoll.h>
#include <net/gso.h>
#include <net/dsa.h>
#include <net/dst_metadata.h>
#include <net/netdev_lock.h>
#include <net/page_pool/helpers.h>
#include <linux/genalloc.h>
#include <linux/soc/mediatek/mtk_tops.h>

#include <net/inet_hashtables.h>
#include <net/route.h>
#include <net/tcp.h>
#include "mtk_eth_soc.h"
#include "mtk_eth_dbg.h"
#include "mtk_wed.h"

static bool mtk_hwlro_active(struct net_device *dev);
static void mtk_lro_flow_arm(struct mtk_eth *eth, int n);
static void mtk_lro_superframe(struct mtk_eth *eth, int idx,
			       struct sk_buff *skb, u32 rxd6);
static bool mtk_lro_split_check(struct mtk_eth *eth, struct sk_buff *skb,
				int ring_no, u32 *seq, u32 *end, int *lro);
static void mtk_lro_deliv_mark(struct mtk_eth *eth, int idx, u32 seq,
			       u32 end, bool lro_ring);
static void mtk_lro_drain_check(struct mtk_eth *eth, struct mtk_rx_ring *lro);
static bool mtk_lro_gap_ahead(struct mtk_eth *eth, struct mtk_napi *rx_napi,
			      struct mtk_rx_ring *lro);
static void mtk_lro_pair_set(struct mtk_eth *eth);
static int mtk_lro_catch_up(struct napi_struct *napi, struct mtk_eth *eth,
			    struct mtk_rx_ring *lro, u32 limit, int budget,
			    bool *full);
static int mtk_lro_peek_seq(struct mtk_eth *eth, struct mtk_rx_ring *lro,
			    u32 *seq);
static void mtk_lro_rcv_mark(struct mtk_eth *eth, int idx,
			     struct sk_buff *skb);
static bool mtk_lro_hdr_check(struct mtk_eth *eth, int idx,
			      struct sk_buff *skb, u32 rxd6);
static void mtk_lro_candidate(struct mtk_eth *eth, struct mtk_mac *mac,
			      int ring_no, struct sk_buff *skb);
static void mtk_lro_auto_end(struct mtk_eth *eth, int idx,
			     struct sk_buff *skb);
static void mtk_lro_engine_ring(struct mtk_eth *eth, int n);
static int mtk_lro_l3(struct sk_buff *skb, u16 *vid, int *nvid);

/* A bulk flow: MTK_LRO_RUN frames with one PPE entry in one poll of a
 * normal ring. The frames of the flows that share a ring interleave, so
 * they are counted per PPE entry, in one slot per LRO ring. The limit is
 * the NAPI budget shared by that many flows, so that each of four bulk
 * flows on one ring is still seen in a full poll.
 */
#define MTK_LRO_RUN_SLOTS	4
#define MTK_LRO_RUN		(NAPI_POLL_WEIGHT / MTK_LRO_RUN_SLOTS)

struct mtk_lro_run {
	u32 hash;
	int n;
};

/* count a frame of a PPE entry; true when its flow reaches MTK_LRO_RUN */
static bool mtk_lro_run_count(struct mtk_lro_run *run, u32 hash)
{
	int i, slot = 0;

	for (i = 0; i < MTK_LRO_RUN_SLOTS; i++) {
		if (run[i].n && run[i].hash == hash)
			return ++run[i].n == MTK_LRO_RUN;
		if (run[i].n < run[slot].n)
			slot = i;
	}
	/* a new entry takes a free slot, else the one with the fewest frames */
	run[slot].hash = hash;
	run[slot].n = 1;
	return false;
}

static int mtk_msg_level = -1;
module_param_named(msg_level, mtk_msg_level, int, 0);
MODULE_PARM_DESC(msg_level, "Message level (-1=defaults,0=none,...,16=all)");

/* Frame engine reset when the DMA monitor finds a hang or a transmit times
 * out. Read at probe; debugfs mtketh/reset switches it at run time.
 */
static bool dma_recovery = true;
module_param(dma_recovery, bool, 0444);
MODULE_PARM_DESC(dma_recovery,
		 "Reset the frame engine on a DMA hang or a transmit timeout (default on; debugfs mtketh/reset switches it at run time)");

static bool napi_threaded;
module_param(napi_threaded, bool, 0444);
MODULE_PARM_DESC(napi_threaded,
		 "Run the PDMA NAPIs in kthreads from probe on (default: softirq; switch at run time with debugfs mtketh/napi_threaded)");

#define MTK_ETHTOOL_STAT(x) { #x, \
			      offsetof(struct mtk_hw_stats, x) / sizeof(u64) }

#define MTK_ETHTOOL_XDP_STAT(x) { #x, \
				  offsetof(struct mtk_xdp_stats, x) / sizeof(u64) }

#define RX_DESC_OFS(eth, i) \
	((i) << (eth)->soc->rx.desc_shift)
#define TX_DESC_OFS(eth, i) \
	((i) << (eth)->soc->tx.desc_shift)

static const struct mtk_reg_map mtk_reg_map = {
	.tx_irq_mask		= 0x1a1c,
	.tx_irq_status		= 0x1a18,
	.pdma = {
		.lro_alt_timer	= 0x001c,
		.rx_ptr		= 0x0900,
		.rx_cnt_cfg	= 0x0904,
		.pcrx_ptr	= 0x0908,
		.pdrx_ptr	= 0x090c,
		.lro_ctrl_dw0   = 0x0980,
		.glo_cfg	= 0x0a04,
		.rst_idx	= 0x0a08,
		.delay_irq	= 0x0a0c,
		.irq_status	= 0x0a20,
		.irq_mask	= 0x0a28,
		.adma_rx_dbg0	= 0x0a38,
		.lro_alt_score_delta	= 0x0a4c,
		.int_grp	= 0x0a50,
		.lro_rx1_dly_int	= 0x0a70,
		.lro_ring_dip_dw0	= 0x0b04,
		.lro_ring_ctrl_dw1	= 0x0b28,
	},
	.qdma = {
		.qtx_cfg	= 0x1800,
		.page		= 0x19f0,
		.qtx_sch	= 0x1804,
		.rx_ptr		= 0x1900,
		.rx_cnt_cfg	= 0x1904,
		.qcrx_ptr	= 0x1908,
		.glo_cfg	= 0x1a04,
		.rst_idx	= 0x1a08,
		.delay_irq	= 0x1a0c,
		.fc_th		= 0x1a10,
		.tx_sch_rate	= 0x1a14,
		.int_grp	= 0x1a20,
		.fsm		= 0x1a34,
		.hred		= 0x1a44,
		.ctx_ptr	= 0x1b00,
		.dtx_ptr	= 0x1b04,
		.fwd_count	= 0x1b08,
		.crx_ptr	= 0x1b10,
		.drx_ptr	= 0x1b14,
		.fq_head	= 0x1b20,
		.fq_tail	= 0x1b24,
		.fq_count	= 0x1b28,
		.fq_blen	= 0x1b2c,
	},
	.gdm1_cnt		= 0x2400,
	.gdma_to_ppe	= {
		[0]		= 0x4444,
	},
	.ppe_base		= 0x0c00,
	.wdma_base = {
		[0]		= 0x2800,
		[1]		= 0x2c00,
	},
	.pse_iq_sta		= 0x0110,
	.pse_oq_sta		= 0x0118,
};

static const struct mtk_reg_map mt7628_reg_map = {
	.tx_irq_mask		= 0x0a28,
	.tx_irq_status		= 0x0a20,
	.pdma = {
		.rx_ptr		= 0x0900,
		.rx_cnt_cfg	= 0x0904,
		.pcrx_ptr	= 0x0908,
		.pdrx_ptr	= 0x090c,
		.glo_cfg	= 0x0a04,
		.rst_idx	= 0x0a08,
		.delay_irq	= 0x0a0c,
		.irq_status	= 0x0a20,
		.irq_mask	= 0x0a28,
		.int_grp	= 0x0a50,
	},
};

static const struct mtk_reg_map mt7986_reg_map = {
	.tx_irq_mask		= 0x461c,
	.tx_irq_status		= 0x4618,
	.pdma = {
		.rss_glo_cfg    = 0x2800,
		.rx_ptr		= 0x4100,
		.rx_cnt_cfg	= 0x4104,
		.pcrx_ptr	= 0x4108,
		.pdrx_ptr	= 0x410c,
		.glo_cfg	= 0x4204,
		.rst_idx	= 0x4208,
		.delay_irq	= 0x420c,
		.irq_status	= 0x4220,
		.irq_mask	= 0x4228,
		.adma_rx_dbg0	= 0x4238,
		.int_grp	= 0x4250,
		.int_grp3	= 0x422c,
		.lro_alt_timer	= 0x001c,
		.lro_ctrl_dw0	= 0x4180,
		.lro_alt_score_delta	= 0x424c,
		.lro_rx1_dly_int	= 0x4270,
		.lro_ring_dip_dw0	= 0x4304,
		.lro_ring_ctrl_dw1	= 0x4328,
	},
	.qdma = {
		.qtx_cfg	= 0x4400,
		.page		= 0x45f0,
		.qtx_sch	= 0x4404,
		.rx_ptr		= 0x4500,
		.rx_cnt_cfg	= 0x4504,
		.qcrx_ptr	= 0x4508,
		.glo_cfg	= 0x4604,
		.rst_idx	= 0x4608,
		.delay_irq	= 0x460c,
		.fc_th		= 0x4610,
		.int_grp	= 0x4620,
		.fsm		= 0x4634,
		.hred		= 0x4644,
		.qtx_mib_if	= 0x46bc,
		.ctx_ptr	= 0x4700,
		.dtx_ptr	= 0x4704,
		.fwd_count	= 0x4708,
		.crx_ptr	= 0x4710,
		.drx_ptr	= 0x4714,
		.fq_head	= 0x4720,
		.fq_tail	= 0x4724,
		.fq_count	= 0x4728,
		.fq_blen	= 0x472c,
		.tx_sch_rate	= 0x4798,
	},
	.gdm1_cnt		= 0x1c00,
	.gdma_to_ppe	= {
		[0]		= 0x3333,
		[1]		= 0x4444,
	},
	.ppe_base		= 0x2000,
	.wdma_base = {
		[0]		= 0x4800,
		[1]		= 0x4c00,
	},
	.pse_iq_sta		= 0x0180,
	.pse_oq_sta		= 0x01a0,
};

static const struct mtk_reg_map mt7988_reg_map = {
	.tx_irq_mask		= 0x461c,
	.tx_irq_status		= 0x4618,
	.pdma = {
		.rx_ptr		= 0x6900,
		.rx_cnt_cfg	= 0x6904,
		.pcrx_ptr	= 0x6908,
		.pdrx_ptr	= 0x690c,
		.glo_cfg	= 0x6a04,
		.rst_idx	= 0x6a08,
		.delay_irq	= 0x6a0c,
		.rx_cfg		= 0x6a10,
		.irq_status	= 0x6a20,
		.irq_mask	= 0x6a28,
		.adma_rx_dbg0	= 0x6a38,
		.int_grp	= 0x6a50,
		.int_grp3	= 0x6a58,
		.tx_delay_irq	= 0x6ab0,
		.rx_delay_irq	= 0x6ac0,
		.lro_alt_timer	= 0x6c00,
		.lro_ctrl_dw0	= 0x6c08,
		.lro_alt_score_delta	= 0x6c1c,
		.lro_ring_dip_dw0	= 0x6c14,
		.lro_ring_ctrl_dw1	= 0x6c38,
		.lro_alt_dbg	= 0x6c40,
		.lro_alt_dbg_data	= 0x6c44,
		.rss_glo_cfg	= 0x7000,
	},
	.qdma = {
		.qtx_cfg	= 0x4400,
		.page		= 0x45f0,
		.qtx_sch	= 0x4404,
		.rx_ptr		= 0x4500,
		.rx_cnt_cfg	= 0x4504,
		.qcrx_ptr	= 0x4508,
		.glo_cfg	= 0x4604,
		.rst_idx	= 0x4608,
		.delay_irq	= 0x460c,
		.fc_th		= 0x4610,
		.int_grp	= 0x4620,
		.fsm		= 0x4634,
		.hred		= 0x4644,
		.qtx_mib_if	= 0x46bc,
		.ctx_ptr	= 0x4700,
		.dtx_ptr	= 0x4704,
		.fwd_count	= 0x4708,
		.crx_ptr	= 0x4710,
		.drx_ptr	= 0x4714,
		.fq_head	= 0x4720,
		.fq_tail	= 0x4724,
		.fq_count	= 0x4728,
		.fq_blen	= 0x472c,
		.tx_sch_rate	= 0x4798,
	},
	.gdm1_cnt		= 0x1c00,
	.gdma_to_ppe	= {
		[0]		= 0x3333,
		[1]		= 0x4444,
		[2]		= 0xcccc,
	},
	.ppe_base		= 0x2000,
	.wdma_base = {
		[0]		= 0x4800,
		[1]		= 0x4c00,
		[2]		= 0x5000,
	},
	.pse_iq_sta		= 0x0180,
	.pse_oq_sta		= 0x01a0,
};

/* strings used by ethtool */
static const struct mtk_ethtool_stats {
	char str[ETH_GSTRING_LEN];
	u32 offset;
} mtk_ethtool_stats[] = {
	MTK_ETHTOOL_STAT(tx_bytes),
	MTK_ETHTOOL_STAT(tx_packets),
	MTK_ETHTOOL_STAT(tx_skip),
	MTK_ETHTOOL_STAT(tx_collisions),
	MTK_ETHTOOL_STAT(rx_bytes),
	MTK_ETHTOOL_STAT(rx_packets),
	MTK_ETHTOOL_STAT(rx_overflow),
	MTK_ETHTOOL_STAT(rx_fcs_errors),
	MTK_ETHTOOL_STAT(rx_short_errors),
	MTK_ETHTOOL_STAT(rx_long_errors),
	MTK_ETHTOOL_STAT(rx_checksum_errors),
	MTK_ETHTOOL_STAT(rx_flow_control_packets),
};

static const struct mtk_ethtool_stats mtk_ethtool_xdp_stats[] = {
	MTK_ETHTOOL_XDP_STAT(rx_xdp_redirect),
	MTK_ETHTOOL_XDP_STAT(rx_xdp_pass),
	MTK_ETHTOOL_XDP_STAT(rx_xdp_drop),
	MTK_ETHTOOL_XDP_STAT(rx_xdp_tx),
	MTK_ETHTOOL_XDP_STAT(rx_xdp_tx_errors),
	MTK_ETHTOOL_XDP_STAT(tx_xdp_xmit),
	MTK_ETHTOOL_XDP_STAT(tx_xdp_xmit_errors),
};

static const char * const mtk_clks_source_name[] = {
	"ethif",
	"sgmiitop",
	"esw",
	"gp0",
	"gp1",
	"gp2",
	"gp3",
	"xgp1",
	"xgp2",
	"xgp3",
	"crypto",
	"fe",
	"trgpll",
	"sgmii_tx250m",
	"sgmii_rx250m",
	"sgmii_cdr_ref",
	"sgmii_cdr_fb",
	"sgmii2_tx250m",
	"sgmii2_rx250m",
	"sgmii2_cdr_ref",
	"sgmii2_cdr_fb",
	"sgmii_ck",
	"eth2pll",
	"wocpu0",
	"wocpu1",
	"netsys0",
	"netsys1",
	"ethwarp_wocpu2",
	"ethwarp_wocpu1",
	"ethwarp_wocpu0",
	"top_sgm0_sel",
	"top_sgm1_sel",
	"top_eth_gmii_sel",
	"top_eth_refck_50m_sel",
	"top_eth_sys_200m_sel",
	"top_eth_sys_sel",
	"top_eth_xgmii_sel",
	"top_eth_mii_sel",
	"top_netsys_sel",
	"top_netsys_500m_sel",
	"top_netsys_pao_2x_sel",
	"top_netsys_sync_250m_sel",
	"top_netsys_ppefb_250m_sel",
	"top_netsys_warp_sel",
};

void mtk_w32(struct mtk_eth *eth, u32 val, unsigned reg)
{
	__raw_writel(val, eth->base + reg);
}

u32 mtk_r32(struct mtk_eth *eth, unsigned reg)
{
	return __raw_readl(eth->base + reg);
}

u32 mtk_m32(struct mtk_eth *eth, u32 mask, u32 set, unsigned int reg)
{
	u32 val;

	val = mtk_r32(eth, reg);
	val &= ~mask;
	val |= set;
	mtk_w32(eth, val, reg);
	return reg;
}

static int mtk_mdio_busy_wait(struct mtk_eth *eth)
{
	unsigned long t_start = jiffies;

	while (1) {
		if (!(mtk_r32(eth, MTK_PHY_IAC) & PHY_IAC_ACCESS))
			return 0;
		if (time_after(jiffies, t_start + PHY_IAC_TIMEOUT))
			break;
		cond_resched();
	}

	dev_err(eth->dev, "mdio: MDIO timeout\n");
	return -ETIMEDOUT;
}

int _mtk_mdio_write_c22(struct mtk_eth *eth, u32 phy_addr, u32 phy_reg,
			       u32 write_data)
{
	int ret;

	ret = mtk_mdio_busy_wait(eth);
	if (ret < 0)
		return ret;

	mtk_w32(eth, PHY_IAC_ACCESS |
		PHY_IAC_START_C22 |
		PHY_IAC_CMD_WRITE |
		PHY_IAC_REG(phy_reg) |
		PHY_IAC_ADDR(phy_addr) |
		PHY_IAC_DATA(write_data),
		MTK_PHY_IAC);

	ret = mtk_mdio_busy_wait(eth);
	if (ret < 0)
		return ret;

	return 0;
}

int _mtk_mdio_write_c45(struct mtk_eth *eth, u32 phy_addr,
			       u32 devad, u32 phy_reg, u32 write_data)
{
	int ret;

	ret = mtk_mdio_busy_wait(eth);
	if (ret < 0)
		return ret;

	mtk_w32(eth, PHY_IAC_ACCESS |
		PHY_IAC_START_C45 |
		PHY_IAC_CMD_C45_ADDR |
		PHY_IAC_REG(devad) |
		PHY_IAC_ADDR(phy_addr) |
		PHY_IAC_DATA(phy_reg),
		MTK_PHY_IAC);

	ret = mtk_mdio_busy_wait(eth);
	if (ret < 0)
		return ret;

	mtk_w32(eth, PHY_IAC_ACCESS |
		PHY_IAC_START_C45 |
		PHY_IAC_CMD_WRITE |
		PHY_IAC_REG(devad) |
		PHY_IAC_ADDR(phy_addr) |
		PHY_IAC_DATA(write_data),
		MTK_PHY_IAC);

	ret = mtk_mdio_busy_wait(eth);
	if (ret < 0)
		return ret;

	return 0;
}

int _mtk_mdio_read_c22(struct mtk_eth *eth, u32 phy_addr, u32 phy_reg)
{
	int ret;

	ret = mtk_mdio_busy_wait(eth);
	if (ret < 0)
		return ret;

	mtk_w32(eth, PHY_IAC_ACCESS |
		PHY_IAC_START_C22 |
		PHY_IAC_CMD_C22_READ |
		PHY_IAC_REG(phy_reg) |
		PHY_IAC_ADDR(phy_addr),
		MTK_PHY_IAC);

	ret = mtk_mdio_busy_wait(eth);
	if (ret < 0)
		return ret;

	return mtk_r32(eth, MTK_PHY_IAC) & PHY_IAC_DATA_MASK;
}

int _mtk_mdio_read_c45(struct mtk_eth *eth, u32 phy_addr,
			      u32 devad, u32 phy_reg)
{
	int ret;

	ret = mtk_mdio_busy_wait(eth);
	if (ret < 0)
		return ret;

	mtk_w32(eth, PHY_IAC_ACCESS |
		PHY_IAC_START_C45 |
		PHY_IAC_CMD_C45_ADDR |
		PHY_IAC_REG(devad) |
		PHY_IAC_ADDR(phy_addr) |
		PHY_IAC_DATA(phy_reg),
		MTK_PHY_IAC);

	ret = mtk_mdio_busy_wait(eth);
	if (ret < 0)
		return ret;

	mtk_w32(eth, PHY_IAC_ACCESS |
		PHY_IAC_START_C45 |
		PHY_IAC_CMD_C45_READ |
		PHY_IAC_REG(devad) |
		PHY_IAC_ADDR(phy_addr),
		MTK_PHY_IAC);

	ret = mtk_mdio_busy_wait(eth);
	if (ret < 0)
		return ret;

	return mtk_r32(eth, MTK_PHY_IAC) & PHY_IAC_DATA_MASK;
}

static int mtk_mdio_write_c22(struct mii_bus *bus, int phy_addr,
			      int phy_reg, u16 val)
{
	struct mtk_eth *eth = bus->priv;

	return _mtk_mdio_write_c22(eth, phy_addr, phy_reg, val);
}

static int mtk_mdio_write_c45(struct mii_bus *bus, int phy_addr,
			      int devad, int phy_reg, u16 val)
{
	struct mtk_eth *eth = bus->priv;

	return _mtk_mdio_write_c45(eth, phy_addr, devad, phy_reg, val);
}

static int mtk_mdio_read_c22(struct mii_bus *bus, int phy_addr, int phy_reg)
{
	struct mtk_eth *eth = bus->priv;

	return _mtk_mdio_read_c22(eth, phy_addr, phy_reg);
}

static int mtk_mdio_read_c45(struct mii_bus *bus, int phy_addr, int devad,
			     int phy_reg)
{
	struct mtk_eth *eth = bus->priv;

	return _mtk_mdio_read_c45(eth, phy_addr, devad, phy_reg);
}

static int mt7621_gmac0_rgmii_adjust(struct mtk_eth *eth,
				     phy_interface_t interface)
{
	u32 val;

	val = (interface == PHY_INTERFACE_MODE_TRGMII) ?
		ETHSYS_TRGMII_MT7621_DDR_PLL : 0;

	regmap_update_bits(eth->ethsys, ETHSYS_CLKCFG0,
			   ETHSYS_TRGMII_MT7621_MASK, val);

	return 0;
}

static void mtk_gmac0_rgmii_adjust(struct mtk_eth *eth,
				   phy_interface_t interface)
{
	int ret;

	if (interface == PHY_INTERFACE_MODE_TRGMII) {
		mtk_w32(eth, TRGMII_MODE, INTF_MODE);
		ret = clk_set_rate(eth->clks[MTK_CLK_TRGPLL], 500000000);
		if (ret)
			dev_err(eth->dev, "Failed to set trgmii pll: %d\n", ret);
		return;
	}

	dev_err(eth->dev, "Missing PLL configuration, ethernet may not work\n");
}

static void mtk_setup_bridge_switch(struct mtk_eth *eth)
{
	/* Force Port1 XGMAC Link Up */
	mtk_m32(eth, 0, MTK_XGMAC_FORCE_MODE(MTK_GMAC1_ID),
		MTK_XGMAC_STS(MTK_GMAC1_ID));

	/* Adjust GSW bridge IPG to 11 */
	mtk_m32(eth, GSWTX_IPG_MASK | GSWRX_IPG_MASK,
		(GSW_IPG_11 << GSWTX_IPG_SHIFT) |
		(GSW_IPG_11 << GSWRX_IPG_SHIFT),
		MTK_GSW_CFG);
}

static bool mtk_check_gmac23_idle(struct mtk_mac *mac)
{
	u32 mac_fsm, gdm_fsm;

	mac_fsm = mtk_r32(mac->hw, MTK_MAC_FSM(mac->id));

	switch (mac->id) {
	case MTK_GMAC2_ID:
		gdm_fsm = mtk_r32(mac->hw, MTK_FE_GDM2_FSM);
		break;
	case MTK_GMAC3_ID:
		gdm_fsm = mtk_r32(mac->hw, MTK_FE_GDM3_FSM);
		break;
	default:
		return true;
	};

	if ((mac_fsm & 0xFFFF0000) == 0x01010000 &&
	    (gdm_fsm & 0xFFFF0000) == 0x00000000)
		return true;

	return false;
}

static int mtk_mac_prepare(struct phylink_config *config, unsigned int mode,
			   phy_interface_t iface)
{
	struct mtk_mac *mac = container_of(config, struct mtk_mac,
					   phylink_config);
	struct mtk_eth *eth = mac->hw;

	if (mtk_interface_mode_is_xgmii(eth, iface) &&
	    mac->id != MTK_GMAC1_ID) {
		mtk_m32(mac->hw, XMAC_MCR_TRX_DISABLE,
			XMAC_MCR_TRX_DISABLE, MTK_XMAC_MCR(mac->id));

		if (MTK_HAS_CAPS(eth->soc->caps, MTK_XGMAC_V2))
			mtk_m32(mac->hw, XMAC_FORCE_RX_FC_MODE | XMAC_FORCE_TX_FC_MODE |
					 XMAC_FORCE_LINK_MODE | XMAC_FORCE_LINK,
					 XMAC_FORCE_RX_FC_MODE | XMAC_FORCE_TX_FC_MODE |
					 XMAC_FORCE_LINK_MODE, MTK_XMAC_STS_FRC(mac->id));
		else
			mtk_m32(mac->hw, MTK_XGMAC_FORCE_MODE(mac->id) | MTK_XGMAC_FORCE_LINK(mac->id),
				MTK_XGMAC_FORCE_MODE(mac->id), MTK_XGMAC_STS(mac->id));
	}

	return 0;
}

static void mtk_set_mcr_max_rx(struct mtk_mac *mac, u32 val)
{
	struct mtk_eth *eth = mac->hw;
	u32 mcr_cur, mcr_new;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628))
		return;

	if (!mtk_interface_mode_is_xgmii(eth, mac->interface)) {
		mcr_cur = mtk_r32(mac->hw, MTK_MAC_MCR(mac->id));
		mcr_new = mcr_cur & ~(MAC_MCR_MAX_RX_MASK |
				      MAC_MCR_MAX_RX_JUMBO_MASK);

		if (val <= 1518)
			mcr_new |= MAC_MCR_MAX_RX(MAC_MCR_MAX_RX_1518);
		else if (val <= 1536)
			mcr_new |= MAC_MCR_MAX_RX(MAC_MCR_MAX_RX_1536);
		else if (val <= 1552)
			mcr_new |= MAC_MCR_MAX_RX(MAC_MCR_MAX_RX_1552);
		else {
			mcr_new |= MAC_MCR_MAX_RX(MAC_MCR_MAX_RX_2048);
			mcr_new |= MAC_MCR_MAX_RX_JUMBO(DIV_ROUND_UP(val,
							MTK_MAX_RX_LENGTH_UNIT));
		}

		if (mcr_new != mcr_cur)
			mtk_w32(mac->hw, mcr_new, MTK_MAC_MCR(mac->id));
	} else if (mtk_is_netsys_v3_or_greater(mac->hw) && mac->id != MTK_GMAC1_ID) {
		mcr_cur = mtk_r32(mac->hw, MTK_XMAC_RX_CFG2(mac->id));

		if (val < MTK_MAX_RX_LENGTH_9K)
			mcr_new = FIELD_PREP(MTK_XMAC_MAX_RX_MASK, val);
		else
			mcr_new = MTK_MAX_RX_LENGTH_9K;

		if (mcr_new != mcr_cur)
			mtk_w32(mac->hw, mcr_new, MTK_XMAC_RX_CFG2(mac->id));
	}
}

static void mtk_mac_config(struct phylink_config *config, unsigned int mode,
			   const struct phylink_link_state *state)
{
	struct mtk_mac *mac = container_of(config, struct mtk_mac,
					   phylink_config);
	struct mtk_eth *eth = mac->hw;
	int val, ge_mode, err = 0;
	u32 i;

	if (mac->interface != state->interface) {
		/* Setup soc pin functions */
		switch (state->interface) {
		case PHY_INTERFACE_MODE_TRGMII:
		case PHY_INTERFACE_MODE_RGMII_TXID:
		case PHY_INTERFACE_MODE_RGMII_RXID:
		case PHY_INTERFACE_MODE_RGMII_ID:
		case PHY_INTERFACE_MODE_RGMII:
		case PHY_INTERFACE_MODE_MII:
			if (MTK_HAS_CAPS(eth->soc->caps, MTK_RGMII)) {
				err = mtk_gmac_rgmii_path_setup(eth, mac->id);
				if (err)
					goto init_err;
			}
			break;
		case PHY_INTERFACE_MODE_1000BASEX:
		case PHY_INTERFACE_MODE_2500BASEX:
		case PHY_INTERFACE_MODE_SGMII:
			err = mtk_gmac_sgmii_path_setup(eth, mac->id);
			if (err)
				goto init_err;
			break;
		case PHY_INTERFACE_MODE_GMII:
			if (MTK_HAS_CAPS(eth->soc->caps, MTK_GEPHY)) {
				err = mtk_gmac_gephy_path_setup(eth, mac->id);
				if (err)
					goto init_err;
			}
			break;
		case PHY_INTERFACE_MODE_USXGMII:
		case PHY_INTERFACE_MODE_10GBASER:
		case PHY_INTERFACE_MODE_5GBASER:
			if (MTK_HAS_CAPS(eth->soc->caps, MTK_USXGMII)) {
				err = mtk_gmac_usxgmii_path_setup(eth, mac->id);
				if (err)
					goto init_err;
			}
			break;
		case PHY_INTERFACE_MODE_INTERNAL:
			if (mac->id == MTK_GMAC2_ID &&
			    MTK_HAS_CAPS(eth->soc->caps, MTK_2P5GPHY)) {
				err = mtk_gmac_2p5gphy_path_setup(eth, mac->id);
				if (err)
					goto init_err;
			}
			break;
		default:
			goto err_phy;
		}

		/* Setup clock for 1st gmac */
		if (!mac->id && state->interface != PHY_INTERFACE_MODE_SGMII &&
		    !phy_interface_mode_is_8023z(state->interface) &&
		    MTK_HAS_CAPS(mac->hw->soc->caps, MTK_GMAC1_TRGMII)) {
			if (MTK_HAS_CAPS(mac->hw->soc->caps,
					 MTK_TRGMII_MT7621_CLK)) {
				if (mt7621_gmac0_rgmii_adjust(mac->hw,
							      state->interface))
					goto err_phy;
			} else {
				mtk_gmac0_rgmii_adjust(mac->hw,
						       state->interface);

				/* mt7623_pad_clk_setup */
				for (i = 0 ; i < NUM_TRGMII_CTRL; i++)
					mtk_w32(mac->hw,
						TD_DM_DRVP(8) | TD_DM_DRVN(8),
						TRGMII_TD_ODT(i));

				/* Assert/release MT7623 RXC reset */
				mtk_m32(mac->hw, 0, RXC_RST | RXC_DQSISEL,
					TRGMII_RCK_CTRL);
				mtk_m32(mac->hw, RXC_RST, 0, TRGMII_RCK_CTRL);
			}
		}

		switch (state->interface) {
		case PHY_INTERFACE_MODE_MII:
		case PHY_INTERFACE_MODE_GMII:
			ge_mode = 1;
			break;
		default:
			ge_mode = 0;
			break;
		}

		/* put the gmac into the right mode */
		regmap_read(eth->ethsys, ETHSYS_SYSCFG0, &val);
		val &= ~SYSCFG0_GE_MODE(SYSCFG0_GE_MASK, mac->id);
		val |= SYSCFG0_GE_MODE(ge_mode, mac->id);
		regmap_write(eth->ethsys, ETHSYS_SYSCFG0, val);
	}

	/* SGMII */
	if (state->interface == PHY_INTERFACE_MODE_SGMII ||
	    phy_interface_mode_is_8023z(state->interface)) {
		/* The path GMAC to SGMII will be enabled once the SGMIISYS is
		 * being setup done.
		 */
		regmap_read(eth->ethsys, ETHSYS_SYSCFG0, &val);

		regmap_update_bits(eth->ethsys, ETHSYS_SYSCFG0,
				   SYSCFG0_SGMII_MASK,
				   ~(u32)SYSCFG0_SGMII_MASK);

		/* Save the syscfg0 value for mac_finish */
		mac->syscfg0 = val;
	} else if (state->interface != PHY_INTERFACE_MODE_USXGMII &&
		   state->interface != PHY_INTERFACE_MODE_10GBASER &&
		   state->interface != PHY_INTERFACE_MODE_5GBASER &&
		   phylink_autoneg_inband(mode)) {
		dev_err(eth->dev,
			"In-band mode not supported in non-SerDes modes!\n");
		return;
	}

	/* Setup gmac */
	if (mtk_interface_mode_is_xgmii(eth, state->interface)) {
		mtk_w32(mac->hw, MTK_GDMA_XGDM_SEL, MTK_GDMA_EG_CTRL(mac->id));
		mtk_w32(mac->hw, MAC_MCR_FORCE_LINK_DOWN, MTK_MAC_MCR(mac->id));

		if (mac->id == MTK_GMAC1_ID)
			mtk_setup_bridge_switch(eth);
	} else if (mtk_is_netsys_v3_or_greater(eth)) {
		mtk_w32(eth, 0, MTK_GDMA_EG_CTRL(mac->id));

		/* FIXME: In current hardware design, we have to reset FE
		 * when swtiching XGDM to GDM. Therefore, here trigger an SER
		 * to let GDM go back to the initial state.
		 */
		if ((mtk_interface_mode_is_xgmii(eth, mac->interface) ||
		     mac->interface == PHY_INTERFACE_MODE_NA) &&
		    !mtk_check_gmac23_idle(mac) &&
		    !test_bit(MTK_RESETTING, &eth->state))
			schedule_work(&eth->pending_work);
	}

	mac->interface = state->interface;
	mtk_set_mcr_max_rx(mac, eth->rx_buf_len);

	return;

err_phy:
	dev_err(eth->dev, "%s: GMAC%d mode %s not supported!\n", __func__,
		mac->id, phy_modes(state->interface));
	return;

init_err:
	dev_err(eth->dev, "%s: GMAC%d mode %s err: %d!\n", __func__,
		mac->id, phy_modes(state->interface), err);
}

static int mtk_mac_finish(struct phylink_config *config, unsigned int mode,
			  phy_interface_t interface)
{
	struct mtk_mac *mac = container_of(config, struct mtk_mac,
					   phylink_config);
	struct mtk_eth *eth = mac->hw;
	u32 mcr_cur, mcr_new;

	/* Enable SGMII */
	if (interface == PHY_INTERFACE_MODE_SGMII ||
	    phy_interface_mode_is_8023z(interface))
		regmap_update_bits(eth->ethsys, ETHSYS_SYSCFG0,
				   SYSCFG0_SGMII_MASK, mac->syscfg0);

	/* Setup gmac */
	mcr_cur = mtk_r32(mac->hw, MTK_MAC_MCR(mac->id));
	mcr_new = mcr_cur;
	mcr_new |= MAC_MCR_IPG_CFG | MAC_MCR_FORCE_MODE |
		   MAC_MCR_BACKOFF_EN | MAC_MCR_BACKPR_EN | MAC_MCR_RX_FIFO_CLR_DIS;

	/* Only update control register when needed! */
	if (mcr_new != mcr_cur)
		mtk_w32(mac->hw, mcr_new, MTK_MAC_MCR(mac->id));

	return 0;
}

static void mtk_mac_link_down(struct phylink_config *config, unsigned int mode,
			      phy_interface_t interface)
{
	struct mtk_mac *mac = container_of(config, struct mtk_mac,
					   phylink_config);
	struct mtk_eth *eth = mac->hw;

	if (!mtk_interface_mode_is_xgmii(mac->hw, interface)) {
		/* GMAC modes */
		mtk_m32(mac->hw,
			MAC_MCR_TX_EN | MAC_MCR_RX_EN | MAC_MCR_FORCE_LINK, 0,
			MTK_MAC_MCR(mac->id));
		if (mtk_is_netsys_v3_or_greater(mac->hw))
			mtk_m32(mac->hw, MTK_XGMAC_FORCE_LINK(mac->id), 0,
				MTK_XGMAC_STS(mac->id));
	} else if (mtk_is_netsys_v3_or_greater(mac->hw) && mac->id != MTK_GMAC1_ID) {
		/* XGMAC except for built-in switch */
		mtk_m32(mac->hw, XMAC_MCR_TRX_DISABLE, XMAC_MCR_TRX_DISABLE,
			MTK_XMAC_MCR(mac->id));
		if (MTK_HAS_CAPS(eth->soc->caps, MTK_XGMAC_V2))
			mtk_m32(mac->hw, XMAC_FORCE_LINK, 0, MTK_XMAC_STS_FRC(mac->id));
		else
			mtk_m32(mac->hw, MTK_XGMAC_FORCE_LINK(mac->id), 0, MTK_XGMAC_STS(mac->id));
	}
}

static void mtk_set_max_mtu(struct mtk_mac *mac)
{
	struct mtk_eth *eth = mac->hw;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_NETSYS_RX_9K))
		eth->netdev[mac->id]->max_mtu = MTK_MAX_RX_LENGTH_9K - MTK_RX_ETH_HLEN;
	else
		eth->netdev[mac->id]->max_mtu = MTK_MAX_RX_LENGTH_2K - MTK_RX_ETH_HLEN;
}

/* The per-queue QDMA registers (QTX_CFG, QTX_SCH and the others the
 * manual lists under QDMA_PAGE) come in banks of MTK_QTX_PER_PAGE queues,
 * selected by QDMA_PAGE. Every access goes through these two helpers: they
 * hold qdma_page_lock across the page write and the access and leave page
 * 0 selected, which the rest of the driver assumes (RST_SCH and RST_DRX
 * are only valid on page 0).
 */
static u32 mtk_qtx_reg(struct mtk_eth *eth, int q, u32 reg)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;

	if (q >= MTK_QTX_PER_PAGE && reg_map->qdma.page)
		mtk_w32(eth, q / MTK_QTX_PER_PAGE, reg_map->qdma.page);

	return reg + (q % MTK_QTX_PER_PAGE) * MTK_QTX_OFFSET;
}

static void mtk_qtx_page0(struct mtk_eth *eth, int q)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;

	if (q >= MTK_QTX_PER_PAGE && reg_map->qdma.page)
		mtk_w32(eth, 0, reg_map->qdma.page);
}

u32 mtk_qtx_read(struct mtk_eth *eth, int q, u32 reg)
{
	u32 val;

	spin_lock_bh(&eth->qdma_page_lock);
	val = mtk_r32(eth, mtk_qtx_reg(eth, q, reg));
	mtk_qtx_page0(eth, q);
	spin_unlock_bh(&eth->qdma_page_lock);

	return val;
}

void mtk_qtx_write(struct mtk_eth *eth, int q, u32 reg, u32 val)
{
	spin_lock_bh(&eth->qdma_page_lock);
	mtk_w32(eth, val, mtk_qtx_reg(eth, q, reg));
	mtk_qtx_page0(eth, q);
	spin_unlock_bh(&eth->qdma_page_lock);
}

/* The QDMA queues the CPU path can name: the netdev TX queue index is the
 * hardware QID, and on NETSYS v3 the TX descriptor carries 6 bits of it.
 */
int mtk_cpu_queues(struct mtk_eth *eth)
{
	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA) &&
	    mtk_is_netsys_v3_or_greater(eth) && eth->soc->reg_map->qdma.page)
		return MTK_QDMA_CPU_QUEUES_V3;

	return MTK_QDMA_NUM_QUEUES;
}

/* The QDMA queue a DSA user port of the switch behind GMAC mac_id sends
 * through, from the CPU (mtk_select_queue()) and from the PPE. On NETSYS v3
 * every conduit has its own page of 16 queues, 16 + 16 * mac_id + port, so
 * ports of two switches never share one; the older SoCs keep 3 + port.
 * -1 when the port has no queue of its own.
 */
int mtk_dsa_port_queue(struct mtk_eth *eth, int mac_id, int port)
{
	int q;

	if (mtk_cpu_queues(eth) > MTK_QDMA_NUM_QUEUES) {
		if (port >= MTK_QTX_PER_PAGE)
			return -1;
		q = MTK_QDMA_NUM_QUEUES + mac_id * MTK_QTX_PER_PAGE + port;
	} else {
		q = MTK_QDMA_DSA_QUEUE_BASE + port;
	}

	return q < mtk_cpu_queues(eth) ? q : -1;
}

static void mtk_set_queue_speed(struct mtk_eth *eth, unsigned int idx,
				int speed)
{
	const struct mtk_soc_data *soc = eth->soc;
	u32 val;

	if (!MTK_HAS_CAPS(soc->caps, MTK_QDMA))
		return;

	val = MTK_QTX_SCH_MIN_RATE_EN |
	      MTK_QTX_SCH_LEAKY_BUCKET_SIZE;
	/* minimum: 10 Mbps */
	if (mtk_is_netsys_v3_or_greater(eth) &&
	    (eth->soc->caps != MT7988_CAPS)) {
		val |= FIELD_PREP(MTK_QTX_SCH_MIN_RATE_MAN_V3, 1) |
		       FIELD_PREP(MTK_QTX_SCH_MIN_RATE_EXP_V3, 4);
	} else {
		val |= FIELD_PREP(MTK_QTX_SCH_MIN_RATE_MAN, 1) |
		       FIELD_PREP(MTK_QTX_SCH_MIN_RATE_EXP, 4);
	}
	if (mtk_is_netsys_v1(eth))
		val |= MTK_QTX_SCH_LEAKY_BUCKET_EN;

	if (IS_ENABLED(CONFIG_SOC_MT7621)) {
		switch (speed) {
		case SPEED_10:
			val |= MTK_QTX_SCH_MAX_RATE_EN |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_MAN, 103) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_EXP, 2) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT, 1);
			break;
		case SPEED_100:
			val |= MTK_QTX_SCH_MAX_RATE_EN |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_MAN, 103) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_EXP, 3) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT, 1);
			break;
		case SPEED_1000:
			val |= MTK_QTX_SCH_MAX_RATE_EN |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_MAN, 105) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_EXP, 4) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT, 10);
			break;
		default:
			break;
		}
	} else if (mtk_is_netsys_v3_or_greater(eth) &&
		   (eth->soc->caps != MT7988_CAPS)) {
		switch (speed) {
		case SPEED_10:
			val |= MTK_QTX_SCH_MAX_RATE_EN_V3 |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_MAN_V3, 1) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_EXP_V3, 4) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT_V3, 1);
			break;
		case SPEED_100:
			val |= MTK_QTX_SCH_MAX_RATE_EN_V3 |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_MAN_V3, 1) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_EXP_V3, 5) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT_V3, 1);
			break;
		case SPEED_1000:
			val |= MTK_QTX_SCH_MAX_RATE_EN_V3 |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_MAN_V3, 1) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_EXP_V3, 6) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT_V3, 10);
			break;
		default:
			break;
		}
	} else {
		switch (speed) {
		case SPEED_10:
			val |= MTK_QTX_SCH_MAX_RATE_EN |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_MAN, 1) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_EXP, 4) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT, 1);
			break;
		case SPEED_100:
			val |= MTK_QTX_SCH_MAX_RATE_EN |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_MAN, 1) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_EXP, 5) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT, 1);
			break;
		case SPEED_1000:
			val |= MTK_QTX_SCH_MAX_RATE_EN |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_MAN, 1) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_EXP, 6) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT, 10);
			break;
		case SPEED_2500:
			val |= MTK_QTX_SCH_MAX_RATE_EN |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_MAN, 25) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_EXP, 5) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT, 10);
			break;
		case SPEED_5000:
			val |= MTK_QTX_SCH_MAX_RATE_EN |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_MAN, 5) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_EXP, 6) |
			       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT, 10);
			break;
		default:
			break;
		}
	}

	mtk_qtx_write(eth, idx, soc->reg_map->qdma.qtx_sch, val);
}

static void mtk_gdm_mac_link_up(struct mtk_mac *mac,
				struct phy_device *phy,
				unsigned int mode, phy_interface_t interface,
				int speed, int duplex, bool tx_pause,
				bool rx_pause)
{
	u32 mcr;

	mcr = mtk_r32(mac->hw, MTK_MAC_MCR(mac->id));
	mcr &= ~(MAC_MCR_SPEED_100 | MAC_MCR_SPEED_1000 |
		 MAC_MCR_FORCE_DPX | MAC_MCR_FORCE_TX_FC |
		 MAC_MCR_FORCE_RX_FC);

	/* Configure speed */
	mac->speed = speed;
	switch (speed) {
	case SPEED_2500:
	case SPEED_1000:
		mcr |= MAC_MCR_SPEED_1000;
		break;
	case SPEED_100:
		mcr |= MAC_MCR_SPEED_100;
		break;
	}

	/* Configure duplex */
	if (duplex == DUPLEX_FULL)
		mcr |= MAC_MCR_FORCE_DPX;

	/* Configure pause modes - phylink will avoid these for half duplex */
	if (tx_pause)
		mcr |= MAC_MCR_FORCE_TX_FC;
	if (rx_pause)
		mcr |= MAC_MCR_FORCE_RX_FC;

	mcr |= MAC_MCR_TX_EN | MAC_MCR_RX_EN | MAC_MCR_FORCE_LINK;
	mtk_w32(mac->hw, mcr, MTK_MAC_MCR(mac->id));
}

static void mtk_xgdm_mac_link_up(struct mtk_mac *mac,
				 struct phy_device *phy,
				 unsigned int mode, phy_interface_t interface,
				 int speed, int duplex, bool tx_pause,
				 bool rx_pause)
{
	struct mtk_eth *eth = mac->hw;
	u32 mcr;

	if (mac->id == MTK_GMAC1_ID)
		return;

	/* Eliminate the interference(before link-up) caused by PHY noise */
	mtk_m32(mac->hw, XMAC_LOGIC_RST, 0, MTK_XMAC_LOGIC_RST(mac->id));
	mdelay(20);
	mtk_m32(mac->hw, XMAC_GLB_CNTCLR, XMAC_GLB_CNTCLR,
		MTK_XMAC_CNT_CTRL(mac->id));

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_XGMAC_V2)) {
		mcr = mtk_r32(mac->hw, MTK_XMAC_STS_FRC(mac->id));
		mcr |= XMAC_FORCE_LINK;
		mcr &= ~(XMAC_FORCE_TX_FC | XMAC_FORCE_RX_FC);
		/* Configure pause modes -
		 * phylink will avoid these for half duplex
		 */
		if (tx_pause)
			mcr |= XMAC_FORCE_TX_FC;
		if (rx_pause)
			mcr |= XMAC_FORCE_RX_FC;
		mtk_w32(mac->hw, mcr, MTK_XMAC_STS_FRC(mac->id));
		mtk_m32(mac->hw, XMAC_MCR_TRX_DISABLE, 0, MTK_XMAC_MCR(mac->id));
	} else {
		mtk_m32(mac->hw, MTK_XGMAC_FORCE_LINK(mac->id),
			MTK_XGMAC_FORCE_LINK(mac->id), MTK_XGMAC_STS(mac->id));

		mcr = mtk_r32(mac->hw, MTK_XMAC_MCR(mac->id));
		mcr &= ~(XMAC_MCR_FORCE_TX_FC | XMAC_MCR_FORCE_RX_FC | XMAC_MCR_TRX_DISABLE);
		/* Configure pause modes -
		 * phylink will avoid these for half duplex
		 */
		if (tx_pause)
			mcr |= XMAC_MCR_FORCE_TX_FC;
		if (rx_pause)
			mcr |= XMAC_MCR_FORCE_RX_FC;

		mtk_w32(mac->hw, mcr, MTK_XMAC_MCR(mac->id));
	}
}

static void mtk_mac_link_up(struct phylink_config *config,
			    struct phy_device *phy,
			    unsigned int mode, phy_interface_t interface,
			    int speed, int duplex, bool tx_pause, bool rx_pause)
{
	struct mtk_mac *mac = container_of(config, struct mtk_mac,
					   phylink_config);

	if (mtk_interface_mode_is_xgmii(mac->hw, interface))
		mtk_xgdm_mac_link_up(mac, phy, mode, interface, speed, duplex,
				     tx_pause, rx_pause);
	else
		mtk_gdm_mac_link_up(mac, phy, mode, interface, speed, duplex,
				    tx_pause, rx_pause);
}

static void mtk_mac_disable_tx_lpi(struct phylink_config *config)
{
	struct mtk_mac *mac = container_of(config, struct mtk_mac,
					   phylink_config);
	struct mtk_eth *eth = mac->hw;

	mtk_m32(eth, MAC_MCR_EEE100M | MAC_MCR_EEE1G, 0, MTK_MAC_MCR(mac->id));
}

static int mtk_mac_enable_tx_lpi(struct phylink_config *config, u32 timer,
				 bool tx_clk_stop)
{
	struct mtk_mac *mac = container_of(config, struct mtk_mac,
					   phylink_config);
	struct mtk_eth *eth = mac->hw;
	u32 val;

	if (mtk_interface_mode_is_xgmii(eth, mac->interface))
		return -EOPNOTSUPP;

	/* Tx idle timer in ms */
	timer = DIV_ROUND_UP(timer, 1000);

	/* If the timer is zero, then set LPI_MODE, which allows the
	 * system to enter LPI mode immediately rather than waiting for
	 * the LPI threshold.
	 */
	if (!timer)
		val = MAC_EEE_LPI_MODE;
	else if (FIELD_FIT(MAC_EEE_LPI_TXIDLE_THD, timer))
		val = FIELD_PREP(MAC_EEE_LPI_TXIDLE_THD, timer);
	else
		val = MAC_EEE_LPI_TXIDLE_THD;

	if (tx_clk_stop)
		val |= MAC_EEE_CKG_TXIDLE;

	/* PHY Wake-up time, this field does not have a reset value, so use the
	 * reset value from MT7531 (36us for 100M and 17us for 1000M).
	 */
	val |= FIELD_PREP(MAC_EEE_WAKEUP_TIME_1000, 17) |
	       FIELD_PREP(MAC_EEE_WAKEUP_TIME_100, 36);

	mtk_w32(eth, val, MTK_MAC_EEECR(mac->id));
	mtk_m32(eth, 0, MAC_MCR_EEE100M | MAC_MCR_EEE1G, MTK_MAC_MCR(mac->id));

	return 0;
}

static const struct phylink_mac_ops mtk_phylink_ops = {
	.mac_prepare = mtk_mac_prepare,
	.mac_config = mtk_mac_config,
	.mac_finish = mtk_mac_finish,
	.mac_link_down = mtk_mac_link_down,
	.mac_link_up = mtk_mac_link_up,
	.mac_disable_tx_lpi = mtk_mac_disable_tx_lpi,
	.mac_enable_tx_lpi = mtk_mac_enable_tx_lpi,
};

static void rt5350_mac_config(struct phylink_config *config, unsigned int mode,
				const struct phylink_link_state *state)
{
}

static void rt5350_mac_link_down(struct phylink_config *config, unsigned int mode,
				phy_interface_t interface)
{
}

static void rt5350_mac_link_up(struct phylink_config *config,
			    struct phy_device *phy,
			    unsigned int mode, phy_interface_t interface,
			    int speed, int duplex, bool tx_pause, bool rx_pause)
{
}

/* MT76x8 (rt5350-eth) does not expose any MAC control registers */
static const struct phylink_mac_ops rt5350_phylink_ops = {
	.mac_config = rt5350_mac_config,
	.mac_link_down = rt5350_mac_link_down,
	.mac_link_up = rt5350_mac_link_up,
};

static void mtk_mdio_config(struct mtk_eth *eth)
{
	u32 val;

	/* Configure MDC Divider */
	val = FIELD_PREP(PPSC_MDC_CFG, eth->mdc_divider);

	/* Configure MDC Turbo Mode */
	if (mtk_is_netsys_v3_or_greater(eth))
		mtk_m32(eth, 0, MISC_MDC_TURBO, MTK_MAC_MISC_V3);
	else
		val |= PPSC_MDC_TURBO;

	mtk_m32(eth, PPSC_MDC_CFG, val, MTK_PPSC);
}

static int mtk_mdio_init(struct mtk_eth *eth)
{
	unsigned int max_clk = 2500000;
	struct device_node *mii_np;
	int ret;
	u32 val;

	mii_np = of_get_available_child_by_name(eth->dev->of_node, "mdio-bus");
	if (!mii_np) {
		dev_err(eth->dev, "no %s child node found", "mdio-bus");
		return -ENODEV;
	}

	eth->mii_bus = devm_mdiobus_alloc(eth->dev);
	if (!eth->mii_bus) {
		ret = -ENOMEM;
		goto err_put_node;
	}

	eth->mii_bus->name = "mdio";
	eth->mii_bus->read = mtk_mdio_read_c22;
	eth->mii_bus->write = mtk_mdio_write_c22;
	eth->mii_bus->read_c45 = mtk_mdio_read_c45;
	eth->mii_bus->write_c45 = mtk_mdio_write_c45;
	eth->mii_bus->priv = eth;
	eth->mii_bus->parent = eth->dev;

	snprintf(eth->mii_bus->id, MII_BUS_ID_SIZE, "%pOFn", mii_np);

	if (!of_property_read_u32(mii_np, "clock-frequency", &val)) {
		if (val > MDC_MAX_FREQ || val < MDC_MAX_FREQ / MDC_MAX_DIVIDER) {
			dev_err(eth->dev, "MDIO clock frequency out of range");
			ret = -EINVAL;
			goto err_put_node;
		}
		max_clk = val;
	}
	eth->mdc_divider = min_t(unsigned int, DIV_ROUND_UP(MDC_MAX_FREQ, max_clk), 63);
	mtk_mdio_config(eth);
	dev_dbg(eth->dev, "MDC is running on %d Hz\n", MDC_MAX_FREQ / eth->mdc_divider);
	ret = of_mdiobus_register(eth->mii_bus, mii_np);

err_put_node:
	of_node_put(mii_np);
	return ret;
}

static void mtk_mdio_cleanup(struct mtk_eth *eth)
{
	if (!eth->mii_bus)
		return;

	mdiobus_unregister(eth->mii_bus);
}

static inline void mtk_tx_irq_disable(struct mtk_eth *eth, u32 mask)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&eth->tx_irq_lock, flags);
	val = mtk_r32(eth, eth->soc->reg_map->tx_irq_mask);
	mtk_w32(eth, val & ~mask, eth->soc->reg_map->tx_irq_mask);
	spin_unlock_irqrestore(&eth->tx_irq_lock, flags);
}

static inline void mtk_tx_irq_enable(struct mtk_eth *eth, u32 mask)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&eth->tx_irq_lock, flags);
	val = mtk_r32(eth, eth->soc->reg_map->tx_irq_mask);
	mtk_w32(eth, val | mask, eth->soc->reg_map->tx_irq_mask);
	spin_unlock_irqrestore(&eth->tx_irq_lock, flags);
}

static inline void mtk_rx_irq_disable(struct mtk_eth *eth, u32 mask)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&eth->rx_irq_lock, flags);
	val = mtk_r32(eth, eth->soc->reg_map->pdma.irq_mask);
	mtk_w32(eth, val & ~mask, eth->soc->reg_map->pdma.irq_mask);
	spin_unlock_irqrestore(&eth->rx_irq_lock, flags);
}

static inline void mtk_rx_irq_enable(struct mtk_eth *eth, u32 mask)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&eth->rx_irq_lock, flags);
	val = mtk_r32(eth, eth->soc->reg_map->pdma.irq_mask);
	mtk_w32(eth, val | mask, eth->soc->reg_map->pdma.irq_mask);
	spin_unlock_irqrestore(&eth->rx_irq_lock, flags);
}

static int mtk_set_mac_address(struct net_device *dev, void *p)
{
	int ret = eth_mac_addr(dev, p);
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	const char *macaddr = dev->dev_addr;

	if (ret)
		return ret;

	if (unlikely(test_bit(MTK_RESETTING, &mac->hw->state)))
		return -EBUSY;

	spin_lock_bh(&mac->hw->page_lock);
	if (MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628)) {
		mtk_w32(mac->hw, (macaddr[0] << 8) | macaddr[1],
			MT7628_SDM_MAC_ADRH);
		mtk_w32(mac->hw, (macaddr[2] << 24) | (macaddr[3] << 16) |
			(macaddr[4] << 8) | macaddr[5],
			MT7628_SDM_MAC_ADRL);
	} else {
		mtk_w32(mac->hw, (macaddr[0] << 8) | macaddr[1],
			MTK_GDMA_MAC_ADRH(mac->id));
		mtk_w32(mac->hw, (macaddr[2] << 24) | (macaddr[3] << 16) |
			(macaddr[4] << 8) | macaddr[5],
			MTK_GDMA_MAC_ADRL(mac->id));
	}
	spin_unlock_bh(&mac->hw->page_lock);

	return 0;
}

void mtk_stats_update_mac(struct mtk_mac *mac)
{
	struct mtk_hw_stats *hw_stats = mac->hw_stats;
	struct mtk_eth *eth = mac->hw;

	u64_stats_update_begin(&hw_stats->syncp);

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628)) {
		hw_stats->tx_packets += mtk_r32(mac->hw, MT7628_SDM_TPCNT);
		hw_stats->tx_bytes += mtk_r32(mac->hw, MT7628_SDM_TBCNT);
		hw_stats->rx_packets += mtk_r32(mac->hw, MT7628_SDM_RPCNT);
		hw_stats->rx_bytes += mtk_r32(mac->hw, MT7628_SDM_RBCNT);
		hw_stats->rx_checksum_errors +=
			mtk_r32(mac->hw, MT7628_SDM_CS_ERR);
	} else {
		const struct mtk_reg_map *reg_map = eth->soc->reg_map;
		unsigned int offs = hw_stats->reg_offset;
		u64 stats;

		hw_stats->rx_bytes += mtk_r32(mac->hw, reg_map->gdm1_cnt + offs);
		stats = mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x4 + offs);
		if (stats)
			hw_stats->rx_bytes += (stats << 32);
		hw_stats->rx_packets +=
			mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x8 + offs);
		hw_stats->rx_overflow +=
			mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x10 + offs);
		hw_stats->rx_fcs_errors +=
			mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x14 + offs);
		hw_stats->rx_short_errors +=
			mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x18 + offs);
		hw_stats->rx_long_errors +=
			mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x1c + offs);
		hw_stats->rx_checksum_errors +=
			mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x20 + offs);
		hw_stats->rx_flow_control_packets +=
			mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x24 + offs);

		if (mtk_is_netsys_v3_or_greater(eth)) {
			hw_stats->tx_skip +=
				mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x50 + offs);
			hw_stats->tx_collisions +=
				mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x54 + offs);
			hw_stats->tx_bytes +=
				mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x40 + offs);
			stats =  mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x44 + offs);
			if (stats)
				hw_stats->tx_bytes += (stats << 32);
			hw_stats->tx_packets +=
				mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x48 + offs);
		} else {
			hw_stats->tx_skip +=
				mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x28 + offs);
			hw_stats->tx_collisions +=
				mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x2c + offs);
			hw_stats->tx_bytes +=
				mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x30 + offs);
			stats =  mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x34 + offs);
			if (stats)
				hw_stats->tx_bytes += (stats << 32);
			hw_stats->tx_packets +=
				mtk_r32(mac->hw, reg_map->gdm1_cnt + 0x38 + offs);
		}
	}

	u64_stats_update_end(&hw_stats->syncp);
}

/* Names and offsets of the FE drop counters, in the order of eth->fe_drop.
 * Only the first three exist before NETSYS v3.
 */
static const struct {
	const char *name;
	u32 reg;
} mtk_fe_drop_regs[MTK_FE_DROP_NUM] = {
	{ "free_queue", MTK_FE_DROP_FQ },
	{ "flow_control", MTK_FE_DROP_FC },
	{ "ppe1", MTK_FE_DROP_PPE },
	{ "ppe0", MTK_FE_DROP_PPE0 },
	{ "ppe2", MTK_FE_DROP_PPE2 },
	{ "port0_disabled", MTK_FE_DROP_PD(0) },
	{ "port1_disabled", MTK_FE_DROP_PD(1) },
	{ "port2_disabled", MTK_FE_DROP_PD(2) },
	{ "port3_disabled", MTK_FE_DROP_PD(3) },
	{ "port4_disabled", MTK_FE_DROP_PD(4) },
	{ "port5_disabled", MTK_FE_DROP_PD(5) },
	{ "port6_disabled", MTK_FE_DROP_PD(6) },
	{ "port7_disabled", MTK_FE_DROP_PD(7) },
	{ "port8_disabled", MTK_FE_DROP_PD(8) },
	{ "port9_disabled", MTK_FE_DROP_PD(9) },
	{ "port10_disabled", MTK_FE_DROP_PD(10) },
	{ "port11_disabled", MTK_FE_DROP_PD(11) },
	{ "port12_disabled", MTK_FE_DROP_PD(12) },
	{ "port13_disabled", MTK_FE_DROP_PD(13) },
	{ "port14_disabled", MTK_FE_DROP_PD(14) },
};

int mtk_fe_drop_count(struct mtk_eth *eth)
{
	return mtk_is_netsys_v3_or_greater(eth) ? MTK_FE_DROP_NUM : 3;
}

const char *mtk_fe_drop_name(int i)
{
	return mtk_fe_drop_regs[i].name;
}

/* Add the counters read since the last call to the running totals */
void mtk_fe_drop_update(struct mtk_eth *eth)
{
	int i, n = mtk_fe_drop_count(eth);

	spin_lock_bh(&eth->fe_drop_lock);
	for (i = 0; i < n; i++)
		eth->fe_drop[i] += mtk_r32(eth, mtk_fe_drop_regs[i].reg);
	spin_unlock_bh(&eth->fe_drop_lock);
}

static void mtk_stats_update(struct mtk_eth *eth)
{
	int i;

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->mac[i] || !eth->mac[i]->hw_stats)
			continue;
		if (spin_trylock(&eth->mac[i]->hw_stats->stats_lock)) {
			mtk_stats_update_mac(eth->mac[i]);
			spin_unlock(&eth->mac[i]->hw_stats->stats_lock);
		}
	}
}

/* MTK_GDM1_AF and MTK_GDM2_AF describe a two-GDM frame engine and are the
 * only trigger the driver has for draining the counters from the hot path.
 * On NETSYS v3 that trigger does not fire, so drain them on a timer as well.
 */
static void mtk_stats_work(struct work_struct *work)
{
	struct delayed_work *del_work = to_delayed_work(work);
	struct mtk_eth *eth = container_of(del_work, struct mtk_eth,
					   stats_work);

	if (test_bit(MTK_HW_INIT, &eth->state) &&
	    !test_bit(MTK_RESETTING, &eth->state)) {
		/* mtk_stats_update() is written for the NAPI path and takes
		 * stats_lock with spin_trylock().  Keep the lock out of two
		 * different contexts.
		 */
		local_bh_disable();
		mtk_stats_update(eth);
		local_bh_enable();
		mtk_fe_drop_update(eth);
	}

	schedule_delayed_work(&eth->stats_work, MTK_STATS_DRAIN_TIMEOUT);
}

static void mtk_get_stats64(struct net_device *dev,
			    struct rtnl_link_stats64 *storage)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_hw_stats *hw_stats = mac->hw_stats;
	unsigned int start;

	if (netif_running(dev) && netif_device_present(dev)) {
		if (spin_trylock_bh(&hw_stats->stats_lock)) {
			mtk_stats_update_mac(mac);
			spin_unlock_bh(&hw_stats->stats_lock);
		}
	}

	do {
		start = u64_stats_fetch_begin(&hw_stats->syncp);
		storage->rx_packets = hw_stats->rx_packets;
		storage->tx_packets = hw_stats->tx_packets;
		storage->rx_bytes = hw_stats->rx_bytes;
		storage->tx_bytes = hw_stats->tx_bytes;
		storage->collisions = hw_stats->tx_collisions;
		storage->rx_length_errors = hw_stats->rx_short_errors +
			hw_stats->rx_long_errors;
		storage->rx_over_errors = hw_stats->rx_overflow;
		storage->rx_crc_errors = hw_stats->rx_fcs_errors;
		storage->rx_errors = hw_stats->rx_checksum_errors;
		storage->tx_aborted_errors = hw_stats->tx_skip;
	} while (u64_stats_fetch_retry(&hw_stats->syncp, start));

	storage->tx_errors = dev->stats.tx_errors;
	storage->rx_dropped = dev->stats.rx_dropped;
	storage->tx_dropped = dev->stats.tx_dropped;
}

static inline int mtk_max_frag_size(struct mtk_eth *eth, int mtu)
{
	/* make sure buf_size will be at least max rx buffer length*/
	if (mtu + MTK_RX_ETH_HLEN < eth->rx_buf_len)
		mtu = eth->rx_buf_len - MTK_RX_ETH_HLEN;

	return SKB_DATA_ALIGN(MTK_RX_HLEN + mtu) +
		SKB_DATA_ALIGN(sizeof(struct skb_shared_info));
}

static inline int mtk_max_buf_size(struct mtk_eth *eth, int frag_size)
{
	int buf_size = frag_size - NET_SKB_PAD - NET_IP_ALIGN -
		       SKB_DATA_ALIGN(sizeof(struct skb_shared_info));

	WARN_ON(buf_size < eth->rx_buf_len);

	return buf_size;
}

static bool mtk_rx_get_desc(struct mtk_eth *eth, struct mtk_rx_dma_v2 *rxd,
			    struct mtk_rx_dma_v2 *dma_rxd)
{
	rxd->rxd2 = READ_ONCE(dma_rxd->rxd2);
	if (!(rxd->rxd2 & RX_DMA_DONE))
		return false;

	/* Order the remaining descriptor words after the ownership word.
	 * READ_ONCE() only constrains the compiler, and a control
	 * dependency does not order subsequent loads on a weakly ordered
	 * CPU, so without this the engine-written fields may be read from
	 * before the engine filled them in.
	 */
	dma_rmb();

	rxd->rxd1 = READ_ONCE(dma_rxd->rxd1);
	rxd->rxd3 = READ_ONCE(dma_rxd->rxd3);
	rxd->rxd4 = READ_ONCE(dma_rxd->rxd4);
	if (mtk_is_netsys_v3_or_greater(eth)) {
		rxd->rxd5 = READ_ONCE(dma_rxd->rxd5);
		rxd->rxd6 = READ_ONCE(dma_rxd->rxd6);
		rxd->rxd7 = READ_ONCE(dma_rxd->rxd7);
	}

	return true;
}

static void *mtk_max_buf_alloc(unsigned int size, gfp_t gfp_mask)
{
	unsigned long data;

	data = __get_free_pages(gfp_mask | __GFP_COMP | __GFP_NOWARN,
				get_order(size));

	return (void *)data;
}

static void *mtk_dma_ring_alloc(struct mtk_eth *eth, size_t size,
				dma_addr_t *dma_handle, bool use_sram)
{
	void *dma_ring;

	if (use_sram && eth->sram_pool) {
		dma_ring = (void *)gen_pool_alloc(eth->sram_pool, size);
		if (!dma_ring)
			return dma_ring;
		*dma_handle = gen_pool_virt_to_phys(eth->sram_pool,
						    (unsigned long)dma_ring);
	} else {
		dma_ring = dma_alloc_coherent(eth->dma_dev, size, dma_handle,
					      GFP_KERNEL);
	}

	return dma_ring;
}

static void mtk_dma_ring_free(struct mtk_eth *eth, size_t size, void *dma_ring,
			      dma_addr_t dma_handle, bool in_sram)
{
	if (in_sram && eth->sram_pool)
		gen_pool_free(eth->sram_pool, (unsigned long)dma_ring, size);
	else
		dma_free_coherent(eth->dma_dev, size, dma_ring, dma_handle);
}

/* the qdma core needs scratch memory to be setup */
static int mtk_init_fq_dma(struct mtk_eth *eth)
{
	const struct mtk_soc_data *soc = eth->soc;
	dma_addr_t phy_ring_tail;
	int cnt = soc->tx.fq_dma_size;
	dma_addr_t dma_addr;
	int i, j, len;

	eth->scratch_ring = mtk_dma_ring_alloc(eth, TX_DESC_OFS(eth, cnt),
					       &eth->phy_scratch_ring, true);

	if (unlikely(!eth->scratch_ring))
		return -ENOMEM;

	phy_ring_tail = eth->phy_scratch_ring + TX_DESC_OFS(eth, cnt - 1);

	for (j = 0; j < DIV_ROUND_UP(soc->tx.fq_dma_size, MTK_FQ_DMA_LENGTH); j++) {
		len = min_t(int, cnt - j * MTK_FQ_DMA_LENGTH, MTK_FQ_DMA_LENGTH);
		eth->scratch_head[j] = kcalloc(len, MTK_QDMA_PAGE_SIZE, GFP_KERNEL);

		if (unlikely(!eth->scratch_head[j]))
			return -ENOMEM;

		dma_addr = dma_map_single(eth->dma_dev,
					  eth->scratch_head[j], len * MTK_QDMA_PAGE_SIZE,
					  DMA_FROM_DEVICE);

		if (unlikely(dma_mapping_error(eth->dma_dev, dma_addr)))
			return -ENOMEM;

		for (i = 0; i < len; i++) {
			struct mtk_tx_dma_v2 *txd;

			txd = eth->scratch_ring + TX_DESC_OFS(eth, j * MTK_FQ_DMA_LENGTH + i);
			txd->txd1 = dma_addr + i * MTK_QDMA_PAGE_SIZE;
			if (j * MTK_FQ_DMA_LENGTH + i < cnt - 1)
				txd->txd2 = eth->phy_scratch_ring +
					    TX_DESC_OFS(eth, j * MTK_FQ_DMA_LENGTH + i + 1);
			else
				txd->txd2 = 0;

			txd->txd3 = TX_DMA_PLEN0(MTK_QDMA_PAGE_SIZE);
			if (MTK_HAS_CAPS(soc->caps, MTK_36BIT_DMA))
				txd->txd3 |= TX_DMA_PREP_ADDR64(dma_addr + i * MTK_QDMA_PAGE_SIZE);

			txd->txd4 = 0;
			if (mtk_is_netsys_v2_or_greater(eth)) {
				txd->txd5 = 0;
				txd->txd6 = 0;
				txd->txd7 = 0;
				txd->txd8 = 0;
			}
		}
	}

	mtk_w32(eth, eth->phy_scratch_ring, soc->reg_map->qdma.fq_head);
	mtk_w32(eth, phy_ring_tail, soc->reg_map->qdma.fq_tail);
	mtk_w32(eth, (cnt << 16) | cnt, soc->reg_map->qdma.fq_count);
	/* FQ_BUF_BLEN is bits 21:8 on NETSYS v3 */
	mtk_w32(eth, MTK_QDMA_PAGE_SIZE <<
		     (mtk_is_netsys_v3_or_greater(eth) ? 8 : 16),
		soc->reg_map->qdma.fq_blen);

	return 0;
}

static void *mtk_qdma_phys_to_virt(struct mtk_tx_ring *ring, u32 desc)
{
	return ring->dma + (desc - ring->phys);
}

static struct mtk_tx_buf *mtk_desc_to_tx_buf(struct mtk_tx_ring *ring,
					     void *txd, u32 txd_shift)
{
	int idx = (txd - ring->dma) >> txd_shift;

	return &ring->buf[idx];
}

static struct mtk_tx_dma *qdma_to_pdma(struct mtk_tx_ring *ring,
				       struct mtk_tx_dma *dma)
{
	return ring->dma_pdma - (struct mtk_tx_dma *)ring->dma + dma;
}

static int txd_to_idx(struct mtk_tx_ring *ring, void *dma, u32 txd_shift)
{
	return (dma - ring->dma) >> txd_shift;
}

static void mtk_tx_unmap(struct mtk_eth *eth, struct mtk_tx_buf *tx_buf,
			 struct xdp_frame_bulk *bq, bool napi)
{
	if (dma_unmap_len(tx_buf, dma_len0)) {
		dma_unmap_page(eth->dma_dev,
			       dma_unmap_addr(tx_buf, dma_addr0),
			       dma_unmap_len(tx_buf, dma_len0),
			       DMA_TO_DEVICE);
	}

	if (!MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA) &&
	    dma_unmap_len(tx_buf, dma_len1)) {
		dma_unmap_page(eth->dma_dev,
			       dma_unmap_addr(tx_buf, dma_addr1),
			       dma_unmap_len(tx_buf, dma_len1),
			       DMA_TO_DEVICE);
	}

	if (tx_buf->data && tx_buf->data != (void *)MTK_DMA_DUMMY_DESC) {
		if (tx_buf->type == MTK_TYPE_SKB) {
			struct sk_buff *skb = tx_buf->data;

			if (napi)
				napi_consume_skb(skb, napi);
			else
				dev_kfree_skb_any(skb);
		} else {
			struct xdp_frame *xdpf = tx_buf->data;

			if (napi && tx_buf->type == MTK_TYPE_XDP_TX)
				xdp_return_frame_rx_napi(xdpf);
			else if (bq)
				xdp_return_frame_bulk(xdpf, bq);
			else
				xdp_return_frame(xdpf);
		}
	}
	tx_buf->data = NULL;
}

static void setup_tx_buf(struct mtk_eth *eth, struct mtk_tx_buf *tx_buf,
			 struct mtk_tx_dma *txd, dma_addr_t mapped_addr,
			 size_t size, int idx)
{
	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA)) {
		dma_unmap_addr_set(tx_buf, dma_addr0, mapped_addr);
		dma_unmap_len_set(tx_buf, dma_len0, size);
	} else {
		if (idx & 1) {
			txd->txd3 = mapped_addr;
			txd->txd2 |= TX_DMA_PLEN1(size);
			dma_unmap_addr_set(tx_buf, dma_addr1, mapped_addr);
			dma_unmap_len_set(tx_buf, dma_len1, size);
		} else {
			tx_buf->data = (void *)MTK_DMA_DUMMY_DESC;
			txd->txd1 = mapped_addr;
			txd->txd2 = TX_DMA_PLEN0(size);
			dma_unmap_addr_set(tx_buf, dma_addr0, mapped_addr);
			dma_unmap_len_set(tx_buf, dma_len0, size);
		}
	}
}

static bool mtk_uses_dsa(struct net_device *dev)
{
#if IS_ENABLED(CONFIG_NET_DSA)
	return netdev_uses_dsa(dev) &&
	       dev->dsa_ptr->tag_ops->proto == DSA_TAG_PROTO_MTK;
#else
	return false;
#endif
}

/* The GDM transmit checksum engine is programmed with a single descriptor bit
 * (TX_DMA_CHKSUM / TX_DMA_CHKSUM_V2) and no header offsets, so it locates the
 * L3 and L4 headers by parsing the frame itself.  A DSA tagger that prepends
 * an opaque header hides those headers from the parser, and checksum offload
 * has to be refused on a conduit using such a tag.
 *
 * A tag_8021q based tagger hides nothing: dsa_8021q_xmit() inserts a real
 * 802.1Q header with vlan_insert_tag(), so what reaches the GDM is an ordinary
 * VLAN tagged Ethernet frame.  The parser handles those - the same hardware
 * inserts VLAN tags itself via TX_DMA_INS_VLAN(_V2), which it could not place
 * correctly against a parser unable to find the tag.
 */
static bool mtk_dsa_tag_hides_l3_hdr(struct net_device *dev)
{
#if IS_ENABLED(CONFIG_NET_DSA)
	if (!netdev_uses_dsa(dev))
		return false;

	switch (dev->dsa_ptr->tag_ops->proto) {
	case DSA_TAG_PROTO_MTK:
	case DSA_TAG_PROTO_MXL862_8021Q:
		return false;
	default:
		return true;
	}
#else
	return false;
#endif
}

static void mtk_tx_set_dma_desc_v1(struct net_device *dev, void *txd,
				   struct mtk_tx_dma_desc_info *info)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	struct mtk_tx_dma *desc = txd;
	u32 data;

	WRITE_ONCE(desc->txd1, info->addr);

	data = TX_DMA_SWC | TX_DMA_PLEN0(info->size) |
	       FIELD_PREP(TX_DMA_PQID, info->qid);
	if (info->last)
		data |= TX_DMA_LS0;
	WRITE_ONCE(desc->txd3, data);

	data = (mac->id + 1) << TX_DMA_FPORT_SHIFT; /* forward port */
	if (info->first) {
		if (info->gso)
			data |= TX_DMA_TSO;
		/* tx checksum offload */
		if (info->csum)
			data |= TX_DMA_CHKSUM;
		/* vlan header offload */
		if (info->vlan)
			data |= TX_DMA_INS_VLAN | info->vlan_tci;
	}
	WRITE_ONCE(desc->txd4, data);
}

static void mtk_tx_set_dma_desc_v2(struct net_device *dev, void *txd,
				   struct mtk_tx_dma_desc_info *info)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_tx_dma_v2 *desc = txd;
	struct mtk_eth *eth = mac->hw;
	u32 data;

	WRITE_ONCE(desc->txd1, info->addr);

	data = TX_DMA_PLEN0(info->size);
	if (info->last)
		data |= TX_DMA_LS0;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_36BIT_DMA))
		data |= TX_DMA_PREP_ADDR64(info->addr);

	WRITE_ONCE(desc->txd3, data);

	 /* set forward port */
	switch (mac->id) {
	case MTK_GMAC1_ID:
		data = PSE_GDM1_PORT << TX_DMA_FPORT_SHIFT_V2;
		break;
	case MTK_GMAC2_ID:
		data = PSE_GDM2_PORT << TX_DMA_FPORT_SHIFT_V2;
		break;
	case MTK_GMAC3_ID:
		data = PSE_GDM3_PORT << TX_DMA_FPORT_SHIFT_V2;
		break;
	}

	data |= TX_DMA_SWC_V2 | QID_BITS_V2(info->qid);
	WRITE_ONCE(desc->txd4, data);

	data = 0;
	if (info->first) {
		if (info->gso)
			data |= TX_DMA_TSO_V2;
		/* tx checksum offload */
		if (info->csum)
			data |= TX_DMA_CHKSUM_V2;
		if (mtk_is_netsys_v3_or_greater(eth) && mtk_uses_dsa(dev))
			data |= TX_DMA_SPTAG_V3;
	}
	WRITE_ONCE(desc->txd5, data);

	data = 0;
	if (info->first && info->vlan)
		data |= TX_DMA_INS_VLAN_V2 | info->vlan_tci;
	WRITE_ONCE(desc->txd6, data);

	WRITE_ONCE(desc->txd7, 0);
	WRITE_ONCE(desc->txd8, 0);
}

static void mtk_tx_set_dma_desc(struct net_device *dev, void *txd,
				struct mtk_tx_dma_desc_info *info)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;

	if (mtk_is_netsys_v2_or_greater(eth))
		mtk_tx_set_dma_desc_v2(dev, txd, info);
	else
		mtk_tx_set_dma_desc_v1(dev, txd, info);
}

static int mtk_tx_map(struct sk_buff *skb, struct net_device *dev,
		      int tx_num, struct mtk_tx_ring *ring, bool gso)
{
	struct mtk_tx_dma_desc_info txd_info = {
		.size = skb_headlen(skb),
		.gso = gso,
		.csum = skb->ip_summed == CHECKSUM_PARTIAL,
		.vlan = skb_vlan_tag_present(skb),
		.qid = skb_get_queue_mapping(skb),
		.vlan_tci = skb_vlan_tag_get(skb),
		.first = true,
		.last = !skb_is_nonlinear(skb),
	};
	struct netdev_queue *txq;
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	const struct mtk_soc_data *soc = eth->soc;
	struct mtk_tx_dma *itxd, *txd;
	struct mtk_tx_dma *itxd_pdma, *txd_pdma;
	struct mtk_tx_buf *itx_buf, *tx_buf;
	int i, n_desc = 1;
	int queue = skb_get_queue_mapping(skb);
	int k = 0;

	if (skb->len < MTK_MIN_TX_LENGTH) {
		/* __skb_put_padto() must not free the skb here: the caller
		 * frees it on every error return from this function.
		 */
		if (__skb_put_padto(skb, MTK_MIN_TX_LENGTH, false))
			return -ENOMEM;

		txd_info.last = !skb_is_nonlinear(skb);
		txd_info.size = skb_headlen(skb);
	}

	txq = netdev_get_tx_queue(dev, queue);
	itxd = ring->next_free;
	itxd_pdma = qdma_to_pdma(ring, itxd);
	if (itxd == READ_ONCE(ring->last_free))
		return -ENOMEM;

	itx_buf = mtk_desc_to_tx_buf(ring, itxd, soc->tx.desc_shift);
	memset(itx_buf, 0, sizeof(*itx_buf));

	txd_info.addr = dma_map_single(eth->dma_dev, skb->data, txd_info.size,
				       DMA_TO_DEVICE);
	if (unlikely(dma_mapping_error(eth->dma_dev, txd_info.addr)))
		return -ENOMEM;

	mtk_tx_set_dma_desc(dev, itxd, &txd_info);

	itx_buf->mac_id = mac->id;
	setup_tx_buf(eth, itx_buf, itxd_pdma, txd_info.addr, txd_info.size,
		     k++);

	/* TX SG offload */
	txd = itxd;
	txd_pdma = qdma_to_pdma(ring, txd);

	for (i = 0; i < skb_shinfo(skb)->nr_frags; i++) {
		skb_frag_t *frag = &skb_shinfo(skb)->frags[i];
		unsigned int offset = 0;
		int frag_size = skb_frag_size(frag);

		while (frag_size) {
			bool new_desc = true;

			if (MTK_HAS_CAPS(soc->caps, MTK_QDMA) ||
			    (i & 0x1)) {
				txd = mtk_qdma_phys_to_virt(ring, txd->txd2);
				txd_pdma = qdma_to_pdma(ring, txd);
				if (txd == READ_ONCE(ring->last_free))
					goto err_dma;

				n_desc++;
			} else {
				new_desc = false;
			}

			memset(&txd_info, 0, sizeof(struct mtk_tx_dma_desc_info));
			txd_info.size = min_t(unsigned int, frag_size,
					      soc->tx.dma_max_len);
			txd_info.qid = queue;
			txd_info.last = i == skb_shinfo(skb)->nr_frags - 1 &&
					!(frag_size - txd_info.size);
			txd_info.addr = skb_frag_dma_map(eth->dma_dev, frag,
							 offset, txd_info.size,
							 DMA_TO_DEVICE);
			if (unlikely(dma_mapping_error(eth->dma_dev, txd_info.addr)))
				goto err_dma;

			mtk_tx_set_dma_desc(dev, txd, &txd_info);

			tx_buf = mtk_desc_to_tx_buf(ring, txd,
						    soc->tx.desc_shift);
			if (new_desc)
				memset(tx_buf, 0, sizeof(*tx_buf));
			tx_buf->data = (void *)MTK_DMA_DUMMY_DESC;
			tx_buf->mac_id = mac->id;

			setup_tx_buf(eth, tx_buf, txd_pdma, txd_info.addr,
				     txd_info.size, k++);

			frag_size -= txd_info.size;
			offset += txd_info.size;
		}
	}

	/* Attach the skb to the job's last descriptor, not its first.
	 *
	 * The QDMA releases descriptors progressively: a descriptor's DDONE
	 * bit asserts that the engine has consumed that descriptor's buffer,
	 * not that the job it belongs to has finished.  mtk_poll_tx_qdma()
	 * reclaims in submission order, so with the skb on the first
	 * descriptor it is freed - dropping every fragment page reference of
	 * the whole job - as soon as the engine is done with the first
	 * buffer, while the remaining buffers may still be queued for fetch.
	 * Anything that then reuses or sanitises those pages (init_on_free
	 * zeroes them immediately) is read by the engine instead of the
	 * payload.  Keying the free to the last descriptor holds the pages
	 * until every buffer has been consumed.
	 */
	if (MTK_HAS_CAPS(soc->caps, MTK_QDMA)) {
		itx_buf->data = (void *)MTK_DMA_DUMMY_DESC;
		tx_buf = mtk_desc_to_tx_buf(ring, txd, soc->tx.desc_shift);
		tx_buf->type = MTK_TYPE_SKB;
		tx_buf->data = skb;
	} else {
		itx_buf->type = MTK_TYPE_SKB;
		itx_buf->data = skb;
	}

	if (!MTK_HAS_CAPS(soc->caps, MTK_QDMA)) {
		if (k & 0x1)
			txd_pdma->txd2 |= TX_DMA_LS0;
		else
			txd_pdma->txd2 |= TX_DMA_LS1;
	}

	netdev_tx_sent_queue(txq, skb->len);
	skb_tx_timestamp(skb);

	ring->next_free = mtk_qdma_phys_to_virt(ring, txd->txd2);
	atomic_sub(n_desc, &ring->free_count);

	/* make sure that all changes to the dma ring are flushed before we
	 * continue
	 */
	wmb();

	if (MTK_HAS_CAPS(soc->caps, MTK_QDMA)) {
		if (netif_xmit_stopped(txq) || !netdev_xmit_more())
			mtk_w32(eth, txd->txd2, soc->reg_map->qdma.ctx_ptr);
	} else {
		int next_idx;

		next_idx = NEXT_DESP_IDX(txd_to_idx(ring, txd, soc->tx.desc_shift),
					 ring->dma_size);
		mtk_w32(eth, next_idx, MT7628_TX_CTX_IDX0);
	}

	return 0;

err_dma:
	do {
		tx_buf = mtk_desc_to_tx_buf(ring, itxd, soc->tx.desc_shift);

		/* unmap dma */
		mtk_tx_unmap(eth, tx_buf, NULL, false);

		itxd->txd3 = TX_DMA_LS0 | TX_DMA_OWNER_CPU;
		if (!MTK_HAS_CAPS(soc->caps, MTK_QDMA))
			itxd_pdma->txd2 = TX_DMA_DESP2_DEF;

		itxd = mtk_qdma_phys_to_virt(ring, itxd->txd2);
		itxd_pdma = qdma_to_pdma(ring, itxd);
	} while (itxd != txd);

	return -ENOMEM;
}

static int mtk_cal_txd_req(struct mtk_eth *eth, struct sk_buff *skb)
{
	int i, nfrags = 1;
	skb_frag_t *frag;

	if (skb_is_gso(skb)) {
		for (i = 0; i < skb_shinfo(skb)->nr_frags; i++) {
			frag = &skb_shinfo(skb)->frags[i];
			nfrags += DIV_ROUND_UP(skb_frag_size(frag),
					       eth->soc->tx.dma_max_len);
		}
	} else {
		nfrags += skb_shinfo(skb)->nr_frags;
	}

	return nfrags;
}

static int mtk_queue_stopped(struct mtk_eth *eth)
{
	int i;

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i])
			continue;
		if (netif_queue_stopped(eth->netdev[i]))
			return 1;
	}

	return 0;
}

static void mtk_wake_queue(struct mtk_eth *eth)
{
	int i;

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i])
			continue;
		netif_tx_wake_all_queues(eth->netdev[i]);
	}
}

static bool mtk_skb_has_small_frag(struct sk_buff *skb)
{
	int min_size = 16;
	int i;

	if (skb_headlen(skb) < min_size)
		return true;

	for (i = 0; i < skb_shinfo(skb)->nr_frags; i++)
		if (skb_frag_size(&skb_shinfo(skb)->frags[i]) < min_size)
			return true;

	return false;
}

static netdev_tx_t mtk_start_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	struct mtk_tx_ring *ring = &eth->tx_ring;
	struct net_device_stats *stats = &dev->stats;
	struct sk_buff *segs, *next;
	bool gso = false;
	int tx_num;

	if (skb_vlan_tag_present(skb) &&
	    !eth_proto_is_802_3(eth_hdr(skb)->h_proto)) {
		skb = __vlan_hwaccel_push_inside(skb);
		if (!skb)
			goto dropped;
	}

	/* normally we can rely on the stack not calling this more than once,
	 * however we have 2 queues running on the same ring so we need to lock
	 * the ring access
	 */
	spin_lock(&eth->page_lock);

	if (unlikely(test_bit(MTK_RESETTING, &eth->state)))
		goto drop;

	tx_num = mtk_cal_txd_req(eth, skb);
	/* Pairs with the smp_wmb() in the completion path: a free_count
	 * read that already reflects a reclaim must not be combined with a
	 * stale ring->last_free when the descriptors are laid down below.
	 */
	smp_rmb();
	if (unlikely(atomic_read(&ring->free_count) <= tx_num)) {
		netif_tx_stop_all_queues(dev);
		netif_err(eth, tx_queued, dev,
			  "Tx Ring full when queue awake!\n");
		spin_unlock(&eth->page_lock);
		return NETDEV_TX_BUSY;
	}

	if (mtk_is_netsys_v1(eth) &&
	    skb_is_gso(skb) && mtk_skb_has_small_frag(skb)) {
		segs = skb_gso_segment(skb, dev->features & ~NETIF_F_ALL_TSO);
		if (IS_ERR(segs))
			goto drop;

		if (segs) {
			consume_skb(skb);
			skb = segs;
		}
	}

	/* TSO: fill MSS info in tcp checksum field */
	if (skb_is_gso(skb)) {
		if (skb_cow_head(skb, 0)) {
			netif_warn(eth, tx_err, dev,
				   "GSO expand head fail.\n");
			goto drop;
		}

		if (skb_shinfo(skb)->gso_type &
				(SKB_GSO_TCPV4 | SKB_GSO_TCPV6)) {
			gso = true;
			tcp_hdr(skb)->check = htons(skb_shinfo(skb)->gso_size);
		}
	}

	skb_list_walk_safe(skb, skb, next) {
		if ((mtk_is_netsys_v1(eth) &&
		     mtk_skb_has_small_frag(skb) && skb_linearize(skb)) ||
		    mtk_tx_map(skb, dev, tx_num, ring, gso) < 0) {
				stats->tx_dropped++;
				dev_kfree_skb_any(skb);
		}
	}

	if (unlikely(atomic_read(&ring->free_count) <= ring->thresh))
		netif_tx_stop_all_queues(dev);

	spin_unlock(&eth->page_lock);

	return NETDEV_TX_OK;

drop:
	spin_unlock(&eth->page_lock);
	dev_kfree_skb_any(skb);
dropped:
	stats->tx_dropped++;
	return NETDEV_TX_OK;
}

static void mtk_update_rx_cpu_idx(struct mtk_eth *eth, struct mtk_rx_ring *ring)
{
	mtk_w32(eth, ring->calc_idx, ring->crx_idx_reg);
}

static bool mtk_page_pool_enabled(struct mtk_eth *eth)
{
	return mtk_is_netsys_v2_or_greater(eth);
}

static struct page_pool *mtk_create_page_pool(struct mtk_eth *eth,
					      struct xdp_rxq_info *xdp_q,
					      int id, int size)
{
	struct page_pool_params pp_params = {
		.order = 0,
		.flags = PP_FLAG_DMA_MAP | PP_FLAG_DMA_SYNC_DEV,
		.pool_size = size,
		.nid = NUMA_NO_NODE,
		.dev = eth->dma_dev,
		.offset = MTK_PP_HEADROOM,
		.max_len = MTK_PP_MAX_BUF_SIZE,
	};
	struct page_pool *pp;
	int err;

	pp_params.dma_dir = rcu_access_pointer(eth->prog) ? DMA_BIDIRECTIONAL
							  : DMA_FROM_DEVICE;
	pp = page_pool_create(&pp_params);
	if (IS_ERR(pp))
		return pp;

	err = __xdp_rxq_info_reg(xdp_q, eth->dummy_dev, id,
				 eth->rx_napi[id].napi.napi_id, PAGE_SIZE);
	if (err < 0)
		goto err_free_pp;

	err = xdp_rxq_info_reg_mem_model(xdp_q, MEM_TYPE_PAGE_POOL, pp);
	if (err)
		goto err_unregister_rxq;

	return pp;

err_unregister_rxq:
	xdp_rxq_info_unreg(xdp_q);
err_free_pp:
	page_pool_destroy(pp);

	return ERR_PTR(err);
}

static void *mtk_page_pool_get_buff(struct page_pool *pp, dma_addr_t *dma_addr,
				    gfp_t gfp_mask)
{
	struct page *page;

	page = page_pool_alloc_pages(pp, gfp_mask | __GFP_NOWARN);
	if (!page)
		return NULL;

	*dma_addr = page_pool_get_dma_addr(page) + MTK_PP_HEADROOM;
	return page_address(page);
}

static void mtk_rx_put_buff(struct mtk_rx_ring *ring, void *data, bool napi)
{
	if (ring->page_pool)
		page_pool_put_full_page(ring->page_pool,
					virt_to_head_page(data), napi);
	else
		skb_free_frag(data);
}

/* The copy limit of a ring. A frame copied out of a jumbo buffer costs a
 * memcpy and the cache maintenance of its own bytes, while a new buffer
 * costs an order-2 allocation and a cache clean of the whole buffer (9.2 KB)
 * when it is mapped, so a jumbo ring copies every frame of up to
 * MTK_RX_COPYBREAK_MAX bytes. Longer frames keep one buffer each.
 */
static u32 mtk_rx_copybreak(struct mtk_eth *eth, struct mtk_rx_ring *ring)
{
	if (READ_ONCE(eth->rx_copybreak_set))
		return READ_ONCE(eth->rx_copybreak);

	return ring->frag_size > PAGE_SIZE ? MTK_RX_COPYBREAK_MAX :
					     MTK_RX_COPYBREAK_DEFAULT;
}

static int mtk_xdp_frame_map(struct mtk_eth *eth, struct net_device *dev,
			     struct mtk_tx_dma_desc_info *txd_info,
			     struct mtk_tx_dma *txd, struct mtk_tx_buf *tx_buf,
			     void *data, u16 headroom, int index, bool dma_map)
{
	struct mtk_tx_ring *ring = &eth->tx_ring;
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_tx_dma *txd_pdma;

	if (dma_map) {  /* ndo_xdp_xmit */
		txd_info->addr = dma_map_single(eth->dma_dev, data,
						txd_info->size, DMA_TO_DEVICE);
		if (unlikely(dma_mapping_error(eth->dma_dev, txd_info->addr)))
			return -ENOMEM;
	} else {
		struct page *page = virt_to_head_page(data);

		txd_info->addr = page_pool_get_dma_addr(page) +
				 sizeof(struct xdp_frame) + headroom;
		dma_sync_single_for_device(eth->dma_dev, txd_info->addr,
					   txd_info->size, DMA_BIDIRECTIONAL);
	}
	mtk_tx_set_dma_desc(dev, txd, txd_info);

	tx_buf->mac_id = mac->id;
	tx_buf->type = dma_map ? MTK_TYPE_XDP_NDO : MTK_TYPE_XDP_TX;
	tx_buf->data = (void *)MTK_DMA_DUMMY_DESC;

	txd_pdma = qdma_to_pdma(ring, txd);
	setup_tx_buf(eth, tx_buf, txd_pdma, txd_info->addr, txd_info->size,
		     index);

	return 0;
}

static int mtk_xdp_submit_frame(struct mtk_eth *eth, struct xdp_frame *xdpf,
				struct net_device *dev, bool dma_map)
{
	struct skb_shared_info *sinfo = xdp_get_shared_info_from_frame(xdpf);
	const struct mtk_soc_data *soc = eth->soc;
	struct mtk_tx_ring *ring = &eth->tx_ring;
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_tx_dma_desc_info txd_info = {
		.size	= xdpf->len,
		.first	= true,
		.last	= !xdp_frame_has_frags(xdpf),
		.qid	= mac->id,
	};
	int err, index = 0, n_desc = 1, nr_frags;
	struct mtk_tx_buf *htx_buf, *tx_buf;
	struct mtk_tx_dma *htxd, *txd;
	void *data = xdpf->data;

	if (unlikely(test_bit(MTK_RESETTING, &eth->state)))
		return -EBUSY;

	nr_frags = unlikely(xdp_frame_has_frags(xdpf)) ? sinfo->nr_frags : 0;
	if (unlikely(atomic_read(&ring->free_count) <= 1 + nr_frags))
		return -EBUSY;

	spin_lock(&eth->page_lock);

	txd = ring->next_free;
	if (txd == READ_ONCE(ring->last_free)) {
		spin_unlock(&eth->page_lock);
		return -ENOMEM;
	}
	htxd = txd;

	tx_buf = mtk_desc_to_tx_buf(ring, txd, soc->tx.desc_shift);
	memset(tx_buf, 0, sizeof(*tx_buf));
	htx_buf = tx_buf;

	for (;;) {
		err = mtk_xdp_frame_map(eth, dev, &txd_info, txd, tx_buf,
					data, xdpf->headroom, index, dma_map);
		if (err < 0)
			goto unmap;

		if (txd_info.last)
			break;

		if (MTK_HAS_CAPS(soc->caps, MTK_QDMA) || (index & 0x1)) {
			txd = mtk_qdma_phys_to_virt(ring, txd->txd2);
			if (txd == READ_ONCE(ring->last_free))
				goto unmap;

			tx_buf = mtk_desc_to_tx_buf(ring, txd,
						    soc->tx.desc_shift);
			memset(tx_buf, 0, sizeof(*tx_buf));
			n_desc++;
		}

		memset(&txd_info, 0, sizeof(struct mtk_tx_dma_desc_info));
		txd_info.size = skb_frag_size(&sinfo->frags[index]);
		txd_info.last = index + 1 == nr_frags;
		txd_info.qid = mac->id;
		data = skb_frag_address(&sinfo->frags[index]);

		index++;
	}
	/* Store xdpf on the job's last descriptor, not its first, for the
	 * reason given in mtk_tx_map(): the QDMA asserts DDONE per
	 * descriptor as it consumes that descriptor's buffer, and
	 * mtk_poll_tx_qdma() reclaims in submission order, so a frame
	 * attached to the head is returned to the page pool while the
	 * fragment buffers behind it may still be queued for fetch.
	 */
	if (MTK_HAS_CAPS(soc->caps, MTK_QDMA))
		tx_buf->data = xdpf;
	else
		htx_buf->data = xdpf;

	if (!MTK_HAS_CAPS(soc->caps, MTK_QDMA)) {
		struct mtk_tx_dma *txd_pdma = qdma_to_pdma(ring, txd);

		if (index & 1)
			txd_pdma->txd2 |= TX_DMA_LS0;
		else
			txd_pdma->txd2 |= TX_DMA_LS1;
	}

	ring->next_free = mtk_qdma_phys_to_virt(ring, txd->txd2);
	atomic_sub(n_desc, &ring->free_count);

	/* make sure that all changes to the dma ring are flushed before we
	 * continue
	 */
	wmb();

	if (MTK_HAS_CAPS(soc->caps, MTK_QDMA)) {
		mtk_w32(eth, txd->txd2, soc->reg_map->qdma.ctx_ptr);
	} else {
		int idx;

		idx = txd_to_idx(ring, txd, soc->tx.desc_shift);
		mtk_w32(eth, NEXT_DESP_IDX(idx, ring->dma_size),
			MT7628_TX_CTX_IDX0);
	}

	spin_unlock(&eth->page_lock);

	return 0;

unmap:
	while (htxd != txd) {
		tx_buf = mtk_desc_to_tx_buf(ring, htxd, soc->tx.desc_shift);
		mtk_tx_unmap(eth, tx_buf, NULL, false);

		htxd->txd3 = TX_DMA_LS0 | TX_DMA_OWNER_CPU;
		if (!MTK_HAS_CAPS(soc->caps, MTK_QDMA)) {
			struct mtk_tx_dma *txd_pdma = qdma_to_pdma(ring, htxd);

			txd_pdma->txd2 = TX_DMA_DESP2_DEF;
		}

		htxd = mtk_qdma_phys_to_virt(ring, htxd->txd2);
	}

	spin_unlock(&eth->page_lock);

	return err;
}

static int mtk_xdp_xmit(struct net_device *dev, int num_frame,
			struct xdp_frame **frames, u32 flags)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_xdp_stats *xdp_stats;
	struct mtk_eth *eth = mac->hw;
	int i, nxmit = 0;

	if (unlikely(flags & ~XDP_XMIT_FLAGS_MASK))
		return -EINVAL;

	for (i = 0; i < num_frame; i++) {
		if (mtk_xdp_submit_frame(eth, frames[i], dev, true))
			break;
		nxmit++;
	}

	xdp_stats = this_cpu_ptr(mac->hw_stats->xdp_stats);
	u64_stats_update_begin(&xdp_stats->syncp);
	xdp_stats->tx_xdp_xmit += nxmit;
	xdp_stats->tx_xdp_xmit_errors += num_frame - nxmit;
	u64_stats_update_end(&xdp_stats->syncp);

	return nxmit;
}

static u32 mtk_xdp_run(struct mtk_eth *eth, struct mtk_rx_ring *ring,
		       struct xdp_buff *xdp, struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_xdp_stats *xdp_stats = this_cpu_ptr(mac->hw_stats->xdp_stats);
	u64 *count = &xdp_stats->rx_xdp_drop;
	struct bpf_prog *prog;
	u32 act = XDP_PASS;

	rcu_read_lock();

	prog = rcu_dereference(eth->prog);
	if (!prog)
		goto out;

	act = bpf_prog_run_xdp(prog, xdp);
	switch (act) {
	case XDP_PASS:
		count = &xdp_stats->rx_xdp_pass;
		goto update_stats;
	case XDP_REDIRECT:
		if (unlikely(xdp_do_redirect(dev, xdp, prog))) {
			act = XDP_DROP;
			break;
		}

		count = &xdp_stats->rx_xdp_redirect;
		goto update_stats;
	case XDP_TX: {
		struct xdp_frame *xdpf = xdp_convert_buff_to_frame(xdp);

		if (!xdpf || mtk_xdp_submit_frame(eth, xdpf, dev, false)) {
			count = &xdp_stats->rx_xdp_tx_errors;
			act = XDP_DROP;
			break;
		}

		count = &xdp_stats->rx_xdp_tx;
		goto update_stats;
	}
	default:
		bpf_warn_invalid_xdp_action(dev, prog, act);
		fallthrough;
	case XDP_ABORTED:
		trace_xdp_exception(dev, prog, act);
		fallthrough;
	case XDP_DROP:
		break;
	}

	page_pool_put_full_page(ring->page_pool,
				virt_to_head_page(xdp->data), true);

update_stats:
	u64_stats_update_begin(&xdp_stats->syncp);
	*count = *count + 1;
	u64_stats_update_end(&xdp_stats->syncp);
out:
	rcu_read_unlock();

	return act;
}

/* One delay-interrupt register moderates every RX ring (mtk_dim_rx() writes
 * pdma.rx_delay_irq once, for all of them), so the RX DIM instance is fed the
 * aggregate of the per-ring samples.  Each ring's counters have a single
 * writer -- its NAPI for packets and bytes, its hardirq for events -- and are
 * aligned u32s, so a concurrent reader sees either the old or the new value
 * and every one of them is monotonic.  Two samples taken in sequence under
 * dim_lock therefore never see the sum step backwards, which is all the
 * modular arithmetic in dim_calc_stats() requires.
 */
static void mtk_dim_rx_sample(struct mtk_eth *eth, struct dim_sample *sample)
{
	u32 events = 0, packets = 0, bytes = 0;
	int i;

	for (i = 0; i < MTK_RX_NAPI_NUM; i++) {
		const struct mtk_napi *rx_napi = &eth->rx_napi[i];

		events += READ_ONCE(rx_napi->rx_events);
		packets += READ_ONCE(rx_napi->rx_packets);
		bytes += READ_ONCE(rx_napi->rx_bytes);
	}

	dim_update_sample(events, packets, bytes, sample);
}

/* NETSYS v3: LRO ring idx (0..3) can be polled by the NAPI of a normal
 * ring (mtk_lro_pair_set): with RSS any of them, without it only LRO ring 0
 * (with RX ring 0)
 */
static bool mtk_lro_paired(struct mtk_eth *eth, int idx)
{
	return mtk_is_netsys_v3_or_greater(eth) && eth->hwlro &&
	       MTK_HAS_CAPS(eth->soc->caps, MTK_PDMA_INT) &&
	       (idx == 0 || MTK_HAS_CAPS(eth->soc->caps, MTK_RSS));
}

/* The normal ring whose NAPI polls LRO ring idx, -1 for none */
static int mtk_lro_pair(struct mtk_eth *eth, int idx)
{
	return READ_ONCE(eth->lro_pair[idx]);
}

static int mtk_poll_rx(struct napi_struct *napi, int budget,
		       struct mtk_eth *eth, struct mtk_rx_ring *ring)
{
	struct dim_sample dim_sample = {};
	struct mtk_napi *rx_napi = container_of(napi, struct mtk_napi, napi);
	bool xdp_flush = false;
	int idx;
	struct sk_buff *skb;
	u64 addr64 = 0;
	u8 *data, *new_data;
	struct mtk_rx_dma_v2 *rxd, trxd;
	int done = 0, bytes = 0, ret = 0;
	dma_addr_t dma_addr = DMA_MAPPING_ERROR;
	struct mtk_lro_run lro_run[MTK_LRO_RUN_SLOTS] = {};
	int ppe_idx = 0;

	if (unlikely(!ring))
		goto rx_done;

	while (done < budget) {
		unsigned int pktlen, *rxdcsum;

		/* Each iteration must decide the descriptor's address bits
		 * on its own: the release path below distinguishes "a new
		 * buffer was mapped" from "keep the one already in the
		 * descriptor" by testing this against DMA_MAPPING_ERROR.
		 */
		dma_addr = DMA_MAPPING_ERROR;
		struct net_device *netdev;
		u32 hash, reason;
		bool held = false;
		int mac = 0;

		idx = NEXT_DESP_IDX(ring->calc_idx, ring->dma_size);
		rxd = ring->dma + RX_DESC_OFS(eth, idx);
		data = ring->data[idx];

		if (unlikely(eth->lro_armed || eth->lro_draining)) {
			/* a superframe whose flow misses bytes before it
			 * waits for them (mtk_lro_gap_ahead)
			 */
			if (IS_HW_LRO_RING(eth, ring->ring_no)) {
				if (mtk_lro_gap_ahead(eth, rx_napi, ring))
					break;
			} else if (budget - done < 2 && budget > 1) {
				/* a segment of a flow on an LRO ring may need
				 * a frame of budget to wait for the ring
				 * (mtk_lro_catch_up): poll again instead
				 */
				ret = budget;
				break;
			}
		}

		if (!mtk_rx_get_desc(eth, &trxd, rxd))
			break;

		/* find out which mac the packet come from. values start at 1 */
		if (mtk_is_netsys_v3_or_greater(eth)) {
			u32 val = RX_DMA_GET_SPORT_V2(trxd.rxd5);

			switch (val) {
			case PSE_GDM1_PORT:
			case PSE_GDM2_PORT:
				mac = val - 1;
				break;
			case PSE_GDM3_PORT:
				mac = MTK_GMAC3_ID;
				break;
			default:
				break;
			}
		} else if (!MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628) &&
			   !(trxd.rxd4 & RX_DMA_SPECIAL_TAG)) {
			mac = RX_DMA_GET_SPORT(trxd.rxd4) - 1;
		}

		if (unlikely(mac < 0 || mac >= MTK_MAX_DEVS ||
			     !eth->netdev[mac]))
			goto release_desc;

		netdev = eth->netdev[mac];
		ppe_idx = eth->mac[mac]->ppe_idx;

		if (unlikely(test_bit(MTK_RESETTING, &eth->state)))
			goto release_desc;

		pktlen = RX_DMA_GET_PLEN0(trxd.rxd2);

		/* alloc new buffer */
		if (ring->page_pool) {
			struct page *page = virt_to_head_page(data);
			struct xdp_buff xdp;
			u32 ret, metasize;

			new_data = mtk_page_pool_get_buff(ring->page_pool,
							  &dma_addr,
							  GFP_ATOMIC);
			if (unlikely(!new_data)) {
				netdev->stats.rx_dropped++;
				goto release_desc;
			}

			dma_sync_single_for_cpu(eth->dma_dev,
				page_pool_get_dma_addr(page) + MTK_PP_HEADROOM,
				pktlen, page_pool_get_dma_dir(ring->page_pool));

			xdp_init_buff(&xdp, PAGE_SIZE, &ring->xdp_q);
			xdp_prepare_buff(&xdp, data, MTK_PP_HEADROOM, pktlen,
					 true);
			xdp_buff_clear_frags_flag(&xdp);

			ret = mtk_xdp_run(eth, ring, &xdp, netdev);
			if (ret == XDP_REDIRECT)
				xdp_flush = true;

			if (ret != XDP_PASS)
				goto skip_rx;

			skb = napi_build_skb(data, PAGE_SIZE);
			if (unlikely(!skb)) {
				page_pool_put_full_page(ring->page_pool,
							page, true);
				netdev->stats.rx_dropped++;
				goto skip_rx;
			}

			skb_reserve(skb, xdp.data - xdp.data_hard_start);
			skb_put(skb, xdp.data_end - xdp.data);
			metasize = xdp.data - xdp.data_meta;
			if (metasize)
				skb_metadata_set(skb, metasize);
			skb_mark_for_recycle(skb);
		} else if (pktlen <= mtk_rx_copybreak(eth, ring)) {
			/* A small frame is copied out so that its buffer can
			 * stay in the ring without an allocation or a map of
			 * the whole buffer. The skb's truesize then fits the
			 * frame, as a jumbo ring buffer would charge ~10 KB to
			 * a socket for a 60 byte frame. The frame starts
			 * NET_IP_ALIGN bytes after NET_SKB_PAD: the buffer is
			 * mapped at ip_align, and where that is 0 the engine
			 * moves the frame by two bytes (MTK_RX_2B_OFFSET).
			 */
			dma_addr = trxd.rxd1;
			if (MTK_HAS_CAPS(eth->soc->caps, MTK_36BIT_DMA))
				dma_addr |= RX_DMA_GET_ADDR64(trxd.rxd2);

			dma_sync_single_for_cpu(eth->dma_dev, dma_addr,
						pktlen + NET_IP_ALIGN,
						DMA_FROM_DEVICE);
			skb = napi_alloc_skb(napi, pktlen);
			if (likely(skb))
				skb_put_data(skb,
					     data + NET_SKB_PAD + NET_IP_ALIGN,
					     pktlen);
			dma_sync_single_for_device(eth->dma_dev, dma_addr,
						   pktlen + NET_IP_ALIGN,
						   DMA_FROM_DEVICE);
			new_data = data;
			if (unlikely(!skb)) {
				netdev->stats.rx_dropped++;
				goto skip_rx;
			}
		} else {
			if (ring->frag_size <= PAGE_SIZE)
				new_data = napi_alloc_frag(ring->frag_size);
			else
				new_data = mtk_max_buf_alloc(ring->frag_size, GFP_ATOMIC);

			if (unlikely(!new_data)) {
				netdev->stats.rx_dropped++;
				goto release_desc;
			}

			dma_addr = dma_map_single(eth->dma_dev,
				new_data + NET_SKB_PAD + eth->ip_align,
				ring->buf_size, DMA_FROM_DEVICE);
			if (unlikely(dma_mapping_error(eth->dma_dev,
						       dma_addr))) {
				skb_free_frag(new_data);
				netdev->stats.rx_dropped++;
				goto release_desc;
			}

			if (MTK_HAS_CAPS(eth->soc->caps, MTK_36BIT_DMA))
				addr64 = RX_DMA_GET_ADDR64(trxd.rxd2);

			/* The skb is built over the received bytes only, and
			 * the CPU has not touched the buffer since it was
			 * mapped, so only those bytes need syncing.  A full
			 * unmap sync would invalidate the whole buffer, which
			 * the jumbo rings size for the largest MTU: about
			 * 10 KB of cache maintenance per frame on a
			 * non-coherent SoC, for a 66 byte ACK as much as for
			 * a 9K frame. The frame can start NET_IP_ALIGN bytes
			 * into the mapping (MTK_RX_2B_OFFSET).
			 */
			dma_sync_single_for_cpu(eth->dma_dev,
						((u64)trxd.rxd1 | addr64),
						min_t(u32, pktlen + NET_IP_ALIGN,
						      ring->buf_size),
						DMA_FROM_DEVICE);
			dma_unmap_single_attrs(eth->dma_dev,
					       ((u64)trxd.rxd1 | addr64),
					       ring->buf_size, DMA_FROM_DEVICE,
					       DMA_ATTR_SKIP_CPU_SYNC);

			skb = napi_build_skb(data, ring->frag_size);
			if (unlikely(!skb)) {
				netdev->stats.rx_dropped++;
				skb_free_frag(data);
				goto skip_rx;
			}

			skb_reserve(skb, NET_SKB_PAD + NET_IP_ALIGN);
			skb_put(skb, pktlen);
		}

		skb->dev = netdev;
		bytes += skb->len;

		if (mtk_is_netsys_v3_or_greater(eth)) {
			reason = FIELD_GET(MTK_RXD5_PPE_CPU_REASON, trxd.rxd5);
			hash = trxd.rxd5 & MTK_RXD5_FOE_ENTRY;
			if (hash != MTK_RXD5_FOE_ENTRY)
				skb_set_hash(skb, jhash_1word(hash, 0),
					     PKT_HASH_TYPE_L4);
			rxdcsum = &trxd.rxd3;
		} else {
			reason = FIELD_GET(MTK_RXD4_PPE_CPU_REASON, trxd.rxd4);
			hash = trxd.rxd4 & MTK_RXD4_FOE_ENTRY;
			if (hash != MTK_RXD4_FOE_ENTRY)
				skb_set_hash(skb, jhash_1word(hash, 0),
					     PKT_HASH_TYPE_L4);
			rxdcsum = &trxd.rxd4;
		}

		if (*rxdcsum & eth->soc->rx.dma_l4_valid)
			skb->ip_summed = CHECKSUM_UNNECESSARY;
		else
			skb_checksum_none_assert(skb);
		skb->protocol = eth_type_trans(skb, netdev);

		/* When using VLAN untagging in combination with DSA, the
		 * hardware treats the MTK special tag as a VLAN and untags it.
		 */
		if (mtk_is_netsys_v1(eth) && (trxd.rxd2 & RX_DMA_VTAG) &&
		    mtk_uses_dsa(netdev)) {
			unsigned int port = RX_DMA_VPID(trxd.rxd3) & GENMASK(2, 0);

			if (port < ARRAY_SIZE(eth->dsa_meta) &&
			    eth->dsa_meta[port])
				skb_dst_set_noref(skb, &eth->dsa_meta[port]->dst);
		}

		if (reason == MTK_PPE_CPU_REASON_HIT_UNBIND_RATE_REACHED)
			mtk_ppe_check_skb(eth->ppe[ppe_idx], skb, hash);

		if (mtk_is_netsys_v3_or_greater(eth) && eth->hwlro) {
			if (IS_HW_LRO_RING(eth, ring->ring_no)) {
				int lro = ring->ring_no - 4;

				if (unlikely(!mtk_lro_hdr_check(eth, lro, skb,
								trxd.rxd6))) {
					netdev->stats.rx_dropped++;
					dev_kfree_skb_any(skb);
					goto skip_rx;
				}
				mtk_lro_superframe(eth, ring->ring_no - 4, skb,
						   trxd.rxd6);
				mtk_lro_rcv_mark(eth, lro, skb);
				if (unlikely(eth->lro_auto))
					mtk_lro_auto_end(eth, lro, skb);
			} else {
				u32 seq, end;
				int k = -1;

				if (unlikely(eth->lro_armed || eth->lro_paused ||
					     eth->lro_draining) &&
				    mtk_lro_split_check(eth, skb, ring->ring_no,
							&seq, &end, &k)) {
					struct mtk_rx_ring *lro_rx =
						&eth->rx_ring[MTK_HW_LRO_RING(eth, k)];

					bool full = false;

					if (budget - done > 1) {
						done += mtk_lro_catch_up(napi, eth,
									 lro_rx, seq,
									 budget - done - 1,
									 &full);
					} else {
						eth->lro_catch_budget++;
						full = true;
					}
					/* bytes before the segment are still
					 * on the LRO ring and the budget is
					 * spent: the segment waits for the
					 * next poll (mtk_lro_held_flush)
					 */
					if (full &&
					    READ_ONCE(eth->lro_flow[k].deliv_valid) &&
					    after(seq,
						  READ_ONCE(eth->lro_flow[k].deliv_end))) {
						held = true;
						rx_napi->held_k = k;
						rx_napi->held_seq = seq;
						rx_napi->held_end = end;
					}
				}
				if (k >= 0 && !held)
					mtk_lro_deliv_mark(eth, k, seq, end, false);
				if (unlikely(eth->lro_auto || eth->lro_engine) &&
				    hash != MTK_RXD5_FOE_ENTRY) {
					struct mtk_mac *m = netdev_priv(netdev);

					if (mtk_lro_run_count(lro_run, hash) &&
					    (m->lro_auto || m->lro_engine))
						mtk_lro_candidate(eth, m,
								  ring->ring_no,
								  skb);
				}
			}
		}

		if (eth->hwlro && mtk_hwlro_stats_ebl &&
		    IS_HW_LRO_RING(eth,ring->ring_no)) {
			hw_lro_stats_update(ring->ring_no, &trxd);
			hw_lro_flush_stats_update(ring->ring_no, &trxd);
		}

		skb_record_rx_queue(skb, 0);
		if (unlikely(held)) {
			rx_napi->held_skb = skb;
			eth->lro_catch_held++;
			ret = budget;
		} else {
			napi_gro_receive(napi, skb);
		}

skip_rx:
		ring->data[idx] = new_data;
		rxd->rxd1 = (unsigned int)dma_addr;
release_desc:
		if (MTK_HAS_CAPS(eth->soc->caps, MTK_36BIT_DMA)) {
			if (unlikely(dma_addr == DMA_MAPPING_ERROR))
				addr64 = FIELD_GET(RX_DMA_ADDR64_MASK,
						   rxd->rxd2);
			else
				addr64 = RX_DMA_PREP_ADDR64(dma_addr);
		}

		if (MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628))
			rxd->rxd2 = RX_DMA_LSO;
		else
			rxd->rxd2 = RX_DMA_PREP_PLEN0(ring->buf_size) | addr64;

		ring->calc_idx = idx;
		done++;
		if (unlikely(held))
			break;
	}

rx_done:
	if (done) {
		/* make sure that all changes to the dma ring are flushed before
		 * we continue
		 */
		wmb();
		mtk_update_rx_cpu_idx(eth, ring);
	}

	WRITE_ONCE(rx_napi->rx_packets, rx_napi->rx_packets + done);
	WRITE_ONCE(rx_napi->rx_bytes, rx_napi->rx_bytes + bytes);

	if (spin_trylock(&eth->dim_lock)) {
		mtk_dim_rx_sample(eth, &dim_sample);
		net_dim(&eth->rx_dim, &dim_sample);
		spin_unlock(&eth->dim_lock);
	}

	if (xdp_flush)
		xdp_do_flush();

	return ret ?: done;
}

/* The sequence number of the superframe in the next descriptor of LRO ring
 * lro, read from its buffer before mtk_poll_rx takes it: 1 and *seq set, 0
 * if the descriptor is not done, -1 for a frame that is no IPv4 TCP. The
 * frame starts NET_IP_ALIGN bytes after NET_SKB_PAD (mtk_poll_rx), the
 * mapping at NET_SKB_PAD + ip_align; only its first bytes are synced.
 */
static int mtk_lro_peek_seq(struct mtk_eth *eth, struct mtk_rx_ring *lro,
			    u32 *seq)
{
	u32 next = NEXT_DESP_IDX(lro->calc_idx, lro->dma_size);
	struct mtk_rx_dma_v2 *rxd = lro->dma + RX_DESC_OFS(eth, next);
	u32 rxd2 = READ_ONCE(rxd->rxd2);
	unsigned int off = ETH_HLEN, n;
	dma_addr_t dma_addr;
	const u8 *p;
	u16 proto;

	if (!(rxd2 & RX_DMA_DONE))
		return 0;
	dma_rmb();
	dma_addr = READ_ONCE(rxd->rxd1);
	if (MTK_HAS_CAPS(eth->soc->caps, MTK_36BIT_DMA))
		dma_addr |= RX_DMA_GET_ADDR64(rxd2);
	dma_sync_single_for_cpu(eth->dma_dev, dma_addr, MTK_HW_LRO_PEEK_LEN,
				DMA_FROM_DEVICE);
	p = lro->data[next] + NET_SKB_PAD + NET_IP_ALIGN;
	proto = get_unaligned_be16(p + ETH_HLEN - 2);
	for (n = 0; n < MTK_LRO_VLAN_DEPTH && eth_type_vlan(htons(proto)); n++) {
		proto = get_unaligned_be16(p + off + 2);
		off += VLAN_HLEN;
	}
	if (proto != ETH_P_IP || p[off + 9] != IPPROTO_TCP ||
	    off + (p[off] & 0xf) * 4 + 8 > MTK_HW_LRO_PEEK_LEN - NET_IP_ALIGN)
		return -1;
	*seq = get_unaligned_be32(p + off + (p[off] & 0xf) * 4 + 4);
	return 1;
}

/* LRO ring lro, polled by rx_napi with its normal ring: the next superframe
 * starts after the bytes its flow has delivered (deliv_end), so bytes of
 * the flow before it are still missing. They are on the normal ring: the
 * engine sent them there (PSH, out of sequence) before it closed this
 * aggregate, but the NAPI took the LRO ring while their descriptor was not
 * done yet. Hold the ring (true) so that mtk_napi_rx takes the normal ring
 * first, for at most MTK_HW_LRO_CATCH_US per position of the flow: bytes
 * lost on the way only come with TCP's retransmission, and the receiver must
 * see the segments after them to ask for it. A superframe mtk_lro_catch_up
 * takes is not held (lro_pass).
 */
static bool mtk_lro_gap_ahead(struct mtk_eth *eth, struct mtk_napi *rx_napi,
			      struct mtk_rx_ring *lro)
{
	int k = lro->ring_no - MTK_HW_LRO_RING(eth, 0);
	struct mtk_lro_flow *f;
	u32 seq;
	u64 now;
	int r;

	if (k < 0 || k >= MTK_HW_LRO_RING_NUM(eth) ||
	    mtk_lro_pair(eth, k) != rx_napi->rx_ring->ring_no)
		return false;
	f = &eth->lro_flow[k];
	f->why = MTK_LRO_WHY_PASS;
	if (rx_napi->lro_pass & BIT(k)) {
		rx_napi->lro_pass &= ~BIT(k);
		return false;
	}
	f->why = MTK_LRO_WHY_IDLE;
	if ((!f->armed && !f->draining) || !f->deliv_valid)
		return false;
	f->why = MTK_LRO_WHY_PEEK;
	r = mtk_lro_peek_seq(eth, lro, &seq);
	/* not done yet: stop here, as mtk_rx_get_desc() would, so that the
	 * check and the delivery see the descriptor in the same state (it
	 * could be done a moment later and go up unchecked)
	 */
	if (!r)
		return true;
	if (r < 0)
		return false;
	f->why = MTK_LRO_WHY_IN_ORDER;
	f->peek = seq;
	if (!after(seq, f->deliv_end))
		return false;
	f->why = MTK_LRO_WHY_LATE;
	now = ktime_get_ns();
	if (!f->gap_valid || f->gap_end != f->deliv_end) {
		f->gap_valid = true;
		f->gap_end = f->deliv_end;
		f->gap_t = now;
		eth->lro_gap_held++;
	} else if (now - f->gap_t > MTK_HW_LRO_CATCH_US * NSEC_PER_USEC) {
		f->gap_valid = false;
		eth->lro_gap_late++;
		return false;
	}
	rx_napi->lro_gap |= BIT(k);
	return true;
}

/* A segment of a flow on an LRO ring that mtk_poll_rx held, as the
 * superframes before it did not fit into the budget of that poll: before
 * anything else of the NAPI, take them now and deliver the segment, or keep
 * it when they do not fit again (the NAPI then polls again at once).
 * Returns the frames delivered.
 */
static int mtk_lro_held_flush(struct napi_struct *napi, struct mtk_eth *eth,
			      int budget)
{
	struct mtk_napi *rx_napi = container_of(napi, struct mtk_napi, napi);
	struct sk_buff *skb = rx_napi->held_skb;
	int k = rx_napi->held_k, done = 0;
	struct mtk_lro_flow *f = &eth->lro_flow[k];
	u32 seq = rx_napi->held_seq;
	bool full = false;

	if ((f->armed || f->draining) && READ_ONCE(f->deliv_valid) &&
	    after(seq, READ_ONCE(f->deliv_end))) {
		done = mtk_lro_catch_up(napi, eth,
					&eth->rx_ring[MTK_HW_LRO_RING(eth, k)],
					seq, budget - 1, &full);
		if (full && after(seq, READ_ONCE(f->deliv_end)))
			return done;
	}
	rx_napi->held_skb = NULL;
	mtk_lro_deliv_mark(eth, k, seq, rx_napi->held_end, false);
	napi_gro_receive(napi, skb);
	return done;
}

/* A segment of the flow on the paired LRO ring, sequence number limit, came
 * in on the normal ring: the engine did not merge it (a PSH segment, or one
 * out of sequence) and closed the aggregate before it. Before the segment
 * goes up, deliver the superframes of the LRO ring that come before it, and
 * only those: a superframe that starts at or after limit belongs after the
 * segment and waits for the ring's own poll (mtk_napi_rx takes the LRO ring
 * after the normal ring). The aggregate before the segment is larger, so
 * its descriptor is often done a little after the segment's: while the ring
 * has not delivered the flow up to limit, wait at most MTK_HW_LRO_CATCH_US
 * for an aggregate the ring holds open (it is being closed) to be written
 * and for its descriptor to be done. Returns the frames delivered, at most
 * budget.
 */
static int mtk_lro_catch_up(struct napi_struct *napi, struct mtk_eth *eth,
			    struct mtk_rx_ring *lro, u32 limit, int budget,
			    bool *full)
{
	struct mtk_napi *rx_napi = container_of(napi, struct mtk_napi, napi);
	struct mtk_lro_flow *f = &eth->lro_flow[lro->ring_no - 4];
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	u32 drx_reg = lro->crx_idx_reg + reg_map->pdma.pdrx_ptr -
		      reg_map->pdma.pcrx_ptr;
	int done = 0, r, n;
	u32 seq, next, v;

	f->catch_off = false;
	while (done < budget) {
		r = mtk_lro_peek_seq(eth, lro, &seq);
		if (r > 0 && !before(seq, limit)) {
			/* comes after the segment */
			if (READ_ONCE(f->deliv_valid) &&
			    after(limit, READ_ONCE(f->deliv_end)))
				eth->lro_gap_elsewhere++;
			break;
		}
		if (r) {
			rx_napi->lro_pass |= BIT(lro->ring_no - 4);
			n = mtk_poll_rx(napi, 1, eth, lro);
			f->why = 0;
			if (!n)
				break;
			done += n;
			continue;
		}
		if (READ_ONCE(f->deliv_valid) &&
		    !before(READ_ONCE(f->deliv_end), limit))
			break;		/* all before it went up */
		next = NEXT_DESP_IDX(lro->calc_idx, lro->dma_size);
		/* With the flow's position known, the bytes before the
		 * segment are missing: an aggregate the engine has closed
		 * but not yet written shows neither in the status nor in the
		 * DMA index, so wait for its descriptor. Without it, an empty
		 * engine means nothing is before the segment.
		 */
		if (!READ_ONCE(f->deliv_valid) &&
		    mtk_r32(eth, drx_reg) == next) {
			if (mtk_r32(eth, MTK_LRO_RING_STS(reg_map,
							  lro->ring_no - 3)) &
			    MTK_LRO_RING_STS_AGG_CNT_ZERO)
				break;	/* nothing in the engine */
			if (read_poll_timeout_atomic(mtk_r32, v, v != next, 1,
						     MTK_HW_LRO_CATCH_US, false,
						     eth, drx_reg))
				goto late;
		}
		if (read_poll_timeout_atomic(mtk_lro_peek_seq, r, r, 1,
					     MTK_HW_LRO_CATCH_US, false, eth,
					     lro, &seq))
			goto late;
		eth->lro_catch_up++;
	}
	/* the budget ran out before the segment's turn came */
	if (done >= budget)
		*full = true;
	return done;

late:
	/* the aggregate the ring holds is not this segment's (one after a
	 * loss waits for the age timer): no more waiting for this flow until
	 * the ring delivers again
	 */
	eth->lro_catch_late++;
	f->catch_off = true;
	f->catch_end = READ_ONCE(f->deliv_end);
	return done;
}

struct mtk_poll_state {
    struct netdev_queue *txq;
    unsigned int total;
    unsigned int done;
    unsigned int bytes;
};

static void
mtk_poll_tx_done(struct mtk_eth *eth, struct mtk_poll_state *state, u8 mac,
		 struct sk_buff *skb)
{
	struct netdev_queue *txq;
	struct net_device *dev;
	unsigned int bytes = skb->len;

	state->total++;
	eth->tx_packets++;
	eth->tx_bytes += bytes;

	dev = eth->netdev[mac];
	if (!dev)
		return;

	txq = netdev_get_tx_queue(dev, skb_get_queue_mapping(skb));
	if (state->txq == txq) {
		state->done++;
		state->bytes += bytes;
		return;
	}

	if (state->txq)
		netdev_tx_completed_queue(state->txq, state->done, state->bytes);

	state->txq = txq;
	state->done = 1;
	state->bytes = bytes;
}

/* The link (txd2) and status (txd3) words of a released QDMA descriptor.
 *
 * The released descriptors are walked as a chain: the QDMA relinks them as it
 * releases them, so the next one is only known from txd2.  The ring is not
 * cacheable on non-coherent SoCs, and each read is a full round trip that
 * the next cannot overlap.  The two words sit next to each other, so a 64-bit
 * kernel reads both with one access.
 */
static void mtk_qdma_tx_link(struct mtk_tx_dma *desc, u32 *link, u32 *status)
{
#ifdef CONFIG_64BIT
	u64 v = get_unaligned((u64 *)&desc->txd2);

#ifdef __LITTLE_ENDIAN
	*link = lower_32_bits(v);
	*status = upper_32_bits(v);
#else
	*link = upper_32_bits(v);
	*status = lower_32_bits(v);
#endif
#else
	*link = READ_ONCE(desc->txd2);
	*status = READ_ONCE(desc->txd3);
#endif
}

static int mtk_poll_tx_qdma(struct mtk_eth *eth, int budget,
			    struct mtk_poll_state *state)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	struct mtk_tx_ring *ring = &eth->tx_ring;
	struct mtk_tx_buf *tx_buf;
	struct xdp_frame_bulk bq;
	struct mtk_tx_dma *desc;
	u32 cpu, dma, next, status;

	cpu = READ_ONCE(ring->last_free_ptr);
	dma = mtk_r32(eth, reg_map->qdma.drx_ptr);

	desc = mtk_qdma_phys_to_virt(ring, cpu);
	xdp_frame_bulk_init(&bq);

	/* the link of the last descriptor freed so far, final as the
	 * release pointer has passed it whenever the loop runs
	 */
	if (cpu != dma && budget)
		next = desc->txd2;

	while ((cpu != dma) && budget) {
		u32 next_cpu = next;

		desc = mtk_qdma_phys_to_virt(ring, next_cpu);
		/* Read together with the status, this descriptor's link is
		 * used only if the loop goes on, i.e. if the release pointer
		 * read above had already passed this descriptor, which is
		 * when the QDMA has written its final link.
		 */
		mtk_qdma_tx_link(desc, &next, &status);
		if ((status & TX_DMA_OWNER_CPU) == 0)
			break;

		tx_buf = mtk_desc_to_tx_buf(ring, desc,
					    eth->soc->tx.desc_shift);
		if (!tx_buf->data)
			break;

		if (tx_buf->data != (void *)MTK_DMA_DUMMY_DESC) {
			if (tx_buf->type == MTK_TYPE_SKB)
				mtk_poll_tx_done(eth, state, tx_buf->mac_id,
						 tx_buf->data);

			budget--;
		}
		mtk_tx_unmap(eth, tx_buf, &bq, true);

		WRITE_ONCE(ring->last_free, desc);
		/* Publish the reclaimed descriptor before the higher
		 * free_count the producer keys its overflow check on, so a
		 * producer that observes the new count cannot still be
		 * looking at a stale last_free.  Pairs with the smp_rmb()
		 * in mtk_start_xmit().
		 */
		smp_wmb();
		atomic_inc(&ring->free_count);

		cpu = next_cpu;
	}
	xdp_flush_frame_bulk(&bq);

	WRITE_ONCE(ring->last_free_ptr, cpu);
	mtk_w32(eth, cpu, reg_map->qdma.crx_ptr);

	return budget;
}

static int mtk_poll_tx_pdma(struct mtk_eth *eth, int budget,
			    struct mtk_poll_state *state)
{
	struct mtk_tx_ring *ring = &eth->tx_ring;
	struct mtk_tx_buf *tx_buf;
	struct xdp_frame_bulk bq;
	struct mtk_tx_dma *desc;
	u32 cpu, dma;

	cpu = ring->cpu_idx;
	dma = mtk_r32(eth, MT7628_TX_DTX_IDX0);
	xdp_frame_bulk_init(&bq);

	while ((cpu != dma) && budget) {
		tx_buf = &ring->buf[cpu];
		if (!tx_buf->data)
			break;

		if (tx_buf->data != (void *)MTK_DMA_DUMMY_DESC) {
			if (tx_buf->type == MTK_TYPE_SKB)
				mtk_poll_tx_done(eth, state, 0, tx_buf->data);
			budget--;
		}
		mtk_tx_unmap(eth, tx_buf, &bq, true);

		desc = ring->dma + TX_DESC_OFS(eth, cpu);
		WRITE_ONCE(ring->last_free, desc);
		/* Publish the reclaimed descriptor before the free_count
		 * increment; pairs with the smp_rmb() in mtk_start_xmit().
		 */
		smp_wmb();
		atomic_inc(&ring->free_count);

		cpu = NEXT_DESP_IDX(cpu, ring->dma_size);
	}
	xdp_flush_frame_bulk(&bq);

	ring->cpu_idx = cpu;

	return budget;
}

static int mtk_poll_tx(struct mtk_eth *eth, int budget)
{
	struct mtk_tx_ring *ring = &eth->tx_ring;
	struct dim_sample dim_sample = {};
	struct mtk_poll_state state = {};

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA))
		budget = mtk_poll_tx_qdma(eth, budget, &state);
	else
		budget = mtk_poll_tx_pdma(eth, budget, &state);

	if (state.txq)
		netdev_tx_completed_queue(state.txq, state.done, state.bytes);

	dim_update_sample(eth->tx_events, eth->tx_packets, eth->tx_bytes,
			  &dim_sample);
	net_dim(&eth->tx_dim, &dim_sample);

	if (mtk_queue_stopped(eth) &&
	    (atomic_read(&ring->free_count) > ring->thresh))
		mtk_wake_queue(eth);

	return state.total;
}

static void mtk_handle_status_irq(struct mtk_eth *eth)
{
	u32 status2 = mtk_r32(eth, MTK_FE_INT_STATUS);

	if (unlikely(status2 & (MTK_GDM1_AF | MTK_GDM2_AF))) {
		mtk_stats_update(eth);
		mtk_w32(eth, (MTK_GDM1_AF | MTK_GDM2_AF),
			MTK_FE_INT_STATUS);
	}
}

static int mtk_napi_tx(struct napi_struct *napi, int budget)
{
	struct mtk_eth *eth = container_of(napi, struct mtk_eth, tx_napi);
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	int tx_done = 0;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA))
		mtk_handle_status_irq(eth);
	mtk_w32(eth, MTK_TX_DONE_INT, reg_map->tx_irq_status);
	tx_done = mtk_poll_tx(eth, budget);

	if (unlikely(netif_msg_intr(eth))) {
		dev_info(eth->dev,
			 "done tx %d, intr 0x%08x/0x%x\n", tx_done,
			 mtk_r32(eth, reg_map->tx_irq_status),
			 mtk_r32(eth, reg_map->tx_irq_mask));
	}

	if (tx_done == budget)
		return budget;

	if (mtk_r32(eth, reg_map->tx_irq_status) & MTK_TX_DONE_INT)
		return budget;

	if (napi_complete_done(napi, tx_done))
		mtk_tx_irq_enable(eth, MTK_TX_DONE_INT);

	return tx_done;
}

/* wait at most MTK_HW_LRO_CATCH_US for the next descriptor of ring */
static void mtk_rx_ring_wait(struct mtk_eth *eth, struct mtk_rx_ring *ring)
{
	u32 next = NEXT_DESP_IDX(ring->calc_idx, ring->dma_size);
	struct mtk_rx_dma_v2 *rxd = ring->dma + RX_DESC_OFS(eth, next);
	u32 v;

	read_poll_timeout_atomic(READ_ONCE, v, v & RX_DMA_DONE, 1,
				 MTK_HW_LRO_CATCH_US, false, rxd->rxd2);
}

static int mtk_napi_rx(struct napi_struct *napi, int budget)
{
	struct mtk_napi *rx_napi = container_of(napi, struct mtk_napi, napi);
	struct mtk_eth *eth = rx_napi->eth;
	struct mtk_rx_ring *ring = rx_napi->rx_ring;
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	u32 lro_set = READ_ONCE(rx_napi->lro_set);
	u32 done_int = MTK_RX_DONE_INT(eth, ring->ring_no);
	int rx_done_total = 0, k;

	/* The LRO engine sends a segment of an armed flow that it does not
	 * merge (a PSH segment, or one out of sequence) to a normal ring and
	 * the aggregate before it to the LRO ring. One NAPI takes a normal
	 * ring and the LRO rings paired with it (lro_set; mtk_lro_candidate
	 * puts a flow on an LRO ring paired with the ring it comes in on): the
	 * normal ring first, where such a segment goes up after the LRO ring's
	 * superframes before it (mtk_lro_catch_up), then the LRO rings.
	 */
	for (k = 0; k < MTK_HW_LRO_RING_NUM(eth); k++)
		if (lro_set & BIT(k))
			done_int |= MTK_RX_DONE_INT(eth,
						    MTK_HW_LRO_RING(eth, k));

	mtk_handle_status_irq(eth);

	/* a segment held by the previous poll goes first */
	if (unlikely(rx_napi->held_skb)) {
		rx_done_total = mtk_lro_held_flush(napi, eth, budget);
		if (rx_napi->held_skb)
			return budget;
	}

	for (;;) {
		int rx_done;

		mtk_w32(eth, done_int, reg_map->pdma.irq_status);
		rx_done = mtk_poll_rx(napi, budget - rx_done_total, eth, ring);
		rx_done_total += rx_done;
		for (k = 0; k < MTK_HW_LRO_RING_NUM(eth); k++) {
			struct mtk_rx_ring *lro;

			if (!(lro_set & BIT(k)) || rx_done_total >= budget)
				continue;
			lro = &eth->rx_ring[MTK_HW_LRO_RING(eth, k)];
			rx_done_total += mtk_poll_rx(napi,
						     budget - rx_done_total,
						     eth, lro);
			if (unlikely(eth->lro_draining))
				mtk_lro_drain_check(eth, lro);
		}

		if (unlikely(netif_msg_intr(eth))) {
			dev_info(eth->dev,
				 "done rx %d, intr 0x%08x/0x%x\n", rx_done,
				 mtk_r32(eth, reg_map->pdma.irq_status),
				 mtk_r32(eth, reg_map->pdma.irq_mask));
		}

		if (rx_done_total == budget)
			return budget;

		/* An LRO ring stopped at a superframe whose flow misses bytes
		 * before it (mtk_lro_gap_ahead): they come on the normal
		 * ring, so take that again first, waiting for its next
		 * descriptor when it had nothing. The ring holds the
		 * superframe for a bounded time only.
		 */
		if (unlikely(rx_napi->lro_gap)) {
			rx_napi->lro_gap = 0;
			if (!rx_done)
				mtk_rx_ring_wait(eth, ring);
			continue;
		}
		if (!(mtk_r32(eth, reg_map->pdma.irq_status) & done_int))
			break;
	}

	if (napi_complete_done(napi, rx_done_total))
		mtk_rx_irq_enable(eth, done_int);

	return rx_done_total;
}

/* QDMA shaping and priority queues (debugfs qos_sched, qos_queue, qos_map).
 *
 * A rate written to a queue that carried traffic hung all DMA on MT7988
 * (wan's queue 1, three times), so this never touches a queue or a
 * scheduler that traffic may use: only queues no GMAC and no DSA port
 * uses are set up, the rate of scheduler 0 (the port queues) is never
 * written, and neither a queue nor a scheduler can be changed while a map
 * steers traffic into it. A queue on scheduler 0 with its own max rate is
 * what mtk_set_queue_speed() sets up for a DSA port. Only QTX_SCH and the scheduler rate are
 * written, read-modify-write; QTX_CFG is left as mtk_tx_alloc() set it.
 * MT7988 keeps the pre-v3 QTX_SCH layout like mtk_set_queue_speed();
 * the v3 layout (MT7987) is not supported here.
 */
bool mtk_qos_supported(struct mtk_eth *eth)
{
	if (!MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA) ||
	    !mtk_is_netsys_v2_or_greater(eth))
		return false;

	return !mtk_is_netsys_v3_or_greater(eth) ||
	       eth->soc->caps == MT7988_CAPS;
}

/* The queue for priority @prio of GMAC @id, -1 for its own queue. Called
 * without the lock from the TX path: entries are written queue last.
 */
int mtk_qos_lookup(struct mtk_eth *eth, int id, u32 prio)
{
	struct mtk_qos_map *m = &eth->qos.map[id];
	struct mtk_qos_tc *t = &eth->qos.tc[id];
	u32 ets = READ_ONCE(t->ets);
	int i, q;

	/* the band as sch_ets picks it without filters: its own class in the
	 * priority, else the priomap, where a priority with a foreign major
	 * counts as 0
	 */
	if (ets) {
		u32 band = TC_H_MIN(prio);

		if (TC_H_MAJ(prio) != TC_H_MAJ(ets))
			band = READ_ONCE(t->priomap[TC_H_MAJ(prio) ? 0 :
						    prio & TC_PRIO_MAX]) + 1;
		else if (!band || band > READ_ONCE(t->bands))
			band = READ_ONCE(t->priomap[0]) + 1;
		if (band <= MTK_QOS_TC_BANDS)
			return READ_ONCE(t->queue[band - 1]);
	}

	if (prio) {
		for (i = 0; i < MTK_QOS_PRIO_NUM; i++) {
			q = READ_ONCE(m->queue[i]);
			if (q >= 0 && READ_ONCE(m->prio[i]) == prio)
				return q;
		}
	}

	return READ_ONCE(m->def);
}

/* The same for a flow leaving through @dev: only a GMAC that is not a DSA
 * conduit has a map.
 */
int mtk_qos_dev_queue(struct mtk_eth *eth, struct net_device *dev, u32 prio)
{
	int i;

	if (!dev || netdev_uses_dsa(dev))
		return -1;

	for (i = 0; i < MTK_MAX_DEVS; i++)
		if (eth->netdev[i] == dev)
			return mtk_qos_lookup(eth, i, prio);

	return -1;
}

/* The queues the GMACs (mac id) and the DSA user ports (3 + port, the
 * queue mtk_set_queue_speed() rates at link up) send through.
 */
u32 mtk_qos_port_queues(struct mtk_eth *eth)
{
	u32 m = GENMASK(MTK_MAX_DEVS - 1, 0);
#if IS_ENABLED(CONFIG_NET_DSA)
	struct dsa_port *dp;
	int i, q;

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i] || !netdev_uses_dsa(eth->netdev[i]))
			continue;

		dsa_switch_for_each_user_port(dp, eth->netdev[i]->dsa_ptr->ds) {
			q = mtk_dsa_port_queue(eth, i, dp->index);
			if (q >= 0 && q < MTK_QDMA_NUM_QUEUES)
				m |= BIT(q);
		}
	}
#endif
	return m;
}

static bool mtk_qos_queue_mapped(struct mtk_eth *eth, int q)
{
	struct mtk_qos_map *m;
	int i, j;

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		for (j = 0; j < eth->qos.tc[i].bands; j++)
			if (eth->qos.tc[i].queue[j] == q)
				return true;
		m = &eth->qos.map[i];
		if (m->def == q)
			return true;
		for (j = 0; j < MTK_QOS_PRIO_NUM; j++)
			if (m->queue[j] == q)
				return true;
	}

	return false;
}

/* mantissa and exponent of a rate in kbit/s, rounded down */
static u32 mtk_qos_rate(u32 kbps, u32 *exp)
{
	*exp = 0;
	while (kbps > 127) {
		kbps /= 10;
		(*exp)++;
	}

	return kbps;
}

u32 mtk_qos_read_queue(struct mtk_eth *eth, int q)
{
	return mtk_qtx_read(eth, q, eth->soc->reg_map->qdma.qtx_sch);
}

static void mtk_qos_write_queue(struct mtk_eth *eth, int q, u32 val)
{
	mtk_qtx_write(eth, q, eth->soc->reg_map->qdma.qtx_sch, val);
}

u32 mtk_qos_read_sch(struct mtk_eth *eth, int sched)
{
	u32 val = mtk_r32(eth, eth->soc->reg_map->qdma.tx_sch_rate +
			       (sched >> 1) * 4);

	return (val >> ((sched & 1) * 16)) & MTK_QDMA_TX_SCH;
}

static void mtk_qos_write_sch(struct mtk_eth *eth, int sched, u16 field)
{
	u32 reg = eth->soc->reg_map->qdma.tx_sch_rate + (sched >> 1) * 4;
	u32 shift = (sched & 1) * 16;
	u32 val = mtk_r32(eth, reg);

	val &= ~(MTK_QDMA_TX_SCH << shift);
	val |= (u32)field << shift;
	mtk_w32(eth, val, reg);
}

static bool mtk_qos_sched_tc(struct mtk_eth *eth, int sched)
{
	int i;

	for (i = 0; i < MTK_MAX_DEVS; i++)
		if (eth->qos.tc[i].sched == sched)
			return true;

	return false;
}

static bool mtk_qos_sched_mapped(struct mtk_eth *eth, int sched)
{
	int q;

	if (mtk_qos_sched_tc(eth, sched))
		return true;

	for (q = 0; q < MTK_QDMA_NUM_QUEUES; q++)
		if ((eth->qos.queues & BIT(q)) &&
		    FIELD_GET(MTK_QTX_SCH_TX_SEL_V2, eth->qos.qtx_sch[q]) == sched &&
		    mtk_qos_queue_mapped(eth, q))
			return true;

	return false;
}

#define MTK_QOS_QTX_SCH_OWN	(MTK_QTX_SCH_TX_SEL_V2 |			\
				 MTK_QTX_SCH_MIN_RATE_EN |			\
				 MTK_QTX_SCH_MIN_RATE_MAN |			\
				 MTK_QTX_SCH_MIN_RATE_EXP |			\
				 MTK_QTX_SCH_MAX_RATE_EN |			\
				 MTK_QTX_SCH_MAX_RATE_WEIGHT |			\
				 MTK_QTX_SCH_MAX_RATE_MAN |			\
				 MTK_QTX_SCH_MAX_RATE_EXP)

static int mtk_qos_check_queue(struct mtk_eth *eth, int q)
{
	if (!mtk_qos_supported(eth))
		return -EOPNOTSUPP;
	if (q < 0 || q >= MTK_QDMA_NUM_QUEUES)
		return -EINVAL;
	if (mtk_qos_port_queues(eth) & BIT(q))
		return -EBUSY;
	if (mtk_qos_queue_mapped(eth, q))
		return -EBUSY;

	return 0;
}

int mtk_qos_set_queue(struct mtk_eth *eth, int q, int sched, u32 min_kbps,
		      u32 max_kbps, u32 weight)
{
	u32 val, man, exp;
	int err;

	if (sched < 0 || sched >= MTK_QOS_SCHED_NUM ||
	    weight < 1 || weight > FIELD_MAX(MTK_QTX_SCH_MAX_RATE_WEIGHT) ||
	    min_kbps > 10000000 || max_kbps > 10000000 ||
	    (max_kbps && min_kbps > max_kbps))
		return -EINVAL;

	mutex_lock(&eth->qos.lock);
	err = mtk_qos_check_queue(eth, q);
	if (!err && mtk_qos_sched_tc(eth, sched))
		err = -EBUSY;
	if (err)
		goto out;

	val = mtk_qos_read_queue(eth, q) & ~MTK_QOS_QTX_SCH_OWN;
	val |= FIELD_PREP(MTK_QTX_SCH_TX_SEL_V2, sched);
	if (min_kbps) {
		man = mtk_qos_rate(min_kbps, &exp);
		val |= MTK_QTX_SCH_MIN_RATE_EN |
		       FIELD_PREP(MTK_QTX_SCH_MIN_RATE_MAN, man) |
		       FIELD_PREP(MTK_QTX_SCH_MIN_RATE_EXP, exp);
	}
	if (max_kbps) {
		man = mtk_qos_rate(max_kbps, &exp);
		val |= MTK_QTX_SCH_MAX_RATE_EN |
		       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_MAN, man) |
		       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_EXP, exp);
	}
	val |= FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT, weight);

	mtk_qos_write_queue(eth, q, val);
	eth->qos.qtx_sch[q] = val;
	eth->qos.queues |= BIT(q);
out:
	mutex_unlock(&eth->qos.lock);
	return err;
}

/* back to what mtk_tx_alloc() writes: scheduler 0, min 10 Mbps, no max */
int mtk_qos_clear_queue(struct mtk_eth *eth, int q)
{
	u32 val;
	int err;

	mutex_lock(&eth->qos.lock);
	err = mtk_qos_check_queue(eth, q);
	if (err)
		goto out;

	val = mtk_qos_read_queue(eth, q) & ~MTK_QOS_QTX_SCH_OWN;
	val |= MTK_QTX_SCH_MIN_RATE_EN |
	       FIELD_PREP(MTK_QTX_SCH_MIN_RATE_MAN, 1) |
	       FIELD_PREP(MTK_QTX_SCH_MIN_RATE_EXP, 4);
	mtk_qos_write_queue(eth, q, val);
	eth->qos.queues &= ~BIT(q);
out:
	mutex_unlock(&eth->qos.lock);
	return err;
}

int mtk_qos_set_sched(struct mtk_eth *eth, int sched, bool wfq, u32 kbps)
{
	u32 man, exp;
	u16 field = 0;
	int err = 0;

	if (!mtk_qos_supported(eth))
		return -EOPNOTSUPP;
	if (sched < 1 || sched >= MTK_QOS_SCHED_NUM || kbps > 10000000)
		return -EINVAL;

	mutex_lock(&eth->qos.lock);
	if (mtk_qos_sched_mapped(eth, sched)) {
		err = -EBUSY;
		goto out;
	}

	if (wfq)
		field |= MTK_QDMA_TX_SCH_MAX_WFQ;
	if (kbps) {
		man = mtk_qos_rate(kbps, &exp);
		field |= MTK_QDMA_TX_SCH_RATE_EN |
			 FIELD_PREP(MTK_QDMA_TX_SCH_RATE_MAN, man) |
			 FIELD_PREP(MTK_QDMA_TX_SCH_RATE_EXP, exp);
	}

	mtk_qos_write_sch(eth, sched, field);
	eth->qos.sch[sched] = field;
	eth->qos.scheds |= BIT(sched);
out:
	mutex_unlock(&eth->qos.lock);
	return err;
}

/* Steer GMAC @dev's traffic with priority @prio (or all of it, @def) into
 * queue @q, or back to the GMAC's own queue (@q < 0). A queue must be set
 * up first, and a priority 0 is no priority.
 */
int mtk_qos_set_map(struct mtk_eth *eth, struct net_device *dev, bool def,
		    u32 prio, int q)
{
	struct mtk_qos_map *m;
	int i, id = -1, slot = -1;
	int err = 0;

	if (!mtk_qos_supported(eth))
		return -EOPNOTSUPP;
	if (!def && !prio)
		return -EINVAL;

	for (i = 0; i < MTK_MAX_DEVS; i++)
		if (eth->netdev[i] == dev && !netdev_uses_dsa(dev))
			id = i;
	if (id < 0)
		return -ENODEV;

	mutex_lock(&eth->qos.lock);
	if (q >= 0 && (q >= MTK_QDMA_NUM_QUEUES ||
		       !(eth->qos.queues & BIT(q)))) {
		err = -EINVAL;
		goto out;
	}

	m = &eth->qos.map[id];
	if (def) {
		WRITE_ONCE(m->def, q < 0 ? -1 : q);
		goto out;
	}

	for (i = 0; i < MTK_QOS_PRIO_NUM; i++) {
		if (m->queue[i] >= 0 && m->prio[i] == prio) {
			slot = i;
			break;
		}
		if (m->queue[i] < 0 && slot < 0)
			slot = i;
	}

	if (q < 0) {
		if (slot >= 0 && m->queue[slot] >= 0 && m->prio[slot] == prio)
			WRITE_ONCE(m->queue[slot], -1);
		goto out;
	}
	if (slot < 0) {
		err = -ENOSPC;
		goto out;
	}

	/* a reader may see the old queue with the new priority otherwise */
	WRITE_ONCE(m->queue[slot], -1);
	WRITE_ONCE(m->prio[slot], prio);
	WRITE_ONCE(m->queue[slot], q);
out:
	mutex_unlock(&eth->qos.lock);
	return err;
}

/* Offloaded tc qdiscs (TC_SETUP_QDISC_TBF / _ETS) on a GMAC that is not a
 * DSA conduit, so the QDMA can be set up the standard way, e.g. from
 * systemd-networkd's [TokenBucketFilter] and [EnhancedTransmissionSelection]:
 *  - a TBF on the root becomes a scheduler (1-3) with the TBF's rate;
 *  - an ETS on the root or under that TBF gets a free queue (8-15) per band
 *    on that scheduler (WFQ). The strict band, at most one and the first as
 *    in ETS, gets the scheduler's rate as its minimum: a queue under its
 *    minimum is served first, so it always is. The other bands get QDMA
 *    weights in the ratio of their quanta. The priomap steers the CPU path
 *    (mtk_select_queue) and flows the PPE forwards (mtk_qos_dev_queue).
 * The software qdiscs keep running as usual; everything is restored with
 * the rest at every DMA start.
 */
static struct mtk_qos_tc *mtk_qos_tc_of(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);

	if (!mtk_qos_supported(mac->hw) || netdev_uses_dsa(dev))
		return NULL;

	return &mac->hw->qos.tc[mac->id];
}

static int mtk_qos_free_sched(struct mtk_eth *eth)
{
	int s, q;

	for (s = 1; s < MTK_QOS_SCHED_NUM; s++) {
		if ((eth->qos.scheds & BIT(s)) || mtk_qos_sched_tc(eth, s))
			continue;
		for (q = 0; q < MTK_QDMA_NUM_QUEUES; q++)
			if ((eth->qos.queues & BIT(q)) &&
			    FIELD_GET(MTK_QTX_SCH_TX_SEL_V2,
				      eth->qos.qtx_sch[q]) == s)
				break;
		if (q == MTK_QDMA_NUM_QUEUES)
			return s;
	}

	return -ENOSPC;
}

static int mtk_qos_free_queue(struct mtk_eth *eth)
{
	u32 busy = mtk_qos_port_queues(eth) | eth->qos.queues;
	int q;

	for (q = 0; q < MTK_QDMA_NUM_QUEUES; q++)
		if (!(busy & BIT(q)) && !mtk_qos_queue_mapped(eth, q))
			return q;

	return -ENOSPC;
}

/* scheduler @sched as WFQ with rate @kbps (0: none); cached for restore */
static void mtk_qos_tc_write_sched(struct mtk_eth *eth, int sched, u32 kbps)
{
	u16 field = MTK_QDMA_TX_SCH_MAX_WFQ;
	u32 man, exp;

	if (kbps) {
		man = mtk_qos_rate(kbps, &exp);
		field |= MTK_QDMA_TX_SCH_RATE_EN |
			 FIELD_PREP(MTK_QDMA_TX_SCH_RATE_MAN, man) |
			 FIELD_PREP(MTK_QDMA_TX_SCH_RATE_EXP, exp);
		eth->qos.scheds |= BIT(sched);
	} else {
		eth->qos.scheds &= ~BIT(sched);
	}
	eth->qos.sch[sched] = field;
	mtk_qos_write_sch(eth, sched, field);
}

static void mtk_qos_tc_write_queue(struct mtk_eth *eth, int q, int sched,
				   u32 min_kbps, u32 weight)
{
	u32 val, man, exp;

	val = mtk_qos_read_queue(eth, q) & ~MTK_QOS_QTX_SCH_OWN;
	val |= FIELD_PREP(MTK_QTX_SCH_TX_SEL_V2, sched) |
	       FIELD_PREP(MTK_QTX_SCH_MAX_RATE_WEIGHT, weight);
	if (min_kbps) {
		man = mtk_qos_rate(min_kbps, &exp);
		val |= MTK_QTX_SCH_MIN_RATE_EN |
		       FIELD_PREP(MTK_QTX_SCH_MIN_RATE_MAN, man) |
		       FIELD_PREP(MTK_QTX_SCH_MIN_RATE_EXP, exp);
	}
	mtk_qos_write_queue(eth, q, val);
	eth->qos.qtx_sch[q] = val;
	eth->qos.queues |= BIT(q);
}

/* back to what mtk_tx_alloc() writes: scheduler 0, min 10 Mbit/s */
static void mtk_qos_tc_clear_queue(struct mtk_eth *eth, int q)
{
	u32 val = mtk_qos_read_queue(eth, q) & ~MTK_QOS_QTX_SCH_OWN;

	val |= MTK_QTX_SCH_MIN_RATE_EN |
	       FIELD_PREP(MTK_QTX_SCH_MIN_RATE_MAN, 1) |
	       FIELD_PREP(MTK_QTX_SCH_MIN_RATE_EXP, 4);
	mtk_qos_write_queue(eth, q, val);
	eth->qos.queues &= ~BIT(q);
}

/* the minimum of a DRR band: the 10 Mbit/s of mtk_tx_alloc() */
#define MTK_QOS_TC_DRR_MIN_KBPS	10000

/* the rate a strict band gets as its minimum: the scheduler's, or line */
static u32 mtk_qos_tc_strict_kbps(struct mtk_qos_tc *t)
{
	return t->tbf ? t->tbf_kbps : 10000000;
}

static void mtk_qos_tc_ets_clear(struct mtk_eth *eth, struct mtk_qos_tc *t)
{
	int i;

	WRITE_ONCE(t->ets, 0);
	for (i = 0; i < t->bands; i++) {
		mtk_qos_tc_clear_queue(eth, t->queue[i]);
		WRITE_ONCE(t->queue[i], -1);
	}
	t->bands = 0;
	t->strict = -1;
}

static void mtk_qos_tc_put_sched(struct mtk_eth *eth, struct mtk_qos_tc *t)
{
	if (t->tbf || t->ets || t->sched < 0)
		return;
	mtk_qos_tc_write_sched(eth, t->sched, 0);
	t->sched = -1;
}

static int mtk_qos_tc_get_sched(struct mtk_eth *eth, struct mtk_qos_tc *t)
{
	int s;

	if (t->sched >= 0)
		return 0;
	s = mtk_qos_free_sched(eth);
	if (s < 0)
		return s;
	t->sched = s;
	mtk_qos_tc_write_sched(eth, s, 0);

	return 0;
}

int mtk_qos_setup_tc_tbf(struct net_device *dev, struct tc_tbf_qopt_offload *opt)
{
	struct mtk_qos_tc *t = mtk_qos_tc_of(dev);
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	u64 kbps;
	int err = 0;

	if (!t)
		return -EOPNOTSUPP;

	mutex_lock(&eth->qos.lock);
	switch (opt->command) {
	case TC_TBF_REPLACE:
		if (opt->parent != TC_H_ROOT) {
			NL_SET_ERR_MSG_MOD(opt->extack,
					   "QDMA offload: TBF only on the root");
			err = -EOPNOTSUPP;
			break;
		}
		kbps = div_u64(opt->replace_params.rate.rate_bytes_ps * 8, 1000);
		if (!kbps || kbps > 10000000) {
			NL_SET_ERR_MSG_MOD(opt->extack,
					   "QDMA offload: rate out of range");
			err = -EOPNOTSUPP;
			break;
		}
		err = mtk_qos_tc_get_sched(eth, t);
		if (err) {
			NL_SET_ERR_MSG_MOD(opt->extack,
					   "QDMA offload: no free scheduler");
			break;
		}
		t->tbf = opt->handle;
		t->tbf_kbps = kbps;
		mtk_qos_tc_write_sched(eth, t->sched, kbps);
		/* the strict band's minimum follows the rate */
		if (t->strict >= 0)
			mtk_qos_tc_write_queue(eth, t->queue[t->strict], t->sched,
					       kbps, 15);
		netdev_info(dev, "QDMA scheduler %d: %llu kbit/s\n", t->sched,
			    kbps);
		break;
	case TC_TBF_DESTROY:
		if (t->tbf != opt->handle)
			break;
		t->tbf = 0;
		t->tbf_kbps = 0;
		if (t->sched >= 0)
			mtk_qos_tc_write_sched(eth, t->sched, 0);
		mtk_qos_tc_put_sched(eth, t);
		break;
	case TC_TBF_STATS:
		err = t->tbf == opt->handle ? 0 : -EOPNOTSUPP;
		break;
	case TC_TBF_GRAFT:
		break;
	default:
		err = -EOPNOTSUPP;
	}
	mutex_unlock(&eth->qos.lock);

	return err;
}

int mtk_qos_setup_tc_ets(struct net_device *dev, struct tc_ets_qopt_offload *opt)
{
	struct mtk_qos_tc *t = mtk_qos_tc_of(dev);
	struct tc_ets_qopt_offload_replace_params *p = &opt->replace_params;
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	unsigned int i, strict = 0, qmax = 0;
	int err = 0, q;
	u32 w;

	if (!t)
		return -EOPNOTSUPP;

	mutex_lock(&eth->qos.lock);
	switch (opt->command) {
	case TC_ETS_REPLACE:
		if (opt->parent != TC_H_ROOT &&
		    (!t->tbf || TC_H_MAJ(opt->parent) != TC_H_MAJ(t->tbf))) {
			netdev_warn(dev, "QDMA offload: ETS only on the root or under the offloaded TBF\n");
			err = -EOPNOTSUPP;
			break;
		}
		for (i = 0; i < p->bands; i++) {
			if (!p->quanta[i])
				strict++;
			qmax = max(qmax, p->quanta[i]);
		}
		if (p->bands > MTK_QOS_TC_BANDS || strict > 1) {
			netdev_warn(dev, "QDMA offload: ETS needs at most %d bands and one strict band\n",
				    MTK_QOS_TC_BANDS);
			err = -EOPNOTSUPP;
			break;
		}
		/* a new setup replaces the old one as a whole */
		mtk_qos_tc_ets_clear(eth, t);
		err = mtk_qos_tc_get_sched(eth, t);
		if (err)
			break;
		for (i = 0; i < p->bands; i++) {
			q = mtk_qos_free_queue(eth);
			if (q < 0) {
				err = q;
				break;
			}
			if (!p->quanta[i]) {
				mtk_qos_tc_write_queue(eth, q, t->sched,
						       mtk_qos_tc_strict_kbps(t), 15);
				t->strict = i;
			} else {
				/* keep the minimum every queue has after
				 * mtk_tx_alloc(): without one the QDMA gives
				 * the queue unlimited priority and it starves
				 * the strict band
				 */
				w = DIV_ROUND_CLOSEST(15 * p->quanta[i], qmax);
				mtk_qos_tc_write_queue(eth, q, t->sched,
						       MTK_QOS_TC_DRR_MIN_KBPS,
						       clamp_t(u32, w, 1, 14));
			}
			WRITE_ONCE(t->queue[i], q);
			t->bands = i + 1;
		}
		if (err) {
			mtk_qos_tc_ets_clear(eth, t);
			mtk_qos_tc_put_sched(eth, t);
			netdev_warn(dev, "QDMA offload: not enough free queues\n");
			break;
		}
		memcpy(t->priomap, p->priomap, sizeof(t->priomap));
		WRITE_ONCE(t->ets, opt->handle);
		netdev_info(dev, "QDMA offload: ETS %d bands (%u strict) on scheduler %d\n",
			    p->bands, strict, t->sched);
		break;
	case TC_ETS_DESTROY:
		if (t->ets != opt->handle)
			break;
		mtk_qos_tc_ets_clear(eth, t);
		mtk_qos_tc_put_sched(eth, t);
		break;
	case TC_ETS_STATS:
		err = t->ets == opt->handle ? 0 : -EOPNOTSUPP;
		break;
	case TC_ETS_GRAFT:
		break;
	default:
		err = -EOPNOTSUPP;
	}
	mutex_unlock(&eth->qos.lock);

	return err;
}

static void mtk_qos_init(struct mtk_eth *eth)
{
	int i, j;

	mutex_init(&eth->qos.lock);
	for (i = 0; i < MTK_MAX_DEVS; i++) {
		eth->qos.map[i].def = -1;
		for (j = 0; j < MTK_QOS_PRIO_NUM; j++)
			eth->qos.map[i].queue[j] = -1;
		eth->qos.tc[i].sched = -1;
		eth->qos.tc[i].strict = -1;
		for (j = 0; j < MTK_QOS_TC_BANDS; j++)
			eth->qos.tc[i].queue[j] = -1;
	}
}

/* mtk_tx_alloc() has just written the defaults: put the setup back */
static void mtk_qos_restore(struct mtk_eth *eth)
{
	int i;

	if (!mtk_qos_supported(eth))
		return;

	for (i = 0; i < MTK_QDMA_NUM_QUEUES; i++)
		if (eth->qos.queues & BIT(i))
			mtk_qos_write_queue(eth, i, eth->qos.qtx_sch[i]);

	for (i = 1; i < MTK_QOS_SCHED_NUM; i++)
		if (eth->qos.scheds & BIT(i))
			mtk_qos_write_sch(eth, i, eth->qos.sch[i]);

}

static int mtk_tx_alloc(struct mtk_eth *eth)
{
	const struct mtk_soc_data *soc = eth->soc;
	struct mtk_tx_ring *ring = &eth->tx_ring;
	int i, sz = TX_DESC_OFS(eth, 1);
	struct mtk_tx_dma_v2 *txd;
	int ring_size;
	u32 ofs, val;

	if (MTK_HAS_CAPS(soc->caps, MTK_QDMA))
		ring_size = MTK_QDMA_RING_SIZE;
	else
		ring_size = soc->tx.dma_size;

	ring->buf = kzalloc_objs(*ring->buf, ring_size);
	if (!ring->buf)
		goto no_tx_mem;

	ring->dma = mtk_dma_ring_alloc(eth, ring_size * sz, &ring->phys, true);
	if (!ring->dma)
		goto no_tx_mem;

	for (i = 0; i < ring_size; i++) {
		int next = (i + 1) % ring_size;
		u32 next_ptr = ring->phys + next * sz;

		txd = ring->dma + i * sz;
		txd->txd2 = next_ptr;
		txd->txd3 = TX_DMA_LS0 | TX_DMA_OWNER_CPU;
		txd->txd4 = 0;
		if (mtk_is_netsys_v2_or_greater(eth)) {
			txd->txd5 = 0;
			txd->txd6 = 0;
			txd->txd7 = 0;
			txd->txd8 = 0;
		}
	}

	/* On MT7688 (PDMA only) this driver uses the ring->dma structs
	 * only as the framework. The real HW descriptors are the PDMA
	 * descriptors in ring->dma_pdma.
	 */
	if (!MTK_HAS_CAPS(soc->caps, MTK_QDMA)) {
		ring->dma_pdma = dma_alloc_coherent(eth->dma_dev, TX_DESC_OFS(eth, ring_size),
						    &ring->phys_pdma, GFP_KERNEL);
		if (!ring->dma_pdma)
			goto no_tx_mem;

		for (i = 0; i < ring_size; i++) {
			ring->dma_pdma[i].txd2 = TX_DMA_DESP2_DEF;
			ring->dma_pdma[i].txd4 = 0;
		}
	}

	ring->dma_size = ring_size;
	atomic_set(&ring->free_count, ring_size - 2);
	ring->next_free = ring->dma;
	ring->last_free = (void *)txd;
	ring->last_free_ptr = (u32)(ring->phys + TX_DESC_OFS(eth, ring_size - 1));
	ring->thresh = MAX_SKB_FRAGS;

	/* make sure that all changes to the dma ring are flushed before we
	 * continue
	 */
	wmb();

	if (MTK_HAS_CAPS(soc->caps, MTK_QDMA)) {
		mtk_w32(eth, ring->phys, soc->reg_map->qdma.ctx_ptr);
		mtk_w32(eth, ring->phys, soc->reg_map->qdma.dtx_ptr);
		mtk_w32(eth,
			ring->phys + TX_DESC_OFS(eth, ring_size - 1),
			soc->reg_map->qdma.crx_ptr);
		mtk_w32(eth, ring->last_free_ptr, soc->reg_map->qdma.drx_ptr);

		for (i = 0, ofs = 0; i < MTK_QDMA_NUM_QUEUES; i++) {
			val = (QDMA_RES_THRES << 8) | QDMA_RES_THRES;
			mtk_w32(eth, val, soc->reg_map->qdma.qtx_cfg + ofs);

			val = MTK_QTX_SCH_MIN_RATE_EN |
			      MTK_QTX_SCH_LEAKY_BUCKET_SIZE;
			/* minimum: 10 Mbps */
			if (mtk_is_netsys_v3_or_greater(eth) &&
			    (eth->soc->caps != MT7988_CAPS)) {
				val |= FIELD_PREP(MTK_QTX_SCH_MIN_RATE_MAN_V3, 1) |
				       FIELD_PREP(MTK_QTX_SCH_MIN_RATE_EXP_V3, 4);
			} else {
				val |= FIELD_PREP(MTK_QTX_SCH_MIN_RATE_MAN, 1) |
				       FIELD_PREP(MTK_QTX_SCH_MIN_RATE_EXP, 4);
			}
			if (mtk_is_netsys_v1(eth))
				val |= MTK_QTX_SCH_LEAKY_BUCKET_EN;
			mtk_w32(eth, val, soc->reg_map->qdma.qtx_sch + ofs);
			ofs += MTK_QTX_OFFSET;
		}

		/* The queues past page 0. With MIN_RATE_EN clear from reset a
		 * queue counts as below an infinite minimum and is served
		 * before every other one, so give them the scheduling of page
		 * 0 (the last val above). The ones the CPU path can reach also
		 * get page 0's buffer reserve; the rest keep reset's none.
		 */
		eth->qdma_queues = MTK_QDMA_NUM_QUEUES;
		if (mtk_is_netsys_v3_or_greater(eth) && soc->reg_map->qdma.page)
			eth->qdma_queues = clamp_t(int,
				FIELD_GET(MTK_QDMA_INFO_TX_QUE_NUM,
					  mtk_r32(eth, soc->reg_map->qdma.glo_cfg - 4)),
				MTK_QDMA_NUM_QUEUES, 128);
		for (i = MTK_QDMA_NUM_QUEUES; i < eth->qdma_queues; i++) {
			if (i < MTK_QDMA_CPU_QUEUES_V3)
				mtk_qtx_write(eth, i, soc->reg_map->qdma.qtx_cfg,
					      (QDMA_RES_THRES << 8) | QDMA_RES_THRES);
			mtk_qtx_write(eth, i, soc->reg_map->qdma.qtx_sch, val);
		}
		val = MTK_QDMA_TX_SCH_MAX_WFQ | (MTK_QDMA_TX_SCH_MAX_WFQ << 16);
		mtk_w32(eth, val, soc->reg_map->qdma.tx_sch_rate);
		if (mtk_is_netsys_v2_or_greater(eth))
			mtk_w32(eth, val, soc->reg_map->qdma.tx_sch_rate + 4);
		mtk_qos_restore(eth);
	} else {
		mtk_w32(eth, ring->phys_pdma, MT7628_TX_BASE_PTR0);
		mtk_w32(eth, ring_size, MT7628_TX_MAX_CNT0);
		mtk_w32(eth, 0, MT7628_TX_CTX_IDX0);
		mtk_w32(eth, MT7628_PST_DTX_IDX0, soc->reg_map->pdma.rst_idx);
	}

	return 0;

no_tx_mem:
	return -ENOMEM;
}

static void mtk_tx_clean(struct mtk_eth *eth)
{
	struct mtk_tx_ring *ring = &eth->tx_ring;
	int i;

	if (ring->buf) {
		for (i = 0; i < ring->dma_size; i++)
			mtk_tx_unmap(eth, &ring->buf[i], NULL, false);
		kfree(ring->buf);
		ring->buf = NULL;
	}

	if (ring->dma) {
		mtk_dma_ring_free(eth, TX_DESC_OFS(eth, ring->dma_size),
				  ring->dma, ring->phys, true);
		ring->dma = NULL;
	}

	if (ring->dma_pdma) {
		dma_free_coherent(eth->dma_dev,
				  TX_DESC_OFS(eth, ring->dma_size),
				  ring->dma_pdma, ring->phys_pdma);
		ring->dma_pdma = NULL;
	}
}

static int mtk_rx_alloc(struct mtk_eth *eth, int ring_no, int rx_flag)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	const struct mtk_soc_data *soc = eth->soc;
	struct mtk_rx_ring *ring;
	int rx_data_len, rx_dma_size;
	int i;

	if (rx_flag == MTK_RX_FLAGS_QDMA) {
		if (ring_no)
			return -EINVAL;
		ring = &eth->rx_ring_qdma;
	} else {
		ring = &eth->rx_ring[ring_no];
	}

	if (rx_flag == MTK_RX_FLAGS_HWLRO) {
		rx_data_len = MTK_MAX_LRO_RX_LENGTH;
		rx_dma_size = MTK_HW_LRO_DMA_SIZE(eth);
	} else {
		rx_data_len = ETH_DATA_LEN;
		rx_dma_size = soc->rx.dma_size;
	}

	ring->frag_size = mtk_max_frag_size(eth, rx_data_len);
	ring->buf_size = mtk_max_buf_size(eth, ring->frag_size);
	ring->data = kcalloc(rx_dma_size, sizeof(*ring->data),
			     GFP_KERNEL);
	if (!ring->data)
		return -ENOMEM;

	if (mtk_page_pool_enabled(eth) && rcu_access_pointer(eth->prog))  {
		struct page_pool *pp;

		pp = mtk_create_page_pool(eth, &ring->xdp_q, ring_no,
					  rx_dma_size);
		if (IS_ERR(pp)) {
			kfree(ring->data);
			ring->data = NULL;
			return PTR_ERR(pp);
		}

		ring->page_pool = pp;
	}

	ring->dma = mtk_dma_ring_alloc(eth,
				       RX_DESC_OFS(eth, rx_dma_size),
				       &ring->phys,
				       rx_flag == MTK_RX_FLAGS_NORMAL);
	if (!ring->dma)
		return -ENOMEM;

	for (i = 0; i < rx_dma_size; i++) {
		struct mtk_rx_dma_v2 *rxd;
		dma_addr_t dma_addr;
		void *data;

		rxd = ring->dma + RX_DESC_OFS(eth, i);
		if (ring->page_pool) {
			data = mtk_page_pool_get_buff(ring->page_pool,
						      &dma_addr, GFP_KERNEL);
			if (!data)
				return -ENOMEM;
		} else {
			if (ring->frag_size <= PAGE_SIZE)
				data = netdev_alloc_frag(ring->frag_size);
			else
				data = mtk_max_buf_alloc(ring->frag_size, GFP_KERNEL);

			if (!data)
				return -ENOMEM;

			dma_addr = dma_map_single(eth->dma_dev,
				data + NET_SKB_PAD + eth->ip_align,
				ring->buf_size, DMA_FROM_DEVICE);
			if (unlikely(dma_mapping_error(eth->dma_dev,
						       dma_addr))) {
				skb_free_frag(data);
				return -ENOMEM;
			}
		}
		rxd->rxd1 = (unsigned int)dma_addr;
		ring->data[i] = data;

		if (MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628))
			rxd->rxd2 = RX_DMA_LSO;
		else
			rxd->rxd2 = RX_DMA_PREP_PLEN0(ring->buf_size);

		if (MTK_HAS_CAPS(eth->soc->caps, MTK_36BIT_DMA))
			rxd->rxd2 |= RX_DMA_PREP_ADDR64(dma_addr);

		rxd->rxd3 = 0;
		rxd->rxd4 = 0;
		if (mtk_is_netsys_v3_or_greater(eth)) {
			rxd->rxd5 = 0;
			rxd->rxd6 = 0;
			rxd->rxd7 = 0;
			rxd->rxd8 = 0;
		}
	}

	ring->dma_size = rx_dma_size;
	ring->calc_idx_update = false;
	ring->calc_idx = rx_dma_size - 1;
	if (rx_flag == MTK_RX_FLAGS_QDMA)
		ring->crx_idx_reg = reg_map->qdma.qcrx_ptr +
				    ring_no * MTK_QRX_OFFSET;
	else
		ring->crx_idx_reg = reg_map->pdma.pcrx_ptr +
				    ring_no * MTK_QRX_OFFSET;
	ring->ring_no = ring_no;
	/* make sure that all changes to the dma ring are flushed before we
	 * continue
	 */
	wmb();

	if (rx_flag == MTK_RX_FLAGS_QDMA) {
		mtk_w32(eth, ring->phys,
			reg_map->qdma.rx_ptr + ring_no * MTK_QRX_OFFSET);
		mtk_w32(eth, rx_dma_size,
			reg_map->qdma.rx_cnt_cfg + ring_no * MTK_QRX_OFFSET);
		mtk_w32(eth, MTK_PST_DRX_IDX_CFG(ring_no),
			reg_map->qdma.rst_idx);
	} else {
		mtk_w32(eth, ring->phys,
			reg_map->pdma.rx_ptr + ring_no * MTK_QRX_OFFSET);
		mtk_w32(eth, rx_dma_size,
			reg_map->pdma.rx_cnt_cfg + ring_no * MTK_QRX_OFFSET);
		mtk_w32(eth, MTK_PST_DRX_IDX_CFG(ring_no),
			reg_map->pdma.rst_idx);
	}
	mtk_w32(eth, ring->calc_idx, ring->crx_idx_reg);

	return 0;
}

static void mtk_rx_clean(struct mtk_eth *eth, struct mtk_rx_ring *ring, bool in_sram)
{
	u64 addr64 = 0;
	int i;

	if (ring->data && ring->dma) {
		for (i = 0; i < ring->dma_size; i++) {
			struct mtk_rx_dma *rxd;

			if (!ring->data[i])
				continue;

			rxd = ring->dma + RX_DESC_OFS(eth, i);
			if (!rxd->rxd1)
				continue;

			if (MTK_HAS_CAPS(eth->soc->caps, MTK_36BIT_DMA))
				addr64 = RX_DMA_GET_ADDR64(rxd->rxd2);

			dma_unmap_single(eth->dma_dev, ((u64)rxd->rxd1 | addr64),
					 ring->buf_size, DMA_FROM_DEVICE);
			mtk_rx_put_buff(ring, ring->data[i], false);
		}
		kfree(ring->data);
		ring->data = NULL;
	}

	if (ring->dma) {
		mtk_dma_ring_free(eth, RX_DESC_OFS(eth, ring->dma_size),
				  ring->dma, ring->phys, in_sram);
		ring->dma = NULL;
	}

	if (ring->page_pool) {
		if (xdp_rxq_info_is_reg(&ring->xdp_q))
			xdp_rxq_info_unreg(&ring->xdp_q);
		page_pool_destroy(ring->page_pool);
		ring->page_pool = NULL;
	}
}

/* NETSYS v3: with PKT_WCOMP set, an armed forced_port LRO ring stalls the
 * ADMA receive side within seconds (ADMA_GLO_CFG RX busy, the LRO ring's
 * CPU index stops); with it clear, more than 100 GiB went through the
 * same flows. Keep it clear while a flow is armed (or paused), set it
 * again after. Called with lro_lock held or the rings stopped.
 */
static void mtk_lro_wcomp(struct mtk_eth *eth)
{
	mtk_m32(eth, MTK_ADMA_PKT_WCOMP,
		eth->lro_armed || eth->lro_paused || eth->lro_draining ?
		0 : MTK_ADMA_PKT_WCOMP,
		eth->soc->reg_map->pdma.glo_cfg);
}

/* NETSYS v3: put the done interrupt of each LRO ring on the line of the
 * normal ring it goes with (eth->lro_pair; RX ring n interrupts on line n,
 * groups 1-3 are int_grp, int_grp + 4 and int_grp3, a source in none of
 * them is on line 0); an LRO ring with no pair keeps its own line
 */
static void mtk_lro_irq_route(struct mtk_eth *eth)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	const u32 grp[] = { reg_map->pdma.int_grp, reg_map->pdma.int_grp + 4,
			    reg_map->pdma.int_grp3 };
	int k, g, line;

	for (k = 0; k < MTK_HW_LRO_RING_NUM(eth); k++) {
		u32 bit = MTK_RX_DONE_INT(eth, MTK_HW_LRO_RING(eth, k));

		line = eth->lro_pair[k] >= 0 ? eth->lro_pair[k] : k;
		for (g = 0; g < ARRAY_SIZE(grp); g++)
			mtk_m32(eth, bit, line == g + 1 ? bit : 0, grp[g]);
	}
}

static int mtk_hwlro_rx_init(struct mtk_eth *eth)
{
	u32 ring_ctrl_dw1 = 0, ring_ctrl_dw2 = 0, ring_ctrl_dw3 = 0;
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	const struct mtk_soc_data *soc = eth->soc;
	u32 lro_ctrl_dw0 = 0, lro_ctrl_dw3 = 0;
	int i;

	/* NETSYS v3: the rings start in forced_port mode and invalid, so the
	 * engine only takes a flow once one is programmed and validated. The
	 * older SoCs keep auto-learn mode on valid rings.
	 */
	if (mtk_is_netsys_v3_or_greater(eth))
		ring_ctrl_dw2 |= MTK_RING_FORCED_PORT_MODE;
	else
		ring_ctrl_dw2 |= MTK_RING_AUTO_LERAN_MODE | MTK_RING_VLD;

	/* set AGE timer (unit: 20us) */
	ring_ctrl_dw2 |= MTK_RING_AGE_TIME_H;
	ring_ctrl_dw1 |= MTK_RING_AGE_TIME_L;

	/* set max AGG timer (unit: 20us). Not on NETSYS v3: on MT7988A a
	 * flush that meets a segment being merged leaves the header update of
	 * that merge and its data in different buffers, so the frame comes up
	 * with the IPv4 length of another aggregate, and with VLAN-tagged
	 * frames the whole SoC stops. This timer closes busy aggregates every
	 * 200 us with no regard to the merge path and caused most of them. The
	 * age timer only closes an aggregate whose flow has gone quiet.
	 */
	if (!mtk_is_netsys_v3_or_greater(eth))
		ring_ctrl_dw2 |= MTK_RING_MAX_AGG_TIME;

	/* set max LRO AGG count */
	ring_ctrl_dw2 |= MTK_RING_MAX_AGG_CNT_L;
	ring_ctrl_dw3 |= MTK_RING_MAX_AGG_CNT_H;

	for (i = 1; i <= MTK_HW_LRO_RING_NUM(eth); i++) {
		mtk_w32(eth, ring_ctrl_dw1, MTK_LRO_CTRL_DW1_CFG(reg_map, i));
		mtk_w32(eth, ring_ctrl_dw2, MTK_LRO_CTRL_DW2_CFG(reg_map, i));
		mtk_w32(eth, ring_ctrl_dw3, MTK_LRO_CTRL_DW3_CFG(reg_map, i));
	}

	/* IPv4 checksum update enable */
	lro_ctrl_dw0 |= MTK_L3_CKS_UPD_EN(eth);

	/* switch priority comparison to packet count mode */
	lro_ctrl_dw0 |= MTK_LRO_ALT_PKT_CNT_MODE;

	/* L4 PSH flag check on NETSYS v3: a segment with PSH is not merged,
	 * it closes the aggregate in step with the merge and goes to a normal
	 * ring. Most aggregates then end there and not by the age timer.
	 */
	if (mtk_is_netsys_v3_or_greater(eth))
		lro_ctrl_dw0 |= MTK_LRO_L4_CTRL_PSH_EN;

	/* bandwidth threshold setting */
	mtk_w32(eth, MTK_HW_LRO_BW_THRE, MTK_PDMA_LRO_CTRL_DW2(reg_map));

	/* auto-learn score delta setting */
	mtk_w32(eth, MTK_HW_LRO_REPLACE_DELTA, MTK_PDMA_LRO_ALT_SCORE_DELTA(reg_map));

	/* set refresh timer for altering flows to 1 sec. (unit: 20us); the
	 * MT7988A manual lists no register at this address
	 */
	if (!mtk_is_netsys_v3_or_greater(eth))
		mtk_w32(eth, (MTK_HW_LRO_TIMER_UNIT << 16) |
			     MTK_HW_LRO_REFRESH_TIME,
			reg_map->pdma.lro_alt_timer);

	if (mtk_is_netsys_v3_or_greater(eth)) {
		/* LRO_SDL is bits 31:16; replace it, as the buffer length
		 * changes with the MTU
		 */
		mtk_m32(eth, GENMASK(31, MTK_RX_CFG_SDL_OFFSET),
			(MTK_PDMA_LRO_SDL + eth->rx_buf_len) <<
			MTK_RX_CFG_SDL_OFFSET, reg_map->pdma.rx_cfg);

		/* the aggregate may fill the LRO buffer (ADMA_RX_CFG LRO_SDL
		 * above): the engine closes an aggregate once this length less
		 * what it holds drops below MIN_RXD_SDL0 (rx_buf_len), so with
		 * MTK_PDMA_LRO_SDL alone it closed them at 12288 - rx_buf_len
		 */
		lro_ctrl_dw0 |= (MTK_PDMA_LRO_SDL + eth->rx_buf_len) <<
				MTK_CTRL_DW0_SDL_OFFSET;
	} else {
		/* set HW LRO mode & the max aggregation count for rx packets */
		lro_ctrl_dw3 |= MTK_ADMA_MODE | (MTK_HW_LRO_MAX_AGG_CNT & 0xff);
	}

	/* enable max 4-depth VLAN support including switch special tag */
	lro_ctrl_dw3 |= MTK_LRO_VLAN_VID_CMP_DEPTH | MTK_LRO_VLAN_EN;

	/* the minimal remaining room of SDL0 in RXD for lro aggregation; on
	 * NETSYS v3 it must be at least what the MACs accept (mtk_set_mcr_max_rx)
	 */
	if (mtk_is_netsys_v3_or_greater(eth))
		lro_ctrl_dw3 |= FIELD_PREP(MTK_LRO_MIN_RXD_SDL_MASK,
					   eth->rx_buf_len);
	else
		lro_ctrl_dw3 |= MTK_LRO_MIN_RXD_SDL;

	/* enable HW LRO */
	lro_ctrl_dw0 |= MTK_LRO_EN;

	/* enable cpu reason black list */
	lro_ctrl_dw0 |= MTK_LRO_CRSN_BNW(eth);

	mtk_w32(eth, lro_ctrl_dw3, MTK_PDMA_LRO_CTRL_DW3(reg_map));
	mtk_w32(eth, lro_ctrl_dw0, MTK_PDMA_LRO_CTRL_DW0(reg_map));

	/* no use PPE cpu reason */
	mtk_w32(eth, 0xffffffff, MTK_PDMA_LRO_CTRL_DW1(reg_map));

	if (mtk_is_netsys_v3_or_greater(eth)) {
		/* each LRO ring on the line of the normal ring it goes with */
		mtk_lro_irq_route(eth);
	} else if (mtk_is_netsys_v2_or_greater(eth)) {
		i = (soc->rx.desc_size == sizeof(struct mtk_rx_dma_v2)) ? 1 : 0;
		mtk_m32(eth, MTK_RX_DONE_INT(eth, MTK_HW_LRO_RING(eth, i)),
			MTK_RX_DONE_INT(eth, MTK_HW_LRO_RING(eth, i)), reg_map->pdma.int_grp);
		mtk_m32(eth, MTK_RX_DONE_INT(eth, MTK_HW_LRO_RING(eth, i + 1)),
			MTK_RX_DONE_INT(eth, MTK_HW_LRO_RING(eth, i + 1)),
			reg_map->pdma.int_grp + 0x4);
		mtk_m32(eth, MTK_RX_DONE_INT(eth, MTK_HW_LRO_RING(eth, i + 2)),
			MTK_RX_DONE_INT(eth, MTK_HW_LRO_RING(eth, i + 2)), reg_map->pdma.int_grp3);
	}

	/* the rings were reset: arm the stored flows again where LRO is on, or
	 * give the rings back to the engine
	 */
	if (mtk_is_netsys_v3_or_greater(eth) && eth->lro_engine_on) {
		eth->lro_armed = 0;
		eth->lro_paused = 0;
		mtk_w32(eth, (MTK_HW_LRO_TIMER_UNIT << 16) |
			MTK_HW_LRO_REFRESH_TIME, reg_map->pdma.lro_alt_timer);
		for (i = 1; i <= MTK_HW_LRO_RING_NUM(eth); i++) {
			eth->lro_flow[i - 1].paused = false;
			mtk_lro_engine_ring(eth, i);
			eth->lro_flow[i - 1].armed = true;
			eth->lro_armed++;
		}
		mtk_lro_wcomp(eth);
	} else if (mtk_is_netsys_v3_or_greater(eth)) {
		eth->lro_armed = 0;
		eth->lro_paused = 0;
		eth->lro_draining = 0;
		for (i = 1; i <= MTK_HW_LRO_RING_NUM(eth); i++) {
			const struct mtk_lro_flow *f = &eth->lro_flow[i - 1];

			eth->lro_flow[i - 1].armed = false;
			eth->lro_flow[i - 1].paused = false;
			eth->lro_flow[i - 1].draining = false;
			/* the driver finds its flows again if they last */
			if (f->auto_sel) {
				eth->lro_flow[i - 1].used = false;
				eth->lro_flow[i - 1].auto_sel = false;
				continue;
			}
			if (f->used && eth->netdev[f->mac] &&
			    mtk_hwlro_active(eth->netdev[f->mac]))
				mtk_lro_flow_arm(eth, i);
		}
	}

	return 0;
}

static void mtk_hwlro_rx_uninit(struct mtk_eth *eth)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	u32 val;
	int i;

	if (mtk_is_netsys_v3_or_greater(eth)) {
		/* flush the aggregated packets: request 1, then 0 */
		mtk_m32(eth, MTK_LRO_RING_RELINQUISH_REQ(eth),
			MTK_LRO_RING_RELINQUISH_REQ(eth),
			MTK_PDMA_LRO_CTRL_DW0(reg_map));
		mtk_m32(eth, MTK_LRO_RING_RELINQUISH_REQ(eth), 0,
			MTK_PDMA_LRO_CTRL_DW0(reg_map));
	} else if (mtk_is_netsys_v1(eth)) {
		/* relinquish lro rings, flush aggregated packets */
		mtk_w32(eth, MTK_LRO_RING_RELINQUISH_REQ(eth), MTK_PDMA_LRO_CTRL_DW0(reg_map));

		/* wait for relinquishments done */
		for (i = 0; i < 10; i++) {
			val = mtk_r32(eth, MTK_PDMA_LRO_CTRL_DW0(reg_map));
			if (val & MTK_LRO_RING_RELINQUISH_DONE(eth)) {
				msleep(20);
				continue;
			}
			break;
		}
	}

	/* invalidate lro rings */
	for (i = 1; i <= MTK_HW_LRO_RING_NUM(eth); i++)
		mtk_w32(eth, 0, MTK_LRO_CTRL_DW2_CFG(reg_map, i));
	for (i = 0; i < ARRAY_SIZE(eth->lro_flow); i++) {
		eth->lro_flow[i].armed = false;
		eth->lro_flow[i].paused = false;
	}
	eth->lro_armed = 0;
	eth->lro_paused = 0;
	if (mtk_is_netsys_v3_or_greater(eth))
		mtk_lro_wcomp(eth);

	/* disable HW LRO */
	mtk_w32(eth, 0, MTK_PDMA_LRO_CTRL_DW0(reg_map));
}

static void mtk_hwlro_val_ipaddr(struct mtk_eth *eth, int idx, u32 ip)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	u32 reg_val;

	reg_val = mtk_r32(eth, MTK_LRO_CTRL_DW2_CFG(reg_map, idx));

	/* invalidate the IP setting */
	mtk_w32(eth, (reg_val & ~MTK_RING_MYIP_VLD), MTK_LRO_CTRL_DW2_CFG(reg_map, idx));

	mtk_w32(eth, ip, MTK_LRO_DIP_DW0_CFG(reg_map, idx));

	/* a destination rule needs an auto-learn ring (NETSYS v3 rings
	 * start in forced_port mode)
	 */
	if (mtk_is_netsys_v3_or_greater(eth))
		reg_val = (reg_val & ~MTK_RING_OP_MODE_MASK) |
			  MTK_RING_AUTO_LERAN_MODE | MTK_RING_VLD;

	/* validate the IP setting */
	mtk_w32(eth, (reg_val | MTK_RING_MYIP_VLD), MTK_LRO_CTRL_DW2_CFG(reg_map, idx));
}

static void mtk_hwlro_inval_ipaddr(struct mtk_eth *eth, int idx)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	u32 reg_val;

	reg_val = mtk_r32(eth, MTK_LRO_CTRL_DW2_CFG(reg_map, idx));

	/* invalidate the IP setting; NETSYS v3 also takes the ring back to
	 * forced_port mode, invalid
	 */
	reg_val &= ~MTK_RING_MYIP_VLD;
	if (mtk_is_netsys_v3_or_greater(eth))
		reg_val = (reg_val & ~(MTK_RING_OP_MODE_MASK | MTK_RING_VLD)) |
			  MTK_RING_FORCED_PORT_MODE;
	mtk_w32(eth, reg_val, MTK_LRO_CTRL_DW2_CFG(reg_map, idx));

	mtk_w32(eth, 0, MTK_LRO_DIP_DW0_CFG(reg_map, idx));
}


/* NETSYS v3 forced_port LRO: a ring aggregates exactly one TCP flow, given
 * by an ethtool rule with the full 4-tuple. The rule is only taken for a
 * flow that ends in this host: the destination is a local address and an
 * established socket exists for exactly that tuple. Forwarded, NATed and
 * bridged flows can therefore never be aggregated (a superframe cannot be
 * forwarded as it was received).
 */
static int mtk_lro_flow_check(struct net_device *dev, __be32 sip, __be32 dip,
			      __be16 sport, __be16 dport)
{
	struct net *net = dev_net(dev);
	struct sock *sk;
	int ret = -ENOENT;

	if (inet_addr_type(net, dip) != RTN_LOCAL)
		return -EADDRNOTAVAIL;

	rcu_read_lock();
	sk = __inet_lookup_established(net, sip, sport, dip, ntohs(dport),
				       0, 0);
	if (sk) {
		if (sk_fullsock(sk) && sk->sk_state == TCP_ESTABLISHED)
			ret = 0;
		sock_gen_put(sk);
	}
	rcu_read_unlock();

	return ret;
}

/* ring n = 1..4 (hardware RX ring 3 + n): take the flow off the ring and
 * flush what the ring holds (request 1, then 0); lro_lock held
 */
static void mtk_lro_ring_stop(struct mtk_eth *eth, int n)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;

	mtk_m32(eth, MTK_RING_VLD | MTK_RING_MYIP_VLD, 0,
		MTK_LRO_CTRL_DW2_CFG(reg_map, n));
	mtk_m32(eth, MTK_LRO_RING_RELINQUISH_V3(n),
		MTK_LRO_RING_RELINQUISH_V3(n), MTK_PDMA_LRO_CTRL_DW0(reg_map));
	mtk_m32(eth, MTK_LRO_RING_RELINQUISH_V3(n), 0,
		MTK_PDMA_LRO_CTRL_DW0(reg_map));
}

/* lro-engine, lro_lock held: ring n in auto_learn mode and valid, with its
 * local address (MYIP) if it has one: the engine itself picks a flow to one
 * of the valid MYIP addresses for each ring, as in MediaTek's SDK
 */
static void mtk_lro_engine_ring(struct mtk_eth *eth, int n)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	struct mtk_lro_flow *f = &eth->lro_flow[n - 1];

	mtk_m32(eth, MTK_RING_OP_MODE_MASK | MTK_RING_VLD | MTK_RING_MYIP_VLD,
		MTK_RING_AUTO_LERAN_MODE, MTK_LRO_CTRL_DW2_CFG(reg_map, n));
	mtk_w32(eth, ntohl(f->edip), MTK_LRO_DIP_DW0_CFG(reg_map, n));
	mtk_m32(eth, MTK_RING_VLD | MTK_RING_MYIP_VLD,
		MTK_RING_VLD | (f->edip ? MTK_RING_MYIP_VLD : 0),
		MTK_LRO_CTRL_DW2_CFG(reg_map, n));
}

/* lro_lock held */
static void __mtk_lro_flow_disarm(struct mtk_eth *eth, int n)
{
	struct mtk_lro_flow *f = &eth->lro_flow[n - 1];

	if (f->paused) {
		f->paused = false;
		eth->lro_paused--;
	}
	if (f->armed) {
		mtk_lro_ring_stop(eth, n);
		f->armed = false;
		eth->lro_armed--;
	}
	mtk_lro_wcomp(eth);
}

/* lro_lock held */
static void __mtk_lro_flow_arm(struct mtk_eth *eth, int n)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	struct mtk_lro_flow *f = &eth->lro_flow[n - 1];
	u32 dw0, dw1;
	int i;

	if (eth->lro_engine_on) {
		/* the rings belong to the engine; a paused ring resumes */
		if (f->armed || !f->paused)
			return;
		f->paused = false;
		eth->lro_paused--;
		mtk_lro_engine_ring(eth, n);
		f->armed = true;
		f->last = jiffies;
		f->sf_mark = eth->lro_super[n - 1];
		eth->lro_armed++;
		mtk_lro_wcomp(eth);
		return;
	}
	if (!f->used || f->armed)
		return;
	if (f->paused) {
		f->paused = false;
		eth->lro_paused--;
	}

	/* invalid while the flow is written; forced_port mode */
	mtk_m32(eth, MTK_RING_VLD | MTK_RING_MYIP_VLD | MTK_RING_OP_MODE_MASK,
		MTK_RING_FORCED_PORT_MODE, MTK_LRO_CTRL_DW2_CFG(reg_map, n));
	for (i = 0; i < 4; i++) {
		mtk_w32(eth, i ? 0 : ntohl(f->sip),
			MTK_LRO_SIP_DW0_CFG(reg_map, n) + 4 * i);
		mtk_w32(eth, i ? 0 : ntohl(f->dip),
			MTK_LRO_DIP_DW0_CFG(reg_map, n) + 4 * i);
	}
	mtk_w32(eth, (ntohs(f->sport) << 16) | ntohs(f->dport),
		MTK_LRO_STP_DTP_CFG(reg_map, n));
	/* IPv4; for a tagged flow the VLAN IDs of its tags, each with its
	 * valid bit
	 */
	dw0 = MTK_LRO_FRCP_IPV4_EN;
	dw1 = 0;
	for (i = 0; i < f->nvid; i++)
		dw1 |= MTK_LRO_RING_VLAN_VLD(i);
	if (f->nvid > 0)
		dw0 |= FIELD_PREP(MTK_LRO_RING_VID_L0, f->vid[0]);
	if (f->nvid > 1)
		dw0 |= FIELD_PREP(MTK_LRO_RING_VID_L1, f->vid[1]);
	if (f->nvid > 2) {
		dw0 |= FIELD_PREP(MTK_LRO_RING_VID_L2_L, f->vid[2] & 0x3f);
		dw1 |= FIELD_PREP(MTK_LRO_RING_VID_L2_H, f->vid[2] >> 6);
	}
	if (f->nvid > 3)
		dw1 |= FIELD_PREP(MTK_LRO_RING_VID_L3, f->vid[3]);
	mtk_w32(eth, dw0, MTK_LRO_CTRL_DW0_CFG(reg_map, n));
	mtk_m32(eth, MTK_LRO_RING_VLAN_MASK, dw1,
		MTK_LRO_CTRL_DW1_CFG(reg_map, n));
	f->rcv_valid = false;
	f->deliv_valid = false;
	/* the last write arms the ring: VLD validates the flow, MYIP_VLD the
	 * destination address (RINGn_CTRL_DW2 has a valid bit for each)
	 */
	mtk_m32(eth, MTK_RING_VLD | MTK_RING_MYIP_VLD,
		MTK_RING_VLD | MTK_RING_MYIP_VLD, MTK_LRO_CTRL_DW2_CFG(reg_map, n));
	f->armed = true;
	f->last = jiffies;
	f->sf_mark = eth->lro_super[n - 1];
	eth->lro_armed++;
	mtk_lro_wcomp(eth);
}

/* lro_lock held: the ring forgets its flow */
static void __mtk_lro_flow_free(struct mtk_eth *eth, int n)
{
	struct mtk_lro_flow *f = &eth->lro_flow[n - 1];

	if (f->draining) {
		f->draining = false;
		eth->lro_draining--;
	}
	__mtk_lro_flow_disarm(eth, n);
	f->used = false;
	f->auto_sel = false;
}

/* lro_lock held: a flow the driver chose leaves ring n (its end, or the
 * ring goes to another flow). The ring stops at once, but what it merged
 * before may still be in the engine or in descriptors not yet polled, while
 * the flow's next segments come in on the normal ring, which the NAPI takes
 * first. So the ring keeps the flow while it drains: its segments on the
 * normal ring still go up after the ring's superframes before them
 * (mtk_lro_split_check, mtk_lro_catch_up), and the ring is free only once
 * it holds nothing more (mtk_lro_drain_check).
 */
static void __mtk_lro_flow_retire(struct mtk_eth *eth, int n)
{
	struct mtk_lro_flow *f = &eth->lro_flow[n - 1];

	if (f->draining)
		return;
	if (!f->armed) {
		__mtk_lro_flow_free(eth, n);
		return;
	}
	mtk_lro_ring_stop(eth, n);
	f->armed = false;
	eth->lro_armed--;
	f->draining = true;
	eth->lro_draining++;
	mtk_lro_wcomp(eth);
	eth->lro_auto_retire++;
}

/* Nothing of ring lro's flow is left to deliver: the engine holds no
 * aggregate for it and every descriptor it wrote has been taken. Called by
 * the NAPI that polls the ring.
 */
static bool mtk_lro_ring_empty(struct mtk_eth *eth, struct mtk_rx_ring *lro)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	u32 drx_reg = lro->crx_idx_reg + reg_map->pdma.pdrx_ptr -
		      reg_map->pdma.pcrx_ptr;
	u32 seq;

	return (mtk_r32(eth, MTK_LRO_RING_STS(reg_map, lro->ring_no - 3)) &
		MTK_LRO_RING_STS_AGG_CNT_ZERO) &&
	       !mtk_lro_peek_seq(eth, lro, &seq) &&
	       mtk_r32(eth, drx_reg) ==
	       NEXT_DESP_IDX(lro->calc_idx, lro->dma_size);
}

/* the NAPI took LRO ring lro: free it if its flow has drained */
static void mtk_lro_drain_check(struct mtk_eth *eth, struct mtk_rx_ring *lro)
{
	int n = lro->ring_no - 3;
	struct mtk_lro_flow *f = &eth->lro_flow[n - 1];

	if (!READ_ONCE(f->draining) || !mtk_lro_ring_empty(eth, lro))
		return;
	spin_lock_bh(&eth->lro_lock);
	if (f->draining)
		__mtk_lro_flow_free(eth, n);
	spin_unlock_bh(&eth->lro_lock);
}

static void mtk_lro_flow_arm(struct mtk_eth *eth, int n)
{
	spin_lock_bh(&eth->lro_lock);
	__mtk_lro_flow_arm(eth, n);
	spin_unlock_bh(&eth->lro_lock);
}

/* A frame of ring n had a header the stack cannot take (see
 * mtk_lro_hdr_check): take the flow off the ring until TCP sends that data
 * again, so the retransmission comes in on a normal ring with the sender's
 * own header instead of meeting the engine again.
 */
static void mtk_lro_flow_pause(struct mtk_eth *eth, int n,
			       const struct iphdr *iph,
			       const struct tcphdr *th)
{
	struct mtk_lro_flow *f = &eth->lro_flow[n - 1];

	/* only TCP sends the same bytes again into the same fault */
	if (!th)
		return;
	spin_lock_bh(&eth->lro_lock);
	if (f->armed) {
		mtk_lro_ring_stop(eth, n);
		f->armed = false;
		eth->lro_armed--;
		f->paused = true;
		eth->lro_paused++;
		f->hold_set = true;
		f->hold = ntohl(th->seq);
		f->h_sip = iph->saddr;
		f->h_dip = iph->daddr;
		f->h_sport = th->source;
		f->h_dport = th->dest;
	}
	spin_unlock_bh(&eth->lro_lock);
}

/* lro-engine on or off for all four rings (rtnl): on, the rules and the
 * driver's flows step aside (rules stay stored, inert) and every ring goes
 * to auto_learn with no local address yet; off, the rings go back to
 * forced_port, invalid, and the rules of active ports are armed again
 */
static void mtk_lro_engine_set(struct mtk_eth *eth, bool on)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	int n;

	spin_lock_bh(&eth->lro_lock);
	if (on == eth->lro_engine_on)
		goto out;
	for (n = 1; n <= MTK_HW_LRO_RING_NUM(eth); n++) {
		struct mtk_lro_flow *f = &eth->lro_flow[n - 1];

		__mtk_lro_flow_disarm(eth, n);
		if (f->auto_sel) {
			f->used = false;
			f->auto_sel = false;
		}
		f->edip = 0;
		if (!on) {
			mtk_m32(eth, MTK_RING_OP_MODE_MASK | MTK_RING_VLD |
				MTK_RING_MYIP_VLD, MTK_RING_FORCED_PORT_MODE,
				MTK_LRO_CTRL_DW2_CFG(reg_map, n));
			mtk_w32(eth, 0, MTK_LRO_DIP_DW0_CFG(reg_map, n));
		}
	}
	eth->lro_engine_on = on;
	if (on) {
		/* the ALT refresh timer, as the SDK sets it (not in the
		 * MT7988A manual; the engine picks no flow without it)
		 */
		mtk_w32(eth, (MTK_HW_LRO_TIMER_UNIT << 16) |
			MTK_HW_LRO_REFRESH_TIME, reg_map->pdma.lro_alt_timer);
		for (n = 1; n <= MTK_HW_LRO_RING_NUM(eth); n++) {
			struct mtk_lro_flow *f = &eth->lro_flow[n - 1];

			mtk_lro_engine_ring(eth, n);
			f->armed = true;
			f->last = jiffies;
			f->sf_mark = eth->lro_super[n - 1];
			eth->lro_armed++;
		}
	} else {
		for (n = 1; n <= MTK_HW_LRO_RING_NUM(eth); n++) {
			const struct mtk_lro_flow *f = &eth->lro_flow[n - 1];

			if (f->used && eth->netdev[f->mac] &&
			    mtk_hwlro_active(eth->netdev[f->mac]))
				__mtk_lro_flow_arm(eth, n);
		}
	}
	mtk_lro_wcomp(eth);
out:
	spin_unlock_bh(&eth->lro_lock);
}

/* the ethtool rules of a port follow its hw-lro state; flows the driver
 * chose follow lro-auto instead
 */
static void mtk_lro_flows_set(struct net_device *dev, bool on)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	int n;

	spin_lock_bh(&eth->lro_lock);
	for (n = 1; n <= MTK_HW_LRO_RING_NUM(eth); n++) {
		const struct mtk_lro_flow *f = &eth->lro_flow[n - 1];

		if (!f->used || f->auto_sel || f->mac != mac->id ||
		    eth->lro_engine_on)
			continue;
		if (on)
			__mtk_lro_flow_arm(eth, n);
		else
			__mtk_lro_flow_disarm(eth, n);
	}
	spin_unlock_bh(&eth->lro_lock);
}

/* forget the flows the driver chose: of one port (mac >= 0), or those to a
 * local address that went away (dip), or all (mac < 0, dip 0)
 */
static void mtk_lro_auto_clear(struct mtk_eth *eth, int mac, __be32 dip)
{
	int n;

	spin_lock_bh(&eth->lro_lock);
	for (n = 1; n <= MTK_HW_LRO_RING_NUM(eth); n++) {
		struct mtk_lro_flow *f = &eth->lro_flow[n - 1];

		if (eth->lro_engine_on) {
			if (dip && f->edip == dip) {
				f->edip = 0;
				if (f->armed)
					mtk_lro_engine_ring(eth, n);
			}
			continue;
		}
		if (!f->used || !f->auto_sel ||
		    (mac >= 0 && f->mac != mac) || (dip && f->dip != dip))
			continue;
		__mtk_lro_flow_free(eth, n);
	}
	spin_unlock_bh(&eth->lro_lock);
}

static int mtk_lro_inetaddr_event(struct notifier_block *nb,
				  unsigned long event, void *ptr)
{
	struct mtk_eth *eth = container_of(nb, struct mtk_eth, lro_inet_nb);
	const struct in_ifaddr *ifa = ptr;

	if (event == NETDEV_DOWN && ifa->ifa_local)
		mtk_lro_auto_clear(eth, -1, ifa->ifa_local);

	return NOTIFY_DONE;
}

static int mtk_lro_flow_add(struct net_device *dev,
			    struct ethtool_rx_flow_spec *fsp)
{
	const struct ethtool_tcpip4_spec *s = &fsp->h_u.tcp_ip4_spec;
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	struct mtk_lro_flow *f;
	int n = fsp->location + 1, err;

	if (fsp->location >= MTK_HW_LRO_RING_NUM(eth))
		return -EINVAL;
	/* only exact flows: a destination-only rule would take forwarded
	 * traffic to that address too
	 */
	if (fsp->flow_type != TCP_V4_FLOW || !s->ip4src || !s->ip4dst ||
	    !s->psrc || !s->pdst) {
		netdev_warn(dev, "LRO rules need src-ip, dst-ip, src-port and dst-port\n");
		return -EOPNOTSUPP;
	}

	err = mtk_lro_flow_check(dev, s->ip4src, s->ip4dst, s->psrc, s->pdst);
	if (err) {
		netdev_warn(dev, "LRO rule refused: no established local socket for that flow\n");
		return err;
	}

	f = &eth->lro_flow[n - 1];
	spin_lock_bh(&eth->lro_lock);
	if (eth->lro_engine_on) {
		spin_unlock_bh(&eth->lro_lock);
		netdev_warn(dev, "LRO rule refused: lro-engine owns the rings\n");
		return -EBUSY;
	}
	/* a rule takes the ring from a flow the driver chose */
	if (f->used && f->mac != mac->id && !f->auto_sel) {
		spin_unlock_bh(&eth->lro_lock);
		return -EBUSY;
	}
	__mtk_lro_flow_disarm(eth, n);
	f->sip = s->ip4src;
	f->dip = s->ip4dst;
	f->sport = s->psrc;
	f->dport = s->pdst;
	f->mac = mac->id;
	f->nvid = 0;	/* learned from the flow's frames (split check) */
	f->used = true;
	f->auto_sel = false;
	if (mtk_hwlro_active(dev))
		__mtk_lro_flow_arm(eth, n);
	spin_unlock_bh(&eth->lro_lock);

	return 0;
}

static int mtk_lro_flow_del(struct net_device *dev,
			    struct ethtool_rx_flow_spec *fsp)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	struct mtk_lro_flow *f;
	int err = 0;

	if (fsp->location >= MTK_HW_LRO_RING_NUM(eth))
		return -EINVAL;
	f = &eth->lro_flow[fsp->location];
	spin_lock_bh(&eth->lro_lock);
	if (!f->used || f->mac != mac->id)
		err = -ENOENT;
	else if (eth->lro_engine_on)
		f->used = false;	/* inert: the ring is the engine's */
	else
		__mtk_lro_flow_free(eth, fsp->location + 1);
	spin_unlock_bh(&eth->lro_lock);

	return err;
}

/* lro-engine: a bulk local flow to an address that is not a MYIP of the
 * engine yet: give the address to a ring, the one on this ring's interrupt
 * line if it has none, else one without, else the one whose address took
 * no superframe since the previous such event and has the oldest; the
 * engine then picks the flows to that address itself
 */
static void mtk_lro_engine_candidate(struct mtk_eth *eth, int ring_no,
				     struct sk_buff *skb,
				     const struct iphdr *iph,
				     const struct tcphdr *th)
{
	__be32 dip = iph->daddr;
	struct mtk_lro_flow *f;
	int i, n = 0, pref;

	for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++)
		if (eth->lro_flow[i].edip == dip)
			return;		/* the engine has it */
	if (mtk_lro_flow_check(skb->dev, iph->saddr, dip, th->source,
			       th->dest)) {
		eth->lro_auto_skip++;
		return;
	}

	pref = ring_no >= 0 && ring_no < MTK_HW_LRO_RING_NUM(eth) ?
	       ring_no + 1 : 1;
	spin_lock_bh(&eth->lro_lock);
	if (!eth->lro_engine_on)
		goto out;
	for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++)
		if (eth->lro_flow[i].edip == dip)
			goto out;
	if (!eth->lro_flow[pref - 1].edip)
		n = pref;
	for (i = 1; !n && i <= MTK_HW_LRO_RING_NUM(eth); i++)
		if (!eth->lro_flow[i - 1].edip)
			n = i;
	if (!n) {
		for (i = 1; i <= MTK_HW_LRO_RING_NUM(eth); i++) {
			f = &eth->lro_flow[i - 1];
			if (f->sf_mark == eth->lro_super[i - 1] &&
			    (!n || time_before(f->last,
					       eth->lro_flow[n - 1].last)))
				n = i;
			f->sf_mark = eth->lro_super[i - 1];
		}
		if (!n) {
			eth->lro_auto_full++;
			goto out;
		}
	}
	f = &eth->lro_flow[n - 1];
	f->edip = dip;
	if (f->armed)
		mtk_lro_engine_ring(eth, n);
	eth->lro_auto_add++;
out:
	spin_unlock_bh(&eth->lro_lock);
}

/* lro-auto, lro_lock held, from the NAPI of the ring LRO ring n is paired
 * with: n's flow went quiet, so the ring may go to another flow. Quiet as
 * the engine's age timer counts it (MTK_HW_LRO_AGE_TIME, the time after
 * which the engine closes an aggregate whose flow sends nothing): no
 * superframe and no segment on the normal ring for longer, and nothing of
 * it left in the engine or the ring. A flow that only paused between two
 * bursts keeps its ring.
 */
static bool mtk_lro_ring_idle(struct mtk_eth *eth, int n)
{
	struct mtk_lro_flow *f = &eth->lro_flow[n - 1];

	return time_after(jiffies, READ_ONCE(f->last) +
			  usecs_to_jiffies(MTK_HW_LRO_AGE_TIME * 20)) &&
	       mtk_lro_ring_empty(eth,
				  &eth->rx_ring[MTK_HW_LRO_RING(eth, n - 1)]);
}

/* lro-auto: normal ring ring_no (0..3) of port mac saw a bulk flow, skb is
 * its last frame. If it is a local TCP flow the engine can merge, give it
 * a free LRO ring paired with ring_no (polled by the same NAPI, so the flow
 * keeps its CPU and its order), else hand over one whose flow went quiet
 * (mtk_lro_ring_idle). Rings of ethtool rules and of active flows are
 * never taken.
 */
static void mtk_lro_candidate(struct mtk_eth *eth, struct mtk_mac *mac,
			      int ring_no, struct sk_buff *skb)
{
	u16 vid[MTK_LRO_VLAN_DEPTH];
	int i, n = 0, off, nvid;
	const struct tcphdr *th;
	const struct iphdr *iph;
	struct mtk_lro_flow *f;
	bool paired = false;

	off = mtk_lro_l3(skb, vid, &nvid);
	if (off < 0 || !pskb_may_pull(skb, off + sizeof(*iph)))
		return;
	iph = (const struct iphdr *)(skb->data + off);
	if (iph->ihl < 5 || iph->protocol != IPPROTO_TCP ||
	    ip_is_fragment(iph) ||
	    !pskb_may_pull(skb, off + iph->ihl * 4 + sizeof(*th)))
		return;
	iph = (const struct iphdr *)(skb->data + off);
	th = (const struct tcphdr *)((const u8 *)iph + iph->ihl * 4);
	if (th->syn || th->fin || th->rst)
		return;
	/* a run of pure ACKs (the return direction of a bulk send) has
	 * nothing to merge
	 */
	if (ntohs(iph->tot_len) <= iph->ihl * 4 + th->doff * 4)
		return;
	/* the engine does not merge ECN-capable segments */
	if (INET_ECN_is_capable(iph->tos)) {
		eth->lro_auto_skip++;
		return;
	}
	if (eth->lro_engine_on) {
		mtk_lro_engine_candidate(eth, ring_no, skb, iph, th);
		return;
	}
	for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++) {
		f = &eth->lro_flow[i];
		if (f->used && f->sip == iph->saddr && f->dip == iph->daddr &&
		    f->sport == th->source && f->dport == th->dest)
			return;		/* on a ring already, or paused */
	}
	/* local, established: the same check as an ethtool rule */
	if (mtk_lro_flow_check(skb->dev, iph->saddr, iph->daddr, th->source,
			       th->dest)) {
		eth->lro_auto_skip++;
		return;
	}

	spin_lock_bh(&eth->lro_lock);
	for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++) {
		f = &eth->lro_flow[i];
		if (f->used && f->sip == iph->saddr && f->dip == iph->daddr &&
		    f->sport == th->source && f->dport == th->dest)
			goto out;	/* another CPU was faster */
	}
	/* an LRO ring paired with this ring is polled by its NAPI, which keeps
	 * the flow in order (mtk_napi_rx): only those; with no pairing, any
	 * ring
	 */
	paired = mtk_lro_pair(eth, 0) >= 0;
	for (i = 1; !n && i <= MTK_HW_LRO_RING_NUM(eth); i++)
		if (!eth->lro_flow[i - 1].used &&
		    (!paired || mtk_lro_pair(eth, i - 1) == ring_no))
			n = i;
	/* Every such ring in use: one whose flow went quiet may go to this
	 * one, the one quiet longest (mtk_lro_ring_idle). The ring drains
	 * first (__mtk_lro_flow_retire); this flow gets it at a later
	 * candidate event.
	 */
	if (!n) {
		int v = 0;

		for (i = 1; i <= MTK_HW_LRO_RING_NUM(eth); i++) {
			f = &eth->lro_flow[i - 1];
			if (!f->auto_sel || !f->armed ||
			    (paired && mtk_lro_pair(eth, i - 1) != ring_no) ||
			    !mtk_lro_ring_idle(eth, i))
				continue;
			if (!v || time_before(f->last,
					      eth->lro_flow[v - 1].last))
				v = i;
		}
		if (v)
			__mtk_lro_flow_retire(eth, v);
		else
			eth->lro_auto_full++;
		goto out;
	}
	f = &eth->lro_flow[n - 1];
	f->sip = iph->saddr;
	f->dip = iph->daddr;
	f->sport = th->source;
	f->dport = th->dest;
	f->mac = mac->id;
	memcpy(f->vid, vid, sizeof(f->vid));
	f->nvid = nvid;
	f->used = true;
	f->auto_sel = true;
	__mtk_lro_flow_arm(eth, n);
	eth->lro_auto_add++;
out:
	spin_unlock_bh(&eth->lro_lock);
}

/* lro-auto: a flow the driver chose leaves its ring at its end (FIN or RST
 * in a frame of the ring, or SYN: the tuple was reused)
 */
static void mtk_lro_auto_end(struct mtk_eth *eth, int idx,
			     struct sk_buff *skb)
{
	const struct tcphdr *th;
	const struct iphdr *iph;
	int off;

	if (idx < 0 || idx >= 4 || !eth->lro_flow[idx].auto_sel)
		return;
	off = mtk_lro_l3(skb, NULL, NULL);
	if (off < 0 || !pskb_may_pull(skb, off + sizeof(*iph)))
		return;
	iph = (const struct iphdr *)(skb->data + off);
	if (iph->ihl < 5 || iph->protocol != IPPROTO_TCP ||
	    !pskb_may_pull(skb, off + iph->ihl * 4 + sizeof(*th)))
		return;
	iph = (const struct iphdr *)(skb->data + off);
	th = (const struct tcphdr *)((const u8 *)iph + iph->ihl * 4);
	if (!th->fin && !th->rst && !th->syn)
		return;
	spin_lock_bh(&eth->lro_lock);
	if (eth->lro_flow[idx].auto_sel)
		__mtk_lro_flow_retire(eth, idx + 1);
	spin_unlock_bh(&eth->lro_lock);
}

/* After eth_type_trans() on LRO ring idx (0..3): the IPv4 header the engine
 * wrote. Two faults of MT7988A seen with the PSH check off, data and DMA
 * length right in both:
 * - a segment with 4 bytes of TCP payload is merged but its length is not
 *   counted: tot_len is 4 short. Repaired here (length and IP checksum).
 * - a frame that continues an aggregate the engine has already closed (in
 *   order after a flush, or TCP's retransmission of such a 4-byte segment):
 *   tot_len and checksum belong to the closed aggregate, and on a single
 *   segment the TCP checksum and timestamps are the engine's, not the
 *   sender's. Not repairable: dropped, and the ring paused until TCP sends
 *   it again (mtk_lro_flow_pause).
 * Returns false for a frame to drop.
 */
/* Where the IPv4 header of an LRO-ring or candidate frame starts behind
 * skb->data: 0 for plain IPv4. A tagged frame keeps its tags at skb->data
 * (no VLAN RX offload on these SoCs) and eth_type_trans() gives the tag's
 * protocol, ETH_P_8021Q or ETH_P_8021AD, on any MAC: a VLAN on a plain port.
 * On a DSA conduit whose tagger puts an 802.1Q tag on the frames (tag_8021q,
 * e.g. mxl862xx-8021q) it gives ETH_P_XDSA: the switch's tag, and the bridge
 * VLAN's tag behind it when the port is a VLAN member. Up to
 * MTK_LRO_VLAN_DEPTH 802.1Q/802.1ad tags are skipped, their VLAN IDs go to
 * vid[] (outermost first) and their number to *nvid. -1: none of these (a
 * conduit of another tagger, as the MediaTek switch tag, among them).
 */
static int mtk_lro_l3(struct sk_buff *skb, u16 *vid, int *nvid)
{
	const struct vlan_hdr *vh;
	int off = 0, n = 0;
	__be16 proto;

	if (nvid)
		*nvid = 0;
	if (skb->protocol == htons(ETH_P_IP))
		return 0;
	if ((skb->protocol != htons(ETH_P_XDSA) &&
	     !eth_type_vlan(skb->protocol)) ||
	    !skb_mac_header_was_set(skb))
		return -1;
	proto = eth_hdr(skb)->h_proto;
	while (proto == htons(ETH_P_8021Q) || proto == htons(ETH_P_8021AD)) {
		if (n == MTK_LRO_VLAN_DEPTH ||
		    !pskb_may_pull(skb, off + VLAN_HLEN))
			return -1;
		vh = (const struct vlan_hdr *)(skb->data + off);
		if (vid)
			vid[n] = ntohs(vh->h_vlan_TCI) & VLAN_VID_MASK;
		proto = vh->h_vlan_encapsulated_proto;
		off += VLAN_HLEN;
		n++;
	}
	if (!n || proto != htons(ETH_P_IP))
		return -1;
	if (nvid)
		*nvid = n;
	return off;
}

static bool mtk_lro_hdr_check(struct mtk_eth *eth, int idx,
			      struct sk_buff *skb, u32 rxd6)
{
	u32 agg = FIELD_GET(RX_DMA_GET_AGG_CNT_V2, rxd6);
	unsigned int tot, len;
	const struct tcphdr *th;
	struct iphdr *iph;
	int off;

	off = mtk_lro_l3(skb, NULL, NULL);
	if (idx < 0 || idx >= 4 || off < 0 ||
	    !pskb_may_pull(skb, off + sizeof(*iph)))
		return true;
	iph = (struct iphdr *)(skb->data + off);
	tot = ntohs(iph->tot_len);
	len = skb->len - off;
	if (likely(tot == len) ||
	    (tot < len && skb->len + ETH_HLEN <= ETH_ZLEN))
		return true;	/* right, or padding of a minimum-size frame */

	if (tot + 4 == len && agg >= 2 && iph->ihl >= 5 &&
	    pskb_may_pull(skb, off + iph->ihl * 4)) {
		iph = (struct iphdr *)(skb->data + off);
		iph->tot_len = htons(len);
		iph->check = 0;
		iph->check = ip_fast_csum((const u8 *)iph, iph->ihl);
		eth->lro_fixed[idx]++;
		return true;
	}

	eth->lro_dropped[idx]++;
	if (iph->ihl >= 5 && iph->protocol == IPPROTO_TCP &&
	    pskb_may_pull(skb, off + iph->ihl * 4 + sizeof(*th))) {
		iph = (struct iphdr *)(skb->data + off);
		th = (const struct tcphdr *)((const u8 *)iph + iph->ihl * 4);
		mtk_lro_flow_pause(eth, idx + 1, iph, th);
	} else {
		mtk_lro_flow_pause(eth, idx + 1, NULL, NULL);
	}
	return false;
}

/* After eth_type_trans() on an LRO ring: count the superframe and give it
 * the GSO fields, so that GRO and TCP count its segments
 */
static void mtk_lro_superframe(struct mtk_eth *eth, int idx,
			       struct sk_buff *skb, u32 rxd6)
{
	u32 agg = FIELD_GET(RX_DMA_GET_AGG_CNT_V2, rxd6);
	const struct tcphdr *th;
	const struct iphdr *iph;
	unsigned int hlen;
	int off;

	if (idx < 0 || idx >= 4)
		return;
	eth->lro_super[idx]++;
	eth->lro_segs[idx] += agg;
	eth->lro_flow[idx].last = jiffies;

	off = agg < 2 ? -1 : mtk_lro_l3(skb, NULL, NULL);
	if (off < 0 || !pskb_may_pull(skb, off + sizeof(*iph)))
		return;
	iph = (const struct iphdr *)(skb->data + off);
	hlen = iph->ihl * 4;
	if (iph->protocol != IPPROTO_TCP ||
	    !pskb_may_pull(skb, off + hlen + sizeof(*th)))
		return;
	iph = (const struct iphdr *)(skb->data + off);
	th = (const struct tcphdr *)((const u8 *)iph + hlen);
	hlen += th->doff * 4;
	if (skb->len - off <= hlen)
		return;

	skb_shinfo(skb)->gso_type = SKB_GSO_TCPV4;
	skb_shinfo(skb)->gso_size = DIV_ROUND_UP(skb->len - off - hlen, agg);
	skb_shinfo(skb)->gso_segs = agg;
}

/* A frame of an armed flow that arrived on a normal ring: the ring did not
 * take it. Counted for the test; only looked at while a flow is armed or
 * paused. A paused flow goes back on its ring with the frame that carries
 * the held sequence number (TCP's retransmission of the dropped data).
 */
static bool mtk_lro_split_check(struct mtk_eth *eth, struct sk_buff *skb,
				int ring_no, u32 *seq, u32 *end, int *lro)
{
	u16 vid[MTK_LRO_VLAN_DEPTH];
	const struct tcphdr *th;
	const struct iphdr *iph;
	int i, off, nvid;

	off = mtk_lro_l3(skb, vid, &nvid);
	if (off < 0 || !pskb_may_pull(skb, off + sizeof(*iph)))
		return false;
	iph = (const struct iphdr *)(skb->data + off);
	if (iph->protocol != IPPROTO_TCP ||
	    !pskb_may_pull(skb, off + iph->ihl * 4 + sizeof(*th)))
		return false;
	iph = (const struct iphdr *)(skb->data + off);
	th = (const struct tcphdr *)((const u8 *)iph + iph->ihl * 4);

	for (i = 0; i < 4; i++) {
		struct mtk_lro_flow *f = &eth->lro_flow[i];

		if (f->paused && f->hold_set) {
			if (f->h_sip != iph->saddr || f->h_dip != iph->daddr ||
			    f->h_sport != th->source || f->h_dport != th->dest)
				continue;
		} else if (eth->lro_engine_on ||
			   (!f->armed && !f->paused && !f->draining) ||
			   f->sip != iph->saddr || f->dip != iph->daddr ||
			   f->sport != th->source || f->dport != th->dest) {
			continue;
		}
		if (f->draining) {
			eth->lro_split++;
		} else if (f->auto_sel && (th->fin || th->rst || th->syn)) {
			spin_lock_bh(&eth->lro_lock);
			if (f->auto_sel)
				__mtk_lro_flow_retire(eth, i + 1);
			spin_unlock_bh(&eth->lro_lock);
		} else if (f->armed) {
			eth->lro_split++;
			WRITE_ONCE(f->last, jiffies);
			/* the order needs it on the ring paired with i */
			if (mtk_lro_pair(eth, i) >= 0 &&
			    ring_no != mtk_lro_pair(eth, i))
				eth->lro_split_other++;
			/* a rule's flow is tagged (a VLAN, or a DSA conduit
			 * with an 802.1Q tagger): give the ring its VLAN IDs
			 * so that it can match the frames
			 */
			if (nvid != f->nvid ||
			    memcmp(vid, f->vid, nvid * sizeof(vid[0]))) {
				spin_lock_bh(&eth->lro_lock);
				if (f->armed) {
					memcpy(f->vid, vid, sizeof(f->vid));
					f->nvid = nvid;
					__mtk_lro_flow_disarm(eth, i + 1);
					__mtk_lro_flow_arm(eth, i + 1);
				}
				spin_unlock_bh(&eth->lro_lock);
			}
		} else if (!f->hold_set) {
			mtk_lro_flow_arm(eth, i + 1);
		} else {
			u32 seq = ntohl(th->seq), end;

			if (!pskb_may_pull(skb, off + iph->ihl * 4 +
					   th->doff * 4))
				return false;
			iph = (const struct iphdr *)(skb->data + off);
			th = (const struct tcphdr *)((const u8 *)iph +
						     iph->ihl * 4);
			end = seq + ntohs(iph->tot_len) - iph->ihl * 4 -
			      th->doff * 4;
			if (!before(f->hold, seq) && before(f->hold, end))
				mtk_lro_flow_arm(eth, i + 1);
		}
		if ((!f->armed && !f->draining) ||
		    ring_no != mtk_lro_pair(eth, i) ||
		    ntohs(iph->tot_len) < iph->ihl * 4 + th->doff * 4)
			return false;
		/* The flow is delivered up to deliv_end, from both rings. A
		 * segment that starts there has nothing missing before it;
		 * one that starts after it has the bytes in between still on
		 * the LRO ring (or lost on the way). Before the first
		 * delivery nothing is known and the ring decides.
		 */
		*seq = ntohl(th->seq);
		*end = *seq + ntohs(iph->tot_len) - iph->ihl * 4 - th->doff * 4;
		*lro = i;
		return (!READ_ONCE(f->deliv_valid) ||
			after(*seq, READ_ONCE(f->deliv_end))) &&
		       !(f->catch_off &&
			 READ_ONCE(f->deliv_end) == f->catch_end);
	}
	return false;
}

/* LRO ring idx (0..3) delivered a superframe: the sequence number after it */
static void mtk_lro_rcv_mark(struct mtk_eth *eth, int idx,
			     struct sk_buff *skb)
{
	struct mtk_lro_flow *f = &eth->lro_flow[idx];
	const struct tcphdr *th;
	const struct iphdr *iph;
	unsigned int hl;
	int off;

	off = mtk_lro_l3(skb, NULL, NULL);
	if (idx < 0 || idx >= 4 || off < 0 ||
	    !pskb_may_pull(skb, off + sizeof(*iph)))
		return;
	iph = (const struct iphdr *)(skb->data + off);
	if (iph->protocol != IPPROTO_TCP || iph->ihl < 5 ||
	    !pskb_may_pull(skb, off + iph->ihl * 4 + sizeof(*th)))
		return;
	iph = (const struct iphdr *)(skb->data + off);
	th = (const struct tcphdr *)((const u8 *)iph + iph->ihl * 4);
	hl = iph->ihl * 4 + th->doff * 4;
	if (ntohs(iph->tot_len) < hl)
		return;
	WRITE_ONCE(f->rcv_end, ntohl(th->seq) + ntohs(iph->tot_len) - hl);
	WRITE_ONCE(f->rcv_valid, true);
	mtk_lro_deliv_mark(eth, idx, ntohl(th->seq), f->rcv_end, true);
}

/* A segment or superframe [seq, end) of the flow of LRO ring idx goes up:
 * count it when bytes before it have not (out of order), and move the
 * flow's delivered position. Called by the NAPI that polls both rings.
 */
static void mtk_lro_deliv_mark(struct mtk_eth *eth, int idx, u32 seq,
			       u32 end, bool lro_ring)
{
	struct mtk_lro_flow *f = &eth->lro_flow[idx];

	if (f->deliv_valid && after(seq, f->deliv_end)) {
		if (lro_ring)
			eth->lro_ooo_lro++;
		else
			eth->lro_ooo_split++;
		/* dynamic debug: one line per frame that went up out of
		 * order, with what let it through (why: 1 mtk_lro_catch_up,
		 * 2 flow not on the ring or position unknown, 3 descriptor
		 * not readable, 4 in order when read (peek), 5 held too
		 * long)
		 */
		dev_dbg(eth->dev,
			"lro ring %d out of order: %s seq %u end %u delivered %u, why %u peek %u, gap %u at %u\n",
			idx + 4, lro_ring ? "superframe" : "segment", seq, end,
			f->deliv_end, lro_ring ? f->why : 0, f->peek,
			f->gap_valid, f->gap_end);
	}
	if (!f->deliv_valid || after(end, f->deliv_end))
		WRITE_ONCE(f->deliv_end, end);
	WRITE_ONCE(f->deliv_valid, true);
}

static int mtk_hwlro_get_ip_cnt(struct mtk_mac *mac)
{
	int cnt = 0;
	int i;

	for (i = 0; i < MTK_MAX_LRO_IP_CNT; i++) {
		if (mac->hwlro_ip[i])
			cnt++;
	}

	return cnt;
}

static int mtk_hwlro_add_ipaddr_idx(struct net_device *dev, u32 ip4dst)
{
	struct mtk_mac *mac = netdev_priv(dev);
	const struct mtk_reg_map *reg_map;
	struct mtk_eth *eth = mac->hw;
	u32 reg_val;
	int i;

	reg_map = eth->soc->reg_map;

	/* check for duplicate IP address in the current DIP list */
	for (i = 1; i <= MTK_HW_LRO_DIP_NUM(eth); i++) {
		reg_val = mtk_r32(eth, MTK_LRO_DIP_DW0_CFG(reg_map, i));
		if (reg_val == ip4dst)
			break;
	}

	if (i < MTK_HW_LRO_DIP_NUM(eth) + 1) {
		netdev_warn(dev, "Duplicate IP address at DIP(%d)!\n", i);
		return -EEXIST;
	}

	/* find out available DIP index */
	for (i = 1; i <= MTK_HW_LRO_DIP_NUM(eth); i++) {
		reg_val = mtk_r32(eth, MTK_LRO_DIP_DW0_CFG(reg_map, i));
		if (reg_val == 0UL)
			break;
	}

	if (i >= MTK_HW_LRO_DIP_NUM(eth) + 1) {
		netdev_warn(dev, "DIP index is currently out of resource!\n");
		return -EBUSY;
	}

	return i;
}

static int __mtk_hwlro_get_ipaddr_idx(struct net_device *dev, u32 ip4dst)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	u32 reg_val;
	int i;

	/* find out DIP index that matches the given IP address */
	for (i = 1; i <= MTK_HW_LRO_DIP_NUM(eth); i++) {
		reg_val = mtk_r32(eth, MTK_LRO_DIP_DW0_CFG(eth->soc->reg_map, i));
		if (reg_val == ip4dst)
			return i;
	}

	return -ENOENT;
}

#define MTK_PRIV_FLAG_HWLRO	BIT(0)
#define MTK_PRIV_FLAG_LRO_AUTO	BIT(1)
#define MTK_PRIV_FLAG_LRO_ENGINE	BIT(2)

static const char mtk_priv_flags_strings[][ETH_GSTRING_LEN] = {
	"hw-lro",
	"lro-auto",
	"lro-engine",
};

/* Whether this mac's programmed LRO destination rules should be live in
 * hardware: either the stack level NETIF_F_LRO is enabled, or the hw-lro
 * private flag holds them on independently of the stack.
 */
static bool mtk_hwlro_active(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);

	return (dev->features & NETIF_F_LRO) || mac->hwlro_force;
}

static int mtk_hwlro_add_ipaddr(struct net_device *dev,
				struct ethtool_rxnfc *cmd)
{
	struct ethtool_rx_flow_spec *fsp =
		(struct ethtool_rx_flow_spec *)&cmd->fs;
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	int hwlro_idx, old_idx, i;
	u32 ip4dst, old;

	if (mtk_is_netsys_v3_or_greater(eth))
		return mtk_lro_flow_add(dev, fsp);

	if ((fsp->flow_type != TCP_V4_FLOW) ||
	    (!fsp->h_u.tcp_ip4_spec.ip4dst) ||
	    (fsp->location > 1))
		return -EINVAL;

	ip4dst = ntohl(fsp->h_u.tcp_ip4_spec.ip4dst);
	old = mac->hwlro_ip[fsp->location];
	if (old == ip4dst)
		return 0;

	/* the DIP registers only show armed rules; inert ones are here */
	for (i = 0; i < MTK_MAX_LRO_IP_CNT; i++) {
		if (i != fsp->location && mac->hwlro_ip[i] == ip4dst)
			return -EEXIST;
	}

	/* a rule being replaced gives its slot back first */
	old_idx = old ? __mtk_hwlro_get_ipaddr_idx(dev, old) : -ENOENT;
	if (old_idx >= 0)
		mtk_hwlro_inval_ipaddr(eth, old_idx);

	hwlro_idx = mtk_hwlro_add_ipaddr_idx(dev, ip4dst);
	if (hwlro_idx < 0) {
		if (old_idx >= 0)
			mtk_hwlro_val_ipaddr(eth, old_idx, old);
		return hwlro_idx;
	}

	mac->hwlro_ip[fsp->location] = ip4dst;
	mac->hwlro_ip_cnt = mtk_hwlro_get_ip_cnt(mac);

	if (mtk_hwlro_active(dev))
		mtk_hwlro_val_ipaddr(eth, hwlro_idx, ip4dst);

	return 0;
}

static int mtk_hwlro_del_ipaddr(struct net_device *dev,
				struct ethtool_rxnfc *cmd)
{
	struct ethtool_rx_flow_spec *fsp =
		(struct ethtool_rx_flow_spec *)&cmd->fs;
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	int hwlro_idx;
	u32 ip4dst;

	if (mtk_is_netsys_v3_or_greater(eth))
		return mtk_lro_flow_del(dev, fsp);

	if (fsp->location > 1)
		return -EINVAL;

	ip4dst = mac->hwlro_ip[fsp->location];
	if (!ip4dst)
		return -ENOENT;

	/* an inert rule holds no slot */
	hwlro_idx = __mtk_hwlro_get_ipaddr_idx(dev, ip4dst);

	mac->hwlro_ip[fsp->location] = 0;
	mac->hwlro_ip_cnt = mtk_hwlro_get_ip_cnt(mac);

	if (hwlro_idx >= 0)
		mtk_hwlro_inval_ipaddr(eth, hwlro_idx);

	return 0;
}

static void mtk_hwlro_netdev_enable(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	int i, hwlro_idx;

	if (mtk_is_netsys_v3_or_greater(eth)) {
		mtk_lro_flows_set(dev, true);
		return;
	}

	for (i = 0; i < MTK_MAX_LRO_IP_CNT; i++) {
		if (mac->hwlro_ip[i] == 0)
			continue;

		/* the address is only already in a DIP slot if the rule was
		 * live when it was stored; a rule stored while LRO was off
		 * needs a slot allocated for it now
		 */
		hwlro_idx = __mtk_hwlro_get_ipaddr_idx(dev, mac->hwlro_ip[i]);
		if (hwlro_idx < 0)
			hwlro_idx = mtk_hwlro_add_ipaddr_idx(dev, mac->hwlro_ip[i]);
		if (hwlro_idx < 0)
			continue;

		mtk_hwlro_val_ipaddr(eth, hwlro_idx, mac->hwlro_ip[i]);
	}
}

static void mtk_hwlro_netdev_disable(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	int i, hwlro_idx;

	if (mtk_is_netsys_v3_or_greater(eth)) {
		mtk_lro_flows_set(dev, false);
		return;
	}

	for (i = 0; i < MTK_MAX_LRO_IP_CNT; i++) {
		if (mac->hwlro_ip[i] == 0)
			continue;

		/* the rule stays stored and inert; only its slot goes back.
		 * A rule that was never armed holds no slot.
		 */
		hwlro_idx = __mtk_hwlro_get_ipaddr_idx(dev, mac->hwlro_ip[i]);
		if (hwlro_idx < 0)
			continue;

		mtk_hwlro_inval_ipaddr(eth, hwlro_idx);
	}
}

static int mtk_hwlro_get_fdir_entry(struct net_device *dev,
				    struct ethtool_rxnfc *cmd)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct ethtool_rx_flow_spec *fsp =
		(struct ethtool_rx_flow_spec *)&cmd->fs;

	if (mtk_is_netsys_v3_or_greater(mac->hw)) {
		const struct mtk_lro_flow *f;

		if (fsp->location >= MTK_HW_LRO_RING_NUM(mac->hw))
			return -EINVAL;
		f = &mac->hw->lro_flow[fsp->location];
		if (!f->used || f->mac != mac->id)
			return -ENOENT;
		memset(&fsp->h_u, 0, sizeof(fsp->h_u));
		memset(&fsp->m_u, 0, sizeof(fsp->m_u));
		fsp->flow_type = TCP_V4_FLOW;
		fsp->h_u.tcp_ip4_spec.ip4src = f->sip;
		fsp->h_u.tcp_ip4_spec.ip4dst = f->dip;
		fsp->h_u.tcp_ip4_spec.psrc = f->sport;
		fsp->h_u.tcp_ip4_spec.pdst = f->dport;
		fsp->m_u.tcp_ip4_spec.tos = 0xff;
		return 0;
	}

	if (fsp->location >= ARRAY_SIZE(mac->hwlro_ip))
		return -EINVAL;

	/* only tcp dst ipv4 is meaningful, others are meaningless */
	fsp->flow_type = TCP_V4_FLOW;
	fsp->h_u.tcp_ip4_spec.ip4dst = htonl(mac->hwlro_ip[fsp->location]);
	fsp->m_u.tcp_ip4_spec.ip4dst = 0;

	fsp->h_u.tcp_ip4_spec.ip4src = 0;
	fsp->m_u.tcp_ip4_spec.ip4src = htonl(~0U);
	fsp->h_u.tcp_ip4_spec.psrc = 0;
	fsp->m_u.tcp_ip4_spec.psrc = htons(~0);
	fsp->h_u.tcp_ip4_spec.pdst = 0;
	fsp->m_u.tcp_ip4_spec.pdst = htons(~0);
	fsp->h_u.tcp_ip4_spec.tos = 0;
	fsp->m_u.tcp_ip4_spec.tos = 0xff;

	return 0;
}

static int mtk_hwlro_get_fdir_all(struct net_device *dev,
				  struct ethtool_rxnfc *cmd,
				  u32 *rule_locs)
{
	struct mtk_mac *mac = netdev_priv(dev);
	int i, cnt = 0;

	if (mtk_is_netsys_v3_or_greater(mac->hw)) {
		for (i = 0; i < MTK_HW_LRO_RING_NUM(mac->hw); i++) {
			if (!mac->hw->lro_flow[i].used ||
			    mac->hw->lro_flow[i].mac != mac->id)
				continue;
			if (cnt >= cmd->rule_cnt)
				return -EMSGSIZE;
			rule_locs[cnt++] = i;
		}
		cmd->rule_cnt = cnt;
		return 0;
	}

	for (i = 0; i < MTK_MAX_LRO_IP_CNT; i++) {
		if (mac->hwlro_ip[i]) {
			if (cnt >= cmd->rule_cnt)
				return -EMSGSIZE;
			rule_locs[cnt++] = i;
		}
	}

	cmd->rule_cnt = cnt;

	return 0;
}

static u32 mtk_rss_indr_table(struct mtk_rss_params *rss_params, int index)
{
	u32 val = 0;
	int i;

	for (i = 16 * index; i < 16 * index + 16; i++)
		val |= (rss_params->indirection_table[i] << (2 * (i % 16)));

	return val;
}

static void mtk_rss_params_init(struct mtk_eth *eth)
{
	struct mtk_rss_params *rss_params = &eth->rss_params;
	int i;

	netdev_rss_key_fill(rss_params->hash_key, MTK_RSS_HASH_KEYSIZE);

	for (i = 0; i < MTK_RSS_MAX_INDIRECTION_TABLE; i++)
		rss_params->indirection_table[i] =
			ethtool_rxfh_indir_default(i, eth->soc->rss_num);
}

/* RSS_CFG_REQ pauses the hash engine after the current packet; the manual
 * requires waiting for RSS_CFG_RDY before any other RSS register is
 * changed, RSS_EN included. *cfg gets the configuration word with the
 * request set.
 */
static int mtk_rss_pause(struct mtk_eth *eth, u32 *cfg)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	u32 val;
	int err;

	*cfg = mtk_r32(eth, reg_map->pdma.rss_glo_cfg) | MTK_RSS_CFG_REQ;
	mtk_w32(eth, *cfg, reg_map->pdma.rss_glo_cfg);
	err = read_poll_timeout(mtk_r32, val, val & MTK_RSS_CFG_RDY, 1,
				1000, false, eth, reg_map->pdma.rss_glo_cfg);
	if (err)
		dev_warn(eth->dev, "RSS did not accept the pause request\n");

	return err;
}

/* The hash key registers hold the key as one 320-bit number: DW9 has bits
 * 319:288, i.e. the first four key bytes with byte 0 most significant, and
 * DW0 the last four (the reset values are the standard Toeplitz key in this
 * order).
 */
static void mtk_rss_write_key(struct mtk_eth *eth)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	const u8 *key = (const u8 *)eth->rss_params.hash_key;
	int n = MTK_RSS_HASH_KEYSIZE / sizeof(u32);
	int i;

	for (i = 0; i < n; i++)
		mtk_w32(eth, get_unaligned_be32(key + 4 * i),
			MTK_RSS_HASH_KEY_DW(reg_map, n - 1 - i));
}

static int mtk_rss_init(struct mtk_eth *eth)
{
	const struct mtk_soc_data *soc = eth->soc;
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	struct mtk_rss_params *rss_params = &eth->rss_params;
	u32 val;
	int i;

	if (soc->rx.desc_size == sizeof(struct mtk_rx_dma)) {
		/* Set RSS rings to PSE modes */
		for (i = 1; i <= MTK_HW_LRO_RING_NUM(eth); i++) {
			val = mtk_r32(eth, MTK_LRO_CTRL_DW2_CFG(reg_map, i));
			val |= MTK_RING_PSE_MODE;
			mtk_w32(eth, val, MTK_LRO_CTRL_DW2_CFG(reg_map, i));
		}

		/* Enable non-lro multiple rx */
		val = mtk_r32(eth, reg_map->pdma.lro_ctrl_dw0);
		val |= MTK_NON_LRO_MULTI_EN;
		mtk_w32(eth, val, reg_map->pdma.lro_ctrl_dw0);

		/* Enable RSS dly int supoort */
		val |= MTK_LRO_DLY_INT_EN;
		mtk_w32(eth, val, reg_map->pdma.lro_ctrl_dw0);
	}

	/* Pause; the hash engine is still disabled here, so a timeout is
	 * only reported
	 */
	mtk_rss_pause(eth, &val);

	/* Hash Type */
	val |= MTK_RSS_IPV4_STATIC_HASH;
	val |= MTK_RSS_IPV6_STATIC_HASH;
	mtk_w32(eth, val, reg_map->pdma.rss_glo_cfg);

	/* Hash Key */
	mtk_rss_write_key(eth);

	/* Select the size of indirection table */
	for (i = 0; i < MTK_RSS_MAX_INDIRECTION_TABLE / 16; i++)
		mtk_w32(eth, mtk_rss_indr_table(rss_params, i),
			MTK_RSS_INDR_TABLE_DW(reg_map, i));

	/* Enable RSS */
	val |= MTK_RSS_EN;
	mtk_w32(eth, val, reg_map->pdma.rss_glo_cfg);

	/* Release pause */
	val &= ~(MTK_RSS_CFG_REQ);
	mtk_w32(eth, val, reg_map->pdma.rss_glo_cfg);

	/* Set perRSS GRP INT */
	mtk_m32(eth, MTK_RX_DONE_INT(eth, MTK_RSS_RING(1)),
		MTK_RX_DONE_INT(eth, MTK_RSS_RING(1)), reg_map->pdma.int_grp);
	mtk_m32(eth, MTK_RX_DONE_INT(eth, MTK_RSS_RING(2)),
		MTK_RX_DONE_INT(eth, MTK_RSS_RING(2)), reg_map->pdma.int_grp + 0x4);
	mtk_m32(eth, MTK_RX_DONE_INT(eth, MTK_RSS_RING(3)),
		MTK_RX_DONE_INT(eth, MTK_RSS_RING(3)), reg_map->pdma.int_grp3);

	return 0;
}

static void mtk_rss_uninit(struct mtk_eth *eth)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	u32 val;

	/* Pause; on a timeout disable it anyway, as before */
	mtk_rss_pause(eth, &val);

	/* Disable RSS */
	val &= ~(MTK_RSS_EN);
	mtk_w32(eth, val, reg_map->pdma.rss_glo_cfg);

	/* Release pause */
	val &= ~(MTK_RSS_CFG_REQ);
	mtk_w32(eth, val, reg_map->pdma.rss_glo_cfg);
}

static netdev_features_t mtk_fix_features(struct net_device *dev,
					  netdev_features_t features)
{
	if ((features & NETIF_F_IP_CSUM) &&
	    mtk_dsa_tag_hides_l3_hdr(dev))
		features &= ~NETIF_F_IP_CSUM;

	if ((features & NETIF_F_IPV6_CSUM) &&
	    mtk_dsa_tag_hides_l3_hdr(dev))
		features &= ~NETIF_F_IPV6_CSUM;

	return features;
}

static int mtk_set_features(struct net_device *dev, netdev_features_t features)
{
	netdev_features_t diff = dev->features ^ features;
	struct mtk_mac *mac = netdev_priv(dev);

	if ((diff & NETIF_F_LRO) && !mac->hwlro_force) {
		if (features & NETIF_F_LRO)
			mtk_hwlro_netdev_enable(dev);
		else
			mtk_hwlro_netdev_disable(dev);
	}

	return 0;
}

/* wait for DMA to finish whatever it is doing before we start using it again */
static int mtk_dma_busy_wait(struct mtk_eth *eth)
{
	unsigned int reg;
	int ret;
	u32 val;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA))
		reg = eth->soc->reg_map->qdma.glo_cfg;
	else
		reg = eth->soc->reg_map->pdma.glo_cfg;

	ret = readx_poll_timeout_atomic(__raw_readl, eth->base + reg, val,
					!(val & (MTK_RX_DMA_BUSY | MTK_TX_DMA_BUSY)),
					5, MTK_DMA_BUSY_TIMEOUT_US);
	if (ret)
		dev_err(eth->dev, "DMA init timeout\n");

	return ret;
}

static int mtk_max_gmac_mtu(struct mtk_eth *eth)
{
	int i, max_mtu = ETH_DATA_LEN;

	for (i = 0; i < ARRAY_SIZE(eth->netdev); i++)
		if (eth->netdev[i] && eth->netdev[i]->mtu > max_mtu)
			max_mtu = eth->netdev[i]->mtu;

	return max_mtu;
}

/* The rx rings are shared by every MAC, so their buffers are sized for the
 * largest MTU configured on any of them: MTK_MAX_RX_LENGTH when that fits,
 * otherwise the next multiple of MTK_MAX_RX_LENGTH_UNIT, which is the
 * granularity of the GMAC jumbo length field.
 */
static u32 mtk_rx_buf_len(struct mtk_eth *eth)
{
	int length = mtk_max_gmac_mtu(eth) + MTK_RX_ETH_HLEN;

	if (length <= MTK_MAX_RX_LENGTH)
		return MTK_MAX_RX_LENGTH;

	return DIV_ROUND_UP(length, MTK_MAX_RX_LENGTH_UNIT) *
	       MTK_MAX_RX_LENGTH_UNIT;
}

static int mtk_dma_init(struct mtk_eth *eth)
{
	int err;
	u32 i;

	if (mtk_dma_busy_wait(eth))
		return -EBUSY;

	/* Derived here, at ring allocation, so that eth->rx_buf_len always
	 * describes the buffers the rings actually hold and mtk_mac_config()
	 * never lets a MAC accept a frame the rings cannot take.
	 */
	eth->rx_buf_len = mtk_rx_buf_len(eth);

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA)) {
		/* QDMA needs scratch memory for internal reordering of the
		 * descriptors
		 */
		err = mtk_init_fq_dma(eth);
		if (err)
			return err;
	}

	err = mtk_tx_alloc(eth);
	if (err)
		return err;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA)) {
		err = mtk_rx_alloc(eth, 0, MTK_RX_FLAGS_QDMA);
		if (err)
			return err;
	}

	err = mtk_rx_alloc(eth, 0, MTK_RX_FLAGS_NORMAL);
	if (err)
		return err;

	if (eth->hwlro) {
		for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++) {
			err = mtk_rx_alloc(eth, MTK_HW_LRO_RING(eth, i), MTK_RX_FLAGS_HWLRO);
			if (err)
				return err;
		}
		err = mtk_hwlro_rx_init(eth);
		if (err)
			return err;
	}

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSS)) {
		for (i = 1; i < MTK_RX_RSS_NUM(eth); i++) {
			err = mtk_rx_alloc(eth, MTK_RSS_RING(i), MTK_RX_FLAGS_NORMAL);
			if (err)
				return err;
		}
		err = mtk_rss_init(eth);
		if (err)
			return err;
	}

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA)) {
		/* Enable random early drop and set drop threshold
		 * automatically
		 */
		mtk_w32(eth, FC_THRES_DROP_MODE | FC_THRES_DROP_EN |
			FC_THRES_MIN, eth->soc->reg_map->qdma.fc_th);
		mtk_w32(eth, 0x0, eth->soc->reg_map->qdma.hred);
	}

	return 0;
}

static void mtk_dma_free(struct mtk_eth *eth)
{
	const struct mtk_soc_data *soc = eth->soc;
	int i, j, txqs = 1;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA))
		txqs = mtk_cpu_queues(eth);

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i])
			continue;

		for (j = 0; j < txqs; j++)
			netdev_tx_reset_subqueue(eth->netdev[i], j);
	}

	if (eth->scratch_ring) {
		mtk_dma_ring_free(eth, TX_DESC_OFS(eth, soc->tx.fq_dma_size),
				  eth->scratch_ring, eth->phy_scratch_ring,
				  true);
		eth->scratch_ring = NULL;
		eth->phy_scratch_ring = 0;
	}

	mtk_tx_clean(eth);
	mtk_rx_clean(eth, &eth->rx_ring[0], true);
	mtk_rx_clean(eth, &eth->rx_ring_qdma, false);

	if (eth->hwlro) {
		mtk_hwlro_rx_uninit(eth);
		for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++)
			mtk_rx_clean(eth, &eth->rx_ring[MTK_HW_LRO_RING(eth, i)], false);
	}

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSS)) {
		mtk_rss_uninit(eth);
		for (i = 1; i < MTK_RX_RSS_NUM(eth); i++)
			mtk_rx_clean(eth, &eth->rx_ring[MTK_RSS_RING(i)], true);
	}

	for (i = 0; i < DIV_ROUND_UP(soc->tx.fq_dma_size, MTK_FQ_DMA_LENGTH); i++) {
		kfree(eth->scratch_head[i]);
		eth->scratch_head[i] = NULL;
	}
}

static bool mtk_hw_reset_check(struct mtk_eth *eth)
{
	u32 val = mtk_r32(eth, MTK_FE_INT_STATUS);

	return (val & MTK_FE_INT_FQ_EMPTY) || (val & MTK_FE_INT_RFIFO_UF) ||
	       (val & MTK_FE_INT_RFIFO_OV) || (val & MTK_FE_INT_TSO_FAIL) ||
	       (val & MTK_FE_INT_TSO_ALIGN) || (val & MTK_FE_INT_TSO_ILLEGAL);
}

static void mtk_tx_timeout(struct net_device *dev, unsigned int txqueue)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;

	if (test_bit(MTK_RESETTING, &eth->state))
		return;

	if (!mtk_hw_reset_check(eth))
		return;

	eth->netdev[mac->id]->stats.tx_errors++;
	netif_err(eth, tx_err, dev, "transmit timed out\n");

	if (atomic_read(&eth->reset.force))
		schedule_work(&eth->pending_work);
}

static int mtk_get_irqs_fe(struct platform_device *pdev, struct mtk_eth *eth)
{
	int i;

	/* future SoCs beginning with MT7988 should use named IRQs in dts */
	eth->irq_fe[MTK_FE_IRQ_TX] = platform_get_irq_byname_optional(pdev, "fe1");
	eth->irq_fe[MTK_FE_IRQ_RX] = platform_get_irq_byname_optional(pdev, "fe2");
	if (eth->irq_fe[MTK_FE_IRQ_TX] >= 0 && eth->irq_fe[MTK_FE_IRQ_RX] >= 0)
		return 0;

	/* only use legacy mode if platform_get_irq_byname_optional returned -ENXIO */
	if (eth->irq_fe[MTK_FE_IRQ_TX] != -ENXIO)
		return dev_err_probe(&pdev->dev, eth->irq_fe[MTK_FE_IRQ_TX],
				     "Error requesting FE TX IRQ\n");

	if (eth->irq_fe[MTK_FE_IRQ_RX] != -ENXIO)
		return dev_err_probe(&pdev->dev, eth->irq_fe[MTK_FE_IRQ_RX],
				     "Error requesting FE RX IRQ\n");

	if (!MTK_HAS_CAPS(eth->soc->caps, MTK_SHARED_INT))
		dev_warn(&pdev->dev, "legacy DT: missing interrupt-names.");

	/* legacy way:
	 * On MTK_SHARED_INT SoCs (MT7621 + MT7628) the first IRQ is taken
	 * from devicetree and used for both RX and TX - it is shared.
	 * On SoCs with non-shared IRQs the first entry is not used,
	 * the second is for TX, and the third is for RX.
	 */
	for (i = 0; i < MTK_FE_IRQ_NUM; i++) {
		if (MTK_HAS_CAPS(eth->soc->caps, MTK_SHARED_INT)) {
			if (i == MTK_FE_IRQ_SHARED)
				eth->irq_fe[MTK_FE_IRQ_SHARED] = platform_get_irq(pdev, i);
			else
				eth->irq_fe[i] = eth->irq_fe[MTK_FE_IRQ_SHARED];
		} else {
			eth->irq_fe[i] = platform_get_irq(pdev, i + 1);
		}

		if (eth->irq_fe[i] < 0) {
			dev_err(&pdev->dev, "no IRQ%d resource found\n", i);
			return -ENXIO;
		}
	}

	return 0;
}

static int mtk_get_irqs_pdma(struct platform_device *pdev, struct mtk_eth *eth)
{
	char rxring[] = "pdma0";
	int i;

	for (i = 0; i < MTK_PDMA_IRQ_NUM; i++) {
		rxring[4] = '0' + i;
		eth->irq_pdma[i] = platform_get_irq_byname(pdev, rxring);
		if (eth->irq_pdma[i] < 0)
			return eth->irq_pdma[i];
	}

	return 0;
}

static irqreturn_t mtk_handle_irq_rx(int irq, void *priv)
{
	struct mtk_napi *rx_napi = priv;
	struct mtk_eth *eth = rx_napi->eth;
	struct mtk_rx_ring *ring = rx_napi->rx_ring;
	u32 lro_set = READ_ONCE(rx_napi->lro_set);
	u32 done_int = MTK_RX_DONE_INT(eth, ring->ring_no), pending;
	int k;

	/* the LRO rings paired with this ring interrupt on its line
	 * (mtk_lro_pair_set)
	 */
	for (k = 0; lro_set && k < MTK_HW_LRO_RING_NUM(eth); k++)
		if (lro_set & BIT(k))
			done_int |= MTK_RX_DONE_INT(eth,
						    MTK_HW_LRO_RING(eth, k));

	WRITE_ONCE(rx_napi->rx_events, rx_napi->rx_events + 1);
	pending = mtk_r32(eth, eth->soc->reg_map->pdma.irq_status) &
		  mtk_r32(eth, eth->soc->reg_map->pdma.irq_mask) & done_int;
	if (unlikely(!pending))
		return IRQ_NONE;

	/* Mask what fired even when the NAPI is scheduled already: with
	 * paired LRO rings several sources schedule one NAPI, and one that
	 * comes second would else stay unmasked and fire without end. The
	 * NAPI unmasks them all when it completes; napi_schedule marks a
	 * scheduled NAPI to poll again, so no interrupt is lost.
	 */
	mtk_rx_irq_disable(eth, pending);
	napi_schedule(&rx_napi->napi);

	return IRQ_HANDLED;
}

static irqreturn_t mtk_handle_irq_tx(int irq, void *_eth)
{
	struct mtk_eth *eth = _eth;

	eth->tx_events++;
	if (likely(napi_schedule_prep(&eth->tx_napi))) {
		mtk_tx_irq_disable(eth, MTK_TX_DONE_INT);
		__napi_schedule(&eth->tx_napi);
	}

	return IRQ_HANDLED;
}

static irqreturn_t mtk_handle_irq(int irq, void *_eth)
{
	struct mtk_eth *eth = _eth;
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;

	if (mtk_r32(eth, reg_map->pdma.irq_mask) &
	    MTK_RX_DONE_INT(eth, 0)) {
		if (mtk_r32(eth, reg_map->pdma.irq_status) &
		    MTK_RX_DONE_INT(eth, 0))
			mtk_handle_irq_rx(irq, &eth->rx_napi[0]);
	}
	if (mtk_r32(eth, reg_map->tx_irq_mask) & MTK_TX_DONE_INT) {
		if (mtk_r32(eth, reg_map->tx_irq_status) & MTK_TX_DONE_INT)
			mtk_handle_irq_tx(irq, _eth);
	}

	return IRQ_HANDLED;
}

#ifdef CONFIG_NET_POLL_CONTROLLER
static void mtk_poll_controller(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;

	mtk_tx_irq_disable(eth, MTK_TX_DONE_INT);
	mtk_rx_irq_disable(eth, MTK_RX_DONE_INT(eth, 0));
	mtk_handle_irq_rx(eth->irq_fe[MTK_FE_IRQ_RX], &eth->rx_napi[0]);
	mtk_tx_irq_enable(eth, MTK_TX_DONE_INT);
	mtk_rx_irq_enable(eth, MTK_RX_DONE_INT(eth, 0));
}
#endif

static int mtk_start_dma(struct mtk_eth *eth)
{
	u32 val, rx_2b_offset = (NET_IP_ALIGN == 2) ? MTK_RX_2B_OFFSET : 0;
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	int err;

	err = mtk_dma_init(eth);
	if (err) {
		mtk_dma_free(eth);
		return err;
	}

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA)) {
		val = mtk_r32(eth, reg_map->qdma.glo_cfg);
		val |= MTK_TX_DMA_EN | MTK_RX_DMA_EN |
		       MTK_TX_BT_32DWORDS | MTK_NDP_CO_PRO |
		       MTK_RX_2B_OFFSET | MTK_TX_WB_DDONE;

		if (mtk_is_netsys_v2_or_greater(eth)) {
			val &= ~MTK_RESV_BUF_MASK;
			val |= MTK_MUTLI_CNT | MTK_RESV_BUF |
			       MTK_WCOMP_EN | MTK_DMAD_WR_WDONE |
			       MTK_CHK_DDONE_EN;
		} else {
			val |= MTK_RX_BT_32DWORDS;
		}
		mtk_w32(eth, val, reg_map->qdma.glo_cfg);

		val = mtk_r32(eth, reg_map->pdma.glo_cfg);
		val |= MTK_RX_DMA_EN | rx_2b_offset;
		if (mtk_is_netsys_v3_or_greater(eth))
			/* ADMA: the burst size, the AXI outstanding and the
			 * DDONE check are on from reset; let the descriptor
			 * update wait until the packet write has completed,
			 * except while an LRO flow is armed (mtk_lro_wcomp).
			 */
			val |= MTK_ADMA_DEC_WCOMP |
			       (eth->lro_armed || eth->lro_paused ?
				0 : MTK_ADMA_PKT_WCOMP);
		else
			val |= MTK_RX_BT_32DWORDS | MTK_MULTI_EN;
		mtk_w32(eth, val, reg_map->pdma.glo_cfg);
	} else {
		mtk_w32(eth, MTK_TX_WB_DDONE | MTK_TX_DMA_EN | MTK_RX_DMA_EN |
			MTK_MULTI_EN | MTK_PDMA_SIZE_8DWORDS,
			reg_map->pdma.glo_cfg);
	}

	if (eth->hwlro && mtk_is_netsys_v3_or_greater(eth)) {
		val = mtk_r32(eth, reg_map->pdma.glo_cfg);
		mtk_w32(eth, val | MTK_RX_DMA_LRO_EN, reg_map->pdma.glo_cfg);
	}

	return 0;
}

static void mtk_gdm_config(struct mtk_eth *eth, u32 id, u32 config)
{
	u32 val;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628))
		return;

	val = mtk_r32(eth, MTK_GDMA_FWD_CFG(id));

	/* default setup the forward port to send frame to PDMA */
	val &= ~0xffff;

	/* Enable RX checksum */
	val |= MTK_GDMA_ICS_EN | MTK_GDMA_TCS_EN | MTK_GDMA_UCS_EN;

	val |= config;

	if (eth->netdev[id] && mtk_uses_dsa(eth->netdev[id]))
		val |= MTK_GDMA_SPECIAL_TAG;

	mtk_w32(eth, val, MTK_GDMA_FWD_CFG(id));
}


static int mtk_device_event(struct notifier_block *n, unsigned long event, void *ptr)
{
	struct mtk_mac *mac = container_of(n, struct mtk_mac, device_notifier);
	struct mtk_eth *eth = mac->hw;
	struct net_device *dev = netdev_notifier_info_to_dev(ptr);
	struct ethtool_link_ksettings s;
	struct net_device *ldev;
	struct list_head *iter;
	struct dsa_port *dp;
	int q;

	if (event != NETDEV_CHANGE)
		return NOTIFY_DONE;

	netdev_for_each_lower_dev(dev, ldev, iter) {
		if (netdev_priv(ldev) == mac)
			goto found;
	}

	return NOTIFY_DONE;

found:
	if (!dsa_user_dev_check(dev))
		return NOTIFY_DONE;

	if (__ethtool_get_link_ksettings(dev, &s))
		return NOTIFY_DONE;

	if (s.base.speed == 0 || s.base.speed == ((__u32)-1))
		return NOTIFY_DONE;

	dp = dsa_port_from_netdev(dev);

	/* the port's own queue; none for ports past the last one */
	q = mtk_dsa_port_queue(eth, mac->id, dp->index);
	if (q < 0)
		return NOTIFY_DONE;

	if (mac->speed > 0 && mac->speed <= s.base.speed)
		s.base.speed = 0;

	mtk_set_queue_speed(eth, q, s.base.speed);

	return NOTIFY_DONE;
}

/* Bring up the DMA rings, the PPEs and the GDM forwarding shared by every
 * MAC.  Called with no user of the rings.
 */
static int mtk_rings_start(struct mtk_eth *eth)
{
	const struct mtk_soc_data *soc = eth->soc;
	int ppe_num = soc->ppe_num;
	struct mtk_mac *target_mac;
	u32 gdm_config;
	int i, err;

	err = mtk_start_dma(eth);
	if (err)
		return err;

	for (i = 0; i < ARRAY_SIZE(eth->ppe); i++)
		mtk_ppe_start(eth->ppe[i]);

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i])
			continue;

		target_mac = netdev_priv(eth->netdev[i]);
		if (!soc->offload_version) {
			target_mac->ppe_idx = 0;
			gdm_config = MTK_GDMA_TO_PDMA;
		} else if (ppe_num >= 3 && target_mac->id == 2) {
			target_mac->ppe_idx = 2;
			gdm_config = soc->reg_map->gdma_to_ppe[2];
		} else if (ppe_num >= 2 && target_mac->id == 1) {
			target_mac->ppe_idx = 1;
			gdm_config = soc->reg_map->gdma_to_ppe[1];
		} else {
			target_mac->ppe_idx = 0;
			gdm_config = soc->reg_map->gdma_to_ppe[0];
		}
		mtk_gdm_config(eth, target_mac->id, gdm_config);
	}

	napi_enable(&eth->tx_napi);
	napi_enable(&eth->rx_napi[0].napi);
	mtk_tx_irq_enable(eth, MTK_TX_DONE_INT);
	mtk_rx_irq_enable(eth, MTK_RX_DONE_INT(eth, 0));

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSS)) {
		for (i = 1; i < MTK_RX_RSS_NUM(eth); i++) {
			napi_enable(&eth->rx_napi[MTK_RSS_RING(i)].napi);
			mtk_rx_irq_enable(eth, MTK_RX_DONE_INT(eth, MTK_RSS_RING(i)));
		}
	}

	if (eth->hwlro) {
		for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++) {
			napi_enable(&eth->rx_napi[MTK_HW_LRO_RING(eth, i)].napi);
			mtk_rx_irq_enable(eth, MTK_RX_DONE_INT(eth,
							       MTK_HW_LRO_RING(eth, i)));
		}
	}

	return 0;
}

static int mtk_open(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	int i, err;

	err = phylink_of_phy_connect(mac->phylink, mac->of_node, 0);
	if (err) {
		netdev_err(dev, "%s: could not attach PHY: %d\n", __func__,
			   err);
		return err;
	}

	/* we run 2 netdevs on the same dma ring so we only bring it up once */
	if (!refcount_read(&eth->dma_refcnt)) {
		err = mtk_rings_start(eth);
		if (err) {
			phylink_disconnect_phy(mac->phylink);
			return err;
		}

		refcount_set(&eth->dma_refcnt, 1);
	} else {
		refcount_inc(&eth->dma_refcnt);
	}

	/* the hardware reset on the down/up cycle cleared MYIP_VLD for every
	 * ring; re-validate this mac's programmed destination rules if its
	 * LRO is meant to be live
	 */
	if (eth->hwlro && mtk_hwlro_active(dev))
		mtk_hwlro_netdev_enable(dev);

	phylink_start(mac->phylink);
	netif_tx_start_all_queues(dev);

	if (mtk_is_netsys_v2_or_greater(eth))
		return 0;

	if (mtk_uses_dsa(dev) && !eth->prog) {
		for (i = 0; i < ARRAY_SIZE(eth->dsa_meta); i++) {
			struct metadata_dst *md_dst = eth->dsa_meta[i];

			if (md_dst)
				continue;

			md_dst = metadata_dst_alloc(0, METADATA_HW_PORT_MUX,
						    GFP_KERNEL);
			if (!md_dst)
				return -ENOMEM;

			md_dst->u.port_info.port_id = i;
			eth->dsa_meta[i] = md_dst;
		}
	} else {
		/* Hardware DSA untagging and VLAN RX offloading need to be
		 * disabled if at least one MAC does not use DSA.
		 */
		u32 val = mtk_r32(eth, MTK_CDMP_IG_CTRL);

		val &= ~MTK_CDMP_STAG_EN;
		mtk_w32(eth, val, MTK_CDMP_IG_CTRL);

		mtk_w32(eth, 0, MTK_CDMP_EG_CTRL);
	}

	return 0;
}

static void mtk_stop_dma(struct mtk_eth *eth, u32 glo_cfg)
{
	u32 val;
	int i;

	/* stop the dma engine */
	spin_lock_bh(&eth->page_lock);
	val = mtk_r32(eth, glo_cfg);
	mtk_w32(eth, val & ~(MTK_TX_WB_DDONE | MTK_RX_DMA_EN | MTK_TX_DMA_EN),
		glo_cfg);
	spin_unlock_bh(&eth->page_lock);

	/* wait for dma stop */
	for (i = 0; i < 10; i++) {
		val = mtk_r32(eth, glo_cfg);
		if (val & (MTK_TX_DMA_BUSY | MTK_RX_DMA_BUSY)) {
			msleep(20);
			continue;
		}
		break;
	}
}

/* Tear down what mtk_rings_start() brought up.  Called by the last user of
 * the rings.
 */
static void mtk_rings_stop(struct mtk_eth *eth)
{
	int i;

	for (i = 0; i < MTK_MAX_DEVS; i++)
		mtk_gdm_config(eth, i, MTK_GDMA_DROP_ALL);

	mtk_tx_irq_disable(eth, MTK_TX_DONE_INT);
	mtk_rx_irq_disable(eth, MTK_RX_DONE_INT(eth, 0));
	napi_disable(&eth->tx_napi);
	napi_disable(&eth->rx_napi[0].napi);

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSS)) {
		for (i = 1; i < MTK_RX_RSS_NUM(eth); i++) {
			mtk_rx_irq_disable(eth, MTK_RX_DONE_INT(eth, MTK_RSS_RING(i)));
			napi_disable(&eth->rx_napi[MTK_RSS_RING(i)].napi);
		}
	}

	if (eth->hwlro) {
		for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++) {
			mtk_rx_irq_disable(eth, MTK_RX_DONE_INT(eth, MTK_HW_LRO_RING(eth, i)));
			napi_synchronize(&eth->rx_napi[MTK_HW_LRO_RING(eth, i)].napi);
			napi_disable(&eth->rx_napi[MTK_HW_LRO_RING(eth, i)].napi);
		}
	}

	/* a segment held for the next poll will not go up now */
	for (i = 0; i < MTK_RX_NAPI_NUM; i++) {
		if (eth->rx_napi[i].held_skb) {
			dev_kfree_skb_any(eth->rx_napi[i].held_skb);
			eth->rx_napi[i].held_skb = NULL;
		}
	}

	cancel_work_sync(&eth->rx_dim.work);
	cancel_work_sync(&eth->tx_dim.work);

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA))
		mtk_stop_dma(eth, eth->soc->reg_map->qdma.glo_cfg);
	mtk_stop_dma(eth, eth->soc->reg_map->pdma.glo_cfg);

	mtk_dma_free(eth);

	for (i = 0; i < ARRAY_SIZE(eth->ppe); i++)
		mtk_ppe_stop(eth->ppe[i]);
}

static int mtk_stop(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;

	phylink_stop(mac->phylink);

	netif_tx_disable(dev);

	phylink_disconnect_phy(mac->phylink);

	/* only shutdown DMA if this is the last user */
	if (!refcount_dec_and_test(&eth->dma_refcnt))
		return 0;

	mtk_rings_stop(eth);

	return 0;
}

static int mtk_xdp_setup(struct net_device *dev, struct bpf_prog *prog,
			 struct netlink_ext_ack *extack)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	struct bpf_prog *old_prog;
	bool need_update;

	if (eth->hwlro) {
		NL_SET_ERR_MSG_MOD(extack, "XDP not supported with HWLRO");
		return -EOPNOTSUPP;
	}

	if (dev->mtu > MTK_PP_MAX_BUF_SIZE) {
		NL_SET_ERR_MSG_MOD(extack, "MTU too large for XDP");
		return -EOPNOTSUPP;
	}

	need_update = !!eth->prog != !!prog;
	if (netif_running(dev) && need_update)
		mtk_stop(dev);

	old_prog = rcu_replace_pointer(eth->prog, prog, lockdep_rtnl_is_held());

	if (netif_running(dev) && need_update) {
		int err;

		err = mtk_open(dev);
		if (err) {
			rcu_assign_pointer(eth->prog, old_prog);

			return err;
		}
	}

	if (old_prog)
		bpf_prog_put(old_prog);

	return 0;
}

static int mtk_xdp(struct net_device *dev, struct netdev_bpf *xdp)
{
	switch (xdp->command) {
	case XDP_SETUP_PROG:
		return mtk_xdp_setup(dev, xdp->prog, xdp->extack);
	default:
		return -EINVAL;
	}
}

static void ethsys_reset(struct mtk_eth *eth, u32 reset_bits)
{
	regmap_update_bits(eth->ethsys, ETHSYS_RSTCTRL,
			   reset_bits,
			   reset_bits);

	usleep_range(1000, 1100);
	regmap_update_bits(eth->ethsys, ETHSYS_RSTCTRL,
			   reset_bits,
			   ~reset_bits);
	mdelay(10);
}

static void mtk_clk_disable(struct mtk_eth *eth)
{
	int clk;

	for (clk = MTK_CLK_MAX - 1; clk >= 0; clk--)
		clk_disable_unprepare(eth->clks[clk]);
}

static int mtk_clk_enable(struct mtk_eth *eth)
{
	int clk, ret;

	for (clk = 0; clk < MTK_CLK_MAX ; clk++) {
		ret = clk_prepare_enable(eth->clks[clk]);
		if (ret)
			goto err_disable_clks;
	}

	return 0;

err_disable_clks:
	while (--clk >= 0)
		clk_disable_unprepare(eth->clks[clk]);

	return ret;
}

static void mtk_dim_rx(struct work_struct *work)
{
	struct dim *dim = container_of(work, struct dim, work);
	struct mtk_eth *eth = container_of(dim, struct mtk_eth, rx_dim);
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	struct dim_cq_moder cur_profile;
	u32 val, cur;

	cur_profile = net_dim_get_rx_moderation(eth->rx_dim.mode,
						dim->profile_ix);
	spin_lock_bh(&eth->dim_lock);

	val = MTK_PDMA_DELAY_RX_EN;

	cur = min_t(u32, DIV_ROUND_UP(cur_profile.usec, 20), MTK_PDMA_DELAY_PTIME_MASK);
	val |= cur << MTK_PDMA_DELAY_RX_PTIME_SHIFT;

	cur = min_t(u32, cur_profile.pkts, MTK_PDMA_DELAY_PINT_MASK);
	val |= cur << MTK_PDMA_DELAY_RX_PINT_SHIFT;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA))
		mtk_m32(eth, MTK_PDMA_DELAY_TX_MASK,
			val << MTK_PDMA_DELAY_TX_PTIME_SHIFT, reg_map->qdma.delay_irq);

	if (eth->soc->rx.desc_size == sizeof(struct mtk_rx_dma)) {
		mtk_m32(eth, MTK_PDMA_DELAY_RX_MASK, val, reg_map->pdma.delay_irq);
		mtk_w32(eth, val, reg_map->pdma.lro_rx1_dly_int);
		mtk_w32(eth, val, reg_map->pdma.lro_rx1_dly_int + 0x4);
		mtk_w32(eth, val, reg_map->pdma.lro_rx1_dly_int + 0x8);
	} else {
		val = val | (val << MTK_PDMA_DELAY_RX_RING_SHIFT);
		mtk_w32(eth, val, reg_map->pdma.rx_delay_irq);
	}

	spin_unlock_bh(&eth->dim_lock);

	dim->state = DIM_START_MEASURE;
}

static void mtk_dim_tx(struct work_struct *work)
{
	struct dim *dim = container_of(work, struct dim, work);
	struct mtk_eth *eth = container_of(dim, struct mtk_eth, tx_dim);
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	struct dim_cq_moder cur_profile;
	u32 val, cur;

	cur_profile = net_dim_get_tx_moderation(eth->tx_dim.mode,
						dim->profile_ix);
	spin_lock_bh(&eth->dim_lock);

	val = MTK_PDMA_DELAY_TX_EN;

	cur = min_t(u32, DIV_ROUND_UP(cur_profile.usec, 20), MTK_PDMA_DELAY_PTIME_MASK);
	val |= cur << MTK_PDMA_DELAY_TX_PTIME_SHIFT;

	cur = min_t(u32, cur_profile.pkts, MTK_PDMA_DELAY_PINT_MASK);
	val |= cur << MTK_PDMA_DELAY_TX_PINT_SHIFT;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA))
		mtk_m32(eth, MTK_PDMA_DELAY_RX_MASK,
			val >> MTK_PDMA_DELAY_TX_PTIME_SHIFT, reg_map->qdma.delay_irq);

	if (eth->soc->rx.desc_size == sizeof(struct mtk_rx_dma)) {
		mtk_m32(eth, MTK_PDMA_DELAY_TX_MASK, val, reg_map->pdma.delay_irq);
	} else {
		mtk_w32(eth, val >> MTK_PDMA_DELAY_TX_PTIME_SHIFT,
			reg_map->pdma.tx_delay_irq);
	}

	spin_unlock_bh(&eth->dim_lock);

	dim->state = DIM_START_MEASURE;
}

static void mtk_hw_reset(struct mtk_eth *eth)
{
	u32 val;

	if (mtk_is_netsys_v2_or_greater(eth))
		regmap_write(eth->ethsys, ETHSYS_FE_RST_CHK_IDLE_EN, 0);

	if (mtk_is_netsys_v3_or_greater(eth)) {
		val = RSTCTRL_PPE0_V3;

		if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSTCTRL_PPE1))
			val |= RSTCTRL_PPE1_V3;

		if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSTCTRL_PPE2))
			val |= RSTCTRL_PPE2;

		val |= RSTCTRL_WDMA0 | RSTCTRL_WDMA1 | RSTCTRL_WDMA2;
	} else if (mtk_is_netsys_v2_or_greater(eth)) {
		val = RSTCTRL_PPE0_V2;

		if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSTCTRL_PPE1))
			val |= RSTCTRL_PPE1;
	} else {
		val = RSTCTRL_PPE0;
	}

	ethsys_reset(eth, RSTCTRL_ETH | RSTCTRL_FE | val);

	if (mtk_is_netsys_v3_or_greater(eth))
		regmap_write(eth->ethsys, ETHSYS_FE_RST_CHK_IDLE_EN,
			     0x6f8ff);
	else if (mtk_is_netsys_v2_or_greater(eth))
		regmap_write(eth->ethsys, ETHSYS_FE_RST_CHK_IDLE_EN,
			     0x3ffffff);
}

static u32 mtk_hw_reset_read(struct mtk_eth *eth)
{
	u32 val;

	regmap_read(eth->ethsys, ETHSYS_RSTCTRL, &val);
	return val;
}

static void mtk_hw_warm_reset(struct mtk_eth *eth)
{
	u32 rst_mask, val;

	regmap_update_bits(eth->ethsys, ETHSYS_RSTCTRL, RSTCTRL_FE,
			   RSTCTRL_FE);
	if (readx_poll_timeout_atomic(mtk_hw_reset_read, eth, val,
				      val & RSTCTRL_FE, 1, 1000)) {
		dev_err(eth->dev, "warm reset failed\n");
		mtk_hw_reset(eth);
		return;
	}

	if (mtk_is_netsys_v3_or_greater(eth)) {
		rst_mask = RSTCTRL_ETH | RSTCTRL_PPE0_V3;
		if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSTCTRL_PPE1))
			rst_mask |= RSTCTRL_PPE1_V3;
		if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSTCTRL_PPE2))
			rst_mask |= RSTCTRL_PPE2;

		rst_mask |= RSTCTRL_WDMA0 | RSTCTRL_WDMA1 | RSTCTRL_WDMA2;
	} else if (mtk_is_netsys_v2_or_greater(eth)) {
		rst_mask = RSTCTRL_ETH | RSTCTRL_PPE0_V2;
		if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSTCTRL_PPE1))
			rst_mask |= RSTCTRL_PPE1;
	} else {
		rst_mask = RSTCTRL_ETH | RSTCTRL_PPE0;
	}

	regmap_update_bits(eth->ethsys, ETHSYS_RSTCTRL, rst_mask, rst_mask);

	udelay(1);
	val = mtk_hw_reset_read(eth);
	if (!(val & rst_mask))
		dev_err(eth->dev, "warm reset stage0 failed %08x (%08x)\n",
			val, rst_mask);

	rst_mask |= RSTCTRL_FE;
	regmap_update_bits(eth->ethsys, ETHSYS_RSTCTRL, rst_mask, ~rst_mask);

	udelay(1);
	val = mtk_hw_reset_read(eth);
	if (val & rst_mask)
		dev_err(eth->dev, "warm reset stage1 failed %08x (%08x)\n",
			val, rst_mask);
}

/* Page count of one PSE output queue in a PSE_OQ_STA register: two
 * ports per register, 9-bit counts before NETSYS v3 and 12-bit counts
 * (bits 11:0 and 27:16) on it.
 */
static u32 mtk_pse_oq_mask(struct mtk_eth *eth, int half)
{
	u32 mask = mtk_is_netsys_v3_or_greater(eth) ? GENMASK(11, 0) :
						      GENMASK(8, 0);

	return half ? mask << 16 : mask;
}

/* The receive DMA is not hung if a ring's software index moved since the
 * previous check, or a ring holds descriptors the hardware has written and
 * the driver not yet taken (its DMA index is past the next one to take):
 * frames are delivered, a reset would not help. The index check reads only
 * memory, so under traffic this costs no register access; the DMA indexes
 * are read only when no ring moved. calc_idx and the index registers stay
 * valid while the rings are freed.
 */
static bool mtk_rx_dma_progress(struct mtk_eth *eth)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	bool moved = false;
	int i;

	for (i = 0; i < MTK_MAX_RX_RING_NUM; i++) {
		struct mtk_rx_ring *ring = &eth->rx_ring[i];
		u16 idx;

		if (!ring->dma_size)
			continue;
		idx = READ_ONCE(ring->calc_idx);
		if (idx != eth->reset.rx_idx[i]) {
			eth->reset.rx_idx[i] = idx;
			moved = true;
		}
	}
	if (moved)
		return true;

	for (i = 0; i < MTK_MAX_RX_RING_NUM; i++) {
		struct mtk_rx_ring *ring = &eth->rx_ring[i];
		u32 drx;

		if (!ring->dma_size || !ring->crx_idx_reg)
			continue;
		drx = mtk_r32(eth, ring->crx_idx_reg +
			      reg_map->pdma.pdrx_ptr - reg_map->pdma.pcrx_ptr);
		if (drx != NEXT_DESP_IDX(eth->reset.rx_idx[i], ring->dma_size))
			return true;
	}

	return false;
}

/* The QDMA transmit side is not hung if TX completion moved since the
 * previous check or nothing waits for it (an empty ring has
 * ring_size - 2 free descriptors). Reads only memory.
 */
static bool mtk_tx_dma_progress(struct mtk_eth *eth)
{
	struct mtk_tx_ring *ring = &eth->tx_ring;
	u32 ptr = READ_ONCE(ring->last_free_ptr);
	bool moved = ptr != eth->reset.tx_free_ptr;

	eth->reset.tx_free_ptr = ptr;

	return moved || atomic_read(&ring->free_count) >= ring->dma_size - 2;
}

/* A DMA counts as hung only when it makes no progress while work waits for
 * it, three checks (seconds) in a row. A busy frame engine is not hung: the
 * receive check used to take a snapshot (frames queued for the CPU, CDM1
 * busy, ADMA_RX_DBG0 clear), which holds under any sustained receive load.
 */
static bool mtk_hw_check_dma_hang(struct mtk_eth *eth)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	bool gmac1_tx, gmac2_tx, gmac3_tx = false, gdm1_tx, gdm2_tx, gdm3_tx = false;
	bool wtx_busy, cdm_full, oq_free, rx_ok, tx_ok;
	u32 wdidx, val, gdm1_fc, gdm2_fc, gdm3_fc;
	bool qfsm_hang, qfwd_hang;
	bool ret = false;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628))
		return false;

	/* both before any early exit, so every check updates the progress */
	rx_ok = mtk_rx_dma_progress(eth);
	tx_ok = mtk_tx_dma_progress(eth);

	/* WDMA sanity checks */
	wdidx = mtk_r32(eth, reg_map->wdma_base[0] + 0xc);

	val = mtk_r32(eth, reg_map->wdma_base[0] + 0x204);
	wtx_busy = FIELD_GET(MTK_TX_DMA_BUSY, val);

	val = mtk_r32(eth, reg_map->wdma_base[0] + 0x230);
	cdm_full = !FIELD_GET(MTK_CDM_TXFIFO_RDY, val);

	oq_free  = (!(mtk_r32(eth, reg_map->pse_oq_sta) & mtk_pse_oq_mask(eth, 1)) &&
		    !(mtk_r32(eth, reg_map->pse_oq_sta + 0x4) & mtk_pse_oq_mask(eth, 0)) &&
		    !(mtk_r32(eth, reg_map->pse_oq_sta + 0x10) & mtk_pse_oq_mask(eth, 1)));

	if (wdidx == eth->reset.wdidx && wtx_busy && cdm_full && oq_free) {
		if (++eth->reset.wdma_hang_count > 2) {
			eth->reset.wdma_hang_count = 0;
			eth->reset.hang_branch = "WDMA";
			ret = true;
		}
		goto out;
	}

	/* QDMA sanity checks, only while TX completion is stuck with work */
	if (!tx_ok) {
		qfsm_hang = !!(mtk_r32(eth, reg_map->qdma.qtx_cfg + 0x234) &
			       GENMASK(11, 8));
		qfwd_hang = !mtk_r32(eth, reg_map->qdma.qtx_cfg + 0x308);

		gdm1_tx = FIELD_GET(GENMASK(31, 16), mtk_r32(eth, MTK_FE_GDM1_FSM)) > 0;
		gdm2_tx = FIELD_GET(GENMASK(31, 16), mtk_r32(eth, MTK_FE_GDM2_FSM)) > 0;
		gmac1_tx = FIELD_GET(GENMASK(31, 24), mtk_r32(eth, MTK_MAC_FSM(0))) != 1;
		gmac2_tx = FIELD_GET(GENMASK(31, 24), mtk_r32(eth, MTK_MAC_FSM(1))) != 1;
		gdm1_fc = mtk_r32(eth, reg_map->gdm1_cnt + MTK_GDM_RX_FC_OFFSET(eth, 0));
		gdm2_fc = mtk_r32(eth, reg_map->gdm1_cnt + MTK_GDM_RX_FC_OFFSET(eth, 1));

		if (mtk_is_netsys_v3_or_greater(eth)) {
			gdm3_tx = FIELD_GET(GENMASK(31, 16), mtk_r32(eth, MTK_FE_GDM3_FSM)) > 0;
			gmac3_tx = FIELD_GET(GENMASK(31, 24), mtk_r32(eth, MTK_MAC_FSM(2))) != 1;
			gdm3_fc = mtk_r32(eth, reg_map->gdm1_cnt + MTK_GDM_RX_FC_OFFSET(eth, 2));
		}

		if (qfsm_hang && qfwd_hang &&
		    ((gdm1_tx && gmac1_tx && gdm1_fc < 1) ||
		     (gdm2_tx && gmac2_tx && gdm2_fc < 1) ||
		     (mtk_is_netsys_v3_or_greater(eth) && gdm3_tx && gmac3_tx && gdm3_fc < 1))) {
			if (++eth->reset.qdma_hang_count > 2) {
				eth->reset.qdma_hang_count = 0;
				eth->reset.hang_branch = "QDMA";
				ret = true;
			}
			goto out;
		}
	}

	/* ADMA: no RX ring moved or holds delivered descriptors while frames
	 * for the CPU wait in the PSE output queue
	 */
	if (!rx_ok &&
	    (mtk_r32(eth, reg_map->pse_oq_sta) & mtk_pse_oq_mask(eth, 0))) {
		if (++eth->reset.adma_hang_count > 2) {
			eth->reset.adma_hang_count = 0;
			eth->reset.hang_branch = "ADMA";
			ret = true;
		}
		goto out;
	}

	eth->reset.wdma_hang_count = 0;
	eth->reset.qdma_hang_count = 0;
	eth->reset.adma_hang_count = 0;
out:
	eth->reset.wdidx = wdidx;

	return ret;
}

/*
 * The TDMA (PSE port 10, the TOPS cores' DMA) is checked on its own and never
 * leads to the frame engine reset: a hung TDMA stopped nothing but the traffic
 * steered to TOPS (measured on MT7988: a TX hang left WAN and LAN working for
 * 50 minutes), while the reset drops every port and resets WED under the Wi-Fi
 * driver. The answer is to steer nothing more to TOPS; the TOPS program (or a
 * reboot) resets the TDMA.
 *
 * TX hung: TX busy and no progress while descriptors are pending, TX busy with
 * TX disabled, or the TX coherence error. RX hung: frames for port 10 waiting
 * in the PSE and no RX ring index moving. Three checks in a row (3 s).
 */
static void mtk_hw_check_tdma_hang(struct mtk_eth *eth)
{
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	u32 glo, dtx, ctx, sta, oq, drx = 0;
	bool tx, rx;
	int i;

	if (!mtk_r32(eth, MTK_TDMA_TX_BASE) && !mtk_r32(eth, MTK_TDMA_RX_BASE(0)))
		return;

	glo = mtk_r32(eth, MTK_TDMA_GLO_CFG);
	dtx = mtk_r32(eth, MTK_TDMA_TX_DTX);
	ctx = mtk_r32(eth, MTK_TDMA_TX_CTX);
	sta = mtk_r32(eth, MTK_TDMA_INT_STA);
	oq = mtk_r32(eth, MTK_PSE_OQ_STA_P10(reg_map)) & MTK_PSE_OQ_P10_PAGES;
	for (i = 0; i < 4; i++)
		drx |= (mtk_r32(eth, MTK_TDMA_RX_DRX(i)) & 0xff) << (8 * i);

	tx = (glo & MTK_TDMA_TX_BUSY) &&
	     ((dtx == eth->reset.tdma_dtx && dtx != ctx) ||
	      !(glo & MTK_TDMA_TX_EN) || (sta & MTK_TDMA_TX_COHERENT));
	rx = oq && oq == eth->reset.tdma_oq && drx == eth->reset.tdma_drx;
	eth->reset.tdma_dtx = dtx;
	eth->reset.tdma_oq = oq;
	eth->reset.tdma_drx = drx;

	eth->reset.tdma_tx_hang_count = tx ? min(eth->reset.tdma_tx_hang_count + 1, 3) : 0;
	eth->reset.tdma_rx_hang_count = rx ? min(eth->reset.tdma_rx_hang_count + 1, 3) : 0;

	if ((eth->reset.tdma_tx_hang_count >= 3 || eth->reset.tdma_rx_hang_count >= 3) &&
	    !eth->reset.tdma_hung) {
		eth->reset.tdma_hung = true;
		mtk_ppe_tops_consumer(false);
		dev_err(eth->dev,
			"TDMA %s hung (GLO_CFG 0x%08x INT_STA 0x%08x DTX %u CTX %u, port 10 queue %u pages, DRX 0x%08x): TOPS steering off, no frame engine reset\n",
			eth->reset.tdma_tx_hang_count >= 3 ? "TX" : "RX", glo, sta,
			dtx, ctx, oq, drx);
	} else if (!tx && !rx && eth->reset.tdma_hung) {
		eth->reset.tdma_hung = false;
		dev_info(eth->dev, "TDMA no longer hung\n");
	}
}

static void mtk_hw_reset_monitor_work(struct work_struct *work)
{
	struct delayed_work *del_work = to_delayed_work(work);
	struct mtk_eth *eth = container_of(del_work, struct mtk_eth,
					   reset.monitor_work);

	if (test_bit(MTK_RESETTING, &eth->state))
		goto out;

	if (mtk_is_netsys_v3_or_greater(eth))
		mtk_hw_check_tdma_hang(eth);

	/* DMA stuck checks */
	if (mtk_hw_check_dma_hang(eth)) {
		if (atomic_read(&eth->reset.force)) {
			dev_warn(eth->dev, "%s hang: resetting the frame engine\n",
				 eth->reset.hang_branch);
			schedule_work(&eth->pending_work);
		} else {
			dev_err_ratelimited(eth->dev,
					    "%s hang detected, automatic recovery is disabled (echo 2 > /sys/kernel/debug/mtketh/reset to enable)\n",
					    eth->reset.hang_branch);
		}
	}

out:
	schedule_delayed_work(&eth->reset.monitor_work,
			      MTK_DMA_MONITOR_TIMEOUT);
}

static int mtk_napi_init(struct mtk_eth *eth)
{
	struct mtk_napi *rx_napi = &eth->rx_napi[0];
	int i;

	rx_napi->eth = eth;
	rx_napi->rx_ring = &eth->rx_ring[0];

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSS)) {
		for (i = 1; i < MTK_RX_RSS_NUM(eth); i++) {
			rx_napi = &eth->rx_napi[MTK_RSS_RING(i)];
			rx_napi->eth = eth;
			rx_napi->rx_ring = &eth->rx_ring[MTK_RSS_RING(i)];
		}
	}

	if (eth->hwlro) {
		for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++) {
			rx_napi = &eth->rx_napi[MTK_HW_LRO_RING(eth, i)];
			rx_napi->eth = eth;
			rx_napi->rx_ring = &eth->rx_ring[MTK_HW_LRO_RING(eth, i)];
			rx_napi->lro_set = 0;
		}
		/* NETSYS v3: until the RSS table says otherwise, LRO ring i
		 * goes with RX ring i (mtk_lro_pair_set)
		 */
		for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++) {
			eth->lro_pair[i] = mtk_lro_paired(eth, i) ? i : -1;
			if (eth->lro_pair[i] >= 0)
				eth->rx_napi[i].lro_set |= BIT(i);
		}
	}

	return 0;
}

static int mtk_hw_init(struct mtk_eth *eth, bool reset)
{
	u32 dma_mask = ETHSYS_DMA_AG_MAP_PDMA | ETHSYS_DMA_AG_MAP_QDMA |
		       ETHSYS_DMA_AG_MAP_PPE;
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	int i, val, ret;

	if (!reset && test_and_set_bit(MTK_HW_INIT, &eth->state))
		return 0;

	if (!reset) {
		pm_runtime_enable(eth->dev);
		pm_runtime_get_sync(eth->dev);

		ret = mtk_clk_enable(eth);
		if (ret)
			goto err_disable_pm;
	}

	if (eth->ethsys)
		regmap_update_bits(eth->ethsys, ETHSYS_DMA_AG_MAP, dma_mask,
				   of_dma_is_coherent(eth->dma_dev->of_node) * dma_mask);

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628)) {
		ret = device_reset(eth->dev);
		if (ret) {
			dev_err(eth->dev, "MAC reset failed!\n");
			goto err_disable_pm;
		}

		/* set interrupt delays based on current Net DIM sample */
		mtk_dim_rx(&eth->rx_dim.work);
		mtk_dim_tx(&eth->tx_dim.work);

		/* disable delay and normal interrupt */
		mtk_tx_irq_disable(eth, ~0);
		mtk_rx_irq_disable(eth, ~0);

		return 0;
	}

	msleep(100);

	if (reset)
		mtk_hw_warm_reset(eth);
	else
		mtk_hw_reset(eth);

	/* No MT7628/88 support yet */
	if (reset && !MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628))
		mtk_mdio_config(eth);

	if (mtk_is_netsys_v3_or_greater(eth)) {
		/* Set FE to PDMAv2 if necessary */
		val = mtk_r32(eth, MTK_FE_GLO_MISC);
		mtk_w32(eth,  val | BIT(4), MTK_FE_GLO_MISC);
	}

	if (eth->pctl) {
		/* Set GE2 driving and slew rate */
		regmap_write(eth->pctl, GPIO_DRV_SEL10, 0xa00);

		/* set GE2 TDSEL */
		regmap_write(eth->pctl, GPIO_OD33_CTRL8, 0x5);

		/* set GE2 TUNE */
		regmap_write(eth->pctl, GPIO_BIAS_CTRL, 0x0);
	}

	/* Set linkdown as the default for each GMAC. Its own MCR would be set
	 * up with the more appropriate value when mtk_mac_config call is being
	 * invoked.
	 */
	for (i = 0; i < MTK_MAX_DEVS; i++) {
		struct net_device *dev = eth->netdev[i];

		if (!dev)
			continue;

		mtk_w32(eth, MAC_MCR_FORCE_LINK_DOWN, MTK_MAC_MCR(i));
	}

	/* Indicates CDM to parse the MTK special tag from CPU
	 * which also is working out for untag packets.
	 */
	val = mtk_r32(eth, MTK_CDMQ_IG_CTRL);
	mtk_w32(eth, val | MTK_CDMQ_STAG_EN, MTK_CDMQ_IG_CTRL);
	val = mtk_r32(eth, MTK_CDMP_IG_CTRL);
	mtk_w32(eth, val | MTK_CDMP_STAG_EN, MTK_CDMP_IG_CTRL);

	if (mtk_is_netsys_v1(eth))
		mtk_w32(eth, 1, MTK_CDMP_EG_CTRL);

	/* set interrupt delays based on current Net DIM sample */
	mtk_dim_rx(&eth->rx_dim.work);
	mtk_dim_tx(&eth->tx_dim.work);

	/* disable delay and normal interrupt */
	mtk_tx_irq_disable(eth, ~0);
	mtk_rx_irq_disable(eth, ~0);

	/* FE int grouping */

	mtk_w32(eth, MTK_TX_DONE_INT, reg_map->qdma.int_grp);
	mtk_w32(eth, MTK_RX_DONE_INT(eth, 0), reg_map->qdma.int_grp + 4);

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_PDMA_INT)) {
		mtk_w32(eth, 0x210FFFF2, MTK_FE_INT_GRP);
	} else {
		mtk_w32(eth, MTK_TX_DONE_INT, reg_map->pdma.int_grp);
		mtk_w32(eth, MTK_RX_DONE_INT(eth, 0), reg_map->pdma.int_grp + 4);
		mtk_w32(eth, 0x21021000, MTK_FE_INT_GRP);
	}

	if (mtk_is_netsys_v3_or_greater(eth)) {
		/* PSE dummy page mechanism */
		mtk_w32(eth, PSE_DUMMY_WORK_GDM(1) | PSE_DUMMY_WORK_GDM(2) |
			PSE_DUMMY_WORK_GDM(3) | DUMMY_PAGE_THR, PSE_DUMY_REQ);

		if (eth->soc->caps == MT7988_CAPS) {
			/* PSE free buffer drop threshold */
			mtk_w32(eth, 0x00600009, PSE_IQ_REV(8));

			/* PSE should not drop port8, port9 and port13 packets
			 * from WDMA Tx
			 */
			mtk_w32(eth, 0x00002300, PSE_DROP_CFG);

			/* PSE should drop packets to port8, port9 and port13
			 * on WDMA Rx ring full
			 */
			mtk_w32(eth, 0x00002300, PSE_PPE_DROP(0));
			mtk_w32(eth, 0x00002300, PSE_PPE_DROP(1));
			mtk_w32(eth, 0x00002300, PSE_PPE_DROP(2));

			/* GDM and CDM Threshold */
			mtk_w32(eth, 0x08000707, MTK_CDMW0_THRES);
			mtk_w32(eth, 0x00000077, MTK_CDMW1_THRES);
		} else if (eth->soc->caps == MT7987_CAPS) {
			/* PSE should not drop port8 packets from WDMA Tx */
			mtk_w32(eth, 0x00000100, PSE_DROP_CFG);

			/* PSE should drop packets to port8 on WDMA Rx ring
			 * full
			 */
			mtk_w32(eth, 0x00000100, PSE_PPE_DROP(0));
			mtk_w32(eth, 0x00000100, PSE_PPE_DROP(1));
		}

		if (MTK_HAS_CAPS(eth->soc->caps, MTK_ESW)) {
			/* Disable GDM1 RX CRC stripping */
			mtk_m32(eth, MTK_GDMA_STRP_CRC, 0, MTK_GDMA_FWD_CFG(0));
		}

		/* PSE GDM3 MIB counter has incorrect hw default values,
		 * so the driver ought to read clear the values beforehand
		 * in case ethtool retrieve wrong mib values.
		 */
		for (i = 0; i < 0x80; i += 0x4)
			mtk_r32(eth, reg_map->gdm1_cnt + 0x100 + i);
	} else if (!mtk_is_netsys_v1(eth)) {
		/* PSE should not drop port8 and port9 packets from WDMA Tx */
		mtk_w32(eth, 0x00000300, PSE_DROP_CFG);

		/* PSE should drop packets to port 8/9 on WDMA Rx ring full */
		mtk_w32(eth, 0x00000300, PSE_PPE_DROP(0));

		/* PSE Free Queue Flow Control  */
		mtk_w32(eth, 0x01fa01f4, PSE_FQFC_CFG2);

		/* PSE config input queue threshold */
		mtk_w32(eth, 0x001a000e, PSE_IQ_REV(1));
		mtk_w32(eth, 0x01ff001a, PSE_IQ_REV(2));
		mtk_w32(eth, 0x000e01ff, PSE_IQ_REV(3));
		mtk_w32(eth, 0x000e000e, PSE_IQ_REV(4));
		mtk_w32(eth, 0x000e000e, PSE_IQ_REV(5));
		mtk_w32(eth, 0x000e000e, PSE_IQ_REV(6));
		mtk_w32(eth, 0x000e000e, PSE_IQ_REV(7));
		mtk_w32(eth, 0x000e000e, PSE_IQ_REV(8));

		/* PSE config output queue threshold */
		mtk_w32(eth, 0x000f000a, PSE_OQ_TH(1));
		mtk_w32(eth, 0x001a000f, PSE_OQ_TH(2));
		mtk_w32(eth, 0x000f001a, PSE_OQ_TH(3));
		mtk_w32(eth, 0x01ff000f, PSE_OQ_TH(4));
		mtk_w32(eth, 0x000f000f, PSE_OQ_TH(5));
		mtk_w32(eth, 0x0006000f, PSE_OQ_TH(6));
		mtk_w32(eth, 0x00060006, PSE_OQ_TH(7));
		mtk_w32(eth, 0x00060006, PSE_OQ_TH(8));

		/* GDM and CDM Threshold */
		mtk_w32(eth, 0x00000004, MTK_GDM2_THRES);
		mtk_w32(eth, 0x00000004, MTK_CDMW0_THRES);
		mtk_w32(eth, 0x00000004, MTK_CDMW1_THRES);
		mtk_w32(eth, 0x00000004, MTK_CDME0_THRES);
		mtk_w32(eth, 0x00000004, MTK_CDME1_THRES);
		mtk_w32(eth, 0x00000004, MTK_CDMM_THRES);
	}

	return 0;

err_disable_pm:
	if (!reset) {
		pm_runtime_put_sync(eth->dev);
		pm_runtime_disable(eth->dev);
	}

	return ret;
}

static int mtk_hw_deinit(struct mtk_eth *eth)
{
	if (!test_and_clear_bit(MTK_HW_INIT, &eth->state))
		return 0;

	mtk_clk_disable(eth);

	pm_runtime_put_sync(eth->dev);
	pm_runtime_disable(eth->dev);

	return 0;
}

static void mtk_uninit(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;

	phylink_disconnect_phy(mac->phylink);
	mtk_tx_irq_disable(eth, ~0);
	mtk_rx_irq_disable(eth, ~0);
}

static void mtk_set_max_rx_running(struct mtk_eth *eth, unsigned long running,
				   u32 rx_buf_len)
{
	int i;

	for_each_set_bit(i, &running, MTK_MAX_DEVS)
		mtk_set_mcr_max_rx(netdev_priv(eth->netdev[i]), rx_buf_len);
}

/* Reallocate the rx rings for a changed buffer length without touching the
 * links.  The rings are shared, so the DMA has to stop for every MAC, but
 * the MACs and their PHYs stay exactly as they are: nothing here goes
 * through phylink, so no link drops, no PHY re-attaches and no SFP
 * module restarts.
 */
static void mtk_rx_buf_len_work(struct work_struct *work)
{
	struct mtk_eth *eth = container_of(work, struct mtk_eth,
					   rx_buf_len_work);
	unsigned long running = 0;
	u32 old_len, new_len;
	int i, err;

	rtnl_lock();

	/* A frame-engine reset reopens every netdev itself, and
	 * mtk_dma_init() sizes the rings from the MTUs when it does.
	 */
	if (test_bit(MTK_RESETTING, &eth->state))
		goto out;

	old_len = eth->rx_buf_len;
	new_len = mtk_rx_buf_len(eth);
	if (!refcount_read(&eth->dma_refcnt) || new_len == old_len)
		goto out;

	/* The tx completion path wakes every queue it finds stopped, so
	 * disabling the queues alone does not keep mtk_start_xmit() off the
	 * rings; the reset flag does, as it does for a frame-engine reset.
	 */
	set_bit(MTK_RESETTING, &eth->state);

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i] || !netif_running(eth->netdev[i]))
			continue;

		netif_tx_disable(eth->netdev[i]);
		__set_bit(i, &running);
	}

	dev_info(eth->dev, "rx buffer length %u -> %u, reallocating the rx rings\n",
		 old_len, new_len);

	/* Shrinking: stop the MACs accepting frames the new rings cannot hold
	 * before the rings change hands.  Growing: widen the MACs only once
	 * the rings can take the larger frames, below.
	 */
	if (new_len < old_len)
		mtk_set_max_rx_running(eth, running, new_len);

	mtk_rings_stop(eth);

	err = mtk_rings_start(eth);
	if (err) {
		dev_err(eth->dev, "failed to reallocate the rx rings: %d, closing the netdevs\n",
			err);
		/* The rings are already freed and the NAPIs already disabled;
		 * hold one extra reference so that the last mtk_stop() does
		 * not tear them down a second time.
		 */
		refcount_inc(&eth->dma_refcnt);
		for_each_set_bit(i, &running, MTK_MAX_DEVS)
			dev_close(eth->netdev[i]);
		refcount_set(&eth->dma_refcnt, 0);
		clear_bit(MTK_RESETTING, &eth->state);
		goto out;
	}

	/* mtk_mac_config() may have raced the change with the previous
	 * length; the rings are sized now, so this write is final.
	 */
	mtk_set_max_rx_running(eth, running, eth->rx_buf_len);

	clear_bit(MTK_RESETTING, &eth->state);

	for_each_set_bit(i, &running, MTK_MAX_DEVS) {
		struct net_device *dev = eth->netdev[i];

		if (eth->hwlro && mtk_hwlro_active(dev))
			mtk_hwlro_netdev_enable(dev);

		netif_tx_wake_all_queues(dev);
	}

out:
	rtnl_unlock();
}

static int mtk_change_mtu(struct net_device *dev, int new_mtu)
{
	int length = new_mtu + MTK_RX_ETH_HLEN;
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;

	if (rcu_access_pointer(eth->prog) &&
	    length > MTK_PP_MAX_BUF_SIZE) {
		netdev_err(dev, "Invalid MTU for XDP mode\n");
		return -EINVAL;
	}

	WRITE_ONCE(dev->mtu, new_mtu);

	/* The rx rings are shared and a running DMA cannot swap its buffers
	 * in place; reallocate them if the largest MTU now needs a different
	 * buffer length than the rings were allocated with.  With no user of
	 * the rings, the next mtk_open() sizes them from the MTUs directly.
	 */
	if (refcount_read(&eth->dma_refcnt) &&
	    mtk_rx_buf_len(eth) != eth->rx_buf_len)
		schedule_work(&eth->rx_buf_len_work);

	return 0;
}

static int mtk_do_ioctl(struct net_device *dev, struct ifreq *ifr, int cmd)
{
	struct mtk_mac *mac = netdev_priv(dev);

	switch (cmd) {
	case SIOCGMIIPHY:
	case SIOCGMIIREG:
	case SIOCSMIIREG:
		return phylink_mii_ioctl(mac->phylink, ifr, cmd);
	default:
		break;
	}

	return -EOPNOTSUPP;
}

static void mtk_fe_ppe_link_down(struct mtk_eth *eth, bool down)
{
	static const struct {
		enum mtk_pse_port port;
		u64 cap;
	} ppe[] = {
		{ PSE_PPE0_PORT, 0 },
		{ PSE_PPE1_PORT, MTK_RSTCTRL_PPE1 },
		{ PSE_PPE2_PORT, MTK_RSTCTRL_PPE2 },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(ppe); i++) {
		u32 bit = MTK_FE_LINK_DOWN_P(ppe[i].port);

		if (ppe[i].cap && !MTK_HAS_CAPS(eth->soc->caps, ppe[i].cap))
			continue;
		mtk_m32(eth, bit, down ? bit : 0,
			MTK_FE_LINK_DOWN_REG(ppe[i].port));
	}
}

static void mtk_prepare_for_reset(struct mtk_eth *eth)
{
	u32 val;
	int i;

	/* set FE PPE ports link down */
	mtk_fe_ppe_link_down(eth, true);

	/* adjust PPE configurations to prepare for reset */
	for (i = 0; i < ARRAY_SIZE(eth->ppe); i++)
		mtk_ppe_prepare_reset(eth->ppe[i]);

	/* disable NETSYS interrupts */
	mtk_w32(eth, 0, MTK_FE_INT_ENABLE);

	/* force link down GMAC */
	for (i = 0; i < 2; i++) {
		val = mtk_r32(eth, MTK_MAC_MCR(i)) & ~MAC_MCR_FORCE_LINK;
		mtk_w32(eth, val, MTK_MAC_MCR(i));
	}
}

static void mtk_pending_work(struct work_struct *work)
{
	struct mtk_eth *eth = container_of(work, struct mtk_eth, pending_work);
	unsigned long restart = 0;
	int i;

	rtnl_lock();
	set_bit(MTK_RESETTING, &eth->state);

	mtk_prepare_for_reset(eth);
	mtk_wed_fe_reset();
	/* Run again reset preliminary configuration in order to avoid any
	 * possible race during FE reset since it can run releasing RTNL lock.
	 */
	mtk_prepare_for_reset(eth);

	/* stop all devices to make sure that dma is properly shut down */
	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i] || !netif_running(eth->netdev[i]))
			continue;

		mtk_stop(eth->netdev[i]);
		__set_bit(i, &restart);
	}

	usleep_range(15000, 16000);

	if (eth->dev->pins)
		pinctrl_select_state(eth->dev->pins->p,
				     eth->dev->pins->default_state);
	mtk_hw_init(eth, true);

	/* restart DMA and enable IRQs */
	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i] || !test_bit(i, &restart))
			continue;

		if (mtk_open(eth->netdev[i])) {
			netif_alert(eth, ifup, eth->netdev[i],
				    "Driver up/down cycle failed\n");
			dev_close(eth->netdev[i]);
		}
	}

	/* set FE PPE ports link up */
	mtk_fe_ppe_link_down(eth, false);

	clear_bit(MTK_RESETTING, &eth->state);

	mtk_wed_fe_reset_complete();

	rtnl_unlock();
}

static void mtk_napi_del(struct mtk_eth *eth)
{
	int i;

	netif_napi_del(&eth->tx_napi);
	netif_napi_del(&eth->rx_napi[0].napi);

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSS)) {
		for (i = 1; i < MTK_RX_RSS_NUM(eth); i++)
			netif_napi_del(&eth->rx_napi[MTK_RSS_RING(i)].napi);
	}

	if (eth->hwlro) {
		for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++)
			netif_napi_del(&eth->rx_napi[MTK_HW_LRO_RING(eth, i)].napi);
	}
}

static int mtk_free_dev(struct mtk_eth *eth)
{
	int i;

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i])
			continue;
		free_netdev(eth->netdev[i]);
	}

	for (i = 0; i < ARRAY_SIZE(eth->dsa_meta); i++) {
		if (!eth->dsa_meta[i])
			break;
		dst_release(&eth->dsa_meta[i]->dst);
	}

	return 0;
}

static int mtk_unreg_dev(struct mtk_eth *eth)
{
	int i;

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		struct mtk_mac *mac;
		if (!eth->netdev[i])
			continue;
		mac = netdev_priv(eth->netdev[i]);
		if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA))
			unregister_netdevice_notifier(&mac->device_notifier);

		if (eth->netdev[i]->reg_state != NETREG_REGISTERED)
			continue;

		unregister_netdev(eth->netdev[i]);
	}

	return 0;
}

static void mtk_sgmii_destroy(struct mtk_eth *eth)
{
	int i;

	for (i = 0; i < MTK_MAX_DEVS; i++)
		mtk_pcs_lynxi_destroy(eth->sgmii_pcs[i]);
}

static int mtk_cleanup(struct mtk_eth *eth)
{
	mtk_sgmii_destroy(eth);
	mtk_unreg_dev(eth);
	cancel_work_sync(&eth->rx_buf_len_work);
	mtk_free_dev(eth);
	cancel_work_sync(&eth->pending_work);
	cancel_delayed_work_sync(&eth->reset.monitor_work);
	cancel_delayed_work_sync(&eth->stats_work);

	return 0;
}

static int mtk_get_link_ksettings(struct net_device *ndev,
				  struct ethtool_link_ksettings *cmd)
{
	struct mtk_mac *mac = netdev_priv(ndev);

	if (unlikely(test_bit(MTK_RESETTING, &mac->hw->state)))
		return -EBUSY;

	return phylink_ethtool_ksettings_get(mac->phylink, cmd);
}

static int mtk_set_link_ksettings(struct net_device *ndev,
				  const struct ethtool_link_ksettings *cmd)
{
	struct mtk_mac *mac = netdev_priv(ndev);

	if (unlikely(test_bit(MTK_RESETTING, &mac->hw->state)))
		return -EBUSY;

	return phylink_ethtool_ksettings_set(mac->phylink, cmd);
}

static void mtk_get_drvinfo(struct net_device *dev,
			    struct ethtool_drvinfo *info)
{
	struct mtk_mac *mac = netdev_priv(dev);

	strscpy(info->driver, mac->hw->dev->driver->name, sizeof(info->driver));
	strscpy(info->bus_info, dev_name(mac->hw->dev), sizeof(info->bus_info));
	info->n_stats = ARRAY_SIZE(mtk_ethtool_stats) +
			ARRAY_SIZE(mtk_ethtool_xdp_stats);
}

static u32 mtk_get_msglevel(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);

	return mac->hw->msg_enable;
}

static void mtk_set_msglevel(struct net_device *dev, u32 value)
{
	struct mtk_mac *mac = netdev_priv(dev);

	mac->hw->msg_enable = value;
}

static int mtk_nway_reset(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);

	if (unlikely(test_bit(MTK_RESETTING, &mac->hw->state)))
		return -EBUSY;

	if (!mac->phylink)
		return -ENOTSUPP;

	return phylink_ethtool_nway_reset(mac->phylink);
}

static void mtk_get_strings(struct net_device *dev, u32 stringset, u8 *data)
{
	int i;

	switch (stringset) {
	case ETH_SS_STATS: {
		struct mtk_mac *mac = netdev_priv(dev);

		for (i = 0; i < ARRAY_SIZE(mtk_ethtool_stats); i++)
			ethtool_puts(&data, mtk_ethtool_stats[i].str);
		for (i = 0; i < ARRAY_SIZE(mtk_ethtool_xdp_stats); i++)
			ethtool_puts(&data, mtk_ethtool_xdp_stats[i].str);
		if (mtk_page_pool_enabled(mac->hw))
			page_pool_ethtool_stats_get_strings(data);
		break;
	}
	case ETH_SS_PRIV_FLAGS:
		for (i = 0; i < ARRAY_SIZE(mtk_priv_flags_strings); i++)
			ethtool_puts(&data, mtk_priv_flags_strings[i]);
		break;
	default:
		break;
	}
}

static int mtk_get_sset_count(struct net_device *dev, int sset)
{
	switch (sset) {
	case ETH_SS_STATS: {
		int count = ARRAY_SIZE(mtk_ethtool_stats) +
			    ARRAY_SIZE(mtk_ethtool_xdp_stats);
		struct mtk_mac *mac = netdev_priv(dev);

		if (mtk_page_pool_enabled(mac->hw))
			count += page_pool_ethtool_stats_get_count();
		return count;
	}
	case ETH_SS_PRIV_FLAGS:
		return ARRAY_SIZE(mtk_priv_flags_strings);
	default:
		return -EOPNOTSUPP;
	}
}

static void mtk_ethtool_pp_stats(struct mtk_eth *eth, u64 *data)
{
#ifdef CONFIG_PAGE_POOL_STATS
	struct page_pool_stats stats = {};
	int i;

	for (i = 0; i < ARRAY_SIZE(eth->rx_ring); i++) {
		struct mtk_rx_ring *ring = &eth->rx_ring[i];

		if (!ring->page_pool)
			continue;

		page_pool_get_stats(ring->page_pool, &stats);
	}
	page_pool_ethtool_stats_get(data, &stats);
#endif
}

static u64 *mtk_ethtool_xdp_stats_get(struct mtk_hw_stats *hw_stats,
				      u64 *data)
{
	u64 sum[ARRAY_SIZE(mtk_ethtool_xdp_stats)] = {};
	int i, cpu;

	for_each_possible_cpu(cpu) {
		const struct mtk_xdp_stats *xdp_stats;
		u64 cur[ARRAY_SIZE(sum)];
		const u64 *src;
		unsigned int start;

		xdp_stats = per_cpu_ptr(hw_stats->xdp_stats, cpu);
		src = (const u64 *)xdp_stats;
		do {
			start = u64_stats_fetch_begin(&xdp_stats->syncp);
			for (i = 0; i < ARRAY_SIZE(sum); i++)
				cur[i] = src[mtk_ethtool_xdp_stats[i].offset];
		} while (u64_stats_fetch_retry(&xdp_stats->syncp, start));

		for (i = 0; i < ARRAY_SIZE(sum); i++)
			sum[i] += cur[i];
	}

	for (i = 0; i < ARRAY_SIZE(sum); i++)
		*data++ = sum[i];

	return data;
}

static void mtk_get_ethtool_stats(struct net_device *dev,
				  struct ethtool_stats *stats, u64 *data)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_hw_stats *hwstats = mac->hw_stats;
	u64 *data_src, *data_dst;
	unsigned int start;
	int i;

	if (unlikely(test_bit(MTK_RESETTING, &mac->hw->state)))
		return;

	if (netif_running(dev) && netif_device_present(dev)) {
		if (spin_trylock_bh(&hwstats->stats_lock)) {
			mtk_stats_update_mac(mac);
			spin_unlock_bh(&hwstats->stats_lock);
		}
	}

	data_src = (u64 *)hwstats;

	do {
		data_dst = data;
		start = u64_stats_fetch_begin(&hwstats->syncp);

		for (i = 0; i < ARRAY_SIZE(mtk_ethtool_stats); i++)
			*data_dst++ = *(data_src + mtk_ethtool_stats[i].offset);
		data_dst = mtk_ethtool_xdp_stats_get(hwstats, data_dst);
		if (mtk_page_pool_enabled(mac->hw))
			mtk_ethtool_pp_stats(mac->hw, data_dst);
	} while (u64_stats_fetch_retry(&hwstats->syncp, start));
}

static u32 mtk_get_rx_ring_count(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;

	/* the RSS indirection table has two bits per entry, so with RSS the
	 * answer has to be the RSS ring count even when the LRO rings exist
	 */
	if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSS))
		return MTK_RX_RSS_NUM(eth);
	else if (dev->hw_features & NETIF_F_LRO)
		return MTK_MAX_RX_RING_NUM;

	return 0;
}

static int mtk_get_rxnfc(struct net_device *dev, struct ethtool_rxnfc *cmd,
			 u32 *rule_locs)
{
	int ret = -EOPNOTSUPP;

	switch (cmd->cmd) {
	case ETHTOOL_GRXCLSRLCNT:
		if (dev->hw_features & NETIF_F_LRO) {
			struct mtk_mac *mac = netdev_priv(dev);

			cmd->rule_cnt = mac->hwlro_ip_cnt;
			if (mtk_is_netsys_v3_or_greater(mac->hw)) {
				int i;

				cmd->rule_cnt = 0;
				for (i = 0; i < MTK_HW_LRO_RING_NUM(mac->hw); i++)
					cmd->rule_cnt += mac->hw->lro_flow[i].used &&
							 mac->hw->lro_flow[i].mac == mac->id;
			}
			ret = 0;
		}
		break;
	case ETHTOOL_GRXCLSRULE:
		if (dev->hw_features & NETIF_F_LRO)
			ret = mtk_hwlro_get_fdir_entry(dev, cmd);
		break;
	case ETHTOOL_GRXCLSRLALL:
		if (dev->hw_features & NETIF_F_LRO)
			ret = mtk_hwlro_get_fdir_all(dev, cmd,
						     rule_locs);
		break;
	default:
		break;
	}

	return ret;
}

static int mtk_set_rxnfc(struct net_device *dev, struct ethtool_rxnfc *cmd)
{
	int ret = -EOPNOTSUPP;

	switch (cmd->cmd) {
	case ETHTOOL_SRXCLSRLINS:
		if (dev->hw_features & NETIF_F_LRO)
			ret = mtk_hwlro_add_ipaddr(dev, cmd);
		break;
	case ETHTOOL_SRXCLSRLDEL:
		if (dev->hw_features & NETIF_F_LRO)
			ret = mtk_hwlro_del_ipaddr(dev, cmd);
		break;
	default:
		break;
	}

	return ret;
}

static u32 mtk_get_priv_flags(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);

	return (mac->hwlro_force ? MTK_PRIV_FLAG_HWLRO : 0) |
	       (mac->lro_auto ? MTK_PRIV_FLAG_LRO_AUTO : 0) |
	       (mac->lro_engine ? MTK_PRIV_FLAG_LRO_ENGINE : 0);
}

static int mtk_set_priv_flags(struct net_device *dev, u32 flags)
{
	struct mtk_mac *mac = netdev_priv(dev);
	bool on = !!(flags & MTK_PRIV_FLAG_HWLRO);
	bool aut = !!(flags & MTK_PRIV_FLAG_LRO_AUTO);
	bool eng = !!(flags & MTK_PRIV_FLAG_LRO_ENGINE);
	struct mtk_eth *eth = mac->hw;

	if (flags & ~(MTK_PRIV_FLAG_HWLRO | MTK_PRIV_FLAG_LRO_AUTO |
		      MTK_PRIV_FLAG_LRO_ENGINE))
		return -EOPNOTSUPP;

	if ((on || aut || eng) && !mac->hw->hwlro)
		return -EOPNOTSUPP;

	/* lro-auto: the driver picks this port's local bulk TCP flows;
	 * lro-engine: the engine picks them (auto_learn) among the local
	 * addresses the driver gives it. The four rings serve one of the two:
	 * the second is refused while a port has the first.
	 */
	if ((aut || eng) && !mtk_is_netsys_v3_or_greater(mac->hw))
		return -EOPNOTSUPP;
	if (aut && eng)
		return -EINVAL;
	if ((aut && eth->lro_engine - mac->lro_engine) ||
	    (eng && eth->lro_auto - mac->lro_auto))
		return -EBUSY;
	if (eng != mac->lro_engine) {
		mac->lro_engine = eng;
		eth->lro_engine += eng ? 1 : -1;
		if (eth->lro_engine == !!eng)
			mtk_lro_engine_set(eth, eng);
	}
	if (aut != mac->lro_auto) {
		mac->lro_auto = aut;
		if (aut) {
			mac->hw->lro_auto++;
		} else {
			mac->hw->lro_auto--;
			mtk_lro_auto_clear(mac->hw, mac->id, 0);
		}
	}

	if (on == mac->hwlro_force)
		return 0;

	mac->hwlro_force = on;

	if (!(dev->features & NETIF_F_LRO)) {
		if (on)
			mtk_hwlro_netdev_enable(dev);
		else
			mtk_hwlro_netdev_disable(dev);
	}

	return 0;
}

static void mtk_get_pauseparam(struct net_device *dev, struct ethtool_pauseparam *pause)
{
	struct mtk_mac *mac = netdev_priv(dev);

	phylink_ethtool_get_pauseparam(mac->phylink, pause);
}

static int mtk_set_pauseparam(struct net_device *dev, struct ethtool_pauseparam *pause)
{
	struct mtk_mac *mac = netdev_priv(dev);

	return phylink_ethtool_set_pauseparam(mac->phylink, pause);
}

static int mtk_get_eee(struct net_device *dev, struct ethtool_keee *eee)
{
	struct mtk_mac *mac = netdev_priv(dev);

	return phylink_ethtool_get_eee(mac->phylink, eee);
}

static int mtk_set_eee(struct net_device *dev, struct ethtool_keee *eee)
{
	struct mtk_mac *mac = netdev_priv(dev);

	return phylink_ethtool_set_eee(mac->phylink, eee);
}

static u32 mtk_get_rxfh_key_size(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;

	if (!MTK_HAS_CAPS(eth->soc->caps, MTK_RSS))
		return 0;

	return MTK_RSS_HASH_KEYSIZE;
}

static u32 mtk_get_rxfh_indir_size(struct net_device *dev)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;

	if (!MTK_HAS_CAPS(eth->soc->caps, MTK_RSS))
		return 0;

	return MTK_RSS_MAX_INDIRECTION_TABLE;
}

static int mtk_get_rxfh(struct net_device *dev, struct ethtool_rxfh_param *rxfh)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	struct mtk_rss_params *rss_params = &eth->rss_params;
	int i;

	if (!MTK_HAS_CAPS(eth->soc->caps, MTK_RSS))
		return -EOPNOTSUPP;

	rxfh->hfunc = ETH_RSS_HASH_TOP;	/* Toeplitz */

	if (rxfh->key) {
		memcpy(rxfh->key, rss_params->hash_key,
		       sizeof(rss_params->hash_key));
	}

	if (rxfh->indir) {
		for (i = 0; i < MTK_RSS_MAX_INDIRECTION_TABLE; i++)
			rxfh->indir[i] = rss_params->indirection_table[i];
	}

	return 0;
}

static int mtk_set_rxfh(struct net_device *dev, struct ethtool_rxfh_param *rxfh,
			struct netlink_ext_ack *extack)
{
	struct mtk_mac *mac = netdev_priv(dev);
	struct mtk_eth *eth = mac->hw;
	struct mtk_rss_params *rss_params = &eth->rss_params;
	const struct mtk_reg_map *reg_map = eth->soc->reg_map;
	u32 val;
	int i;

	if (!MTK_HAS_CAPS(eth->soc->caps, MTK_RSS))
		return -EOPNOTSUPP;

	if (rxfh->hfunc != ETH_RSS_HASH_NO_CHANGE &&
	    rxfh->hfunc != ETH_RSS_HASH_TOP)
		return -EOPNOTSUPP;

	if (!rxfh->key && !rxfh->indir)
		return 0;

	/* Pause, as mtk_rss_init() and mtk_rss_uninit() do around every
	 * other change to the hash engine's configuration
	 */
	if (mtk_rss_pause(eth, &val)) {
		mtk_w32(eth, val & ~MTK_RSS_CFG_REQ, reg_map->pdma.rss_glo_cfg);
		return -ETIMEDOUT;
	}

	if (rxfh->key) {
		memcpy(rss_params->hash_key, rxfh->key,
		       sizeof(rss_params->hash_key));
		mtk_rss_write_key(eth);
	}

	if (rxfh->indir) {
		for (i = 0; i < MTK_RSS_MAX_INDIRECTION_TABLE; i++)
			rss_params->indirection_table[i] = rxfh->indir[i];
		for (i = 0; i < MTK_RSS_MAX_INDIRECTION_TABLE / 16; i++)
			mtk_w32(eth, mtk_rss_indr_table(rss_params, i),
				MTK_RSS_INDR_TABLE_DW(reg_map, i));
	}

	/* Release pause */
	mtk_w32(eth, val & ~MTK_RSS_CFG_REQ, reg_map->pdma.rss_glo_cfg);

	if (rxfh->indir)
		mtk_lro_pair_set(eth);

	return 0;
}

/* NETSYS v3 with RSS: pair the LRO rings with the normal rings the RSS
 * table sends frames to, in turn (LRO ring k with the (k mod m)-th of the m
 * rings in use), so that every LRO ring has a NAPI that can keep its flows
 * in order. The NAPIs stop while the pairs change; the driver's flows leave
 * their rings and rule flows are armed again. rtnl held.
 */
static void mtk_lro_pair_set(struct mtk_eth *eth)
{
	struct mtk_rss_params *rss_params = &eth->rss_params;
	bool running = refcount_read(&eth->dma_refcnt);
	int used[MTK_MAX_RX_RING_NUM], m = 0, k, i, pair[4];
	u32 rx_int = 0;
	bool change = false;

	if (!mtk_is_netsys_v3_or_greater(eth) || !eth->hwlro ||
	    !MTK_HAS_CAPS(eth->soc->caps, MTK_PDMA_INT))
		return;
	for (i = 0; i < MTK_RX_RSS_NUM(eth); i++) {
		for (k = 0; k < MTK_RSS_MAX_INDIRECTION_TABLE; k++)
			if (rss_params->indirection_table[k] == i)
				break;
		if (k < MTK_RSS_MAX_INDIRECTION_TABLE)
			used[m++] = MTK_RSS_RING(i);
	}
	if (!m)
		return;
	for (k = 0; k < MTK_HW_LRO_RING_NUM(eth); k++) {
		pair[k] = mtk_lro_paired(eth, k) ? used[k % m] : -1;
		change |= pair[k] != eth->lro_pair[k];
	}
	if (!change)
		return;

	/* the NAPIs off and the rings' interrupts masked, so that no
	 * interrupt meets a handler whose set does not have it yet
	 */
	for (i = 0; i < MTK_RX_RSS_NUM(eth); i++)
		rx_int |= MTK_RX_DONE_INT(eth, MTK_RSS_RING(i));
	for (k = 0; k < MTK_HW_LRO_RING_NUM(eth); k++)
		if (mtk_lro_paired(eth, k))
			rx_int |= MTK_RX_DONE_INT(eth, MTK_HW_LRO_RING(eth, k));
	if (running) {
		for (i = 0; i < MTK_RX_RSS_NUM(eth); i++)
			napi_disable(&eth->rx_napi[MTK_RSS_RING(i)].napi);
		mtk_rx_irq_disable(eth, rx_int);
	}

	spin_lock_bh(&eth->lro_lock);
	for (k = 1; running && k <= MTK_HW_LRO_RING_NUM(eth); k++) {
		if (eth->lro_flow[k - 1].auto_sel)
			__mtk_lro_flow_free(eth, k);
		else
			__mtk_lro_flow_disarm(eth, k);
	}
	for (i = 0; i < MTK_RX_RSS_NUM(eth); i++) {
		u32 set = 0;

		for (k = 0; k < MTK_HW_LRO_RING_NUM(eth); k++)
			if (pair[k] == MTK_RSS_RING(i))
				set |= BIT(k);
		WRITE_ONCE(eth->rx_napi[MTK_RSS_RING(i)].lro_set, set);
	}
	for (k = 0; k < MTK_HW_LRO_RING_NUM(eth); k++)
		WRITE_ONCE(eth->lro_pair[k], pair[k]);
	if (running) {
		mtk_lro_irq_route(eth);
		for (k = 1; k <= MTK_HW_LRO_RING_NUM(eth); k++)
			__mtk_lro_flow_arm(eth, k);
	}
	spin_unlock_bh(&eth->lro_lock);

	if (!running)
		return;
	for (i = 0; i < MTK_RX_RSS_NUM(eth); i++)
		napi_enable(&eth->rx_napi[MTK_RSS_RING(i)].napi);
	/* poll every ring once: each NAPI unmasks its rings when it
	 * completes
	 */
	local_bh_disable();
	for (i = 0; i < MTK_RX_RSS_NUM(eth); i++)
		napi_schedule(&eth->rx_napi[MTK_RSS_RING(i)].napi);
	local_bh_enable();
}

static u16 mtk_select_queue(struct net_device *dev, struct sk_buff *skb,
			    struct net_device *sb_dev)
{
	struct mtk_mac *mac = netdev_priv(dev);
	unsigned int queue = 0;
	int q;

	if (netdev_uses_dsa(dev)) {
		/* the tagger put the switch port into the queue mapping */
		q = mtk_dsa_port_queue(mac->hw, mac->id,
				       skb_get_queue_mapping(skb));
		queue = q >= 0 ? q : 0;
	} else {
		queue = mac->id;
		q = mtk_qos_lookup(mac->hw, mac->id, skb->priority);
		if (q >= 0)
			queue = q;
	}

	if (queue >= dev->num_tx_queues)
		queue = 0;

	return queue;
}

#if IS_ENABLED(CONFIG_NET_DSA)
static netdev_features_t mtk_features_check(struct sk_buff *skb,
					   struct net_device *dev,
					   netdev_features_t features)
{
	/* No point in doing any of this if neither checksum nor GSO are
	 * being requested for this frame. We can rule out both by just
	 * checking for CHECKSUM_PARTIAL
	 */
	if (skb->ip_summed != CHECKSUM_PARTIAL)
		return features;

	if (netdev_uses_dsa(dev)) {
		const struct dsa_device_ops *tag_ops = dev->dsa_ptr->tag_ops;

		/* RTL8_4 hides the L2 ethertype this driver relies on for
		 * offload. RTL8_4T (the trailing-tag variant) is unaffected
		 * because its rtl8_4t tagger already checksums the frame in
		 * software before appending the tag, so ip_summed is no longer
		 * CHECKSUM_PARTIAL by the time this driver sees it.
		 */
		if (tag_ops->proto == DSA_TAG_PROTO_RTL8_4)
			features &= ~(NETIF_F_CSUM_MASK | NETIF_F_GSO_MASK);
	}

	return features;
}
#endif

/* rx-copybreak belongs to the frame engine: its RX rings are shared by all
 * MACs, so the value set on one port applies to all of them
 */
static int mtk_get_tunable(struct net_device *dev,
			   const struct ethtool_tunable *tuna, void *data)
{
	struct mtk_mac *mac = netdev_priv(dev);

	switch (tuna->id) {
	case ETHTOOL_RX_COPYBREAK:
		*(u32 *)data = mtk_rx_copybreak(mac->hw,
						&mac->hw->rx_ring[0]);
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

static int mtk_set_tunable(struct net_device *dev,
			   const struct ethtool_tunable *tuna,
			   const void *data)
{
	struct mtk_mac *mac = netdev_priv(dev);
	u32 val;

	switch (tuna->id) {
	case ETHTOOL_RX_COPYBREAK:
		val = *(const u32 *)data;
		if (val > MTK_RX_COPYBREAK_MAX)
			return -EINVAL;
		WRITE_ONCE(mac->hw->rx_copybreak, val);
		WRITE_ONCE(mac->hw->rx_copybreak_set, true);
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

static const struct ethtool_ops mtk_ethtool_ops = {
	.get_link_ksettings	= mtk_get_link_ksettings,
	.set_link_ksettings	= mtk_set_link_ksettings,
	.get_drvinfo		= mtk_get_drvinfo,
	.get_msglevel		= mtk_get_msglevel,
	.set_msglevel		= mtk_set_msglevel,
	.nway_reset		= mtk_nway_reset,
	.get_link		= ethtool_op_get_link,
	.get_strings		= mtk_get_strings,
	.get_sset_count		= mtk_get_sset_count,
	.get_priv_flags		= mtk_get_priv_flags,
	.set_priv_flags		= mtk_set_priv_flags,
	.get_ethtool_stats	= mtk_get_ethtool_stats,
	.get_pauseparam		= mtk_get_pauseparam,
	.set_pauseparam		= mtk_set_pauseparam,
	.get_rxnfc		= mtk_get_rxnfc,
	.set_rxnfc		= mtk_set_rxnfc,
	.get_rx_ring_count	= mtk_get_rx_ring_count,
	.get_eee		= mtk_get_eee,
	.set_eee		= mtk_set_eee,
	.get_rxfh_key_size	= mtk_get_rxfh_key_size,
	.get_rxfh_indir_size	= mtk_get_rxfh_indir_size,
	.get_rxfh		= mtk_get_rxfh,
	.set_rxfh		= mtk_set_rxfh,
	.get_tunable		= mtk_get_tunable,
	.set_tunable		= mtk_set_tunable,
};

static const struct net_device_ops mtk_netdev_ops = {
	.ndo_uninit		= mtk_uninit,
	.ndo_open		= mtk_open,
	.ndo_stop		= mtk_stop,
	.ndo_start_xmit		= mtk_start_xmit,
	.ndo_set_mac_address	= mtk_set_mac_address,
	.ndo_validate_addr	= eth_validate_addr,
	.ndo_eth_ioctl		= mtk_do_ioctl,
	.ndo_change_mtu		= mtk_change_mtu,
	.ndo_tx_timeout		= mtk_tx_timeout,
	.ndo_get_stats64        = mtk_get_stats64,
	.ndo_fix_features	= mtk_fix_features,
	.ndo_set_features	= mtk_set_features,
#ifdef CONFIG_NET_POLL_CONTROLLER
	.ndo_poll_controller	= mtk_poll_controller,
#endif
	.ndo_setup_tc		= mtk_eth_setup_tc,
	.ndo_bpf		= mtk_xdp,
	.ndo_xdp_xmit		= mtk_xdp_xmit,
	.ndo_select_queue	= mtk_select_queue,
#if IS_ENABLED(CONFIG_NET_DSA)
	.ndo_features_check	= mtk_features_check,
#endif
};

static int mtk_fill_available_pcs(struct phylink_config *config,
				     struct phylink_pcs **available_pcs,
				     unsigned int num_possible_pcs)
{
	struct device *dev = config->dev;

	return fwnode_phylink_pcs_parse(dev_fwnode(dev), available_pcs,
					num_possible_pcs);
}


static int mtk_add_mac(struct mtk_eth *eth, struct device_node *np)
{
	const struct phylink_mac_ops *mac_ops = &mtk_phylink_ops;
	const __be32 *_id = of_get_property(np, "reg", NULL);
	phy_interface_t phy_mode;
	struct phylink *phylink;
	int id, err, i, cpu;
	struct mtk_mac *mac;
	unsigned int sid;
	int txqs = 1;
	u32 val;

	if (!_id) {
		dev_err(eth->dev, "missing mac id\n");
		return -EINVAL;
	}

	id = be32_to_cpup(_id);
	if (id >= MTK_MAX_DEVS) {
		dev_err(eth->dev, "%d is not a valid mac id\n", id);
		return -EINVAL;
	}

	if (eth->netdev[id]) {
		dev_err(eth->dev, "duplicate mac id found: %d\n", id);
		return -EINVAL;
	}

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA))
		txqs = mtk_cpu_queues(eth);

	eth->netdev[id] = alloc_etherdev_mqs(sizeof(*mac), txqs, 1);
	if (!eth->netdev[id]) {
		dev_err(eth->dev, "alloc_etherdev failed\n");
		return -ENOMEM;
	}
	mac = netdev_priv(eth->netdev[id]);
	eth->mac[id] = mac;
	mac->id = id;
	mac->hw = eth;
	mac->of_node = np;

	memset(mac->hwlro_ip, 0, sizeof(mac->hwlro_ip));
	mac->hwlro_ip_cnt = 0;

	mac->hw_stats = devm_kzalloc(eth->dev,
				     sizeof(*mac->hw_stats),
				     GFP_KERNEL);
	if (!mac->hw_stats) {
		dev_err(eth->dev, "failed to allocate counter memory\n");
		err = -ENOMEM;
		goto free_netdev;
	}
	spin_lock_init(&mac->hw_stats->stats_lock);
	u64_stats_init(&mac->hw_stats->syncp);

	mac->hw_stats->xdp_stats = devm_alloc_percpu(eth->dev,
						     struct mtk_xdp_stats);
	if (!mac->hw_stats->xdp_stats) {
		dev_err(eth->dev, "failed to allocate xdp counter memory\n");
		err = -ENOMEM;
		goto free_netdev;
	}
	for_each_possible_cpu(cpu)
		u64_stats_init(&per_cpu_ptr(mac->hw_stats->xdp_stats,
					    cpu)->syncp);

	if (mtk_is_netsys_v3_or_greater(eth))
		mac->hw_stats->reg_offset = id * 0x80;
	else
		mac->hw_stats->reg_offset = id * 0x40;

	/* phylink create */
	err = of_get_phy_mode(np, &phy_mode);
	if (err) {
		dev_err(eth->dev, "incorrect phy-mode\n");
		goto free_netdev;
	}

	/* mac config is not set */
	mac->interface = PHY_INTERFACE_MODE_NA;
	mac->speed = SPEED_UNKNOWN;

	mac->phylink_config.dev = &eth->netdev[id]->dev;
	mac->phylink_config.type = PHYLINK_NETDEV;
	mac->phylink_config.mac_capabilities = MAC_ASYM_PAUSE | MAC_SYM_PAUSE |
		MAC_10 | MAC_100 | MAC_1000 | MAC_2500FD;
	/* LPI above 1 Gbps is not supported */
	mac->phylink_config.lpi_capabilities = MAC_100FD | MAC_1000FD;
	mac->phylink_config.lpi_timer_default = 1000;
	mac->phylink_config.fill_available_pcs = mtk_fill_available_pcs;

	/* MT7623 gmac0 is now missing its speed-specific PLL configuration
	 * in its .mac_config method (since state->speed is not valid there.
	 * Disable support for MII, GMII and RGMII.
	 */
	if (!mac->hw->soc->disable_pll_modes || mac->id != 0) {
		__set_bit(PHY_INTERFACE_MODE_MII,
			  mac->phylink_config.supported_interfaces);
		__set_bit(PHY_INTERFACE_MODE_GMII,
			  mac->phylink_config.supported_interfaces);

		if (MTK_HAS_CAPS(mac->hw->soc->caps, MTK_RGMII))
			phy_interface_set_rgmii(mac->phylink_config.supported_interfaces);
	}

	if (MTK_HAS_CAPS(mac->hw->soc->caps, MTK_TRGMII) && !mac->id)
		__set_bit(PHY_INTERFACE_MODE_TRGMII,
			  mac->phylink_config.supported_interfaces);

	/* TRGMII is not permitted on MT7621 if using DDR2 */
	if (MTK_HAS_CAPS(mac->hw->soc->caps, MTK_GMAC1_TRGMII) &&
	    MTK_HAS_CAPS(mac->hw->soc->caps, MTK_TRGMII_MT7621_CLK)) {
		regmap_read(eth->ethsys, ETHSYS_SYSCFG, &val);
		if (val & SYSCFG_DRAM_TYPE_DDR2)
			__clear_bit(PHY_INTERFACE_MODE_TRGMII,
				    mac->phylink_config.supported_interfaces);
	}

	if (MTK_HAS_CAPS(mac->hw->soc->caps, MTK_SGMII)) {
		__set_bit(PHY_INTERFACE_MODE_SGMII,
			  mac->phylink_config.pcs_interfaces);
		__set_bit(PHY_INTERFACE_MODE_1000BASEX,
			  mac->phylink_config.pcs_interfaces);
		__set_bit(PHY_INTERFACE_MODE_2500BASEX,
			  mac->phylink_config.pcs_interfaces);

		if (mtk_is_netsys_v3_or_greater(mac->hw)) {
			__set_bit(PHY_INTERFACE_MODE_5GBASER,
				mac->phylink_config.pcs_interfaces);
			__set_bit(PHY_INTERFACE_MODE_10GBASER,
				mac->phylink_config.pcs_interfaces);
			__set_bit(PHY_INTERFACE_MODE_USXGMII,
				mac->phylink_config.pcs_interfaces);

			/* Without a count, phylink skips fill_available_pcs
			 * and only a PCS provider registered after this MAC
			 * is ever attached.
			 */
			mac->phylink_config.num_possible_pcs =
				fwnode_phylink_pcs_count(of_fwnode_handle(np));
		} else {
			if (MTK_HAS_CAPS(eth->soc->caps, MTK_SHARED_SGMII)) {
				/* single LynxI PCS used by either GMAC */
				if (!test_bit(phy_mode, eth->sgmii_pcs[0]->supported_interfaces))
					goto no_pcs;
				if (eth->shared_sgmii_used) {
					err = -EBUSY;
					goto free_netdev;
				}
				sid = 0;
				eth->shared_sgmii_used = true;
			} else {
				sid = id;
			}
		}

		phy_interface_or(mac->phylink_config.supported_interfaces,
				 mac->phylink_config.supported_interfaces,
				 mac->phylink_config.pcs_interfaces);
	}

no_pcs:
	if (mtk_is_netsys_v3_or_greater(mac->hw) &&
	    MTK_HAS_CAPS(mac->hw->soc->caps, MTK_ESW) &&
	    id == MTK_GMAC1_ID) {
		mac->phylink_config.mac_capabilities = MAC_ASYM_PAUSE |
						       MAC_SYM_PAUSE |
						       MAC_10000FD;
		phy_interface_zero(mac->phylink_config.supported_interfaces);
		__set_bit(PHY_INTERFACE_MODE_INTERNAL,
			  mac->phylink_config.supported_interfaces);
	} else if (MTK_HAS_CAPS(mac->hw->soc->caps, MTK_USXGMII)) {
		mac->phylink_config.mac_capabilities |= MAC_5000FD | MAC_10000FD;
		__set_bit(PHY_INTERFACE_MODE_5GBASER,
			  mac->phylink_config.supported_interfaces);
		__set_bit(PHY_INTERFACE_MODE_10GBASER,
			  mac->phylink_config.supported_interfaces);
		__set_bit(PHY_INTERFACE_MODE_USXGMII,
			  mac->phylink_config.supported_interfaces);
	}

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628))
		mac_ops = &rt5350_phylink_ops;

	if (MTK_HAS_CAPS(mac->hw->soc->caps, MTK_2P5GPHY) &&
	    id == MTK_GMAC2_ID)
		__set_bit(PHY_INTERFACE_MODE_INTERNAL,
			  mac->phylink_config.supported_interfaces);

	/* LPI wake-up timing is only verified on MTK_GMAC_EEE SoCs */
	if (MTK_HAS_CAPS(eth->soc->caps, MTK_GMAC_EEE)) {
		phy_interface_copy(mac->phylink_config.lpi_interfaces,
				   mac->phylink_config.supported_interfaces);
		__clear_bit(PHY_INTERFACE_MODE_2500BASEX,
			    mac->phylink_config.lpi_interfaces);
		for (i = 0; i < PHY_INTERFACE_MODE_MAX; i++)
			if (mtk_interface_mode_is_xgmii(eth, i))
				__clear_bit(i,
					    mac->phylink_config.lpi_interfaces);
	}

	SET_NETDEV_DEV(eth->netdev[id], eth->dev);
	eth->netdev[id]->watchdog_timeo = 5 * HZ;
	eth->netdev[id]->netdev_ops = &mtk_netdev_ops;
	eth->netdev[id]->base_addr = (unsigned long)eth->base;

	eth->netdev[id]->hw_features = eth->soc->hw_features;
	if (eth->hwlro)
		eth->netdev[id]->hw_features |= NETIF_F_LRO;

	eth->netdev[id]->vlan_features = eth->soc->hw_features &
		~NETIF_F_HW_VLAN_CTAG_TX;
	eth->netdev[id]->features |= eth->soc->hw_features;
	eth->netdev[id]->ethtool_ops = &mtk_ethtool_ops;

	eth->netdev[id]->irq = eth->irq_fe[MTK_FE_IRQ_SHARED];
	eth->netdev[id]->dev.of_node = np;

	phylink = phylink_create(&mac->phylink_config,
				 of_fwnode_handle(mac->of_node),
				 phy_mode, mac_ops);
	if (IS_ERR(phylink)) {
		err = PTR_ERR(phylink);
		goto free_netdev;
	}

	mac->phylink = phylink;

	mtk_set_max_mtu(mac);

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_QDMA)) {
		mac->device_notifier.notifier_call = mtk_device_event;
		register_netdevice_notifier(&mac->device_notifier);
	}

	if (mtk_page_pool_enabled(eth))
		eth->netdev[id]->xdp_features = NETDEV_XDP_ACT_BASIC |
						NETDEV_XDP_ACT_REDIRECT |
						NETDEV_XDP_ACT_NDO_XMIT |
						NETDEV_XDP_ACT_NDO_XMIT_SG;

	return 0;

free_netdev:
	free_netdev(eth->netdev[id]);
	return err;
}

static int mtk_mac_assign_address(struct mtk_eth *eth, int i, bool test_defer_only)
{
	int err = of_get_ethdev_address(eth->mac[i]->of_node, eth->netdev[i]);

	if (err == -EPROBE_DEFER)
		return err;

	if (test_defer_only)
		return 0;

	if (err) {
		/* If the mac address is invalid, use random mac address */
		eth_hw_addr_random(eth->netdev[i]);
		dev_info(eth->dev, "generated random MAC address %pM\n",
			eth->netdev[i]->dev_addr);
	}

	return 0;
}

void mtk_eth_set_dma_device(struct mtk_eth *eth, struct device *dma_dev)
{
	struct net_device *dev, *tmp;
	LIST_HEAD(dev_list);
	int i;

	rtnl_lock();

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		dev = eth->netdev[i];

		if (!dev || !(dev->flags & IFF_UP))
			continue;

		list_add_tail(&dev->close_list, &dev_list);
		netdev_lock_ops(dev);
	}

	netif_close_many(&dev_list, false);

	list_for_each_entry(dev, &dev_list, close_list)
		netdev_unlock_ops(dev);

	eth->dma_dev = dma_dev;

	list_for_each_entry_safe(dev, tmp, &dev_list, close_list) {
		list_del_init(&dev->close_list);
		dev_open(dev, NULL);
	}

	rtnl_unlock();
}

static int mtk_sgmii_init(struct mtk_eth *eth)
{
	struct device_node *np;
	struct regmap *regmap;
	u32 flags = 0;
	int i;

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		np = of_parse_phandle(eth->dev->of_node, "mediatek,sgmiisys", i);
		if (!np)
			break;

		regmap = syscon_node_to_regmap(np);
		if (IS_ERR(regmap)) {
			of_node_put(np);

		if (of_property_read_bool(np->parent, "mediatek,phya_trx_ck"))
			flags |= MTK_SGMII_FLAG_PHYA_TRX_CK;

		of_node_put(np);

		if (IS_ERR(regmap))
			return PTR_ERR(regmap);
		}

		eth->sgmii_pcs[i] = mtk_pcs_lynxi_create(eth->dev,
							 of_fwnode_handle(np),
							 regmap,
							 eth->soc->ana_rgc3);
		of_node_put(np);
	}

	return 0;
}

static int mtk_setup_legacy_sram(struct mtk_eth *eth, struct resource *res)
{
	dev_warn(eth->dev, "legacy DT: using hard-coded SRAM offset.\n");

	if (res->start + MTK_ETH_SRAM_OFFSET + MTK_ETH_NETSYS_V2_SRAM_SIZE - 1 >
	    res->end)
		return -EINVAL;

	eth->sram_pool = devm_gen_pool_create(eth->dev,
					      const_ilog2(MTK_ETH_SRAM_GRANULARITY),
					      NUMA_NO_NODE, dev_name(eth->dev));

	if (IS_ERR(eth->sram_pool))
		return PTR_ERR(eth->sram_pool);

	return gen_pool_add_virt(eth->sram_pool,
				 (unsigned long)eth->base + MTK_ETH_SRAM_OFFSET,
				 res->start + MTK_ETH_SRAM_OFFSET,
				 MTK_ETH_NETSYS_V2_SRAM_SIZE, NUMA_NO_NODE);
}

static int mtk_probe(struct platform_device *pdev)
{
	struct resource *res = NULL;
	struct device_node *mac_np;
	u8 lro_irq, lro_ring;
	struct mtk_eth *eth;
	char *irqname;
	int err, i;

	eth = devm_kzalloc(&pdev->dev, sizeof(*eth), GFP_KERNEL);
	if (!eth)
		return -ENOMEM;

	eth->soc = of_device_get_match_data(&pdev->dev);

	eth->dev = &pdev->dev;
	eth->dma_dev = &pdev->dev;
	eth->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(eth->base))
		return PTR_ERR(eth->base);

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628))
		eth->ip_align = NET_IP_ALIGN;
	eth->rx_copybreak = MTK_RX_COPYBREAK_DEFAULT;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_36BIT_DMA)) {
		err = dma_set_mask(&pdev->dev, DMA_BIT_MASK(36));
		if (!err)
			err = dma_set_coherent_mask(&pdev->dev, DMA_BIT_MASK(32));

		if (err) {
			dev_err(&pdev->dev, "Wrong DMA config\n");
			return -EINVAL;
		}
	}

	spin_lock_init(&eth->page_lock);
	spin_lock_init(&eth->tx_irq_lock);
	mtk_qos_init(eth);
	spin_lock_init(&eth->rx_irq_lock);
	spin_lock_init(&eth->dim_lock);

	eth->rx_dim.mode = DIM_CQ_PERIOD_MODE_START_FROM_EQE;
	INIT_WORK(&eth->rx_dim.work, mtk_dim_rx);
	atomic_set(&eth->reset.force, dma_recovery);
	INIT_DELAYED_WORK(&eth->reset.monitor_work, mtk_hw_reset_monitor_work);
	INIT_DELAYED_WORK(&eth->stats_work, mtk_stats_work);
	spin_lock_init(&eth->qdma_page_lock);
	spin_lock_init(&eth->fe_drop_lock);
	spin_lock_init(&eth->lro_lock);

	eth->tx_dim.mode = DIM_CQ_PERIOD_MODE_START_FROM_EQE;
	INIT_WORK(&eth->tx_dim.work, mtk_dim_tx);

	if (!MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628)) {
		eth->ethsys = syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							      "mediatek,ethsys");
		if (IS_ERR(eth->ethsys)) {
			dev_err(&pdev->dev, "no ethsys regmap found\n");
			return PTR_ERR(eth->ethsys);
		}
	}

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_INFRA)) {
		eth->infra = syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							     "mediatek,infracfg");
		if (IS_ERR(eth->infra)) {
			dev_err(&pdev->dev, "no infracfg regmap found\n");
			return PTR_ERR(eth->infra);
		}
	}

	if (of_dma_is_coherent(pdev->dev.of_node)) {
		struct regmap *cci;

		cci = syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
						      "cci-control-port");
		/* enable CPU/bus coherency */
		if (!IS_ERR(cci))
			regmap_write(cci, 0, 3);
	}

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_SGMII) &&
	    !mtk_is_netsys_v3_or_greater(eth)) {
		err = mtk_sgmii_init(eth);

		if (err)
			return err;
	}

	if (eth->soc->required_pctl) {
		eth->pctl = syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
							    "mediatek,pctl");
		if (IS_ERR(eth->pctl)) {
			dev_err(&pdev->dev, "no pctl regmap found\n");
			err = PTR_ERR(eth->pctl);
			goto err_destroy_sgmii;
		}
	}

	if (mtk_is_netsys_v2_or_greater(eth)) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		if (!res) {
			err = -EINVAL;
			goto err_destroy_sgmii;
		}

		if (MTK_HAS_CAPS(eth->soc->caps, MTK_SRAM)) {
			eth->sram_pool = of_gen_pool_get(pdev->dev.of_node,
							 "sram", 0);
			if (!eth->sram_pool) {
				if (!mtk_is_netsys_v3_or_greater(eth)) {
					err = mtk_setup_legacy_sram(eth, res);
					if (err)
						goto err_destroy_sgmii;
				} else {
					dev_err(&pdev->dev,
						"Could not get SRAM pool\n");
					err = -EINVAL;
					goto err_destroy_sgmii;
				}
			}
		}
	}

	if (eth->soc->offload_version) {
		for (i = 0;; i++) {
			struct device_node *np;
			phys_addr_t wdma_phy;
			u32 wdma_base;

			if (i >= ARRAY_SIZE(eth->soc->reg_map->wdma_base))
				break;

			np = of_parse_phandle(pdev->dev.of_node,
					      "mediatek,wed", i);
			if (!np)
				break;

			wdma_base = eth->soc->reg_map->wdma_base[i];
			wdma_phy = res ? res->start + wdma_base : 0;
			mtk_wed_add_hw(np, eth, eth->base + wdma_base,
				       wdma_phy, i);
		}
	}

	err = mtk_get_irqs_fe(pdev, eth);
	if (err)
		goto err_wed_exit;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_PDMA_INT)) {
		err = mtk_get_irqs_pdma(pdev, eth);
		if (err)
			goto err_wed_exit;
	}

	for (i = 0; i < ARRAY_SIZE(eth->clks); i++) {
		eth->clks[i] = devm_clk_get(eth->dev,
					    mtk_clks_source_name[i]);
		if (IS_ERR(eth->clks[i])) {
			if (PTR_ERR(eth->clks[i]) == -EPROBE_DEFER) {
				err = -EPROBE_DEFER;
				goto err_wed_exit;
			}
			if (eth->soc->required_clks & BIT(i)) {
				dev_err(&pdev->dev, "clock %s not found\n",
					mtk_clks_source_name[i]);
				err = -EINVAL;
				goto err_wed_exit;
			}
			eth->clks[i] = NULL;
		}
	}

	eth->msg_enable = netif_msg_init(mtk_msg_level, MTK_DEFAULT_MSG_ENABLE);
	INIT_WORK(&eth->pending_work, mtk_pending_work);
	INIT_WORK(&eth->rx_buf_len_work, mtk_rx_buf_len_work);

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSS))
		mtk_rss_params_init(eth);

	err = mtk_hw_init(eth, false);
	if (err)
		goto err_wed_exit;

	eth->hwlro = MTK_HAS_CAPS(eth->soc->caps, MTK_HWLRO);

	for_each_child_of_node(pdev->dev.of_node, mac_np) {
		if (!of_device_is_compatible(mac_np,
					     "mediatek,eth-mac"))
			continue;

		if (!of_device_is_available(mac_np))
			continue;

		err = mtk_add_mac(eth, mac_np);
		if (err) {
			of_node_put(mac_np);
			goto err_deinit_hw;
		}
	}

	/* check if all MAC address providers are available and return
	 * -EPROBE_DEFER in case at least one of them is not ready
	 */
	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i])
			continue;

		err = mtk_mac_assign_address(eth, i, true);
		if (err)
			goto err_deinit_hw;
	}

	/* now actually assign MAC addresses to netdevs */
	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i])
			continue;

		err = mtk_mac_assign_address(eth, i, false);
		if (err)
			goto err_deinit_hw;
	}

	err = mtk_napi_init(eth);
	if (err)
		goto err_free_dev;

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_SHARED_INT)) {
		err = devm_request_irq(eth->dev, eth->irq_fe[MTK_FE_IRQ_SHARED],
				       mtk_handle_irq, 0,
				       dev_name(eth->dev), eth);
	} else {
		irqname = devm_kasprintf(eth->dev, GFP_KERNEL, "%s TX",
					 dev_name(eth->dev));
		err = devm_request_irq(eth->dev, eth->irq_fe[MTK_FE_IRQ_TX],
				       mtk_handle_irq_tx, 0,
				       irqname, eth);
		if (err)
			goto err_free_dev;

		if (MTK_HAS_CAPS(eth->soc->caps, MTK_PDMA_INT)) {
			irqname = devm_kasprintf(eth->dev, GFP_KERNEL, "%s PDMA RX %d",
						 dev_name(eth->dev), 0);
			err = devm_request_irq(eth->dev, eth->irq_pdma[0],
					       mtk_handle_irq_rx, IRQF_SHARED,
					       irqname, &eth->rx_napi[0]);
			if (err)
				goto err_free_dev;

			if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSS)) {
				for (i = 1; i < MTK_RX_RSS_NUM(eth); i++) {
					irqname = devm_kasprintf(eth->dev, GFP_KERNEL,
								 "%s PDMA RX %d",
								 dev_name(eth->dev), i);
					err = devm_request_irq(eth->dev,
							       eth->irq_pdma[MTK_RSS_RING(i)],
							       mtk_handle_irq_rx, IRQF_SHARED,
							       irqname,
							       &eth->rx_napi[MTK_RSS_RING(i)]);
					if (err)
						goto err_free_dev;
				}
			}

			if (eth->hwlro) {
				for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++) {
					lro_irq = MTK_HW_LRO_IRQ(eth, i);
					lro_ring = MTK_HW_LRO_RING(eth, i);
					irqname = devm_kasprintf(eth->dev, GFP_KERNEL,
								 "%s LRO RX %d",
								 dev_name(eth->dev), i);
					/* a paired LRO ring interrupts on the line
					 * of its normal ring, whose handler takes it
					 */
					if (mtk_lro_paired(eth, i))
						continue;
					err = devm_request_irq(eth->dev,
							       eth->irq_pdma[lro_irq],
							       mtk_handle_irq_rx, IRQF_SHARED,
							       irqname,
							       &eth->rx_napi[lro_ring]);
					if (err)
						goto err_free_dev;
				}
			}
		} else {
			irqname = devm_kasprintf(eth->dev, GFP_KERNEL, "%s RX",
						 dev_name(eth->dev));
			err = devm_request_irq(eth->dev, eth->irq_fe[MTK_FE_IRQ_RX],
					       mtk_handle_irq_rx, 0,
					       irqname, &eth->rx_napi[0]);
			if (err)
				goto err_free_dev;
		}
	}

	/* No MT7628/88 support yet */
	if (!MTK_HAS_CAPS(eth->soc->caps, MTK_SOC_MT7628)) {
		err = mtk_mdio_init(eth);
		if (err)
			goto err_free_dev;
	}

	if (eth->soc->offload_version) {
		u8 ppe_num = eth->soc->ppe_num;

		ppe_num = min_t(u8, ARRAY_SIZE(eth->ppe), ppe_num);
		for (i = 0; i < ppe_num; i++) {
			u32 ppe_addr = eth->soc->reg_map->ppe_base;

			ppe_addr += (i == 2 ? 0xc00 : i * 0x400);
			eth->ppe[i] = mtk_ppe_init(eth, eth->base + ppe_addr, i);

			if (!eth->ppe[i]) {
				err = -ENOMEM;
				goto err_deinit_ppe;
			}
			err = mtk_eth_offload_init(eth, i);

			if (err)
				goto err_deinit_ppe;
		}
	}

	/* we run 2 devices on the same DMA ring so we need a dummy device
	 * for NAPI to work. Allocate it before registering the netdevs so a
	 * concurrent ndo_open (e.g. netifd bringing the first netdev up the
	 * instant it is registered) never observes eth->dummy_dev == NULL in
	 * mtk_dma_init() -> mtk_rx_alloc() -> __xdp_rxq_info_reg() (net/core/xdp.c
	 * "Missing net_device from driver") and fails the first open.
	 */
	eth->dummy_dev = alloc_netdev_dummy(0);
	if (!eth->dummy_dev) {
		err = -ENOMEM;
		dev_err(eth->dev, "failed to allocated dummy device\n");
		goto err_deinit_ppe;
	}
	strcpy(eth->dummy_dev->name, "mtk_eth");

	/* Before the NAPIs are added, so that their kthreads are created in
	 * the order below (tx, rx ring 0, RSS rings, HW LRO rings).
	 */
	if (napi_threaded)
		netif_threaded_enable(eth->dummy_dev);

	netif_napi_add(eth->dummy_dev, &eth->tx_napi, mtk_napi_tx);
	netif_napi_add(eth->dummy_dev, &eth->rx_napi[0].napi, mtk_napi_rx);

	if (MTK_HAS_CAPS(eth->soc->caps, MTK_RSS)) {
		for (i = 1; i < MTK_RX_RSS_NUM(eth); i++)
			netif_napi_add(eth->dummy_dev, &eth->rx_napi[MTK_RSS_RING(i)].napi,
				       mtk_napi_rx);
	}

	if (eth->hwlro) {
		for (i = 0; i < MTK_HW_LRO_RING_NUM(eth); i++) {
			netif_napi_add(eth->dummy_dev, &eth->rx_napi[MTK_HW_LRO_RING(eth, i)].napi,
				       mtk_napi_rx);
		}
	}

	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i])
			continue;

		err = register_netdev(eth->netdev[i]);
		if (err) {
			dev_err(eth->dev, "error bringing up device\n");
			goto err_unreg_netdev;
		} else
			netif_info(eth, probe, eth->netdev[i],
				   "mediatek frame engine at 0x%08lx, irq %d\n",
				   eth->netdev[i]->base_addr, eth->irq_fe[MTK_FE_IRQ_SHARED]);
	}

	mtketh_debugfs_init(eth);
	debug_proc_init(eth);
	eth->rx_buf_len = MTK_MAX_RX_LENGTH;

	if (eth->hwlro && mtk_is_netsys_v3_or_greater(eth)) {
		eth->lro_inet_nb.notifier_call = mtk_lro_inetaddr_event;
		register_inetaddr_notifier(&eth->lro_inet_nb);
	}

	platform_set_drvdata(pdev, eth);
	schedule_delayed_work(&eth->reset.monitor_work,
			      MTK_DMA_MONITOR_TIMEOUT);
	schedule_delayed_work(&eth->stats_work, MTK_STATS_DRAIN_TIMEOUT);

	return 0;

err_unreg_netdev:
	mtk_unreg_dev(eth);
err_deinit_ppe:
	/* A netdev opened while probe was still registering can have queued
	 * the frame-engine reset worker, which takes rtnl and drives the
	 * hardware; cancel it before anything below is torn down.
	 */
	cancel_work_sync(&eth->pending_work);
	if (eth->dummy_dev) {
		mtk_napi_del(eth);
		free_netdev(eth->dummy_dev);
	}

	mtk_ppe_deinit(eth);
	mtk_mdio_cleanup(eth);
err_free_dev:
	mtk_free_dev(eth);
err_deinit_hw:
	mtk_hw_deinit(eth);
err_wed_exit:
	mtk_wed_exit();
err_destroy_sgmii:
	mtk_sgmii_destroy(eth);

	return err;
}

static void mtk_remove(struct platform_device *pdev)
{
	struct mtk_eth *eth = platform_get_drvdata(pdev);
	struct mtk_mac *mac;
	int i;

	if (eth->lro_inet_nb.notifier_call)
		unregister_inetaddr_notifier(&eth->lro_inet_nb);

	/* stop all devices to make sure that dma is properly shut down */
	for (i = 0; i < MTK_MAX_DEVS; i++) {
		if (!eth->netdev[i])
			continue;
		mtk_stop(eth->netdev[i]);
		mac = netdev_priv(eth->netdev[i]);
		phylink_disconnect_phy(mac->phylink);
	}

	mtk_wed_exit();
	mtk_hw_deinit(eth);

	mtk_napi_del(eth);

	mtk_cleanup(eth);
	free_netdev(eth->dummy_dev);
	mtk_mdio_cleanup(eth);
}

#define DESC_SIZE(struct_name)				\
	.desc_size = sizeof(struct_name),		\
	.desc_shift = const_ilog2(sizeof(struct_name))

static const struct mtk_soc_data mt2701_data = {
	.reg_map = &mtk_reg_map,
	.caps = MT7623_CAPS | MTK_HWLRO,
	.hw_features = MTK_HW_FEATURES,
	.required_clks = MT7623_CLKS_BITMAP,
	.required_pctl = true,
	.version = 1,
	.rss_num = 0,
	.tx = {
		DESC_SIZE(struct mtk_tx_dma),
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
		.dma_size = MTK_DMA_SIZE(2K),
		.fq_dma_size = MTK_DMA_SIZE(2K),
	},
	.rx = {
		DESC_SIZE(struct mtk_rx_dma),
		.dma_l4_valid = RX_DMA_L4_VALID,
		.dma_size = MTK_DMA_SIZE(2K),
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
	},
};

static const struct mtk_soc_data mt7621_data = {
	.reg_map = &mtk_reg_map,
	.caps = MT7621_CAPS,
	.hw_features = MTK_HW_FEATURES,
	.required_clks = MT7621_CLKS_BITMAP,
	.required_pctl = false,
	.version = 1,
	.offload_version = 1,
	.ppe_num = 1,
	.hash_offset = 2,
	.foe_entry_size = MTK_FOE_ENTRY_V1_SIZE,
	.rss_num = 0,
	.tx = {
		DESC_SIZE(struct mtk_tx_dma),
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
		.dma_size = MTK_DMA_SIZE(2K),
		.fq_dma_size = MTK_DMA_SIZE(2K),
	},
	.rx = {
		DESC_SIZE(struct mtk_rx_dma),
		.dma_l4_valid = RX_DMA_L4_VALID,
		.dma_size = MTK_DMA_SIZE(2K),
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
	},
};

static const struct mtk_soc_data mt7622_data = {
	.reg_map = &mtk_reg_map,
	.ana_rgc3 = 0x2028,
	.caps = MT7622_CAPS | MTK_HWLRO,
	.hw_features = MTK_HW_FEATURES,
	.required_clks = MT7622_CLKS_BITMAP,
	.required_pctl = false,
	.version = 1,
	.offload_version = 2,
	.ppe_num = 1,
	.hash_offset = 2,
	.has_accounting = true,
	.foe_entry_size = MTK_FOE_ENTRY_V1_SIZE,
	.rss_num = 0,
	.tx = {
		DESC_SIZE(struct mtk_tx_dma),
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
		.dma_size = MTK_DMA_SIZE(2K),
		.fq_dma_size = MTK_DMA_SIZE(2K),
	},
	.rx = {
		DESC_SIZE(struct mtk_rx_dma),
		.dma_l4_valid = RX_DMA_L4_VALID,
		.dma_size = MTK_DMA_SIZE(2K),
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
	},
};

static const struct mtk_soc_data mt7623_data = {
	.reg_map = &mtk_reg_map,
	.caps = MT7623_CAPS | MTK_HWLRO,
	.hw_features = MTK_HW_FEATURES,
	.required_clks = MT7623_CLKS_BITMAP,
	.required_pctl = true,
	.version = 1,
	.offload_version = 1,
	.ppe_num = 1,
	.hash_offset = 2,
	.foe_entry_size = MTK_FOE_ENTRY_V1_SIZE,
	.disable_pll_modes = true,
	.rss_num = 0,
	.tx = {
		DESC_SIZE(struct mtk_tx_dma),
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
		.dma_size = MTK_DMA_SIZE(2K),
		.fq_dma_size = MTK_DMA_SIZE(2K),
	},
	.rx = {
		DESC_SIZE(struct mtk_rx_dma),
		.dma_l4_valid = RX_DMA_L4_VALID,
		.dma_size = MTK_DMA_SIZE(2K),
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
	},
};

static const struct mtk_soc_data mt7629_data = {
	.reg_map = &mtk_reg_map,
	.ana_rgc3 = 0x128,
	.caps = MT7629_CAPS | MTK_HWLRO,
	.hw_features = MTK_HW_FEATURES,
	.required_clks = MT7629_CLKS_BITMAP,
	.required_pctl = false,
	.has_accounting = true,
	.version = 1,
	.rss_num = 0,
	.tx = {
		DESC_SIZE(struct mtk_tx_dma),
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
		.dma_size = MTK_DMA_SIZE(2K),
		.fq_dma_size = MTK_DMA_SIZE(2K),
	},
	.rx = {
		DESC_SIZE(struct mtk_rx_dma),
		.dma_l4_valid = RX_DMA_L4_VALID,
		.dma_size = MTK_DMA_SIZE(2K),
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
	},
};

static const struct mtk_soc_data mt7981_data = {
	.reg_map = &mt7986_reg_map,
	.ana_rgc3 = 0x128,
	.caps = MT7981_CAPS,
	.hw_features = MTK_HW_FEATURES,
	.required_clks = MT7981_CLKS_BITMAP,
	.required_pctl = false,
	.version = 2,
	.offload_version = 2,
	.ppe_num = 2,
	.hash_offset = 4,
	.has_accounting = true,
	.foe_entry_size = MTK_FOE_ENTRY_V2_SIZE,
	.rss_num = 4,
	.tx = {
		DESC_SIZE(struct mtk_tx_dma_v2),
		.dma_max_len = MTK_TX_DMA_BUF_LEN_V2,
		.dma_len_offset = 8,
		.dma_size = MTK_DMA_SIZE(4K),
		.fq_dma_size = MTK_DMA_SIZE(2K),
	},
	.rx = {
		DESC_SIZE(struct mtk_rx_dma),
		.dma_l4_valid = RX_DMA_L4_VALID,
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
		.dma_size = MTK_DMA_SIZE(2K),
	},
};

static const struct mtk_soc_data mt7986_data = {
	.reg_map = &mt7986_reg_map,
	.ana_rgc3 = 0x128,
	.caps = MT7986_CAPS,
	.hw_features = MTK_HW_FEATURES,
	.required_clks = MT7986_CLKS_BITMAP,
	.required_pctl = false,
	.version = 2,
	.offload_version = 2,
	.ppe_num = 2,
	.hash_offset = 4,
	.has_accounting = true,
	.foe_entry_size = MTK_FOE_ENTRY_V2_SIZE,
	.rss_num = 4,
	.tx = {
		DESC_SIZE(struct mtk_tx_dma_v2),
		.dma_max_len = MTK_TX_DMA_BUF_LEN_V2,
		.dma_len_offset = 8,
		.dma_size = MTK_DMA_SIZE(2K),
		.fq_dma_size = MTK_DMA_SIZE(2K),
	},
	.rx = {
		DESC_SIZE(struct mtk_rx_dma),
		.dma_l4_valid = RX_DMA_L4_VALID,
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
		.dma_size = MTK_DMA_SIZE(2K),
	},
};

static const struct mtk_soc_data mt7987_data = {
	.reg_map = &mt7988_reg_map,
	.ana_rgc3 = 0x128,
	.caps = MT7987_CAPS,
	.hw_features = MTK_HW_FEATURES,
	.required_clks = MT7987_CLKS_BITMAP,
	.required_pctl = false,
	.version = 3,
	.offload_version = 2,
	.ppe_num = 2,
	.hash_offset = 4,
	.has_accounting = true,
	.foe_entry_size = MTK_FOE_ENTRY_V3_SIZE,
	.rss_num = 4,
	.tx = {
		DESC_SIZE(struct mtk_tx_dma_v2),
		.dma_max_len = MTK_TX_DMA_BUF_LEN_V2,
		.dma_len_offset = 8,
		.dma_size = MTK_DMA_SIZE(2K),
		.fq_dma_size = MTK_DMA_SIZE(4K),
	},
	.rx = {
		DESC_SIZE(struct mtk_rx_dma_v2),
		//.irq_done_mask = MTK_RX_DONE_INT_V2,
		.dma_l4_valid = RX_DMA_L4_VALID_V2,
		.dma_max_len = MTK_TX_DMA_BUF_LEN_V2,
		.dma_len_offset = 8,
		.dma_size = MTK_DMA_SIZE(2K),
	},
};

static const struct mtk_soc_data mt7988_data = {
	.reg_map = &mt7988_reg_map,
	.ana_rgc3 = 0x128,
	.caps = MT7988_CAPS,
	.hw_features = MTK_HW_FEATURES,
	.required_clks = MT7988_CLKS_BITMAP,
	.required_pctl = false,
	.version = 3,
	.offload_version = 2,
	.ppe_num = 3,
	.hash_offset = 4,
	.has_accounting = true,
	.foe_entry_size = MTK_FOE_ENTRY_V3_SIZE,
	.rss_num = 4,
	.tx = {
		DESC_SIZE(struct mtk_tx_dma_v2),
		.dma_max_len = MTK_TX_DMA_BUF_LEN_V2,
		.dma_len_offset = 8,
		.dma_size = MTK_DMA_SIZE(4K),
		.fq_dma_size = MTK_DMA_SIZE(4K),
	},
	.rx = {
		DESC_SIZE(struct mtk_rx_dma_v2),
		.dma_l4_valid = RX_DMA_L4_VALID_V2,
		.dma_max_len = MTK_TX_DMA_BUF_LEN_V2,
		.dma_len_offset = 8,
		.dma_size = MTK_DMA_SIZE(1K),
	},
};

static const struct mtk_soc_data rt5350_data = {
	.reg_map = &mt7628_reg_map,
	.caps = MT7628_CAPS,
	.hw_features = MTK_HW_FEATURES_MT7628,
	.required_clks = MT7628_CLKS_BITMAP,
	.required_pctl = false,
	.version = 1,
	.rss_num = 0,
	.tx = {
		DESC_SIZE(struct mtk_tx_dma),
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
		.dma_size = MTK_DMA_SIZE(2K),
	},
	.rx = {
		DESC_SIZE(struct mtk_rx_dma),
		.dma_l4_valid = RX_DMA_L4_VALID_PDMA,
		.dma_max_len = MTK_TX_DMA_BUF_LEN,
		.dma_len_offset = 16,
		.dma_size = MTK_DMA_SIZE(2K),
	},
};

const struct of_device_id of_mtk_match[] = {
	{ .compatible = "mediatek,mt2701-eth", .data = &mt2701_data },
	{ .compatible = "mediatek,mt7621-eth", .data = &mt7621_data },
	{ .compatible = "mediatek,mt7622-eth", .data = &mt7622_data },
	{ .compatible = "mediatek,mt7623-eth", .data = &mt7623_data },
	{ .compatible = "mediatek,mt7629-eth", .data = &mt7629_data },
	{ .compatible = "mediatek,mt7981-eth", .data = &mt7981_data },
	{ .compatible = "mediatek,mt7986-eth", .data = &mt7986_data },
	{ .compatible = "mediatek,mt7987-eth", .data = &mt7987_data },
	{ .compatible = "mediatek,mt7988-eth", .data = &mt7988_data },
	{ .compatible = "ralink,rt5350-eth", .data = &rt5350_data },
	{},
};
MODULE_DEVICE_TABLE(of, of_mtk_match);

static struct platform_driver mtk_driver = {
	.probe = mtk_probe,
	.remove = mtk_remove,
	.driver = {
		.name = "mtk_soc_eth",
		.of_match_table = of_mtk_match,
	},
};

module_platform_driver(mtk_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("John Crispin <blogic@openwrt.org>");
MODULE_DESCRIPTION("Ethernet driver for MediaTek SoC");
MODULE_IMPORT_NS("NETDEV_INTERNAL");
