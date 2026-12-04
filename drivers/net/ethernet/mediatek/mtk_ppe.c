// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (C) 2020 Felix Fietkau <nbd@nbd.name> */

#include <linux/kernel.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/etherdevice.h>
#include <linux/platform_device.h>
#include <linux/unaligned.h>
#include <linux/if_ether.h>
#include <linux/if_vlan.h>

#include <net/dst_metadata.h>
#include <net/dsa.h>
#include <net/ipv6.h>
#include <net/dsfield.h>

#include "mtk_eth_soc.h"
#include <linux/jhash.h>
#include <linux/soc/mediatek/mtk_tops.h>
#include <net/dsa.h>
#include "mtk_ppe.h"
#include "mtk_ppe_regs.h"

static DEFINE_SPINLOCK(ppe_lock);

static const struct rhashtable_params mtk_flow_l2_ht_params = {
	.head_offset = offsetof(struct mtk_flow_entry, l2_node),
	.key_offset = offsetof(struct mtk_flow_entry, data.bridge),
	.key_len = offsetof(struct mtk_foe_bridge, key_end),
	.automatic_shrinking = true,
};

static void ppe_w32(struct mtk_ppe *ppe, u32 reg, u32 val)
{
	writel(val, ppe->base + reg);
}

static u32 ppe_r32(struct mtk_ppe *ppe, u32 reg)
{
	return readl(ppe->base + reg);
}

static u32 ppe_m32(struct mtk_ppe *ppe, u32 reg, u32 mask, u32 set)
{
	u32 val;

	val = ppe_r32(ppe, reg);
	val &= ~mask;
	val |= set;
	ppe_w32(ppe, reg, val);

	return val;
}

static u32 ppe_set(struct mtk_ppe *ppe, u32 reg, u32 val)
{
	return ppe_m32(ppe, reg, 0, val);
}

static u32 ppe_clear(struct mtk_ppe *ppe, u32 reg, u32 val)
{
	return ppe_m32(ppe, reg, val, 0);
}

static u32 mtk_eth_timestamp(struct mtk_eth *eth)
{
	return mtk_r32(eth, 0x0010) & mtk_get_ib1_ts_mask(eth);
}

static int mtk_ppe_wait_busy(struct mtk_ppe *ppe)
{
	int ret;
	u32 val;

	ret = readl_poll_timeout(ppe->base + MTK_PPE_GLO_CFG, val,
				 !(val & MTK_PPE_GLO_CFG_BUSY),
				 20, MTK_PPE_WAIT_TIMEOUT_US);

	if (ret)
		dev_err(ppe->dev, "PPE table busy");

	return ret;
}

static int mtk_ppe_mib_wait_busy(struct mtk_ppe *ppe)
{
	int ret;
	u32 val;

	ret = readl_poll_timeout_atomic(ppe->base + MTK_PPE_MIB_SER_CR, val,
					!(val & MTK_PPE_MIB_SER_CR_ST),
					20, MTK_PPE_WAIT_TIMEOUT_US);

	if (ret)
		dev_err(ppe->dev, "MIB table busy");

	return ret;
}

static inline struct mtk_foe_accounting *
mtk_ppe_acct_data(struct mtk_ppe *ppe, u16 index)
{
	if (!ppe->acct_table)
		return NULL;

	return ppe->acct_table + index * sizeof(struct mtk_foe_accounting);
}

struct mtk_foe_accounting *mtk_ppe_mib_entry_read(struct mtk_ppe *ppe, u16 index)
{
	u32 val, cnt_r0, cnt_r1, cnt_r2;
	struct mtk_foe_accounting *acct;
	int ret;

	val = FIELD_PREP(MTK_PPE_MIB_SER_CR_ADDR, index) | MTK_PPE_MIB_SER_CR_ST;
	ppe_w32(ppe, MTK_PPE_MIB_SER_CR, val);

	acct = mtk_ppe_acct_data(ppe, index);
	if (!acct)
		return NULL;

	ret = mtk_ppe_mib_wait_busy(ppe);
	if (ret)
		return acct;

	cnt_r0 = readl(ppe->base + MTK_PPE_MIB_SER_R0);
	cnt_r1 = readl(ppe->base + MTK_PPE_MIB_SER_R1);
	cnt_r2 = readl(ppe->base + MTK_PPE_MIB_SER_R2);

	if (mtk_is_netsys_v3_or_greater(ppe->eth)) {
		/* 64 bit for each counter */
		u32 cnt_r3 = readl(ppe->base + MTK_PPE_MIB_SER_R3);
		acct->bytes += ((u64)cnt_r1 << 32) | cnt_r0;
		acct->packets += ((u64)cnt_r3 << 32) | cnt_r2;
	} else {
		/* 48 bit byte counter, 40 bit packet counter */
		u32 byte_cnt_low = FIELD_GET(MTK_PPE_MIB_SER_R0_BYTE_CNT_LOW, cnt_r0);
		u32 byte_cnt_high = FIELD_GET(MTK_PPE_MIB_SER_R1_BYTE_CNT_HIGH, cnt_r1);
		u32 pkt_cnt_low = FIELD_GET(MTK_PPE_MIB_SER_R1_PKT_CNT_LOW, cnt_r1);
		u32 pkt_cnt_high = FIELD_GET(MTK_PPE_MIB_SER_R2_PKT_CNT_HIGH, cnt_r2);
		acct->bytes += ((u64)byte_cnt_high << 32) | byte_cnt_low;
		acct->packets += ((u64)pkt_cnt_high << 16) | pkt_cnt_low;
	}

	return acct;
}

static void mtk_ppe_cache_clear(struct mtk_ppe *ppe)
{
	ppe_set(ppe, MTK_PPE_CACHE_CTL, MTK_PPE_CACHE_CTL_CLEAR);
	ppe_clear(ppe, MTK_PPE_CACHE_CTL, MTK_PPE_CACHE_CTL_CLEAR);
}

static void mtk_ppe_cache_enable(struct mtk_ppe *ppe, bool enable)
{
	mtk_ppe_cache_clear(ppe);

	ppe_m32(ppe, MTK_PPE_CACHE_CTL, MTK_PPE_CACHE_CTL_EN,
		enable * MTK_PPE_CACHE_CTL_EN);
}

static u32 mtk_ppe_hash_entry(struct mtk_eth *eth, struct mtk_foe_entry *e)
{
	u32 hv1, hv2, hv3;
	u32 hash;

	switch (mtk_get_ib1_pkt_type(eth, e->ib1)) {
		case MTK_PPE_PKT_TYPE_IPV4_ROUTE:
		case MTK_PPE_PKT_TYPE_IPV4_HNAPT:
			hv1 = e->ipv4.orig.ports;
			hv2 = e->ipv4.orig.dest_ip;
			hv3 = e->ipv4.orig.src_ip;
			break;
		case MTK_PPE_PKT_TYPE_IPV6_ROUTE_3T:
		case MTK_PPE_PKT_TYPE_IPV6_ROUTE_5T:
			hv1 = e->ipv6.src_ip[3] ^ e->ipv6.dest_ip[3];
			hv1 ^= e->ipv6.ports;

			hv2 = e->ipv6.src_ip[2] ^ e->ipv6.dest_ip[2];
			hv2 ^= e->ipv6.dest_ip[0];

			hv3 = e->ipv6.src_ip[1] ^ e->ipv6.dest_ip[1];
			hv3 ^= e->ipv6.src_ip[0];
			break;
		case MTK_PPE_PKT_TYPE_IPV4_DSLITE:
		case MTK_PPE_PKT_TYPE_IPV6_6RD:
		default:
			WARN_ON_ONCE(1);
			return MTK_PPE_HASH_MASK;
	}

	hash = (hv1 & hv2) | ((~hv1) & hv3);
	hash = (hash >> 24) | ((hash & 0xffffff) << 8);
	hash ^= hv1 ^ hv2 ^ hv3;
	hash ^= hash >> 16;
	hash <<= (ffs(eth->soc->hash_offset) - 1);
	hash &= MTK_PPE_ENTRIES - 1;

	return hash;
}

static inline struct mtk_foe_mac_info *
mtk_foe_entry_l2(struct mtk_eth *eth, struct mtk_foe_entry *entry)
{
	int type = mtk_get_ib1_pkt_type(eth, entry->ib1);

	if (type == MTK_PPE_PKT_TYPE_BRIDGE)
		return &entry->bridge.l2;

	if (type >= MTK_PPE_PKT_TYPE_IPV4_DSLITE)
		return &entry->ipv6.l2;

	return &entry->ipv4.l2;
}

static inline u32 *
mtk_foe_entry_ib2(struct mtk_eth *eth, struct mtk_foe_entry *entry)
{
	int type = mtk_get_ib1_pkt_type(eth, entry->ib1);

	if (type == MTK_PPE_PKT_TYPE_BRIDGE)
		return &entry->bridge.ib2;

	if (type >= MTK_PPE_PKT_TYPE_IPV4_DSLITE)
		return &entry->ipv6.ib2;

	return &entry->ipv4.ib2;
}

int mtk_foe_entry_prepare(struct mtk_eth *eth, struct mtk_foe_entry *entry,
			  int type, int l4proto, u8 pse_port, u8 *src_mac,
			  u8 *dest_mac)
{
	struct mtk_foe_mac_info *l2;
	u32 ports_pad, val;

	memset(entry, 0, sizeof(*entry));

	if (mtk_is_netsys_v2_or_greater(eth)) {
		val = FIELD_PREP(MTK_FOE_IB1_STATE, MTK_FOE_STATE_BIND) |
		      FIELD_PREP(MTK_FOE_IB1_PACKET_TYPE_V2, type) |
		      FIELD_PREP(MTK_FOE_IB1_UDP, l4proto == IPPROTO_UDP) |
		      MTK_FOE_IB1_BIND_CACHE_V2 | MTK_FOE_IB1_BIND_TTL_V2;
		entry->ib1 = val;

		val = FIELD_PREP(MTK_FOE_IB2_DEST_PORT_V2, pse_port) |
		      FIELD_PREP(MTK_FOE_IB2_PORT_AG_V2, 0xf);
	} else {
		int port_mg = eth->soc->offload_version > 1 ? 0 : 0x3f;

		val = FIELD_PREP(MTK_FOE_IB1_STATE, MTK_FOE_STATE_BIND) |
		      FIELD_PREP(MTK_FOE_IB1_PACKET_TYPE, type) |
		      FIELD_PREP(MTK_FOE_IB1_UDP, l4proto == IPPROTO_UDP) |
		      MTK_FOE_IB1_BIND_CACHE | MTK_FOE_IB1_BIND_TTL;
		entry->ib1 = val;

		val = FIELD_PREP(MTK_FOE_IB2_DEST_PORT, pse_port) |
		      FIELD_PREP(MTK_FOE_IB2_PORT_MG, port_mg) |
		      FIELD_PREP(MTK_FOE_IB2_PORT_AG, 0x1f);
	}

	if (is_multicast_ether_addr(dest_mac))
		val |= mtk_get_ib2_multicast_mask(eth);

	ports_pad = 0xa5a5a500 | (l4proto & 0xff);
	if (type == MTK_PPE_PKT_TYPE_IPV4_ROUTE)
		entry->ipv4.orig.ports = ports_pad;
	if (type == MTK_PPE_PKT_TYPE_IPV6_ROUTE_3T)
		entry->ipv6.ports = ports_pad;

	if (type == MTK_PPE_PKT_TYPE_BRIDGE) {
		ether_addr_copy(entry->bridge.src_mac, src_mac);
		ether_addr_copy(entry->bridge.dest_mac, dest_mac);
		entry->bridge.ib2 = val;
		l2 = &entry->bridge.l2;
	} else if (type >= MTK_PPE_PKT_TYPE_IPV4_DSLITE) {
		entry->ipv6.ib2 = val;
		l2 = &entry->ipv6.l2;
	} else {
		entry->ipv4.ib2 = val;
		l2 = &entry->ipv4.l2;
	}

	l2->dest_mac_hi = get_unaligned_be32(dest_mac);
	l2->dest_mac_lo = get_unaligned_be16(dest_mac + 4);
	l2->src_mac_hi = get_unaligned_be32(src_mac);
	l2->src_mac_lo = get_unaligned_be16(src_mac + 4);

	if (type >= MTK_PPE_PKT_TYPE_IPV6_ROUTE_3T)
		l2->etype = ETH_P_IPV6;
	else
		l2->etype = ETH_P_IP;

	return 0;
}

int mtk_foe_entry_set_pse_port(struct mtk_eth *eth,
			       struct mtk_foe_entry *entry, u8 port)
{
	u32 *ib2 = mtk_foe_entry_ib2(eth, entry);
	u32 val = *ib2;

	if (mtk_is_netsys_v2_or_greater(eth)) {
		val &= ~MTK_FOE_IB2_DEST_PORT_V2;
		val |= FIELD_PREP(MTK_FOE_IB2_DEST_PORT_V2, port);
	} else {
		val &= ~MTK_FOE_IB2_DEST_PORT;
		val |= FIELD_PREP(MTK_FOE_IB2_DEST_PORT, port);
	}
	*ib2 = val;

	return 0;
}

int mtk_foe_entry_set_ipv4_tuple(struct mtk_eth *eth,
				 struct mtk_foe_entry *entry, bool egress,
				 __be32 src_addr, __be16 src_port,
				 __be32 dest_addr, __be16 dest_port)
{
	int type = mtk_get_ib1_pkt_type(eth, entry->ib1);
	struct mtk_ipv4_tuple *t;

	switch (type) {
	case MTK_PPE_PKT_TYPE_IPV4_HNAPT:
		if (egress) {
			t = &entry->ipv4.new;
			break;
		}
		fallthrough;
	case MTK_PPE_PKT_TYPE_IPV4_DSLITE:
	case MTK_PPE_PKT_TYPE_IPV4_ROUTE:
		t = &entry->ipv4.orig;
		break;
	case MTK_PPE_PKT_TYPE_IPV6_6RD:
		entry->ipv6_6rd.tunnel_src_ip = be32_to_cpu(src_addr);
		entry->ipv6_6rd.tunnel_dest_ip = be32_to_cpu(dest_addr);
		return 0;
	default:
		WARN_ON_ONCE(1);
		return -EINVAL;
	}

	t->src_ip = be32_to_cpu(src_addr);
	t->dest_ip = be32_to_cpu(dest_addr);

	if (type == MTK_PPE_PKT_TYPE_IPV4_ROUTE)
		return 0;

	t->src_port = be16_to_cpu(src_port);
	t->dest_port = be16_to_cpu(dest_port);

	return 0;
}

int mtk_foe_entry_set_ipv6_tuple(struct mtk_eth *eth,
				 struct mtk_foe_entry *entry,
				 __be32 *src_addr, __be16 src_port,
				 __be32 *dest_addr, __be16 dest_port)
{
	int type = mtk_get_ib1_pkt_type(eth, entry->ib1);
	u32 *src, *dest;

	switch (type) {
	case MTK_PPE_PKT_TYPE_IPV4_DSLITE:
		src = entry->dslite.tunnel_src_ip;
		dest = entry->dslite.tunnel_dest_ip;
		break;
	case MTK_PPE_PKT_TYPE_IPV6_ROUTE_5T:
	case MTK_PPE_PKT_TYPE_IPV6_6RD:
		entry->ipv6.src_port = be16_to_cpu(src_port);
		entry->ipv6.dest_port = be16_to_cpu(dest_port);
		fallthrough;
	case MTK_PPE_PKT_TYPE_IPV6_ROUTE_3T:
		src = entry->ipv6.src_ip;
		dest = entry->ipv6.dest_ip;
		break;
	default:
		WARN_ON_ONCE(1);
		return -EINVAL;
	}

	ipv6_addr_be32_to_cpu(src, src_addr);
	ipv6_addr_be32_to_cpu(dest, dest_addr);

	return 0;
}

int mtk_foe_entry_set_dsa(struct mtk_eth *eth, struct mtk_foe_entry *entry,
			  int port)
{
	struct mtk_foe_mac_info *l2 = mtk_foe_entry_l2(eth, entry);

	l2->etype = BIT(port);

	if (!(entry->ib1 & mtk_get_ib1_vlan_layer_mask(eth)))
		entry->ib1 |= mtk_prep_ib1_vlan_layer(eth, 1);
	else
		l2->etype |= BIT(8);

	entry->ib1 &= ~mtk_get_ib1_vlan_tag_mask(eth);

	return 0;
}

int mtk_foe_entry_set_vlan(struct mtk_eth *eth, struct mtk_foe_entry *entry,
			   int vid)
{
	struct mtk_foe_mac_info *l2 = mtk_foe_entry_l2(eth, entry);

	switch (mtk_get_ib1_vlan_layer(eth, entry->ib1)) {
	case 0:
		entry->ib1 |= mtk_get_ib1_vlan_tag_mask(eth) |
			      mtk_prep_ib1_vlan_layer(eth, 1);
		l2->vlan1 = vid;
		return 0;
	case 1:
		if (!(entry->ib1 & mtk_get_ib1_vlan_tag_mask(eth))) {
			l2->vlan1 = vid;
			l2->etype |= BIT(8);
		} else {
			l2->vlan2 = vid;
			entry->ib1 += mtk_prep_ib1_vlan_layer(eth, 1);
		}
		return 0;
	default:
		return -ENOSPC;
	}
}

int mtk_foe_entry_set_pppoe(struct mtk_eth *eth, struct mtk_foe_entry *entry,
			    int sid)
{
	struct mtk_foe_mac_info *l2 = mtk_foe_entry_l2(eth, entry);

	if (!(entry->ib1 & mtk_get_ib1_vlan_layer_mask(eth)) ||
	    (entry->ib1 & mtk_get_ib1_vlan_tag_mask(eth)))
		l2->etype = ETH_P_PPP_SES;

	entry->ib1 |= mtk_get_ib1_ppoe_mask(eth);
	l2->pppoe_id = sid;

	return 0;
}

int mtk_foe_entry_set_wdma(struct mtk_eth *eth, struct mtk_foe_entry *entry,
			   int wdma_idx, int txq, int bss, int wcid,
			   bool amsdu_en)
{
	struct mtk_foe_mac_info *l2 = mtk_foe_entry_l2(eth, entry);
	u32 *ib2 = mtk_foe_entry_ib2(eth, entry);

	switch (eth->soc->version) {
	case 3:
		*ib2 &= ~MTK_FOE_IB2_PORT_MG_V2;
		*ib2 |=  FIELD_PREP(MTK_FOE_IB2_RX_IDX, txq) |
			 MTK_FOE_IB2_WDMA_WINFO_V2;
		l2->w3info = FIELD_PREP(MTK_FOE_WINFO_WCID_V3, wcid) |
			     FIELD_PREP(MTK_FOE_WINFO_BSS_V3, bss);
		l2->amsdu = FIELD_PREP(MTK_FOE_WINFO_AMSDU_EN, amsdu_en);
		break;
	case 2:
		*ib2 &= ~MTK_FOE_IB2_PORT_MG_V2;
		*ib2 |=  FIELD_PREP(MTK_FOE_IB2_RX_IDX, txq) |
			 MTK_FOE_IB2_WDMA_WINFO_V2;
		l2->winfo = FIELD_PREP(MTK_FOE_WINFO_WCID, wcid) |
			    FIELD_PREP(MTK_FOE_WINFO_BSS, bss);
		break;
	default:
		*ib2 &= ~MTK_FOE_IB2_PORT_MG;
		*ib2 |= MTK_FOE_IB2_WDMA_WINFO;
		if (wdma_idx)
			*ib2 |= MTK_FOE_IB2_WDMA_DEVIDX;
		l2->vlan2 = FIELD_PREP(MTK_FOE_VLAN2_WINFO_BSS, bss) |
			    FIELD_PREP(MTK_FOE_VLAN2_WINFO_WCID, wcid) |
			    FIELD_PREP(MTK_FOE_VLAN2_WINFO_RING, txq);
		break;
	}

	return 0;
}

int mtk_foe_entry_set_queue(struct mtk_eth *eth, struct mtk_foe_entry *entry,
			    unsigned int queue)
{
	u32 *ib2 = mtk_foe_entry_ib2(eth, entry);
	struct mtk_foe_mac_info *l2;

	if (mtk_is_netsys_v2_or_greater(eth)) {
		*ib2 &= ~MTK_FOE_IB2_QID_V2;
		*ib2 |= FIELD_PREP(MTK_FOE_IB2_QID_V2, queue);
		*ib2 |= MTK_FOE_IB2_PSE_QOS_V2;
	} else {
		*ib2 &= ~MTK_FOE_IB2_QID;
		*ib2 |= FIELD_PREP(MTK_FOE_IB2_QID, queue);
		*ib2 |= MTK_FOE_IB2_PSE_QOS;
	}

	if (mtk_is_netsys_v3_or_greater(eth)) {
		l2 = mtk_foe_entry_l2(eth, entry);
		l2->tport &= ~MTK_FOE_TPORT_IDX;
		l2->tport |= FIELD_PREP(MTK_FOE_TPORT_IDX, 1);
	}

	return 0;
}

static int
mtk_flow_entry_match_len(struct mtk_eth *eth, struct mtk_foe_entry *entry)
{
	int type = mtk_get_ib1_pkt_type(eth, entry->ib1);

	if (type > MTK_PPE_PKT_TYPE_IPV4_DSLITE)
		return offsetof(struct mtk_foe_entry, ipv6._rsv);
	else
		return offsetof(struct mtk_foe_entry, ipv4.ib2);
}

static bool
mtk_flow_entry_match(struct mtk_eth *eth, struct mtk_flow_entry *entry,
		     struct mtk_foe_entry *data, int len)
{
	if ((data->ib1 ^ entry->data.ib1) & MTK_FOE_IB1_UDP)
		return false;

	return !memcmp(&entry->data.data, &data->data, len - 4);
}

static void
__mtk_foe_entry_clear(struct mtk_ppe *ppe, struct mtk_flow_entry *entry,
		      bool set_state)
{
	struct hlist_node *tmp;

	if (entry->type == MTK_FLOW_TYPE_L2) {
		rhashtable_remove_fast(&ppe->l2_flows, &entry->l2_node,
				       mtk_flow_l2_ht_params);

		hlist_for_each_entry_safe(entry, tmp, &entry->l2_flows, l2_list)
			__mtk_foe_entry_clear(ppe, entry, set_state);
		return;
	}

	if (entry->hash != 0xffff && set_state) {
		struct mtk_foe_entry *hwe = mtk_foe_get_entry(ppe, entry->hash);

		hwe->ib1 &= ~MTK_FOE_IB1_STATE;
		hwe->ib1 |= FIELD_PREP(MTK_FOE_IB1_STATE, MTK_FOE_STATE_INVALID);
		dma_wmb();
		mtk_ppe_cache_clear(ppe);
	}
	entry->hash = 0xffff;

	if (entry->type != MTK_FLOW_TYPE_L2_SUBFLOW)
		return;

	hlist_del_init(&entry->l2_list);
	hlist_del_init(&entry->list);
	kfree(entry);
}

static int __mtk_foe_entry_idle_time(struct mtk_ppe *ppe, u32 ib1)
{
	u32 ib1_ts_mask = mtk_get_ib1_ts_mask(ppe->eth);
	u16 now = mtk_eth_timestamp(ppe->eth);
	u16 timestamp = ib1 & ib1_ts_mask;

	if (timestamp > now)
		return ib1_ts_mask + 1 - timestamp + now;
	else
		return now - timestamp;
}

static bool
mtk_flow_entry_update(struct mtk_ppe *ppe, struct mtk_flow_entry *entry,
		      u64 *packets, u64 *bytes)
{
	struct mtk_foe_accounting *acct;
	struct mtk_foe_entry foe = {};
	struct mtk_foe_entry *hwe;
	u16 hash = entry->hash;
	bool ret = false;
	int len;

	if (hash == 0xffff)
		return false;

	hwe = mtk_foe_get_entry(ppe, hash);
	len = mtk_flow_entry_match_len(ppe->eth, &entry->data);
	memcpy(&foe, hwe, len);

	if (!mtk_flow_entry_match(ppe->eth, entry, &foe, len) ||
	    FIELD_GET(MTK_FOE_IB1_STATE, foe.ib1) != MTK_FOE_STATE_BIND) {
		acct = mtk_ppe_acct_data(ppe, hash);
		if (acct) {
			entry->prev_packets += acct->packets;
			entry->prev_bytes += acct->bytes;
		}

		goto out;
	}

	entry->data.ib1 = foe.ib1;
	acct = mtk_ppe_mib_entry_read(ppe, hash);
	ret = true;

out:
	if (acct) {
		*packets += acct->packets;
		*bytes += acct->bytes;
	}

	return ret;
}

static void
mtk_flow_entry_update_l2(struct mtk_ppe *ppe, struct mtk_flow_entry *entry)
{
	u32 ib1_ts_mask = mtk_get_ib1_ts_mask(ppe->eth);
	u64 *packets = &entry->packets;
	u64 *bytes = &entry->bytes;
	struct mtk_flow_entry *cur;
	struct hlist_node *tmp;
	int idle;

	idle = __mtk_foe_entry_idle_time(ppe, entry->data.ib1);
	hlist_for_each_entry_safe(cur, tmp, &entry->l2_flows, l2_list) {
		int cur_idle;

		if (!mtk_flow_entry_update(ppe, cur, packets, bytes)) {
			entry->prev_packets += cur->prev_packets;
			entry->prev_bytes += cur->prev_bytes;
			__mtk_foe_entry_clear(ppe, entry, false);
			continue;
		}

		cur_idle = __mtk_foe_entry_idle_time(ppe, cur->data.ib1);
		if (cur_idle >= idle)
			continue;

		idle = cur_idle;
		entry->data.ib1 &= ~ib1_ts_mask;
		entry->data.ib1 |= cur->data.ib1 & ib1_ts_mask;
	}
}

/* Without these bits a NETSYS v3 PPE writes the entry's IB2 DSCP field,
 * which no caller sets, into the DS byte of every packet it forwards for
 * the entry, clearing DSCP and ECN. Forwarding must not change them.
 */
static void mtk_foe_entry_keep_dsfield(struct mtk_eth *eth,
				       struct mtk_foe_entry *entry)
{
	u32 keep = MTK_FOE_UDF_KEEP_ECN | MTK_FOE_UDF_KEEP_DSCP;

	if (!mtk_is_netsys_v3_or_greater(eth))
		return;

	switch (mtk_get_ib1_pkt_type(eth, entry->ib1)) {
	case MTK_PPE_PKT_TYPE_IPV4_HNAPT:
	case MTK_PPE_PKT_TYPE_IPV4_ROUTE:
		entry->ipv4.udf_tsid |= keep;
		break;
	case MTK_PPE_PKT_TYPE_IPV6_ROUTE_3T:
	case MTK_PPE_PKT_TYPE_IPV6_ROUTE_5T:
		entry->ipv6.udf |= keep;
		break;
	default:
		break;
	}
}

void mtk_foe_entry_get_stats(struct mtk_ppe *ppe, struct mtk_flow_entry *entry,
			     int *idle)
{
	entry->packets = entry->prev_packets;
	entry->bytes = entry->prev_bytes;

	spin_lock_bh(&ppe_lock);

	if (entry->type == MTK_FLOW_TYPE_L2)
		mtk_flow_entry_update_l2(ppe, entry);
	else
		mtk_flow_entry_update(ppe, entry, &entry->packets, &entry->bytes);

	*idle = __mtk_foe_entry_idle_time(ppe, entry->data.ib1);

	spin_unlock_bh(&ppe_lock);
}

/* TPORT index that the PPE TPORT tables map to TOPS (port 10) on MT7988 */
#define MTK_FOE_TPORT_TOPS		5

/*
 * Steering is armed by debugfs (eth->tops_steer, eth->tops_sel) and only
 * active while a TOPS program serves the TDMA RX rings
 * (mtk_ppe_tops_consumer()).
 */
static bool mtk_tops_live;
static struct mtk_eth *mtk_tops_eth;
static struct mtk_eth *mtk_tops_dev;	/* the netsys v3 frame engine, for mtk-npu */
static DEFINE_MUTEX(mtk_tops_lock);

static bool mtk_foe_entry_has_mac(struct mtk_eth *eth, struct mtk_foe_entry *e,
				  const u8 *mac)
{
	struct mtk_foe_mac_info *l2 = mtk_foe_entry_l2(eth, e);
	u32 hi = get_unaligned_be32(mac);
	u16 lo = get_unaligned_be16(mac + 4);

	return (l2->dest_mac_hi == hi && l2->dest_mac_lo == lo) ||
	       (l2->src_mac_hi == hi && l2->src_mac_lo == lo);
}

/*
 * Final PSE ports TOPS may send to by default: the GDMs (1, 2, 15) that exist,
 * except a DSA conduit with the MTK special tag. A TOPS program that hands
 * each frame's PSE info back from its RX descriptor (tops-aqm does) can also
 * serve the WDMA ports (Wi-Fi info) and the MTK-tagged GDMs (special-tag
 * flag): those may be asked for explicitly (mtk_ppe_tops_ports_all()).
 */
#define MTK_TOPS_WDMA_PORTS	(BIT(8) | BIT(9) | BIT(13))

static u16 mtk_ppe_tops_ports_all(struct mtk_eth *eth)
{
	static const u8 gdm_port[] = { 1, 2, 15 };
	u16 ports = MTK_TOPS_WDMA_PORTS;
	int i;

	for (i = 0; i < ARRAY_SIZE(gdm_port) && i < MTK_MAX_DEVS; i++)
		if (eth->netdev[i])
			ports |= BIT(gdm_port[i]);

	return ports;
}

u16 mtk_ppe_tops_ports(struct mtk_eth *eth)
{
	static const u8 gdm_port[] = { 1, 2, 15 };
	u16 ports = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(gdm_port) && i < MTK_MAX_DEVS; i++) {
		struct net_device *dev = eth->netdev[i];

		if (!dev)
			continue;
#if IS_ENABLED(CONFIG_NET_DSA)
		if (netdev_uses_dsa(dev) &&
		    dev->dsa_ptr->tag_ops->proto == DSA_TAG_PROTO_MTK)
			continue;
#endif
		ports |= BIT(gdm_port[i]);
	}

	return ports;
}

static bool mtk_foe_entry_tops_match(struct mtk_eth *eth,
				     struct mtk_foe_entry *e,
				     const struct mtk_tops_sel *sel)
{
	u32 port = FIELD_GET(MTK_FOE_IB2_DEST_PORT_V2,
			     *mtk_foe_entry_ib2(eth, e));

	if (!(sel->ports & BIT(port)))
		return false;

	return sel->any || mtk_foe_entry_has_mac(eth, e, sel->mac);
}

/* tops_entry, a field the PPE hands to TOPS with each packet (tinfo 13:8) */
#define MTK_FOE_TINFO_TOPS_ENTRY	GENMASK(13, 8)

/*
 * Point a hardware entry at TOPS or back at its normal TPORT. Going to TOPS,
 * an IPv4 entry also carries a device number 2-63 in tops_entry, from its
 * original source address: for an upload that is the LAN device, which the
 * packet no longer shows after NAT (the AQM on TOPS shares the uplink per
 * device first). Going back, tops_entry is cleared again.
 */
static void mtk_foe_entry_tops_set(struct mtk_eth *eth, struct mtk_foe_entry *e,
				   u16 tport)
{
	struct mtk_foe_mac_info *l2 = mtk_foe_entry_l2(eth, e);
	int type = mtk_get_ib1_pkt_type(eth, e->ib1);

	l2->tinfo &= ~MTK_FOE_TINFO_TOPS_ENTRY;
	if (tport == MTK_FOE_TPORT_TOPS &&
	    (type == MTK_PPE_PKT_TYPE_IPV4_HNAPT ||
	     type == MTK_PPE_PKT_TYPE_IPV4_ROUTE))
		l2->tinfo |= FIELD_PREP(MTK_FOE_TINFO_TOPS_ENTRY,
					2 + jhash_1word(e->ipv4.orig.src_ip, 0) % 62);
	l2->tport &= ~MTK_FOE_TPORT_IDX;
	l2->tport |= FIELD_PREP(MTK_FOE_TPORT_IDX, tport);
}

/*
 * The hardware copy of a selected entry goes to TOPS. Only the table entry
 * changes: the driver's own copy keeps the normal TPORT, so an entry rebinds
 * the normal way once steering is off and the entry was invalidated.
 */
static void mtk_foe_entry_tops_steer(struct mtk_eth *eth,
				     struct mtk_foe_entry *hwe)
{
	if (!READ_ONCE(eth->tops_steer) || !READ_ONCE(mtk_tops_live) ||
	    !mtk_is_netsys_v3_or_greater(eth))
		return;
	if (!mtk_foe_entry_tops_match(eth, hwe, &eth->tops_sel))
		return;

	mtk_foe_entry_tops_set(eth, hwe, MTK_FOE_TPORT_TOPS);
}

static void
__mtk_foe_entry_commit(struct mtk_ppe *ppe, struct mtk_foe_entry *entry,
		       u16 hash)
{
	struct mtk_foe_accounting *acct;
	struct mtk_eth *eth = ppe->eth;
	u16 timestamp = mtk_eth_timestamp(eth);
	struct mtk_foe_entry *hwe;
	u32 val;

	mtk_foe_entry_keep_dsfield(eth, entry);

	if (mtk_is_netsys_v2_or_greater(eth)) {
		entry->ib1 &= ~MTK_FOE_IB1_BIND_TIMESTAMP_V2;
		entry->ib1 |= FIELD_PREP(MTK_FOE_IB1_BIND_TIMESTAMP_V2,
					 timestamp);
	} else {
		entry->ib1 &= ~MTK_FOE_IB1_BIND_TIMESTAMP;
		entry->ib1 |= FIELD_PREP(MTK_FOE_IB1_BIND_TIMESTAMP,
					 timestamp);
	}

	hwe = mtk_foe_get_entry(ppe, hash);
	memcpy(&hwe->data, &entry->data, eth->soc->foe_entry_size - sizeof(hwe->ib1));
	mtk_foe_entry_tops_steer(eth, hwe);
	wmb();
	hwe->ib1 = entry->ib1;

	if (ppe->accounting) {
		if (mtk_is_netsys_v2_or_greater(eth))
			val = MTK_FOE_IB2_MIB_CNT_V2;
		else
			val = MTK_FOE_IB2_MIB_CNT;
		*mtk_foe_entry_ib2(eth, hwe) |= val;
	}

	dma_wmb();

	acct = mtk_ppe_mib_entry_read(ppe, hash);
	if (acct) {
		acct->packets = 0;
		acct->bytes = 0;
	}

	mtk_ppe_cache_clear(ppe);
}

void mtk_foe_entry_clear(struct mtk_ppe *ppe, struct mtk_flow_entry *entry)
{
	spin_lock_bh(&ppe_lock);
	__mtk_foe_entry_clear(ppe, entry, true);
	hlist_del_init(&entry->list);
	spin_unlock_bh(&ppe_lock);
}

/*
 * Switch the bound table entries that sel selects to TOPS (sel set), or the
 * entries that go to TOPS back to their normal TPORT (sel NULL), in place in
 * every PPE: no
 * entry is invalidated, so a flow changes path with its next packet instead
 * of after a rebind (bridged flows can take seconds to bind again). The normal
 * TPORT is the one mtk_foe_entry_set_queue() gives: 1 with a queue (PSE_QOS),
 * else 0. Returns how many entries were switched.
 */
int mtk_ppe_tops_steer_flush(struct mtk_eth *eth, const struct mtk_tops_sel *sel)
{
	int i, n = 0;
	u32 h;

	if (!mtk_is_netsys_v3_or_greater(eth))
		return 0;

	for (i = 0; i < ARRAY_SIZE(eth->ppe); i++) {
		struct mtk_ppe *ppe = eth->ppe[i];
		bool hit = false;

		if (!ppe)
			continue;

		spin_lock_bh(&ppe_lock);
		for (h = 0; h < MTK_PPE_ENTRIES; h++) {
			struct mtk_foe_entry *hwe = mtk_foe_get_entry(ppe, h);
			struct mtk_foe_mac_info *l2;
			u16 tport;

			if (FIELD_GET(MTK_FOE_IB1_STATE, hwe->ib1) !=
			    MTK_FOE_STATE_BIND)
				continue;
			l2 = mtk_foe_entry_l2(eth, hwe);
			if (sel) {
				if (!mtk_foe_entry_tops_match(eth, hwe, sel))
					continue;
				tport = MTK_FOE_TPORT_TOPS;
			} else {
				if (FIELD_GET(MTK_FOE_TPORT_IDX, l2->tport) !=
				    MTK_FOE_TPORT_TOPS)
					continue;
				tport = (*mtk_foe_entry_ib2(eth, hwe) &
					 MTK_FOE_IB2_PSE_QOS_V2) ? 1 : 0;
			}

			mtk_foe_entry_tops_set(eth, hwe, tport);
			hit = true;
			n++;
		}
		if (hit) {
			dma_wmb();
			mtk_ppe_cache_clear(ppe);
		}
		spin_unlock_bh(&ppe_lock);
	}

	return n;
}

/*
 * Arm steering for sel (NULL: disarm). Entries that went to TOPS go back to
 * their normal TPORT; with a live TOPS consumer, the selected entries switch
 * to TOPS. A port outside mtk_ppe_tops_ports() is refused (-EINVAL). Returns
 * how many entries were switched to TOPS.
 */
int mtk_ppe_tops_steer_set(struct mtk_eth *eth, const struct mtk_tops_sel *sel)
{
	int n = 0;

	if (sel && (!sel->ports || (sel->ports & ~mtk_ppe_tops_ports_all(eth))))
		return -EINVAL;

	mutex_lock(&mtk_tops_lock);
	WRITE_ONCE(eth->tops_steer, false);
	mtk_ppe_tops_steer_flush(eth, NULL);
	if (sel) {
		eth->tops_sel = *sel;
		mtk_tops_eth = eth;
		WRITE_ONCE(eth->tops_steer, true);
		if (READ_ONCE(mtk_tops_live))
			n = mtk_ppe_tops_steer_flush(eth, sel);
	}
	mutex_unlock(&mtk_tops_lock);

	return n;
}

/*
 * For mtk-npu (a TOPS program that runs as a service): steer every flow whose
 * final PSE port is in ports (0: every port mtk_ppe_tops_ports() allows), or
 * stop steering (!on). Returns how many entries were switched, or an error.
 */
int mtk_ppe_tops_steer_any(u16 ports, bool on)
{
	struct mtk_tops_sel sel = { .any = true };
	struct mtk_eth *eth;

	mutex_lock(&mtk_tops_lock);
	eth = mtk_tops_dev;
	mutex_unlock(&mtk_tops_lock);
	if (!eth)
		return -ENODEV;
	if (!on)
		return mtk_ppe_tops_steer_set(eth, NULL);

	sel.ports = ports ?: mtk_ppe_tops_ports(eth);
	return mtk_ppe_tops_steer_set(eth, &sel);
}
EXPORT_SYMBOL_GPL(mtk_ppe_tops_steer_any);

bool mtk_ppe_tops_live(void)
{
	return READ_ONCE(mtk_tops_live);
}

/* A TOPS program starts (live) or stops (!live) serving the TDMA RX rings. */
void mtk_ppe_tops_consumer(bool live)
{
	struct mtk_eth *eth;
	int n = 0;

	mutex_lock(&mtk_tops_lock);
	WRITE_ONCE(mtk_tops_live, live);
	eth = mtk_tops_eth;
	if (eth)
		n = mtk_ppe_tops_steer_flush(eth, live && READ_ONCE(eth->tops_steer) ?
					     &eth->tops_sel : NULL);
	mutex_unlock(&mtk_tops_lock);

	if (eth)
		dev_info(eth->dev, "TOPS consumer %s, %d entries switched\n",
			 live ? "live" : "gone", n);
}
EXPORT_SYMBOL_GPL(mtk_ppe_tops_consumer);

static int
mtk_foe_entry_commit_l2(struct mtk_ppe *ppe, struct mtk_flow_entry *entry)
{
	struct mtk_flow_entry *prev;

	entry->type = MTK_FLOW_TYPE_L2;

	prev = rhashtable_lookup_get_insert_fast(&ppe->l2_flows, &entry->l2_node,
						 mtk_flow_l2_ht_params);
	if (likely(!prev))
		return 0;

	if (IS_ERR(prev))
		return PTR_ERR(prev);

	return rhashtable_replace_fast(&ppe->l2_flows, &prev->l2_node,
				       &entry->l2_node, mtk_flow_l2_ht_params);
}

int mtk_foe_entry_commit(struct mtk_ppe *ppe, struct mtk_flow_entry *entry)
{
	const struct mtk_soc_data *soc = ppe->eth->soc;
	int type = mtk_get_ib1_pkt_type(ppe->eth, entry->data.ib1);
	u32 hash;

	if (type == MTK_PPE_PKT_TYPE_BRIDGE)
		return mtk_foe_entry_commit_l2(ppe, entry);

	hash = mtk_ppe_hash_entry(ppe->eth, &entry->data);
	entry->hash = 0xffff;
	spin_lock_bh(&ppe_lock);
	hlist_add_head(&entry->list, &ppe->foe_flow[hash / soc->hash_offset]);
	spin_unlock_bh(&ppe_lock);

	return 0;
}

/* Wi-Fi TID (802.1d priority) for a DSCP value: the default of
 * cfg80211_classify8021d() (RFC 8325), which mac80211 uses for the same
 * packets when they take the CPU path and the BSS has no QoS map.
 */
static u8 mtk_ppe_dscp_to_tid(u8 dscp)
{
	switch (dscp) {
	case 10: case 12: case 14:	/* AF11-AF13 */
	case 16:			/* CS2 */
		return 0;
	case 18: case 20: case 22:	/* AF21-AF23 */
		return 3;
	case 24:			/* CS3 */
	case 26: case 28: case 30:	/* AF31-AF33 */
		return 4;
	case 44:			/* VA */
	case 46:			/* EF */
		return 6;
	case 48:			/* CS6 */
		return 7;
	default:
		return dscp >> 3;
	}
}

/* TID from the DSCP of the packet that binds an entry, or -1. Works for
 * both callers of mtk_ppe_check_skb(): the ethernet rx path (skb->data at
 * the network header, DSA/VLAN tags in front of it) and the WED rx path
 * (skb->data at the MAC header).
 */
static int mtk_ppe_skb_tid(struct sk_buff *skb)
{
	int off = skb_mac_offset(skb) + 2 * ETH_ALEN;
	__be16 _proto, *proto;
	int i;

#if IS_ENABLED(CONFIG_NET_DSA)
	if (skb->protocol == htons(ETH_P_XDSA)) {
		if (!netdev_uses_dsa(skb->dev))
			return -1;

		switch (skb->dev->dsa_ptr->tag_ops->proto) {
		case DSA_TAG_PROTO_MTK:
			if (!skb_metadata_dst(skb))
				off += 4;
			break;
		case DSA_TAG_PROTO_MXL862_8021Q:
			off += 4;
			break;
		default:
			return -1;
		}
	}
#endif

	for (i = 0; i < 3; i++) {
		proto = skb_header_pointer(skb, off, sizeof(_proto), &_proto);
		if (!proto)
			return -1;
		if (*proto != htons(ETH_P_8021Q) && *proto != htons(ETH_P_8021AD))
			break;
		off += VLAN_HLEN;
	}
	off += sizeof(*proto);

	switch (*proto) {
	case htons(ETH_P_IP): {
		struct iphdr _iph;
		const struct iphdr *iph;

		iph = skb_header_pointer(skb, off, sizeof(*iph), &_iph);
		if (!iph || iph->version != 4)
			return -1;
		return mtk_ppe_dscp_to_tid(ipv4_get_dsfield(iph) >> 2);
	}
	case htons(ETH_P_IPV6): {
		struct ipv6hdr _ip6h;
		const struct ipv6hdr *ip6h;

		ip6h = skb_header_pointer(skb, off, sizeof(*ip6h), &_ip6h);
		if (!ip6h || ip6h->version != 6)
			return -1;
		return mtk_ppe_dscp_to_tid(ipv6_get_dsfield(ip6h) >> 2);
	}
	default:
		return -1;
	}
}

/* For an entry towards Wi-Fi (WDMA), carry the TID to WED, which puts it in
 * the TXD; without it every offloaded packet goes out as TID 0.
 */
static void mtk_foe_entry_set_wdma_tid(struct mtk_eth *eth,
				       struct mtk_foe_entry *entry, int tid)
{
	struct mtk_foe_mac_info *l2;

	if (tid < 0 || eth->soc->version < 3)
		return;

	if (!(*mtk_foe_entry_ib2(eth, entry) & MTK_FOE_IB2_WDMA_WINFO_V2))
		return;

	l2 = mtk_foe_entry_l2(eth, entry);
	l2->amsdu &= ~MTK_FOE_WINFO_AMSDU_TID;
	l2->amsdu |= FIELD_PREP(MTK_FOE_WINFO_AMSDU_TID, tid);
}

static void
mtk_foe_entry_commit_subflow(struct mtk_ppe *ppe, struct mtk_flow_entry *entry,
			     u16 hash, int tid)
{
	const struct mtk_soc_data *soc = ppe->eth->soc;
	struct mtk_flow_entry *flow_info;
	struct mtk_foe_mac_info *l2;
	struct mtk_foe_entry *hwe;
	u32 ib1_mask = mtk_get_ib1_pkt_type_mask(ppe->eth) | MTK_FOE_IB1_UDP;
	int type;

	flow_info = kzalloc_obj(*flow_info, GFP_ATOMIC);
	if (!flow_info)
		return;

	flow_info->type = MTK_FLOW_TYPE_L2_SUBFLOW;
	flow_info->hash = hash;
	hlist_add_head(&flow_info->list,
		       &ppe->foe_flow[hash / soc->hash_offset]);
	hlist_add_head(&flow_info->l2_list, &entry->l2_flows);

	hwe = mtk_foe_get_entry(ppe, hash);
	memcpy(&flow_info->data, hwe, soc->foe_entry_size);
	flow_info->data.ib1 &= ib1_mask;
	flow_info->data.ib1 |= entry->data.ib1 & ~ib1_mask;

	l2 = mtk_foe_entry_l2(ppe->eth, &flow_info->data);
	memcpy(l2, &entry->data.bridge.l2, sizeof(*l2));

	type = mtk_get_ib1_pkt_type(ppe->eth, flow_info->data.ib1);
	if (type == MTK_PPE_PKT_TYPE_IPV4_HNAPT)
		memcpy(&flow_info->data.ipv4.new, &flow_info->data.ipv4.orig,
		       sizeof(flow_info->data.ipv4.new));
	else if (type >= MTK_PPE_PKT_TYPE_IPV6_ROUTE_3T && l2->etype == ETH_P_IP)
		l2->etype = ETH_P_IPV6;

	*mtk_foe_entry_ib2(ppe->eth, &flow_info->data) = entry->data.bridge.ib2;
	mtk_foe_entry_set_wdma_tid(ppe->eth, &flow_info->data, tid);

	__mtk_foe_entry_commit(ppe, &flow_info->data, hash);
}

void __mtk_ppe_check_skb(struct mtk_ppe *ppe, struct sk_buff *skb, u16 hash)
{
	const struct mtk_soc_data *soc = ppe->eth->soc;
	struct hlist_head *head = &ppe->foe_flow[hash / soc->hash_offset];
	struct mtk_foe_entry *hwe = mtk_foe_get_entry(ppe, hash);
	struct mtk_flow_entry *entry;
	struct mtk_foe_bridge key = {};
	struct mtk_foe_entry foe = {};
	struct hlist_node *n;
	struct ethhdr *eh;
	bool found = false;
	int entry_len;
	int tid;
	u8 *tag;

	tid = mtk_ppe_skb_tid(skb);

	spin_lock_bh(&ppe_lock);

	if (FIELD_GET(MTK_FOE_IB1_STATE, hwe->ib1) == MTK_FOE_STATE_BIND)
		goto out;

	entry_len = mtk_flow_entry_match_len(ppe->eth, hwe);
	memcpy(&foe, hwe, entry_len);

	hlist_for_each_entry_safe(entry, n, head, list) {
		if (found ||
		    !mtk_flow_entry_match(ppe->eth, entry, &foe, entry_len)) {
			if (entry->hash != 0xffff)
				__mtk_foe_entry_clear(ppe, entry, false);
			continue;
		}

		entry->hash = hash;
		mtk_foe_entry_set_wdma_tid(ppe->eth, &entry->data, tid);
		__mtk_foe_entry_commit(ppe, &entry->data, hash);
		found = true;
	}

	if (found)
		goto out;

	eh = eth_hdr(skb);
	ether_addr_copy(key.dest_mac, eh->h_dest);
	ether_addr_copy(key.src_mac, eh->h_source);
	tag = skb->data - 2;
	key.vlan = 0;
	switch (skb->protocol) {
#if IS_ENABLED(CONFIG_NET_DSA)
	case htons(ETH_P_XDSA):
		if (!netdev_uses_dsa(skb->dev))
			goto out;

		switch (skb->dev->dsa_ptr->tag_ops->proto) {
		case DSA_TAG_PROTO_MTK:
			if (!skb_metadata_dst(skb))
				tag += 4;
			break;
		case DSA_TAG_PROTO_MXL862_8021Q:
			/* The outer 802.1Q tag only names the source port of
			 * the switch, like the MTK special tag; the flow's own
			 * VLAN, if any, is the tag behind it.
			 */
			tag += 4;
			break;
		default:
			goto out;
		}

		if (get_unaligned_be16(tag) != ETH_P_8021Q)
			break;

		fallthrough;
#endif
	case htons(ETH_P_8021Q):
		key.vlan = get_unaligned_be16(tag + 2) & VLAN_VID_MASK;
		break;
	default:
		break;
	}

	entry = rhashtable_lookup_fast(&ppe->l2_flows, &key, mtk_flow_l2_ht_params);
	if (!entry)
		goto out;

	mtk_foe_entry_commit_subflow(ppe, entry, hash, tid);

out:
	spin_unlock_bh(&ppe_lock);
}

int mtk_ppe_prepare_reset(struct mtk_ppe *ppe)
{
	if (!ppe)
		return -EINVAL;

	/* disable KA */
	ppe_clear(ppe, MTK_PPE_TB_CFG, MTK_PPE_TB_CFG_KEEPALIVE);
	ppe_clear(ppe, MTK_PPE_BIND_LMT1, MTK_PPE_NTU_KEEPALIVE);
	ppe_w32(ppe, MTK_PPE_KEEPALIVE, 0);
	usleep_range(10000, 11000);

	/* set KA timer to maximum */
	ppe_set(ppe, MTK_PPE_BIND_LMT1, MTK_PPE_NTU_KEEPALIVE);
	ppe_w32(ppe, MTK_PPE_KEEPALIVE, 0xffffffff);

	/* set KA tick select */
	ppe_set(ppe, MTK_PPE_TB_CFG, MTK_PPE_TB_TICK_SEL);
	ppe_set(ppe, MTK_PPE_TB_CFG, MTK_PPE_TB_CFG_KEEPALIVE);
	usleep_range(10000, 11000);

	/* disable scan mode */
	ppe_clear(ppe, MTK_PPE_TB_CFG, MTK_PPE_TB_CFG_SCAN_MODE);
	usleep_range(10000, 11000);

	return mtk_ppe_wait_busy(ppe);
}

struct mtk_ppe *mtk_ppe_init(struct mtk_eth *eth, void __iomem *base, int index)
{
	bool accounting = eth->soc->has_accounting;
	const struct mtk_soc_data *soc = eth->soc;
	struct mtk_foe_accounting *acct;
	struct device *dev = eth->dev;
	struct mtk_mib_entry *mib;
	struct mtk_ppe *ppe;
	u32 foe_flow_size;
	void *foe;

	ppe = devm_kzalloc(dev, sizeof(*ppe), GFP_KERNEL);
	if (!ppe)
		return NULL;

	if (mtk_is_netsys_v3_or_greater(eth)) {
		mutex_lock(&mtk_tops_lock);
		if (!mtk_tops_dev)
			mtk_tops_dev = eth;
		mutex_unlock(&mtk_tops_lock);
	}

	rhashtable_init(&ppe->l2_flows, &mtk_flow_l2_ht_params);

	/* need to allocate a separate device, since it PPE DMA access is
	 * not coherent.
	 */
	ppe->base = base;
	ppe->eth = eth;
	ppe->dev = dev;
	ppe->version = eth->soc->offload_version;
	ppe->accounting = accounting;

	foe = dmam_alloc_coherent(ppe->dev,
				  MTK_PPE_ENTRIES * soc->foe_entry_size,
				  &ppe->foe_phys, GFP_KERNEL);
	if (!foe)
		goto err_free_l2_flows;

	memset(foe, 0, MTK_PPE_ENTRIES * soc->foe_entry_size);
	ppe->foe_table = foe;

	foe_flow_size = (MTK_PPE_ENTRIES / soc->hash_offset) *
			sizeof(*ppe->foe_flow);
	ppe->foe_flow = devm_kzalloc(dev, foe_flow_size, GFP_KERNEL);
	if (!ppe->foe_flow)
		goto err_free_l2_flows;

	if (accounting) {
		mib = dmam_alloc_coherent(ppe->dev, MTK_PPE_ENTRIES * sizeof(*mib),
					  &ppe->mib_phys, GFP_KERNEL);
		if (!mib)
			goto err_free_l2_flows;

		memset(mib, 0, MTK_PPE_ENTRIES * sizeof(*mib));
		ppe->mib_table = mib;

		acct = devm_kzalloc(dev, MTK_PPE_ENTRIES * sizeof(*acct),
				    GFP_KERNEL);

		if (!acct)
			goto err_free_l2_flows;

		ppe->acct_table = acct;
	}

	mtk_ppe_debugfs_init(ppe, index);

	return ppe;

err_free_l2_flows:
	rhashtable_destroy(&ppe->l2_flows);
	return NULL;
}

void mtk_ppe_deinit(struct mtk_eth *eth)
{
	mutex_lock(&mtk_tops_lock);
	if (mtk_tops_eth == eth)
		mtk_tops_eth = NULL;
	if (mtk_tops_dev == eth)
		mtk_tops_dev = NULL;
	mutex_unlock(&mtk_tops_lock);

	int i;

	for (i = 0; i < ARRAY_SIZE(eth->ppe); i++) {
		if (!eth->ppe[i])
			return;
		rhashtable_destroy(&eth->ppe[i]->l2_flows);
	}
}

static void mtk_ppe_init_foe_table(struct mtk_ppe *ppe)
{
	static const u8 skip[] = { 12, 25, 38, 51, 76, 89, 102 };
	int i, k;

	memset(ppe->foe_table, 0,
	       MTK_PPE_ENTRIES * ppe->eth->soc->foe_entry_size);

	if (!IS_ENABLED(CONFIG_SOC_MT7621))
		return;

	/* skip all entries that cross the 1024 byte boundary */
	for (i = 0; i < MTK_PPE_ENTRIES; i += 128) {
		for (k = 0; k < ARRAY_SIZE(skip); k++) {
			struct mtk_foe_entry *hwe;

			hwe = mtk_foe_get_entry(ppe, i + skip[k]);
			hwe->ib1 |= MTK_FOE_IB1_STATIC;
		}
	}
}

void mtk_ppe_update_mtu(struct mtk_ppe *ppe, int mtu)
{
	int base;
	u32 val;

	if (!ppe)
		return;

	/* The PPE checks output frame size against per-tag-layer MTU limits,
	 * treating PPPoE and DSA tags just like 802.1Q VLAN tags. The Linux
	 * device MTU already accounts for PPPoE (PPPOE_SES_HLEN) and DSA tag
	 * overhead, but 802.1Q VLAN tags are handled transparently without
	 * being reflected by the lower device MTU being increased by 4.
	 * Use the maximum MTU across all GMAC interfaces so that PPE output
	 * frame limits are sufficiently high regardless of which port a flow
	 * egresses through.
	 */
	base = ETH_HLEN + mtu;

	val = FIELD_PREP(MTK_PPE_VLAN_MTU0_NONE, base) |
	      FIELD_PREP(MTK_PPE_VLAN_MTU0_1TAG, base + VLAN_HLEN);
	ppe_w32(ppe, MTK_PPE_VLAN_MTU0, val);

	val = FIELD_PREP(MTK_PPE_VLAN_MTU1_2TAG,
			 base + 2 * VLAN_HLEN) |
	      FIELD_PREP(MTK_PPE_VLAN_MTU1_3TAG,
			 base + 3 * VLAN_HLEN);
	ppe_w32(ppe, MTK_PPE_VLAN_MTU1, val);
}

void mtk_ppe_start(struct mtk_ppe *ppe)
{
	u32 val;

	if (!ppe)
		return;

	mtk_ppe_init_foe_table(ppe);
	ppe_w32(ppe, MTK_PPE_TB_BASE, ppe->foe_phys);

	val = MTK_PPE_TB_CFG_AGE_NON_L4 |
	      MTK_PPE_TB_CFG_AGE_UNBIND |
	      MTK_PPE_TB_CFG_AGE_TCP |
	      MTK_PPE_TB_CFG_AGE_UDP |
	      MTK_PPE_TB_CFG_AGE_TCP_FIN |
	      FIELD_PREP(MTK_PPE_TB_CFG_SEARCH_MISS,
			 MTK_PPE_SEARCH_MISS_ACTION_FORWARD_BUILD) |
	      FIELD_PREP(MTK_PPE_TB_CFG_KEEPALIVE,
			 MTK_PPE_KEEPALIVE_DISABLE) |
	      FIELD_PREP(MTK_PPE_TB_CFG_HASH_MODE, 1) |
	      FIELD_PREP(MTK_PPE_TB_CFG_SCAN_MODE,
			 MTK_PPE_SCAN_MODE_CHECK_AGE) |
	      FIELD_PREP(MTK_PPE_TB_CFG_ENTRY_NUM,
			 MTK_PPE_ENTRIES_SHIFT);
	if (mtk_is_netsys_v2_or_greater(ppe->eth))
		val |= MTK_PPE_TB_CFG_INFO_SEL;
	if (mtk_is_netsys_v3_or_greater(ppe->eth))
		val |= MTK_PPE_TB_CFG_KEEP_DSCP_ECN_EN;
	if (!mtk_is_netsys_v3_or_greater(ppe->eth))
		val |= MTK_PPE_TB_CFG_ENTRY_80B;
	ppe_w32(ppe, MTK_PPE_TB_CFG, val);

	ppe_w32(ppe, MTK_PPE_IP_PROTO_CHK,
		MTK_PPE_IP_PROTO_CHK_IPV4 | MTK_PPE_IP_PROTO_CHK_IPV6);

	mtk_ppe_cache_enable(ppe, true);

	val = MTK_PPE_FLOW_CFG_IP6_3T_ROUTE |
	      MTK_PPE_FLOW_CFG_IP6_5T_ROUTE |
	      MTK_PPE_FLOW_CFG_IP6_6RD |
	      MTK_PPE_FLOW_CFG_IP4_NAT |
	      MTK_PPE_FLOW_CFG_IP4_NAPT |
	      MTK_PPE_FLOW_CFG_IP4_DSLITE |
	      MTK_PPE_FLOW_CFG_IP4_NAT_FRAG;
	if (mtk_is_netsys_v2_or_greater(ppe->eth))
		val |= MTK_PPE_MD_TOAP_BYP_CRSN0 |
		       MTK_PPE_MD_TOAP_BYP_CRSN1 |
		       MTK_PPE_MD_TOAP_BYP_CRSN2 |
		       MTK_PPE_FLOW_CFG_IP4_HASH_GRE_KEY;
	else
		val |= MTK_PPE_FLOW_CFG_IP4_TCP_FRAG |
		       MTK_PPE_FLOW_CFG_IP4_UDP_FRAG;
	ppe_w32(ppe, MTK_PPE_FLOW_CFG, val);

	val = FIELD_PREP(MTK_PPE_UNBIND_AGE_MIN_PACKETS, 1000) |
	      FIELD_PREP(MTK_PPE_UNBIND_AGE_DELTA, 3);
	ppe_w32(ppe, MTK_PPE_UNBIND_AGE, val);

	val = FIELD_PREP(MTK_PPE_BIND_AGE0_DELTA_UDP, 12) |
	      FIELD_PREP(MTK_PPE_BIND_AGE0_DELTA_NON_L4, 1);
	ppe_w32(ppe, MTK_PPE_BIND_AGE0, val);

	val = FIELD_PREP(MTK_PPE_BIND_AGE1_DELTA_TCP_FIN, 1) |
	      FIELD_PREP(MTK_PPE_BIND_AGE1_DELTA_TCP, 7);
	ppe_w32(ppe, MTK_PPE_BIND_AGE1, val);

	val = MTK_PPE_BIND_LIMIT0_QUARTER | MTK_PPE_BIND_LIMIT0_HALF;
	ppe_w32(ppe, MTK_PPE_BIND_LIMIT0, val);

	val = MTK_PPE_BIND_LIMIT1_FULL |
	      FIELD_PREP(MTK_PPE_BIND_LIMIT1_NON_L4, 1);
	ppe_w32(ppe, MTK_PPE_BIND_LIMIT1, val);

	val = FIELD_PREP(MTK_PPE_BIND_RATE_BIND, 30) |
	      FIELD_PREP(MTK_PPE_BIND_RATE_PREBIND, 1);
	ppe_w32(ppe, MTK_PPE_BIND_RATE, val);

	/* enable PPE */
	val = MTK_PPE_GLO_CFG_EN |
	      MTK_PPE_GLO_CFG_IP4_L4_CS_DROP |
	      MTK_PPE_GLO_CFG_IP4_CS_DROP |
	      MTK_PPE_GLO_CFG_FLOW_DROP_UPDATE;
	ppe_w32(ppe, MTK_PPE_GLO_CFG, val);

	ppe_w32(ppe, MTK_PPE_DEFAULT_CPU_PORT, 0);

	if (mtk_is_netsys_v2_or_greater(ppe->eth)) {
		ppe_w32(ppe, MTK_PPE_DEFAULT_CPU_PORT1, 0xcb777);
		ppe_w32(ppe, MTK_PPE_SBW_CTRL, 0x7f);
	}

	if (ppe->accounting && ppe->mib_phys) {
		ppe_w32(ppe, MTK_PPE_MIB_TB_BASE, ppe->mib_phys);
		ppe_m32(ppe, MTK_PPE_MIB_CFG, MTK_PPE_MIB_CFG_EN,
			MTK_PPE_MIB_CFG_EN);
		ppe_m32(ppe, MTK_PPE_MIB_CFG, MTK_PPE_MIB_CFG_RD_CLR,
			MTK_PPE_MIB_CFG_RD_CLR);
		ppe_m32(ppe, MTK_PPE_MIB_CACHE_CTL, MTK_PPE_MIB_CACHE_CTL_EN,
			MTK_PPE_MIB_CFG_RD_CLR);
	}
}

int mtk_ppe_stop(struct mtk_ppe *ppe)
{
	u32 val;
	int i;

	if (!ppe)
		return 0;

	for (i = 0; i < MTK_PPE_ENTRIES; i++) {
		struct mtk_foe_entry *hwe = mtk_foe_get_entry(ppe, i);

		hwe->ib1 = FIELD_PREP(MTK_FOE_IB1_STATE,
				      MTK_FOE_STATE_INVALID);
	}

	mtk_ppe_cache_enable(ppe, false);

	/* disable aging */
	val = MTK_PPE_TB_CFG_AGE_NON_L4 |
	      MTK_PPE_TB_CFG_AGE_UNBIND |
	      MTK_PPE_TB_CFG_AGE_TCP |
	      MTK_PPE_TB_CFG_AGE_UDP |
	      MTK_PPE_TB_CFG_AGE_TCP_FIN |
		  MTK_PPE_TB_CFG_SCAN_MODE;
	ppe_clear(ppe, MTK_PPE_TB_CFG, val);

	if (mtk_ppe_wait_busy(ppe))
		return -ETIMEDOUT;

	/* disable offload engine */
	ppe_clear(ppe, MTK_PPE_GLO_CFG, MTK_PPE_GLO_CFG_EN);
	ppe_w32(ppe, MTK_PPE_FLOW_CFG, 0);

	return 0;
}
