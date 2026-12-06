// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2015-2019 Jason A. Donenfeld <Jason@zx2c4.com>. All Rights Reserved.
 */

#include "device.h"
#include "peer.h"
#include "socket.h"
#include "queueing.h"
#include "messages.h"

#include <linux/ctype.h>
#include <linux/net.h>
#include <linux/if_vlan.h>
#include <linux/if_ether.h>
#include <linux/inetdevice.h>
#include <net/udp_tunnel.h>
#include <net/ipv6.h>
#include <net/ip6_checksum.h>
#include <net/ip6_tunnel.h>

/* A run of encrypted packets leaves as one UDP GSO packet, so routing,
 * netfilter, conntrack and the qdisc see it once instead of once per packet,
 * and the stack splits it again in front of the device. The packets after the
 * first are chained as its frag_list (SKB_GSO_FRAGLIST), each with its own IP
 * and UDP header as in the lists GRO builds, so the split only unchains them
 * and each one keeps its own length and DS field. Only the first packet has to
 * be gso_size long; it is the largest, which keeps the stack's MTU check true.
 * The split leaves the segments' checksum state as it is, so each checksum is
 * left to the device when it can do it and computed here when it cannot.
 */
static void run_udp_header(struct sk_buff *skb, unsigned int len, bool offload,
			   __be16 sport, __be16 dport, __sum16 (*check)(unsigned int, __wsum,
			   const void *, const void *), const void *saddr, const void *daddr)
{
	struct udphdr *uh = __skb_push(skb, sizeof(*uh));

	skb_reset_transport_header(skb);
	uh->source = sport;
	uh->dest = dport;
	uh->len = htons(len);
	uh->check = 0;
	if (offload) {
		uh->check = ~check(len, 0, saddr, daddr);
		skb->ip_summed = CHECKSUM_PARTIAL;
		skb->csum_start = skb_transport_header(skb) - skb->head;
		skb->csum_offset = offsetof(struct udphdr, check);
	} else {
		uh->check = check(len, skb_checksum(skb, 0, len, 0), saddr, daddr) ?: CSUM_MANGLED_0;
		skb->ip_summed = CHECKSUM_NONE;
	}
}

static __sum16 udp4_check(unsigned int len, __wsum base, const void *saddr, const void *daddr)
{
	return udp_v4_check(len, *(const __be32 *)saddr, *(const __be32 *)daddr, base);
}

/* Links the packets of list behind skb, whose UDP header is already in place.
 * Each one gets its UDP header and then its network header from push_net.
 */
static void run_link(struct sk_buff *skb, struct sk_buff *list, bool offload,
		     __be16 sport, __be16 dport,
		     __sum16 (*check)(unsigned int, __wsum, const void *, const void *),
		     const void *saddr, const void *daddr, unsigned int nethdr_len,
		     void (*push_net)(struct sk_buff *, u8, const void *), const void *net)
{
	unsigned int segs = 1, len = skb->len - sizeof(struct udphdr);
	struct sk_buff *more, *next;

	skb_list_walk_safe(list, more, next) {
		u8 ds = PACKET_CB(more)->ds;

		/* skb_segment_list wants unowned segments, and a run's packets
		 * all have the head's owner (tx_run_add). An owned packet hands
		 * its socket charge to the head without its destructor
		 * running, and the split gives each segment its share back
		 * (__udp_gso_segment_list), so TCP small queues count every
		 * packet until it is sent.
		 */
		skb->truesize += more->truesize;
		more->destructor = NULL;
		more->sk = NULL;
		run_udp_header(more, more->len + sizeof(struct udphdr), offload, sport,
			       dport, check, saddr, daddr);
		push_net(more, ds, net);
		__skb_pull(more, nethdr_len + sizeof(struct udphdr));
		skb->len += more->len;
		skb->data_len += more->len;
		++segs;
	}
	skb_shinfo(skb)->frag_list = list;
	skb_shinfo(skb)->gso_size = len;
	skb_shinfo(skb)->gso_segs = segs;
	skb_shinfo(skb)->gso_type = SKB_GSO_UDP_L4 | SKB_GSO_FRAGLIST;
	/* As in GRO's fraglist packets, the head's length covers the whole
	 * packet until the split sets it back, while its checksum is for its
	 * own datagram. A receiver that gets the packet whole trims it to this.
	 */
	udp_hdr(skb)->len = htons(skb->len);
}

struct run4_net {
	__be32 saddr, daddr;
	u8 ttl;
};

static void push_ip4(struct sk_buff *skb, u8 ds, const void *arg)
{
	const struct run4_net *n = arg;
	struct iphdr *iph = skb_push(skb, sizeof(*iph));

	skb_reset_network_header(skb);
	/* id, tot_len and check are set when the run is split */
	*iph = (struct iphdr){ .version = 4, .ihl = sizeof(*iph) >> 2, .tos = ds,
			       .ttl = n->ttl, .protocol = IPPROTO_UDP,
			       .saddr = n->saddr, .daddr = n->daddr };
}

static void send4_run(struct sock *sock, struct rtable *rt, struct sk_buff *skb,
		      struct sk_buff *more, struct flowi4 *fl, u8 ds, u8 ttl)
{
	bool offload = rt->dst.dev->features & (NETIF_F_IP_CSUM | NETIF_F_HW_CSUM);
	struct run4_net n = { fl->saddr, fl->daddr, ttl };

	run_udp_header(skb, skb->len + sizeof(struct udphdr), offload, fl->fl4_sport,
		       fl->fl4_dport, udp4_check, &fl->saddr, &fl->daddr);
	run_link(skb, more, offload, fl->fl4_sport, fl->fl4_dport, udp4_check,
		 &fl->saddr, &fl->daddr, sizeof(struct iphdr), push_ip4, &n);
	iptunnel_xmit(sock, rt, skb, fl->saddr, fl->daddr, IPPROTO_UDP, ds, ttl, 0,
		      false, 0);
}

#if IS_ENABLED(CONFIG_IPV6)
static __sum16 udp6_check(unsigned int len, __wsum base, const void *saddr, const void *daddr)
{
	return udp_v6_check(len, saddr, daddr, base);
}

struct run6_net {
	const struct in6_addr *saddr, *daddr;
	u8 ttl;
};

static void push_ip6(struct sk_buff *skb, u8 ds, const void *arg)
{
	const struct run6_net *n = arg;
	struct ipv6hdr *ip6h = skb_push(skb, sizeof(*ip6h));

	skb_reset_network_header(skb);
	/* payload_len is set when the run is split */
	ip6_flow_hdr(ip6h, ds, 0);
	ip6h->payload_len = 0;
	ip6h->nexthdr = IPPROTO_UDP;
	ip6h->hop_limit = n->ttl;
	ip6h->saddr = *n->saddr;
	ip6h->daddr = *n->daddr;
}

static void send6_run(struct sock *sock, struct dst_entry *dst, struct sk_buff *skb,
		      struct sk_buff *more, struct flowi6 *fl, u8 ds, u8 ttl)
{
	bool offload = dst->dev->features & (NETIF_F_IPV6_CSUM | NETIF_F_HW_CSUM);
	struct run6_net n = { &fl->saddr, &fl->daddr, ttl };
	struct ipv6hdr *ip6h;

	run_udp_header(skb, skb->len + sizeof(struct udphdr), offload, fl->fl6_sport,
		       fl->fl6_dport, udp6_check, &fl->saddr, &fl->daddr);
	run_link(skb, more, offload, fl->fl6_sport, fl->fl6_dport, udp6_check,
		 &fl->saddr, &fl->daddr, sizeof(struct ipv6hdr), push_ip6, &n);
	skb_dst_set(skb, dst);
	ip6h = skb_push(skb, sizeof(*ip6h));
	skb_reset_network_header(skb);
	ip6_flow_hdr(ip6h, ds, 0);
	ip6h->payload_len = htons(skb->len - sizeof(*ip6h));
	ip6h->nexthdr = IPPROTO_UDP;
	ip6h->hop_limit = ttl;
	ip6h->daddr = fl->daddr;
	ip6h->saddr = fl->saddr;
	ip6tunnel_xmit(sock, skb, skb->dev, 0);
}
#endif

static int send4(struct wg_device *wg, struct sk_buff *skb,
		 struct endpoint *endpoint, u8 ds, struct dst_cache *cache,
		 struct sk_buff *more)
{
	struct flowi4 fl = {
		.saddr = endpoint->src4.s_addr,
		.daddr = endpoint->addr4.sin_addr.s_addr,
		.fl4_dport = endpoint->addr4.sin_port,
		.flowi4_mark = wg->fwmark,
		.flowi4_proto = IPPROTO_UDP
	};
	struct rtable *rt = NULL;
	struct sock *sock;
	int ret = 0;

	skb_mark_not_on_list(skb);
	skb->dev = wg->dev;
	skb->mark = wg->fwmark;

	rcu_read_lock_bh();
	sock = rcu_dereference_bh(wg->sock4);

	if (unlikely(!sock)) {
		ret = -ENONET;
		goto err;
	}

	fl.fl4_sport = inet_sk(sock)->inet_sport;

	if (cache)
		rt = dst_cache_get_ip4(cache, &fl.saddr);

	if (!rt) {
		security_sk_classify_flow(sock, flowi4_to_flowi_common(&fl));
		if (unlikely(!inet_confirm_addr(sock_net(sock), NULL, 0,
						fl.saddr, RT_SCOPE_HOST))) {
			endpoint->src4.s_addr = 0;
			endpoint->src_if4 = 0;
			fl.saddr = 0;
			if (cache)
				dst_cache_reset(cache);
		}
		rt = ip_route_output_flow(sock_net(sock), &fl, sock);
		if (unlikely(endpoint->src_if4 && ((IS_ERR(rt) &&
			     PTR_ERR(rt) == -EINVAL) || (!IS_ERR(rt) &&
			     rt->dst.dev->ifindex != endpoint->src_if4)))) {
			endpoint->src4.s_addr = 0;
			endpoint->src_if4 = 0;
			fl.saddr = 0;
			if (cache)
				dst_cache_reset(cache);
			if (!IS_ERR(rt))
				ip_rt_put(rt);
			rt = ip_route_output_flow(sock_net(sock), &fl, sock);
		}
		if (IS_ERR(rt)) {
			ret = PTR_ERR(rt);
			net_dbg_ratelimited("%s: No route to %pISpfsc, error %d\n",
					    wg->dev->name, &endpoint->addr, ret);
			goto err;
		}
		if (cache)
			dst_cache_set_ip4(cache, &rt->dst, fl.saddr);
	}

	skb->ignore_df = 1;
	if (more) {
		send4_run(sock, rt, skb, more, &fl, ds, ip4_dst_hoplimit(&rt->dst));
		goto out;
	}
	udp_tunnel_xmit_skb(rt, sock, skb, fl.saddr, fl.daddr, ds,
			    ip4_dst_hoplimit(&rt->dst), 0, fl.fl4_sport,
			    fl.fl4_dport, false, false, 0);
	goto out;

err:
	kfree_skb(skb);
	kfree_skb_list(more);
out:
	rcu_read_unlock_bh();
	return ret;
}

static int send6(struct wg_device *wg, struct sk_buff *skb,
		 struct endpoint *endpoint, u8 ds, struct dst_cache *cache,
		 struct sk_buff *more)
{
#if IS_ENABLED(CONFIG_IPV6)
	struct flowi6 fl = {
		.saddr = endpoint->src6,
		.daddr = endpoint->addr6.sin6_addr,
		.fl6_dport = endpoint->addr6.sin6_port,
		.flowi6_mark = wg->fwmark,
		.flowi6_oif = endpoint->addr6.sin6_scope_id,
		.flowi6_proto = IPPROTO_UDP
		/* TODO: addr->sin6_flowinfo */
	};
	struct dst_entry *dst = NULL;
	struct sock *sock;
	int ret = 0;

	skb_mark_not_on_list(skb);
	skb->dev = wg->dev;
	skb->mark = wg->fwmark;

	rcu_read_lock_bh();
	sock = rcu_dereference_bh(wg->sock6);

	if (unlikely(!sock)) {
		ret = -ENONET;
		goto err;
	}

	fl.fl6_sport = inet_sk(sock)->inet_sport;

	if (cache)
		dst = dst_cache_get_ip6(cache, &fl.saddr);

	if (!dst) {
		security_sk_classify_flow(sock, flowi6_to_flowi_common(&fl));
		if (unlikely(!ipv6_addr_any(&fl.saddr) &&
			     !ipv6_chk_addr(sock_net(sock), &fl.saddr, NULL, 0))) {
			endpoint->src6 = fl.saddr = in6addr_any;
			if (cache)
				dst_cache_reset(cache);
		}
		dst = ip6_dst_lookup_flow(sock_net(sock), sock, &fl, NULL);
		if (IS_ERR(dst)) {
			ret = PTR_ERR(dst);
			net_dbg_ratelimited("%s: No route to %pISpfsc, error %d\n",
					    wg->dev->name, &endpoint->addr, ret);
			goto err;
		}
		if (cache)
			dst_cache_set_ip6(cache, dst, &fl.saddr);
	}

	skb->ignore_df = 1;
	if (more) {
		send6_run(sock, dst, skb, more, &fl, ds, ip6_dst_hoplimit(dst));
		goto out;
	}
	udp_tunnel6_xmit_skb(dst, sock, skb, skb->dev, &fl.saddr, &fl.daddr, ds,
			     ip6_dst_hoplimit(dst), 0, fl.fl6_sport,
			     fl.fl6_dport, false, 0);
	goto out;

err:
	kfree_skb(skb);
	kfree_skb_list(more);
out:
	rcu_read_unlock_bh();
	return ret;
#else
	kfree_skb(skb);
	kfree_skb_list(more);
	return -EAFNOSUPPORT;
#endif
}

/* Sends skb and the run chained on skb->next (see WG_RUN_MAX_PAYLOAD). */
int wg_socket_send_skb_to_peer(struct wg_peer *peer, struct sk_buff *skb, u8 ds)
{
	struct sk_buff *more = skb->next, *next;
	size_t skb_len = 0;
	int ret = -EAFNOSUPPORT;

	for (next = skb; next; next = next->next)
		skb_len += next->len;

	read_lock_bh(&peer->endpoint_lock);
	if (peer->endpoint.addr.sa_family == AF_INET)
		ret = send4(peer->device, skb, &peer->endpoint, ds,
			    &peer->endpoint_cache, more);
	else if (peer->endpoint.addr.sa_family == AF_INET6)
		ret = send6(peer->device, skb, &peer->endpoint, ds,
			    &peer->endpoint_cache, more);
	else
		kfree_skb_list(skb);
	if (likely(!ret))
		peer->tx_bytes += skb_len;
	read_unlock_bh(&peer->endpoint_lock);

	return ret;
}

int wg_socket_send_buffer_to_peer(struct wg_peer *peer, void *buffer,
				  size_t len, u8 ds)
{
	struct sk_buff *skb = alloc_skb(len + SKB_HEADER_LEN, GFP_ATOMIC);

	if (unlikely(!skb))
		return -ENOMEM;

	skb_reserve(skb, SKB_HEADER_LEN);
	skb_set_inner_network_header(skb, 0);
	skb_put_data(skb, buffer, len);
	return wg_socket_send_skb_to_peer(peer, skb, ds);
}

int wg_socket_send_buffer_as_reply_to_skb(struct wg_device *wg,
					  struct sk_buff *in_skb, void *buffer,
					  size_t len)
{
	int ret = 0;
	struct sk_buff *skb;
	struct endpoint endpoint;

	if (unlikely(!in_skb))
		return -EINVAL;
	ret = wg_socket_endpoint_from_skb(&endpoint, in_skb);
	if (unlikely(ret < 0))
		return ret;

	skb = alloc_skb(len + SKB_HEADER_LEN, GFP_ATOMIC);
	if (unlikely(!skb))
		return -ENOMEM;
	skb_reserve(skb, SKB_HEADER_LEN);
	skb_set_inner_network_header(skb, 0);
	skb_put_data(skb, buffer, len);

	if (endpoint.addr.sa_family == AF_INET)
		ret = send4(wg, skb, &endpoint, 0, NULL, NULL);
	else if (endpoint.addr.sa_family == AF_INET6)
		ret = send6(wg, skb, &endpoint, 0, NULL, NULL);
	/* No other possibilities if the endpoint is valid, which it is,
	 * as we checked above.
	 */

	return ret;
}

int wg_socket_endpoint_from_skb(struct endpoint *endpoint,
				const struct sk_buff *skb)
{
	memset(endpoint, 0, sizeof(*endpoint));
	if (skb->protocol == htons(ETH_P_IP)) {
		endpoint->addr4.sin_family = AF_INET;
		endpoint->addr4.sin_port = udp_hdr(skb)->source;
		endpoint->addr4.sin_addr.s_addr = ip_hdr(skb)->saddr;
		endpoint->src4.s_addr = ip_hdr(skb)->daddr;
		endpoint->src_if4 = skb->skb_iif;
	} else if (IS_ENABLED(CONFIG_IPV6) && skb->protocol == htons(ETH_P_IPV6)) {
		endpoint->addr6.sin6_family = AF_INET6;
		endpoint->addr6.sin6_port = udp_hdr(skb)->source;
		endpoint->addr6.sin6_addr = ipv6_hdr(skb)->saddr;
		endpoint->addr6.sin6_scope_id = ipv6_iface_scope_id(
			&ipv6_hdr(skb)->saddr, skb->skb_iif);
		endpoint->src6 = ipv6_hdr(skb)->daddr;
	} else {
		return -EINVAL;
	}
	return 0;
}

static bool endpoint_eq(const struct endpoint *a, const struct endpoint *b)
{
	return (a->addr.sa_family == AF_INET && b->addr.sa_family == AF_INET &&
		a->addr4.sin_port == b->addr4.sin_port &&
		a->addr4.sin_addr.s_addr == b->addr4.sin_addr.s_addr &&
		a->src4.s_addr == b->src4.s_addr && a->src_if4 == b->src_if4) ||
	       (a->addr.sa_family == AF_INET6 &&
		b->addr.sa_family == AF_INET6 &&
		a->addr6.sin6_port == b->addr6.sin6_port &&
		ipv6_addr_equal(&a->addr6.sin6_addr, &b->addr6.sin6_addr) &&
		a->addr6.sin6_scope_id == b->addr6.sin6_scope_id &&
		ipv6_addr_equal(&a->src6, &b->src6)) ||
	       unlikely(!a->addr.sa_family && !b->addr.sa_family);
}

void wg_socket_set_peer_endpoint(struct wg_peer *peer,
				 const struct endpoint *endpoint)
{
	/* First we check unlocked, in order to optimize, since it's pretty rare
	 * that an endpoint will change. If we happen to be mid-write, and two
	 * CPUs wind up writing the same thing or something slightly different,
	 * it doesn't really matter much either.
	 */
	if (endpoint_eq(endpoint, &peer->endpoint))
		return;
	write_lock_bh(&peer->endpoint_lock);
	if (endpoint->addr.sa_family == AF_INET) {
		peer->endpoint.addr4 = endpoint->addr4;
		peer->endpoint.src4 = endpoint->src4;
		peer->endpoint.src_if4 = endpoint->src_if4;
	} else if (IS_ENABLED(CONFIG_IPV6) && endpoint->addr.sa_family == AF_INET6) {
		peer->endpoint.addr6 = endpoint->addr6;
		peer->endpoint.src6 = endpoint->src6;
	} else {
		goto out;
	}
	dst_cache_reset(&peer->endpoint_cache);
out:
	write_unlock_bh(&peer->endpoint_lock);
}

void wg_socket_set_peer_endpoint_from_skb(struct wg_peer *peer,
					  const struct sk_buff *skb)
{
	struct endpoint endpoint;

	if (!wg_socket_endpoint_from_skb(&endpoint, skb))
		wg_socket_set_peer_endpoint(peer, &endpoint);
}

void wg_socket_clear_peer_endpoint_src(struct wg_peer *peer)
{
	write_lock_bh(&peer->endpoint_lock);
	memset(&peer->endpoint.src6, 0, sizeof(peer->endpoint.src6));
	dst_cache_reset_now(&peer->endpoint_cache);
	write_unlock_bh(&peer->endpoint_lock);
}

static int wg_receive(struct sock *sk, struct sk_buff *skb)
{
	struct wg_device *wg;

	if (unlikely(!sk))
		goto err;
	wg = sk->sk_user_data;
	if (unlikely(!wg))
		goto err;
	skb_mark_not_on_list(skb);
	wg_packet_receive(wg, skb);
	return 0;

err:
	kfree_skb(skb);
	return 0;
}

static void sock_free(struct sock *sock)
{
	if (unlikely(!sock))
		return;
	sk_clear_memalloc(sock);
	udp_tunnel_sock_release(sock);
}

static void set_sock_opts(struct socket *sock)
{
	sock->sk->sk_allocation = GFP_ATOMIC;
	sock->sk->sk_sndbuf = INT_MAX;
	sk_set_memalloc(sock->sk);
	/* GRO merges a peer's datagrams, so the input path and the socket lookup
	 * run once per merged packet. The socket does not accept UDP_L4 GSO
	 * packets, so udp_queue_rcv_skb splits it again before wg_receive.
	 */
	udp_set_bit(GRO_ENABLED, sock->sk);
}

/* setup_udp_tunnel_sock turns on the conversion of CHECKSUM_UNNECESSARY to
 * CHECKSUM_COMPLETE, which tunnels use for the checksum of the inner packet.
 * WireGuard sets the decrypted packet's checksum state itself, and with the
 * conversion on, udp_rcv_segment splits a GRO packet computing the checksum
 * of every segment in software, although the device has checked them.
 */
static void no_csum_convert(struct sock *sk)
{
	inet_dec_convert_csum(sk);
}

int wg_socket_init(struct wg_device *wg, u16 port)
{
	struct net *net;
	int ret;
	struct udp_tunnel_sock_cfg cfg = {
		.sk_user_data = wg,
		.encap_type = 1,
		.encap_rcv = wg_receive
	};
	struct socket *new4 = NULL, *new6 = NULL;
	struct udp_port_cfg port4 = {
		.family = AF_INET,
		.local_ip.s_addr = htonl(INADDR_ANY),
		.local_udp_port = htons(port),
		.use_udp_checksums = true
	};
#if IS_ENABLED(CONFIG_IPV6)
	int retries = 0;
	struct udp_port_cfg port6 = {
		.family = AF_INET6,
		.local_ip6 = IN6ADDR_ANY_INIT,
		.use_udp6_tx_checksums = true,
		.use_udp6_rx_checksums = true,
		.ipv6_v6only = true
	};
#endif

	rcu_read_lock();
	net = rcu_dereference(wg->creating_net);
	net = net ? maybe_get_net(net) : NULL;
	rcu_read_unlock();
	if (unlikely(!net))
		return -ENONET;

#if IS_ENABLED(CONFIG_IPV6)
retry:
#endif

	ret = udp_sock_create(net, &port4, &new4);
	if (ret < 0) {
		pr_err("%s: Could not create IPv4 socket\n", wg->dev->name);
		goto out;
	}
	set_sock_opts(new4);
	setup_udp_tunnel_sock(net, new4->sk, &cfg);
	no_csum_convert(new4->sk);

#if IS_ENABLED(CONFIG_IPV6)
	if (ipv6_mod_enabled()) {
		port6.local_udp_port = inet_sk(new4->sk)->inet_sport;
		ret = udp_sock_create(net, &port6, &new6);
		if (ret < 0) {
			udp_tunnel_sock_release(new4->sk);
			if (ret == -EADDRINUSE && !port && retries++ < 100)
				goto retry;
			pr_err("%s: Could not create IPv6 socket\n",
			       wg->dev->name);
			goto out;
		}
		set_sock_opts(new6);
		setup_udp_tunnel_sock(net, new6->sk, &cfg);
		no_csum_convert(new6->sk);
	}
#endif

	wg_socket_reinit(wg, new4->sk, new6 ? new6->sk : NULL);
	ret = 0;
out:
	put_net(net);
	return ret;
}

void wg_socket_reinit(struct wg_device *wg, struct sock *new4,
		      struct sock *new6)
{
	struct sock *old4, *old6;

	mutex_lock(&wg->socket_update_lock);
	old4 = rcu_dereference_protected(wg->sock4,
				lockdep_is_held(&wg->socket_update_lock));
	old6 = rcu_dereference_protected(wg->sock6,
				lockdep_is_held(&wg->socket_update_lock));
	rcu_assign_pointer(wg->sock4, new4);
	rcu_assign_pointer(wg->sock6, new6);
	if (new4)
		wg->incoming_port = ntohs(inet_sk(new4)->inet_sport);
	mutex_unlock(&wg->socket_update_lock);
	synchronize_net();
	sock_free(old4);
	sock_free(old6);
}
