# BPI-Router-Linux with fixes and features for the BPI-R4 / R4 Pro

This is frank-w's [BPI-Router-Linux](https://github.com/frank-w/BPI-Router-Linux) (currently 7.3-main) with my patches on top. Tested on a BPI-R4 Pro 8X and a BPI-R4, both with the BE14 Wi-Fi card (MT7996), SFP+ modules, an AS21010 WAN PHY and an MxL862xx switch.

Main additions:

Ethernet (mtk_eth)
- hardware LRO on MT7988, also behind DSA conduits, with automatic flow choice (lro-auto, lro-engine)
- DMA hang check that only fires when the rings stop moving, and automatic frame engine recovery
- QDMA as tc offload: shape the WAN uplink and prioritise devices in hardware
- PDMA NAPI switchable between softirq and threads at runtime
- cheaper TX completion, small frames no longer take a whole jumbo RX buffer
- running totals of the frame engine drop counters
- register fixes from an audit against the MT7988 manuals

Wi-Fi (BE14 / mt7996)
- the wireless stack from Felix Fietkau's tree plus OpenWrt's pending mac80211 fixes
- WED offload for the BE14 on MT7988, with reset and buffer fixes
- offloaded flows keep their DSCP, ECN and TID
- runtime switches for spatial reuse, SCS, MU modes, A-MSDU and preamble puncturing
- firmware queue control (RED, airtime fairness, per-AC cap) and debug interfaces
- stations that leave while asleep no longer block AQL

Switch, PHYs and SFP
- AS21010 WAN PHY: probe and negotiation fixes, link watchdog with firmware reload, LEDs
- SFP: RollBall and BCM84891 10GBASE-T modules, quirks and LED triggers
- MxL862xx driver from OpenWrt and offload behind tag_8021q DSA switches
- bridge and flowtable fixes for hosts that move between ports

SoC and boards
- R4 Pro board description, supplies and rails, BE14 card reset over PCIe
- all eight LVTS sensors, CPU throttling and a hardware reset at 125 C
- cpufreq boost, turbo OPPs and OPP voltages tunable at runtime
- EIP-197 crypto engine through the upstream safexcel driver
- TOPS (NPU) bring-up, with an AQM running on it
- watchdog reports why the box last reset
- Sierra EM919x modem on the M.2 slot

WireGuard
- encrypted packets sent as UDP GSO runs and GRO on the receive socket
