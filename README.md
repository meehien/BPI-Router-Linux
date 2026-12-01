# BPI-Router-Linux with fixes for the BPI-R4 / R4 Pro and the BE14 Wi-Fi card

This is frank-w's [BPI-Router-Linux](https://github.com/frank-w/BPI-Router-Linux) (currently 7.3-main) with my patches on top. I run it on a BPI-R4 Pro 8X and a BPI-R4, both with the BE14 card i.e. MT7996, SFP+ modules, an AS21010 WAN PHY and an MxL862xx switch. Most patches fix things I hit on these boards. Some add debug interfaces, which I used to find the others.

The main branch is frank's tip and on top of it the Wi-Fi stack from Felix Fietkau's tree (the mt76 branch of his [wireless](https://github.com/nbd168/wireless) repo), i.e. mac80211, cfg80211 and the drivers with mt76 in them. I take the whole stack because his mt76 fixes reach mainline and frank only a few releases later, and his driver needs the mac80211 it was written for (#46). Then comes one commit per patch. When frank updates his branch, main is rebased on it automatically and force pushed, but only after the new tree built here. Felix's tree I take in again by hand for now. Each pushed build gets a tag (e.g. 7.3-main-20261201-1800) whose message names frank's commit, and only the last few tags are kept. A new -main from frank is ported by hand.

Every commit links to an issue. An issue is one problem or one feature. It stays open while it still needs fixing. A closed issue is fixed and its label says where: fixed:our-patch or fixed:upstream. For the later the issue names the upstream commit. The other labels are area:, type: and origin: (recarry means the patch is someone elses and keeps its author).

The issues link to a related issue in frank's repo whenever there is one, so the fixes can be found from there.
