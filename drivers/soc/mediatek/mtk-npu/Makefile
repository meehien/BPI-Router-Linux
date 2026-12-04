# SPDX-License-Identifier: GPL-2.0-or-later
obj-$(CONFIG_MTK_NPU) += mtk-npu.o

ccflags-y += -I$(src)/inc

mtk-npu-y := core.o firmware.o mbox.o
mtk-npu-$(CONFIG_MTK_NPU_MEM_TEST) += mem-test.o
