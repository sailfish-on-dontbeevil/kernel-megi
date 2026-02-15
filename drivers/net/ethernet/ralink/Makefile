#
# Makefile for the Ralink SoCs built-in ethernet macs
#

ralink-eth-y					+= mtk_eth_soc.o ethtool.o
ralink-eth-$(CONFIG_NET_RALINK_RT3050)		+= soc_rt3050.o
obj-$(CONFIG_NET_RALINK_ESW_RT3050)		+= esw_rt3050.o
obj-$(CONFIG_NET_RALINK_SOC)			+= ralink-eth.o
