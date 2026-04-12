// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ralink RT305X / MT7628 embedded switch driver
 *
 * Original authors:
 *   Copyright (C) 2009-2015 John Crispin <blogic@openwrt.org>
 *   Copyright (C) 2009-2015 Felix Fietkau <nbd@nbd.name>
 *   Copyright (C) 2013-2015 Michael Lee <igvtee@gmail.com>
 *   Copyright (C) 2016 Vittorio Gambaletta <openwrt@vittgam.net>
 *
 * Rewritten for DSA by Ondřej Jirman <megi@xff.cz>
 *
 * Hardware limitations:
 *   - No large frame support (PKT_MAX_LEN at most 1536)
 *   - Can't mix untagged and tagged VLANs on one port simultaneously
 *   - CPU port (port 6) is an internal GMII connection with no frame
 *     tagging -> DSA_TAG_PROTO_NONE; isolation done via VLAN filtering
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/platform_device.h>
#include <linux/of_device.h>
#include <linux/of_irq.h>
#include <linux/of_mdio.h>
#include <linux/of_net.h>
#include <linux/reset.h>
#include <linux/regmap.h>
#include <linux/etherdevice.h>
#include <linux/interrupt.h>
#include <linux/workqueue.h>
#include <uapi/linux/if_bridge.h>
#include <net/dsa.h>

#include <asm/mach-ralink/ralink_regs.h>

#define RT305X_ESW_REG_ISR		0x00	/* interrupt status  (W1C)  */
#define RT305X_ESW_REG_IMR		0x04	/* interrupt mask           */
#define RT305X_ESW_REG_FCT0		0x08
#define RT305X_ESW_REG_PFC1		0x14
#define RT305X_ESW_REG_ATS		0x24
#define RT305X_ESW_REG_ATS0		0x28
#define RT305X_ESW_REG_ATS1		0x2c
#define RT305X_ESW_REG_ATS2		0x30
#define RT305X_ESW_REG_PVIDC(_n)	(0x40 + 4 * (_n))
#define RT305X_ESW_REG_VLANI(_n)	(0x50 + 4 * (_n))
#define RT305X_ESW_REG_VMSC(_n)		(0x70 + 4 * (_n))
#define RT305X_ESW_REG_POA		0x80	/* port status (volatile)   */
#define RT305X_ESW_REG_FPA		0x84
#define RT305X_ESW_REG_SOCPC		0x8c
#define RT305X_ESW_REG_POC0		0x90
#define RT305X_ESW_REG_POC1		0x94
#define RT305X_ESW_REG_POC2		0x98
#define RT305X_ESW_REG_SGC		0x9c
#define RT305X_ESW_REG_STRT		0xa0
#define RT305X_ESW_REG_P0LED		0xa4
#define RT305X_ESW_REG_P1LED		0xa8
#define RT305X_ESW_REG_P2LED		0xac
#define RT305X_ESW_REG_P3LED		0xb0
#define RT305X_ESW_REG_P4LED		0xb4
#define RT305X_ESW_REG_PCR0		0xc0	/* MDIO command             */
#define RT305X_ESW_REG_PCR1		0xc4	/* MDIO status (volatile)   */
#define RT305X_ESW_REG_FPA2		0xc8
#define RT305X_ESW_REG_FCT2		0xcc
#define RT305X_ESW_REG_SGC2		0xe4
#define RT305X_ESW_REG_PXPC(_x)	(0xe8 + 4 * (_x)) /* RX counters  */
#define RT305X_ESW_REG_P1PC		0xec
#define RT305X_ESW_REG_P2PC		0xf0
#define RT305X_ESW_REG_P3PC		0xf4
#define RT305X_ESW_REG_P4PC		0xf8
#define RT305X_ESW_REG_P5PC		0xfc

/* MT7628 / RT5350 extra registers */
#define RT5350_ESW_REG_PXTPC(_x)	(0x150 + 4 * (_x)) /* TX counters */
#define RT5350_ESW_REG_LED_CONTROL	0x168

/* Highest register address in the block — used as regmap max_register. */
#define RT305X_ESW_REG_MAX		RT5350_ESW_REG_LED_CONTROL

/* ISR / IMR */
#define RT305X_ESW_PORT_ST_CHG		BIT(26)

/* PCR0/PCR1 — internal MDIO write path */
#define RT305X_ESW_PCR0_WT_NWAY_DATA_S	16
#define RT305X_ESW_PCR0_RD_PHY_CMD        BIT(14)
#define RT305X_ESW_PCR0_WT_PHY_CMD	BIT(13)
#define RT305X_ESW_PCR0_CPU_PHY_REG_S	8
#define RT305X_ESW_PCR1_WT_DONE		BIT(0)
#define RT305X_ESW_PCR1_RD_RDY            BIT(1)
#define RT305X_ESW_PCR1_RD_DATA_S         16

/* PVIDC — port default VID, two ports per register */
#define RT305X_ESW_PVIDC_PVID_M		0xfff
#define RT305X_ESW_PVIDC_PVID_S		12

/* VLANI — VLAN ID table, two VIDs per register */
#define RT305X_ESW_VLANI_VID_M		0xfff
#define RT305X_ESW_VLANI_VID_S		12

/* VMSC — VLAN member/source check, four entries per register */
#define RT305X_ESW_VMSC_MSC_M		0xff
#define RT305X_ESW_VMSC_MSC_S		8

/* SOCPC */
#define RT305X_ESW_SOCPC_DISUN2CPU_S	0
#define RT305X_ESW_SOCPC_DISMC2CPU_S	8
#define RT305X_ESW_SOCPC_DISBC2CPU_S	16
#define RT305X_ESW_SOCPC_CRC_PADDING	BIT(25)

/* POC0 */
#define RT305X_ESW_POC0_EN_BP_S		0
#define RT305X_ESW_POC0_EN_FC_S		8
#define RT305X_ESW_POC0_DIS_PORT_M	0x7f
#define RT305X_ESW_POC0_DIS_PORT_S	23

/* POC2 */
#define RT305X_ESW_POC2_UNTAG_EN_M	0xff
#define RT305X_ESW_POC2_UNTAG_EN_S	0
#define RT305X_ESW_POC2_ENAGING_S	8

/* SGC */
#define RT305X_ESW_GSC_BC_STROM_MASK	0x3
#define RT305X_ESW_GSC_BC_STROM_SHIFT	4
#define RT305X_ESW_GSC_LED_FREQ_MASK	0x3
#define RT305X_ESW_GSC_LED_FREQ_SHIFT	23

/* SGC2 */
#define RT305X_ESW_SGC2_LAN_PMAP_M	0x3f
#define RT305X_ESW_SGC2_LAN_PMAP_S	24

/* PFC1 */
#define RT305X_ESW_PFC1_EN_VLAN_M	0xff
#define RT305X_ESW_PFC1_EN_VLAN_S	16

/* POA — live port status */
#define RT305X_ESW_LINK_S		25
#define RT305X_ESW_DUPLEX_S		9
#define RT305X_ESW_SPD_S		0

/* LED modes */
#define RT305X_ESW_LED_LINKACT		5

/* Timeouts */
#define RT305X_ESW_PHY_TIMEOUT		(5 * HZ)

/* Port / VLAN counts */
#define RT305X_ESW_NUM_PORTS		7
#define RT305X_ESW_NUM_LEDS		5	/* ports 0..4 have LEDs     */
#define RT305X_ESW_NUM_LANWAN		6	/* ports 0..5               */
#define RT305X_ESW_NUM_VLANS		16	/* HW VLAN table depth      */
#define RT305X_ESW_NUM_VIDS		4096

/* Named ports */
#define RT305X_ESW_PORT5		5
#define RT305X_ESW_PORT6		6	/* CPU (GMII) port          */

/* Port bitmaps */
#define RT305X_ESW_PORTS_INTERNAL	(BIT(0)|BIT(1)|BIT(2)|BIT(3)|BIT(4))
#define RT305X_ESW_PORTS_NOCPU		(RT305X_ESW_PORTS_INTERNAL | BIT(5))
#define RT305X_ESW_PORTS_CPU		BIT(RT305X_ESW_PORT6)
#define RT305X_ESW_PORTS_ALL		(RT305X_ESW_PORTS_NOCPU | RT305X_ESW_PORTS_CPU)
#define RT305X_ESW_PORTS_NONE		0

#define RT305X_ESW_PMAP_LLLLLL		0x3f
#define RT305X_ESW_VLAN_NONE		0xfff

/**
 * struct rt305x_esw_vlan - software shadow of one HW VLAN slot
 * @vid:   802.1Q VID (RT305X_ESW_VLAN_NONE when the slot is free)
 * @ports: bitmask of member ports (bit N -> port N)
 */
struct rt305x_esw_vlan {
	u16	vid;
	u8	ports;
};

/**
 * struct rt305x_esw - driver private state
 * @dev:              underlying &platform_device device
 * @regmap:           regmap handle for the switch MMIO register block;
 *                    owns the ioremap and provides internal locking
 * @irq:              platform IRQ number
 * @port_map:         DT portmap override (0 -> use default)
 * @port_disable:     DT port-disable mask override
 * @reg_initval_fct2: DT override for FCT2 init value (0 -> use default)
 * @reg_initval_fpa2: DT override for FPA2 init value (0 -> use default)
 * @reg_led_polarity: DT LED polarity bits (MT7628)
 * @reg_led_source:   DT LED source select (MT7628)
 * @rst_ephy:         optional exclusive EPHY reset controller (MT7628)
 * @ds:               DSA switch handle
 * @vlans:            software shadow of the 16-slot HW VLAN table
 * @untag_map:        bitmask of ports currently configured for tag-stripping
 * @irq_work:         bottom-half that calls dsa_port_phylink_mac_change()
 */
struct rt305x_esw {
	struct device		*dev;
	struct regmap		*regmap;
	int			irq;
	struct dsa_switch	ds;

	unsigned char		port_map;
	unsigned char		port_disable;
	unsigned int		reg_initval_fct2;
	unsigned int		reg_initval_fpa2;
	unsigned int		reg_led_polarity;
	unsigned int		reg_led_source;

	struct reset_control	*rst_ephy;

	struct rt305x_esw_vlan	vlans[RT305X_ESW_NUM_VLANS];
	u8			untag_map;

	struct work_struct	irq_work;
};

static int rt305x_mdio_wait_done(struct rt305x_esw *esw, u32 mask, bool is_set)
{
	u32 pcr1;

	return regmap_read_poll_timeout(esw->regmap, RT305X_ESW_REG_PCR1,
				       pcr1, !!is_set ^ !(pcr1 & mask),
				       1, 50000);
}

static int rt305x_mdio_write(struct rt305x_esw *esw, u32 phy_addr,
			     u32 phy_reg, u32 data)
{
	int ret;

	if (rt305x_mdio_wait_done(esw, RT305X_ESW_PCR1_WT_DONE, false))
		goto timeout;

	regmap_write(esw->regmap, RT305X_ESW_REG_PCR0,
		     ((data & 0xffff) << RT305X_ESW_PCR0_WT_NWAY_DATA_S) |
		     (phy_reg << RT305X_ESW_PCR0_CPU_PHY_REG_S) |
		     phy_addr | RT305X_ESW_PCR0_WT_PHY_CMD);

	if (rt305x_mdio_wait_done(esw, RT305X_ESW_PCR1_WT_DONE, true))
		goto timeout;

	return 0;

timeout:
	dev_err(esw->dev, "MDIO write timeout (phy=%u reg=%u)\n",
		phy_addr, phy_reg);
	return -ETIMEDOUT;
}

static int esw_mdio_read(struct mii_bus *bus, int addr, int regnum)
{
	struct rt305x_esw *esw = bus->priv;
	u32 pcr1, val;
	int ret;

	if (rt305x_mdio_wait_done(esw, RT305X_ESW_PCR1_RD_RDY, false))
		goto timeout;

	regmap_write(esw->regmap, RT305X_ESW_REG_PCR0,
		(regnum << RT305X_ESW_PCR0_CPU_PHY_REG_S) |
                addr | RT305X_ESW_PCR0_RD_PHY_CMD);

	if (rt305x_mdio_wait_done(esw, RT305X_ESW_PCR1_RD_RDY, true))
		goto timeout;

	regmap_read(esw->regmap, RT305X_ESW_REG_PCR1, &val);
        return (val >> RT305X_ESW_PCR1_RD_DATA_S) & 0xffff;

timeout:
	dev_err(esw->dev, "MDIO read timeout (phy=%u reg=%u)\n",
		addr, regnum);
	return -ETIMEDOUT;
}

static int esw_mdio_write(struct mii_bus *bus, int addr, int regnum, u16 val)
{
	return rt305x_mdio_write(bus->priv, addr, regnum, val);
}

static void esw_get_vlan_id(struct rt305x_esw *esw, unsigned int vlan,
			   unsigned int *vid)
{
	unsigned int s = RT305X_ESW_VLANI_VID_S * (vlan % 2);
	u32 val;

	regmap_read(esw->regmap, RT305X_ESW_REG_VLANI(vlan / 2), &val);
	*vid = (val >> s) & RT305X_ESW_VLANI_VID_M;
}

static void esw_set_vlan_id(struct rt305x_esw *esw, unsigned int vlan,
			   unsigned int vid)
{
	unsigned int s = RT305X_ESW_VLANI_VID_S * (vlan % 2);

	regmap_update_bits(esw->regmap,
			  RT305X_ESW_REG_VLANI(vlan / 2),
			  RT305X_ESW_VLANI_VID_M << s,
			  (vid & RT305X_ESW_VLANI_VID_M) << s);
}

static void esw_get_vmsc(struct rt305x_esw *esw, unsigned int vlan,
			unsigned int *msc)
{
	unsigned int s = RT305X_ESW_VMSC_MSC_S * (vlan % 4);
	u32 val;

	regmap_read(esw->regmap, RT305X_ESW_REG_VMSC(vlan / 4), &val);
	*msc = (val >> s) & RT305X_ESW_VMSC_MSC_M;
}

static void esw_set_vmsc(struct rt305x_esw *esw, unsigned int vlan,
			unsigned int msc)
{
	unsigned int s = RT305X_ESW_VMSC_MSC_S * (vlan % 4);

	regmap_update_bits(esw->regmap,
				  RT305X_ESW_REG_VMSC(vlan / 4),
				  RT305X_ESW_VMSC_MSC_M << s,
				  (msc & RT305X_ESW_VMSC_MSC_M) << s);
}

static void esw_get_pvid(struct rt305x_esw *esw, unsigned int port,
			unsigned int *pvid)
{
	unsigned int s = RT305X_ESW_PVIDC_PVID_S * (port % 2);
	u32 val;

	regmap_read(esw->regmap, RT305X_ESW_REG_PVIDC(port / 2), &val);
	*pvid = (val >> s) & RT305X_ESW_PVIDC_PVID_M;
}

static void esw_set_pvid(struct rt305x_esw *esw, unsigned int port,
			unsigned int pvid)
{
	unsigned int s = RT305X_ESW_PVIDC_PVID_S * (port % 2);

	regmap_update_bits(esw->regmap,
				  RT305X_ESW_REG_PVIDC(port / 2),
				  RT305X_ESW_PVIDC_PVID_M << s,
				  (pvid & RT305X_ESW_PVIDC_PVID_M) << s);
}

static void esw_get_port_disable(struct rt305x_esw *esw, unsigned int *mask)
{
	u32 val;

	regmap_read(esw->regmap, RT305X_ESW_REG_POC0, &val);
	*mask = (val >> RT305X_ESW_POC0_DIS_PORT_S) &
			RT305X_ESW_POC0_DIS_PORT_M;
}

static int esw_set_port_disable(struct rt305x_esw *esw,
				unsigned int disable_mask)
{
	unsigned int old_mask, enable_mask, changed;
	int i;

	esw_get_port_disable(esw, &old_mask);

	changed     = old_mask ^ disable_mask;
	enable_mask = old_mask & ~disable_mask;

	/*
	 * Enable ports in hardware before the MII writes so the PHY
	 * register access is not gated by the disable bit.
	 */
	regmap_update_bits(esw->regmap, RT305X_ESW_REG_POC0,
				 RT305X_ESW_POC0_DIS_PORT_M << RT305X_ESW_POC0_DIS_PORT_S,
				 enable_mask << RT305X_ESW_POC0_DIS_PORT_S);

	for (i = 0; i < RT305X_ESW_NUM_LEDS; i++) {
		if (!(changed & BIT(i)))
			continue;
		if (disable_mask & BIT(i))
			rt305x_mdio_write(esw, i, MII_BMCR, BMCR_PDOWN);
		else
			rt305x_mdio_write(esw, i, MII_BMCR,
					 BMCR_FULLDPLX | BMCR_ANENABLE |
					 BMCR_ANRESTART | BMCR_SPEED100);
	}

	/* Commit the full disable mask. */
	regmap_update_bits(esw->regmap, RT305X_ESW_REG_POC0,
				  RT305X_ESW_POC0_DIS_PORT_M << RT305X_ESW_POC0_DIS_PORT_S,
				  disable_mask << RT305X_ESW_POC0_DIS_PORT_S);
	return 0;
}

static void esw_mt7628_phy_init(struct rt305x_esw *esw)
{
	int i;

	reset_control_assert(esw->rst_ephy);
	usleep_range(60, 120);
	reset_control_deassert(esw->rst_ephy);
	usleep_range(60, 120);

	/*
	 * LED control register is a plain write; regmap_write() maps
	 * directly to a 32-bit MMIO store.
	 */
	regmap_write(esw->regmap, RT5350_ESW_REG_LED_CONTROL,
		     (esw->reg_led_polarity & 0x1f) |
		     ((esw->reg_led_source << 8) & 0x700));

	rt305x_mdio_write(esw, 0, 31, 0x2000); /* switch to G2 page */
	rt305x_mdio_write(esw, 0, 26, 0x0020);

	for (i = 0; i < 5; i++) {
		rt305x_mdio_write(esw, i, 31, 0x8000);
		rt305x_mdio_write(esw, i,  0, 0x3100);
		rt305x_mdio_write(esw, i, 30, 0xa000);
		rt305x_mdio_write(esw, i, 31, 0xa000);
		rt305x_mdio_write(esw, i, 16, 0x0606);
		rt305x_mdio_write(esw, i, 23, 0x0f0e);
		rt305x_mdio_write(esw, i, 24, 0x1610);
		rt305x_mdio_write(esw, i, 30, 0x1f15);
		rt305x_mdio_write(esw, i, 28, 0x6111);
		rt305x_mdio_write(esw, i, 31, 0x2000);
		rt305x_mdio_write(esw, i, 26, 0x0000);
	}

	/* 100Base AOI tuning — magic values from vendor datasheet. */
	rt305x_mdio_write(esw, 0, 31, 0x5000);
	rt305x_mdio_write(esw, 0, 19, 0x004a);
	rt305x_mdio_write(esw, 0, 20, 0x015a);
	rt305x_mdio_write(esw, 0, 21, 0x00ee);
	rt305x_mdio_write(esw, 0, 22, 0x0033);
	rt305x_mdio_write(esw, 0, 23, 0x020a);
	rt305x_mdio_write(esw, 0, 24, 0x0000);
	rt305x_mdio_write(esw, 0, 25, 0x024a);
	rt305x_mdio_write(esw, 0, 26, 0x035a);
	rt305x_mdio_write(esw, 0, 27, 0x02ee);
	rt305x_mdio_write(esw, 0, 28, 0x0233);
	rt305x_mdio_write(esw, 0, 29, 0x000a);
	rt305x_mdio_write(esw, 0, 30, 0x0000);
}

static int esw_hw_init(struct rt305x_esw *esw)
{
	unsigned int port_disable;
	u8 port_map;

	/* Voodoo from the original vendor driver. */
	regmap_write(esw->regmap, RT305X_ESW_REG_FCT0, 0xC8A07850);
	regmap_write(esw->regmap, RT305X_ESW_REG_SGC2, 0x00000000);

	/* Port priority 1 for all ports; enable VLAN awareness globally. */
	regmap_write(esw->regmap, RT305X_ESW_REG_PFC1,
			   0x00005555 |
			   (RT305X_ESW_PORTS_ALL << RT305X_ESW_PFC1_EN_VLAN_S));

	/* Enable back-pressure and flow control on all ports. */
	regmap_write(esw->regmap, RT305X_ESW_REG_POC0,
			   (RT305X_ESW_PORTS_ALL << RT305X_ESW_POC0_EN_BP_S) |
			   (RT305X_ESW_PORTS_ALL << RT305X_ESW_POC0_EN_FC_S));

	/* Enable aging; strip VLAN tags on egress for all non-CPU ports. */
	regmap_write(esw->regmap, RT305X_ESW_REG_POC2,
			   (RT305X_ESW_PORTS_ALL   << RT305X_ESW_POC2_ENAGING_S) |
			   (RT305X_ESW_PORTS_NOCPU << RT305X_ESW_POC2_UNTAG_EN_S));

	regmap_write(esw->regmap, RT305X_ESW_REG_FCT2,
			   esw->reg_initval_fct2 ? esw->reg_initval_fct2
						 : 0x0002500c);

	/*
	 * 300 s aging, max packet length 1536, broadcast storm prevention
	 * disabled, collision abort disabled, MAC XOR48 hash, 10-packet
	 * back-pressure jam, 30 ms LED flash, unmatched IGMP -> broadcast.
	 */
	regmap_write(esw->regmap, RT305X_ESW_REG_SGC, 0x0008a301);

	/* SoC port: CRC padding; steer UC/MC/BC frames to the CPU port. */
	regmap_write(esw->regmap, RT305X_ESW_REG_SOCPC,
			   RT305X_ESW_SOCPC_CRC_PADDING |
			   (RT305X_ESW_PORTS_CPU << RT305X_ESW_SOCPC_DISUN2CPU_S) |
			   (RT305X_ESW_PORTS_CPU << RT305X_ESW_SOCPC_DISMC2CPU_S) |
			   (RT305X_ESW_PORTS_CPU << RT305X_ESW_SOCPC_DISBC2CPU_S));

	regmap_write(esw->regmap, RT305X_ESW_REG_FPA2,
			   esw->reg_initval_fpa2 ? esw->reg_initval_fpa2
						 : 0x3f502b28);

	regmap_write(esw->regmap, RT305X_ESW_REG_FPA, 0x00000000);

	/* Default LEDs: link+activity on physical ports 0..4. */
	regmap_write(esw->regmap, RT305X_ESW_REG_P0LED, RT305X_ESW_LED_LINKACT);
	regmap_write(esw->regmap, RT305X_ESW_REG_P1LED, RT305X_ESW_LED_LINKACT);
	regmap_write(esw->regmap, RT305X_ESW_REG_P2LED, RT305X_ESW_LED_LINKACT);
	regmap_write(esw->regmap, RT305X_ESW_REG_P3LED, RT305X_ESW_LED_LINKACT);
	regmap_write(esw->regmap, RT305X_ESW_REG_P4LED, RT305X_ESW_LED_LINKACT);

	/* Merge DT port_disable with whatever the HW reports at boot. */
	esw_get_port_disable(esw, &port_disable);
	port_disable |= esw->port_disable;

	esw_set_port_disable(esw, port_disable);

	/* SoC-specific PHY bringup. */
	if (ralink_soc == MT762X_SOC_MT7628AN)
		esw_mt7628_phy_init(esw);

	/* Publish the LAN port map (informational; read by user-space). */
	port_map = esw->port_map ? esw->port_map : RT305X_ESW_PMAP_LLLLLL;
	regmap_update_bits(esw->regmap, RT305X_ESW_REG_SGC2,
				 RT305X_ESW_SGC2_LAN_PMAP_M << RT305X_ESW_SGC2_LAN_PMAP_S,
				 (u32)port_map << RT305X_ESW_SGC2_LAN_PMAP_S);

	/*
	 * Place all ports in VLAN slot 0 (VID=0, no tag prepended) so
	 * frames are not dropped before DSA configures real VLANs.
	 */
	esw_set_vlan_id(esw, 0, 0);
	esw_set_vmsc(esw, 0, RT305X_ESW_PORTS_ALL);

	/* Unmask port-state-change interrupt; mask everything else. */
	regmap_write(esw->regmap, RT305X_ESW_REG_IMR,
			    ~RT305X_ESW_PORT_ST_CHG);
	return 0;
}

static void esw_irq_work(struct work_struct *work)
{
	struct rt305x_esw *esw = container_of(work, struct rt305x_esw, irq_work);
	u32 poa;
	int port;

	/*
	 * POA is volatile; this regmap_read() always hits the hardware.
	 * Bit [25 + N] = link state of port N.
	 */
	regmap_read(esw->regmap, RT305X_ESW_REG_POA, &poa);
	poa >>= RT305X_ESW_LINK_S;

	for (port = 0; port <= RT305X_ESW_PORT5; port++)
		dsa_port_phylink_mac_change(&esw->ds, port, !!(poa & BIT(port)));
}

static irqreturn_t esw_interrupt(int irq, void *dev_id)
{
	struct rt305x_esw *esw = dev_id;
	u32 status;

	regmap_read(esw->regmap, RT305X_ESW_REG_ISR, &status);
	regmap_write(esw->regmap, RT305X_ESW_REG_ISR, status);

	if (status & RT305X_ESW_PORT_ST_CHG)
		schedule_work(&esw->irq_work);

	return IRQ_HANDLED;
}

static enum dsa_tag_protocol
esw_get_tag_protocol(struct dsa_switch *ds, int port,
		     enum dsa_tag_protocol mprot)
{
	/*
	 * The RT305X CPU port is an internal GMII bus.  There is no
	 * documented frame-tagging mechanism, so traffic isolation relies
	 * on VLAN filtering (port_vlan_add/del below).
	 */
	return DSA_TAG_PROTO_NONE;
}

static int esw_setup(struct dsa_switch *ds)
{
	struct rt305x_esw *esw = ds->priv;
	int ret;

	ds->vlan_filtering_is_global = false;

	ret = esw_hw_init(esw);
	if (ret)
		return ret;

	return devm_request_irq(esw->dev, esw->irq, esw_interrupt, 0,
				"rt305x-esw", esw);
}

static void esw_teardown(struct dsa_switch *ds)
{
	struct rt305x_esw *esw = ds->priv;

	/* Mask all interrupts before the regmap mapping is freed. */
	regmap_write(esw->regmap, RT305X_ESW_REG_IMR, ~0u);
	cancel_work_sync(&esw->irq_work);
}

static int esw_port_enable(struct dsa_switch *ds, int port,
			   struct phy_device *phy)
{
	struct rt305x_esw *esw = ds->priv;
	unsigned int mask;

	esw_get_port_disable(esw, &mask);

	return esw_set_port_disable(esw, mask & ~BIT(port));
}

static void esw_port_disable(struct dsa_switch *ds, int port)
{
	struct rt305x_esw *esw = ds->priv;
	unsigned int mask;

	esw_get_port_disable(esw, &mask);
	esw_set_port_disable(esw, mask | BIT(port));
}

static void esw_phylink_get_caps(struct dsa_switch *ds, int port,
				 struct phylink_config *config)
{
	config->mac_capabilities |= MAC_ASYM_PAUSE | MAC_SYM_PAUSE | MAC_10 | MAC_100 | MAC_1000FD;

	switch (port) {
	case 0 ... 4:
		__set_bit(PHY_INTERFACE_MODE_INTERNAL, config->supported_interfaces);
		__set_bit(PHY_INTERFACE_MODE_MII, config->supported_interfaces);
		break;

	case 5:
		//phy_interface_set_rgmii(config->supported_interfaces);
		//__set_bit(PHY_INTERFACE_MODE_MII, config->supported_interfaces);
		__set_bit(PHY_INTERFACE_MODE_GMII, config->supported_interfaces);
		break;

	case 6:
		__set_bit(PHY_INTERFACE_MODE_GMII, config->supported_interfaces);
		//__set_bit(PHY_INTERFACE_MODE_RGMII, config->supported_interfaces);
		break;
	}
}

static void esw_get_port_link(struct dsa_switch *ds, int port,
			      struct phylink_link_state *state)
{
	struct rt305x_esw *esw = ds->priv;
	u32 poa, speed_bits;

	if (port < 0 || port >= RT305X_ESW_NUM_PORTS) {
		state->link = false;
		return;
	}

	regmap_read(esw->regmap, RT305X_ESW_REG_POA, &poa);
	poa >>= port;

	state->link   = (poa >> RT305X_ESW_LINK_S)   & 1;
	state->duplex = ((poa >> RT305X_ESW_DUPLEX_S) & 1)
			? DUPLEX_FULL : DUPLEX_HALF;

	if (port < RT305X_ESW_NUM_LEDS) {
		speed_bits = (poa >> RT305X_ESW_SPD_S) & 1;
	} else {
		if (port == RT305X_ESW_NUM_PORTS - 1)
			poa >>= 1;
		speed_bits = (poa >> RT305X_ESW_SPD_S) & 3;
	}

	switch (speed_bits) {
	case 0:  state->speed = SPEED_10;      break;
	case 1:  state->speed = SPEED_100;     break;
	case 2:
	case 3:  state->speed = SPEED_1000;    break;
	default: state->speed = SPEED_UNKNOWN; break;
	}
}

static int esw_find_vlan_slot(struct rt305x_esw *esw, u16 vid, bool create)
{
	int i, free = -1;

	for (i = 0; i < RT305X_ESW_NUM_VLANS; i++) {
		if (esw->vlans[i].vid == vid &&
		    esw->vlans[i].ports != RT305X_ESW_PORTS_NONE)
			return i;
		if (free == -1 &&
		    esw->vlans[i].ports == RT305X_ESW_PORTS_NONE)
			free = i;
	}

	return (create && free != -1) ? free : -ENOSPC;
}

static int esw_commit_vlan(struct rt305x_esw *esw, int slot)
{
	if (esw->vlans[slot].ports == RT305X_ESW_PORTS_NONE) {
		esw_set_vlan_id(esw, slot, RT305X_ESW_VLAN_NONE);
		esw_set_vmsc(esw, slot, RT305X_ESW_PORTS_NONE);
		return 0;
	}

	esw_set_vlan_id(esw, slot, esw->vlans[slot].vid);
	esw_set_vmsc(esw, slot, esw->vlans[slot].ports);
	return 0;
}

static int esw_commit_untag(struct rt305x_esw *esw)
{
	regmap_update_bits(esw->regmap, RT305X_ESW_REG_POC2,
			   RT305X_ESW_POC2_UNTAG_EN_M << RT305X_ESW_POC2_UNTAG_EN_S,
			   (u32)esw->untag_map << RT305X_ESW_POC2_UNTAG_EN_S);

	return 0;
}

static int esw_port_vlan_filtering(struct dsa_switch *ds, int port,
				   bool vlan_filtering,
				   struct netlink_ext_ack *extack)
{
	struct rt305x_esw *esw = ds->priv;
	u32 en_vlan;

	if (vlan_filtering) {
		en_vlan = RT305X_ESW_PORTS_ALL;
	} else {
		esw_set_vlan_id(esw, 0, 0);
		esw_set_vmsc(esw, 0, RT305X_ESW_PORTS_ALL);
		en_vlan = 0;
	}

	regmap_update_bits(esw->regmap, RT305X_ESW_REG_PFC1,
			   RT305X_ESW_PFC1_EN_VLAN_M << RT305X_ESW_PFC1_EN_VLAN_S,
			   en_vlan << RT305X_ESW_PFC1_EN_VLAN_S);
	return 0;
}

static int esw_port_vlan_add(struct dsa_switch *ds, int port,
			     const struct switchdev_obj_port_vlan *vlan,
			     struct netlink_ext_ack *extack)
{
	struct rt305x_esw *esw = ds->priv;
	bool untagged = vlan->flags & BRIDGE_VLAN_INFO_UNTAGGED;
	bool pvid     = vlan->flags & BRIDGE_VLAN_INFO_PVID;
	int slot;

	slot = esw_find_vlan_slot(esw, vlan->vid, true);
	if (slot < 0) {
		NL_SET_ERR_MSG_MOD(extack,
			"No free VLAN slot in RT305X HW table (max 16)");
		return -ENOSPC;
	}

	esw->vlans[slot].vid    = vlan->vid;
	esw->vlans[slot].ports |= BIT(port);

	esw_commit_vlan(esw, slot);

	if (untagged)
		esw->untag_map |=  BIT(port);
	else
		esw->untag_map &= ~BIT(port);

	esw_commit_untag(esw);

	if (pvid)
		esw_set_pvid(esw, port, vlan->vid);

	return 0;
}

static int esw_port_vlan_del(struct dsa_switch *ds, int port,
			     const struct switchdev_obj_port_vlan *vlan)
{
	struct rt305x_esw *esw = ds->priv;
	unsigned int current_pvid;
	int slot;

	slot = esw_find_vlan_slot(esw, vlan->vid, false);
	if (slot < 0)
		return -ENOENT;

	esw->vlans[slot].ports &= ~BIT(port);
	if (!esw->vlans[slot].ports)
		esw->vlans[slot].vid = RT305X_ESW_VLAN_NONE;

	esw_commit_vlan(esw, slot);

	/* Restore untagged egress on the port after VLAN removal. */
	esw->untag_map |= BIT(port);
	esw_commit_untag(esw);

	/* Clear PVID if it pointed to the VLAN we just removed. */
	esw_get_pvid(esw, port, &current_pvid);

	if (current_pvid == vlan->vid)
		esw_set_pvid(esw, port, 0);

	return 0;
}

static void esw_port_stp_state_set(struct dsa_switch *ds, int port, u8 state)
{
	struct rt305x_esw *esw = ds->priv;
	unsigned int mask;

	esw_get_port_disable(esw, &mask);

	switch (state) {
	case BR_STATE_DISABLED:
	case BR_STATE_BLOCKING:
	case BR_STATE_LISTENING:
		mask |= BIT(port);
		break;
	case BR_STATE_LEARNING:
	case BR_STATE_FORWARDING:
		mask &= ~BIT(port);
		break;
	}

	esw_set_port_disable(esw, mask);
}

enum esw_stats_idx {
	ESW_STAT_RX_GOOD,
	ESW_STAT_RX_BAD,
	ESW_STAT_TX_GOOD,	/* MT7628 only; zero on RT305X */
	ESW_STAT_TX_BAD,	/* MT7628 only; zero on RT305X */
	ESW_STAT_COUNT,
};

static const char esw_stats_strings[][ETH_GSTRING_LEN] = {
	"rx_good_packets",
	"rx_bad_packets",
	"tx_good_packets",
	"tx_bad_packets",
};

static void esw_get_strings(struct dsa_switch *ds, int port, u32 stringset,
			    uint8_t *data)
{
	if (stringset == ETH_SS_STATS)
		memcpy(data, esw_stats_strings, sizeof(esw_stats_strings));
}

static int esw_get_sset_count(struct dsa_switch *ds, int port, int sset)
{
	return (sset == ETH_SS_STATS) ? ESW_STAT_COUNT : 0;
}

static void esw_get_ethtool_stats(struct dsa_switch *ds, int port,
				  uint64_t *data)
{
	struct rt305x_esw *esw = ds->priv;
	u32 rx_reg, tx_reg;

	if (port >= RT305X_ESW_NUM_LANWAN) {
		memset(data, 0, ESW_STAT_COUNT * sizeof(u64));
		return;
	}

	/*
	 * PXPC and PXTPC are volatile; regmap_read() always hits hardware.
	 * On error, zero out the counters to avoid returning garbage.
	 */
	regmap_read(esw->regmap, RT305X_ESW_REG_PXPC(port), &rx_reg);

	data[ESW_STAT_RX_GOOD] =  rx_reg        & 0xffff;
	data[ESW_STAT_RX_BAD]  = (rx_reg >> 16) & 0xffff;

	if (ralink_soc == MT762X_SOC_MT7628AN &&
	    !regmap_read(esw->regmap, RT5350_ESW_REG_PXTPC(port), &tx_reg)) {
		data[ESW_STAT_TX_GOOD] =  tx_reg        & 0xffff;
		data[ESW_STAT_TX_BAD]  = (tx_reg >> 16) & 0xffff;
	} else {
		data[ESW_STAT_TX_GOOD] = 0;
		data[ESW_STAT_TX_BAD]  = 0;
	}
}

static const struct dsa_switch_ops esw_dsa_ops = {
	.get_tag_protocol	= esw_get_tag_protocol,
	.setup			= esw_setup,
	.teardown		= esw_teardown,

	.port_enable		= esw_port_enable,
	.port_disable		= esw_port_disable,

	.phylink_get_caps	= esw_phylink_get_caps,

	.port_vlan_filtering	= esw_port_vlan_filtering,
	.port_vlan_add		= esw_port_vlan_add,
	.port_vlan_del		= esw_port_vlan_del,

	//.port_stp_state_set	= esw_port_stp_state_set,

	.get_strings		= esw_get_strings,
	.get_sset_count		= esw_get_sset_count,
	.get_ethtool_stats	= esw_get_ethtool_stats,
};

static const struct regmap_config esw_regmap_config = {
	.name		= "mt7628-esw",
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= RT305X_ESW_REG_MAX,
	.cache_type	= REGCACHE_NONE,
};

static int esw_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	const __be32 *prop;
	struct rt305x_esw *esw;
	struct mii_bus *mdio;
	void __iomem *base_addr;
	int ret;

	esw = devm_kzalloc(&pdev->dev, sizeof(*esw), GFP_KERNEL);
	if (!esw)
		return -ENOMEM;

	esw->dev = &pdev->dev;

	esw->irq = platform_get_irq(pdev, 0);
	if (esw->irq < 0)
		return esw->irq;

	base_addr = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base_addr)) {
		dev_err(&pdev->dev, "cannot request I/O memory space\n");
		return -ENXIO;
	}

	esw->regmap = devm_regmap_init_mmio(&pdev->dev, base_addr,
					    &esw_regmap_config);
	if (IS_ERR(esw->regmap))
		return dev_err_probe(&pdev->dev, PTR_ERR(esw->regmap),
				     "regmap init failed\n");

	/* Optional DT property overrides. */
	prop = of_get_property(np, "mediatek,portmap", NULL);
	if (prop)
		esw->port_map = be32_to_cpu(*prop);

	prop = of_get_property(np, "mediatek,portdisable", NULL);
	if (prop)
		esw->port_disable = be32_to_cpu(*prop);

	prop = of_get_property(np, "ralink,fct2", NULL);
	if (prop)
		esw->reg_initval_fct2 = be32_to_cpu(*prop);

	prop = of_get_property(np, "ralink,fpa2", NULL);
	if (prop)
		esw->reg_initval_fpa2 = be32_to_cpu(*prop);

	prop = of_get_property(np, "mediatek,led_polarity", NULL);
	if (prop)
		esw->reg_led_polarity = be32_to_cpu(*prop);

	prop = of_get_property(np, "mediatek,led_source", NULL);
	if (prop)
		esw->reg_led_source = be32_to_cpu(*prop);

	esw->rst_ephy = devm_reset_control_get_optional_exclusive(&pdev->dev,
								  "ephy");
	if (IS_ERR(esw->rst_ephy))
		return dev_err_probe(&pdev->dev, PTR_ERR(esw->rst_ephy),
				     "failed to get EPHY reset\n");

	INIT_WORK(&esw->irq_work, esw_irq_work);

	/*
	 * Register an MDIO bus so phylib can address the five internal PHYs.
	 * DT may describe them under an 'mdio' child node in the usual way.
	 */
	mdio = devm_mdiobus_alloc(&pdev->dev);
	if (!mdio)
		return -ENOMEM;

	mdio->priv   = esw;
	mdio->parent = &pdev->dev;
	mdio->read   = esw_mdio_read;
	mdio->write  = esw_mdio_write;
	mdio->name   = "mt7628-esw-mdio";
	snprintf(mdio->id, MII_BUS_ID_SIZE, "%s", dev_name(&pdev->dev));

	ret = devm_of_mdiobus_register(&pdev->dev, mdio,
				       of_get_child_by_name(np, "mdio"));
	if (ret && ret != -ENODEV)
		return dev_err_probe(&pdev->dev, ret,
				     "MDIO bus registration failed\n");

	esw->ds.dev       = &pdev->dev;
	esw->ds.num_ports = RT305X_ESW_NUM_PORTS;
	esw->ds.ops       = &esw_dsa_ops;
	esw->ds.priv      = esw;

	platform_set_drvdata(pdev, esw);

	ret = dsa_register_switch(&esw->ds);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "DSA switch registration failed\n");

	dev_info(&pdev->dev, "RT305X ESW irq %d registered as DSA switch\n",
		 esw->irq);
	return 0;
}

static void esw_remove(struct platform_device *pdev)
{
	struct rt305x_esw *esw = platform_get_drvdata(pdev);

	if (!esw)
		return;

	dsa_unregister_switch(&esw->ds);
	regmap_write(esw->regmap, RT305X_ESW_REG_IMR, ~0u);
	cancel_work_sync(&esw->irq_work);
	platform_set_drvdata(pdev, NULL);
}

static const struct of_device_id ralink_esw_match[] = {
	{ .compatible = "mediatek,mt7628-esw" },
	{ .compatible = "ralink,rt3050-esw" },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, ralink_esw_match);

static struct platform_driver esw_driver = {
	.probe  = esw_probe,
	.remove = esw_remove,
	.driver = {
		.name           = "mt7628-esw",
		.of_match_table = ralink_esw_match,
	},
};
module_platform_driver(esw_driver);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Ondrej Jirman <megi@xff.cz>");
MODULE_DESCRIPTION("MT7628 embedded switch");
