// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple S8000/S8003 (iPhone SE, N69/N69u) HSIC Baseband & EHCI1 Transport Driver
 *
 * Owns the S8000 EHCI1 controller (0x20c400000), its USB_CTL block
 * (0x20c000010), the HSIC0 PHY (0x20c000050), and the Qualcomm MDM9625M
 * (baseband,n41) power, reset, 1.2V HSIC LDO, and HOST_READY/DEVICE_READY
 * handshake lines defined in the N69AP/N69uAP device trees.
 *
 * Assisted-by: LLM
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sysfs.h>
#include <linux/usb.h>
#include <linux/usb/ehci_def.h>
#include <linux/usb/hcd.h>
#include <linux/workqueue.h>

#include "ehci.h"

/* Parent usb-complex EHCI1 36-bit DMA remap register (0x20c90007c) */
#define USBX_EHCI1_REMAP		0x7c
#define USBX_REMAP_EN			BIT(8)
#define USBX_REMAP_UPPER		GENMASK(3, 0)
#define USBX_REMAP_TO_DRAM		(USBX_REMAP_EN | FIELD_PREP(USBX_REMAP_UPPER, 0x8))

/* EHCI1 USB_CTL registers (0x20c000010) */
#define USB_CTL_CLK			0x00
#define USB_CTL_CLK_GATE		BIT(1)
#define USB_CTL_CFG_INCR		0x04

/* Synopsys EHCI vendor HSIC port mask register */
#define EHCI_SYNOPSYS_INSNREG08		0xb0

/* HSIC PHY registers (0x20c000050) */
#define HSIC_PHY_CTRL			0x00
#define HSIC_PHY_STS			0x04
#define HSIC_PHY_CFG			0x08

/* N69AP/N69uAP ADT baseband/config timing values (milliseconds) */
#define BB_POWER_CYCLE_DELAY_MS		250
#define BB_RADIO_ON_PULSE_MS		500
#define BB_LDO_OFF_DELAY_MS		1000
#define BB_RESET_PULSE_MS		100
#define BB_PRE_RADIO_ON_SETTLE_MS	100

struct apple_hsic_bb {
	struct device *dev;
	struct usb_hcd *hcd;
	void __iomem *phy;
	void __iomem *ctl;
	void __iomem *ehci;
	void __iomem *complex;

	int ehci_irq;
	int device_ready_irq;
	int reset_det_irq;

	u32 port;
	u32 hsic_cfg;
	u32 cfg_incr;

	struct gpio_desc *bb_on;
	struct gpio_desc *bb_ldo;
	struct gpio_desc *pmu_exton;
	struct gpio_desc *bb_rst;
	struct gpio_desc *radio_on;
	struct gpio_desc *reset_det;
	struct gpio_desc *coredump;
	struct gpio_desc *backpower;
	struct gpio_desc *hsic_ready;
	struct gpio_desc *host_ready;
	struct gpio_desc *device_ready;
	struct gpio_desc *time_sync;

	struct mutex lock;
	struct work_struct boot_work;

	bool hcd_added;
	bool port_quiesced;
	bool stopping;
	u32 boot_count;
	u32 dev_ready_irqs;
	u32 reset_det_irqs;
	u16 last_vid;
	u16 last_pid;
	int last_status;
};

static struct hc_driver __read_mostly apple_hsic_bb_hc_driver;
static int (*orig_hub_control)(struct usb_hcd *hcd, u16 typeReq, u16 wValue,
			       u16 wIndex, char *buf, u16 wLength);

static inline struct apple_hsic_bb *hcd_to_bb(struct usb_hcd *hcd)
{
	return (struct apple_hsic_bb *)hcd_to_ehci(hcd)->priv;
}

static void apple_hsic_bb_iounmap(void *addr)
{
	iounmap((void __iomem *)addr);
}

static void apple_hsic_bb_put_hcd(void *data)
{
	usb_put_hcd(data);
}

static void apple_hsic_bb_ensure_remap(struct apple_hsic_bb *bb)
{
	if (!bb->complex)
		return;
	if (readl(bb->complex + USBX_EHCI1_REMAP) != USBX_REMAP_TO_DRAM)
		writel(USBX_REMAP_TO_DRAM, bb->complex + USBX_EHCI1_REMAP);
}

static void apple_hsic_bb_ctl_enable(struct apple_hsic_bb *bb)
{
	/* AppleS5L8960XUSBEHCI::enableUSBControlClocks + cfg-incr */
	writel(readl(bb->ctl + USB_CTL_CLK) & ~USB_CTL_CLK_GATE,
	       bb->ctl + USB_CTL_CLK);
	writel(bb->cfg_incr & 0xe00f, bb->ctl + USB_CTL_CFG_INCR);
}

static void apple_hsic_bb_phy_power_on(struct apple_hsic_bb *bb)
{
	apple_hsic_bb_ctl_enable(bb);

	/* AppleS5L8960XUSBHSICPort power-up sequence */
	writel(readl(bb->phy + HSIC_PHY_CTRL) | 0x3, bb->phy + HSIC_PHY_CTRL);
	if (bb->hsic_cfg)
		writel(bb->hsic_cfg, bb->phy + HSIC_PHY_CFG);
	writel(readl(bb->phy + HSIC_PHY_CTRL) & ~0x26U, bb->phy + HSIC_PHY_CTRL);
	udelay(20);
	writel(readl(bb->phy + HSIC_PHY_CTRL) & ~0x1U, bb->phy + HSIC_PHY_CTRL);
	udelay(1000);
}

static void apple_hsic_bb_phy_power_off(struct apple_hsic_bb *bb)
{
	writel(readl(bb->phy + HSIC_PHY_CTRL) | 0x7, bb->phy + HSIC_PHY_CTRL);
	writel(readl(bb->ctl + USB_CTL_CLK) | USB_CTL_CLK_GATE,
	       bb->ctl + USB_CTL_CLK);
}

static int apple_hsic_bb_ehci_reset(struct usb_hcd *hcd)
{
	struct apple_hsic_bb *bb = hcd_to_bb(hcd);
	struct ehci_hcd *ehci = hcd_to_ehci(hcd);
	int ret;

	apple_hsic_bb_ensure_remap(bb);
	apple_hsic_bb_ctl_enable(bb);

	ehci->caps = hcd->regs;
	ret = ehci_setup(hcd);
	if (ret)
		return ret;

	/*
	 * AppleSynopsysUSBEHCI::powerUpHardware writes _hsicPortMask to +0xb0
	 * (Synopsys INSNREG08). Re-apply after ehci_setup()'s CMD_RESET so root
	 * port 1 stays routed to the HSIC0 PHY, without glitching STROBE if active.
	 */
	writel(BIT(bb->port - 1), bb->ehci + EHCI_SYNOPSYS_INSNREG08);
	if ((readl(bb->phy + HSIC_PHY_CTRL) & 0x7) != 0 ||
	    (bb->hsic_cfg && readl(bb->phy + HSIC_PHY_CFG) != bb->hsic_cfg))
		apple_hsic_bb_phy_power_on(bb);

	return 0;
}

static int apple_hsic_bb_hub_control(struct usb_hcd *hcd, u16 typeReq,
				     u16 wValue, u16 wIndex, char *buf,
				     u16 wLength)
{
	struct apple_hsic_bb *bb = hcd_to_bb(hcd);
	struct ehci_hcd *ehci = hcd_to_ehci(hcd);
	unsigned int port = wIndex & 0xff;
	unsigned int n_ports = HCS_N_PORTS(ehci_readl(ehci, &ehci->caps->hcs_params));
	u32 __iomem *status_reg;
	unsigned long flags;
	u32 temp;
	int ret;

	if ((typeReq == GetPortStatus || typeReq == SetPortFeature ||
	     typeReq == ClearPortFeature) && port != bb->port) {
		if (port < 1 || port > n_ports)
			return -EPIPE;
		if (typeReq == GetPortStatus) {
			if (wLength < 4)
				return -EINVAL;
			memset(buf, 0, 4);
		}
		return 0;
	}

	if (port == bb->port && typeReq == GetPortStatus &&
	    READ_ONCE(bb->port_quiesced)) {
		if (wLength < 4)
			return -EINVAL;
		memset(buf, 0, 4);
		return 0;
	}

	if (port != bb->port)
		return orig_hub_control(hcd, typeReq, wValue, wIndex, buf, wLength);

	status_reg = &ehci->regs->port_status[port - 1];

	/*
	 * S8000 EHCI1 reports N_CC=1 in HCSPARAMS even though no OHCI
	 * companion exists for the HSIC port, and HSIC idle/connect states can
	 * look like K-state (PORT_USB11). Never allow PORT_OWNER handoff.
	 */
	if (typeReq == SetPortFeature && wValue == USB_PORT_FEAT_RESET) {
		spin_lock_irqsave(&ehci->lock, flags);
		temp = ehci_readl(ehci, status_reg);
		if (temp & PORT_OWNER) {
			temp = (temp & ~PORT_RWC_BITS) & ~PORT_OWNER;
			ehci_writel(ehci, temp, status_reg);
		}
		if (!(temp & (PORT_SUSPEND | PORT_RESUME)) &&
		    (temp & (PORT_PE | PORT_CONNECT)) == PORT_CONNECT &&
		    PORT_USB11(temp)) {
			temp &= ~(PORT_RWC_BITS | PORT_PE | PORT_OWNER);
			temp |= PORT_RESET;
			ehci->reset_done[port - 1] = jiffies + msecs_to_jiffies(50);
			ehci_writel(ehci, temp, status_reg);
			spin_unlock_irqrestore(&ehci->lock, flags);
			return 0;
		}
		spin_unlock_irqrestore(&ehci->lock, flags);
	}

	ret = orig_hub_control(hcd, typeReq, wValue, wIndex, buf, wLength);

	spin_lock_irqsave(&ehci->lock, flags);
	temp = ehci_readl(ehci, status_reg);
	if (temp & PORT_OWNER)
		ehci_writel(ehci, (temp & ~PORT_RWC_BITS) & ~PORT_OWNER, status_reg);
	spin_unlock_irqrestore(&ehci->lock, flags);

	return ret;
}

struct find_modem_ctx {
	struct usb_bus *bus;
	u32 port;
	u16 vid;
	u16 pid;
	bool found;
};

static int find_modem_cb(struct usb_device *udev, void *data)
{
	struct find_modem_ctx *ctx = data;

	if (udev->bus != ctx->bus || !udev->parent ||
	    udev->parent != ctx->bus->root_hub || udev->portnum != ctx->port)
		return 0;
	if (udev->state < USB_STATE_ADDRESS)
		return 0;

	ctx->vid = le16_to_cpu(udev->descriptor.idVendor);
	ctx->pid = le16_to_cpu(udev->descriptor.idProduct);
	ctx->found = true;
	return 1;
}

static bool apple_hsic_bb_check_usb(struct apple_hsic_bb *bb)
{
	struct find_modem_ctx ctx = {
		.bus = &bb->hcd->self,
		.port = bb->port,
	};

	if (!bb->hcd_added)
		return false;

	usb_for_each_dev(&ctx, find_modem_cb);
	if (ctx.found) {
		bb->last_vid = ctx.vid;
		bb->last_pid = ctx.pid;
	}
	return ctx.found;
}

static irqreturn_t apple_hsic_bb_dev_ready_isr(int irq, void *data)
{
	struct apple_hsic_bb *bb = data;

	bb->dev_ready_irqs++;
	if (bb->hcd_added && !READ_ONCE(bb->port_quiesced))
		usb_hcd_poll_rh_status(bb->hcd);
	return IRQ_HANDLED;
}

static irqreturn_t apple_hsic_bb_reset_det_isr(int irq, void *data)
{
	struct apple_hsic_bb *bb = data;

	bb->reset_det_irqs++;
	return IRQ_HANDLED;
}

/*
 * Execute AppleBasebandN61::powerCycleModemGated + radioOnGated +
 * radioUsbOnGated + AppleUSBHSICPort::setHostReady. Caller holds bb->lock.
 */
static int apple_hsic_bb_bringup_locked(struct apple_hsic_bb *bb)
{
	struct ehci_hcd *ehci = hcd_to_ehci(bb->hcd);
	int i, exton = -1, rstdet = -1, devrdy = 0;

	if (bb->stopping)
		return -ESHUTDOWN;

	WRITE_ONCE(bb->port_quiesced, true);
	bb->boot_count++;
	bb->last_vid = 0;
	bb->last_pid = 0;

	dev_info(bb->dev,
		 "boot #%u: initial pmu_exton=%d reset_det=%d device_ready=%d coredump=%d\n",
		 bb->boot_count,
		 bb->pmu_exton ? gpiod_get_value_cansleep(bb->pmu_exton) : -1,
		 gpiod_get_value_cansleep(bb->reset_det),
		 gpiod_get_value_cansleep(bb->device_ready),
		 gpiod_get_value_cansleep(bb->coredump));

	/* 1. Quiesce HSIC ready signals and discharge 1.2V HSIC LDO if on */
	gpiod_set_value_cansleep(bb->host_ready, 0);
	gpiod_set_value_cansleep(bb->hsic_ready, 0);
	if (gpiod_get_value_cansleep(bb->bb_ldo) > 0) {
		gpiod_set_value_cansleep(bb->bb_ldo, 0);
		msleep(BB_LDO_OFF_DELAY_MS);
	}

	/* 2. Quiesce backpowering pin (UART3 RTS) and ensure reset low */
	if (bb->backpower)
		gpiod_set_value_cansleep(bb->backpower, 0);
	gpiod_set_value_cansleep(bb->bb_rst, 0);
	msleep(10);

	/* 3. AppleBasebandN61::powerCycleModemGated (250 ms) */
	gpiod_set_value_cansleep(bb->radio_on, 1);
	gpiod_set_value_cansleep(bb->bb_on, 0);
	msleep(BB_POWER_CYCLE_DELAY_MS);
	gpiod_set_value_cansleep(bb->bb_on, 1);
	gpiod_set_value_cansleep(bb->radio_on, 0);
	msleep(BB_PRE_RADIO_ON_SETTLE_MS);

	/* 4. AppleBasebandPlatform::radioOnGated (500 ms high pulse) */
	gpiod_set_value_cansleep(bb->radio_on, 1);
	msleep(BB_RADIO_ON_PULSE_MS);
	gpiod_set_value_cansleep(bb->radio_on, 0);

	msleep(200);
	for (i = 0; i < 25; i++) {
		exton = bb->pmu_exton ? gpiod_get_value_cansleep(bb->pmu_exton) : -1;
		rstdet = gpiod_get_value_cansleep(bb->reset_det);
		if (rstdet == 0)
			break;
		msleep(20);
	}
	dev_info(bb->dev,
		 "after radio_on (%d ms): pmu_exton=%d reset_det=%d coredump=%d\n",
		 200 + i * 20, exton, rstdet, gpiod_get_value_cansleep(bb->coredump));

	/* 5. Power 1.2V HSIC LDO (radioUsbOn) */
	gpiod_set_value_cansleep(bb->bb_ldo, 1);
	msleep(30);

	/* 6. Bring up USB complex remap, EHCI1 HSIC port mux, and HSIC0 PHY */
	apple_hsic_bb_ensure_remap(bb);
	writel(BIT(bb->port - 1), bb->ehci + EHCI_SYNOPSYS_INSNREG08);
	apple_hsic_bb_phy_power_on(bb);

	/* 7. Assert hsic_ready & host_ready and wait for DEVICE_READY before HCD */
	gpiod_set_value_cansleep(bb->hsic_ready, 1);
	msleep(10);
	gpiod_set_value_cansleep(bb->host_ready, 1);

	for (i = 0; i < 100; i++) {
		devrdy = gpiod_get_value_cansleep(bb->device_ready);
		if (devrdy == 1)
			break;
		msleep(5);
	}

	WRITE_ONCE(bb->port_quiesced, false);

	/* 8. Register EHCI1 HCD (or clear PORT_OWNER & re-poll root hub) */
	if (!bb->hcd_added) {
		int ret = usb_add_hcd(bb->hcd, bb->ehci_irq, IRQF_SHARED);

		if (ret) {
			dev_err(bb->dev, "usb_add_hcd failed: %d\n", ret);
			bb->last_status = ret;
			return ret;
		}
		bb->hcd_added = true;
		device_wakeup_enable(bb->hcd->self.controller);
		usb_disable_autosuspend(bb->hcd->self.root_hub);
	} else {
		u32 __iomem *status_reg = &ehci->regs->port_status[bb->port - 1];
		unsigned long flags;
		u32 temp;

		spin_lock_irqsave(&ehci->lock, flags);
		temp = ehci_readl(ehci, status_reg);
		if (temp & PORT_OWNER)
			ehci_writel(ehci, (temp & ~PORT_RWC_BITS) & ~PORT_OWNER,
				    status_reg);
		spin_unlock_irqrestore(&ehci->lock, flags);
		usb_hcd_poll_rh_status(bb->hcd);
	}

	for (i = 0; i < 40; i++) {
		devrdy = gpiod_get_value_cansleep(bb->device_ready);
		if (apple_hsic_bb_check_usb(bb))
			break;
		msleep(50);
	}

	/*
	 * If PBL pulsed DEVICE_READY while HCD was initializing, toggle
	 * HOST_READY once while EHCI1 port 1 is powered with PORT_OWNER=0.
	 */
	if (!bb->last_vid) {
		gpiod_set_value_cansleep(bb->host_ready, 0);
		msleep(25);
		gpiod_set_value_cansleep(bb->host_ready, 1);
		usb_hcd_poll_rh_status(bb->hcd);

		for (i = 0; i < 50; i++) {
			devrdy = gpiod_get_value_cansleep(bb->device_ready);
			if (apple_hsic_bb_check_usb(bb))
				break;
			msleep(50);
		}
	}

	dev_info(bb->dev,
		 "HSIC status: device_ready=%d (irqs=%u) portsc1=%#010x usbsts=%#010x insn08=%#x phy=%#x/%#x/%#x usb=%04x:%04x\n",
		 devrdy, bb->dev_ready_irqs,
		 readl(bb->ehci + 0x54 + (bb->port - 1) * 4),
		 ehci_readl(ehci, &ehci->regs->status),
		 readl(bb->ehci + EHCI_SYNOPSYS_INSNREG08),
		 readl(bb->phy + HSIC_PHY_CTRL),
		 readl(bb->phy + HSIC_PHY_STS),
		 readl(bb->phy + HSIC_PHY_CFG),
		 bb->last_vid, bb->last_pid);

	bb->last_status = bb->last_vid ? 0 : -ETIMEDOUT;
	return bb->last_status;
}

static void apple_hsic_bb_boot_work(struct work_struct *work)
{
	struct apple_hsic_bb *bb = container_of(work, struct apple_hsic_bb, boot_work);

	mutex_lock(&bb->lock);
	apple_hsic_bb_bringup_locked(bb);
	mutex_unlock(&bb->lock);
}

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct usb_hcd *hcd = dev_get_drvdata(dev);
	struct apple_hsic_bb *bb = hcd_to_bb(hcd);
	struct ehci_hcd *ehci = hcd_to_ehci(hcd);
	int len;

	mutex_lock(&bb->lock);
	apple_hsic_bb_check_usb(bb);
	len = sysfs_emit(buf,
			 "boot_count=%u\n"
			 "last_status=%d\n"
			 "usb_device=%04x:%04x\n"
			 "bb_on=%d\n"
			 "bb_ldo=%d\n"
			 "pmu_exton=%d\n"
			 "bb_rst=%d\n"
			 "radio_on=%d\n"
			 "reset_det=%d\n"
			 "coredump=%d\n"
			 "hsic_ready=%d\n"
			 "host_ready=%d\n"
			 "device_ready=%d\n"
			 "dev_ready_irqs=%u\n"
			 "reset_det_irqs=%u\n"
			 "remap_7c=%#010x\n"
			 "usb_ctl=%#010x,%#010x\n"
			 "ehci_insn08=%#010x\n"
			 "ehci_portsc1=%#010x\n"
			 "ehci_usbsts=%#010x\n"
			 "hsic_phy=%#010x,%#010x,%#010x\n",
			 bb->boot_count,
			 bb->last_status,
			 bb->last_vid, bb->last_pid,
			 gpiod_get_value_cansleep(bb->bb_on),
			 gpiod_get_value_cansleep(bb->bb_ldo),
			 bb->pmu_exton ? gpiod_get_value_cansleep(bb->pmu_exton) : -1,
			 gpiod_get_value_cansleep(bb->bb_rst),
			 gpiod_get_value_cansleep(bb->radio_on),
			 gpiod_get_value_cansleep(bb->reset_det),
			 gpiod_get_value_cansleep(bb->coredump),
			 gpiod_get_value_cansleep(bb->hsic_ready),
			 gpiod_get_value_cansleep(bb->host_ready),
			 gpiod_get_value_cansleep(bb->device_ready),
			 bb->dev_ready_irqs,
			 bb->reset_det_irqs,
			 bb->complex ? readl(bb->complex + USBX_EHCI1_REMAP) : 0,
			 readl(bb->ctl + USB_CTL_CLK),
			 readl(bb->ctl + USB_CTL_CFG_INCR),
			 readl(bb->ehci + EHCI_SYNOPSYS_INSNREG08),
			 readl(bb->ehci + 0x54 + (bb->port - 1) * 4),
			 bb->hcd_added ? ehci_readl(ehci, &ehci->regs->status) : 0,
			 readl(bb->phy + HSIC_PHY_CTRL),
			 readl(bb->phy + HSIC_PHY_STS),
			 readl(bb->phy + HSIC_PHY_CFG));
	mutex_unlock(&bb->lock);

	return len;
}
static DEVICE_ATTR_RO(status);

static ssize_t control_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct usb_hcd *hcd = dev_get_drvdata(dev);
	struct apple_hsic_bb *bb = hcd_to_bb(hcd);
	int ret = 0;

	mutex_lock(&bb->lock);
	if (sysfs_streq(buf, "powercycle")) {
		ret = apple_hsic_bb_bringup_locked(bb);
	} else if (sysfs_streq(buf, "reset")) {
		gpiod_set_value_cansleep(bb->host_ready, 0);
		msleep(20);
		gpiod_set_value_cansleep(bb->bb_rst, 1);
		msleep(BB_RESET_PULSE_MS);
		gpiod_set_value_cansleep(bb->bb_rst, 0);
		msleep(50);
		apple_hsic_bb_phy_power_on(bb);
		gpiod_set_value_cansleep(bb->host_ready, 1);
	} else if (sysfs_streq(buf, "host_ready_cycle")) {
		gpiod_set_value_cansleep(bb->host_ready, 0);
		msleep(20);
		apple_hsic_bb_phy_power_on(bb);
		gpiod_set_value_cansleep(bb->host_ready, 1);
	} else if (sysfs_streq(buf, "timesync")) {
		if (bb->time_sync) {
			gpiod_set_value_cansleep(bb->time_sync, 1);
			usleep_range(1000, 1500);
			gpiod_set_value_cansleep(bb->time_sync, 0);
		}
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&bb->lock);

	return ret < 0 ? ret : count;
}
static DEVICE_ATTR_WO(control);

static struct attribute *apple_hsic_bb_attrs[] = {
	&dev_attr_status.attr,
	&dev_attr_control.attr,
	NULL,
};
ATTRIBUTE_GROUPS(apple_hsic_bb);

static int apple_hsic_bb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *parent_np;
	struct resource *ehci_res;
	struct usb_hcd *hcd;
	struct apple_hsic_bb *bb;
	int irq, ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	hcd = usb_create_hcd(&apple_hsic_bb_hc_driver, dev, dev_name(dev));
	if (!hcd)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, apple_hsic_bb_put_hcd, hcd);
	if (ret)
		return ret;

	bb = hcd_to_bb(hcd);
	bb->dev = dev;
	bb->hcd = hcd;
	bb->ehci_irq = irq;
	bb->last_status = -EAGAIN;
	mutex_init(&bb->lock);
	INIT_WORK(&bb->boot_work, apple_hsic_bb_boot_work);

	if (of_property_read_u32(dev->of_node, "apple,ehci-port", &bb->port))
		bb->port = 1;
	if (of_property_read_u32(dev->of_node, "apple,hsic-cfg", &bb->hsic_cfg))
		bb->hsic_cfg = 0x1f7;
	if (of_property_read_u32(dev->of_node, "apple,cfg-incr", &bb->cfg_incr))
		bb->cfg_incr = 0xf;

	bb->phy = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(bb->phy))
		return PTR_ERR(bb->phy);

	bb->ctl = devm_platform_ioremap_resource_byname(pdev, "ctl");
	if (IS_ERR(bb->ctl))
		return PTR_ERR(bb->ctl);

	bb->ehci = devm_platform_get_and_ioremap_resource(pdev, 2, &ehci_res);
	if (IS_ERR(bb->ehci))
		return PTR_ERR(bb->ehci);

	hcd->regs = bb->ehci;
	hcd->rsrc_start = ehci_res->start;
	hcd->rsrc_len = resource_size(ehci_res);

	parent_np = of_get_parent(dev->of_node);
	if (parent_np && of_device_is_compatible(parent_np, "apple,s5l8960x-usb-complex")) {
		bb->complex = of_iomap(parent_np, 0);
		if (bb->complex) {
			ret = devm_add_action_or_reset(dev, apple_hsic_bb_iounmap,
						       (void __force *)bb->complex);
			if (ret) {
				of_node_put(parent_np);
				return ret;
			}
		}
	}
	of_node_put(parent_np);

	bb->bb_on = devm_gpiod_get(dev, "bb-on", GPIOD_ASIS);
	if (IS_ERR(bb->bb_on))
		return dev_err_probe(dev, PTR_ERR(bb->bb_on), "bb-on GPIO\n");
	ret = gpiod_get_direction(bb->bb_on);
	if (ret < 0)
		return dev_err_probe(dev, ret, "bb-on GPIO direction\n");
	if (ret != GPIO_LINE_DIRECTION_OUT)
		return dev_err_probe(dev, -EPROTO, "bb-on GPIO is not an output\n");

	bb->bb_ldo = devm_gpiod_get(dev, "bb-ldo", GPIOD_ASIS);
	if (IS_ERR(bb->bb_ldo))
		return dev_err_probe(dev, PTR_ERR(bb->bb_ldo), "bb-ldo GPIO\n");
	ret = gpiod_get_direction(bb->bb_ldo);
	if (ret < 0)
		return dev_err_probe(dev, ret, "bb-ldo GPIO direction\n");
	if (ret != GPIO_LINE_DIRECTION_OUT)
		return dev_err_probe(dev, -EPROTO, "bb-ldo GPIO is not an output\n");

	bb->pmu_exton = devm_gpiod_get_optional(dev, "pmu-exton", GPIOD_IN);
	if (IS_ERR(bb->pmu_exton)) {
		dev_warn(dev, "pmu-exton GPIO unavailable (%ld); continuing\n",
			 PTR_ERR(bb->pmu_exton));
		bb->pmu_exton = NULL;
	}

	bb->bb_rst = devm_gpiod_get(dev, "bb-rst", GPIOD_OUT_LOW);
	if (IS_ERR(bb->bb_rst))
		return dev_err_probe(dev, PTR_ERR(bb->bb_rst), "bb-rst GPIO\n");

	bb->radio_on = devm_gpiod_get(dev, "radio-on", GPIOD_OUT_LOW);
	if (IS_ERR(bb->radio_on))
		return dev_err_probe(dev, PTR_ERR(bb->radio_on), "radio-on GPIO\n");

	bb->reset_det = devm_gpiod_get(dev, "reset-det", GPIOD_IN);
	if (IS_ERR(bb->reset_det))
		return dev_err_probe(dev, PTR_ERR(bb->reset_det), "reset-det GPIO\n");

	bb->coredump = devm_gpiod_get(dev, "coredump", GPIOD_IN);
	if (IS_ERR(bb->coredump))
		return dev_err_probe(dev, PTR_ERR(bb->coredump), "coredump GPIO\n");

	bb->backpower = devm_gpiod_get_optional(dev, "backpower", GPIOD_OUT_LOW);
	if (IS_ERR(bb->backpower))
		return dev_err_probe(dev, PTR_ERR(bb->backpower), "backpower GPIO\n");

	bb->hsic_ready = devm_gpiod_get(dev, "hsic-ready", GPIOD_OUT_LOW);
	if (IS_ERR(bb->hsic_ready))
		return dev_err_probe(dev, PTR_ERR(bb->hsic_ready), "hsic-ready GPIO\n");

	bb->host_ready = devm_gpiod_get(dev, "host-ready", GPIOD_OUT_LOW);
	if (IS_ERR(bb->host_ready))
		return dev_err_probe(dev, PTR_ERR(bb->host_ready), "host-ready GPIO\n");

	bb->device_ready = devm_gpiod_get(dev, "device-ready", GPIOD_IN);
	if (IS_ERR(bb->device_ready))
		return dev_err_probe(dev, PTR_ERR(bb->device_ready), "device-ready GPIO\n");

	bb->time_sync = devm_gpiod_get_optional(dev, "time-sync", GPIOD_OUT_LOW);
	if (IS_ERR(bb->time_sync))
		return dev_err_probe(dev, PTR_ERR(bb->time_sync), "time-sync GPIO\n");

	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0) {
		pm_runtime_disable(dev);
		return ret;
	}

	bb->device_ready_irq = gpiod_to_irq(bb->device_ready);
	if (bb->device_ready_irq > 0) {
		ret = devm_request_threaded_irq(dev, bb->device_ready_irq, NULL,
						apple_hsic_bb_dev_ready_isr,
						IRQF_TRIGGER_RISING | IRQF_ONESHOT,
						"hsic-device-ready", bb);
		if (ret)
			dev_warn(dev, "device-ready IRQ request failed: %d\n", ret);
	}

	bb->reset_det_irq = gpiod_to_irq(bb->reset_det);
	if (bb->reset_det_irq > 0) {
		ret = devm_request_threaded_irq(dev, bb->reset_det_irq, NULL,
						apple_hsic_bb_reset_det_isr,
						IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT,
						"bb-reset-det", bb);
		if (ret)
			dev_warn(dev, "reset-det IRQ request failed: %d\n", ret);
	}

	schedule_work(&bb->boot_work);
	return 0;
}

static void apple_hsic_bb_teardown(struct platform_device *pdev)
{
	struct usb_hcd *hcd = platform_get_drvdata(pdev);
	struct apple_hsic_bb *bb;

	if (!hcd)
		return;
	bb = hcd_to_bb(hcd);

	mutex_lock(&bb->lock);
	bb->stopping = true;
	mutex_unlock(&bb->lock);

	cancel_work_sync(&bb->boot_work);

	mutex_lock(&bb->lock);
	if (bb->hcd_added) {
		usb_remove_hcd(hcd);
		bb->hcd_added = false;
	}
	gpiod_set_value_cansleep(bb->host_ready, 0);
	gpiod_set_value_cansleep(bb->hsic_ready, 0);
	gpiod_set_value_cansleep(bb->bb_ldo, 0);
	apple_hsic_bb_phy_power_off(bb);
	mutex_unlock(&bb->lock);
}

static void apple_hsic_bb_remove(struct platform_device *pdev)
{
	apple_hsic_bb_teardown(pdev);
	pm_runtime_put_sync(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
}

static void apple_hsic_bb_shutdown(struct platform_device *pdev)
{
	apple_hsic_bb_teardown(pdev);
}

static const struct ehci_driver_overrides apple_hsic_bb_overrides __initconst = {
	.reset = apple_hsic_bb_ehci_reset,
	.extra_priv_size = sizeof(struct apple_hsic_bb),
};

static const struct of_device_id apple_hsic_bb_of_match[] = {
	{ .compatible = "apple,n69-hsic-baseband" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_hsic_bb_of_match);

static struct platform_driver apple_hsic_bb_driver = {
	.probe = apple_hsic_bb_probe,
	.remove = apple_hsic_bb_remove,
	.shutdown = apple_hsic_bb_shutdown,
	.driver = {
		.name = "apple-hsic-baseband",
		.of_match_table = apple_hsic_bb_of_match,
		.dev_groups = apple_hsic_bb_groups,
	},
};

static int __init apple_hsic_bb_init(void)
{
	if (usb_disabled())
		return -ENODEV;

	ehci_init_driver(&apple_hsic_bb_hc_driver, &apple_hsic_bb_overrides);
	orig_hub_control = apple_hsic_bb_hc_driver.hub_control;
	apple_hsic_bb_hc_driver.hub_control = apple_hsic_bb_hub_control;
	apple_hsic_bb_hc_driver.relinquish_port = NULL;
	apple_hsic_bb_hc_driver.port_handed_over = NULL;

	return platform_driver_register(&apple_hsic_bb_driver);
}
module_init(apple_hsic_bb_init);

static void __exit apple_hsic_bb_exit(void)
{
	platform_driver_unregister(&apple_hsic_bb_driver);
}
module_exit(apple_hsic_bb_exit);

MODULE_DESCRIPTION("Apple S8000/S8003 (N69/N69u) HSIC Baseband & EHCI1 Driver");
MODULE_LICENSE("GPL");
