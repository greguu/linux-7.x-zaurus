// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sharp SL-C7xx Series PCMCIA routines
 *
 * Copyright (c) 2004-2005 Richard Purdie
 *
 * Each socket is one platform device described in the device tree:
 *   socket 0 = SCOOP #1 (0x10800000), card detect irq on gpio 94,
 *              card irq on gpio 105
 *   socket 1 = SCOOP #2 (0x08800040), no card detect irq (polled),
 *              card irq on gpio 106
 * On the SL-C3x00 the CF card sits in socket 1. The socket number selects the
 * SMEMC windows and timing registers. It comes from "sharp,socket-nr".
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>

#include <asm/mach-types.h>
#include <asm/irq.h>
#include <asm/hardware/scoop.h>

#include "soc_common.h"
#include "pxa2xx_base.h"

struct sharpsl_pcmcia_priv {
	struct device *scoop_dev;
	unsigned long scoop_base;
	unsigned short keep_vs;
	unsigned short keep_rd;
	int nr;
	int cd_gpio;
	int cf_irq_gpio;
	struct gpio_desc *cf_power_gpio;
	bool dle_armed;
};

#define NO_KEEP_VS 0x0001

/*
 * SCOOP1 PA16 (CF_POWER) is the card rail master enable, shared by socket 0
 * and the SD slot. The SCOOP GPIO chip is registered at sharp,gpio-base
 * (192 on spitz) and PA11 is offset 0, so PA16 is gpio 192 + 5. Socket 1
 * never touches it.
 */
#define SPITZ_GPIO_CF_POWER 197

static void sharpsl_pcmcia_socket_state(struct soc_pcmcia_socket *skt,
				    struct pcmcia_state *state)
{
	unsigned short cpr, csr;
	struct sharpsl_pcmcia_priv *priv = dev_get_drvdata(skt->socket.dev.parent);
	struct device *scoop = priv->scoop_dev;

	/*
	 * The core calls socket_state() before socket_init(), which arms the
	 * detect latch. Report "empty" until then, so that the first poll
	 * after arming sees the 0->1 edge and raises the insert event.
	 */
	if (!priv->dle_armed) {
		state->detect = 0;
		return;
	}

	cpr = read_scoop_reg(scoop, SCOOP_CPR);

	write_scoop_reg(scoop, SCOOP_IRM, 0x00FF);
	write_scoop_reg(scoop, SCOOP_ISR, 0x0000);
	write_scoop_reg(scoop, SCOOP_IRM, 0x0000);
	csr = read_scoop_reg(scoop, SCOOP_CSR);

	/* Card presence is OSCAR's SCOOP_CSR bit 2 latch: present when clear */
	if (csr & 0x0004) {
		/* card eject */
		write_scoop_reg(scoop, SCOOP_CDR, 0x0000);
		priv->keep_vs = NO_KEEP_VS;
	} else if (!(priv->keep_vs & NO_KEEP_VS)) {
		/* keep vs1,vs2 */
		write_scoop_reg(scoop, SCOOP_CDR, 0x0000);
		csr |= priv->keep_vs;
	} else if (cpr & 0x0003) {
		/* power on */
		write_scoop_reg(scoop, SCOOP_CDR, 0x0000);
		priv->keep_vs = (csr & 0x00C0);
	} else {
		/* card detect: CDR is 0x0000 on socket 1, 0x0002 on socket 0 */
		write_scoop_reg(scoop, SCOOP_CDR, priv->nr == 1 ? 0x0000 : 0x0002);
	}

	state->detect = (csr & 0x0004) ? 0 : 1;
	state->ready  = (csr & 0x0002) ? 1 : 0;
	state->bvd1   = (csr & 0x0010) ? 1 : 0;
	state->bvd2   = (csr & 0x0020) ? 1 : 0;
	state->wrprot = (csr & 0x0008) ? 1 : 0;
	state->vs_3v  = (csr & 0x0040) ? 0 : 1;
	state->vs_Xv  = (csr & 0x0080) ? 0 : 1;

	if ((cpr & 0x0080) && ((cpr & 0x8040) != 0x8040))
		dev_err(&skt->socket.dev,
			"sharpsl_pcmcia: CPR=%04X, Low voltage!\n", cpr);
}

static int sharpsl_pcmcia_hw_init(struct soc_pcmcia_socket *skt)
{
	struct sharpsl_pcmcia_priv *priv = dev_get_drvdata(skt->socket.dev.parent);
	struct gpio_desc *desc;
	int ret, irq;

	/* Socket 1 has no card detect interrupt and is detected by polling */
	if (priv->cd_gpio >= 0) {
		skt->stat[SOC_STAT_CD].gpio = priv->cd_gpio;
		skt->stat[SOC_STAT_CD].name = "pcmcia0-cd";
	}

	/* Card INTx for I/O cards */
	ret = devm_gpio_request_one(skt->socket.dev.parent, priv->cf_irq_gpio,
				    GPIOF_IN, "pcmcia-irq");
	if (!ret) {
		desc = gpio_to_desc(priv->cf_irq_gpio);
		irq = gpiod_to_irq(desc);
		if (irq > 0)
			skt->socket.pci_irq = irq;
	}
	return 0;
}

static void sharpsl_pcmcia_socket_init(struct soc_pcmcia_socket *skt)
{
	struct sharpsl_pcmcia_priv *priv = dev_get_drvdata(skt->socket.dev.parent);
	struct device *scoop = priv->scoop_dev;

	reset_scoop(scoop);
	if (priv->nr == 0) {
		/* Power the card rail so it is up when the detect latch arms */
		if (priv->cf_power_gpio) {
			gpiod_set_value(priv->cf_power_gpio, 1);
			mdelay(5);
		}
	} else {
		write_scoop_reg(scoop, SCOOP_CPR, 0x0000);
	}
	priv->keep_vs = NO_KEEP_VS;
	priv->keep_rd = 0;

	/* Enable the interrupt and arm the detect latch */
	write_scoop_reg(scoop, SCOOP_IMR, 0x00C0);
	write_scoop_reg(scoop, SCOOP_MCR, 0x0101);
	priv->dle_armed = true;

	/* SD_3V lives on socket 0's CPR and must be up before the first CMD0 */
	if (priv->nr == 0)
		write_scoop_reg(scoop, SCOOP_CPR,
			(unsigned short)read_scoop_reg(scoop, SCOOP_CPR) |
			SCOOP_CPR_SD_3V);

	mdelay(50);
}

static void sharpsl_pcmcia_socket_suspend(struct soc_pcmcia_socket *skt)
{
	struct sharpsl_pcmcia_priv *priv = dev_get_drvdata(skt->socket.dev.parent);
	struct device *scoop = priv->scoop_dev;

	reset_scoop(scoop);
	if (priv->nr == 1)
		write_scoop_reg(scoop, SCOOP_CPR, 0x0000);
	priv->dle_armed = false;
	priv->keep_vs = NO_KEEP_VS;
	priv->keep_rd = 0;
}

static int sharpsl_pcmcia_configure_socket(struct soc_pcmcia_socket *skt,
				       const socket_state_t *state)
{
	struct sharpsl_pcmcia_priv *priv = dev_get_drvdata(skt->socket.dev.parent);
	struct device *scoop = priv->scoop_dev;
	unsigned long flags;
	unsigned short cpr, ncpr, ccr, nccr, mcr, nmcr, imr, nimr;

	switch (state->Vcc) {
	case 0:
	case 33:
	case 50:
		break;
	default:
		dev_err(&skt->socket.dev, "bad Vcc %u\n", state->Vcc);
		return -1;
	}

	if ((state->Vpp != state->Vcc) && (state->Vpp != 0)) {
		dev_err(&skt->socket.dev, "CF slot cannot support Vpp %u\n",
			state->Vpp);
		return -1;
	}

	/*
	 * Socket 0 powers the shared card rail before the CPR write. There is
	 * no power-off half: the same rail feeds the SD slot.
	 */
	if (priv->nr == 0 && state->Vcc && priv->cf_power_gpio) {
		gpiod_set_value(priv->cf_power_gpio, 1);
		mdelay(5);
	}

	local_irq_save(flags);

	nmcr = (mcr = read_scoop_reg(scoop, SCOOP_MCR)) & ~0x0010;
	ncpr = (cpr = read_scoop_reg(scoop, SCOOP_CPR)) & ~0x0083;
	nccr = (ccr = read_scoop_reg(scoop, SCOOP_CCR)) & ~0x0080;
	nimr = (imr = read_scoop_reg(scoop, SCOOP_IMR)) & ~0x003E;

	/* Socket 0 selects 3.3V with CF_XV, socket 1 with CF_3V */
	if (priv->nr == 0) {
		ncpr |= state->Vcc ? SCOOP_CPR_CF_XV : 0;
	} else {
		ncpr |= (state->Vcc == 33) ? 0x0001 :
			(state->Vcc == 50) ? 0x0002 : 0;
	}
	nmcr |= (state->flags & SS_IOCARD) ? 0x0010 : 0;
	ncpr |= (state->flags & SS_OUTPUT_ENA) ? 0x0080 : 0;
	nccr |= (state->flags & SS_RESET) ? 0x0080 : 0;
	nimr |=	((skt->status & SS_DETECT)  ? 0x0004 : 0) |
		((skt->status & SS_READY)   ? 0x0002 : 0) |
		((skt->status & SS_BATDEAD) ? 0x0010 : 0) |
		((skt->status & SS_BATWARN) ? 0x0020 : 0) |
		((skt->status & SS_STSCHG)  ? 0x0010 : 0) |
		((skt->status & SS_WRPROT)  ? 0x0008 : 0);

	/* Force exactly one reset cycle after power-on */
	if (!(ncpr & 0x0003)) {
		priv->keep_rd = 0;
	} else if (!priv->keep_rd) {
		if (nccr & 0x0080)
			priv->keep_rd = 1;
		else
			nccr |= 0x0080;
	}

	if (mcr != nmcr)
		write_scoop_reg(scoop, SCOOP_MCR, nmcr);
	if (cpr != ncpr)
		write_scoop_reg(scoop, SCOOP_CPR, ncpr);
	if (ccr != nccr)
		write_scoop_reg(scoop, SCOOP_CCR, nccr);
	if (imr != nimr)
		write_scoop_reg(scoop, SCOOP_IMR, nimr);

	local_irq_restore(flags);

	return 0;
}

static struct pcmcia_low_level sharpsl_pcmcia_ops = {
	.owner                  = THIS_MODULE,
	.socket_state           = sharpsl_pcmcia_socket_state,
	.hw_init                = sharpsl_pcmcia_hw_init,
	.configure_socket       = sharpsl_pcmcia_configure_socket,
	.socket_init            = sharpsl_pcmcia_socket_init,
	.socket_suspend         = sharpsl_pcmcia_socket_suspend,
	.first                  = 0,
	.nr                     = 1,
};

static int sharpsl_pcmcia_probe(struct platform_device *pdev)
{
	struct sharpsl_pcmcia_priv *priv;
	struct soc_pcmcia_socket *skt;
	struct device_node *np = pdev->dev.of_node;
	struct device_node *scoop_node;
	struct pcmcia_low_level *ops;
	struct clk *clk;
	u32 nr = 0;
	u32 nsock = 1;
	int ret;

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	skt = devm_kzalloc(&pdev->dev, sizeof(*skt), GFP_KERNEL);
	if (!skt)
		return -ENOMEM;

	of_property_read_u32(np, "sharp,socket-nr", &nr);
	/* Total number of sockets in use: 2 on spitz, 1 on akita */
	of_property_read_u32(np, "sharp,nr-sockets", &nsock);
	if (nr > 1 || nsock < 1 || nsock > 2 || nr >= nsock) {
		dev_err(&pdev->dev, "invalid sharp,socket-nr %u / sharp,nr-sockets %u\n",
			nr, nsock);
		return -EINVAL;
	}

	/* One platform device per socket, so each gets its own copy of the ops */
	ops = devm_kmemdup(&pdev->dev, &sharpsl_pcmcia_ops, sizeof(*ops),
			   GFP_KERNEL);
	if (!ops)
		return -ENOMEM;

	scoop_node = of_parse_phandle(np, "sharp,scoop", 0);
	if (scoop_node) {
		struct platform_device *scoop_pdev = of_find_device_by_node(scoop_node);

		if (scoop_pdev) {
			const struct resource *r =
				platform_get_resource(scoop_pdev, IORESOURCE_MEM, 0);

			priv->scoop_dev = &scoop_pdev->dev;
			if (r)
				priv->scoop_base = r->start;
		}
		of_node_put(scoop_node);
	}

	if (!priv->scoop_dev)
		return -EPROBE_DEFER;

	priv->nr = nr;
	if (nr == 0) {
		priv->cd_gpio = 94;      /* SPITZ_GPIO_CF_CD */
		priv->cf_irq_gpio = 105; /* SPITZ_GPIO_CF_IRQ */
		priv->cf_power_gpio = gpio_to_desc(SPITZ_GPIO_CF_POWER);
		if (!priv->cf_power_gpio)
			dev_warn(&pdev->dev,
				 "SCOOP1 CF_POWER (gpio %d) unavailable\n",
				 SPITZ_GPIO_CF_POWER);
	} else {
		priv->cd_gpio = -1;      /* no card detect irq: poll only */
		priv->cf_irq_gpio = 106; /* SPITZ_GPIO_CF2_IRQ */
	}

	platform_set_drvdata(pdev, priv);

	/*
	 * pxa2xx_pcmcia_set_timing() derives the window timing from the SMEMC
	 * clock, the memory bus clock.
	 */
	clk = devm_clk_get(&pdev->dev, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	/*
	 * pxa2xx_configure_sockets() sets MECR:NOS when first + nr > 1. Every
	 * socket reports the full socket count, so MECR is the same whichever
	 * socket probes first and the socket 1 windows decode.
	 */
	ops->first = 0;
	ops->nr = nsock;

	pxa2xx_drv_pcmcia_ops(ops);

	skt->nr = nr;
	skt->clk = clk;
	soc_pcmcia_init_one(skt, ops, &pdev->dev);

	ret = pxa2xx_drv_pcmcia_add_one(skt);
	if (ret)
		return ret;

	pxa2xx_configure_sockets(&pdev->dev, ops);

	dev_info(&pdev->dev,
		 "socket %d registered (scoop base 0x%lx) cd_gpio=%d irq_gpio=%d\n",
		 priv->nr, priv->scoop_base, priv->cd_gpio, priv->cf_irq_gpio);
	return 0;
}

static void sharpsl_pcmcia_remove(struct platform_device *pdev)
{
	/* skt and priv are devm allocations: cleanup is automatic */
}

static const struct of_device_id sharpsl_pcmcia_of_match[] = {
	{ .compatible = "sharp,sharpsl-pcmcia", },
	{ }
};
MODULE_DEVICE_TABLE(of, sharpsl_pcmcia_of_match);

static struct platform_driver sharpsl_pcmcia_driver = {
	.probe		= sharpsl_pcmcia_probe,
	.remove		= sharpsl_pcmcia_remove,
	.driver		= {
		.name	= "sharpsl-pcmcia", /* Avoid conflict with pxa2xx-pcmcia */
		.of_match_table = sharpsl_pcmcia_of_match,
	},
};

module_platform_driver(sharpsl_pcmcia_driver);

MODULE_DESCRIPTION("Sharp SL Series PCMCIA Support");
MODULE_LICENSE("GPL");
