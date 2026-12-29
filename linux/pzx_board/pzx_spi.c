// SPDX-License-Identifier: GPL-2.0-only
/*
 * SPI controller driver for the PZX platform.
 *
 * The controller provides a 4 KiB register window, a 16-byte MOSI FIFO and
 * a 16-byte MISO FIFO, but no interrupt line.  Transfers are therefore done
 * by polling STATUS and moving one byte at a time through MOSIDATA/MISODATA.
 *
 * Since SPI is full duplex, every byte written to MOSIDATA produces one byte
 * in the MISO FIFO (read from MISODATA).  Receive-only transfers push a dummy
 * byte to generate clocks, and transmit-only transfers still drain MISODATA.
 *
 * Register map (32-bit accesses, little endian):
 *   0x000 CTRL       controller enable, FIFO enable, CPOL/CPHA, FIFO clear
 *   0x004 STATUS     MOSI/MISO FIFO busy/ready/full (read-only)
 *   0x008 CLKDIV     SCLK divider (SCLK = peripheral clock / CLKDIV)
 *   0x00c CS_CTRL    chip-select index, enable, polarity
 *   0x010 MOSIDATA   write: push a byte into the MOSI FIFO
 *   0x014 MISODATA   read:  pop a byte from the MISO FIFO
 *   0x018 PERIPH_ID  constant 0x58535049 ('XSPI')
 */

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spi/spi.h>

/* Register offsets */
#define PZX_SPI_REG_CTRL		0x000
#define PZX_SPI_REG_STATUS		0x004
#define PZX_SPI_REG_CLKDIV		0x008
#define PZX_SPI_REG_CS_CTRL		0x00c
#define PZX_SPI_REG_MOSIDATA	0x010
#define PZX_SPI_REG_MISODATA	0x014
#define PZX_SPI_REG_PERIPH_ID	0x018

/* CTRL */
#define PZX_SPI_CTRL_ENABLE		BIT(0)
#define PZX_SPI_CTRL_ENFIFO		BIT(1)
#define PZX_SPI_CTRL_CPOL		BIT(8)
#define PZX_SPI_CTRL_CPHA		BIT(9)
#define PZX_SPI_CTRL_MOSIFIFO_CLR	BIT(10)	/* write-only, self-clearing */
#define PZX_SPI_CTRL_MISOFIFO_CLR	BIT(11)	/* write-only, self-clearing */

/* STATUS */
#define PZX_SPI_STAT_MOSI_BUSY		BIT(0)	/* MOSI FIFO not empty */
#define PZX_SPI_STAT_MOSI_READY		BIT(1)	/* MOSI FIFO has a free slot */
#define PZX_SPI_STAT_MOSI_FULL		BIT(2)
#define PZX_SPI_STAT_MISO_BUSY		BIT(4)	/* MISO FIFO has data to read */
#define PZX_SPI_STAT_MISO_READY		BIT(5)	/* MISO FIFO has a free slot */
#define PZX_SPI_STAT_MISO_FULL		BIT(6)

/* CS_CTRL: asserted level == POLARITY bit, idle level == !POLARITY */
#define PZX_SPI_CS_ADDR_MASK    GENMASK(3, 0)
#define PZX_SPI_CS_ENABLE		BIT(4)
#define PZX_SPI_CS_POLARITY		BIT(5)

#define PZX_SPI_NUM_CS			4
#define PZX_SPI_PERIPH_ID		0x58535049	/* 'XSPI' */
#define PZX_SPI_DUMMY_BYTE		0xff
#define PZX_SPI_DEFAULT_CLK_HZ	24000000
#define PZX_SPI_MAX_CLKDIV		0xffff
#define PZX_SPI_POLL_DELAY_US	10
#define PZX_SPI_TIMEOUT_US		100000

struct pzx_spi {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	unsigned long clk_rate;
	u32 clkdiv;
};

static inline u32 pzx_spi_read(struct pzx_spi *priv, u32 reg)
{
	return readl(priv->base + reg);
}

static inline void pzx_spi_write(struct pzx_spi *priv, u32 reg, u32 val)
{
	writel(val, priv->base + reg);
}

static int pzx_spi_wait_status(struct pzx_spi *priv, u32 mask, u32 expected)
{
	u32 status;
	int ret;

	ret = readl_poll_timeout(priv->base + PZX_SPI_REG_STATUS, status,
				 (status & mask) == expected,
				 PZX_SPI_POLL_DELAY_US, PZX_SPI_TIMEOUT_US);
	if (ret)
		dev_err_ratelimited(priv->dev,
				    "timeout waiting for STATUS mask 0x%08x == 0x%08x (STATUS 0x%08x)\n",
				    mask, expected, status);

	return ret;
}

/* Program CLKDIV for the requested SCLK and return the resulting rate. */
static u32 pzx_spi_set_speed(struct pzx_spi *priv, u32 speed_hz)
{
	u32 div;

	if (!speed_hz || speed_hz >= priv->clk_rate)
		div = 1;
	else
		div = DIV_ROUND_UP(priv->clk_rate, speed_hz);

	div = clamp(div, 1u, (u32)PZX_SPI_MAX_CLKDIV);
	if (div != priv->clkdiv) {
		pzx_spi_write(priv, PZX_SPI_REG_CLKDIV, div);
		priv->clkdiv = div;
	}

	return priv->clk_rate / div;
}

static void pzx_spi_set_cs(struct spi_device *spi, bool enable)
{
	struct pzx_spi *priv = spi_controller_get_devdata(spi->controller);
	u32 cs = spi_get_chipselect(spi, 0);
	u32 val;

	if (cs > PZX_SPI_NUM_CS - 1)
		return;

	val = cs & PZX_SPI_CS_ADDR_MASK;
	if (spi->mode & SPI_CS_HIGH)
		val |= PZX_SPI_CS_POLARITY;
	if (enable)
		val |= PZX_SPI_CS_ENABLE;

	pzx_spi_write(priv, PZX_SPI_REG_CS_CTRL, val);
}

static int pzx_spi_prepare_message(struct spi_controller *ctlr,
				   struct spi_message *msg)
{
	struct pzx_spi *priv = spi_controller_get_devdata(ctlr);
	struct spi_device *spi = msg->spi;
	u32 ctrl;

	/* Empty both FIFOs, then enable the controller and the 16-byte FIFOs. */
	ctrl = PZX_SPI_CTRL_ENABLE | PZX_SPI_CTRL_ENFIFO |
	       PZX_SPI_CTRL_MOSIFIFO_CLR | PZX_SPI_CTRL_MISOFIFO_CLR;
	if (spi->mode & SPI_CPOL)
		ctrl |= PZX_SPI_CTRL_CPOL;
	if (spi->mode & SPI_CPHA)
		ctrl |= PZX_SPI_CTRL_CPHA;

	pzx_spi_write(priv, PZX_SPI_REG_CTRL, ctrl);

	return 0;
}

static int pzx_spi_transfer_one(struct spi_controller *ctlr,
				struct spi_device *spi,
				struct spi_transfer *xfer)
{
	struct pzx_spi *priv = spi_controller_get_devdata(ctlr);
	const u8 *tx_buf = xfer->tx_buf;
	u8 *rx_buf = xfer->rx_buf;
	unsigned int i;
	u32 speed_hz;
	int ret;

	if (xfer->bits_per_word && xfer->bits_per_word != 8)
		return -EINVAL;

	speed_hz = xfer->speed_hz ? xfer->speed_hz : spi->max_speed_hz;
	xfer->effective_speed_hz = pzx_spi_set_speed(priv, speed_hz);

	for (i = 0; i < xfer->len; i++) {
		u8 tx = tx_buf ? tx_buf[i] : PZX_SPI_DUMMY_BYTE;
		u8 rx;

		ret = pzx_spi_wait_status(priv, PZX_SPI_STAT_MOSI_READY,
					  PZX_SPI_STAT_MOSI_READY);
		if (ret)
			return ret;

		pzx_spi_write(priv, PZX_SPI_REG_MOSIDATA, tx);

		ret = pzx_spi_wait_status(priv, PZX_SPI_STAT_MISO_BUSY,
					  PZX_SPI_STAT_MISO_BUSY);
		if (ret)
			return ret;

		rx = pzx_spi_read(priv, PZX_SPI_REG_MISODATA) & 0xff;
		if (rx_buf)
			rx_buf[i] = rx;
	}

	return 1;	/* transfer done, no need to call spi_finalize_current_transfer() */
}

static int pzx_spi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spi_controller *ctlr;
	struct pzx_spi *priv;
	u32 id;
	int ret;

	ctlr = devm_spi_alloc_host(dev, sizeof(*priv));
	if (!ctlr)
		return -ENOMEM;

	priv = spi_controller_get_devdata(ctlr);
	priv->dev = dev;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return dev_err_probe(dev, PTR_ERR(priv->base),
				     "failed to map registers\n");

	id = pzx_spi_read(priv, PZX_SPI_REG_PERIPH_ID);
	if (id != PZX_SPI_PERIPH_ID)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected PERIPH_ID 0x%08x (expected 0x%08x)\n",
				     id, PZX_SPI_PERIPH_ID);

	priv->clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to enable clock\n");

	priv->clk_rate = priv->clk ? clk_get_rate(priv->clk) : 0;
	if (!priv->clk_rate)
		priv->clk_rate = PZX_SPI_DEFAULT_CLK_HZ;

	/* Start idle: no chip selected, default divider from reset. */
	pzx_spi_write(priv, PZX_SPI_REG_CS_CTRL, 0);
	pzx_spi_write(priv, PZX_SPI_REG_CLKDIV, 4);
	priv->clkdiv = 4;

	ctlr->dev.of_node = dev->of_node;
	ctlr->mode_bits = SPI_CPOL | SPI_CPHA | SPI_CS_HIGH;
	ctlr->bits_per_word_mask = SPI_BPW_MASK(8);
	ctlr->num_chipselect = PZX_SPI_NUM_CS;
	ctlr->min_speed_hz = DIV_ROUND_UP(priv->clk_rate, PZX_SPI_MAX_CLKDIV);
	ctlr->max_speed_hz = priv->clk_rate;
	ctlr->prepare_message = pzx_spi_prepare_message;
	ctlr->set_cs = pzx_spi_set_cs;
	ctlr->transfer_one = pzx_spi_transfer_one;

	platform_set_drvdata(pdev, ctlr);

	ret = devm_spi_register_controller(dev, ctlr);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register SPI controller\n");

	dev_info(dev, "registered, peripheral clock %lu Hz, %d chip selects\n",
		 priv->clk_rate, PZX_SPI_NUM_CS);

	return 0;
}

static void pzx_spi_remove(struct platform_device *pdev)
{
	struct spi_controller *ctlr = platform_get_drvdata(pdev);
	struct pzx_spi *priv = spi_controller_get_devdata(ctlr);

	/* Deassert all chip selects and disable the controller. */
	pzx_spi_write(priv, PZX_SPI_REG_CS_CTRL, 0);
	pzx_spi_write(priv, PZX_SPI_REG_CTRL, 0);
}

static const struct of_device_id pzx_spi_of_match[] = {
	{ .compatible = "pzx-board,pzx-spi" },
	{ },
};
MODULE_DEVICE_TABLE(of, pzx_spi_of_match);

static struct platform_driver pzx_spi_driver = {
	.driver = {
		.name = "pzx-spi",
		.of_match_table = pzx_spi_of_match,
	},
	.probe = pzx_spi_probe,
	.remove = pzx_spi_remove,
};
module_platform_driver(pzx_spi_driver);

MODULE_DESCRIPTION("PZX SPI controller driver");
MODULE_LICENSE("GPL");
