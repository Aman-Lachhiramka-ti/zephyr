/*
 * Copyright (c) 2026 Texas Instruments
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT ti_mspm_i2s

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/mspm0_clock_control.h>
#include <zephyr/drivers/i2s.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/util.h>

#include <soc.h>

LOG_MODULE_REGISTER(i2s_mspm, CONFIG_I2S_LOG_LEVEL);

/* Power, reset and clock selection */
#define MSPM_I2S_PWREN         0x800
#define MSPM_I2S_RSTCTL        0x804
#define MSPM_I2S_CLKCFG        0x808
#define MSPM_I2S_PWREN_KEY     0x26000000U
#define MSPM_I2S_RSTCTL_KEY    0xB1000000U
#define MSPM_I2S_CLKCFG_KEY    0xA9000000U
#define MSPM_I2S_PWREN_ENABLE  BIT(0)
#define MSPM_I2S_RSTCTL_RESET  (BIT(1) | BIT(0))
#define MSPM_I2S_DAICLK_SYSOSC 0U
#define MSPM_I2S_DAICLK_HFCLK  1U

/* Interrupts */
#define MSPM_I2S_IMASK       0x1028
#define MSPM_I2S_MIS         0x1038
#define MSPM_I2S_ICLR        0x1048
#define MSPM_I2S_INT_WCLKERR BIT(0)
#define MSPM_I2S_INT_RXINT   BIT(1)
#define MSPM_I2S_INT_TXINT   BIT(2)
#define MSPM_I2S_INT_RXOVF   BIT(3)
#define MSPM_I2S_INT_TXUNF   BIT(4)
#define MSPM_I2S_INT_ERR     (MSPM_I2S_INT_WCLKERR | MSPM_I2S_INT_RXOVF | MSPM_I2S_INT_TXUNF)
#define MSPM_I2S_INT_ALL     (GENMASK(4, 0) | BIT(15) | BIT(16))

/* Interface */
#define MSPM_I2S_FMTCFG     0x1100
#define MSPM_I2S_CLKCTL     0x1104
#define MSPM_I2S_STAT       0x1108
#define MSPM_I2S_IFLS       0x110C
#define MSPM_I2S_WCLKSRC    0x1110
#define MSPM_I2S_DIRCFG     0x1118
#define MSPM_I2S_TXDATA     0x1120
#define MSPM_I2S_RXDATA     0x1124
#define MSPM_I2S_WMASK(pin) (0x1148 + (pin) * 4U)
#define MSPM_I2S_MCLKDIV    0x1160
#define MSPM_I2S_WCLKDIV    0x1164
#define MSPM_I2S_BCLKDIV    0x1168

#define MSPM_I2S_FMTCFG_WORDLEN   GENMASK(4, 0)
#define MSPM_I2S_FMTCFG_DUALPHASE BIT(5)
#define MSPM_I2S_FMTCFG_SMPLEDGE  BIT(6)
#define MSPM_I2S_FMTCFG_MEMLEN32  BIT(7)
#define MSPM_I2S_FMTCFG_DATADLY   GENMASK(15, 8)
#define MSPM_I2S_FMTCFG_ENABLE    BIT(31)

#define MSPM_I2S_CLKCTL_WBEN      BIT(0)
#define MSPM_I2S_CLKCTL_WCLKPHASE GENMASK(2, 1)
#define MSPM_I2S_CLKCTL_MEN       BIT(3)

#define MSPM_I2S_WCLKPHASE_SINGLE 0U
#define MSPM_I2S_WCLKPHASE_DUAL   1U
#define MSPM_I2S_WCLKPHASE_CUSTOM 2U

#define MSPM_I2S_STAT_RXFE  BIT(2)
#define MSPM_I2S_STAT_RXCLR BIT(4)
#define MSPM_I2S_STAT_TXFE  BIT(5)
#define MSPM_I2S_STAT_TXFF  BIT(6)
#define MSPM_I2S_STAT_TXCLR BIT(7)

#define MSPM_I2S_IFLS_TXSEL    GENMASK(2, 0)
#define MSPM_I2S_IFLS_TXCLR    BIT(3)
#define MSPM_I2S_IFLS_RXSEL    GENMASK(6, 4)
#define MSPM_I2S_IFLS_RXCLR    BIT(7)
#define MSPM_I2S_IFLS_HALF     2U
#define MSPM_I2S_IFLS_TX_EMPTY 5U

#define MSPM_I2S_WCLKSRC_EXT BIT(0)
#define MSPM_I2S_WCLKSRC_INT BIT(1)
#define MSPM_I2S_WCLKSRC_INV BIT(2)

/* DIRCFG has a 2-bit field per data pin, AD0 at bit 0 and AD1 at bit 4 */
#define MSPM_I2S_DIRCFG_SHIFT(pin) ((pin) * 4U)
#define MSPM_I2S_DIRCFG_IN         1U
#define MSPM_I2S_DIRCFG_OUT        2U

/* BCLKDIV and MCLKDIV accept 2 to 1024, where 1024 is written as 0 */
#define MSPM_I2S_DIV_MIN  2U
#define MSPM_I2S_DIV_MAX  1024U
#define MSPM_I2S_DIV_MASK GENMASK(9, 0)

#define MSPM_I2S_WDIV_MAX       1023U
#define MSPM_I2S_WDIV_PHASE_MAX 255U
#define MSPM_I2S_MAX_CHANNELS   16U

/* Maximum bit clock from the device data sheet */
#define MSPM_I2S_BCLK_MAX_CONTROLLER 12500000U
#define MSPM_I2S_BCLK_MAX_TARGET     25000000U

#define MSPM_I2S_CLR_TIMEOUT_US 1000U

struct mspm_i2s_buf {
	void *mem;
	size_t size;
};

struct mspm_i2s_config {
	DEVICE_MMIO_ROM;
	const struct pinctrl_dev_config *pcfg;
	const struct device *clk_dev;
	struct mspm0_sys_clock clk_subsys;
	void (*irq_config)(void);
	uint32_t mclk_hz;
	uint8_t daiclk;
	uint8_t data_pin;
};

struct mspm_i2s_data {
	DEVICE_MMIO_RAM;
	struct k_spinlock lock;
	struct k_msgq queue;
	struct mspm_i2s_buf qbuf[CONFIG_I2S_MSPM_QUEUE_DEPTH];
	struct i2s_config cfg;
	enum i2s_state state;
	enum i2s_dir dir;
	void *cur;
	size_t cur_size;
	size_t pos;
	uint32_t bclk_hz;
	uint8_t word_bytes;
	bool controller;
	bool drain;
	bool stop_req;
	bool finishing;
};

static inline uint32_t i2s_rd(const struct device *dev, uint32_t off)
{
	return sys_read32(DEVICE_MMIO_GET(dev) + off);
}

static inline void i2s_wr(const struct device *dev, uint32_t off, uint32_t val)
{
	sys_write32(val, DEVICE_MMIO_GET(dev) + off);
}

static inline void i2s_rmw(const struct device *dev, uint32_t off, uint32_t clr, uint32_t set)
{
	i2s_wr(dev, off, (i2s_rd(dev, off) & ~clr) | set);
}

static void fifo_clear(const struct device *dev)
{
	uint32_t clr = MSPM_I2S_IFLS_TXCLR | MSPM_I2S_IFLS_RXCLR;
	uint32_t done = MSPM_I2S_STAT_TXCLR | MSPM_I2S_STAT_RXCLR;

	i2s_rmw(dev, MSPM_I2S_IFLS, 0, clr);
	if (!WAIT_FOR((i2s_rd(dev, MSPM_I2S_STAT) & done) == done, MSPM_I2S_CLR_TIMEOUT_US,
		      k_busy_wait(1))) {
		LOG_WRN("FIFO clear timeout");
	}
	i2s_rmw(dev, MSPM_I2S_IFLS, clr, 0);
}

static void ifls_set(const struct device *dev, uint32_t txsel)
{
	i2s_wr(dev, MSPM_I2S_IFLS,
	       FIELD_PREP(MSPM_I2S_IFLS_TXSEL, txsel) |
		       FIELD_PREP(MSPM_I2S_IFLS_RXSEL, MSPM_I2S_IFLS_HALF));
}

/* Call with lock held. */
static void hw_stop(const struct device *dev)
{
	struct mspm_i2s_data *data = dev->data;

	i2s_wr(dev, MSPM_I2S_IMASK, 0);
	i2s_rmw(dev, MSPM_I2S_FMTCFG, MSPM_I2S_FMTCFG_ENABLE, 0);
	/* The clocks must stay off for at least 4 BCLK periods before a restart */
	k_busy_wait(DIV_ROUND_UP(4U * USEC_PER_SEC, data->bclk_hz));
	i2s_rmw(dev, MSPM_I2S_CLKCTL, MSPM_I2S_CLKCTL_WBEN, 0);
	fifo_clear(dev);
	ifls_set(dev, MSPM_I2S_IFLS_HALF);
	i2s_wr(dev, MSPM_I2S_ICLR, MSPM_I2S_INT_ALL);
}

static void free_cur(struct mspm_i2s_data *data)
{
	if (data->cur != NULL) {
		k_mem_slab_free(data->cfg.mem_slab, data->cur);
		data->cur = NULL;
	}
}

static void queue_purge(struct mspm_i2s_data *data)
{
	struct mspm_i2s_buf b;

	while (k_msgq_get(&data->queue, &b, K_NO_WAIT) == 0) {
		k_mem_slab_free(data->cfg.mem_slab, b.mem);
	}
}

static void stream_reset_flags(struct mspm_i2s_data *data)
{
	data->drain = false;
	data->stop_req = false;
	data->finishing = false;
}

/* Call with lock held. */
static void stream_end(const struct device *dev, enum i2s_state state)
{
	struct mspm_i2s_data *data = dev->data;

	if (state == I2S_STATE_READY && data->dir == I2S_DIR_TX) {
		/* Let the shift register send the last frame */
		k_busy_wait(DIV_ROUND_UP(USEC_PER_SEC, data->cfg.frame_clk_freq));
	}
	hw_stop(dev);
	free_cur(data);
	stream_reset_flags(data);
	data->state = state;
}

enum tx_fill_result {
	TX_FILL_MORE,
	TX_FILL_DONE,
	TX_FILL_UNDERRUN,
};

/* Call with lock held. */
static enum tx_fill_result tx_fill(const struct device *dev)
{
	struct mspm_i2s_data *data = dev->data;
	struct mspm_i2s_buf b;
	uint8_t *src;

	while ((i2s_rd(dev, MSPM_I2S_STAT) & MSPM_I2S_STAT_TXFF) == 0U) {
		if (data->cur == NULL) {
			/* STOP ends at a block boundary, DRAIN empties the queue */
			if (data->stop_req && !data->drain) {
				return TX_FILL_DONE;
			}
			if (k_msgq_get(&data->queue, &b, K_NO_WAIT) != 0) {
				return data->stop_req ? TX_FILL_DONE : TX_FILL_UNDERRUN;
			}
			data->cur = b.mem;
			data->cur_size = b.size;
			data->pos = 0;
		}

		src = (uint8_t *)data->cur + data->pos;
		i2s_wr(dev, MSPM_I2S_TXDATA,
		       (data->word_bytes == 2U) ? *(uint16_t *)src : *(uint32_t *)src);
		data->pos += data->word_bytes;

		if (data->pos >= data->cur_size) {
			free_cur(data);
		}
	}

	return TX_FILL_MORE;
}

/* Call with lock held. */
static void tx_service(const struct device *dev)
{
	struct mspm_i2s_data *data = dev->data;

	if (!data->finishing) {
		switch (tx_fill(dev)) {
		case TX_FILL_UNDERRUN:
			LOG_ERR("TX underrun");
			stream_end(dev, I2S_STATE_ERROR);
			return;
		case TX_FILL_DONE:
			/* Interrupt again once the FIFO is empty */
			data->finishing = true;
			ifls_set(dev, MSPM_I2S_IFLS_TX_EMPTY);
			break;
		default:
			return;
		}
	}

	if ((i2s_rd(dev, MSPM_I2S_STAT) & MSPM_I2S_STAT_TXFE) != 0U) {
		stream_end(dev, I2S_STATE_READY);
	}
}

/* Call with lock held. */
static void rx_service(const struct device *dev)
{
	struct mspm_i2s_data *data = dev->data;
	struct mspm_i2s_buf b;
	uint8_t *dst;
	uint32_t val;

	while ((i2s_rd(dev, MSPM_I2S_STAT) & MSPM_I2S_STAT_RXFE) == 0U) {
		if (data->cur == NULL) {
			if (k_mem_slab_alloc(data->cfg.mem_slab, &data->cur, K_NO_WAIT) != 0) {
				LOG_ERR("RX overrun: no free memory block");
				stream_end(dev, I2S_STATE_ERROR);
				return;
			}
			data->cur_size = data->cfg.block_size;
			data->pos = 0;
		}

		val = i2s_rd(dev, MSPM_I2S_RXDATA);
		dst = (uint8_t *)data->cur + data->pos;
		if (data->word_bytes == 2U) {
			*(uint16_t *)dst = (uint16_t)val;
		} else {
			*(uint32_t *)dst = val;
		}
		data->pos += data->word_bytes;

		if (data->pos < data->cur_size) {
			continue;
		}

		b.mem = data->cur;
		b.size = data->cur_size;
		data->cur = NULL;
		if (k_msgq_put(&data->queue, &b, K_NO_WAIT) != 0) {
			k_mem_slab_free(data->cfg.mem_slab, b.mem);
			LOG_ERR("RX overrun: queue full");
			stream_end(dev, I2S_STATE_ERROR);
			return;
		}
		if (data->stop_req) {
			stream_end(dev, I2S_STATE_READY);
			return;
		}
	}
}

static void mspm_i2s_isr(const struct device *dev)
{
	struct mspm_i2s_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint32_t mis = i2s_rd(dev, MSPM_I2S_MIS);

	i2s_wr(dev, MSPM_I2S_ICLR, mis);

	if (data->state == I2S_STATE_RUNNING || data->state == I2S_STATE_STOPPING) {
		if ((mis & MSPM_I2S_INT_ERR) != 0U) {
			LOG_ERR("stream error, MIS 0x%x", mis);
			stream_end(dev, I2S_STATE_ERROR);
		} else if (data->dir == I2S_DIR_TX) {
			tx_service(dev);
		} else {
			rx_service(dev);
		}
	}

	k_spin_unlock(&data->lock, key);
}

struct mspm_i2s_regs {
	uint32_t fmtcfg;
	uint32_t clkctl;
	uint32_t wclksrc;
	uint32_t wmask;
	uint32_t wclkdiv;
	uint32_t bclkdiv;
	uint32_t bclk_hz;
	uint8_t word_bytes;
};

static int mspm_i2s_compute(const struct device *dev, const struct i2s_config *cfg, bool controller,
			    struct mspm_i2s_regs *r)
{
	const struct mspm_i2s_config *config = dev->config;
	struct mspm0_sys_clock subsys = config->clk_subsys;
	uint32_t fmt = cfg->format & I2S_FMT_DATA_FORMAT_MASK;
	uint32_t channels = cfg->channels;
	uint32_t phase, datadly, frame_bits, high, rate;
	bool dual, sample_rising, wclk_inv;
	int ret;

	if (cfg->word_size != 16U && cfg->word_size != 24U && cfg->word_size != 32U) {
		LOG_ERR("unsupported word size %u", cfg->word_size);
		return -EINVAL;
	}
	r->word_bytes = (cfg->word_size == 16U) ? 2U : 4U;

	/* Recipes from the TRM I2S/TDM format configuration tables */
	switch (fmt) {
	case I2S_FMT_DATA_FORMAT_I2S:
		channels = 2U;
		dual = true;
		datadly = 1U;
		sample_rising = true;
		wclk_inv = true;
		break;
	case I2S_FMT_DATA_FORMAT_LEFT_JUSTIFIED:
		dual = true;
		datadly = 0U;
		sample_rising = true;
		wclk_inv = false;
		break;
	case I2S_FMT_DATA_FORMAT_PCM_SHORT:
		dual = false;
		datadly = 1U;
		sample_rising = false;
		wclk_inv = false;
		break;
	case I2S_FMT_DATA_FORMAT_PCM_LONG:
		dual = false;
		datadly = 0U;
		sample_rising = false;
		wclk_inv = false;
		break;
	default:
		LOG_ERR("unsupported data format");
		return -EINVAL;
	}

	if (channels == 0U || channels > (dual ? 2U : MSPM_I2S_MAX_CHANNELS)) {
		LOG_ERR("unsupported channel count %u", channels);
		return -EINVAL;
	}

	if ((cfg->format & I2S_FMT_BIT_CLK_INV) != 0U) {
		sample_rising = !sample_rising;
	}
	if ((cfg->format & I2S_FMT_FRAME_CLK_INV) != 0U) {
		wclk_inv = !wclk_inv;
	}

	if (cfg->mem_slab == NULL || cfg->block_size == 0U ||
	    (cfg->block_size % (channels * r->word_bytes)) != 0U ||
	    cfg->block_size > cfg->mem_slab->info.block_size) {
		LOG_ERR("invalid memory block configuration");
		return -EINVAL;
	}

	frame_bits = (dual ? 2U : channels) * cfg->word_size;
	if (dual) {
		phase = MSPM_I2S_WCLKPHASE_DUAL;
		r->wclkdiv = cfg->word_size;
		r->wmask = (channels == 2U) ? 0x3U : 0x1U;
	} else if (fmt == I2S_FMT_DATA_FORMAT_PCM_SHORT) {
		phase = MSPM_I2S_WCLKPHASE_SINGLE;
		r->wclkdiv = frame_bits - 1U;
		r->wmask = BIT(channels) - 1U;
		if (r->wclkdiv > MSPM_I2S_WDIV_MAX) {
			return -EINVAL;
		}
	} else {
		phase = MSPM_I2S_WCLKPHASE_CUSTOM;
		high = frame_bits / 2U;
		if (high > MSPM_I2S_WDIV_PHASE_MAX || frame_bits - high > MSPM_I2S_WDIV_PHASE_MAX) {
			return -EINVAL;
		}
		r->wclkdiv = high | ((frame_bits - high) << 8);
		r->wmask = BIT(channels) - 1U;
	}

	r->bclk_hz = cfg->frame_clk_freq * frame_bits;
	if (r->bclk_hz > (controller ? MSPM_I2S_BCLK_MAX_CONTROLLER : MSPM_I2S_BCLK_MAX_TARGET)) {
		LOG_ERR("bit clock %u Hz too high", r->bclk_hz);
		return -EINVAL;
	}

	r->bclkdiv = MSPM_I2S_DIV_MIN;
	if (controller) {
		ret = clock_control_get_rate(config->clk_dev, &subsys, &rate);
		if (ret < 0) {
			return ret;
		}
		r->bclkdiv = DIV_ROUND_CLOSEST(rate, r->bclk_hz);
		if (r->bclkdiv < MSPM_I2S_DIV_MIN || r->bclkdiv > MSPM_I2S_DIV_MAX) {
			LOG_ERR("bit clock %u Hz not reachable from %u Hz", r->bclk_hz, rate);
			return -EINVAL;
		}
		LOG_DBG("frame clock %u Hz", rate / (r->bclkdiv * frame_bits));
	}

	/* EMPTYSLOTOUTPUT stays 0, so masked slots drive zeros */
	r->fmtcfg = FIELD_PREP(MSPM_I2S_FMTCFG_WORDLEN, cfg->word_size - 1U) |
		    FIELD_PREP(MSPM_I2S_FMTCFG_DATADLY, datadly) |
		    (dual ? MSPM_I2S_FMTCFG_DUALPHASE : 0U) |
		    (sample_rising ? MSPM_I2S_FMTCFG_SMPLEDGE : 0U) |
		    ((r->word_bytes == 4U) ? MSPM_I2S_FMTCFG_MEMLEN32 : 0U);
	r->clkctl = FIELD_PREP(MSPM_I2S_CLKCTL_WCLKPHASE, phase) |
		    ((config->mclk_hz != 0U) ? MSPM_I2S_CLKCTL_MEN : 0U);
	r->wclksrc = (controller ? MSPM_I2S_WCLKSRC_INT : MSPM_I2S_WCLKSRC_EXT) |
		     (wclk_inv ? MSPM_I2S_WCLKSRC_INV : 0U);

	return 0;
}

static int mspm_i2s_configure(const struct device *dev, enum i2s_dir dir,
			      const struct i2s_config *cfg)
{
	const struct mspm_i2s_config *config = dev->config;
	struct mspm_i2s_data *data = dev->data;
	uint32_t target = cfg->options & (I2S_OPT_BIT_CLK_TARGET | I2S_OPT_FRAME_CLK_TARGET);
	struct mspm_i2s_regs r = {0};
	k_spinlock_key_t key;
	int ret = 0;

	if (dir == I2S_DIR_BOTH) {
		return -ENOSYS;
	}
	if (dir != I2S_DIR_RX && dir != I2S_DIR_TX) {
		return -EINVAL;
	}

	if (cfg->frame_clk_freq != 0U) {
		if ((cfg->options &
		     (I2S_OPT_BIT_CLK_GATED | I2S_OPT_LOOPBACK | I2S_OPT_PINGPONG)) != 0U ||
		    (target != 0U &&
		     target != (I2S_OPT_BIT_CLK_TARGET | I2S_OPT_FRAME_CLK_TARGET)) ||
		    (cfg->format & I2S_FMT_DATA_ORDER_LSB) != 0U) {
			LOG_ERR("unsupported options or format");
			return -EINVAL;
		}

		ret = mspm_i2s_compute(dev, cfg, target == 0U, &r);
		if (ret < 0) {
			return ret;
		}
	}

	key = k_spin_lock(&data->lock);

	if (data->state != I2S_STATE_NOT_READY && data->state != I2S_STATE_READY) {
		ret = -EIO;
		goto out;
	}

	queue_purge(data);

	if (cfg->frame_clk_freq == 0U) {
		data->state = I2S_STATE_NOT_READY;
		goto out;
	}

	data->cfg = *cfg;
	data->dir = dir;
	data->controller = (target == 0U);
	data->bclk_hz = r.bclk_hz;
	data->word_bytes = r.word_bytes;
	stream_reset_flags(data);

	i2s_wr(dev, MSPM_I2S_FMTCFG, r.fmtcfg);
	i2s_wr(dev, MSPM_I2S_CLKCTL, r.clkctl);
	i2s_wr(dev, MSPM_I2S_WCLKSRC, r.wclksrc);
	i2s_wr(dev, MSPM_I2S_DIRCFG,
	       ((dir == I2S_DIR_TX) ? MSPM_I2S_DIRCFG_OUT : MSPM_I2S_DIRCFG_IN)
		       << MSPM_I2S_DIRCFG_SHIFT(config->data_pin));
	i2s_wr(dev, MSPM_I2S_WMASK(config->data_pin), r.wmask);
	i2s_wr(dev, MSPM_I2S_WCLKDIV, r.wclkdiv);
	i2s_wr(dev, MSPM_I2S_BCLKDIV, r.bclkdiv & MSPM_I2S_DIV_MASK);
	ifls_set(dev, MSPM_I2S_IFLS_HALF);
	fifo_clear(dev);

	data->state = I2S_STATE_READY;

out:
	k_spin_unlock(&data->lock, key);

	return ret;
}

static const struct i2s_config *mspm_i2s_config_get(const struct device *dev, enum i2s_dir dir)
{
	struct mspm_i2s_data *data = dev->data;

	if (data->state == I2S_STATE_NOT_READY || dir != data->dir) {
		return NULL;
	}

	return &data->cfg;
}

static int mspm_i2s_read(const struct device *dev, void **mem_block, size_t *size)
{
	struct mspm_i2s_data *data = dev->data;
	struct mspm_i2s_buf b;

	if (data->state == I2S_STATE_NOT_READY || data->dir != I2S_DIR_RX) {
		return -EIO;
	}

	/* Blocks queued before an error can still be read */
	if (k_msgq_get(&data->queue, &b, SYS_TIMEOUT_MS(data->cfg.timeout)) != 0) {
		if (data->state == I2S_STATE_ERROR) {
			return -EIO;
		}
		return (data->cfg.timeout == 0) ? -EBUSY : -EAGAIN;
	}

	*mem_block = b.mem;
	*size = b.size;

	return 0;
}

static int mspm_i2s_write(const struct device *dev, void *mem_block, size_t size)
{
	struct mspm_i2s_data *data = dev->data;
	struct mspm_i2s_buf b = {.mem = mem_block, .size = size};

	if (data->dir != I2S_DIR_TX ||
	    (data->state != I2S_STATE_READY && data->state != I2S_STATE_RUNNING)) {
		return -EIO;
	}

	if (size == 0U || size > data->cfg.block_size || (size % data->word_bytes) != 0U) {
		return -EINVAL;
	}

	if (k_msgq_put(&data->queue, &b, SYS_TIMEOUT_MS(data->cfg.timeout)) != 0) {
		return (data->cfg.timeout == 0) ? -EBUSY : -EAGAIN;
	}

	return 0;
}

/* Call with lock held. */
static void stream_start(const struct device *dev)
{
	struct mspm_i2s_data *data = dev->data;

	stream_reset_flags(data);
	i2s_wr(dev, MSPM_I2S_ICLR, MSPM_I2S_INT_ALL);
	i2s_rmw(dev, MSPM_I2S_FMTCFG, 0, MSPM_I2S_FMTCFG_ENABLE);

	if (data->dir == I2S_DIR_TX) {
		/* An underrun here is reported by the next FIFO interrupt */
		(void)tx_fill(dev);
	}

	data->state = I2S_STATE_RUNNING;
	if (data->controller) {
		i2s_rmw(dev, MSPM_I2S_CLKCTL, 0, MSPM_I2S_CLKCTL_WBEN);
	}
	i2s_wr(dev, MSPM_I2S_IMASK,
	       ((data->dir == I2S_DIR_TX) ? MSPM_I2S_INT_TXINT : MSPM_I2S_INT_RXINT) |
		       MSPM_I2S_INT_ERR);
}

static int mspm_i2s_trigger(const struct device *dev, enum i2s_dir dir, enum i2s_trigger_cmd cmd)
{
	struct mspm_i2s_data *data = dev->data;
	k_spinlock_key_t key;
	int ret = 0;

	if (dir == I2S_DIR_BOTH) {
		return -ENOSYS;
	}

	key = k_spin_lock(&data->lock);

	if (data->state == I2S_STATE_NOT_READY || dir != data->dir) {
		ret = -EIO;
		goto out;
	}

	switch (cmd) {
	case I2S_TRIGGER_START:
		if (data->state != I2S_STATE_READY ||
		    (dir == I2S_DIR_TX && k_msgq_num_used_get(&data->queue) == 0U)) {
			ret = -EIO;
			break;
		}
		stream_start(dev);
		break;
	case I2S_TRIGGER_STOP:
	case I2S_TRIGGER_DRAIN:
		if (data->state != I2S_STATE_RUNNING) {
			ret = -EIO;
			break;
		}
		data->stop_req = true;
		data->drain = (cmd == I2S_TRIGGER_DRAIN);
		data->state = I2S_STATE_STOPPING;
		break;
	case I2S_TRIGGER_DROP:
		if (data->state == I2S_STATE_RUNNING || data->state == I2S_STATE_STOPPING) {
			hw_stop(dev);
		}
		free_cur(data);
		queue_purge(data);
		stream_reset_flags(data);
		data->state = I2S_STATE_READY;
		break;
	case I2S_TRIGGER_PREPARE:
		if (data->state != I2S_STATE_ERROR) {
			ret = -EIO;
			break;
		}
		queue_purge(data);
		data->state = I2S_STATE_READY;
		break;
	default:
		ret = -EINVAL;
		break;
	}

out:
	k_spin_unlock(&data->lock, key);

	return ret;
}

static int mspm_i2s_init(const struct device *dev)
{
	const struct mspm_i2s_config *config = dev->config;
	struct mspm_i2s_data *data = dev->data;
	struct mspm0_sys_clock subsys = config->clk_subsys;
	uint32_t rate, mdiv;
	int ret;

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);

	if (!device_is_ready(config->clk_dev)) {
		return -ENODEV;
	}

	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	i2s_wr(dev, MSPM_I2S_RSTCTL, MSPM_I2S_RSTCTL_KEY | MSPM_I2S_RSTCTL_RESET);
	i2s_wr(dev, MSPM_I2S_PWREN, MSPM_I2S_PWREN_KEY | MSPM_I2S_PWREN_ENABLE);
	msp_delay_peripheral_startup();
	i2s_wr(dev, MSPM_I2S_CLKCFG, MSPM_I2S_CLKCFG_KEY | config->daiclk);
	i2s_wr(dev, MSPM_I2S_IMASK, 0);

	if (config->mclk_hz != 0U) {
		ret = clock_control_get_rate(config->clk_dev, &subsys, &rate);
		if (ret < 0) {
			return ret;
		}
		mdiv = DIV_ROUND_CLOSEST(rate, config->mclk_hz);
		if (mdiv < MSPM_I2S_DIV_MIN || mdiv > MSPM_I2S_DIV_MAX) {
			LOG_ERR("MCLK %u Hz not reachable from %u Hz", config->mclk_hz, rate);
			return -EINVAL;
		}
		i2s_wr(dev, MSPM_I2S_MCLKDIV, mdiv & MSPM_I2S_DIV_MASK);
		i2s_wr(dev, MSPM_I2S_CLKCTL, MSPM_I2S_CLKCTL_MEN);
	}

	k_msgq_init(&data->queue, (char *)data->qbuf, sizeof(struct mspm_i2s_buf),
		    CONFIG_I2S_MSPM_QUEUE_DEPTH);
	data->state = I2S_STATE_NOT_READY;

	config->irq_config();

	return 0;
}

static DEVICE_API(i2s, mspm_i2s_driver_api) = {
	.configure = mspm_i2s_configure,
	.config_get = mspm_i2s_config_get,
	.read = mspm_i2s_read,
	.write = mspm_i2s_write,
	.trigger = mspm_i2s_trigger,
};

#define MSPM_I2S_CLK(n) DT_INST_CLOCKS_CELL(n, clk)

#define MSPM_I2S_INIT(n)                                                                           \
	BUILD_ASSERT(MSPM_I2S_CLK(n) == MSPM0_CLOCK_SYSOSC ||                                      \
			     MSPM_I2S_CLK(n) == MSPM0_CLOCK_HFCLK,                                 \
		     "I2S clock must be MSPM0_CLOCK_SYSOSC or MSPM0_CLOCK_HFCLK");                 \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static void mspm_i2s_irq_config_##n(void)                                                  \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), mspm_i2s_isr,               \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
	static const struct mspm_i2s_config mspm_i2s_config_##n = {                                \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                              \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.clk_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                  \
		.clk_subsys = MSPM0_CLOCK_SUBSYS_FN(n),                                            \
		.irq_config = mspm_i2s_irq_config_##n,                                             \
		.mclk_hz = DT_INST_PROP_OR(n, ti_mclk_frequency, 0),                               \
		.data_pin = DT_INST_PROP(n, ti_data_pin),                                          \
		.daiclk = (MSPM_I2S_CLK(n) == MSPM0_CLOCK_HFCLK) ? MSPM_I2S_DAICLK_HFCLK           \
								 : MSPM_I2S_DAICLK_SYSOSC,         \
	};                                                                                         \
	static struct mspm_i2s_data mspm_i2s_data_##n;                                             \
	DEVICE_DT_INST_DEFINE(n, mspm_i2s_init, NULL, &mspm_i2s_data_##n, &mspm_i2s_config_##n,    \
			      POST_KERNEL, CONFIG_I2S_INIT_PRIORITY, &mspm_i2s_driver_api);

DT_INST_FOREACH_STATUS_OKAY(MSPM_I2S_INIT)
