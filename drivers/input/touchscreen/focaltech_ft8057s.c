// SPDX-License-Identifier: GPL-2.0-only
#include <drm/drm_panel.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/workqueue.h>

#define FT8057S_FW_NAME			"ft8057s_dpt_fw.bin"
#define FT8057S_FW_RETRIES		10
#define FT8057S_ROM_ID_H		0x80
#define FT8057S_ROM_ID_L		0x57

#define FT8057S_SPI_RETRIES		3
#define FT8057S_CS_HIGH_US		150
#define FT8057S_SPI_DUMMY		3
#define FT8057S_SPI_HDR			4
#define FT8057S_SPI_WRITE_CMD		0x00
#define FT8057S_SPI_READ_CMD		(0x80 | 0x20)
#define FT8057S_PRAM_CHUNK		4096
#define FT8057S_BUF_LEN			(FT8057S_PRAM_CHUNK + 16)

#define FT8057S_CMD_START1		0x55
#define FT8057S_CMD_START2		0xAA
#define FT8057S_CMD_READ_ID		0x90
#define FT8057S_CMD_SET_WADDR		0xAD
#define FT8057S_CMD_WRITE_PRAM		0xAE
#define FT8057S_CMD_ECC_CAL		0xCC
#define FT8057S_CMD_ECC_READ		0xCD
#define FT8057S_CMD_ECC_FINISH		0xCE
#define FT8057S_CMD_ECC_OK		0xA5
#define FT8057S_CMD_START_APP		0x08

#define FT8057S_APP_INFO_OFF		0x100
#define FT8057S_FW_MIN_LEN		0x120
#define FT8057S_FW_MAX_LEN		(256 * 1024)
#define FT8057S_DRAM_ADDR		0xD00000
#define FT8057S_ECC_MAX_LEN		0x20000

#define FT8057S_MAX_POINTS		10
#define FT8057S_ONE_TCH_LEN		6
#define FT8057S_TOUCH_DATA_LEN		(FT8057S_MAX_POINTS * FT8057S_ONE_TCH_LEN + 3)

struct ft8057s_ts {
	struct spi_device *spi;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct touchscreen_properties prop;
	struct mutex bus_lock;
	struct mutex state_lock;
	struct completion fw_done;
	struct delayed_work fw_work;
	struct drm_panel_follower panel_follower;
	const struct firmware *fw;
	u8 *tx_buf;
	u8 *rx_buf;
	u32 fw_retries;
	bool hires;
	bool irq_enabled;
	bool is_panel_follower;
	bool panel_prepared;
	bool removing;
};

static u16 ft8057s_crc_kermit(const u8 *data, size_t len)
{
	u16 crc = 0xFFFF;
	size_t i;
	int j;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (j = 0; j < 8; j++) {
			if (crc & 1)
				crc = (crc >> 1) ^ 0x8408;
			else
				crc >>= 1;
		}
	}
	return crc;
}

static int ft8057s_spi_xfer(struct ft8057s_ts *ts, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx_buf,
		.rx_buf = ts->rx_buf,
		.len = len,
	};

	return spi_sync_transfer(ts->spi, &xfer, 1);
}

static int ft8057s_write(struct ft8057s_ts *ts, const u8 *buf, size_t len)
{
	size_t datalen, txlen;
	int i, ret = -EIO;

	if (!len || len > FT8057S_PRAM_CHUNK + 1)
		return -EINVAL;

	datalen = len - 1;
	mutex_lock(&ts->bus_lock);

	memset(ts->tx_buf, 0, FT8057S_SPI_HDR + FT8057S_SPI_DUMMY);
	ts->tx_buf[0] = buf[0];
	ts->tx_buf[1] = FT8057S_SPI_WRITE_CMD;
	ts->tx_buf[2] = (datalen >> 8) & 0xFF;
	ts->tx_buf[3] = datalen & 0xFF;
	if (datalen) {
		memcpy(&ts->tx_buf[FT8057S_SPI_HDR + FT8057S_SPI_DUMMY],
		       buf + 1, datalen);
		txlen = FT8057S_SPI_HDR + FT8057S_SPI_DUMMY + datalen;
	} else {
		txlen = FT8057S_SPI_HDR;
	}

	for (i = 0; i < FT8057S_SPI_RETRIES; i++) {
		ret = ft8057s_spi_xfer(ts, txlen);
		if (!ret && !(ts->rx_buf[3] & 0xA0))
			break;
		ret = -EIO;
		udelay(FT8057S_CS_HIGH_US);
	}

	udelay(FT8057S_CS_HIGH_US);
	mutex_unlock(&ts->bus_lock);
	return ret;
}

static int ft8057s_read(struct ft8057s_ts *ts, u8 cmd, u8 *data, size_t len)
{
	const size_t dp = FT8057S_SPI_HDR + FT8057S_SPI_DUMMY;
	size_t txlen = dp + len + 2;
	u16 crc_calc, crc_read;
	int i, ret = -EIO;

	if (!len || txlen > FT8057S_BUF_LEN)
		return -EINVAL;

	mutex_lock(&ts->bus_lock);

	memset(ts->tx_buf, 0, txlen);
	ts->tx_buf[0] = cmd;
	ts->tx_buf[1] = FT8057S_SPI_READ_CMD;
	ts->tx_buf[2] = (len >> 8) & 0xFF;
	ts->tx_buf[3] = len & 0xFF;

	for (i = 0; i < FT8057S_SPI_RETRIES; i++) {
		ret = ft8057s_spi_xfer(ts, txlen);
		if (!ret && !(ts->rx_buf[3] & 0xA0)) {
			crc_calc = ft8057s_crc_kermit(&ts->rx_buf[dp], len);
			crc_read = ((u16)ts->rx_buf[dp + len + 1] << 8) |
				   ts->rx_buf[dp + len];
			if (crc_calc == crc_read) {
				memcpy(data, &ts->rx_buf[dp], len);
				break;
			}
		}
		ret = -EIO;
		udelay(FT8057S_CS_HIGH_US);
	}

	udelay(FT8057S_CS_HIGH_US);
	mutex_unlock(&ts->bus_lock);
	return ret;
}

static void ft8057s_reset(struct ft8057s_ts *ts)
{
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
}

static int ft8057s_enter_boot(struct ft8057s_ts *ts)
{
	static const u8 start_cmd[2] = { FT8057S_CMD_START1, FT8057S_CMD_START2 };
	u8 id[2];
	int i, j, ret;

	for (i = 0; i < 3; i++) {
		ft8057s_reset(ts);
		msleep(8);

		for (j = 0; j < 2; j++) {
			ret = ft8057s_write(ts, start_cmd, sizeof(start_cmd));
			if (ret)
				continue;
			msleep(12);
			ret = ft8057s_read(ts, FT8057S_CMD_READ_ID, id, sizeof(id));
			if (!ret && id[0] == FT8057S_ROM_ID_H &&
			    id[1] == FT8057S_ROM_ID_L)
				return 0;
		}
	}

	return -EIO;
}

static int ft8057s_dpram_write(struct ft8057s_ts *ts, u32 saddr,
			       const u8 *buf, size_t len)
{
	u8 *pkt;
	size_t off = 0;
	int ret = 0;

	pkt = kmalloc(FT8057S_PRAM_CHUNK + 1, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;

	while (off < len) {
		size_t chunk = min_t(size_t, len - off, FT8057S_PRAM_CHUNK);
		u32 addr = saddr + off;
		u8 addr_cmd[4] = {
			FT8057S_CMD_SET_WADDR,
			(addr >> 16) & 0xFF,
			(addr >> 8) & 0xFF,
			addr & 0xFF,
		};

		ret = ft8057s_write(ts, addr_cmd, sizeof(addr_cmd));
		if (ret)
			break;

		pkt[0] = FT8057S_CMD_WRITE_PRAM;
		memcpy(pkt + 1, buf + off, chunk);
		ret = ft8057s_write(ts, pkt, chunk + 1);
		if (ret)
			break;

		off += chunk;
	}

	kfree(pkt);
	return ret;
}

static u16 ft8057s_ecc_host(const u8 *buf, size_t len)
{
	u16 ecc = 0;
	size_t i;
	int j;

	for (i = 0; i + 1 < len; i += 2) {
		ecc ^= ((u16)buf[i] << 8) | buf[i + 1];
		for (j = 0; j < 16; j++) {
			if (ecc & 1)
				ecc = (ecc >> 1) ^ 0x8408;
			else
				ecc >>= 1;
		}
	}
	return ecc;
}

static int ft8057s_ecc_check(struct ft8057s_ts *ts, const u8 *buf,
			     size_t len, u32 saddr)
{
	size_t off = 0;

	while (off < len) {
		size_t chunk = min_t(size_t, len - off, FT8057S_ECC_MAX_LEN);
		u32 addr = saddr + off;
		u8 cmd[7] = {
			FT8057S_CMD_ECC_CAL,
			(addr >> 16) & 0xFF,
			(addr >> 8) & 0xFF,
			addr & 0xFF,
			(chunk >> 16) & 0xFF,
			(chunk >> 8) & 0xFF,
			chunk & 0xFF,
		};
		u8 val[2];
		u16 ecc_host, ecc_tp;
		int i, ret;

		ret = ft8057s_write(ts, cmd, sizeof(cmd));
		if (ret)
			return ret;

		mdelay(2);
		for (i = 0; i < 100; i++) {
			ret = ft8057s_read(ts, FT8057S_CMD_ECC_FINISH, val, 1);
			if (ret)
				return ret;
			if (val[0] == FT8057S_CMD_ECC_OK)
				break;
			mdelay(1);
		}
		if (i >= 100)
			return -ETIMEDOUT;

		ret = ft8057s_read(ts, FT8057S_CMD_ECC_READ, val, 2);
		if (ret)
			return ret;

		ecc_tp = ((u16)val[0] << 8) | val[1];
		ecc_host = ft8057s_ecc_host(buf + off, chunk);
		if (ecc_tp != ecc_host)
			return -EIO;

		off += chunk;
	}

	return 0;
}

static int ft8057s_download_fw(struct ft8057s_ts *ts, const u8 *buf, size_t len)
{
	u16 code_len, code_len_n, const_len, const_len_n;
	size_t pram_len, dram_len;
	u8 start_app = FT8057S_CMD_START_APP;
	int ret;

	if (!buf || len < FT8057S_FW_MIN_LEN || len > FT8057S_FW_MAX_LEN)
		return -EINVAL;

	code_len = ((u16)buf[FT8057S_APP_INFO_OFF] << 8) |
		   buf[FT8057S_APP_INFO_OFF + 1];
	code_len_n = ((u16)buf[FT8057S_APP_INFO_OFF + 2] << 8) |
		     buf[FT8057S_APP_INFO_OFF + 3];
	if ((u16)(code_len + code_len_n) != 0xFFFF)
		return -EINVAL;

	pram_len = (size_t)code_len * 2;
	if (pram_len > len)
		return -EINVAL;

	ret = ft8057s_enter_boot(ts);
	if (ret)
		return ret;

	ret = ft8057s_dpram_write(ts, 0, buf, pram_len);
	if (ret)
		return ret;

	ret = ft8057s_ecc_check(ts, buf, pram_len, 0);
	if (ret)
		return ret;

	const_len = ((u16)buf[FT8057S_APP_INFO_OFF + 8] << 8) |
		    buf[FT8057S_APP_INFO_OFF + 9];
	const_len_n = ((u16)buf[FT8057S_APP_INFO_OFF + 10] << 8) |
		      buf[FT8057S_APP_INFO_OFF + 11];
	if ((u16)(const_len + const_len_n) == 0xFFFF) {
		dram_len = (size_t)const_len * 2;
		if (pram_len + dram_len > len)
			return -EINVAL;

		ret = ft8057s_dpram_write(ts, FT8057S_DRAM_ADDR,
					  buf + pram_len, dram_len);
		if (ret)
			return ret;

		ret = ft8057s_ecc_check(ts, buf + pram_len, dram_len,
					FT8057S_DRAM_ADDR);
		if (ret)
			return ret;
	}

	ret = ft8057s_write(ts, &start_app, 1);
	if (ret)
		return ret;

	msleep(10);
	return 0;
}

static irqreturn_t ft8057s_irq(int irq, void *dev_id)
{
	struct ft8057s_ts *ts = dev_id;
	u8 buf[FT8057S_TOUCH_DATA_LEN];
	u8 etype, fnum;
	u16 seen = 0;
	int i, ret, active = 0;

	ret = ft8057s_read(ts, 0x01, buf + 1, sizeof(buf) - 1);
	if (ret) {
		dev_warn_ratelimited(&ts->spi->dev, "touch read failed: %d\n", ret);
		return IRQ_HANDLED;
	}

	if ((buf[1] == 0xEF && buf[2] == 0xEF && buf[3] == 0xEF && buf[4] == 0xEF) ||
	    (buf[1] == 0xFF && buf[2] == 0xFF && buf[3] == 0xFF && buf[4] == 0xFF)) {
		if (ts->fw)
			ft8057s_download_fw(ts, ts->fw->data, ts->fw->size);
		return IRQ_HANDLED;
	}

	etype = (buf[2] >> 4) & 0x0F;
	fnum = buf[2] & 0x0F;
	if (etype || fnum > FT8057S_MAX_POINTS)
		return IRQ_HANDLED;

	for (i = 0; i < FT8057S_MAX_POINTS; i++) {
		size_t base = i * FT8057S_ONE_TCH_LEN;
		u8 id = buf[5 + base] >> 4;
		u8 flag = buf[3 + base] >> 6;
		u32 x, y;

		if (id >= FT8057S_MAX_POINTS)
			break;
		if (seen & BIT(id))
			return IRQ_HANDLED;
		seen |= BIT(id);

		if (flag == 0 || flag == 2) {
			x = ((u32)(buf[3 + base] & 0x0F) << 8) | buf[4 + base];
			y = ((u32)(buf[5 + base] & 0x0F) << 8) | buf[6 + base];
			if (ts->hires) {
				x = (x << 3) | ((buf[7 + base] >> 4) & 0x07);
				y = (y << 3) | (buf[7 + base] & 0x07);
			}
			if (x > ts->prop.max_x || y > ts->prop.max_y)
				return IRQ_HANDLED;
			active++;
		}
	}

	if (active != fnum)
		return IRQ_HANDLED;

	for (i = 0; i < FT8057S_MAX_POINTS; i++) {
		size_t base = i * FT8057S_ONE_TCH_LEN;
		u8 id = buf[5 + base] >> 4;
		u8 flag = buf[3 + base] >> 6;
		u32 x, y;

		if (id >= FT8057S_MAX_POINTS)
			break;

		if (flag == 0 || flag == 2) {
			x = ((u32)(buf[3 + base] & 0x0F) << 8) | buf[4 + base];
			y = ((u32)(buf[5 + base] & 0x0F) << 8) | buf[6 + base];
			if (ts->hires) {
				x = (x << 3) | ((buf[7 + base] >> 4) & 0x07);
				y = (y << 3) | (buf[7 + base] & 0x07);
			}
			input_mt_slot(ts->input, id);
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
			touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
			input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR,
					 buf[8 + base] ? buf[8 + base] : 0x09);
		} else {
			input_mt_slot(ts->input, id);
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
		}
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	return IRQ_HANDLED;
}

static int ft8057s_start_locked(struct ft8057s_ts *ts)
{
	int ret;

	if (!ts->fw || !ts->panel_prepared || ts->removing)
		return 0;

	ret = ft8057s_download_fw(ts, ts->fw->data, ts->fw->size);
	if (ret) {
		dev_err(&ts->spi->dev, "firmware download failed: %d\n", ret);
		return ret;
	}

	if (!ts->irq_enabled) {
		irq_set_irqchip_state(ts->spi->irq, IRQCHIP_STATE_PENDING, false);
		ts->irq_enabled = true;
		enable_irq(ts->spi->irq);
	}

	return 0;
}

static void ft8057s_stop_locked(struct ft8057s_ts *ts)
{
	int i;

	if (ts->irq_enabled) {
		disable_irq(ts->spi->irq);
		ts->irq_enabled = false;
	}

	for (i = 0; i < FT8057S_MAX_POINTS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
}

static int ft8057s_panel_prepared(struct drm_panel_follower *follower)
{
	struct ft8057s_ts *ts = container_of(follower, struct ft8057s_ts,
					     panel_follower);
	int ret;

	mutex_lock(&ts->state_lock);
	ts->panel_prepared = true;
	ret = ft8057s_start_locked(ts);
	mutex_unlock(&ts->state_lock);

	return ret;
}

static int ft8057s_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct ft8057s_ts *ts = container_of(follower, struct ft8057s_ts,
					     panel_follower);

	mutex_lock(&ts->state_lock);
	ts->panel_prepared = false;
	ft8057s_stop_locked(ts);
	mutex_unlock(&ts->state_lock);

	return 0;
}

static const struct drm_panel_follower_funcs ft8057s_panel_follower_funcs = {
	.panel_prepared = ft8057s_panel_prepared,
	.panel_unpreparing = ft8057s_panel_unpreparing,
};

static void ft8057s_fw_cb(const struct firmware *fw, void *context)
{
	struct ft8057s_ts *ts = context;
	struct device *dev = &ts->spi->dev;

	mutex_lock(&ts->state_lock);

	if (!fw) {
		if (!ts->removing && ts->fw_retries < FT8057S_FW_RETRIES) {
			ts->fw_retries++;
			schedule_delayed_work(&ts->fw_work,
					      msecs_to_jiffies(1000));
		} else {
			dev_err(dev, "failed to load %s\n", FT8057S_FW_NAME);
		}
		goto out;
	}

	ts->fw = fw;
	if (!ts->removing)
		ft8057s_start_locked(ts);

out:
	complete_all(&ts->fw_done);
	mutex_unlock(&ts->state_lock);
}

static void ft8057s_fw_work_fn(struct work_struct *work)
{
	struct ft8057s_ts *ts = container_of(work, struct ft8057s_ts,
					    fw_work.work);
	struct device *dev = &ts->spi->dev;
	int ret;

	mutex_lock(&ts->state_lock);
	if (ts->removing) {
		mutex_unlock(&ts->state_lock);
		return;
	}

	reinit_completion(&ts->fw_done);
	ret = request_firmware_nowait(THIS_MODULE, FW_ACTION_UEVENT,
				      FT8057S_FW_NAME, dev, GFP_KERNEL,
				      ts, ft8057s_fw_cb);
	if (ret)
		complete_all(&ts->fw_done);
	mutex_unlock(&ts->state_lock);
}

static void ft8057s_release_fw(void *data)
{
	struct ft8057s_ts *ts = data;

	mutex_lock(&ts->state_lock);
	ts->removing = true;
	mutex_unlock(&ts->state_lock);

	cancel_delayed_work_sync(&ts->fw_work);
	wait_for_completion(&ts->fw_done);

	mutex_lock(&ts->state_lock);
	if (!ts->is_panel_follower) {
		ft8057s_stop_locked(ts);
	} else if (ts->irq_enabled) {
		disable_irq(ts->spi->irq);
		ts->irq_enabled = false;
	}
	release_firmware(ts->fw);
	ts->fw = NULL;
	mutex_unlock(&ts->state_lock);
}

static int ft8057s_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct ft8057s_ts *ts;
	int ret;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->tx_buf = devm_kzalloc(dev, FT8057S_BUF_LEN, GFP_KERNEL);
	ts->rx_buf = devm_kzalloc(dev, FT8057S_BUF_LEN, GFP_KERNEL);
	if (!ts->tx_buf || !ts->rx_buf)
		return -ENOMEM;

	ts->spi = spi;
	mutex_init(&ts->bus_lock);
	mutex_init(&ts->state_lock);
	init_completion(&ts->fw_done);
	INIT_DELAYED_WORK(&ts->fw_work, ft8057s_fw_work_fn);
	spi_set_drvdata(spi, ts);

	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "failed to get reset gpio\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = "FocalTech FT8057S";
	ts->input->id.bustype = BUS_SPI;

	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 5759, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 12895, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);

	touchscreen_parse_properties(ts->input, true, &ts->prop);
	ts->hires = ts->prop.max_x > 2048;

	ret = input_mt_init_slots(ts->input, FT8057S_MAX_POINTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, ft8057s_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), ts);
	if (ret)
		return ret;

	ts->is_panel_follower = drm_is_panel_follower(dev);
	ts->panel_prepared = !ts->is_panel_follower;
	if (ts->is_panel_follower) {
		ts->panel_follower.funcs = &ft8057s_panel_follower_funcs;
		ret = devm_drm_panel_add_follower(dev, &ts->panel_follower);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to add panel follower\n");
	}

	ret = request_firmware_nowait(THIS_MODULE, FW_ACTION_UEVENT,
				      FT8057S_FW_NAME, dev, GFP_KERNEL,
				      ts, ft8057s_fw_cb);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, ft8057s_release_fw, ts);
}

static const struct of_device_id ft8057s_of_match[] = {
	{ .compatible = "focaltech,ft8057s" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft8057s_of_match);

static const struct spi_device_id ft8057s_spi_id[] = {
	{ "ft8057s" },
	{ }
};
MODULE_DEVICE_TABLE(spi, ft8057s_spi_id);

static struct spi_driver ft8057s_driver = {
	.driver = {
		.name = "focaltech_ft8057s",
		.of_match_table = ft8057s_of_match,
	},
	.id_table = ft8057s_spi_id,
	.probe = ft8057s_probe,
};
module_spi_driver(ft8057s_driver);

MODULE_DESCRIPTION("FocalTech FT8057S SPI touchscreen driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(FT8057S_FW_NAME);
