// SPDX-License-Identifier: GPL-2.0-only
#include <drm/drm_panel.h>
#include <linux/completion.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define TD4160_FW_NAME			"td4160_lce_fw.img"
#define TD4160_FW_RETRIES		10

#define TD4160_IMAGE_MAGIC		0x4818472b
#define TD4160_AREA_MAGIC		0x7c05e516

#define TD4160_MSG_MARKER		0xa5
#define TD4160_MSG_PADDING		0x5a
#define TD4160_MSG_HDR_SIZE		4
#define TD4160_MIN_READ_LEN		9
#define TD4160_RD_CHUNK_SIZE		256
#define TD4160_WR_CHUNK_SIZE		256
#define TD4160_IO_BUF_LEN		512
#define TD4160_MAX_MSG_LEN		4096
#define TD4160_ROMBOOT_HDR_BYTES	14
#define TD4160_RESP_TIMEOUT_MS		3000

#define TD4160_MAX_POINTS		10
#define TD4160_REPORT_CFG_MIN_LEN	128

#define TD4160_CMD_CONTINUE_WRITE	0x01
#define TD4160_CMD_IDENTIFY		0x02
#define TD4160_CMD_RESET		0x04
#define TD4160_CMD_RUN_APP_FW		0x14
#define TD4160_CMD_RUN_BOOTLOADER_FW	0x1f
#define TD4160_CMD_GET_APP_INFO		0x20
#define TD4160_CMD_GET_TOUCH_CFG	0x25
#define TD4160_CMD_SET_TOUCH_CFG	0x26
#define TD4160_CMD_DOWNLOAD_CONFIG	0x30
#define TD4160_CMD_ROMBOOT_RUN_BL	0x42
#define TD4160_CMD_ROMBOOT_DOWNLOAD	0x45

#define TD4160_STATUS_IDLE		0x00
#define TD4160_STATUS_OK		0x01
#define TD4160_STATUS_BUSY		0x02
#define TD4160_STATUS_CONTINUED_READ	0x03
#define TD4160_STATUS_INVALID		0xff

#define TD4160_REPORT_IDENTIFY		0x10
#define TD4160_REPORT_TOUCH		0x11
#define TD4160_REPORT_STATUS		0x1b

#define TD4160_MODE_APP_FW		0x01
#define TD4160_MODE_HDL_FW		0x02
#define TD4160_MODE_ROMBOOT		0x04

#define TD4160_APP_STATUS_OK		0x00
#define TD4160_APP_STATUS_BOOTING	0x01
#define TD4160_APP_STATUS_UPDATING	0x02

#define TD4160_HDL_TOUCH_CONFIG		1
#define TD4160_HDL_DISPLAY_CONFIG	2
#define TD4160_HDL_OPEN_SHORT_CONFIG	3

enum td4160_cmd_state {
	TD4160_CMD_STATE_IDLE = 0,
	TD4160_CMD_STATE_BUSY,
	TD4160_CMD_STATE_ERROR,
};

enum td4160_touch_status {
	TD4160_TOUCH_LIFT = 0,
	TD4160_TOUCH_FINGER = 1,
	TD4160_TOUCH_GLOVED_FINGER = 2,
};

enum td4160_report_code {
	TOUCH_END = 0,
	TOUCH_FOREACH_ACTIVE_OBJECT = 1,
	TOUCH_FOREACH_OBJECT = 2,
	TOUCH_FOREACH_END = 3,
	TOUCH_PAD_TO_NEXT_BYTE = 4,
	TOUCH_TIMESTAMP = 5,
	TOUCH_OBJECT_N_INDEX = 6,
	TOUCH_OBJECT_N_CLASSIFICATION = 7,
	TOUCH_OBJECT_N_X_POSITION = 8,
	TOUCH_OBJECT_N_Y_POSITION = 9,
	TOUCH_OBJECT_N_Z = 10,
	TOUCH_OBJECT_N_X_WIDTH = 11,
	TOUCH_OBJECT_N_Y_WIDTH = 12,
	TOUCH_OBJECT_N_TX_POS = 13,
	TOUCH_OBJECT_N_RX_POS = 14,
	TOUCH_0D_BUTTONS_STATE = 15,
	TOUCH_GESTURE_ID = 16,
	TOUCH_FRAME_RATE = 17,
	TOUCH_POWER_IM = 18,
	TOUCH_CID_IM = 19,
	TOUCH_RAIL_IM = 20,
	TOUCH_CID_VARIANCE_IM = 21,
	TOUCH_NSM_FREQUENCY = 22,
	TOUCH_NSM_STATE = 23,
	TOUCH_NUM_OF_ACTIVE_OBJECTS = 24,
	TOUCH_NUM_OF_CPU_CYCLES = 25,
	TOUCH_FACE_DETECT = 26,
	TOUCH_GESTURE_DATA = 27,
	TOUCH_OBJECT_N_FORCE = 28,
	TOUCH_FINGERPRINT_AREA_MEET = 29,
	TOUCH_TUNING_GAUSSIAN_WIDTHS = 0x80,
	TOUCH_TUNING_SMALL_OBJECT_PARAMS = 0x81,
	TOUCH_TUNING_0D_BUTTONS_VARIANCE = 0x82,
	TOUCH_REPORT_PALM_DETECTED = 200,
};

struct td4160_image_header {
	__le32 magic;
	__le32 num_areas;
} __packed;

struct td4160_area_desc {
	__le32 magic;
	u8 id[16];
	__le32 flags;
	__le32 flash_addr_words;
	__le32 length;
	__le32 checksum;
} __packed;

struct td4160_fw_block {
	const u8 *data;
	u32 size;
};

struct td4160_fw_info {
	struct td4160_fw_block app_fw;
	struct td4160_fw_block app_config;
	struct td4160_fw_block disp_config;
	struct td4160_fw_block open_short_config;
};

struct td4160_id_info {
	u8 version;
	u8 mode;
	u8 part_number[16];
	__le32 build_id;
	__le16 max_write_size;
} __packed;

struct td4160_app_info {
	__le16 version;
	__le16 status;
	__le16 static_config_size;
	__le16 dynamic_config_size;
	__le16 app_config_start_block;
	__le16 app_config_size;
	__le16 max_touch_report_config_size;
	__le16 max_touch_report_payload_size;
	u8 customer_config_id[16];
	__le16 max_x;
	__le16 max_y;
	__le16 max_objects;
	__le16 num_buttons;
	__le16 num_rows;
	__le16 num_cols;
	__le16 has_hybrid_data;
	__le16 num_force_elecs;
} __packed;

struct td4160_fw_status {
	u16 invalid_static_config:1;
	u16 need_disp_config:1;
	u16 need_app_config:1;
	u16 hdl_version:4;
	u16 need_open_short_config:1;
	u16 reserved:8;
} __packed;

struct td4160_ts {
	struct spi_device *spi;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct touchscreen_properties prop;
	struct mutex bus_lock;
	struct mutex state_lock;
	struct completion fw_done;
	struct completion resp_done;
	struct completion status_done;
	struct delayed_work fw_work;
	struct work_struct recovery_work;
	struct drm_panel_follower panel_follower;
	const struct firmware *fw;
	struct td4160_fw_info fw_info;
	struct td4160_id_info id_info;
	struct td4160_app_info app_info;
	struct td4160_fw_status fw_status;
	u8 *tx_buf;
	u8 *rx_buf;
	u8 *msg_buf;
	u8 *resp_buf;
	u8 *report_cfg;
	size_t read_len;
	size_t wr_chunk_size;
	size_t resp_len;
	size_t report_cfg_len;
	u32 fw_retries;
	u8 active_cmd;
	u8 resp_code;
	enum td4160_cmd_state cmd_state;
	bool irq_enabled;
	bool is_panel_follower;
	bool panel_prepared;
	bool ready;
	bool removing;
};

static bool td4160_is_fw_mode(u8 mode)
{
	return mode == TD4160_MODE_APP_FW || mode == TD4160_MODE_HDL_FW;
}

static int td4160_spi_read(struct td4160_ts *ts, u8 *dst, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx_buf,
		.rx_buf = ts->rx_buf,
		.len = len,
	};
	int ret;

	if (!len || len > TD4160_IO_BUF_LEN)
		return -EINVAL;

	mutex_lock(&ts->bus_lock);
	memset(ts->tx_buf, 0xff, len);
	ret = spi_sync_transfer(ts->spi, &xfer, 1);
	if (!ret)
		memcpy(dst, ts->rx_buf, len);
	mutex_unlock(&ts->bus_lock);

	return ret;
}

static int td4160_spi_write(struct td4160_ts *ts, const u8 *src, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx_buf,
		.len = len,
	};
	int ret;

	if (!len || len > TD4160_IO_BUF_LEN)
		return -EINVAL;

	mutex_lock(&ts->bus_lock);
	memcpy(ts->tx_buf, src, len);
	ret = spi_sync_transfer(ts->spi, &xfer, 1);
	mutex_unlock(&ts->bus_lock);

	return ret;
}

static int td4160_continued_read(struct td4160_ts *ts, size_t total_len)
{
	size_t remaining = total_len - ts->read_len;
	size_t chunk_space = TD4160_RD_CHUNK_SIZE - 2;
	size_t offset = ts->read_len;
	u8 tmp[TD4160_RD_CHUNK_SIZE];
	int ret;

	while (remaining) {
		size_t xfer_len = min(remaining, chunk_space);

		if (xfer_len == 1) {
			ts->msg_buf[offset] = TD4160_MSG_PADDING;
			offset++;
			remaining--;
			continue;
		}

		ret = td4160_spi_read(ts, tmp, xfer_len + 2);
		if (ret)
			return ret;

		if (tmp[0] != TD4160_MSG_MARKER ||
		    tmp[1] != TD4160_STATUS_CONTINUED_READ) {
			dev_err(&ts->spi->dev,
				"unexpected continued read header: %02x %02x\n",
				tmp[0], tmp[1]);
			return -EIO;
		}

		memcpy(&ts->msg_buf[offset], &tmp[2], xfer_len);
		offset += xfer_len;
		remaining -= xfer_len;
	}

	return 0;
}

static int td4160_get_report_bits(const u8 *buf, size_t buf_len,
				  unsigned int offset, unsigned int bits,
				  u32 *val)
{
	unsigned int remaining = bits;
	unsigned int bit_off = offset % 8;
	unsigned int byte_off = offset / 8;
	u32 out = 0;

	if (!bits || bits > 32)
		return -EINVAL;

	if (offset + bits > buf_len * 8) {
		*val = 0;
		return 0;
	}

	while (remaining) {
		unsigned int avail = 8 - bit_off;
		unsigned int take = min(avail, remaining);
		u8 mask = GENMASK(take - 1, 0);
		u8 b = (buf[byte_off] >> bit_off) & mask;

		out |= (u32)b << (bits - remaining);
		bit_off = 0;
		byte_off++;
		remaining -= take;
	}

	*val = out;
	return 0;
}

static void td4160_handle_touch_report(struct td4160_ts *ts, const u8 *report,
				       size_t report_len)
{
	const u8 *cfg = ts->report_cfg;
	size_t cfg_len = ts->report_cfg_len;
	u32 x[TD4160_MAX_POINTS] = {};
	u32 y[TD4160_MAX_POINTS] = {};
	u32 w_x[TD4160_MAX_POINTS] = {};
	u32 w_y[TD4160_MAX_POINTS] = {};
	u8 status[TD4160_MAX_POINTS] = {};
	bool seen[TD4160_MAX_POINTS] = {};
	bool active_only = false;
	bool has_num_active = false;
	unsigned int active_objects = 0;
	unsigned int objects = 0;
	unsigned int end_of_foreach = 0;
	unsigned int offset = 0;
	unsigned int obj = 0;
	unsigned int next = 0;
	size_t idx = 0;
	u32 val;
	int i;

	if (!cfg || !cfg_len)
		return;

	while (idx < cfg_len) {
		u8 code = cfg[idx++];
		u8 bits;

		switch (code) {
		case TOUCH_END:
			goto report_events;
		case TOUCH_FOREACH_ACTIVE_OBJECT:
			obj = 0;
			next = idx;
			active_only = true;
			break;
		case TOUCH_FOREACH_OBJECT:
			obj = 0;
			next = idx;
			active_only = false;
			break;
		case TOUCH_FOREACH_END:
			end_of_foreach = idx;
			if (active_only) {
				if (has_num_active) {
					objects++;
					if (objects < active_objects)
						idx = next;
				} else if (offset < report_len * 8) {
					idx = next;
				}
			} else {
				obj++;
				if (obj < TD4160_MAX_POINTS)
					idx = next;
			}
			break;
		case TOUCH_PAD_TO_NEXT_BYTE:
			offset = ALIGN(offset, 8);
			break;
		case TOUCH_OBJECT_N_INDEX:
			if (idx >= cfg_len)
				return;
			bits = cfg[idx++];
			if (td4160_get_report_bits(report, report_len, offset,
						   bits, &val))
				return;
			obj = val;
			offset += bits;
			break;
		case TOUCH_OBJECT_N_CLASSIFICATION:
			if (idx >= cfg_len)
				return;
			bits = cfg[idx++];
			if (td4160_get_report_bits(report, report_len, offset,
						   bits, &val))
				return;
			if (obj < TD4160_MAX_POINTS) {
				status[obj] = val;
				seen[obj] = true;
			}
			offset += bits;
			break;
		case TOUCH_OBJECT_N_X_POSITION:
			if (idx >= cfg_len)
				return;
			bits = cfg[idx++];
			if (td4160_get_report_bits(report, report_len, offset,
						   bits, &val))
				return;
			if (obj < TD4160_MAX_POINTS)
				x[obj] = val;
			offset += bits;
			break;
		case TOUCH_OBJECT_N_Y_POSITION:
			if (idx >= cfg_len)
				return;
			bits = cfg[idx++];
			if (td4160_get_report_bits(report, report_len, offset,
						   bits, &val))
				return;
			if (obj < TD4160_MAX_POINTS)
				y[obj] = val;
			offset += bits;
			break;
		case TOUCH_OBJECT_N_X_WIDTH:
			if (idx >= cfg_len)
				return;
			bits = cfg[idx++];
			if (td4160_get_report_bits(report, report_len, offset,
						   bits, &val))
				return;
			if (obj < TD4160_MAX_POINTS)
				w_x[obj] = val;
			offset += bits;
			break;
		case TOUCH_OBJECT_N_Y_WIDTH:
			if (idx >= cfg_len)
				return;
			bits = cfg[idx++];
			if (td4160_get_report_bits(report, report_len, offset,
						   bits, &val))
				return;
			if (obj < TD4160_MAX_POINTS)
				w_y[obj] = val;
			offset += bits;
			break;
		case TOUCH_NUM_OF_ACTIVE_OBJECTS:
			if (idx >= cfg_len)
				return;
			bits = cfg[idx++];
			if (td4160_get_report_bits(report, report_len, offset,
						   bits, &val))
				return;
			active_objects = val;
			has_num_active = true;
			offset += bits;
			if (!active_objects) {
				if (!end_of_foreach)
					return;
				idx = end_of_foreach;
			}
			break;
		default:
			if (idx >= cfg_len)
				return;
			bits = cfg[idx++];
			offset += bits;
			break;
		}
	}

report_events:
	for (i = 0; i < TD4160_MAX_POINTS; i++) {
		if (!seen[i])
			continue;

		input_mt_slot(ts->input, i);
		if (status[i] == TD4160_TOUCH_FINGER ||
		    status[i] == TD4160_TOUCH_GLOVED_FINGER) {
			u32 major = (w_x[i] + w_y[i]) / 2;

			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER,
						   true);
			touchscreen_report_pos(ts->input, &ts->prop, x[i], y[i],
					       true);
			input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR,
					 major ? min_t(u32, major, 255) : 9);
		} else {
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER,
						   false);
		}
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void td4160_dispatch_message(struct td4160_ts *ts, u8 code,
				    size_t payload_len)
{
	const u8 *payload = &ts->msg_buf[TD4160_MSG_HDR_SIZE];

	if (code == TD4160_REPORT_IDENTIFY) {
		size_t copy_len = min(sizeof(ts->id_info), payload_len);
		u16 max_write;

		memcpy(&ts->id_info, payload, copy_len);
		max_write = le16_to_cpu(ts->id_info.max_write_size);
		ts->wr_chunk_size = min_t(size_t, max_write, TD4160_WR_CHUNK_SIZE);
		if (!ts->wr_chunk_size)
			ts->wr_chunk_size = max_write;

		if (ts->cmd_state == TD4160_CMD_STATE_BUSY) {
			switch (ts->active_cmd) {
			case TD4160_CMD_RESET:
			case TD4160_CMD_RUN_APP_FW:
			case TD4160_CMD_RUN_BOOTLOADER_FW:
			case TD4160_CMD_ROMBOOT_RUN_BL:
				ts->resp_code = TD4160_STATUS_OK;
				ts->resp_len = 0;
				ts->cmd_state = TD4160_CMD_STATE_IDLE;
				complete(&ts->resp_done);
				return;
			default:
				ts->cmd_state = TD4160_CMD_STATE_ERROR;
				complete(&ts->resp_done);
				return;
			}
		}

		if (ts->ready && ts->id_info.mode == TD4160_MODE_ROMBOOT) {
			ts->ready = false;
			schedule_work(&ts->recovery_work);
		}
		return;
	}

	if (code >= TD4160_REPORT_IDENTIFY) {
		if (code == TD4160_REPORT_TOUCH) {
			if (ts->ready)
				td4160_handle_touch_report(ts, payload,
							   payload_len);
		} else if (code == TD4160_REPORT_STATUS &&
			   payload_len >= sizeof(ts->fw_status)) {
			memcpy(&ts->fw_status, payload, sizeof(ts->fw_status));
			complete(&ts->status_done);
		}
		return;
	}

	if (ts->cmd_state != TD4160_CMD_STATE_BUSY)
		return;

	memcpy(ts->resp_buf, payload, payload_len);
	ts->resp_len = payload_len;
	ts->resp_code = code;
	ts->cmd_state = TD4160_CMD_STATE_IDLE;
	complete(&ts->resp_done);
}

static int td4160_read_message(struct td4160_ts *ts, bool dispatch)
{
	bool retry = true;
	size_t total_len;
	u16 payload_len;
	u8 code;
	int ret;

again:
	ret = td4160_spi_read(ts, ts->msg_buf, ts->read_len);
	if (ret) {
		if (retry) {
			retry = false;
			usleep_range(5000, 10000);
			goto again;
		}
		return ret;
	}

	if (ts->msg_buf[0] != TD4160_MSG_MARKER) {
		if (retry) {
			retry = false;
			usleep_range(5000, 10000);
			goto again;
		}
		return -ENXIO;
	}

	code = ts->msg_buf[1];
	payload_len = get_unaligned_le16(&ts->msg_buf[2]);

	if (code == TD4160_STATUS_IDLE || code == TD4160_STATUS_BUSY ||
	    code == TD4160_STATUS_CONTINUED_READ)
		return 0;

	if (code == TD4160_STATUS_INVALID) {
		if (retry) {
			retry = false;
			usleep_range(5000, 10000);
			goto again;
		}
		return -EIO;
	}

	total_len = TD4160_MSG_HDR_SIZE + payload_len + 1;
	if (total_len > TD4160_MAX_MSG_LEN)
		return -EMSGSIZE;

	if (total_len > ts->read_len) {
		if (total_len - 1 == ts->read_len) {
			ts->msg_buf[total_len - 1] = TD4160_MSG_PADDING;
		} else {
			usleep_range(5, 10);
			ret = td4160_continued_read(ts, total_len);
			if (ret)
				return ret;
		}
	}

	if (ts->msg_buf[total_len - 1] != TD4160_MSG_PADDING) {
		dev_err(&ts->spi->dev, "bad message padding: 0x%02x\n",
			ts->msg_buf[total_len - 1]);
		return -EIO;
	}

	ts->read_len = clamp_t(size_t, total_len, TD4160_MIN_READ_LEN,
			       TD4160_RD_CHUNK_SIZE);

	if (dispatch)
		td4160_dispatch_message(ts, code, payload_len);

	return code;
}

static irqreturn_t td4160_irq(int irq, void *dev_id)
{
	struct td4160_ts *ts = dev_id;
	int ret;

	ret = td4160_read_message(ts, true);
	if (ret < 0 && ts->cmd_state == TD4160_CMD_STATE_BUSY) {
		ts->cmd_state = TD4160_CMD_STATE_ERROR;
		complete(&ts->resp_done);
	}

	return IRQ_HANDLED;
}

static int td4160_send_romboot_cmd(struct td4160_ts *ts, const u8 *payload,
				   size_t len)
{
	struct spi_transfer xfer = {};
	size_t pkt_len = 3 + len;
	u8 *pkt;
	int ret;

	pkt = kzalloc(pkt_len, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;

	pkt[0] = TD4160_CMD_ROMBOOT_DOWNLOAD;
	pkt[1] = len & 0xff;
	pkt[2] = (len >> 8) & 0xff;
	memcpy(&pkt[3], payload, len);

	xfer.tx_buf = pkt;
	xfer.len = pkt_len;

	mutex_lock(&ts->bus_lock);
	ret = spi_sync_transfer(ts->spi, &xfer, 1);
	mutex_unlock(&ts->bus_lock);

	kfree(pkt);
	return ret;
}

static int td4160_send_cmd(struct td4160_ts *ts, u8 cmd, const u8 *payload,
			   size_t len, u8 *resp, size_t *resp_len)
{
	size_t remaining = len + 2;
	size_t chunk_space;
	size_t chunks;
	size_t idx;
	unsigned long timeout;
	int ret;

	reinit_completion(&ts->resp_done);
	ts->active_cmd = cmd;
	ts->cmd_state = TD4160_CMD_STATE_BUSY;

	if (cmd == TD4160_CMD_ROMBOOT_DOWNLOAD) {
		ret = td4160_send_romboot_cmd(ts, payload, len);
		if (ret)
			goto err_out;
	} else {
		u8 pkt[TD4160_IO_BUF_LEN];

		chunk_space = ts->wr_chunk_size ? ts->wr_chunk_size - 1 :
						  remaining;
		chunk_space = min_t(size_t, chunk_space,
				    TD4160_IO_BUF_LEN - 1);
		chunks = DIV_ROUND_UP(remaining, chunk_space);

		for (idx = 0; idx < chunks; idx++) {
			size_t xfer_len = min(remaining, chunk_space);

			if (idx == 0) {
				pkt[0] = cmd;
				pkt[1] = len & 0xff;
				pkt[2] = (len >> 8) & 0xff;
				if (xfer_len > 2 && payload)
					memcpy(&pkt[3], payload, xfer_len - 2);
			} else {
				pkt[0] = TD4160_CMD_CONTINUE_WRITE;
				memcpy(&pkt[1],
				       &payload[idx * chunk_space - 2],
				       xfer_len);
			}

			ret = td4160_spi_write(ts, pkt, xfer_len + 1);
			if (ret)
				goto err_out;

			remaining -= xfer_len;
			if (chunks > 1)
				usleep_range(500, 1000);
		}
	}

	timeout = wait_for_completion_timeout(&ts->resp_done,
					      msecs_to_jiffies(TD4160_RESP_TIMEOUT_MS));
	if (!timeout) {
		ret = -ETIMEDOUT;
		goto err_out;
	}

	if (ts->cmd_state != TD4160_CMD_STATE_IDLE ||
	    ts->resp_code != TD4160_STATUS_OK) {
		ret = -EIO;
		goto err_out;
	}

	if (resp && resp_len) {
		size_t copy = min(*resp_len, ts->resp_len);

		memcpy(resp, ts->resp_buf, copy);
		*resp_len = copy;
	} else if (resp_len) {
		*resp_len = ts->resp_len;
	}

	ts->active_cmd = 0;
	return 0;

err_out:
	ts->active_cmd = 0;
	ts->cmd_state = TD4160_CMD_STATE_IDLE;
	return ret;
}

static int td4160_parse_fw_image(struct td4160_ts *ts, const struct firmware *fw)
{
	const struct td4160_image_header *hdr;
	struct td4160_fw_info info = {};
	u32 num_areas;
	u32 i;

	if (fw->size < sizeof(*hdr))
		return -EINVAL;

	hdr = (const struct td4160_image_header *)fw->data;
	if (le32_to_cpu(hdr->magic) != TD4160_IMAGE_MAGIC)
		return -EINVAL;

	num_areas = le32_to_cpu(hdr->num_areas);
	if (sizeof(*hdr) + (size_t)num_areas * sizeof(u32) > fw->size)
		return -EINVAL;

	for (i = 0; i < num_areas; i++) {
		const struct td4160_area_desc *desc;
		const u8 *content;
		u32 addr;
		u32 length;
		u32 checksum;

		addr = get_unaligned_le32(fw->data + sizeof(*hdr) + i * 4);
		if ((size_t)addr + sizeof(*desc) > fw->size)
			return -EINVAL;

		desc = (const struct td4160_area_desc *)(fw->data + addr);
		if (le32_to_cpu(desc->magic) != TD4160_AREA_MAGIC)
			continue;

		length = le32_to_cpu(desc->length);
		if ((size_t)addr + sizeof(*desc) + length > fw->size)
			return -EINVAL;

		content = fw->data + addr + sizeof(*desc);
		checksum = le32_to_cpu(desc->checksum);
		if ((crc32(~0U, content, length) ^ ~0U) != checksum)
			return -EINVAL;

		if (!strncmp(desc->id, "ROMBOOT_APP_CODE", 16)) {
			info.app_fw.data = content;
			info.app_fw.size = length;
		} else if (!strncmp(desc->id, "APP_CONFIG", 10)) {
			info.app_config.data = content;
			info.app_config.size = length;
		} else if (!strncmp(desc->id, "DISPLAY", 7)) {
			info.disp_config.data = content;
			info.disp_config.size = length;
		} else if (!strncmp(desc->id, "OPEN_SHORT", 10)) {
			info.open_short_config.data = content;
			info.open_short_config.size = length;
		}
	}

	if (!info.app_fw.size || !info.app_config.size || !info.disp_config.size)
		return -EINVAL;

	ts->fw_info = info;
	return 0;
}

static int td4160_download_config_block(struct td4160_ts *ts, u8 area_type,
					const struct td4160_fw_block *blk,
					size_t pad)
{
	size_t resp_len = sizeof(ts->fw_status);
	size_t pkt_len = 2 + blk->size + pad;
	u8 *buf;
	int ret;

	buf = kzalloc(pkt_len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	buf[0] = (ts->fw_status.hdl_version == 2) ? 2 : 1;
	buf[1] = area_type;
	memcpy(&buf[2], blk->data, blk->size);

	ret = td4160_send_cmd(ts, TD4160_CMD_DOWNLOAD_CONFIG, buf, pkt_len,
			      (u8 *)&ts->fw_status, &resp_len);
	kfree(buf);
	if (ret)
		return ret;

	if (resp_len < sizeof(ts->fw_status))
		return -EIO;

	return 0;
}

static int td4160_download_romboot(struct td4160_ts *ts)
{
	const struct td4160_fw_block *fw_blk = &ts->fw_info.app_fw;
	size_t dl_len = TD4160_ROMBOOT_HDR_BYTES + fw_blk->size;
	u8 *dl_buf;
	int ret;

	msleep(50);

	dl_buf = kzalloc(dl_len, GFP_KERNEL);
	if (!dl_buf)
		return -ENOMEM;

	dl_buf[0] = (fw_blk->size >> 16) & 0xff;
	memcpy(&dl_buf[TD4160_ROMBOOT_HDR_BYTES], fw_blk->data, fw_blk->size);

	reinit_completion(&ts->status_done);

	ret = td4160_send_cmd(ts, TD4160_CMD_ROMBOOT_DOWNLOAD, dl_buf, dl_len,
			      NULL, NULL);
	kfree(dl_buf);
	if (ret)
		return ret;

	ret = td4160_send_cmd(ts, TD4160_CMD_ROMBOOT_RUN_BL, NULL, 0,
			      NULL, NULL);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&ts->status_done,
					 msecs_to_jiffies(TD4160_RESP_TIMEOUT_MS)))
		return -ETIMEDOUT;

	while (ts->fw_status.need_app_config ||
	       ts->fw_status.need_disp_config ||
	       (ts->fw_status.need_open_short_config &&
		ts->fw_info.open_short_config.size)) {
		if (ts->fw_status.need_app_config) {
			size_t pad = (8 - (ts->fw_info.app_config.size % 8)) % 8;

			ret = td4160_download_config_block(ts,
							   TD4160_HDL_TOUCH_CONFIG,
							   &ts->fw_info.app_config,
							   pad);
		} else if (ts->fw_status.need_disp_config) {
			ret = td4160_download_config_block(ts,
							   TD4160_HDL_DISPLAY_CONFIG,
							   &ts->fw_info.disp_config,
							   0);
		} else {
			ret = td4160_download_config_block(ts,
							   TD4160_HDL_OPEN_SHORT_CONFIG,
							   &ts->fw_info.open_short_config,
							   0);
		}
		if (ret)
			return ret;
	}

	return 0;
}

static int td4160_configure_touch(struct td4160_ts *ts)
{
	static const u8 report_layout[] = {
		TOUCH_REPORT_PALM_DETECTED, 8,
		TOUCH_FOREACH_ACTIVE_OBJECT,
		TOUCH_OBJECT_N_INDEX, 4,
		TOUCH_OBJECT_N_CLASSIFICATION, 4,
		TOUCH_OBJECT_N_X_POSITION, 16,
		TOUCH_OBJECT_N_Y_POSITION, 16,
		TOUCH_OBJECT_N_X_WIDTH, 16,
		TOUCH_OBJECT_N_Y_WIDTH, 16,
		TOUCH_OBJECT_N_Z, 16,
		TOUCH_FOREACH_END,
		TOUCH_END,
	};
	size_t resp_len;
	size_t cfg_len;
	u8 *cfg_buf;
	int i, ret;

	resp_len = sizeof(ts->id_info);
	ret = td4160_send_cmd(ts, TD4160_CMD_IDENTIFY, NULL, 0,
			      (u8 *)&ts->id_info, &resp_len);
	if (ret)
		return ret;

	if (!td4160_is_fw_mode(ts->id_info.mode))
		return -EIO;

	for (i = 0; i < 10; i++) {
		u16 app_status;

		resp_len = sizeof(ts->app_info);
		ret = td4160_send_cmd(ts, TD4160_CMD_GET_APP_INFO, NULL, 0,
				      (u8 *)&ts->app_info, &resp_len);
		if (ret)
			return ret;

		app_status = le16_to_cpu(ts->app_info.status);
		if (app_status == TD4160_APP_STATUS_OK)
			break;
		if (app_status != TD4160_APP_STATUS_BOOTING &&
		    app_status != TD4160_APP_STATUS_UPDATING)
			return -EIO;
		msleep(100);
	}

	if (le16_to_cpu(ts->app_info.status) != TD4160_APP_STATUS_OK)
		return -ETIMEDOUT;

	cfg_len = le16_to_cpu(ts->app_info.max_touch_report_config_size);
	if (cfg_len < TD4160_REPORT_CFG_MIN_LEN || cfg_len > TD4160_MAX_MSG_LEN)
		return -EINVAL;

	cfg_buf = kzalloc(cfg_len, GFP_KERNEL);
	if (!cfg_buf)
		return -ENOMEM;

	memcpy(cfg_buf, report_layout, sizeof(report_layout));
	ret = td4160_send_cmd(ts, TD4160_CMD_SET_TOUCH_CFG, cfg_buf, cfg_len,
			      NULL, NULL);
	kfree(cfg_buf);
	if (ret)
		return ret;

	resp_len = TD4160_MAX_MSG_LEN;
	ret = td4160_send_cmd(ts, TD4160_CMD_GET_TOUCH_CFG, NULL, 0,
			      ts->report_cfg, &resp_len);
	if (ret)
		return ret;

	ts->report_cfg_len = resp_len;
	return 0;
}

static int td4160_detect_sensor(struct td4160_ts *ts)
{
	int i, ret;

	ts->read_len = TD4160_MIN_READ_LEN;
	ts->wr_chunk_size = 0;

	for (i = 0; i < 3; i++) {
		ret = td4160_read_message(ts, false);
		if (ret == TD4160_REPORT_IDENTIFY) {
			size_t len = min_t(size_t, sizeof(ts->id_info),
					   get_unaligned_le16(&ts->msg_buf[2]));

			memcpy(&ts->id_info,
			       &ts->msg_buf[TD4160_MSG_HDR_SIZE], len);
			return 0;
		}
		msleep(20);
	}

	return -ENODEV;
}

static void td4160_reset(struct td4160_ts *ts)
{
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	msleep(20);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(200);
}

static int td4160_start_locked(struct td4160_ts *ts)
{
	int ret;

	if (!ts->fw || !ts->panel_prepared || ts->removing)
		return 0;

	if (ts->irq_enabled) {
		disable_irq(ts->spi->irq);
		ts->irq_enabled = false;
	}
	ts->ready = false;

	td4160_reset(ts);

	ret = td4160_detect_sensor(ts);
	if (ret) {
		dev_err(&ts->spi->dev, "sensor detection failed: %d\n", ret);
		return ret;
	}

	if (!ts->irq_enabled) {
		ts->irq_enabled = true;
		enable_irq(ts->spi->irq);
	}

	if (ts->id_info.mode == TD4160_MODE_ROMBOOT) {
		ret = td4160_download_romboot(ts);
		if (ret) {
			dev_err(&ts->spi->dev, "firmware download failed: %d\n",
				ret);
			goto err_disable_irq;
		}
	} else if (!td4160_is_fw_mode(ts->id_info.mode)) {
		ret = -EIO;
		goto err_disable_irq;
	}

	ret = td4160_configure_touch(ts);
	if (ret) {
		dev_err(&ts->spi->dev, "touch configuration failed: %d\n", ret);
		goto err_disable_irq;
	}

	ts->ready = true;
	return 0;

err_disable_irq:
	if (ts->irq_enabled) {
		disable_irq(ts->spi->irq);
		ts->irq_enabled = false;
	}
	return ret;
}

static void td4160_stop_locked(struct td4160_ts *ts)
{
	int i;

	ts->ready = false;

	if (ts->irq_enabled) {
		disable_irq(ts->spi->irq);
		ts->irq_enabled = false;
	}

	for (i = 0; i < TD4160_MAX_POINTS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
}

static void td4160_recovery_work(struct work_struct *work)
{
	struct td4160_ts *ts = container_of(work, struct td4160_ts,
					    recovery_work);

	mutex_lock(&ts->state_lock);
	td4160_start_locked(ts);
	mutex_unlock(&ts->state_lock);
}

static int td4160_panel_prepared(struct drm_panel_follower *follower)
{
	struct td4160_ts *ts = container_of(follower, struct td4160_ts,
					    panel_follower);
	int ret;

	mutex_lock(&ts->state_lock);
	ts->panel_prepared = true;
	ret = td4160_start_locked(ts);
	mutex_unlock(&ts->state_lock);

	return ret;
}

static int td4160_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct td4160_ts *ts = container_of(follower, struct td4160_ts,
					    panel_follower);

	mutex_lock(&ts->state_lock);
	ts->panel_prepared = false;
	td4160_stop_locked(ts);
	mutex_unlock(&ts->state_lock);

	return 0;
}

static const struct drm_panel_follower_funcs td4160_panel_follower_funcs = {
	.panel_prepared = td4160_panel_prepared,
	.panel_unpreparing = td4160_panel_unpreparing,
};

static void td4160_fw_cb(const struct firmware *fw, void *context)
{
	struct td4160_ts *ts = context;
	struct device *dev = &ts->spi->dev;
	int ret;

	mutex_lock(&ts->state_lock);

	if (!fw) {
		if (!ts->removing && ts->fw_retries < TD4160_FW_RETRIES) {
			ts->fw_retries++;
			schedule_delayed_work(&ts->fw_work,
					      msecs_to_jiffies(1000));
		} else {
			dev_err(dev, "failed to load %s\n", TD4160_FW_NAME);
		}
		goto out;
	}

	ret = td4160_parse_fw_image(ts, fw);
	if (ret) {
		dev_err(dev, "invalid firmware image %s: %d\n",
			TD4160_FW_NAME, ret);
		release_firmware(fw);
		goto out;
	}

	ts->fw = fw;
	if (!ts->removing)
		td4160_start_locked(ts);

out:
	complete_all(&ts->fw_done);
	mutex_unlock(&ts->state_lock);
}

static void td4160_fw_work_fn(struct work_struct *work)
{
	struct td4160_ts *ts = container_of(work, struct td4160_ts,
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
				      TD4160_FW_NAME, dev, GFP_KERNEL,
				      ts, td4160_fw_cb);
	if (ret)
		complete_all(&ts->fw_done);
	mutex_unlock(&ts->state_lock);
}

static void td4160_release_fw(void *data)
{
	struct td4160_ts *ts = data;

	mutex_lock(&ts->state_lock);
	ts->removing = true;
	mutex_unlock(&ts->state_lock);

	cancel_delayed_work_sync(&ts->fw_work);
	wait_for_completion(&ts->fw_done);

	mutex_lock(&ts->state_lock);
	if (ts->irq_enabled) {
		disable_irq(ts->spi->irq);
		ts->irq_enabled = false;
	}
	ts->ready = false;
	mutex_unlock(&ts->state_lock);

	cancel_work_sync(&ts->recovery_work);

	mutex_lock(&ts->state_lock);
	if (!ts->is_panel_follower)
		td4160_stop_locked(ts);
	release_firmware(ts->fw);
	ts->fw = NULL;
	mutex_unlock(&ts->state_lock);
}

static int td4160_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct td4160_ts *ts;
	int ret;

	spi->mode = SPI_MODE_3;
	spi->bits_per_word = 8;
	if (!spi->cs_setup.value) {
		spi->cs_setup.value = 5;
		spi->cs_setup.unit = SPI_DELAY_UNIT_USECS;
	}
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->tx_buf = devm_kzalloc(dev, TD4160_IO_BUF_LEN, GFP_KERNEL);
	ts->rx_buf = devm_kzalloc(dev, TD4160_IO_BUF_LEN, GFP_KERNEL);
	ts->msg_buf = devm_kzalloc(dev, TD4160_MAX_MSG_LEN, GFP_KERNEL);
	ts->resp_buf = devm_kzalloc(dev, TD4160_MAX_MSG_LEN, GFP_KERNEL);
	ts->report_cfg = devm_kzalloc(dev, TD4160_MAX_MSG_LEN, GFP_KERNEL);
	if (!ts->tx_buf || !ts->rx_buf || !ts->msg_buf || !ts->resp_buf ||
	    !ts->report_cfg)
		return -ENOMEM;

	ts->spi = spi;
	ts->read_len = TD4160_MIN_READ_LEN;
	mutex_init(&ts->bus_lock);
	mutex_init(&ts->state_lock);
	init_completion(&ts->fw_done);
	init_completion(&ts->resp_done);
	init_completion(&ts->status_done);
	INIT_DELAYED_WORK(&ts->fw_work, td4160_fw_work_fn);
	INIT_WORK(&ts->recovery_work, td4160_recovery_work);
	spi_set_drvdata(spi, ts);

	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "failed to get reset gpio\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = "OmniVision TD4160";
	ts->input->id.bustype = BUS_SPI;

	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 5759, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 12895, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);

	touchscreen_parse_properties(ts->input, true, &ts->prop);

	ret = input_mt_init_slots(ts->input, TD4160_MAX_POINTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, td4160_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), ts);
	if (ret)
		return ret;

	ts->is_panel_follower = drm_is_panel_follower(dev);
	ts->panel_prepared = !ts->is_panel_follower;
	if (ts->is_panel_follower) {
		ts->panel_follower.funcs = &td4160_panel_follower_funcs;
		ret = devm_drm_panel_add_follower(dev, &ts->panel_follower);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to add panel follower\n");
	}

	ret = request_firmware_nowait(THIS_MODULE, FW_ACTION_UEVENT,
				      TD4160_FW_NAME, dev, GFP_KERNEL,
				      ts, td4160_fw_cb);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, td4160_release_fw, ts);
}

static const struct of_device_id td4160_of_match[] = {
	{ .compatible = "omnivision,td4160" },
	{ }
};
MODULE_DEVICE_TABLE(of, td4160_of_match);

static const struct spi_device_id td4160_spi_id[] = {
	{ "td4160" },
	{ }
};
MODULE_DEVICE_TABLE(spi, td4160_spi_id);

static struct spi_driver td4160_driver = {
	.driver = {
		.name = "omnivision_td4160",
		.of_match_table = td4160_of_match,
	},
	.id_table = td4160_spi_id,
	.probe = td4160_probe,
};
module_spi_driver(td4160_driver);

MODULE_DESCRIPTION("OmniVision TD4160 SPI touchscreen driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(TD4160_FW_NAME);
