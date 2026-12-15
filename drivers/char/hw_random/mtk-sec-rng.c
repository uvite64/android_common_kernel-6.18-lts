// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2022 MediaTek Inc.
 */

#include <linux/arm-smccc.h>
#include <linux/hw_random.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/string.h>

#define SMC_RET_NUM		4
#define SEC_RND_SIZE		(sizeof(u32) * SMC_RET_NUM)
#define MTK_SEC_RNG_MAGIC	0x74726e67

#define HWRNG_SMC_FAST_CALL_VAL(func_num) \
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_32, \
			   ARM_SMCCC_OWNER_SIP, (func_num))

struct mtk_sec_rng {
	const char *method;
	u16 func_num;
	struct hwrng rng;
};

static bool mtk_sec_get_rnd(struct mtk_sec_rng *priv, u32 *val)
{
	struct arm_smccc_res res;
	unsigned long fid = HWRNG_SMC_FAST_CALL_VAL(priv->func_num);

	if (!strcmp(priv->method, "smc"))
		arm_smccc_smc(fid, MTK_SEC_RNG_MAGIC, 0, 0, 0, 0, 0, 0, &res);
	else if (!strcmp(priv->method, "hvc"))
		arm_smccc_hvc(fid, MTK_SEC_RNG_MAGIC, 0, 0, 0, 0, 0, 0, &res);
	else
		return false;

	if (!res.a0 && !res.a1 && !res.a2 && !res.a3)
		return false;

	val[0] = res.a0;
	val[1] = res.a1;
	val[2] = res.a2;
	val[3] = res.a3;

	return true;
}

static int mtk_sec_rng_read(struct hwrng *rng, void *buf, size_t max, bool wait)
{
	struct mtk_sec_rng *priv = container_of(rng, struct mtk_sec_rng, rng);
	u32 val[SMC_RET_NUM];
	int retval = 0;

	while (max >= SEC_RND_SIZE) {
		if (!mtk_sec_get_rnd(priv, val))
			return retval;

		memcpy(buf, val, SEC_RND_SIZE);
		buf += SEC_RND_SIZE;
		retval += SEC_RND_SIZE;
		max -= SEC_RND_SIZE;
	}

	return retval;
}

static int mtk_sec_rng_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_sec_rng *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	ret = of_property_read_string(dev->of_node, "methods", &priv->method);
	if (ret)
		return ret;

	ret = of_property_read_u16(dev->of_node, "method-fid", &priv->func_num);
	if (ret)
		return ret;

	ret = of_property_read_u16(dev->of_node, "quality", &priv->rng.quality);
	if (ret)
		return ret;

	priv->rng.name = pdev->name;
	priv->rng.read = mtk_sec_rng_read;

	return devm_hwrng_register(dev, &priv->rng);
}

static const struct of_device_id mtk_sec_rng_match[] = {
	{ .compatible = "arm,sec-rng" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_sec_rng_match);

static struct platform_driver mtk_sec_rng_driver = {
	.probe = mtk_sec_rng_probe,
	.driver = {
		.name = "mtk-sec-rng",
		.of_match_table = mtk_sec_rng_match,
	},
};
module_platform_driver(mtk_sec_rng_driver);

MODULE_DESCRIPTION("MediaTek Secure World SMC Hardware RNG Driver");
MODULE_AUTHOR("Jackson Chang <jackson-kt.chang@mediatek.com>");
MODULE_LICENSE("GPL");
