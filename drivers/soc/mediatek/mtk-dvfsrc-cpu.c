// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2026 Iscle <albertiscle9@gmail.com>
 *
 * DRAM level requests of the CPUs, for the MediaTek DVFSRC.
 *
 * The DVFSRC raises the DRAM frequency by itself when the bus masters move a
 * lot of data. CPUs that wait for scattered reads move little, so it leaves
 * the DRAM at its lowest frequency, where each of those reads takes longest.
 * Request a DRAM level that goes with the frequencies of the CPUs instead.
 *
 * A request goes up at once, and down after the CPUs were slower for a while:
 * a change of the DRAM frequency stalls the accesses of all bus masters.
 */

#include <linux/cpufreq.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/soc/mediatek/dvfsrc.h>
#include <linux/workqueue.h>

/* How long the CPUs have to be slower before the request goes down */
#define DVFSRC_CPU_DOWN_DELAY_MS	20

struct dvfsrc_cpu_data {
	unsigned int num_levels;
	/*
	 * The highest CPU frequency for each DRAM level but the top one, in
	 * percent of the frequency range of the cluster
	 */
	const u8 *max_percent;
};

struct dvfsrc_cpu {
	struct device *dev;
	struct device *dvfsrc;
	const struct dvfsrc_cpu_data *data;
	struct notifier_block nb;
	struct delayed_work down_work;
	/* Protects everything below, and orders the requests */
	struct mutex lock;
	unsigned int level;
	bool suspended;
	/* The level that each cluster needs, by the first CPU of its policy */
	unsigned int policy_level[NR_CPUS];
	/* Whether a frequency change has set that level */
	bool policy_seen[NR_CPUS];
};

static unsigned int dvfsrc_cpu_get_level(struct dvfsrc_cpu *dc,
					 const struct cpufreq_policy *policy,
					 unsigned int freq)
{
	unsigned int min = policy->cpuinfo.min_freq;
	unsigned int max = policy->cpuinfo.max_freq;
	unsigned int percent, level;

	if (freq <= min || max <= min)
		return 0;

	percent = DIV_ROUND_UP_ULL((u64)(freq - min) * 100, max - min);

	for (level = 0; level < dc->data->num_levels - 1; level++)
		if (percent <= dc->data->max_percent[level])
			break;

	return level;
}

static unsigned int dvfsrc_cpu_get_target(struct dvfsrc_cpu *dc)
{
	unsigned int cpu, level = 0;

	for_each_possible_cpu(cpu)
		level = max(level, dc->policy_level[cpu]);

	return level;
}

static void dvfsrc_cpu_request(struct dvfsrc_cpu *dc, unsigned int level)
{
	int ret;

	lockdep_assert_held(&dc->lock);

	ret = mtk_dvfsrc_send_request(dc->dvfsrc, MTK_DVFSRC_CMD_DRAM_LEVEL, level);
	if (ret)
		dev_err_ratelimited(dc->dev, "failed to request DRAM level %u: %d\n",
				    level, ret);
	else
		dc->level = level;
}

static void dvfsrc_cpu_down_work(struct work_struct *work)
{
	struct dvfsrc_cpu *dc = container_of(to_delayed_work(work),
					     struct dvfsrc_cpu, down_work);
	unsigned int level;

	guard(mutex)(&dc->lock);

	level = dvfsrc_cpu_get_target(dc);
	if (!dc->suspended && level < dc->level)
		dvfsrc_cpu_request(dc, level);
}

static void dvfsrc_cpu_update(struct dvfsrc_cpu *dc)
{
	unsigned int level = dvfsrc_cpu_get_target(dc);

	lockdep_assert_held(&dc->lock);

	if (dc->suspended)
		return;

	if (level < dc->level) {
		/* Does not put off the work if it is pending */
		schedule_delayed_work(&dc->down_work,
				      msecs_to_jiffies(DVFSRC_CPU_DOWN_DELAY_MS));
		return;
	}

	cancel_delayed_work(&dc->down_work);
	if (level > dc->level)
		dvfsrc_cpu_request(dc, level);
}

static int dvfsrc_cpu_notifier(struct notifier_block *nb, unsigned long event,
			       void *data)
{
	struct dvfsrc_cpu *dc = container_of(nb, struct dvfsrc_cpu, nb);
	struct cpufreq_freqs *freqs = data;
	unsigned int cpu = freqs->policy->cpu;

	if (event != CPUFREQ_POSTCHANGE)
		return NOTIFY_DONE;

	guard(mutex)(&dc->lock);

	dc->policy_level[cpu] = dvfsrc_cpu_get_level(dc, freqs->policy, freqs->new);
	dc->policy_seen[cpu] = true;
	dvfsrc_cpu_update(dc);

	return NOTIFY_OK;
}

static int dvfsrc_cpu_suspend(struct device *dev)
{
	struct dvfsrc_cpu *dc = dev_get_drvdata(dev);

	scoped_guard(mutex, &dc->lock) {
		dc->suspended = true;
		dvfsrc_cpu_request(dc, 0);
	}
	cancel_delayed_work_sync(&dc->down_work);

	return 0;
}

static int dvfsrc_cpu_resume(struct device *dev)
{
	struct dvfsrc_cpu *dc = dev_get_drvdata(dev);

	guard(mutex)(&dc->lock);

	dc->suspended = false;
	dvfsrc_cpu_update(dc);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(dvfsrc_cpu_pm_ops, dvfsrc_cpu_suspend,
				dvfsrc_cpu_resume);

static int dvfsrc_cpu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dvfsrc_cpu *dc;
	unsigned int cpu;
	int ret;

	dc = devm_kzalloc(dev, sizeof(*dc), GFP_KERNEL);
	if (!dc)
		return -ENOMEM;

	dc->dev = dev;
	dc->dvfsrc = dev->parent;
	dc->data = device_get_match_data(dev);
	dc->nb.notifier_call = dvfsrc_cpu_notifier;
	INIT_DELAYED_WORK(&dc->down_work, dvfsrc_cpu_down_work);
	platform_set_drvdata(pdev, dc);

	ret = devm_mutex_init(dev, &dc->lock);
	if (ret)
		return ret;

	/* The frequencies change under the driver from here on */
	ret = cpufreq_register_notifier(&dc->nb, CPUFREQ_TRANSITION_NOTIFIER);
	if (ret)
		return dev_err_probe(dev, ret, "failed to follow the CPUs\n");

	for_each_online_cpu(cpu) {
		struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);

		if (!policy) {
			ret = dev_err_probe(dev, -EPROBE_DEFER,
					    "no cpufreq policy for CPU%u\n", cpu);
			goto err_unregister;
		}

		/*
		 * policy->cur is only updated after the notifiers: do not
		 * overwrite what they set
		 */
		scoped_guard(mutex, &dc->lock) {
			if (cpu == policy->cpu && !dc->policy_seen[cpu]) {
				dc->policy_level[cpu] =
					dvfsrc_cpu_get_level(dc, policy, policy->cur);
				dvfsrc_cpu_update(dc);
			}
		}
		cpufreq_cpu_put(policy);
	}

	return 0;

err_unregister:
	cpufreq_unregister_notifier(&dc->nb, CPUFREQ_TRANSITION_NOTIFIER);
	cancel_delayed_work_sync(&dc->down_work);
	mutex_lock(&dc->lock);
	dvfsrc_cpu_request(dc, 0);
	mutex_unlock(&dc->lock);

	return ret;
}

static void dvfsrc_cpu_remove(struct platform_device *pdev)
{
	struct dvfsrc_cpu *dc = platform_get_drvdata(pdev);

	cpufreq_unregister_notifier(&dc->nb, CPUFREQ_TRANSITION_NOTIFIER);
	dvfsrc_cpu_suspend(&pdev->dev);
}

/*
 * The lowest level only for the lowest frequency, where the CPUs are close to
 * idle, and the top one for the upper half of the range
 */
static const u8 mt6765_max_percent[] = { 0, 50 };

static const struct dvfsrc_cpu_data mt6765_data = {
	.num_levels = ARRAY_SIZE(mt6765_max_percent) + 1,
	.max_percent = mt6765_max_percent,
};

static const struct of_device_id dvfsrc_cpu_of_match[] = {
	{ .compatible = "mediatek,mt6765-dvfsrc-cpu", .data = &mt6765_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, dvfsrc_cpu_of_match);

static struct platform_driver dvfsrc_cpu_driver = {
	.probe = dvfsrc_cpu_probe,
	.remove = dvfsrc_cpu_remove,
	.driver = {
		.name = "mtk-dvfsrc-cpu",
		.of_match_table = dvfsrc_cpu_of_match,
		.pm = pm_sleep_ptr(&dvfsrc_cpu_pm_ops),
	},
};
module_platform_driver(dvfsrc_cpu_driver);

MODULE_AUTHOR("Iscle <albertiscle9@gmail.com>");
MODULE_DESCRIPTION("DRAM level requests of the CPUs for the MediaTek DVFSRC");
MODULE_LICENSE("GPL");
