// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fuel gauge of the MediaTek MT6357 PMIC
 *
 * The gauge measures the current through the sense resistor in series
 * with the battery and integrates it in a coulomb counter. The PMIC's
 * auxiliary ADC measures the battery voltage, and through a thermistor
 * the battery temperature.
 *
 * The state of charge follows the counter from an anchor: the last state
 * kept in the RTC when the battery has stayed connected, otherwise the
 * open-circuit voltage of the battery, estimated from its voltage and
 * current. The end of charge, which the charger reports, and the minimum
 * voltage of the battery anchor it again at 100 and 0 %. The charge that
 * flows from one to the other is the capacity of the battery, which is
 * kept in the RTC too.
 *
 * Copyright (c) 2026 Iscle <albertiscle9@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#define MT6357_FG_ON			BIT(0)

#define MT6357_FG_SW_READ_PRE		BIT(0)
#define MT6357_FG_SW_CLEAR		BIT(3)
#define MT6357_FG_LATCHDATA_ST		BIT(15)

#define MT6357_FGADC_DIG_CK_PDN		BIT(3)
#define MT6357_FGADC_ANA_CK_PDN		BIT(4)

#define MT6357_BATON_UNDET		BIT(1)

/*
 * One step of the current reading is 3.14331 uV across the sense
 * resistor. The counter adds up 16 readings a second, and its 35 bits
 * are compared with the thresholds without their 3 lowest bits. The
 * time counter counts half seconds.
 */
#define MT6357_FG_CURRENT_NV_MOHM	3143310LL
#define MT6357_FG_COUNTS_PER_SEC	16
#define MT6357_FG_CAR_BITS		35
#define MT6357_FG_CARTH_SHIFT		3
#define MT6357_FG_NTER_BITS		33
#define MT6357_FG_NTER_PER_SEC		2

#define MT6357_FG_POLL_US		50
#define MT6357_FG_LATCH_TIMEOUT_US	10000

/* The state kept in the RTC: a valid bit and a value */
#define MT6357_FG_NVMEM_VALID		BIT(7)
#define MT6357_FG_NVMEM_VALUE		GENMASK(6, 0)

/* The learnt capacity, in % of the design capacity, must be within these */
#define MT6357_FG_CAPACITY_MIN		50
#define MT6357_FG_CAPACITY_MAX		120

/* How far the kept state of charge may be from the voltage's, in % */
#define MT6357_FG_KEPT_SOC_MAX_ERROR	15

#define MT6357_FG_OCV_SAMPLES		8

#define MT6357_FG_POLL_TIME		(60 * HZ)
#define MT6357_FG_LOW_POLL_TIME		(10 * HZ)
#define MT6357_FG_LOW_SAMPLES		3

enum mt6357_fg_anchor {
	MT6357_FG_ANCHOR_NONE,
	MT6357_FG_ANCHOR_EMPTY,
	MT6357_FG_ANCHOR_FULL,
};

struct mt6357_fg_sample {
	s64 car;		/* coulomb counter */
	u64 nter;		/* time counter */
	int current_ua;
};

struct mt6357_fg {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply_battery_info *info;
	struct iio_channel *voltage;
	struct iio_channel *temperature;
	struct nvmem_cell *soc_cell;
	struct nvmem_cell *capacity_cell;
	struct delayed_work work;
	int irq_high;
	int irq_low;
	u32 r_sense_uohm;

	/* Protects the hardware sequences and everything below */
	struct mutex lock;

	int design_uah;
	int full_uah;

	/* The charge at the anchor, and the counter there */
	int anchor_uah;
	s64 anchor_car;

	/* The counter at the last end of charge or empty battery */
	enum mt6357_fg_anchor last_end;
	s64 last_end_car;

	/* Whether the battery has reached the end of charge on this supply */
	bool full_on_supply;
	/* Whether the battery has reached its minimum voltage since charged */
	bool empty;
	/* Whether the state is known */
	bool ready;

	struct mt6357_fg_sample last;
	int current_avg_ua;
	int capacity;
	int status;
	int low_samples;
};

static int mt6357_fg_current_ua(struct mt6357_fg *fg, s16 raw)
{
	return div_s64(raw * MT6357_FG_CURRENT_NV_MOHM, fg->r_sense_uohm);
}

static int mt6357_fg_car_to_uah(struct mt6357_fg *fg, s64 car)
{
	return div_s64(car * MT6357_FG_CURRENT_NV_MOHM,
		       (s64)fg->r_sense_uohm * MT6357_FG_COUNTS_PER_SEC * 3600);
}

static s64 mt6357_fg_uah_to_car(struct mt6357_fg *fg, int uah)
{
	return div_s64((s64)uah * fg->r_sense_uohm *
		       MT6357_FG_COUNTS_PER_SEC * 3600,
		       MT6357_FG_CURRENT_NV_MOHM);
}

/*
 * The counters and the current are read from a copy that the gauge
 * latches on request, so that their halves belong together.
 */
static int mt6357_fg_unlatch(struct mt6357_fg *fg)
{
	unsigned int val;
	int ret;

	ret = regmap_set_bits(fg->regmap, MT6357_FGADC_CON1,
			      MT6357_FG_SW_CLEAR);
	if (ret)
		return ret;

	ret = regmap_clear_bits(fg->regmap, MT6357_FGADC_CON1,
				MT6357_FG_SW_READ_PRE);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(fg->regmap, MT6357_FGADC_CON1, val,
				       !(val & MT6357_FG_LATCHDATA_ST),
				       MT6357_FG_POLL_US,
				       MT6357_FG_LATCH_TIMEOUT_US);
	if (ret)
		return ret;

	return regmap_clear_bits(fg->regmap, MT6357_FGADC_CON1,
				 MT6357_FG_SW_CLEAR);
}

static int mt6357_fg_read_sample(struct mt6357_fg *fg,
				 struct mt6357_fg_sample *sample)
{
	unsigned int val, cur;
	u16 car[3], nter[3];
	int ret;

	lockdep_assert_held(&fg->lock);

	ret = regmap_set_bits(fg->regmap, MT6357_FGADC_CON1,
			      MT6357_FG_SW_READ_PRE);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(fg->regmap, MT6357_FGADC_CON1, val,
				       val & MT6357_FG_LATCHDATA_ST,
				       MT6357_FG_POLL_US,
				       MT6357_FG_LATCH_TIMEOUT_US);
	if (ret)
		goto unlatch;

	ret = regmap_bulk_read(fg->regmap, MT6357_FGADC_CAR_CON0, car, 3);
	if (ret)
		goto unlatch;

	ret = regmap_bulk_read(fg->regmap, MT6357_FGADC_NTER_CON0, nter, 3);
	if (ret)
		goto unlatch;

	ret = regmap_read(fg->regmap, MT6357_FGADC_CUR_CON0, &cur);

unlatch:
	if (mt6357_fg_unlatch(fg) && !ret)
		ret = -ETIMEDOUT;
	if (ret)
		return ret;

	sample->car = sign_extend64((u64)car[2] << 32 | (u32)car[1] << 16 | car[0],
				    MT6357_FG_CAR_BITS - 1);
	sample->nter = ((u64)nter[2] << 32 | (u32)nter[1] << 16 | nter[0]) &
		       GENMASK_ULL(MT6357_FG_NTER_BITS - 1, 0);
	sample->current_ua = mt6357_fg_current_ua(fg, (s16)cur);

	return 0;
}

static int mt6357_fg_voltage_uv(struct mt6357_fg *fg, int *uv)
{
	return iio_read_channel_processed_scale(fg->voltage, uv, 1000);
}

/* In degrees Celsius, as the battery information has it */
static int mt6357_fg_temp(struct mt6357_fg *fg, int *temp)
{
	int ret, mdegc;

	if (!fg->temperature)
		return -ENODATA;

	ret = iio_read_channel_processed(fg->temperature, &mdegc);
	if (ret)
		return ret;

	*temp = DIV_ROUND_CLOSEST(mdegc, 1000);

	return 0;
}

static int mt6357_fg_internal_resistance_uohm(struct mt6357_fg *fg)
{
	struct power_supply_battery_info *info = fg->info;
	int temp, percent;

	if (info->factory_internal_resistance_uohm <= 0)
		return 0;

	if (!info->resist_table || mt6357_fg_temp(fg, &temp))
		return info->factory_internal_resistance_uohm;

	percent = power_supply_temp2resist_simple(info->resist_table,
						  info->resist_table_size,
						  temp);

	return info->factory_internal_resistance_uohm / 100 * percent;
}

/*
 * The open-circuit voltage is the battery voltage without the drop
 * that the current makes across the internal resistance: the current
 * is positive when it charges the battery.
 */
static int mt6357_fg_ocv_uv(struct mt6357_fg *fg, int voltage_uv,
			    int current_ua)
{
	s64 drop = div_s64((s64)current_ua *
			   mt6357_fg_internal_resistance_uohm(fg), 1000000);

	return voltage_uv - drop;
}

static int mt6357_fg_ocv_to_capacity(struct mt6357_fg *fg, int ocv_uv)
{
	int temp, capacity;

	if (mt6357_fg_temp(fg, &temp))
		temp = 25;

	capacity = power_supply_batinfo_ocv2cap(fg->info, ocv_uv, temp);
	if (capacity < 0)
		return capacity;

	return clamp(capacity, 0, 100);
}

static int mt6357_fg_estimate_capacity(struct mt6357_fg *fg)
{
	struct mt6357_fg_sample sample;
	int i, ret, uv;
	s64 ocv = 0;

	for (i = 0; i < MT6357_FG_OCV_SAMPLES; i++) {
		ret = mt6357_fg_read_sample(fg, &sample);
		if (ret)
			return ret;

		ret = mt6357_fg_voltage_uv(fg, &uv);
		if (ret)
			return ret;

		ocv += mt6357_fg_ocv_uv(fg, uv, sample.current_ua);
	}

	return mt6357_fg_ocv_to_capacity(fg,
			div_s64(ocv, MT6357_FG_OCV_SAMPLES));
}

static int mt6357_fg_read_kept(struct nvmem_cell *cell)
{
	size_t len;
	u8 *buf;
	int val;

	if (!cell)
		return -ENOENT;

	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	if (len == 1 && (buf[0] & MT6357_FG_NVMEM_VALID))
		val = FIELD_GET(MT6357_FG_NVMEM_VALUE, buf[0]);
	else
		val = -ENODATA;

	kfree(buf);

	return val;
}

static void mt6357_fg_keep(struct mt6357_fg *fg, struct nvmem_cell *cell,
			   int val)
{
	u8 buf = MT6357_FG_NVMEM_VALID | FIELD_PREP(MT6357_FG_NVMEM_VALUE, val);
	int ret;

	if (!cell)
		return;

	ret = nvmem_cell_write(cell, &buf, sizeof(buf));
	if (ret < 0)
		dev_warn(fg->dev, "failed to keep the state: %d\n", ret);
}

static void mt6357_fg_set_anchor(struct mt6357_fg *fg, int uah, s64 car)
{
	fg->anchor_uah = uah;
	fg->anchor_car = car;
}

static int mt6357_fg_charge_uah(struct mt6357_fg *fg, s64 car)
{
	return fg->anchor_uah + mt6357_fg_car_to_uah(fg, car - fg->anchor_car);
}

/*
 * The end of charge and the empty battery are known states of charge.
 * When the battery goes from one to the other, the charge that flows
 * in between is its capacity.
 */
static void mt6357_fg_reach_end(struct mt6357_fg *fg,
				enum mt6357_fg_anchor end, s64 car)
{
	int capacity_uah, percent;

	if (fg->last_end != MT6357_FG_ANCHOR_NONE && fg->last_end != end) {
		capacity_uah = abs(mt6357_fg_car_to_uah(fg,
						car - fg->last_end_car));
		percent = DIV_S64_ROUND_CLOSEST(capacity_uah * 100LL,
						fg->design_uah);

		if (percent >= MT6357_FG_CAPACITY_MIN &&
		    percent <= MT6357_FG_CAPACITY_MAX) {
			fg->full_uah = capacity_uah;
			mt6357_fg_keep(fg, fg->capacity_cell, percent);
			dev_info(fg->dev, "battery capacity: %d uAh\n",
				 capacity_uah);
		}
	}

	fg->last_end = end;
	fg->last_end_car = car;

	mt6357_fg_set_anchor(fg, end == MT6357_FG_ANCHOR_FULL ?
				 fg->full_uah : 0, car);
}

static int mt6357_fg_supplier_status(struct mt6357_fg *fg)
{
	union power_supply_propval val;

	if (power_supply_get_property_from_supplier(fg->psy,
						    POWER_SUPPLY_PROP_STATUS,
						    &val))
		return POWER_SUPPLY_STATUS_UNKNOWN;

	return val.intval;
}

static int mt6357_fg_status(struct mt6357_fg *fg, int current_ua)
{
	int status = mt6357_fg_supplier_status(fg);

	if (status != POWER_SUPPLY_STATUS_UNKNOWN)
		return status;

	if (power_supply_am_i_supplied(fg->psy) > 0)
		return current_ua > 0 ? POWER_SUPPLY_STATUS_CHARGING :
					POWER_SUPPLY_STATUS_NOT_CHARGING;

	return POWER_SUPPLY_STATUS_DISCHARGING;
}

/* The counter thresholds wake the system up after every 1 % of charge */
static int mt6357_fg_set_thresholds(struct mt6357_fg *fg, s64 car)
{
	s64 step = mt6357_fg_uah_to_car(fg, fg->full_uah / 100);
	s32 low = clamp_t(s64, (car - step) >> MT6357_FG_CARTH_SHIFT,
			  S32_MIN, S32_MAX);
	s32 high = clamp_t(s64, (car + step) >> MT6357_FG_CARTH_SHIFT,
			   S32_MIN, S32_MAX);
	u16 regs[] = { lower_16_bits(low), upper_16_bits(low),
		       lower_16_bits(high), upper_16_bits(high) };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = regmap_write(fg->regmap,
				   MT6357_FGADC_CARTH_CON0 + i * sizeof(u16),
				   regs[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static int mt6357_fg_update(struct mt6357_fg *fg)
{
	struct mt6357_fg_sample sample;
	int ret, uv, charge_uah, capacity, status;
	s64 dt;

	lockdep_assert_held(&fg->lock);

	ret = mt6357_fg_read_sample(fg, &sample);
	if (ret)
		return ret;

	ret = mt6357_fg_voltage_uv(fg, &uv);
	if (ret)
		return ret;

	/* The average current since the last update */
	dt = (sample.nter - fg->last.nter) &
	     GENMASK_ULL(MT6357_FG_NTER_BITS - 1, 0);
	if (dt > 0)
		fg->current_avg_ua = div64_s64((sample.car - fg->last.car) *
					MT6357_FG_CURRENT_NV_MOHM *
					MT6357_FG_NTER_PER_SEC,
					(s64)fg->r_sense_uohm *
					MT6357_FG_COUNTS_PER_SEC * dt);
	else
		fg->current_avg_ua = sample.current_ua;
	fg->last = sample;

	status = mt6357_fg_status(fg, sample.current_ua);

	if (power_supply_am_i_supplied(fg->psy) <= 0)
		fg->full_on_supply = false;

	if (status == POWER_SUPPLY_STATUS_FULL) {
		if (!fg->full_on_supply)
			mt6357_fg_reach_end(fg, MT6357_FG_ANCHOR_FULL,
					    sample.car);
		fg->full_on_supply = true;
	}

	/*
	 * Once charged, the battery is topped up for as long as it stays on
	 * the supply, however the charger reports the top-ups.
	 */
	if (fg->full_on_supply) {
		mt6357_fg_set_anchor(fg, fg->full_uah, sample.car);
		/* the next discharge, whose charge is learnt, starts here */
		fg->last_end_car = sample.car;
	}

	/*
	 * Short bursts of current pull the voltage down for a moment: the
	 * battery is empty once its voltage stays below the minimum.
	 */
	if (status != POWER_SUPPLY_STATUS_CHARGING &&
	    uv < fg->info->voltage_min_design_uv) {
		if (++fg->low_samples >= MT6357_FG_LOW_SAMPLES && !fg->empty) {
			mt6357_fg_reach_end(fg, MT6357_FG_ANCHOR_EMPTY,
					    sample.car);
			fg->empty = true;
		}
	} else {
		fg->low_samples = 0;
	}

	if (fg->empty && mt6357_fg_charge_uah(fg, sample.car) > 0)
		fg->empty = false;

	charge_uah = mt6357_fg_charge_uah(fg, sample.car);
	capacity = clamp(DIV_S64_ROUND_CLOSEST(charge_uah * 100LL,
					       fg->full_uah), 0, 100);

	/*
	 * The counter drifts: until the charger or the voltage say that the
	 * battery is full or empty, it is neither.
	 */
	if (fg->full_on_supply)
		capacity = 100;
	else if (capacity == 100)
		capacity = 99;
	else if (capacity == 0 && !fg->empty)
		capacity = 1;

	if (capacity != fg->capacity)
		mt6357_fg_keep(fg, fg->soc_cell, capacity);

	if (capacity != fg->capacity || status != fg->status) {
		fg->capacity = capacity;
		fg->status = status;
		ret = 1;
	}

	if (mt6357_fg_set_thresholds(fg, sample.car))
		dev_warn(fg->dev, "failed to set the counter thresholds\n");

	return ret;
}

static void mt6357_fg_refresh(struct mt6357_fg *fg)
{
	int ret;

	scoped_guard(mutex, &fg->lock) {
		if (!fg->ready)
			return;

		ret = mt6357_fg_update(fg);
		mod_delayed_work(system_freezable_wq, &fg->work, fg->low_samples ?
				 MT6357_FG_LOW_POLL_TIME : MT6357_FG_POLL_TIME);
	}

	if (ret < 0)
		dev_err(fg->dev, "failed to update the state: %d\n", ret);
	else if (ret)
		power_supply_changed(fg->psy);
}

static void mt6357_fg_work(struct work_struct *work)
{
	struct mt6357_fg *fg = container_of(work, struct mt6357_fg,
					    work.work);

	mt6357_fg_refresh(fg);
}

static irqreturn_t mt6357_fg_irq(int irq, void *data)
{
	struct mt6357_fg *fg = data;

	mt6357_fg_refresh(fg);

	return IRQ_HANDLED;
}

static void mt6357_fg_external_power_changed(struct power_supply *psy)
{
	struct mt6357_fg *fg = power_supply_get_drvdata(psy);

	mod_delayed_work(system_freezable_wq, &fg->work, 0);
}

static int mt6357_fg_health(struct mt6357_fg *fg)
{
	struct power_supply_battery_info *info = fg->info;
	int temp;

	if (mt6357_fg_temp(fg, &temp))
		return POWER_SUPPLY_HEALTH_UNKNOWN;

	/* Outside of the alert range, the battery must not be charged */
	if (temp > info->temp_alert_max)
		return POWER_SUPPLY_HEALTH_OVERHEAT;

	if (temp < info->temp_alert_min)
		return POWER_SUPPLY_HEALTH_COLD;

	return POWER_SUPPLY_HEALTH_GOOD;
}

static int mt6357_fg_get_property(struct power_supply *psy,
				  enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct mt6357_fg *fg = power_supply_get_drvdata(psy);
	struct mt6357_fg_sample sample;
	unsigned int baton;
	int ret, uv, temp;

	guard(mutex)(&fg->lock);

	/* Until the state is known, there is no data to give */
	if (!fg->ready)
		return -ENODATA;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = fg->status;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = mt6357_fg_health(fg);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		ret = regmap_read(fg->regmap, MT6357_BATON_ANA_CON0, &baton);
		if (ret)
			return ret;
		val->intval = !(baton & MT6357_BATON_UNDET);
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = fg->capacity;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return mt6357_fg_voltage_uv(fg, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		ret = mt6357_fg_read_sample(fg, &sample);
		if (ret)
			return ret;
		ret = mt6357_fg_voltage_uv(fg, &uv);
		if (ret)
			return ret;
		val->intval = mt6357_fg_ocv_uv(fg, uv, sample.current_ua);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = mt6357_fg_read_sample(fg, &sample);
		if (ret)
			return ret;
		val->intval = sample.current_ua;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		val->intval = fg->current_avg_ua;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = DIV_ROUND_CLOSEST(fg->capacity * fg->full_uah,
						100);
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = fg->full_uah;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = mt6357_fg_temp(fg, &temp);
		if (ret)
			return ret;
		val->intval = temp * 10;
		break;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property mt6357_fg_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_SCOPE,
};

static const struct power_supply_desc mt6357_fg_desc = {
	.name = "mt6357-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6357_fg_properties,
	.num_properties = ARRAY_SIZE(mt6357_fg_properties),
	.get_property = mt6357_fg_get_property,
	.external_power_changed = mt6357_fg_external_power_changed,
	/* The battery's thermistor has a thermal zone of its own */
	.no_thermal = true,
};

/* The gauge runs from power-on, but turn it on if it is not */
static int mt6357_fg_hw_init(struct mt6357_fg *fg)
{
	int ret;

	ret = regmap_write(fg->regmap, MT6357_BM_TOP_CKPDN_CON0_CLR,
			   MT6357_FGADC_DIG_CK_PDN | MT6357_FGADC_ANA_CK_PDN);
	if (ret)
		return ret;

	ret = regmap_set_bits(fg->regmap, MT6357_FGADC_CON0, MT6357_FG_ON);
	if (ret)
		return ret;

	/* Drop a latched copy that whoever ran before may have left */
	return mt6357_fg_unlatch(fg);
}

static int mt6357_fg_init_state(struct mt6357_fg *fg)
{
	struct mt6357_fg_sample sample;
	int estimated, kept, capacity;
	int ret;

	guard(mutex)(&fg->lock);

	fg->full_uah = fg->design_uah;
	kept = mt6357_fg_read_kept(fg->capacity_cell);
	if (kept >= MT6357_FG_CAPACITY_MIN && kept <= MT6357_FG_CAPACITY_MAX)
		fg->full_uah = DIV_ROUND_CLOSEST(fg->design_uah * kept, 100);

	estimated = mt6357_fg_estimate_capacity(fg);
	if (estimated < 0)
		return estimated;

	/*
	 * The state of charge kept in the RTC is valid only if the battery
	 * has stayed connected since. It may still be stale, if the battery
	 * was charged or drained with the gauge stopped: then the voltage
	 * gives a better one.
	 */
	kept = mt6357_fg_read_kept(fg->soc_cell);
	if (kept >= 0 && kept <= 100 &&
	    abs(kept - estimated) <= MT6357_FG_KEPT_SOC_MAX_ERROR)
		capacity = kept;
	else
		capacity = estimated;

	ret = mt6357_fg_read_sample(fg, &sample);
	if (ret)
		return ret;

	fg->last = sample;
	fg->current_avg_ua = sample.current_ua;
	fg->capacity = -1;
	fg->status = POWER_SUPPLY_STATUS_UNKNOWN;
	mt6357_fg_set_anchor(fg, DIV_ROUND_CLOSEST(capacity * fg->full_uah,
						   100), sample.car);

	dev_dbg(fg->dev, "kept %d %%, estimated %d %%, starting at %d %%\n",
		kept, estimated, capacity);

	ret = mt6357_fg_update(fg);
	if (ret < 0)
		return ret;

	fg->ready = true;

	return 0;
}

static int mt6357_fg_get_cell(struct mt6357_fg *fg, const char *name,
			      struct nvmem_cell **cell)
{
	*cell = devm_nvmem_cell_get(fg->dev, name);
	if (!IS_ERR(*cell))
		return 0;

	if (PTR_ERR(*cell) == -ENOENT) {
		*cell = NULL;
		return 0;
	}

	return dev_err_probe(fg->dev, PTR_ERR(*cell),
			     "failed to get the %s cell\n", name);
}

static int mt6357_fg_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct mt6357_fg *fg;
	int ret;

	fg = devm_kzalloc(dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;

	fg->dev = dev;
	fg->regmap = chip->regmap;
	platform_set_drvdata(pdev, fg);

	ret = devm_mutex_init(dev, &fg->lock);
	if (ret)
		return ret;

	ret = device_property_read_u32(dev, "shunt-resistor-micro-ohms",
				       &fg->r_sense_uohm);
	if (ret || !fg->r_sense_uohm)
		return dev_err_probe(dev, ret ?: -EINVAL,
				     "no sense resistor value\n");

	fg->voltage = devm_iio_channel_get(dev, "voltage");
	if (IS_ERR(fg->voltage))
		return dev_err_probe(dev, PTR_ERR(fg->voltage),
				     "failed to get the voltage channel\n");

	fg->temperature = devm_iio_channel_get(dev, "temperature");
	if (IS_ERR(fg->temperature)) {
		if (PTR_ERR(fg->temperature) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(fg->temperature),
					     "failed to get the temperature channel\n");
		fg->temperature = NULL;
	}

	ret = mt6357_fg_get_cell(fg, "state-of-charge", &fg->soc_cell);
	if (ret)
		return ret;

	ret = mt6357_fg_get_cell(fg, "capacity", &fg->capacity_cell);
	if (ret)
		return ret;

	fg->irq_high = platform_get_irq_byname(pdev, "coulomb-high");
	if (fg->irq_high < 0)
		return fg->irq_high;

	fg->irq_low = platform_get_irq_byname(pdev, "coulomb-low");
	if (fg->irq_low < 0)
		return fg->irq_low;

	ret = mt6357_fg_hw_init(fg);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start the gauge\n");

	ret = devm_delayed_work_autocancel(dev, &fg->work, mt6357_fg_work);
	if (ret)
		return ret;

	cfg.fwnode = dev_fwnode(dev);
	cfg.drv_data = fg;
	fg->psy = devm_power_supply_register(dev, &mt6357_fg_desc, &cfg);
	if (IS_ERR(fg->psy))
		return dev_err_probe(dev, PTR_ERR(fg->psy),
				     "failed to register the battery\n");

	fg->info = fg->psy->battery_info;
	if (!fg->info)
		return dev_err_probe(dev, -EINVAL, "no monitored battery\n");

	fg->design_uah = fg->info->charge_full_design_uah;
	if (fg->design_uah <= 0)
		return dev_err_probe(dev, -EINVAL,
				     "no battery design capacity\n");

	if (fg->info->voltage_min_design_uv <= 0)
		return dev_err_probe(dev, -EINVAL,
				     "no battery minimum voltage\n");

	if (!fg->info->ocv_table[0])
		return dev_err_probe(dev, -EINVAL,
				     "no battery OCV table\n");

	ret = mt6357_fg_init_state(fg);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the gauge\n");

	ret = devm_request_threaded_irq(dev, fg->irq_high, NULL, mt6357_fg_irq,
					IRQF_ONESHOT, "mt6357-fg-high", fg);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, fg->irq_low, NULL, mt6357_fg_irq,
					IRQF_ONESHOT, "mt6357-fg-low", fg);
	if (ret)
		return ret;

	device_init_wakeup(dev, true);

	/* The state was not known when the battery was registered */
	power_supply_changed(fg->psy);

	mod_delayed_work(system_freezable_wq, &fg->work, MT6357_FG_POLL_TIME);

	return 0;
}

static int mt6357_fg_suspend(struct device *dev)
{
	struct mt6357_fg *fg = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&fg->work);

	if (device_may_wakeup(dev)) {
		enable_irq_wake(fg->irq_high);
		enable_irq_wake(fg->irq_low);
	}

	return 0;
}

static int mt6357_fg_resume(struct device *dev)
{
	struct mt6357_fg *fg = dev_get_drvdata(dev);

	if (device_may_wakeup(dev)) {
		disable_irq_wake(fg->irq_high);
		disable_irq_wake(fg->irq_low);
	}

	mod_delayed_work(system_freezable_wq, &fg->work, 0);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6357_fg_pm_ops, mt6357_fg_suspend,
				mt6357_fg_resume);

static const struct of_device_id mt6357_fg_of_match[] = {
	{ .compatible = "mediatek,mt6357-fuel-gauge" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6357_fg_of_match);

static struct platform_driver mt6357_fg_driver = {
	.driver = {
		.name = "mt6357-fuel-gauge",
		.of_match_table = mt6357_fg_of_match,
		.pm = pm_sleep_ptr(&mt6357_fg_pm_ops),
	},
	.probe = mt6357_fg_probe,
};
module_platform_driver(mt6357_fg_driver);

MODULE_AUTHOR("Iscle <albertiscle9@gmail.com>");
MODULE_DESCRIPTION("MediaTek MT6357 fuel gauge");
MODULE_LICENSE("GPL");
