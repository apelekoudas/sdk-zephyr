/*
 * Copyright (c) 2017 Intel Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT st_lis2dh

#include <zephyr/sys/util.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/slist.h>

LOG_MODULE_DECLARE(lis2dh, CONFIG_SENSOR_LOG_LEVEL);
#include "lis2dh.h"

#define TRIGGED_INT1 0
#define START_TRIG_INT1 1
#define TRIGGED_INT2 2
#define START_TRIG_INT2 3

static uint16_t TailPulseCntr = 0;

static struct lis2dh_handler_node *create_handler_node(
	struct lis2dh_data *lis2dh,
	sensor_trigger_handler_t handler,
	const struct sensor_trigger *trig)
{
	ARG_UNUSED(lis2dh);
	struct lis2dh_handler_node *node = k_malloc(sizeof(*node));
	if (!node) {
		return NULL;
	}
	node->node.next = NULL;
	node->handler = handler;
	if (trig) {
		node->trig = *trig;
	} else {
		memset(&node->trig, 0, sizeof(node->trig));
	}
	return node;
}

static bool lis2dh_handler_node_matches(struct lis2dh_handler_node *node,
	sensor_trigger_handler_t handler,
	const struct sensor_trigger *trig)
{
	if ((handler != NULL) && (node->handler != handler)) {
		return false;
	}
	if (trig == NULL) {
		return true;
	}
	if (node->trig.type != trig->type) {
		return false;
	}
	if (node->trig.chan != trig->chan) {
		return false;
	}
	return true;
}

static void lis2dh_add_handler_list(struct lis2dh_data *lis2dh,
	sys_slist_t *list,
	sensor_trigger_handler_t handler,
	const struct sensor_trigger *trig)
{
	sys_snode_t *node;
	SYS_SLIST_FOR_EACH_NODE(list, node) {
		struct lis2dh_handler_node *existing =
			CONTAINER_OF(node, struct lis2dh_handler_node, node);
		if (existing->handler == handler &&
			existing->trig.type == trig->type &&
			existing->trig.chan == trig->chan) {
			return;
		}
	}

	struct lis2dh_handler_node *new_node = create_handler_node(lis2dh, handler, trig);
	if (new_node) {
		sys_slist_append(list, &new_node->node);
	}
}

static void lis2dh_remove_handler_list(struct lis2dh_data *lis2dh,
	sys_slist_t *list,
	sensor_trigger_handler_t handler,
	const struct sensor_trigger *trig)
{
	while (true) {
		sys_snode_t *node = sys_slist_peek_head(list);
		bool removed = false;
		while (node) {
			struct lis2dh_handler_node *entry =
				CONTAINER_OF(node, struct lis2dh_handler_node, node);
			sys_snode_t *next = node->next;
            if (lis2dh_handler_node_matches(entry, handler, trig)) {
                sys_slist_find_and_remove(list, node);
                /* free dynamically allocated node */
                k_free(entry);
                removed = true;
                break;
            }
			node = next;
		}
		if (!removed) {
			break;
		}
	}
}

static const gpio_flags_t gpio_int_cfg[5] = {
	GPIO_INT_EDGE_BOTH,
	GPIO_INT_EDGE_RISING,
	GPIO_INT_EDGE_FALLING,
	GPIO_INT_LEVEL_HIGH,
	GPIO_INT_LEVEL_LOW,
};

static inline void setup_int1(const struct device *dev,
				  bool enable)
{
	const struct lis2dh_config *cfg = dev->config;

	gpio_pin_interrupt_configure_dt(&cfg->gpio_drdy,
			enable ? gpio_int_cfg[cfg->int1_mode] : GPIO_INT_DISABLE);
}

static inline void setup_int2(const struct device *dev,
				  bool enable)
{
	const struct lis2dh_config *cfg = dev->config;

	gpio_pin_interrupt_configure_dt(&cfg->gpio_int,
			enable ? gpio_int_cfg[cfg->int2_mode] : GPIO_INT_DISABLE);
}

static int lis2dh_trigger_drdy_set(const struct device *dev,
			       enum sensor_channel chan,
			       sensor_trigger_handler_t handler,
			       const struct sensor_trigger *trig)
{
	const struct lis2dh_config *cfg = dev->config;
	struct lis2dh_data *lis2dh = dev->data;
	int status;

	if (cfg->gpio_drdy.port == NULL) {
		LOG_ERR("trigger_set DRDY int not supported");
		return -ENOTSUP;
	}

	setup_int1(dev, false);

	/* cancel potentially pending trigger */
	atomic_clear_bit(&lis2dh->trig_flags, TRIGGED_INT1);

	status = lis2dh->hw_tf->update_reg(dev, LIS2DH_REG_CTRL3,
				       LIS2DH_EN_DRDY1_INT1, 0);

	if (handler == NULL) {
		lis2dh_remove_handler_list(lis2dh, &lis2dh->drdy_handlers, NULL, trig);
		if (sys_slist_is_empty(&lis2dh->drdy_handlers)) {
			lis2dh->handler_drdy = NULL;
			lis2dh->trig_drdy = NULL;
			return status;
		}
	} else {
		lis2dh_add_handler_list(lis2dh, &lis2dh->drdy_handlers, handler, trig);
		lis2dh->handler_drdy = handler;
		lis2dh->trig_drdy = trig;
		lis2dh->chan_drdy = chan;
	}

	atomic_set_bit(&lis2dh->trig_flags, START_TRIG_INT1);
#if defined(CONFIG_LIS2DH_TRIGGER_OWN_THREAD)
	k_sem_give(&lis2dh->gpio_sem);
#elif defined(CONFIG_LIS2DH_TRIGGER_GLOBAL_THREAD)
	k_work_submit(&lis2dh->work);
#endif

	return 0;
}

static int lis2dh_start_trigger_int1(const struct device *dev)
{
	int status;
	uint8_t raw[LIS2DH_BUF_SZ];
	uint8_t ctrl1 = 0U;
	struct lis2dh_data *lis2dh = dev->data;

	status = lis2dh->hw_tf->read_reg(dev, LIS2DH_REG_CTRL1, &ctrl1);
	if (unlikely(status < 0)) {
		return status;
	}
	status = lis2dh->hw_tf->write_reg(dev, LIS2DH_REG_CTRL1,
				  ctrl1 & ~LIS2DH_ODR_MASK);

	if (unlikely(status < 0)) {
		return status;
	}

	LOG_DBG("ctrl1=0x%x @tick=%u", ctrl1, k_cycle_get_32());

	status = lis2dh->hw_tf->read_data(dev, LIS2DH_REG_STATUS,
				  raw, sizeof(raw));
	if (unlikely(status < 0)) {
		return status;
	}

	setup_int1(dev, true);

	status = lis2dh->hw_tf->write_reg(dev, LIS2DH_REG_CTRL1, ctrl1);
	if (unlikely(status < 0)) {
		return status;
	}

	return lis2dh->hw_tf->update_reg(dev, LIS2DH_REG_CTRL3,
				 LIS2DH_EN_DRDY1_INT1,
				 LIS2DH_EN_DRDY1_INT1);
}

#define LIS2DH_ANYM_CFG (LIS2DH_INT_CFG_ZHIE_ZUPE | LIS2DH_INT_CFG_YHIE_YUPE |\
			 	 LIS2DH_INT_CFG_XHIE_XUPE)

static int lis2dh_trigger_anym_tap_set(const struct device *dev,
				       sensor_trigger_handler_t handler,
				       const struct sensor_trigger *trig)
{
	const struct lis2dh_config *cfg = dev->config;
	struct lis2dh_data *lis2dh = dev->data;
	int status;
	uint8_t reg_val;
	sys_slist_t *list;

	if (cfg->gpio_int.port == NULL) {
		LOG_ERR("trigger_set AnyMotion int not supported");
		return -ENOTSUP;
	}

	if (trig->type == SENSOR_TRIG_DELTA) {
		list = &lis2dh->anym_handlers;
	} else if (trig->type == SENSOR_TRIG_TAP) {
		list = &lis2dh->tap_handlers;
	} else {
		return -ENOTSUP;
	}

	setup_int2(dev, false);

	atomic_clear_bit(&lis2dh->trig_flags, TRIGGED_INT2);

	if (cfg->hw.anym_on_int1) {
		status = lis2dh->hw_tf->update_reg(dev, LIS2DH_REG_CTRL3,
					   LIS2DH_EN_DRDY1_INT1, 0);
	}

	status = lis2dh->hw_tf->write_reg(dev,
				  cfg->hw.anym_on_int1 ?
					LIS2DH_REG_INT1_CFG :
					LIS2DH_REG_INT2_CFG,
				  0);
	status = lis2dh->hw_tf->write_reg(dev,
				  LIS2DH_REG_CFG_CLICK,
				  0);

	status = lis2dh->hw_tf->read_reg(dev,
				 cfg->hw.anym_on_int1 ?
					LIS2DH_REG_INT1_SRC :
					LIS2DH_REG_INT2_SRC,
				 &reg_val);
	status = lis2dh->hw_tf->read_reg(dev,
				 LIS2DH_REG_CLICK_SRC,
				 &reg_val);

	if (handler == NULL) {
		lis2dh_remove_handler_list(lis2dh, list, NULL, trig);
		if (sys_slist_is_empty(list)) {
			if (trig->type == SENSOR_TRIG_DELTA) {
				lis2dh->handler_anymotion = NULL;
				lis2dh->trig_anymotion = NULL;
			} else {
				lis2dh->handler_tap = NULL;
				lis2dh->trig_tap = NULL;
			}
			if (sys_slist_is_empty(&lis2dh->anym_handlers) &&
			    sys_slist_is_empty(&lis2dh->tap_handlers)) {
				return status;
			}
		}
	} else {
		lis2dh_add_handler_list(lis2dh, list, handler, trig);
		if (trig->type == SENSOR_TRIG_DELTA) {
			lis2dh->handler_anymotion = handler;
			lis2dh->trig_anymotion = trig;
		} else {
			lis2dh->handler_tap = handler;
			lis2dh->trig_tap = trig;
		}
	}

	if (sys_slist_is_empty(&lis2dh->anym_handlers) &&
	    sys_slist_is_empty(&lis2dh->tap_handlers)) {
		return status;
	}

	atomic_set_bit(&lis2dh->trig_flags, START_TRIG_INT2);
#if defined(CONFIG_LIS2DH_TRIGGER_OWN_THREAD)
	k_sem_give(&lis2dh->gpio_sem);
#elif defined(CONFIG_LIS2DH_TRIGGER_GLOBAL_THREAD)
	k_work_submit(&lis2dh->work);
#endif
	return 0;
}

static int lis2dh_trigger_anym_set(const struct device *dev,
			       sensor_trigger_handler_t handler,
			       const struct sensor_trigger *trig)
{
	return lis2dh_trigger_anym_tap_set(dev, handler, trig);
}

static int lis2dh_trigger_tap_set(const struct device *dev,
			      sensor_trigger_handler_t handler,
			      const struct sensor_trigger *trig)
{
	return lis2dh_trigger_anym_tap_set(dev, handler, trig);
}

static int lis2dh_start_trigger_int2(const struct device *dev)
{
	struct lis2dh_data *lis2dh = dev->data;
	const struct lis2dh_config *cfg = dev->config;
	int status = 0;
	uint8_t reg = 0, mask = 0, val = 0;
	bool has_anyt = !sys_slist_is_empty(&lis2dh->tap_handlers);
	bool has_anym = !sys_slist_is_empty(&lis2dh->anym_handlers);

	setup_int2(dev, true);

	reg  = cfg->hw.anym_on_int1 ? LIS2DH_REG_INT1_CFG : LIS2DH_REG_INT2_CFG;
	val  = (cfg->hw.anym_mode << LIS2DH_INT_CFG_MODE_SHIFT) | LIS2DH_ANYM_CFG;
	status = lis2dh->hw_tf->write_reg(dev, reg, val);
	if (status < 0) {
		LOG_ERR("Failed to configure any motion interrupt");
		return status;
	}

	reg  = cfg->hw.anym_on_int1 ? LIS2DH_REG_CTRL3 : LIS2DH_REG_CTRL6;
	mask = cfg->hw.anym_on_int1 ? LIS2DH_EN_IA_INT1 : LIS2DH_EN_IA_INT2;
	val  = has_anym ? mask : 0;
	status = lis2dh->hw_tf->update_reg(dev, reg, mask, val);
	if (status < 0) {
		LOG_ERR("Failed to enable any motion detection on int line");
		return status;
	}

	reg  = LIS2DH_REG_CFG_CLICK;
	mask = LIS2DH_EN_CLICK_XS | LIS2DH_EN_CLICK_YS | LIS2DH_EN_CLICK_ZS;
	val  = has_anyt ? mask : 0;
	status = lis2dh->hw_tf->update_reg(dev, reg, mask, val);
	if (status < 0) {
		LOG_ERR("Failed to configure tap interrupt");
		return status;
	}

	reg  = cfg->hw.anym_on_int1 ? LIS2DH_REG_CTRL3 : LIS2DH_REG_CTRL6;
	mask = cfg->hw.anym_on_int1 ? LIS2DH_EN_CLICK_INT1 : LIS2DH_EN_CLICK_INT2;
	val  = has_anyt ? mask : 0;
	status = lis2dh->hw_tf->update_reg(dev, reg, mask, val);
	if (status < 0) {
		LOG_ERR("Failed to enable click detection on int line");
		return status;
	}
	return 0;
}

int lis2dh_trigger_set(const struct device *dev,
		       const struct sensor_trigger *trig,
		       sensor_trigger_handler_t handler)
{
	if (trig->type == SENSOR_TRIG_DATA_READY &&
	    trig->chan == SENSOR_CHAN_ACCEL_XYZ) {
		return lis2dh_trigger_drdy_set(dev, trig->chan, handler, trig);
	} else if (trig->type == SENSOR_TRIG_DELTA) {
		return lis2dh_trigger_anym_set(dev, handler, trig);
	} else if (trig->type == SENSOR_TRIG_TAP) {
		return lis2dh_trigger_tap_set(dev, handler, trig);
	}

	return -ENOTSUP;
}

int lis2dh_acc_slope_config(const struct device *dev,
			    enum sensor_attribute attr,
			    const struct sensor_value *val)
{
	struct lis2dh_data *lis2dh = dev->data;
	const struct lis2dh_config *cfg = dev->config;
	int status;

	if ( attr == SENSOR_ATTR_HYSTERESIS ) {
		if (val->val1 < 1 || val->val1 > 1023) {
			return -ENOTSUP;
		}
		lis2dh->tailPulses = val->val1;
		return 0;
	} else if (attr == SENSOR_ATTR_SLOPE_TH) {
		uint8_t range_g, reg_val;
		uint32_t slope_th_ums2;

		status = lis2dh->hw_tf->read_reg(dev, LIS2DH_REG_CTRL4,
					 &reg_val);
		if (status < 0) {
			return status;
		}

		range_g = 2 * (1 << ((LIS2DH_FS_MASK & reg_val)
					  >> LIS2DH_FS_SHIFT));

		slope_th_ums2 = val->val1 * 1000000 + val->val2;

		if ((slope_th_ums2 - 1) > (range_g * SENSOR_G)) {
			return -EINVAL;
		}

		reg_val = 128 / range_g * (slope_th_ums2 - 1) / SENSOR_G;

		LOG_DBG("int2_ths=0x%x range_g=%d ums2=%u", reg_val,
			    range_g, slope_th_ums2 - 1);

		status = lis2dh->hw_tf->write_reg(dev,
					  cfg->hw.anym_on_int1 ?
						LIS2DH_REG_INT1_THS :
						LIS2DH_REG_INT2_THS,
					  reg_val);

		status = lis2dh->hw_tf->write_reg(dev,
					  LIS2DH_REG_CFG_CLICK_THS,
					  LIS2DH_CLICK_LIR | reg_val);
	} else {
		if (val->val1 < 0 || val->val1 > 127) {
			return -ENOTSUP;
		}

		LOG_DBG("int2_dur=0x%x", val->val1);

		status = lis2dh->hw_tf->write_reg(dev,
					  cfg->hw.anym_on_int1 ?
						LIS2DH_REG_INT1_DUR :
						LIS2DH_REG_INT2_DUR,
					  val->val1);

		status = lis2dh->hw_tf->write_reg(dev,
					  LIS2DH_REG_TIME_LIMIT,
					  val->val1);
	}

	return status;
}

static void lis2dh_gpio_int1_callback(const struct device *dev,
					      struct gpio_callback *cb, uint32_t pins)
{
	struct lis2dh_data *lis2dh =
		CONTAINER_OF(cb, struct lis2dh_data, gpio_int1_cb);

	ARG_UNUSED(pins);

	atomic_set_bit(&lis2dh->trig_flags, TRIGGED_INT1);

	setup_int1(lis2dh->dev, false);

#if defined(CONFIG_LIS2DH_TRIGGER_OWN_THREAD)
	k_sem_give(&lis2dh->gpio_sem);
#elif defined(CONFIG_LIS2DH_TRIGGER_GLOBAL_THREAD)
	k_work_submit(&lis2dh->work);
#endif
}

static void lis2dh_gpio_int2_callback(const struct device *dev,
					      struct gpio_callback *cb, uint32_t pins)
{
	struct lis2dh_data *lis2dh =
		CONTAINER_OF(cb, struct lis2dh_data, gpio_int2_cb);

	ARG_UNUSED(pins);

	atomic_set_bit(&lis2dh->trig_flags, TRIGGED_INT2);

	setup_int2(lis2dh->dev, false);

#if defined(CONFIG_LIS2DH_TRIGGER_OWN_THREAD)
	k_sem_give(&lis2dh->gpio_sem);
#elif defined(CONFIG_LIS2DH_TRIGGER_GLOBAL_THREAD)
	k_work_submit(&lis2dh->work);
#endif
}

static void lis2dh_thread_cb(const struct device *dev)
{
	struct lis2dh_data *lis2dh = dev->data;
	const struct lis2dh_config *cfg = dev->config;
	int status;

	if (cfg->gpio_drdy.port &&
		unlikely(atomic_test_and_clear_bit(&lis2dh->trig_flags, START_TRIG_INT1))) {
		status = lis2dh_start_trigger_int1(dev);
		if (unlikely(status < 0)) {
			LOG_ERR("lis2dh_start_trigger_int1: %d", status);
		}
		return;
	}

	if (cfg->gpio_int.port &&
		unlikely(atomic_test_and_clear_bit(&lis2dh->trig_flags, START_TRIG_INT2))) {
		status = lis2dh_start_trigger_int2(dev);
		if (unlikely(status < 0)) {
			LOG_ERR("lis2dh_start_trigger_int2: %d", status);
		}
		return;
	}

	if (cfg->gpio_drdy.port &&
		atomic_test_and_clear_bit(&lis2dh->trig_flags, TRIGGED_INT1)) {
		if (!sys_slist_is_empty(&lis2dh->drdy_handlers)) {
			if (TailPulseCntr != 0) {
					sys_snode_t *dn;
					SYS_SLIST_FOR_EACH_NODE(&lis2dh->drdy_handlers, dn) {
						struct lis2dh_handler_node *entry =
							CONTAINER_OF(dn, struct lis2dh_handler_node, node);
						if (entry->handler) {
							entry->handler(dev, &entry->trig);
						}
					}
				TailPulseCntr--;
			} else {
                    if (!sys_slist_is_empty(&lis2dh->anym_handlers)) {
                        struct sensor_trigger stationary = {.type = SENSOR_TRIG_STATIONARY};
						    sys_snode_t *an;
						    SYS_SLIST_FOR_EACH_NODE(&lis2dh->anym_handlers, an) {
							    struct lis2dh_handler_node *entry =
								CONTAINER_OF(an, struct lis2dh_handler_node, node);
						if (entry->handler) {
							entry->handler(dev, &stationary);
						}
					}
				}
			}
		}

		if (!sys_slist_is_empty(&lis2dh->drdy_handlers)) {
			setup_int1(dev, true);
		}

		return;
	}

	if (cfg->gpio_int.port &&
		atomic_test_and_clear_bit(&lis2dh->trig_flags, TRIGGED_INT2)) {
		uint8_t reg_val = 0;

		status = lis2dh->hw_tf->read_reg(dev,
				 cfg->hw.anym_on_int1 ? LIS2DH_REG_INT1_SRC : LIS2DH_REG_INT2_SRC,
				 &reg_val);
		if (status < 0) {
			LOG_ERR("clearing interrupt 2 failed: %d", status);
			return;
		}

		if (!sys_slist_is_empty(&lis2dh->anym_handlers) &&
			(reg_val >> LIS2DH_INT_CFG_MODE_SHIFT)) {
				if (TailPulseCntr == 0) {
					struct sensor_trigger motion = {.type = SENSOR_TRIG_MOTION};
					sys_snode_t *n;
					SYS_SLIST_FOR_EACH_NODE(&lis2dh->anym_handlers, n) {
						struct lis2dh_handler_node *entry =
							CONTAINER_OF(n, struct lis2dh_handler_node, node);
						if (entry->handler) {
							entry->handler(dev, &motion);
						}
					}
			}
			TailPulseCntr = lis2dh->tailPulses;
			LOG_DBG("@tick=%u int2_src=0x%x", k_cycle_get_32(), reg_val);
		}

		k_msleep(100); /* wait the next sample to reset INT */
		if (gpio_pin_get_dt(&cfg->gpio_int)) {
			LOG_WRN("LIS IRQ still high");
		}

		status = lis2dh->hw_tf->read_reg(dev, LIS2DH_REG_CLICK_SRC, &reg_val);
		if (status < 0) {
			LOG_ERR("clearing interrupt 2 failed: %d", status);
			return;
		}

		if (!sys_slist_is_empty(&lis2dh->tap_handlers) &&
			(reg_val & LIS2DH_CLICK_SRC_SCLICK)) {
			sys_snode_t *t;
			SYS_SLIST_FOR_EACH_NODE(&lis2dh->tap_handlers, t) {
				struct lis2dh_handler_node *entry =
					CONTAINER_OF(t, struct lis2dh_handler_node, node);
				if (entry->handler) {
					entry->handler(dev, &entry->trig);
				}
			}
			LOG_DBG("@tick=%u click_src=0x%x", k_cycle_get_32(), reg_val);
		}

		if (!sys_slist_is_empty(&lis2dh->anym_handlers) ||
		    !sys_slist_is_empty(&lis2dh->tap_handlers)) {
			setup_int2(dev, true);
		}

		return;
	}
}

#ifdef CONFIG_LIS2DH_TRIGGER_OWN_THREAD
static void lis2dh_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	struct lis2dh_data *lis2dh = p1;

	while (1) {
		k_sem_take(&lis2dh->gpio_sem, K_FOREVER);
		lis2dh_thread_cb(lis2dh->dev);
	}
}
#endif

#ifdef CONFIG_LIS2DH_TRIGGER_GLOBAL_THREAD
static void lis2dh_work_cb(struct k_work *work)
{
	struct lis2dh_data *lis2dh =
		CONTAINER_OF(work, struct lis2dh_data, work);

	lis2dh_thread_cb(lis2dh->dev);
}
#endif

int lis2dh_init_interrupt(const struct device *dev)
{
	struct lis2dh_data *lis2dh = dev->data;
	const struct lis2dh_config *cfg = dev->config;
	int status;
	uint8_t raw[2];

	lis2dh->dev = dev;

	sys_slist_init(&lis2dh->drdy_handlers);
	sys_slist_init(&lis2dh->anym_handlers);
	sys_slist_init(&lis2dh->tap_handlers);

#if defined(CONFIG_LIS2DH_TRIGGER_OWN_THREAD)
	k_sem_init(&lis2dh->gpio_sem, 0, K_SEM_MAX_LIMIT);

	k_thread_create(&lis2dh->thread, lis2dh->thread_stack, CONFIG_LIS2DH_THREAD_STACK_SIZE,
			lis2dh_thread, lis2dh, NULL, NULL,
			K_PRIO_COOP(CONFIG_LIS2DH_THREAD_PRIORITY), 0, K_NO_WAIT);
#elif defined(CONFIG_LIS2DH_TRIGGER_GLOBAL_THREAD)
	lis2dh->work.handler = lis2dh_work_cb;
#endif

	if (!gpio_is_ready_dt(&cfg->gpio_drdy)) {
		if (cfg->gpio_drdy.port != NULL) {
			LOG_ERR("device %s is not ready", cfg->gpio_drdy.port->name);
			return -ENODEV;
		}

		LOG_DBG("gpio_drdy not defined in DT");
		status = 0;
		goto check_gpio_int;
	}

	status = gpio_pin_configure_dt(&cfg->gpio_drdy, GPIO_INPUT);
	if (status < 0) {
		LOG_ERR("Could not configure %s.%02u",
			cfg->gpio_drdy.port->name, cfg->gpio_drdy.pin);
		return status;
	}

	gpio_init_callback(&lis2dh->gpio_int1_cb,
			   lis2dh_gpio_int1_callback,
			   BIT(cfg->gpio_drdy.pin));

	status = gpio_add_callback(cfg->gpio_drdy.port, &lis2dh->gpio_int1_cb);
	if (status < 0) {
		LOG_ERR("Could not add gpio int1 callback");
		return status;
	}

	LOG_DBG("%s: int1 on %s.%02u", dev->name,
				cfg->gpio_drdy.port->name,
				cfg->gpio_drdy.pin);

check_gpio_int:
	if (!gpio_is_ready_dt(&cfg->gpio_int)) {
		if (cfg->gpio_int.port != NULL) {
			LOG_ERR("device %s is not ready", cfg->gpio_int.port->name);
			return -ENODEV;
		}

		LOG_DBG("gpio_int not defined in DT");
		status = 0;
		goto end;
	}

	status = gpio_pin_configure_dt(&cfg->gpio_int, GPIO_INPUT);
	if (status < 0) {
		LOG_ERR("Could not configure %s.%02u",
			cfg->gpio_int.port->name, cfg->gpio_int.pin);
		return status;
	}

	gpio_init_callback(&lis2dh->gpio_int2_cb,
			   lis2dh_gpio_int2_callback,
			   BIT(cfg->gpio_int.pin));

	status = gpio_add_callback(cfg->gpio_int.port, &lis2dh->gpio_int2_cb);
	if (status < 0) {
		LOG_ERR("Could not add gpio int2 callback (%d)", status);
		return status;
	}

	LOG_DBG("%s: int2 on %s.%02u", dev->name,
	   cfg->gpio_int.port->name,
	   cfg->gpio_int.pin);

	status = lis2dh->hw_tf->write_reg(dev,
				  cfg->hw.anym_on_int1 ?
					LIS2DH_REG_INT1_CFG :
					LIS2DH_REG_INT2_CFG,
				  0);
	if (status < 0) {
		LOG_ERR("Interrupt disable reg write failed (%d)", status);
		return status;
	}
	status = lis2dh->hw_tf->write_reg(dev,
				  LIS2DH_REG_CFG_CLICK,
				  0);
	if (status < 0) {
		LOG_ERR("Interrupt disable reg write failed (%d)", status);
		return status;
	}

	(void)memset(raw, 0, sizeof(raw));
	status = lis2dh->hw_tf->write_data(dev,
				 cfg->hw.anym_on_int1 ?
					LIS2DH_REG_INT1_THS :
					LIS2DH_REG_INT2_THS,
				 raw, sizeof(raw));
	if (status < 0) {
		LOG_ERR("Burst write to THS failed (%d)", status);
		return status;
	}

	if (cfg->hw.anym_latch) {
		status = lis2dh->hw_tf->write_reg(dev,
				  LIS2DH_REG_CTRL5,
				  cfg->hw.anym_on_int1 ?
					LIS2DH_EN_LIR_INT1 :
					LIS2DH_EN_LIR_INT2);
	}

	if (status < 0) {
		LOG_ERR("enable reg write failed (%d)", status);
		return status;
	}

end:
	return status;
}
