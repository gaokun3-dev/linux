// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/pm_runtime.h>

#include "iris_core.h"
#include "iris_ctrls.h"
#include "iris_firmware.h"
#include "iris_state.h"
#include "iris_vpu_common.h"

/*
 * Unload the firmware, power the core off and free the queues. Called with
 * core->lock held on a core whose firmware has been loaded.
 */
static void iris_core_teardown(struct iris_core *core)
{
	/*
	 * After a failed warm boot the core is powered off with its firmware
	 * still loaded. Power it on again for the PAS shutdown, so that the
	 * firmware is shut down with the video clocks and power domains
	 * enabled, as on the other paths.
	 */
	if (!core->hw_powered)
		iris_vpu_power_on(core);

	iris_fw_unload(core);

	if (core->hw_powered)
		iris_vpu_power_off(core);

	iris_hfi_queues_deinit(core);
	core->state = IRIS_CORE_DEINIT;
}

static void __iris_core_deinit(struct iris_core *core)
{
	int ret;

	lockdep_assert_held(&core->init_lock);

	ret = pm_runtime_resume_and_get(core->dev);

	mutex_lock(&core->lock);
	if (core->state != IRIS_CORE_DEINIT)
		iris_core_teardown(core);
	mutex_unlock(&core->lock);

	if (!ret)
		pm_runtime_put_sync(core->dev);
}

void iris_core_deinit(struct iris_core *core)
{
	mutex_lock(&core->init_lock);
	__iris_core_deinit(core);
	mutex_unlock(&core->init_lock);
}

static int iris_wait_for_system_response(struct iris_core *core)
{
	int ret;

	if (core->state == IRIS_CORE_ERROR)
		return -EIO;

	ret = wait_for_completion_timeout(&core->core_init_done,
					  msecs_to_jiffies(HW_RESPONSE_TIMEOUT_VALUE));
	if (!ret) {
		core->state = IRIS_CORE_ERROR;
		return -ETIMEDOUT;
	}

	return 0;
}

static int __iris_core_init(struct iris_core *core)
{
	const struct vpu_ops *vpu_ops = core->iris_platform_data->vpu_ops;
	int ret;

	lockdep_assert_held(&core->init_lock);

	mutex_lock(&core->lock);
	if (core->state == IRIS_CORE_INIT) {
		ret = 0;
		goto exit;
	} else if (core->state == IRIS_CORE_ERROR) {
		/*
		 * The firmware, power and queues are still up. Leave them to
		 * the sys_error_handler, which tears them down before it loads
		 * the firmware again.
		 */
		ret = -EBUSY;
		goto exit;
	}

	core->state = IRIS_CORE_INIT;
	reinit_completion(&core->core_init_done);

	ret = iris_hfi_queues_init(core);
	if (ret)
		goto error;

	ret = iris_vpu_power_on(core);
	if (ret)
		goto error_queue_deinit;

	iris_vpu_clear_boot_handshake(core);

	ret = iris_fw_load(core);
	if (ret)
		goto error_power_off;

	ret = iris_vpu_boot_firmware(core);
	if (ret)
		goto error_unload_fw;

	ret = iris_vpu_switch_to_hwmode(core);
	if (ret)
		goto error_unload_fw;

	if (vpu_ops->disable_arp)
		vpu_ops->disable_arp(core);

	core->iris_firmware_data->init_hfi_ops(core);
	iris_session_init_caps(core);

	ret = iris_hfi_core_init(core);
	if (ret)
		goto error_unload_fw;

	mutex_unlock(&core->lock);

	ret = iris_wait_for_system_response(core);
	if (ret) {
		/*
		 * No (successful) SYS_INIT_DONE, but the firmware is running and
		 * the core is powered. Tear it all down so that the next open
		 * starts from DEINIT, instead of loading the firmware a second
		 * time on top of this one.
		 */
		mutex_lock(&core->lock);
		iris_core_teardown(core);
		mutex_unlock(&core->lock);
	}

	return ret;

error_unload_fw:
	iris_fw_unload(core);
error_power_off:
	iris_vpu_power_off(core);
error_queue_deinit:
	iris_hfi_queues_deinit(core);
error:
	core->state = IRIS_CORE_DEINIT;
exit:
	mutex_unlock(&core->lock);

	return ret;
}

int iris_core_init(struct iris_core *core)
{
	int ret;

	mutex_lock(&core->init_lock);
	ret = __iris_core_init(core);
	mutex_unlock(&core->init_lock);

	return ret;
}

/*
 * Reload the firmware of a core in error state. A core that left the error
 * state in the meantime is left alone: a failed SYS_INIT tears the core down
 * by itself, and an open may have loaded the firmware again since then.
 */
void iris_core_recover(struct iris_core *core)
{
	int ret;

	mutex_lock(&core->init_lock);

	if (core->state == IRIS_CORE_ERROR) {
		__iris_core_deinit(core);
		ret = __iris_core_init(core);
		if (ret)
			dev_err(core->dev, "firmware reload failed: %d\n", ret);
		else
			dev_info(core->dev, "firmware reloaded\n");
	}

	mutex_unlock(&core->init_lock);
}
