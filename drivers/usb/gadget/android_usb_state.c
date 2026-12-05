// SPDX-License-Identifier: GPL-2.0
/*
 * android_usb class for Android's UsbDeviceManager on a mainline kernel.
 *
 * Android's UsbService only creates UsbDeviceManager (USB preferences,
 * MTP/PTP, the "USB debugging" state) when /sys/class/android_usb exists.
 * Without a USB gadget HAL, its handler reads the gadget's connection state
 * from /sys/class/android_usb/android0/state when it starts, and follows
 * change uevents of that device carrying USB_STATE=... afterwards. Android
 * kernels send those from their configfs gadget; mainline has neither the
 * class nor the uevents.
 *
 * This creates android0 with a writable "state" (DISCONNECTED, CONNECTED or
 * CONFIGURED); writing a new value sends the uevent. The state is written
 * from userspace: on the Huawei MateBook E Go the UDC's own state stays
 * "configured" after the cable is pulled, so the writer also looks at the
 * EC's adapter-online flag.
 */
#include <linux/device.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/string.h>
#include <linux/sysfs.h>

static const char *const usb_states[] = { "DISCONNECTED", "CONNECTED", "CONFIGURED" };

static struct class *android_usb_class;
static struct device *android0;
static DEFINE_MUTEX(state_lock);
static int cur_state;	/* index into usb_states */

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	return sysfs_emit(buf, "%s\n", usb_states[READ_ONCE(cur_state)]);
}

static ssize_t state_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	char env[32];
	char *envp[] = { env, NULL };
	int i = sysfs_match_string(usb_states, buf);

	if (i < 0)
		return i;

	mutex_lock(&state_lock);
	if (i != cur_state) {
		WRITE_ONCE(cur_state, i);
		snprintf(env, sizeof(env), "USB_STATE=%s", usb_states[i]);
		kobject_uevent_env(&dev->kobj, KOBJ_CHANGE, envp);
	}
	mutex_unlock(&state_lock);
	return count;
}
static DEVICE_ATTR_RW(state);

static struct attribute *android0_attrs[] = {
	&dev_attr_state.attr,
	NULL
};
ATTRIBUTE_GROUPS(android0);

static int __init android_usb_state_init(void)
{
	android_usb_class = class_create("android_usb");
	if (IS_ERR(android_usb_class))
		return PTR_ERR(android_usb_class);

	android0 = device_create_with_groups(android_usb_class, NULL, MKDEV(0, 0),
					     NULL, android0_groups, "android0");
	if (IS_ERR(android0)) {
		class_destroy(android_usb_class);
		return PTR_ERR(android0);
	}
	return 0;
}

static void __exit android_usb_state_exit(void)
{
	device_unregister(android0);
	class_destroy(android_usb_class);
}

module_init(android_usb_state_init);
module_exit(android_usb_state_exit);

MODULE_DESCRIPTION("android_usb class for Android's UsbDeviceManager");
MODULE_LICENSE("GPL");
