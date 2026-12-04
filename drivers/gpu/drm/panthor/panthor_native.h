/* SPDX-License-Identifier: GPL-2.0 or MIT */
#ifndef __PANTHOR_NATIVE_H__
#define __PANTHOR_NATIVE_H__

#include <linux/types.h>

struct panthor_device;
int panthor_native_init(struct panthor_device *ptdev);
int panthor_native_register(struct panthor_device *ptdev);
int panthor_native_enter(struct panthor_device *ptdev);
void panthor_native_exit(struct panthor_device *ptdev);
void panthor_native_release_enter(struct panthor_device *ptdev);
bool panthor_native_reset_blocked(struct panthor_device *ptdev);
void panthor_native_first_run(struct panthor_device *ptdev);

#endif
