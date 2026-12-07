/*
 *  Routines to access hardware
 *
 *  Copyright (c) 2013 Realtek Semiconductor Corp.
 *
 *  This module is proprietary property of RealTek and
 *  possession or use of this module requires release permission of RealTek.
 */

#include "osdep_service.h"
#include "device_lock.h"

//------------------------------------------------------
#define DEVICE_MUTEX_IS_INIT(device)	(mutex_init & (1<<device))
#define DEVICE_MUTEX_SET_INIT(device)	(mutex_init |= (1<<device))
#define DEVICE_MUTEX_CLR_INIT(device)	(mutex_init &= (~(1<<device)))

static u32 mutex_init = 0;
static _mutex device_mutex[RT_DEV_LOCK_MAX];

//======================================================
static void device_mutex_init(RT_DEV_LOCK_E device)
{
	if(!DEVICE_MUTEX_IS_INIT(device)){
		_lock lock;
		_irqL irqL;
		_mutex new_mutex = NULL;

		/* Allocate outside the IRQ-masked critical section; rt_mutex_create()
		 * allocates from the RT-Thread heap and must not run with IRQs off. */
		rtw_mutex_init(&new_mutex);
		if(new_mutex == NULL){
			/* Leave the device uninitialized so the next call retries;
			 * marking it would hand rt_mutex_take() a NULL mutex. */
			DBG_INFO("device mutex %d allocation failed\n", (int)device);
			return;
		}
		rtw_enter_critical(&lock, &irqL);
		if(!DEVICE_MUTEX_IS_INIT(device)){
			device_mutex[device] = new_mutex;
			new_mutex = NULL;
			DEVICE_MUTEX_SET_INIT(device);
		}
		rtw_exit_critical(&lock, &irqL);
		if(new_mutex != NULL){
			rtw_mutex_free(&new_mutex);
		}
	}
}

//======================================================
void device_mutex_free(RT_DEV_LOCK_E device)
{
	if(DEVICE_MUTEX_IS_INIT(device)){
		_lock lock;
		_irqL irqL;
		_mutex old_mutex = NULL;

		rtw_enter_critical(&lock, &irqL);
		if(DEVICE_MUTEX_IS_INIT(device)){
			old_mutex = device_mutex[device];
			device_mutex[device] = NULL;
			DEVICE_MUTEX_CLR_INIT(device);
		}
		rtw_exit_critical(&lock, &irqL);
		if(old_mutex != NULL){
			rtw_mutex_free(&old_mutex);
		}
	}
}

//======================================================
void device_mutex_lock(RT_DEV_LOCK_E device)
{
	device_mutex_init(device);
	while(!DEVICE_MUTEX_IS_INIT(device)){
		rtw_msleep_os(10);
		device_mutex_init(device);
	}
	while(rtw_mutex_get_timeout(&device_mutex[device], 10000)<0)
		DBG_INFO("device lock timeout: %d\n", (int)device);
}

//======================================================
void device_mutex_unlock(RT_DEV_LOCK_E device)
{
	/* Only a holder unlocks, and holding implies the mutex exists. */
	if(!DEVICE_MUTEX_IS_INIT(device))
		return;
	rtw_mutex_put(&device_mutex[device]);
}
