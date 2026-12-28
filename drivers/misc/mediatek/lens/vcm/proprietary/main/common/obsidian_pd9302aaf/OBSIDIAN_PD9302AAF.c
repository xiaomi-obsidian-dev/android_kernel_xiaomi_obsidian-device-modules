// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 * Copyright (C) 2026 The LineageOS Project
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/uaccess.h>

#include "lens_info.h"

#define AF_DRVNAME "OBSIDIAN_PD9302AAF_DRV"
#define AF_I2C_SLAVE_ADDR 0x18

#define LOG_INF(format, args...) \
	pr_info(AF_DRVNAME " [%s] " format, __func__, ##args)

static struct i2c_client *g_pstAF_I2Cclient;
static int *g_pAF_Opened;
static spinlock_t *g_pAF_SpinLock;

static unsigned long g_u4AF_INF;
static unsigned long g_u4AF_MACRO = 1023;
static unsigned long g_u4CurrPosition;
static unsigned long g_u4TargetPosition;

static int s4OBSIDIAN_PD9302AAF_ReadReg(unsigned short *a_pu2Result)
{
	char pBuff[2];

	g_pstAF_I2Cclient->addr = AF_I2C_SLAVE_ADDR >> 1;

	if (i2c_master_recv(g_pstAF_I2Cclient, pBuff, 2) < 0) {
		pr_info("[OBSIDIAN_PD9302AAF] I2C read failed!! \n");
		return -1;
	}

	*a_pu2Result = (((u16)pBuff[0]) << 4) + (pBuff[1] >> 4);

	return 0;
}

static int s4OBSIDIAN_PD9302AAF_WriteReg(u16 a_u2Data)
{
	char puSendCmd[3] = { 0x03, (char)(a_u2Data >> 8), (char)a_u2Data };

	g_pstAF_I2Cclient->addr = AF_I2C_SLAVE_ADDR >> 1;

	if (i2c_master_send(g_pstAF_I2Cclient, puSendCmd, 3) < 0) {
		pr_info("[OBSIDIAN_PD9302AAF] I2C send failed!! \n");
		return -1;
	}

	return 0;
}

static inline int getAFInfo(__user struct stAF_MotorInfo *pstMotorInfo)
{
	struct stAF_MotorInfo stMotorInfo;

	stMotorInfo.u4MacroPosition = g_u4AF_MACRO;
	stMotorInfo.u4InfPosition = g_u4AF_INF;
	stMotorInfo.u4CurrentPosition = g_u4CurrPosition;
	stMotorInfo.bIsSupportSR = 1;
	stMotorInfo.bIsMotorMoving = 1;
	stMotorInfo.bIsMotorOpen = *g_pAF_Opened >= 1;

	if (copy_to_user(pstMotorInfo, &stMotorInfo,
			 sizeof(struct stAF_MotorInfo)))
		LOG_INF("copy to user failed when getting motor information\n");

	return 0;
}

static int initAF(void)
{
	static const char cmds[6][2] = {
		{ 0x02, 0x01 }, { 0x02, 0x00 }, { 0x02, 0x02 },
		{ 0x06, 0x80 }, { 0x07, 0x03 }, { 0x0a, 0x01 },
	};
	unsigned short InitPos;
	int i;

	LOG_INF("+\n");

	for (i = 0; i < 6; i++) {
		if (i2c_master_send(g_pstAF_I2Cclient, cmds[i], 2) < 0) {
			pr_info("[OBSIDIAN_PD9302AAF] puSendCmd%d I2C send failed!! \n",
				i + 1);
			return -1;
		}
		if (i == 1)
			mdelay(1);
	}

	if (*g_pAF_Opened == 1) {
		int ret = s4OBSIDIAN_PD9302AAF_ReadReg(&InitPos);

		spin_lock(g_pAF_SpinLock);
		if (ret == 0) {
			pr_info("[OBSIDIAN_PD9302AAF] Init Pos %6d \n", InitPos);
			g_u4CurrPosition = InitPos;
		} else {
			g_u4CurrPosition = 0;
		}
		*g_pAF_Opened = 2;
		spin_unlock(g_pAF_SpinLock);
	}

	LOG_INF("-\n");

	return 0;
}

static inline int moveAF(unsigned long a_u4Position)
{
	if (a_u4Position > g_u4AF_MACRO || a_u4Position < g_u4AF_INF) {
		pr_info("[OBSIDIAN_PD9302AAF] out of range \n");
		return -EINVAL;
	}

	if (g_u4CurrPosition == a_u4Position)
		return 0;

	spin_lock(g_pAF_SpinLock);
	g_u4TargetPosition = a_u4Position;
	spin_unlock(g_pAF_SpinLock);

	pr_info("[OBSIDIAN_PD9302AAF] move [curr] %lu [target] %lu\n",
		g_u4CurrPosition, g_u4TargetPosition);

	if (s4OBSIDIAN_PD9302AAF_WriteReg((unsigned short)g_u4TargetPosition) == 0) {
		spin_lock(g_pAF_SpinLock);
		g_u4CurrPosition = g_u4TargetPosition;
		spin_unlock(g_pAF_SpinLock);
	} else {
		pr_info("[OBSIDIAN_PD9302AAF] set I2C failed when moving the motor \n");
	}

	return 0;
}

static inline int setAFInf(unsigned long a_u4Position)
{
	spin_lock(g_pAF_SpinLock);
	g_u4AF_INF = a_u4Position;
	spin_unlock(g_pAF_SpinLock);
	return 0;
}

static inline int setAFMacro(unsigned long a_u4Position)
{
	spin_lock(g_pAF_SpinLock);
	g_u4AF_MACRO = a_u4Position;
	spin_unlock(g_pAF_SpinLock);
	return 0;
}

static int setPosition(unsigned long a_u4Position)
{
	if (s4OBSIDIAN_PD9302AAF_WriteReg((unsigned short)a_u4Position)) {
		LOG_INF("set I2C failed when moving the motor\n");
		return -1;
	}

	g_u4CurrPosition = a_u4Position;
	return 0;
}

long OBSIDIAN_PD9302AAF_Ioctl(struct file *a_pstFile, unsigned int a_u4Command,
			      unsigned long a_u4Param)
{
	long i4RetValue = 0;

	switch (a_u4Command) {
	case AFIOC_G_MOTORINFO:
		i4RetValue = getAFInfo((__user struct stAF_MotorInfo *)a_u4Param);
		break;
	case AFIOC_T_MOVETO:
		LOG_INF("moveAF %lu\n", a_u4Param);
		i4RetValue = moveAF(a_u4Param);
		break;
	case AFIOC_T_SETINFPOS:
		i4RetValue = setAFInf(a_u4Param);
		break;
	case AFIOC_T_SETMACROPOS:
		i4RetValue = setAFMacro(a_u4Param);
		break;
	default:
		LOG_INF("No CMD\n");
		i4RetValue = -EPERM;
		break;
	}

	return i4RetValue;
}

int OBSIDIAN_PD9302AAF_Release(struct inode *a_pstInode, struct file *a_pstFile)
{
	int ret = 0;

	LOG_INF("Start\n");

	if (*g_pAF_Opened == 2) {
		if (g_u4CurrPosition > 512) {
			if (g_u4CurrPosition > 800) {
				LOG_INF("0:nextPosition = %lu g_u4CurrPosition = %lu g_u4AF_MACRO = %lu\n",
					800UL, g_u4CurrPosition, g_u4AF_MACRO);
				ret = setPosition(800);
			}
			mdelay(5);
			while (g_u4CurrPosition > 562) {
				LOG_INF("1:af_step = %lu g_u4CurrPosition = %lu\n",
					50UL, g_u4CurrPosition);
				ret = setPosition(g_u4CurrPosition - 50);
				if (ret)
					break;
				mdelay(15);
			}
		} else if (g_u4CurrPosition < 512) {
			if (g_u4CurrPosition < 301) {
				LOG_INF("0:nextPosition = %lu g_u4CurrPosition = %lu g_u4AF_MACRO = %lu\n",
					300UL, g_u4CurrPosition, g_u4AF_MACRO);
				ret = setPosition(300);
			}
			mdelay(5);
			while (g_u4CurrPosition < 462) {
				LOG_INF("1:af_step = %lu g_u4CurrPosition = %lu\n",
					50UL, g_u4CurrPosition);
				ret = setPosition(g_u4CurrPosition + 50);
				if (ret)
					break;
				mdelay(7);
			}
			LOG_INF("Wait\n");
		}
	}

	if (*g_pAF_Opened) {
		LOG_INF("Free\n");
		spin_lock(g_pAF_SpinLock);
		*g_pAF_Opened = 0;
		spin_unlock(g_pAF_SpinLock);
	}

	LOG_INF("End\n");

	return ret;
}

int OBSIDIAN_PD9302AAF_SetI2Cclient(struct i2c_client *pstAF_I2Cclient,
				    spinlock_t *pAF_SpinLock, int *pAF_Opened)
{
	g_pstAF_I2Cclient = pstAF_I2Cclient;
	g_pAF_SpinLock = pAF_SpinLock;
	g_pAF_Opened = pAF_Opened;

	initAF();

	return 1;
}

int OBSIDIAN_PD9302AAF_GetFileName(unsigned char *pFileName)
{
	pFileName[0] = '\0';
	return 1;
}
