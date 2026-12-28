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

#define AF_DRVNAME "OBSIDIAN_AK7314AF_DRV"
#define AF_I2C_SLAVE_ADDR 0x18

#define LOG_INF(format, args...) \
	pr_debug(AF_DRVNAME " [%s] " format, __func__, ##args)

static struct i2c_client *g_pstAF_I2Cclient;
static int *g_pAF_Opened;
static spinlock_t *g_pAF_SpinLock;

static unsigned long g_u4AF_INF;
static unsigned long g_u4AF_MACRO = 1023;
static unsigned long g_u4CurrPosition;
static u8 g_u4AF_SetInitPos;

static int s4AF_ReadReg(u8 a_uAddr, u16 *a_pu2Result)
{
	char pBuff;
	char puSendCmd[1] = { a_uAddr };

	g_pstAF_I2Cclient->addr = AF_I2C_SLAVE_ADDR >> 1;

	if (i2c_master_send(g_pstAF_I2Cclient, puSendCmd, 1) < 0) {
		LOG_INF("I2C read - send failed!!\n");
		return -1;
	}

	if (i2c_master_recv(g_pstAF_I2Cclient, &pBuff, 1) < 0) {
		LOG_INF("I2C read - recv failed!!\n");
		return -1;
	}

	*a_pu2Result = pBuff;

	return 0;
}

static int s4AF_WriteReg(u16 a_u2Addr, u16 a_u2Data)
{
	char puSendCmd[2] = { (char)a_u2Addr, (char)a_u2Data };

	g_pstAF_I2Cclient->addr = AF_I2C_SLAVE_ADDR >> 1;

	if (i2c_master_send(g_pstAF_I2Cclient, puSendCmd, 2) < 0) {
		LOG_INF("I2C write failed!!\n");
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
	LOG_INF("+\n");

	if (*g_pAF_Opened == 1) {
		g_pstAF_I2Cclient->addr = AF_I2C_SLAVE_ADDR >> 1;
		mdelay(5);
		if (i2c_smbus_write_byte_data(g_pstAF_I2Cclient, 0x02, 0x40) < 0)
			return -1;
		mdelay(3);
		if (i2c_smbus_write_byte_data(g_pstAF_I2Cclient, 0x02, 0x00) < 0)
			return -1;

		spin_lock(g_pAF_SpinLock);
		*g_pAF_Opened = 2;
		spin_unlock(g_pAF_SpinLock);
	}

	LOG_INF("-\n");

	return 0;
}

static inline int setVCMPos(unsigned long a_u4Position)
{
	if (s4AF_WriteReg(0x0, (u16)((a_u4Position >> 2) & 0xff)) < 0)
		return -1;

	return s4AF_WriteReg(0x1, (u16)((a_u4Position & 0x3) << 6));
}

static inline int moveAF(unsigned long a_u4Position)
{
	if (setVCMPos(a_u4Position) == 0) {
		g_u4CurrPosition = a_u4Position;
		return 0;
	}

	LOG_INF("set I2C failed when moving the motor\n");
	return -1;
}

static void softStart(unsigned long a_u4Position)
{
	int remain = a_u4Position - 700;
	int pos = 700;
	int step;

	setVCMPos(700);
	mdelay(10);

	while (remain > 0) {
		step = pos < 800 ? 100 : 50;
		setVCMPos(pos);
		mdelay(10);
		remain -= step;
		pos += step;
	}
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

long OBSIDIAN_AK7314AF_Ioctl(struct file *a_pstFile, unsigned int a_u4Command,
			     unsigned long a_u4Param)
{
	long i4RetValue = 0;

	switch (a_u4Command) {
	case AFIOC_G_MOTORINFO:
		i4RetValue = getAFInfo((__user struct stAF_MotorInfo *)a_u4Param);
		break;
	case AFIOC_T_MOVETO:
		if (g_u4AF_SetInitPos == 1) {
			if (a_u4Param > 700)
				softStart(a_u4Param);
			g_u4AF_SetInitPos = 0;
		}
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

int OBSIDIAN_AK7314AF_Release(struct inode *a_pstInode, struct file *a_pstFile)
{
	unsigned long pos;

	LOG_INF("Start\n");

	if (*g_pAF_Opened == 2) {
		pos = g_u4CurrPosition;
		if (pos > 400) {
			setVCMPos(400);
			mdelay(12);
			pos = 400;
		}
		while (pos > 100) {
			pos -= 50;
			setVCMPos(pos);
			mdelay(7);
		}
		s4AF_WriteReg(0x02, 0x40);
	}

	if (*g_pAF_Opened) {
		LOG_INF("Free\n");
		spin_lock(g_pAF_SpinLock);
		*g_pAF_Opened = 0;
		spin_unlock(g_pAF_SpinLock);
	}

	LOG_INF("End\n");

	return 0;
}

int OBSIDIAN_AK7314AF_PowerDown(struct i2c_client *pstAF_I2Cclient,
				int *pAF_Opened)
{
	g_pstAF_I2Cclient = pstAF_I2Cclient;
	g_pAF_Opened = pAF_Opened;

	LOG_INF("+\n");

	if (*g_pAF_Opened == 0) {
		unsigned short data = 0;
		int cnt = 0;

		while (1) {
			data = 0;
			s4AF_WriteReg(0x02, 0x20);
			s4AF_ReadReg(0x02, &data);
			LOG_INF("Addr : 0x02 , Data : %x\n", data);
			if (data == 0x20 || cnt == 1)
				break;
			cnt++;
		}
	}

	LOG_INF("-\n");

	return 0;
}

int OBSIDIAN_AK7314AF_SetI2Cclient(struct i2c_client *pstAF_I2Cclient,
				   spinlock_t *pAF_SpinLock, int *pAF_Opened)
{
	g_pstAF_I2Cclient = pstAF_I2Cclient;
	g_pAF_SpinLock = pAF_SpinLock;
	g_pAF_Opened = pAF_Opened;
	g_u4AF_SetInitPos = 1;

	initAF();

	return 1;
}

int OBSIDIAN_AK7314AF_GetFileName(unsigned char *pFileName)
{
	pFileName[0] = '\0';
	return 1;
}
