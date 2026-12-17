/**
  ******************************************************************************
  * @file    mpl3115a2s_reg.h
  * @author  Sensors Software Solution Team
  * @brief   This file contains all the functions prototypes for the
  *          mpl3115a2s_reg.c driver.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef MPL3115A2S_REG_H
#define MPL3115A2S_REG_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stddef.h>

/**
  * @addtogroup    MPL3115A2S
  * @brief       This file provides a set of functions needed to drive the
  *              mpl3115a2s pressure sensor.
  * @{
  *
  */

/** @defgroup endiannes_def Endianness definitions
  * @{
  *
  */

#ifndef DRV_BYTE_ORDER
#ifndef __BYTE_ORDER__

#define DRV_LITTLE_ENDIAN 1234
#define DRV_BIG_ENDIAN    4321

/** if _BYTE_ORDER is not defined, choose the endianness of your architecture
  * by uncommenting the define which fits your platform endianness
  */
//#define DRV_BYTE_ORDER    DRV_BIG_ENDIAN
#define DRV_BYTE_ORDER    DRV_LITTLE_ENDIAN

#else /* defined __BYTE_ORDER__ */

#define DRV_LITTLE_ENDIAN  __ORDER_LITTLE_ENDIAN__
#define DRV_BIG_ENDIAN     __ORDER_BIG_ENDIAN__
#define DRV_BYTE_ORDER     __BYTE_ORDER__

#endif /* __BYTE_ORDER__*/
#endif /* DRV_BYTE_ORDER */

typedef struct
{
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
  uint8_t bit0                         : 1;
  uint8_t bit1                         : 1;
  uint8_t bit2                         : 1;
  uint8_t bit3                         : 1;
  uint8_t bit4                         : 1;
  uint8_t bit5                         : 1;
  uint8_t bit6                         : 1;
  uint8_t bit7                         : 1;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
  uint8_t bit7                         : 1;
  uint8_t bit6                         : 1;
  uint8_t bit5                         : 1;
  uint8_t bit4                         : 1;
  uint8_t bit3                         : 1;
  uint8_t bit2                         : 1;
  uint8_t bit1                         : 1;
  uint8_t bit0                         : 1;
#endif /* DRV_BYTE_ORDER */
} bitwise_t;

/**
  * @}
  *
  */

/** @defgroup  Interfaces_Functions
  * @brief       This section provide a set of functions used to read and
  *              write a generic register of the device.
  *              MANDATORY: return 0 -> no Error.
  * @{
  *
  */

typedef int32_t (*stmdev_write_ptr)(void *, uint8_t, const uint8_t *, uint16_t);
typedef int32_t (*stmdev_read_ptr)(void *, uint8_t, uint8_t *, uint16_t);
typedef void (*stmdev_mdelay_ptr)(uint32_t millisec);

/* STdC-style context */
typedef struct
{
  /** Component mandatory fields **/
  stmdev_write_ptr  write_reg;
  stmdev_read_ptr   read_reg;
  /** Component optional fields **/
  stmdev_mdelay_ptr   mdelay;
  /** Customizable optional pointer **/
  void *handle;

  /** private data **/
  void *priv_data;
} stmdev_ctx_t;

typedef struct
{
  /* per driver instance private data */
} mpl3115a2s_priv_t;

/**
  * @}
  *
  */

/** @defgroup MPL3115A2S_Info Device Information
  * @{
  *
  */

#define MPL3115A2S_SETB 1  /* Set Bit */
#define MPL3115A2S_RSTB 0  /* Reset Bit */

#define BAR_MODE 0
#define ALT_MODE 1

/* MPL3115A2S I2C addresses */
#define MPL3115A2S_I2C_ADDRESS     (0x60 << 1)  /*MPL3115A2 Address*/
#define MPL3115A2S_WHOAMI_VALUE    (0xC4)  /*!< Who AM I address. */
#define FXPQ3115A2S_WHOAMI_VALUE   (0xC5)  /*!< Who AM I address. */

/* MPL3115A2S raw data size. */
#define MPL3115A2S_DATA_SIZE (5) /* 3 byte Pressure/Altitude and 2 byte Temperature. */
/* The Auto Acquisition Time Step (ODR) can be set only in powers of 2
 * (i.e. 2^x, where x is the SAMPLING_EXPONENT).
 *  This gives a range of 1 second to 2^15 seconds (9 hours). */
#define MPL3115A2S_SAMPLING_EXPONENT (0) /* 1 seconds */

/* MPL3115A2S conversion factors. */
#define MPL3115A2S_PRESSURE_CONV_FACTOR (4)     /* Will give Pascals */
#define MPL3115A2S_ALTITUDE_CONV_FACTOR (16)  /* Will give meters above MSL */
#define MPL3115A2S_TEMPERATURE_CONV_FACTOR (256) /* Will give �C */

/* MPL3115A2S INT Pins */
#define MPL3115A2S_INT1              (1)
#define MPL3115A2S_INT2              (0)
#define MPL3115A2S_INT_NOT_ASSIGNED  (255)
#define MPL3115A2S_INTPOL_HIGH       (1)
#define MPL3115A2S_INTPOL_LOW        (0)

/* The MPL3115A2S Sensor Internal Register Map. */

#define MPL3115A2S_STATUS                 0x00
#define MPL3115A2S_OUT_P_MSB              0x01
#define MPL3115A2S_OUT_P_CSB              0x02
#define MPL3115A2S_OUT_P_LSB              0x03
#define MPL3115A2S_OUT_T_MSB              0x04
#define MPL3115A2S_OUT_T_LSB              0x05
#define MPL3115A2S_DR_STATUS              0x06
#define MPL3115A2S_OUT_P_DELTA_MSB        0x07
#define MPL3115A2S_OUT_P_DELTA_CSB        0x08
#define MPL3115A2S_OUT_P_DELTA_LSB        0x09
#define MPL3115A2S_OUT_T_DELTA_MSB        0x0A
#define MPL3115A2S_OUT_T_DELTA_LSB        0x0B
#define MPL3115A2S_WHO_AM_I               0x0C
#define MPL3115A2S_F_STATUS               0x0D
#define MPL3115A2S_F_DATA                 0x0E
#define MPL3115A2S_F_SETUP                0x0F
#define MPL3115A2S_TIME_DLY               0x10
#define MPL3115A2S_SYSMOD                 0x11
#define MPL3115A2S_INT_SOURCE             0x12
#define MPL3115A2S_PT_DATA_CFG            0x13
#define MPL3115A2S_BAR_IN_MSB             0x14
#define MPL3115A2S_BAR_IN_LSB             0x15
#define MPL3115A2S_P_TGT_MSB              0x16
#define MPL3115A2S_P_TGT_LSB              0x17
#define MPL3115A2S_T_TGT                  0x18
#define MPL3115A2S_P_WND_MSB              0x19
#define MPL3115A2S_P_WND_LSB              0x1A
#define MPL3115A2S_T_WND                  0x1B
#define MPL3115A2S_P_MIN_MSB              0x1C
#define MPL3115A2S_P_MIN_CSB              0x1D
#define MPL3115A2S_P_MIN_LSB              0x1E
#define MPL3115A2S_T_MIN_MSB              0x1F
#define MPL3115A2S_T_MIN_LSB              0x20
#define MPL3115A2S_P_MAX_MSB              0x21
#define MPL3115A2S_P_MAX_CSB              0x22
#define MPL3115A2S_P_MAX_LSB              0x23
#define MPL3115A2S_T_MAX_MSB              0x24
#define MPL3115A2S_T_MAX_LSB              0x25
#define MPL3115A2S_CTRL_REG1              0x26
#define MPL3115A2S_CTRL_REG2              0x27
#define MPL3115A2S_CTRL_REG3              0x28
#define MPL3115A2S_CTRL_REG4              0x29
#define MPL3115A2S_CTRL_REG5              0x2A
#define MPL3115A2S_OFF_P                  0x2B
#define MPL3115A2S_OFF_T                  0x2C
#define MPL3115A2S_OFF_H                  0x2D

/**
  * @}
  *
  */

/** @defgroup bitfields_page_main Bitfields Page Main
  * @{
  *
  */

/*--------------------------------
** Register: STATUS
** Enum: MPL3115A2S_STATUS
** --
** Offset : 0x00 - Alias for DR_STATUS or F_STATUS.
** ------------------------------*/
typedef uint8_t MPL3115A2S_STATUS_t;


/*--------------------------------
** Register: OUT_P_MSB
** Enum: MPL3115A2S_OUT_P_MSB
** --
** Offset : 0x01 - Bits 12-19 of 20-bit real-time Pressure sample.
** ------------------------------*/
typedef uint8_t MPL3115A2S_OUT_P_MSB_t;


/*--------------------------------
** Register: OUT_P_CSB
** Enum: MPL3115A2S_OUT_P_CSB
** --
** Offset : 0x02 - Bits 4-11 of 20-bit real-time Pressure sample.
** ------------------------------*/
typedef uint8_t MPL3115A2S_OUT_P_CSB_t;


/*--------------------------------
** Register: OUT_P_LSB
** Enum: MPL3115A2S_OUT_P_LSB
** --
** Offset : 0x03 - Bits 0-3 of 20-bit real-time Pressure sample.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_ : 4;
    uint8_t pd : 4; /* 20-bit pressure measurement data bits 3:0 */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t pd : 4; /* 20-bit pressure measurement data bits 3:0 */
    uint8_t _reserved_ : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_OUT_P_LSB_t;

/*------------------------------*/

/*--------------------------------
** Register: OUT_T_MSB
** Enum: MPL3115A2S_OUT_T_MSB
** --
** Offset : 0x04 - Bits 4-11 of 12-bit real-time Temperature sample.
** ------------------------------*/
typedef uint8_t MPL3115A2S_OUT_T_MSB_t;


/*--------------------------------
** Register: OUT_T_LSB
** Enum: MPL3115A2S_OUT_T_LSB
** --
** Offset : 0x05 - Bits 0-3 of 12-bit real-time Temperature sample.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_ : 4;
    uint8_t pd : 4; /* 12-bit temperature measurement data bits 3:0 */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t pd : 4; /* 12-bit temperature measurement data bits 3:0 */
    uint8_t _reserved_ : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_OUT_T_LSB_t;

/*------------------------------*/

/*--------------------------------
** Register: DR_STATUS
** Enum: MPL3115A2S_DR_STATUS
** --
** Offset : 0x06 - Data-ready status information
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_ : 1;
    uint8_t tdr : 1; /* Temperature new Data Available. */
    uint8_t pdr : 1; /* Pressure/Altitude new data available. */
    uint8_t ptdr : 1; /* Pressure/Altitude OR Temperature data ready. */
    uint8_t _reserved_1 : 1;
    uint8_t tow : 1; /* Temperature data overwrite. */
    uint8_t pow : 1; /* Pressure/Altitude data overwrite. */
    uint8_t ptow : 1; /* Pressure/Altitude OR Temperature data overwrite. */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t ptow : 1; /* Pressure/Altitude OR Temperature data overwrite. */
    uint8_t pow : 1; /* Pressure/Altitude data overwrite. */
    uint8_t tow : 1; /* Temperature data overwrite. */
    uint8_t _reserved_1 : 1;
    uint8_t ptdr : 1; /* Pressure/Altitude OR Temperature data ready. */
    uint8_t pdr : 1; /* Pressure/Altitude new data available. */
    uint8_t tdr : 1; /* Temperature new Data Available. */
    uint8_t _reserved_ : 1;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_DR_STATUS_t;

/*
** DR_STATUS - Bit field value definitions
*/
/* Set to 1 whenever a Temperature data acquisition is read */
#define MPL3115A2S_DR_STATUS_TDR_DRDY ((uint8_t) 0x02)
/* Set to 1 whenever a new Pressure/Altitude data acquisition is completed */
#define MPL3115A2S_DR_STATUS_PDR_DRDY ((uint8_t) 0x04)
/* Signals that a new acquisition for either Pressure/Altitude or Temp is available */
#define MPL3115A2S_DR_STATUS_PTDR_DRDY ((uint8_t) 0x08)
/* Set to 1 whenever a new Temp acquisition is completed before the retrieval of previous data */
#define MPL3115A2S_DR_STATUS_TOW_OWR  ((uint8_t) 0x20)
/* Set to 1 whenever a new Pressure/Altitude acquisition is completed before the retrieval
   of previous data */
#define MPL3115A2S_DR_STATUS_POW_OWR  ((uint8_t) 0x40)
/* Set to 1 whenever new data is acquired before completing the retrieval of the previous set */
#define MPL3115A2S_DR_STATUS_PTOW_OWR ((uint8_t) 0x80)
/*------------------------------*/

/*--------------------------------
** Register: OUT_P_DELTA_MSB
** Enum: MPL3115A2S_OUT_P_DELTA_MSB
** --
** Offset : 0x07 - Bits 12-19 of 20-bit Pressure change data.
** ------------------------------*/
typedef uint8_t MPL3115A2S_OUT_P_DELTA_MSB_t;

/*--------------------------------
** Register: OUT_P_DELTA_CSB
** Enum: MPL3115A2S_OUT_P_DELTA_CSB
** --
** Offset : 0x08 - Bits 4-11 of 20-bit Pressure change data.
** ------------------------------*/
typedef uint8_t MPL3115A2S_OUT_P_DELTA_CSB_t;

/*--------------------------------
** Register: OUT_P_DELTA_LSB
** Enum: MPL3115A2S_OUT_P_DELTA_LSB
** --
** Offset : 0x09 - Bits 0-3 of 20-bit Pressure change data.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_ : 4;
    uint8_t pcd : 4; /* 20-bit pressure change measurement data bits 3:0 */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t pcd : 4; /* 20-bit pressure change measurement data bits 3:0 */
    uint8_t _reserved_ : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_OUT_P_DELTA_LSB_t;

/*------------------------------*/

/*--------------------------------
** Register: OUT_T_DELTA_MSB
** Enum: MPL3115A2S_OUT_T_DELTA_MSB
** --
** Offset : 0x0A - Bits 4-11 of 12-bit Temperature change data.
** ------------------------------*/
typedef uint8_t MPL3115A2S_OUT_T_DELTA_MSB_t;

/*--------------------------------
** Register: OUT_T_DELTA_LSB
** Enum: MPL3115A2S_OUT_T_DELTA_LSB
** --
** Offset : 0x0B - Bits 0-3 of 12-bit Temperature change data.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_ : 4;
    uint8_t tcd : 4; /* 12-bit temperature change measurement data bits 3:0 */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t tcd : 4; /* 12-bit temperature change measurement data bits 3:0 */
    uint8_t _reserved_ : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_OUT_T_DELTA_LSB_t;

/*------------------------------*/

/*--------------------------------
** Register: WHO_AM_I
** Enum: MPL3115A2S_WHO_AM_I
** --
** Offset : 0x0C - Fixed Device ID Number.
** ------------------------------*/
typedef uint8_t MPL3115A2S_WHO_AM_I_t;

/*--------------------------------
** Register: F_STATUS
** Enum: MPL3115A2S_F_STATUS
** --
** Offset : 0x0D - FIFO Status: No FIFO event detected.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t f_cnt : 6; /* FIFO sample counter. F_CNT[5:0] number of samples in the FIFO buffer */
    uint8_t f_wmkf_flag : 1; /*  FIFO Watermark event */
    uint8_t f_ovf : 1; /* FIFO overflow event. */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t f_ovf : 1; /* FIFO overflow event. */
    uint8_t f_wmkf_flag : 1; /*  FIFO Watermark event */
    uint8_t f_cnt : 6; /* FIFO sample counter. F_CNT[5:0] number of samples in the FIFO buffer */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_F_STATUS_t;

/*
** F_STATUS - Bit field value definitions
*/
#define MPL3115A2S_F_STATUS_F_WMKF_FLAG_NOEVT  ((uint8_t) 0x00) /* No FIFO WMKF event detected. */
#define MPL3115A2S_F_STATUS_F_WMKF_FLAG_EVTDET ((uint8_t) 0x40) /* FIFO WMKF event detected. */
#define MPL3115A2S_F_STATUS_F_OVF_NOOVFL       ((uint8_t) 0x00) /* No FIFO OVF events detected. */
#define MPL3115A2S_F_STATUS_F_OVF_OVFLDET      ((uint8_t) 0x80) /* FIFO OVF event detected. */
/*------------------------------*/

/*--------------------------------
** Register: F_DATA
** Enum: MPL3115A2S_F_DATA
** --
** Offset : 0x0E - FIFO 8-bit data access.
** ------------------------------*/
typedef uint8_t MPL3115A2S_F_DATA_t;

/*--------------------------------
** Register: F_SETUP
** Enum: MPL3115A2S_F_SETUP
** --
** Offset : 0x0F - FIFO setup.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t f_wmrk : 6; /*  FIFO Event Sample Count Watermark. */
    uint8_t f_mode : 2; /*  FIFO buffer overflow mode. */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t f_mode : 2; /*  FIFO buffer overflow mode. */
    uint8_t f_wmrk : 6; /*  FIFO Event Sample Count Watermark. */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_F_SETUP_t;

/*
** F_SETUP - Bit field value definitions
*/
/* FIFO is disabled. */
#define MPL3115A2S_F_SETUP_F_MODE_FIFO_OFF ((uint8_t) 0x00)
/* FIFO contains the most recent samples when overflowed (circular buffer) */
#define MPL3115A2S_F_SETUP_F_MODE_CIR_MODE ((uint8_t) 0x40)
/* FIFO stops accepting new samples when overflowed. */
#define MPL3115A2S_F_SETUP_F_MODE_STOP_MODE ((uint8_t) 0x80)
/*------------------------------*/

/*--------------------------------
** Register: TIME_DLY
** Enum: MPL3115A2S_TIME_DLY
** --
** Offset : 0x10 - Time since FIFO overflow.
** ------------------------------*/
typedef uint8_t MPL3115A2S_TIME_DLY_t;

/*--------------------------------
** Register: SYSMOD
** Enum: MPL3115A2S_SYSMOD
** --
** Offset : 0x11 - Current system mode.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t sysmod : 1; /* System mode data bit 0. */
    uint8_t _reserved_ : 7;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t _reserved_ : 7;
    uint8_t sysmod : 1; /* System mode data bit 0. */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_SYSMOD_t;

/*
** SYSMOD - Bit field value definitions
*/
#define MPL3115A2S_SYSMOD_SYSMOD_STANDBY ((uint8_t) 0x00) /* STANDBY Mode. */
#define MPL3115A2S_SYSMOD_SYSMOD_ACTIVE  ((uint8_t) 0x01) /* ACTIVE Mode. */
/*------------------------------*/

/*--------------------------------
** Register: INT_SOURCE
** Enum: MPL3115A2S_INT_SOURCE
** --
** Offset : 0x12 - Interrupt status. The bits that are set (logic 1)
** indicate which function has asserted its interrupt and conversely,
** bits that are cleared (logic 0) indicate function has not asserted its interrupt.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t src_tchg : 1; /* Delta T interrupt status bit. */
    uint8_t src_pchg : 1; /* Delta P interrupt status bit. */
    uint8_t src_tth : 1; /* Temperature threshold interrupt. */
    uint8_t src_pth : 1; /* Altitude/Pressure threshold interrupt. */
    uint8_t src_tw : 1; /* Temperature alerter status bit near or equal to target temperature. */
    uint8_t src_pw : 1; /* Altitude/Pressure alerter status bit near or equal to target */
                          /* Pressure/Altitude. */
    uint8_t src_fifo : 1; /* FIFO interrupt status bit. */
    uint8_t src_drdy : 1; /* Data ready interrupt status bit. */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t src_drdy : 1; /* Data ready interrupt status bit. */
    uint8_t src_fifo : 1; /* FIFO interrupt status bit. */
    uint8_t src_pw : 1; /* Altitude/Pressure alerter status bit near or equal to target */
                          /* Pressure/Altitude. */
    uint8_t src_tw : 1; /* Temperature alerter status bit near or equal to target temperature. */
    uint8_t src_pth : 1; /* Altitude/Pressure threshold interrupt. */
    uint8_t src_tth : 1; /* Temperature threshold interrupt. */
    uint8_t src_pchg : 1; /* Delta P interrupt status bit. */
    uint8_t src_tchg : 1; /* Delta T interrupt status bit. */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_INT_SOURCE_t;

/*------------------------------*/

/*--------------------------------
** Register: PT_DATA_CFG
** Enum: MPL3115A2S_PT_DATA_CFG
** --
** Offset : 0x13 - Data event flag configuration.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t tdefe : 1; /* Data event flag enable on new Temperature data. */
    uint8_t pdefe : 1; /* Data event flag enable on new Pressure/Altitude data. */
    uint8_t drem : 1; /* Data ready event mode. */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t drem : 1; /* Data ready event mode. */
    uint8_t pdefe : 1; /* Data event flag enable on new Pressure/Altitude data. */
    uint8_t tdefe : 1; /* Data event flag enable on new Temperature data. */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_PT_DATA_CFG_t;

/*
** PT_DATA_CFG - Bit field value definitions
*/
/* Temp Event detection disabled. */
#define MPL3115A2S_PT_DATA_CFG_TDEFE_DISABLED ((uint8_t) 0x00)
/* Temp Event detection enabled */
#define MPL3115A2S_PT_DATA_CFG_TDEFE_ENABLED  ((uint8_t) 0x01)
/* Pressure/Altitude Event detection disabled. */
#define MPL3115A2S_PT_DATA_CFG_PDEFE_DISABLED ((uint8_t) 0x00)
/* Pressure/Altitude Event detection enabled */
#define MPL3115A2S_PT_DATA_CFG_PDEFE_ENABLED  ((uint8_t) 0x02)
/* Pressure/Altitude or Temp Event detection disabled. */
#define MPL3115A2S_PT_DATA_CFG_DREM_DISABLED  ((uint8_t) 0x00)
/* Pressure/Altitude or Temp Event detection enabled */
#define MPL3115A2S_PT_DATA_CFG_DREM_ENABLED   ((uint8_t) 0x04)
/*------------------------------*/

/*--------------------------------
** Register: BAR_IN_MSB
** Enum: MPL3115A2S_BAR_IN_MSB
** --
** Offset : 0x14 - Bits 8-15 of Barometric input for Altitude calculation.
** ------------------------------*/
typedef uint8_t MPL3115A2S_BAR_IN_MSB_t;

/*--------------------------------
** Register: BAR_IN_LSB
** Enum: MPL3115A2S_BAR_IN_LSB
** --
** Offset : 0x15 - Bits 0-7 of Barometric input for Altitude calculation.
** ------------------------------*/
typedef uint8_t MPL3115A2S_BAR_IN_LSB_t;

/*--------------------------------
** Register: P_TGT_MSB
** Enum: MPL3115A2S_P_TGT_MSB
** --
** Offset : 0x16 - Bits 8-15 of Pressure/Altitude target value.
** ------------------------------*/
typedef uint8_t MPL3115A2S_P_TGT_MSB_t;

/*--------------------------------
** Register: P_TGT_LSB
** Enum: MPL3115A2S_P_TGT_LSB
** --
** Offset : 0x17 - Bits 0-7 of Pressure/Altitude target value.
** ------------------------------*/
typedef uint8_t MPL3115A2S_P_TGT_LSB_t;

/*--------------------------------
** Register: T_TGT
** Enum: MPL3115A2S_T_TGT
** --
** Offset : 0x18 - Temperature target value.
** ------------------------------*/
typedef uint8_t MPL3115A2S_T_TGT_t;

/*--------------------------------
** Register: P_WND_MSB
** Enum: MPL3115A2S_P_WND_MSB
** --
** Offset : 0x19 - Bits 8-15 of Pressure/Altitude window value.
** ------------------------------*/
typedef uint8_t MPL3115A2S_P_WND_MSB_t;

/*--------------------------------
** Register: P_WND_LSB
** Enum: MPL3115A2S_P_WND_LSB
** --
** Offset : 0x1A - Bits 0-7 of Pressure/Altitude window value.
** ------------------------------*/
typedef uint8_t MPL3115A2S_P_WND_LSB_t;

/*--------------------------------
** Register: T_WND
** Enum: MPL3115A2S_T_WND
** --
** Offset : 0x1B - Temperature window value.
** ------------------------------*/
typedef uint8_t MPL3115A2S_T_WND_t;

/*--------------------------------
** Register: P_MIN_MSB
** Enum: MPL3115A2S_P_MIN_MSB
** --
** Offset : 0x1C - Bits 12-19 of 20-bit Minimum Pressure/Altitude data.
** ------------------------------*/
typedef uint8_t MPL3115A2S_P_MIN_MSB_t;

/*--------------------------------
** Register: P_MIN_CSB
** Enum: MPL3115A2S_P_MIN_CSB
** --
** Offset : 0x1D - Bits 4-11 of 20-bit Minimum Pressure/Altitude data.
** ------------------------------*/
typedef uint8_t MPL3115A2S_P_MIN_CSB_t;

/*--------------------------------
** Register: P_MIN_LSB
** Enum: MPL3115A2S_P_MIN_LSB
** --
** Offset : 0x1E - Bits 0-3 of 20-bit Minimum Pressure/Altitude data.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_ : 4;
    uint8_t minpad : 4; /* 20-bit Minimum Pressure/Altitude data bits 3:0 */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t minpad : 4; /* 20-bit Minimum Pressure/Altitude data bits 3:0 */
    uint8_t _reserved_ : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_P_MIN_LSB_t;

/*------------------------------*/

/*--------------------------------
** Register: T_MIN_MSB
** Enum: MPL3115A2S_T_MIN_MSB
** --
** Offset : 0x1F - Bits 4-11 of 12-bit Minimum Temperature data.
** ------------------------------*/
typedef uint8_t MPL3115A2S_T_MIN_MSB_t;

/*--------------------------------
** Register: T_MIN_LSB
** Enum: MPL3115A2S_T_MIN_LSB
** --
** Offset : 0x20 - Bits 0-3 of 12-bit Minimum Temperature data.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_ : 4;
    uint8_t mintd : 4; /* 12-bit Minimum Temperature data bits 3:0 */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t mintd : 4; /* 12-bit Minimum Temperature data bits 3:0 */
    uint8_t _reserved_ : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_T_MIN_LSB_t;

/*------------------------------*/

/*--------------------------------
** Register: P_MAX_MSB
** Enum: MPL3115A2S_P_MAX_MSB
** --
** Offset : 0x21 - Bits 12-19 of 20-bit Maximum Pressure/Altitude data.
** ------------------------------*/
typedef uint8_t MPL3115A2S_P_MAX_MSB_t;

/*--------------------------------
** Register: P_MAX_CSB
** Enum: MPL3115A2S_P_MAX_CSB
** --
** Offset : 0x22 - Bits 4-11 of 20-bit Maximum Pressure/Altitude data.
** ------------------------------*/
typedef uint8_t MPL3115A2S_P_MAX_CSB_t;

/*--------------------------------
** Register: P_MAX_LSB
** Enum: MPL3115A2S_P_MAX_LSB
** --
** Offset : 0x23 - Bits 0-3 of 20-bit Maximum Pressure/Altitude data.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_ : 4;
    uint8_t maxpad : 4; /* 20-bit Maximum Pressure/Altitude data bits 3:0 */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t maxpad : 4; /* 20-bit Maximum Pressure/Altitude data bits 3:0 */
    uint8_t _reserved_ : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_P_MAX_LSB_t;

/*------------------------------*/

/*--------------------------------
** Register: T_MAX_MSB
** Enum: MPL3115A2S_T_MAX_MSB
** --
** Offset : 0x24 - Bits 4-11 of 12-bit Maximum Temperature data.
** ------------------------------*/
typedef uint8_t MPL3115A2S_T_MAX_MSB_t;

/*--------------------------------
** Register: T_MAX_LSB
** Enum: MPL3115A2S_T_MAX_LSB
** --
** Offset : 0x25 - Bits 0-3 of 12-bit Maximum Temperature data.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_ : 4;
    uint8_t maxtd : 4; /* 12-bit Maximum Temperature data bits 3:0. */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t maxtd : 4; /* 12-bit Maximum Temperature data bits 3:0. */
    uint8_t _reserved_ : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_T_MAX_LSB_t;

/*------------------------------*/

/*--------------------------------
** Register: CTRL_REG1
** Enum: MPL3115A2S_CTRL_REG1
** --
** Offset : 0x26 - Control Register 1: Modes, Oversampling.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t sbyb : 1; /* Operation Mode. */
    uint8_t ost : 1; /* OST bit to initiate a measurement immediately */
    uint8_t rst : 1; /* Software Reset. This bit is used to activate the software reset. */
    uint8_t os : 3; /* Oversample Ratio. These bits select the oversampling ratio. */
    uint8_t raw : 1; /* RAW output mode. RAW bit will output ADC data with no post processing,*/
                     /* except for oversampling */
    uint8_t alt : 1; /* Altimeter-Barometer mode */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t alt : 1; /* Altimeter-Barometer mode */
    uint8_t raw : 1; /* RAW output mode. RAW bit will output ADC data with no post processing,*/
                     /* except for oversampling */
    uint8_t os : 3; /* Oversample Ratio. These bits select the oversampling ratio. */
    uint8_t rst : 1; /* Software Reset. This bit is used to activate the software reset. */
    uint8_t ost : 1; /* OST bit to initiate a measurement immediately */
    uint8_t sbyb : 1; /* Operation Mode. */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_CTRL_REG1_t;

/*
** CTRL_REG1 - Bit field value definitions
*/
#define MPL3115A2S_CTRL_REG1_SBYB_STANDBY ((uint8_t) 0x00) /* Standby Mode */
#define MPL3115A2S_CTRL_REG1_SBYB_ACTIVE  ((uint8_t) 0x01) /* Active Mode */
#define MPL3115A2S_CTRL_REG1_OST_RESET ((uint8_t) 0x00) /* Reset OST Bit */
#define MPL3115A2S_CTRL_REG1_OST_SET ((uint8_t) 0x02) /* SET OST Bit */
#define MPL3115A2S_CTRL_REG1_RST_DIS ((uint8_t) 0x00) /* Device reset disabled */
#define MPL3115A2S_CTRL_REG1_RST_EN ((uint8_t) 0x04) /* Device reset enabled */
#define MPL3115A2S_CTRL_REG1_OS_OSR_1 ((uint8_t) 0x00) /* OSR = 1, Min Time Between Samples 6 ms */
#define MPL3115A2S_CTRL_REG1_OS_OSR_2 ((uint8_t) 0x08) /* OSR = 2, Min Time Between Samples 10 ms */
#define MPL3115A2S_CTRL_REG1_OS_OSR_4 ((uint8_t) 0x10) /* OSR = 4, Min Time Between Samples 18 ms */
#define MPL3115A2S_CTRL_REG1_OS_OSR_8 ((uint8_t) 0x18) /* OSR = 8, Min Time Between Samples 34 ms */
#define MPL3115A2S_CTRL_REG1_OS_OSR_16 ((uint8_t) 0x20) /* OSR = 16, Min Time Between Samples 66 ms */
#define MPL3115A2S_CTRL_REG1_OS_OSR_32 ((uint8_t) 0x28) /* OSR = 32, Min Time Between Samples 130 ms */
#define MPL3115A2S_CTRL_REG1_OS_OSR_64 ((uint8_t) 0x30) /* OSR = 64, Min Time Between Samples 258 ms */
#define MPL3115A2S_CTRL_REG1_OS_OSR_128 ((uint8_t) 0x38) /* OSR = 128, Min Time Between Samples 512 ms */
#define MPL3115A2S_CTRL_REG1_RAW_DIS ((uint8_t) 0x00) /* Raw output disabled. */
#define MPL3115A2S_CTRL_REG1_RAW_EN  ((uint8_t) 0x40) /* Raw output enabled. */
#define MPL3115A2S_CTRL_REG1_ALT_ALT ((uint8_t) 0x80) /* Altimeter Mode. */
#define MPL3115A2S_CTRL_REG1_ALT_BAR ((uint8_t) 0x00) /* Barometer Mode. */
/*------------------------------*/



/*--------------------------------
** Register: CTRL_REG2
** Enum: MPL3115A2S_CTRL_REG2
** --
** Offset : 0x27 - Control Register 2: Acquisition time step.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t st : 4; /* Auto acquisition time step */
    uint8_t alarm_sel : 1; /* The bit selects the Target value for SRC_PW/SRC_TW and SRC_PTH/SRC_TTH. */
    uint8_t load_output : 1; /* Load the target values for SRC_PW/SRC_TW and SRC_PTH/SRC_TTH */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t load_output : 1; /* Load the target values for SRC_PW/SRC_TW and SRC_PTH/SRC_TTH */
    uint8_t alarm_sel : 1; /* The bit selects the Target value for SRC_PW/SRC_TW and SRC_PTH/SRC_TTH. */
    uint8_t st : 4; /* Auto acquisition time step */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_CTRL_REG2_t;

/*
** CTRL_REG2 - Bit field value definitions
*/
/* P_TGT_MSB, P_TGT_LSB and T_TGT are used */
#define MPL3115A2S_CTRL_REG2_ALARM_SEL_USE_TGT ((uint8_t) 0x00)
/* OUT_P/OUT_T are used */
#define MPL3115A2S_CTRL_REG2_ALARM_SEL_USE_OUT ((uint8_t) 0x10)
/* Do not load OUT_P/OUT_T as target values */
#define MPL3115A2S_CTRL_REG2_LOAD_OUTPUT_DNL   ((uint8_t) 0x00)
/*  The next values of OUT_P/OUT_T are used */
#define MPL3115A2S_CTRL_REG2_LOAD_OUTPUT_NXT_VAL ((uint8_t) 0x20)
/*------------------------------*/

/*--------------------------------
** Register: CTRL_REG3
** Enum: MPL3115A2S_CTRL_REG3
** --
** Offset : 0x28 - Control Register 3: Interrupt pin configuration.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t pp_od2 : 1; /* Configures the interrupt INT2 to Push-Pull or in Open Drain */
    uint8_t ipol2 : 1; /* Interrupt Polarity active high, or active low on interrupt pad INT2 */
    uint8_t _reserved_ : 2;
    uint8_t pp_od1 : 1; /* Configures the interrupt INT1 to Push-Pull or in Open Drain */
    uint8_t ipol1 : 1; /* Interrupt Polarity active high, or active low on interrupt pad INT1 */
    uint8_t _reserved_1 : 2;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t _reserved_1 : 2;
    uint8_t ipol1 : 1; /* Interrupt Polarity active high, or active low on interrupt pad INT1 */
    uint8_t pp_od1 : 1; /* Configures the interrupt INT1 to Push-Pull or in Open Drain */
    uint8_t _reserved_ : 2;
    uint8_t ipol2 : 1; /* Interrupt Polarity active high, or active low on interrupt pad INT2 */
    uint8_t pp_od2 : 1; /* Configures the interrupt INT2 to Push-Pull or in Open Drain */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_CTRL_REG3_t;

/*
** CTRL_REG3 - Bit field value definitions
*/
#define MPL3115A2S_CTRL_REG3_PP_OD2_INTPULLUP ((uint8_t) 0x00)  /*  Internal Pull-up.*/
#define MPL3115A2S_CTRL_REG3_PP_OD2_OPENDRAIN ((uint8_t) 0x01)  /*  Open drain.      */
#define MPL3115A2S_CTRL_REG3_IPOL2_LOW        ((uint8_t) 0x00)  /*  Active low.      */
#define MPL3115A2S_CTRL_REG3_IPOL2_HIGH       ((uint8_t) 0x02)  /*  Active high.     */
#define MPL3115A2S_CTRL_REG3_PP_OD1_INTPULLUP ((uint8_t) 0x00)  /*  Internal Pull-up.*/
#define MPL3115A2S_CTRL_REG3_PP_OD1_OPENDRAIN ((uint8_t) 0x10)  /*  Open drain.      */
#define MPL3115A2S_CTRL_REG3_IPOL1_LOW        ((uint8_t) 0x00)  /*  Active low.      */
#define MPL3115A2S_CTRL_REG3_IPOL1_HIGH       ((uint8_t) 0x20)  /*  Active high.     */
/*------------------------------*/

/*--------------------------------
** Register: CTRL_REG4
** Enum: MPL3115A2S_CTRL_REG4
** --
** Offset : 0x29 - Control Register 4: Interrupt enables.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t int_en_tchg : 1; /*  Temperature Change Interrupt Enable. */
    uint8_t int_en_pchg : 1; /*  Pressure Change Interrupt Enable. */
    uint8_t int_en_tth : 1; /*  Temperature Threshold Interrupt Enable. */
    uint8_t int_en_pth : 1; /*  Pressure Threshold Interrupt Enable. */
    uint8_t int_en_tw : 1; /*  Temperature window Interrupt Enable. */
    uint8_t int_en_pw : 1; /*  Pressure window Interrupt Enable. */
    uint8_t int_en_fifo : 1; /*  FIFO Interrupt Enable. */
    uint8_t int_en_drdy : 1; /*  Data Ready Interrupt Enable. */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t int_en_drdy : 1; /*  Data Ready Interrupt Enable. */
    uint8_t int_en_fifo : 1; /*  FIFO Interrupt Enable. */
    uint8_t int_en_pw : 1; /*  Pressure window Interrupt Enable. */
    uint8_t int_en_tw : 1; /*  Temperature window Interrupt Enable. */
    uint8_t int_en_pth : 1; /*  Pressure Threshold Interrupt Enable. */
    uint8_t int_en_tth : 1; /*  Temperature Threshold Interrupt Enable. */
    uint8_t int_en_pchg : 1; /*  Pressure Change Interrupt Enable. */
    uint8_t int_en_tchg : 1; /*  Temperature Change Interrupt Enable. */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_CTRL_REG4_t;

/*
** CTRL_REG4 - Bit field value definitions
*/
#define MPL3115A2S_CTRL_REG4_INT_EN_TCHG_INTDISABLED ((uint8_t) 0x00)
#define MPL3115A2S_CTRL_REG4_INT_EN_TCHG_INTENABLED ((uint8_t) 0x01)
#define MPL3115A2S_CTRL_REG4_INT_EN_PCHG_INTDISABLED ((uint8_t) 0x00)
#define MPL3115A2S_CTRL_REG4_INT_EN_PCHG_INTENABLED ((uint8_t) 0x02)
#define MPL3115A2S_CTRL_REG4_INT_EN_TTH_INTDISABLED ((uint8_t) 0x00)
#define MPL3115A2S_CTRL_REG4_INT_EN_TTH_INTENABLED ((uint8_t) 0x04)
#define MPL3115A2S_CTRL_REG4_INT_EN_PTH_INTDISABLED ((uint8_t) 0x00)
#define MPL3115A2S_CTRL_REG4_INT_EN_PTH_INTENABLED ((uint8_t) 0x08)
#define MPL3115A2S_CTRL_REG4_INT_EN_TW_INTDISABLED ((uint8_t) 0x00)
#define MPL3115A2S_CTRL_REG4_INT_EN_TW_INTENABLED  ((uint8_t) 0x10)
#define MPL3115A2S_CTRL_REG4_INT_EN_PW_INTDISABLED ((uint8_t) 0x00)
#define MPL3115A2S_CTRL_REG4_INT_EN_PW_INTENABLED  ((uint8_t) 0x20)
#define MPL3115A2S_CTRL_REG4_INT_EN_FIFO_INTDISABLED ((uint8_t) 0x00)
#define MPL3115A2S_CTRL_REG4_INT_EN_FIFO_INTENABLED ((uint8_t) 0x40)
#define MPL3115A2S_CTRL_REG4_INT_EN_DRDY_INTDISABLED ((uint8_t) 0x00)
#define MPL3115A2S_CTRL_REG4_INT_EN_DRDY_INTENABLED ((uint8_t) 0x80)
/*------------------------------*/

/*--------------------------------
** Register: CTRL_REG5
** Enum: MPL3115A2S_CTRL_REG5
** --
** Offset : 0x2A - Control Register 5: Interrupt output pin assignment.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t int_cfg_tchg : 1; /*  Temperature Change INT1/INT2 Configuration. */
    uint8_t int_cfg_pchg : 1; /*  Pressure Change INT1/INT2 Configuration. */
    uint8_t int_cfg_tth : 1; /*  Temperature Threshold INT1/INT2 Configuration. */
    uint8_t int_cfg_pth : 1; /*  Pressure Threshold INT1/INT2 Configuration. */
    uint8_t int_cfg_tw : 1; /*  Temperature window INT1/INT2 Configuration. */
    uint8_t int_cfg_pw : 1; /*  Pressure window INT1/INT2 Configuration. */
    uint8_t int_cfg_fifo : 1; /*  FIFO INT1/INT2 Configuration. */
    uint8_t int_cfg_drdy : 1; /*  Data Ready INT1/INT2 Configuration. */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t int_en_drdy : 1; /*  Data Ready INT1/INT2 Configuration. */
    uint8_t int_cfg_fifo : 1; /*  FIFO INT1/INT2 Configuration. */
    uint8_t int_cfg_pw : 1; /*  Pressure window INT1/INT2 Configuration. */
    uint8_t int_cfg_tw : 1; /*  Temperature window INT1/INT2 Configuration. */
    uint8_t int_cfg_pth : 1; /*  Pressure Threshold INT1/INT2 Configuration. */
    uint8_t int_cfg_tth : 1; /*  Temperature Threshold INT1/INT2 Configuration. */
    uint8_t int_cfg_pchg : 1; /*  Pressure Change INT1/INT2 Configuration. */
    uint8_t int_cfg_tchg : 1; /*  Temperature Change INT1/INT2 Configuration. */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} MPL3115A2S_CTRL_REG5_t;

/*
** CTRL_REG5 - Bit field value definitions
*/
#define MPL3115A2S_CTRL_REG5_INT_CFG_TCHG_INT2 ((uint8_t) 0x00) /* Interrupt routed to INT2 pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_TCHG_INT1 ((uint8_t) 0x01) /* Interrupt routed to INT1 Pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_PCHG_INT2 ((uint8_t) 0x00) /* Interrupt routed to INT2 pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_PCHG_INT1 ((uint8_t) 0x02) /* Interrupt routed to INT1 Pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_TTH_INT2  ((uint8_t) 0x00) /* Interrupt routed to INT2 pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_TTH_INT1  ((uint8_t) 0x04) /* Interrupt routed to INT1 Pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_PTH_INT2  ((uint8_t) 0x00) /* Interrupt routed to INT2 pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_PTH_INT1  ((uint8_t) 0x08) /* Interrupt routed to INT1 Pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_TW_INT2   ((uint8_t) 0x00) /* Interrupt routed to INT2 pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_TW_INT1   ((uint8_t) 0x10) /* Interrupt routed to INT1 Pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_PW_INT2   ((uint8_t) 0x00) /* Interrupt routed to INT2 pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_PW_INT1   ((uint8_t) 0x20) /* Interrupt routed to INT1 Pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_FIFO_INT2 ((uint8_t) 0x00) /* Interrupt routed to INT2 pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_FIFO_INT1 ((uint8_t) 0x40) /* Interrupt routed to INT1 Pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_DRDY_INT2 ((uint8_t) 0x00) /* Interrupt routed to INT2 pin */
#define MPL3115A2S_CTRL_REG5_INT_CFG_DRDY_INT1 ((uint8_t) 0x80) /* Interrupt routed to INT1 Pin */
/*------------------------------*/

/*--------------------------------
** Register: OFF_P
** Enum: MPL3115A2S_OFF_P
** --
** Offset : 0x2B - Pressure data offset.
** ------------------------------*/
typedef uint8_t MPL3115A2S_OFF_P_t;

/*--------------------------------
** Register: OFF_T
** Enum: MPL3115A2S_OFF_T
** --
** Offset : 0x2C - Temperature data offset.
** ------------------------------*/
typedef uint8_t MPL3115A2S_OFF_T_t;

/*--------------------------------
** Register: OFF_H
** Enum: MPL3115A2S_OFF_H
** --
** Offset : 0x2D - Altitude data offset.
** ------------------------------*/
typedef uint8_t MPL3115A2S_OFF_H_t;

/**
  * @}
  *
  */

/**
  * @defgroup Driver_Types Driver Types
  * @brief    This section provides the data types, enumerations, and
  *           structures used by the driver.
  * @{
  *
  */
typedef enum mpl3115a2s_mode
{
  STANDBY = 0,  /* STANDBY Mode*/
  ACTIVE  = 1,  /* Active  Mode.*/
} mpl3115a2s_mode_t;

typedef enum mpl3115a2s_int_type
{
  INT_NONE = 0,
  INT_CFG_TCHG = 0x1,
  INT_CFG_PCHG = 0x2,
  INT_CFG_TTH = 0x4,
  INT_CFG_PTH = 0x8,
  INT_CFG_TW = 0x10,
  INT_CFG_PW = 0x20,
  INT_CFG_FIFO = 0x40,
  INT_EN_DRDY = 0x80
}
mpl3115a2s_int_type_t;

/* mpl3115a2s INT pin Config */
typedef struct
{
  uint8_t int_pin; /* INT PINx */
  uint8_t int_pol; /* INT PINx Polarity */
  mpl3115a2s_int_type_t int_type;
} mpl3115a2s_intpin_config_t;

/* MPL3115 data buffer in Pressure Mode */
typedef struct {
  uint32_t timestamp;  /* Time stamp value in micro-seconds. */
  uint32_t pressure;   /* Sensor pressure output: unsigned 20-bits justified to MSBs. */
  int16_t temperature; /* Sensor temperature output */
} mpl3115a2s_pressuredata_t;

/* MPL3115 data buffer in Pressure Mode */
typedef struct {
  uint32_t timestamp;  /* Time stamp value in micro-seconds. */
  uint32_t altitude;    /* Sensor pressure/altitude output */
  int16_t temperature; /* Sensor temperature output */
} mpl3115a2s_altitudedata_t;

typedef enum mpl3115a2s_osr
{
  mpl3115a2s_OSR_1   = 0,
  mpl3115a2s_OSR_2   = 1,
  mpl3115a2s_OSR_4   = 2,
  mpl3115a2s_OSR_8   = 3,
  mpl3115a2s_OSR_16  = 4,
  mpl3115a2s_OSR_32  = 5,
  mpl3115a2s_OSR_64  = 6,
  mpl3115a2s_OSR_128 = 7
} mpl3115a2s_osr_t;

/**
  * @}
  *
  */

/**
  * @defgroup Driver_Functions Driver Functions
  * @brief    This section provides the public APIs used to configure,
  *           control, and retrieve data from the device.
  * @{
  *
  */

/**
  * @brief  MPL3115A2S generic device register read
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  reg   register to read
  * @param  data  pointer to buffer that store the data read(ptr)
  * @param  len   number of consecutive register to read
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_read_reg(stmdev_ctx_t *ctx, uint8_t reg,
                            uint8_t *data, uint16_t len);

/**
  * @brief  MPL3115A2S generic device register write
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  reg   register to write
  * @param  data  pointer to data to write in register reg(ptr)
  * @param  len   number of consecutive register to write
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_write_reg(stmdev_ctx_t *ctx, uint8_t reg,
                             const uint8_t *data, uint16_t len);

/**
  * @brief  MPL3115A2S get device ID
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  id    buffer that stores device id
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_device_id_get(stmdev_ctx_t *ctx, uint8_t *id);

/**
  * @brief  Perform a dummy read of the MPL3115A2S.
  *         Clears the interrupt status and discards any invalid
  *         data returned during device initialization.
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_dummy_read(stmdev_ctx_t *ctx);

/**
  * @brief  Set mode for MPL3115A2S device
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  mode  set mode value (Active or Standby)
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_mode_set(stmdev_ctx_t *ctx, uint8_t mode);

/**
  * @brief  Set Pressure or Altimeter Mode Config for MPL3115A2S device
  *
  * @param  ctx    read / write interface definitions(ptr)
  * @param  config Pressure or Altimeter mode config to set
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_config_set(stmdev_ctx_t *ctx, uint8_t config);

/**
  * @brief  Set OSR for MPL3115A2S device
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  osr   osr value to be set
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_osr_set(stmdev_ctx_t *ctx, mpl3115a2s_osr_t osr);

/**
  * @brief  Get OSR for MPL3115A2S device
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  osr   pointer to the buffer that stores osr value
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_osr_get(stmdev_ctx_t *ctx, mpl3115a2s_osr_t *osr);

/**
  * @brief  Set auto-aquisition time for MPL3115A2S device
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  st    auto-aquisition step time value to be set
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_auto_aquisition_set(stmdev_ctx_t *ctx, uint8_t st);

/**
  * @brief  Set one-shot for MPL3115A2S device
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_ost_set(stmdev_ctx_t *ctx);

/**
  * @brief  Get one-shot status for MPL3115A2S device
  *
  * @param  ost_get  pointer to the buffer that stores ost status
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_ost_get(stmdev_ctx_t *ctx, uint8_t *ost_get);

/**
  * @brief  Soft reset the MPL3115A2S device
  *
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_device_reset(stmdev_ctx_t *ctx);

/**
  * @brief  Enable DataReady for MPL3115A2S device
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  data_ready   pointer to the data ready field
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_enable_data_ready(stmdev_ctx_t *ctx);

/**
  * @brief  Route Interrupt for MPL3115A2S device to INT1 or INT2
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  int_config  INT PINx config
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_pin_int_route_set(stmdev_ctx_t *ctx, mpl3115a2s_intpin_config_t int_config);

/**
  * @brief  Check Data Ready status for MPL3115A2S device
  *
  * @param  ctx          read / write interface definitions(ptr)
  * @param  data_ready   Data Ready status value
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_check_data_ready(stmdev_ctx_t *ctx, uint8_t *data_ready);

/**
  * @brief  Enable Data Ready Interrupt for MPL3115A2S device
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_drdy_int_enable(stmdev_ctx_t *ctx);

/**
  * @brief   Enable an interrupt source for the MPL3115A2S device
  * @details This function enables the interrupt specified by the type
  *          parameter (e.g. DRDY, pressure/altitude threshold, and
  *          other supported MPL3115A2S interrupt sources).
  *
  * @param  ctx   Read/write interface definitions (ptr)
  * @param  type  Interrupt source to enable
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_pressure_int_enable(stmdev_ctx_t *ctx, mpl3115a2s_int_type_t type);

/**
  * @brief  Set target pressure/altitude value for MPL3115A2S event detection
  *
  * @param  ctx      read / write interface definitions(ptr)
  * @param  target   Target pressure/altitude value used by the event detection engine
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_pressure_target_set(stmdev_ctx_t *ctx, uint16_t target);

/**
  * @brief  Set pressure/altitude window value for MPL3115A2S threshold event detection.
  *         The programmed window is applied symmetrically around the target
  *         pressure/altitude value. An event is generated when the measured
  *         pressure/altitude exceeds the target value plus or minus the
  *         configured window.
  * @param  ctx      read / write interface definitions(ptr)
  * @param  window   Window value around the target threshold. Units depend on
  *                  operating mode: meters in Altimeter mode, 2 Pa counts in
  *                  Barometer mode.
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_pressure_window_set(stmdev_ctx_t *ctx, uint16_t window);

/**
  * @brief  Route   Interrupt for MPL3115A2S device to INT1 or INT2 pin
  * @param  int_pin INT1 or INT2 pin
  * @param  ctx     read / write interface definitions(ptr)
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_pin_int_route_set(stmdev_ctx_t *ctx, mpl3115a2s_intpin_config_t int_config);

/**
  * @}
  *
  */

/**
  * @defgroup Data_Conversion Data Conversion
  * @brief    This section provides utility functions to retrieve raw
  *           sensor measurements and convert them into physical
  *           magnitudes expressed in engineering units.
  * @{
  *
  */

/**
  * @brief  Read pressure data from MPL3115A2S device
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  val   pointer to the container to store pressure and temp values
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_pressure_raw_get(stmdev_ctx_t *ctx, mpl3115a2s_pressuredata_t *val);

/**
  * @brief  Read altimeter data from MPL3115A2S device
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  val   pointer to the container to store altitude and temp values
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t mpl3115a2s_altitude_raw_get(stmdev_ctx_t *ctx, mpl3115a2s_altitudedata_t *val);

/**
  * @brief  MPL3115A2S Raw Pressure to Pa unit
  *         This function convert raw-pressure into Pa unit.
  * @param  pressure  Raw pressure value
  *
  */
float mpl3115a2s_pressure_raw_to_pa(uint32_t pressure);

/**
  * @brief  MPL3115A2S Raw Altitude to meter unit
  *         This function convert raw-altitude into m unit.
  * @param  altitude  Raw altitude value
  *
  */
float mpl3115a2s_altitude_raw_to_meter(uint32_t altitude);

/**
  * @brief  MPL3115A2S Raw Temperature to DegC unit
  *         This function convert raw-temperature into DegC unit.
  * @param  temperature  Raw temperature value
  *
  */
int16_t  mpl3115a2s_temp_raw_to_degc(int16_t temperature);

/**
  * @}
  *
  */

/**
  * @}
  *
  */
#ifdef __cplusplus
}
#endif

#endif /* MPL3115A2S_REG_H */
