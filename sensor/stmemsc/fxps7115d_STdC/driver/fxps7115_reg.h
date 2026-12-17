/**
  ******************************************************************************
  * @file    fxps7115_reg.h
  * @author  Sensors Software Solution Team
  * @brief   This file contains all the functions prototypes for the
  *          fxps7115_reg.c driver.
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
#ifndef FXPS7115_REG_H
#define FXPS7115_REG_H


#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <stdbool.h>

/** @defgroup  Endianness definitions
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

/* Bit Endianess template reference */
/*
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
#endif // DRV_BYTE_ORDER
} bitwise_t;
*/

/**
  * @}
  *
  */

/** @addtogroup  Interfaces_Functions
  * @brief       This section provide a set of functions used to read and
  *              write a generic register of the device.
  *              MANDATORY: return 0 -> no Error.
  * @{
  *
  */


typedef int32_t (*stmdev_write_ptr)(void *, uint8_t, const uint8_t *, uint16_t);
typedef int32_t (*stmdev_read_ptr)(void *, uint8_t, uint8_t *, uint16_t);
typedef void (*stmdev_mdelay_ptr)(uint32_t millisec);

typedef struct fxps7115_crc_param crc_param_t;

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

/**
  * @}
  *
  */

typedef struct
{
  /* per driver instance private data */
} fxps7115_priv_t;



#define FXPS7115_SETB         1  /* Set Bit */
#define FXPS7115_RSTB         0  /* Reset Bit */

#define FXPS7115_WHOAMI_VAL                     0xC4
#define FXPS7115_I2C_ADDR_VAL                   (0x60 << 1)

#define CONFIG_C_REGISTERS    (0xC0)  /* Enable the C configuration register */
#define CONFIG_D_REGISTERS    (0xD0)  /* Enable the C configuration register */
#define CONFIG_RETRY          (0x05) /* Re try to see if the configuration is properly set */
#define FXPS7115_TEMP_OFFSET    (68)   /* Temperature offset */
#define FXPS7115_TEMP_SEN        (1)    /* temperature Sensitivity*/

#define FXPS7115_TIMESTAMP_SIZE 6U

//Definitions for USER SPI Communication
#define CRC_LENGTH 8      // CRC length
#define CRC_POLY  0x012F // CRC polynomial
#define CRC_SEED  0xFF   // CRC seed

/**
 **
 **  FXPS7115 Sensor Internal Registers
 */
#define FXPS7115_COUNT                          0x00
#define FXPS7115_DEVSTAT                        0x01
#define FXPS7115_DEVSTAT1                       0x02
#define FXPS7115_DEVSTAT2                       0x03
#define FXPS7115_DEVSTAT3                       0x04
/* Reserved:                    0x05 - 0x0D */
#define FXPS7115_TEMPERATURE                    0x0E
/* Reserved:                    0x0F - 0x0F */
#define FXPS7115_DEVLOCK_WR                     0x10
#define FXPS7115_WRITE_OTP_EN                   0x11
/* Reserved:                    0x12 - 0x13 */
#define FXPS7115_UF_REGION_W                    0x14
#define FXPS7115_UF_REGION_R                    0x15
/* Reserved:                    0x16 - 0x19 */
#define FXPS7115_SOURCEID_0                     0x1A
#define FXPS7115_SOURCEID_1                     0x1B
/* Reserved:                    0x1C - 0x3C */
#define FXPS7115_SPI_CFG                        0x3D
#define FXPS7115_WHO_AM_I                       0x3E
#define FXPS7115_I2C_ADDRESS                    0x3F
#define FXPS7115_DSP_CFG_U1                     0x40
#define FXPS7115_DSP_CFG_U2                     0x41
#define FXPS7115_DSP_CFG_U3                     0x42
#define FXPS7115_DSP_CFG_U4                     0x43
#define FXPS7115_DSP_CFG_U5                     0x44
#define FXPS7115_INT_CFG                        0x45
#define FXPS7115_P_INT_HI_L                     0x46
#define FXPS7115_P_INT_HI_H                     0x47
#define FXPS7115_P_INT_LO_L                     0x48
#define FXPS7115_P_INT_LO_H                     0x49
/* Reserved:                    0x4A - 0x4B */
#define FXPS7115_P_CAL_ZERO_L                   0x4C
#define FXPS7115_P_CAL_ZERO_H                   0x4D
/* Reserved:                    0x4E - 0x5E */
#define FXPS7115_DSP_STAT                       0x60
#define FXPS7115_DEVSTAT_COPY                   0x61
#define FXPS7115_SNSDATA0_L                     0x62
#define FXPS7115_SNSDATA0_H                     0x63
#define FXPS7115_SNSDATA1_L                     0x64
#define FXPS7115_SNSDATA1_H                     0x65
#define FXPS7115_SNSDATA0_TIME0                 0x66
#define FXPS7115_SNSDATA0_TIME1                 0x67
#define FXPS7115_SNSDATA0_TIME2                 0x68
#define FXPS7115_SNSDATA0_TIME3                 0x69
#define FXPS7115_SNSDATA0_TIME4                 0x6A
#define FXPS7115_SNSDATA0_TIME5                 0x6B
#define FXPS7115_P_MAX_L                        0x6C
#define FXPS7115_P_MAX_H                        0x6D
#define FXPS7115_P_MIN_L                        0x6E
#define FXPS7115_P_MIN_H                        0x6F
/* Reserved:                    0x70 - 0x77 */
#define FXPS7115_FRT0                           0x78
#define FXPS7115_FRT1                           0x79
#define FXPS7115_FRT2                           0x7A
#define FXPS7115_FRT3                           0x7B
#define FXPS7115_FRT4                           0x7C
#define FXPS7115_FRT5                           0x7D
/* Reserved:                    0x7E - 0xAE */
#define FXPS7115_CRC_F_A                        0xAF
/* Reserved:                    0xB0 - 0xBE */
#define FXPS7115_CRC_F_B                        0xBF
#define FXPS7115_ICTYPEID                       0xC0
#define FXPS7115_ICREVID                        0xC1
#define FXPS7115_ICMFGID                        0xC2
/* Reserved:                    0xC3 - 0xC3 */
#define FXPS7115_PN0                            0xC4
#define FXPS7115_PN1                            0xC5
#define FXPS7115_SN0                            0xC6
#define FXPS7115_SN1                            0xC7
#define FXPS7115_SN2                            0xC8
#define FXPS7115_SN3                            0xC9
#define FXPS7115_SN4                            0xCA
#define FXPS7115_ASICWFR                        0xCB
#define FXPS7115_ASICWFR_X                      0xCC
#define FXPS7115_ASICWFR_Y                      0xCD
/* Reserved:          0xCE - 0xCE */
#define FXPS7115_CRC_F_C                        0xCF
#define FXPS7115_ASICWLOT_L                     0xD0
#define FXPS7115_ASICWLOT_H                     0xD1
/* Reserved:          0xD2 - 0xDE */
#define FXPS7115_CRC_F_D                        0xDF
#define FXPS7115_USERDATA_0                     0xE0
#define FXPS7115_USERDATA_1                     0xE1
#define FXPS7115_USERDATA_2                     0xE2
#define FXPS7115_USERDATA_3                     0xE3
#define FXPS7115_USERDATA_4                     0xE4
#define FXPS7115_USERDATA_5                     0xE5
#define FXPS7115_USERDATA_6                     0xE6
#define FXPS7115_USERDATA_7                     0xE7
#define FXPS7115_USERDATA_8                     0xE8
#define FXPS7115_USERDATA_9                     0xE9
#define FXPS7115_USERDATA_A                     0xEA
#define FXPS7115_USERDATA_B                     0xEB
#define FXPS7115_USERDATA_C                     0xEC
#define FXPS7115_USERDATA_D                     0xED
#define FXPS7115_USERDATA_E                     0xEE
#define FXPS7115_CRC_UF0                        0xEF
#define FXPS7115_USERDATA_10                    0xF0
#define FXPS7115_USERDATA_11                    0xF1
#define FXPS7115_USERDATA_12                    0xF2
#define FXPS7115_USERDATA_13                    0xF3
#define FXPS7115_USERDATA_14                    0xF4
#define FXPS7115_USERDATA_15                    0xF5
#define FXPS7115_USERDATA_16                    0xF6
#define FXPS7115_USERDATA_17                    0xF7
#define FXPS7115_USERDATA_18                    0xF8
#define FXPS7115_USERDATA_19                    0xF9
#define FXPS7115_USERDATA_1A                    0xFA
#define FXPS7115_USERDATA_1B                    0xFB
#define FXPS7115_USERDATA_1C                    0xFC
#define FXPS7115_USERDATA_1D                    0xFD
#define FXPS7115_USERDATA_1E                    0xFE
#define FXPS7115_CRC_UF1                        0xFF

/*--------------------------------
** Register: COUNT
** Enum: FXPS7115_COUNT
** --
** Offset : 0x00 - Rolling counter register.
** ------------------------------*/
typedef uint8_t fxps7115_count_t;

/*--------------------------------
** Register: DEVSTAT
** Enum: FXPS7115_DEVSTAT
** --
** Offset : 0x01 - Device Status Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t devinit       : 1;
    uint8_t devres        : 1;
    uint8_t testmode      : 1;
    uint8_t supply_err    : 1;
    uint8_t memtemp_err   : 1;
    uint8_t comm_err      : 1;
    uint8_t _reserved_    : 1;
    uint8_t dsp_err       : 1;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t dsp_err       : 1;
    uint8_t _reserved_    : 1;
    uint8_t comm_err      : 1;
    uint8_t memtemp_err   : 1;
    uint8_t supply_err    : 1;
    uint8_t testmode      : 1;
    uint8_t devres        : 1;
    uint8_t devinit       : 1;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_devstat_t;

/*
** DEVSTAT - Bit field value definitions
*/
#define FXPS7115_DEVSTAT_DEVINIT_INIT           ((uint8_t) 0x01)  /* Indicates if the device is initializing. */
#define FXPS7115_DEVSTAT_DEVINIT_NORMAL         ((uint8_t) 0x00)  /* Device is operating normally. */
#define FXPS7115_DEVSTAT_DEVRES_RESET           ((uint8_t) 0x02)  /* Indicates if the device has reset. */
#define FXPS7115_DEVSTAT_DEVRES_NOT_RESET       ((uint8_t) 0x00)  /* Device is operating normally. */
#define FXPS7115_DEVSTAT_TESTMODE_ISACTIVE      ((uint8_t) 0x04)  /* Indicates if the device is in test mode. */
#define FXPS7115_DEVSTAT_TESTMODE_INACTIVE      ((uint8_t) 0x00)  /* Test mode is not active. */
#define FXPS7115_DEVSTAT_SUPPLY_ERR             ((uint8_t) 0x08)  /* Indicates if an error is flagged in DEVSTAT1. */
#define FXPS7115_DEVSTAT_NOT_SUPPLY_ERR         ((uint8_t) 0x00)  /* No error is flagged in DEVSTAT1. */
#define FXPS7115_DEVSTAT_MEMTEMP_ERR            ((uint8_t) 0x10)  /* Indicates if an error is flagged in DEVSTAT2. */
#define FXPS7115_DEVSTAT_NOT_MEMTEMP_ERR        ((uint8_t) 0x00)  /* No error is flagged in DEVSTAT2. */
#define FXPS7115_DEVSTAT_COMM_ERR               ((uint8_t) 0x20)  /* Indicates if an error is flagged in DEVSTAT3. */
#define FXPS7115_DEVSTAT_NOT_COMM_ERR           ((uint8_t) 0x00)  /* No error is flagged in DEVSTAT3. */
#define FXPS7115_DEVSTAT_DSP_ERR                ((uint8_t) 0x80)  /* Indicates if an error is flagged in the pressure DSP. */
#define FXPS7115_DEVSTAT_NOT_DSP_ERR            ((uint8_t) 0x00)  /* No error is flagged in the pressure DSP. */

/*--------------------------------
** Register: DEVSTAT1
** Enum: FXPS7115_DEVSTAT1
** --
** Offset : 0x02 - Device Status Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t cont_err      : 1;
    uint8_t intregf_err   : 1;
    uint8_t intreg_err    : 1;
    uint8_t intrega_err   : 1;
    uint8_t _reserved1_   : 1;
    uint8_t _reserved2_   : 1;
    uint8_t _reserved3_   : 1;
    uint8_t vccuv_err     : 1;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t vccuv_err     : 1;
    uint8_t _reserved3_   : 1;
    uint8_t _reserved2_   : 1;
    uint8_t _reserved1_   : 1;
    uint8_t intrega_err   : 1;
    uint8_t intreg_err    : 1;
    uint8_t intregf_err   : 1;
    uint8_t cont_err      : 1;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_devstat1_t;


/*
** DEVSTAT - Bit field value definitions
*/
#define FXPS7115_DEVSTAT1_CONT_ERR               ((uint8_t) 0x01) /* Indicates if an error is flagged by the continuity monitor. */
#define FXPS7115_DEVSTAT1_NO_CONT_ERR            ((uint8_t) 0x00) /* No error is flagged by the continuity monitor. */
#define FXPS7115_DEVSTAT1_INTREGF_ERR            ((uint8_t) 0x02) /* Indicates if the OTP regulator voltage is out of range. */
#define FXPS7115_DEVSTAT1_NO_INTREGF_ERR         ((uint8_t) 0x00) /* The OTP regulator voltage is in range. */
#define FXPS7115_DEVSTAT1_INTREG_ERR             ((uint8_t) 0x04) /* Indicates if the digital regulator voltage is out of range.  */
#define FXPS7115_DEVSTAT1_NO_INTREG_ERR          ((uint8_t) 0x00) /* The digital regulator voltage is in range. */
#define FXPS7115_DEVSTAT1_INTREGA_ERR            ((uint8_t) 0x08) /* Indicates if the analog regulator voltage is out of range. */
#define FXPS7115_DEVSTAT1_NO_INTREGA_ERR         ((uint8_t) 0x00) /* The analog regulator voltage is out of range. */
#define FXPS7115_DEVSTAT1_VCCOV_ERR              ((uint8_t) 0x20) /* Indicates if the Vcc voltage goes above the recommended maximum level. */
#define FXPS7115_DEVSTAT1_NO_VCCOV_ERR           ((uint8_t) 0x00) /* The Vcc voltage is below the recommended maximum level. */
#define FXPS7115_DEVSTAT1_VCCUV_ERR              ((uint8_t) 0x80) /* Indicates if the Vcc voltage goes below the recommended minimum level. */
#define FXPS7115_DEVSTAT1_NO_VCCUV_ERR           ((uint8_t) 0x00) /* The Vcc voltage is above the recommended minimum level. */

/*--------------------------------
** Register: DEVSTAT2
** Enum: FXPS7115_DEVSTAT2
** --
** Offset : 0x03 - Device Status Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved1_   : 2;
    uint8_t temp0_err     : 1;
    uint8_t _reserved2_   : 1;
    uint8_t u_w_active    : 1;
    uint8_t u_rw_err      : 1;
    uint8_t u_otp_err     : 1;
    uint8_t f_otp_err     : 1;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t f_otp_err     : 1;
    uint8_t u_otp_err     : 1;
    uint8_t u_rw_err      : 1;
    uint8_t u_w_active    : 1;
    uint8_t _reserved2_   : 1;
    uint8_t temp0_err     : 1;
    uint8_t _reserved1_   : 2;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_devstat2_t;


/*
** DEVSTAT - Bit field value definitions
*/
#define FXPS7115_DEVSTAT2_TEMP0_ERR             ((uint8_t) 0x02) /* Indicates if temperature is outside of the recommended range. */
#define FXPS7115_DEVSTAT2_TEMP0_OK              ((uint8_t) 0x00) /* Indicates if temperature is inside of the recommended range. */
#define FXPS7115_DEVSTAT2_U_W_ACTIVE            ((uint8_t) 0x10) /* Indicates if a user initiated OTP write is in progress. */
#define FXPS7115_DEVSTAT2_U_W_INACTIVE          ((uint8_t) 0x00) /* Indicates if a user initiated OTP write is in progress. */
#define FXPS7115_DEVSTAT2_U_RW_ERR              ((uint8_t) 0x20) /* Indicates if there is an error present in any user writable */
                                                                 /* registers.                            */
#define FXPS7115_DEVSTAT2_NO_U_RW_ERR           ((uint8_t) 0x00) /* Indicates if there are no errors present in any user writable */
                                                                 /* registers.                            */
#define FXPS7115_DEVSTAT2_U_OTP_ERR             ((uint8_t) 0x40) /* Indicates if a fault is detected in the user OTP array. */
#define FXPS7115_DEVSTAT2_NO_U_OTP_ERR          ((uint8_t) 0x00) /* Indicates if no faults are detected in the user OTP array. */
#define FXPS7115_DEVSTAT2_F_OTP_ERR             ((uint8_t) 0x80) /* Indicates if a fault is detected in the factory OTP array. */
#define FXPS7115_DEVSTAT2_NO_F_OTP_ERR          ((uint8_t) 0x00) /* Indicates if no faults are detected in the factory OTP array. */

/*--------------------------------
** Register: DEVSTAT3
** Enum: FXPS7115_DEVSTAT3
** --
** Offset : 0x04 - Device Status Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_    : 7;
    uint8_t miso_err      : 1;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t miso_err      : 1;
    uint8_t _reserved_    : 7;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_devstat3_t;


/*
** DEVSTAT - Bit field value definitions
*/

#define FXPS7115_DEVSTAT3_OSCTRAIN_ERR			((uint8_t) 0x40)  /*  Indicates if an error is detected in the oscillator settings		*/
															      /*  or communication timing.					  						*/
#define FXPS7115_DEVSTAT3_NO_OSCTRAIN_ERR		((uint8_t) 0x00)  /*  Indicates if no error is detected in the oscillator settings		*/
															      /*  or communication timing.					  						*/
#define FXPS7115_DEVSTAT3_MISO_ERR	         	((uint8_t) 0x80)  /*  Indicates if a data mismatch has occurred in the MISO data set.	*/
#define FXPS7115_DEVSTAT3_NO_MISO_ERR	        ((uint8_t) 0x00)  /*  Indicates if no data mismatch has occurred in the MISO data set.	*/

/*--------------------------------
** Register: TEMP
** Enum: FXPS7115_TEMP
** --
** Offset : 0x0E - Temperature Data Registers.
** ------------------------------*/
typedef uint8_t fxps7115_temp_t;



/*--------------------------------
** Register: DEVLOCK_WR
** Enum: FXPS7115_DEVLOCK_WR
** --
** Offset : 0x10 - Lock Register Writes Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t reset         : 2;
    uint8_t _reserved1_   : 1;
    uint8_t sup_err_dis   : 1;
    uint8_t _reserved2_   : 3;
    uint8_t endinit       : 1;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t endinit       : 1;
    uint8_t _reserved2_   : 3;
    uint8_t sup_err_dis   : 1;
    uint8_t _reserved1_   : 1;
    uint8_t reset         : 2;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_devlock_wr_t;


/*
** DEVLOCK_WR - Bit field value definitions
*/
#define FXPS7115_DEVLOCK_WR_RESET00	        		((uint8_t) 0x00)  /*  First element in the reset sequence.								*/
#define FXPS7115_DEVLOCK_WR_RESET01	        		((uint8_t) 0x01)  /*  Final element in the reset sequence.								*/
#define FXPS7115_DEVLOCK_WR_RESET10					((uint8_t) 0x02)  /*  No Effect.														*/
#define FXPS7115_DEVLOCK_WR_RESET11					((uint8_t) 0x03)  /*  Second element in the reset sequence.								*/
#define FXPS7115_DEVLOCK_WR_SUP_BLOCKED				((uint8_t) 0x08)  /*  Indicates if supply error reporting is blocked by the user.		*/
#define FXPS7115_DEVLOCK_WR_SUP_ALLOWED				((uint8_t) 0x00)  /*  Indicates if supply error reporting is allowed by the user.		*/
#define FXPS7115_DEVLOCK_WR_ENDINIT_FINISHED	    ((uint8_t) 0x80)  /*  Indicates if the device has finished initializing.				*/
#define FXPS7115_DEVLOCK_WR_ENDINIT_RUNNING	        ((uint8_t) 0x00)  /*  Indicates if the device is still initializing.					*/


/*--------------------------------
** Register: WRITE_OTP_EN
** Enum: FXPS7115_WRITE_OTP_EN
** --
** Offset : 0x11 - Write OTP enable register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t uotp_region   : 2;
    uint8_t ex_paddr      : 1;
    uint8_t ex_commType   : 1;
    uint8_t _reserved1_   : 3;
    uint8_t uotp_wr_int   : 1;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t uotp_wr_int   : 1;
    uint8_t _reserved1_   : 3;
    uint8_t ex_commType   : 1;
    uint8_t ex_paddr      : 1;
    uint8_t uotp_region   : 2;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_write_otp_en_t;


/*--------------------------------
** Register: UF_REGION_W
** Enum: FXPS7115_UF_REGION_W
** --
** Offset : 0x14 - Used to load OTP registers for reading.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t empty        : 4;
    uint8_t region_load  : 4;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t region_load  : 4;
    uint8_t empty        : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_uf_region_w_t;


/*
** UF_REGION_W - Bit field value definitions
*/
#define FXPS7115_UF_REGION_W_REGION_LOAD_A0_AF		((uint8_t) 0xA0)  /*  Loads addresses A0 through AF 									*/
#define FXPS7115_UF_REGION_W_REGION_LOAD_B0_BF		((uint8_t) 0xB0)  /*  Loads addresses B0 through BF 									*/
#define FXPS7115_UF_REGION_W_REGION_LOAD_C0_CF		((uint8_t) 0xC0)  /*  Loads addresses C0 through CF 									*/
#define FXPS7115_UF_REGION_W_REGION_LOAD_D0_DF		((uint8_t) 0xD0)  /*  Loads addresses D0 through DF 									*/
#define FXPS7115_UF_REGION_W_REGION_LOAD_E0_EF		((uint8_t) 0xE0)  /*  Loads addresses E0 through EF 									*/
#define FXPS7115_UF_REGION_W_REGION_LOAD_F0_FF		((uint8_t) 0xF0)  /*  Loads addresses F0 through FF 									*/


/*--------------------------------
** Register: UF_REGION_R
** Enum: FXPS7115_UF_REGION_R
** --
** Offset : 0x15 - Used to read OTP registers. Should be loaded by UF_REGION_W first.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t empty         : 4;
    uint8_t region_active : 4;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t region_active : 4;
    uint8_t empty         : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_uf_region_r_t;


/*
** UF_R_REGION_R - Bit field value definitions
*/
#define FXPS7115_UF_REGION_W_REGION_ACTIVE_00		((uint8_t) 0x00)  /*  Load of addresses is in progress.									*/
#define FXPS7115_UF_REGION_W_REGION_ACTIVE_A0_AF	((uint8_t) 0xA0)  /*  Reads addresses A0 through AF. Must be loaded first.				*/
#define FXPS7115_UF_REGION_W_REGION_ACTIVE_B0_BF	((uint8_t) 0xB0)  /*  Reads addresses B0 through BF. Must be loaded first.				*/
#define FXPS7115_UF_REGION_W_REGION_ACTIVE_C0_CF	((uint8_t) 0xC0)  /*  Reads addresses C0 through CF. Must be loaded first.				*/
#define FXPS7115_UF_REGION_W_REGION_ACTIVE_D0_DF	((uint8_t) 0xD0)  /*  Reads addresses D0 through DF. Must be loaded first.				*/
#define FXPS7115_UF_REGION_W_REGION_ACTIVE_E0_EF	((uint8_t) 0xE0)  /*  Reads addresses E0 through EF. Must be loaded first.				*/
#define FXPS7115_UF_REGION_W_REGION_ACTIVE_F0_FF	((uint8_t) 0xF0)  /*  Reads addresses F0 through FF. Must be loaded first.				*/



/*--------------------------------
** Register: SOURCEID_0
** Enum: FXPS7115_SOURCEID_0
** --
** Offset : 0x1A - Contains Source ID information used in SPI mode.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t sourceid_0   : 4;
    uint8_t _reserved_   : 3;
    uint8_t sid0_en      : 1;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t sid0_en      : 1;
    uint8_t _reserved_   : 3;
    uint8_t sourceid_0   : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_sourceid_0_t;


/*
** SOURCEID_0 - Bit field value definitions
*/
#define FXPS7115_SOURCEID_0_SOURCEID_0				((uint8_t) 0x01)  /*  The stream of data to be sent if sid0_en is true						*/
#define FXPS7115_SOURCEID_0_SID0_EN					((uint8_t) 0x80)  /*  Enables reading of data or an error response for those source-id bits	*/

/*--------------------------------
** Register: SOURCEID_1
** Enum: FXPS7115_SOURCEID_1
** --
** Offset : 0x1B - Contains Source ID information used in SPI mode.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t sourceid_1   : 4;
    uint8_t _reserved_   : 3;
    uint8_t sid1_en      : 1;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t sid1_en      : 1;
    uint8_t _reserved_   : 3;
    uint8_t sourceid_1   : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_sourceid_1_t;


/*
** SOURCEID_1 - Bit field value definitions
*/
#define FXPS7115_SOURCEID_1_SOURCEID_10				((uint8_t) 0x01)  /*  Stream of data that is sent if sid1_en is true						*/
#define FXPS7115_SOURCEID_1_SID1_EN					((uint8_t) 0x80)  /*  Enables reading of data or an error response for those source-id bits	*/


/*--------------------------------
** Register: SPI_CFG
** Enum: FXPS7115_SPI_CFG
** --
** Offset : 0x3D - SPI Configuration Control Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t spicrcseed    : 4;
    uint8_t spi_crc_len   : 2;
    uint8_t datasize      : 1;
    uint8_t _reserved_    : 1;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t _reserved_    : 1;
    uint8_t datasize      : 1;
    uint8_t spi_crc_len   : 2;
    uint8_t spicrcseed    : 4;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_spi_cfg_t;


/*
** SPI_CFG - Bit field value definitions
*/
#define FXPS7115_SPI_CFG_SPICRCSEED	       ((uint8_t) 0x01) /*  CRCSeed is non-zero. For use with CRC_LEN. */
#define FXPS7115_SPI_CFG_SPICRCSEED_ZERO   ((uint8_t) 0x00) /*  CRCSeed is zero. For use with CRC_LEN. */
#define FXPS7115_SPI_CFG_SPI_CRC_LEN_00	   ((uint8_t) 0x00) /*  Sets the length of the CRC Seed to 8, 4, or 3 bits */
                                                             /*  based on whether the CRC Seed is 0 or non-zero. */
#define FXPS7115_SPI_CFG_SPI_CRC_LEN_01    ((uint8_t) 0x10) /*  Sets the length of the CRC Seed to 8, 4, or 3 bits */
                                                             /*  based on whether the CRC Seed is 0 or non-zero. */
#define FXPS7115_SPI_CFG_SPI_CRC_LEN_10    ((uint8_t) 0x20) /*  Sets the length of the CRC Seed to 8, 4, or 3 bits */
                                                             /*  based on whether the CRC Seed is 0 or non-zero. */
#define FXPS7115_SPI_CFG_SPI_CRC_LEN_11    ((uint8_t) 0x30) /*  Sets the length of the CRC Seed to 8, 4, or 3 bits */
                                                             /*  based on whether the CRC Seed is 0 or non-zero. */
#define FXPS7115_SPI_CFG_DATASIZE_16       ((uint8_t) 0x40) /*  Sets SPI datafield size to 16 bits. */
#define FXPS7115_SPI_CFG_DATASIZE_12       ((uint8_t) 0x00) /*  Sets SPI datafield size to 12 bits. */


/*--------------------------------
** Register: WHO_AM_I
** Enum: FXPS7115_WHO_AM_I
** --
** Offset : 0x3E - Device Identification Register.
** ------------------------------*/
typedef uint8_t fxps7115_who_am_i_t;


/*
** WHO_AM_I - Bit field value definitions
*/
#define FXPS7115_WHO_AM_I_1                  ((uint8_t) 0x01) /* Non-zero value in the register returns the value in the register. */
#define FXPS7115_WHO_AM_I_DEFAULT            ((uint8_t) 0x00) /* A zero value WHO_AM_I register returns the default value: C4h. */


/*--------------------------------
** Register: I2C_ADDRESS
** Enum: FXPS7115_I2C_ADDRESS
** --
** Offset : 0x3F - This register contains the I2C identifier.
** ------------------------------*/
typedef uint8_t fxps7115_i2c_address_t;


/*--------------------------------
** Register: DSP_CFG_U1
** Enum: FXPS7115_DSP_CFG_U1
** --
** Offset : 0x40 - User Configuration #1 Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_1   : 4; /* Reserved. */
    uint8_t lpf           : 4; /* Low Pass Filter Selection Bits. */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t lpf           : 4; /* Low Pass Filter Selection Bits. */
    uint8_t _reserved_1   : 2; /* Reserved. */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_dsp_cfg_u1_t;


/*
** DSP_CFG_U1 - Bit field value definitions
*/
#define FXPS7115_DSP_CFG_U1_LPF_800HZ_4POLE      ((uint8_t) 0x20) /* Alternate Low Pass Filter at 800hz and 4-pole. */
#define FXPS7115_DSP_CFG_U1_LPF_1000HZ_4POLE     ((uint8_t) 0x40) /* Alternate Low Pass Filter at 1000hz and 4-pole. */


/*--------------------------------
** Register: DSP_CFG_U3
** Enum: FXPS7115_DSP_CFG_U3
** --
** Offset : 0x42 - User Configuration #1 Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_1 : 2; /* Reserved */
    uint8_t datatype1   : 2; /* DATATYPE1 */
    uint8_t _reserved_2 : 1; /* Reserved */
    uint8_t datatype0   : 2; /* DATATYPE0 */
    uint8_t _reserved_3 : 1; /* Reserved */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t _reserved_3 : 1; /* Reserved */
    uint8_t datatype0   : 2; /* DATATYPE0 */
    uint8_t _reserved_2 : 1; /* Reserved */
    uint8_t datatype1   : 2; /* DATATYPE1 */
    uint8_t _reserved_1 : 2; /* Reserved */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_dsp_cfg_u3_t;


/*--------------------------------
** Register: DSP_CFG_U4
** Enum: FXPS7115_DSP_CFG_U4
** --
** Offset : 0x43 - User Configuration #4 Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved0_ : 2; /* Reserved */
    uint8_t int_out     : 1; /* Interrupt Pin Configuration */
    uint8_t _reserved_  : 5; /* Reserved */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t _reserved_  : 5; /* Reserved */
    uint8_t int_out     : 1; /* Interrupt Pin Configuration */
    uint8_t _reserved0_ : 2; /* Reserved */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_dsp_cfg_u4_t;


/*
** DSP_CFG_U4 - Bit field value definitions
*/
#define FXPS7115_DSP_CFG_U4_INT_OUT_ACTIVE_HIGH_PULL_DOWN     	((uint8_t) 0x00)  /*  Open Drain, Active High with Pull-down Current.					*/
#define FXPS7115_DSP_CFG_U4_INT_OUT_ACTIVE_LOW_PULL_UP			((uint8_t) 0x04)  /*  Open Drain, Active Low with Pull-up Current.						*/


/*--------------------------------
** Register: DSP_CFG_U5
** Enum: FXPS7115_DSP_CFG_U5
** --
** Offset : 0x44 - User Configuration #5 Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved_ : 4; /* Reserved */
    uint8_t st_ctrl    : 4; /* Self-test Control Bits */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t st_ctrl    : 4; /* Self-test Control Bits */
    uint8_t _reserved_ : 4; /* Reserved */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_dsp_cfg_u5_t;


/*
** DSP_CFG_U5 - Bit field value definitions
*/
#define FXPS7115_DSP_CFG_U5_STL_CTRL_NORMAL_SIGNAL		     	((uint8_t) 0x00)  /*  SNS_DATAx_X Contains: 16-bit Absolute Pressure.					*/
#define FXPS7115_DSP_CFG_U5_STL_CTRL_P_CELL_MODE_VERIFICATION	((uint8_t) 0x10)  /*  SNS_DATAx_X Contains: 16-bit Absolute Pressure.					*/
#define FXPS7115_DSP_CFG_U5_STL_CTRL_INHIBIT_SNS_DATA_X_WRITE0	((uint8_t) 0x40)  /*  SNS_DATAx_X Contains: 0x0000.										*/
#define FXPS7115_DSP_CFG_U5_STL_CTRL_INHIBIT_SNS_DATA_X_WRITE1	((uint8_t) 0x50)  /*  SNS_DATAx_X Contains: 0xAAAA.										*/
#define FXPS7115_DSP_CFG_U5_STL_CTRL_INHIBIT_SNS_DATA_X_WRITE2	((uint8_t) 0x60)  /*  SNS_DATAx_X Contains: 0x5555.										*/
#define FXPS7115_DSP_CFG_U5_STL_CTRL_INHIBIT_SNS_DATA_X_WRITE3	((uint8_t) 0x70)  /*  SNS_DATAx_X Contains: 0xFFFF.										*/
#define FXPS7115_DSP_CFG_U5_STL_CTRL_DIGITAL_SELF_TEST0			((uint8_t) 0xC0)  /*  SNS_DATAx_X Contains: Digital Self Test Output.					*/
#define FXPS7115_DSP_CFG_U5_STL_CTRL_DIGITAL_SELF_TEST1			((uint8_t) 0xD0)  /*  SNS_DATAx_X Contains: Digital Self Test Output.					*/
#define FXPS7115_DSP_CFG_U5_STL_CTRL_DIGITAL_SELF_TEST2			((uint8_t) 0xE0)  /*  SNS_DATAx_X Contains: Digital Self Test Output.					*/
#define FXPS7115_DSP_CFG_U5_STL_CTRL_DIGITAL_SELF_TEST3			((uint8_t) 0xF0)  /*  SNS_DATAx_X Contains: Digital Self Test Output.					*/


/*--------------------------------
** Register: INT_CFG
** Enum: FXPS7115_INT_CFG
** --
** Offset : 0x45 - Interrupt Configuration Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t _reserved0_   : 3; /* Reserved */
    uint8_t int_polarity  : 1; /* Interrupt Polarity Bit */
    uint8_t int_ps        : 2; /* Programmable Pulse Stretch Time */
    uint8_t _reserved1_   : 1; /* Reserved */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t _reserved1_   : 1; /* Reserved */
    uint8_t int_ps        : 2; /* Programmable Pulse Stretch Time */
    uint8_t int_polarity  : 1; /* Interrupt Polarity Bit */
    uint8_t _reserved0_   : 3; /* Reserved */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_int_cfg_t;


/*
** INT_CFG - Bit field value definitions
*/
#define FXPS7115_INT_CFG_INT_POLARITY_OUTSIDE_RANGE		     	((uint8_t) 0x00)  /*  Interrupt activates if values are outside of the range.			*/
#define FXPS7115_INT_CFG_INT_POLARITY_INSIDE_RANGE				((uint8_t) 0x08)  /*  Interrupt activates if values are inside of the range.			*/
#define FXPS7115_INT_CFG_INT_PS_00								((uint8_t) 0x00)  /*  Pulse Stretch of 0ms.												*/
#define FXPS7115_INT_CFG_INT_PS_01								((uint8_t) 0x10)  /*  Pulse Stretch of 16,000ms - 16,512ms.								*/
#define FXPS7115_INT_CFG_INT_PS_10								((uint8_t) 0x20)  /*  Pulse Stretch of 64,000ms - 60,512ms.								*/
#define FXPS7115_INT_CFG_INT_PS_11								((uint8_t) 0x30)  /*  Pulse Stretch of 256,000ms - 256,512ms.							*/


/*--------------------------------
** Register: PIN_INT_HI_L
** Enum: FXPS7115_PIN_INT_HI_L
** --
** Offset : 0x46 - 8 LSBs of 16-bit High Interrupt Window Comparator Threshold Registers.
** ------------------------------*/
typedef uint8_t fxps7115_pin_int_hi_l_t;


/*--------------------------------
** Register: PIN_INT_HI_H
** Enum: FXPS7115_PIN_INT_HI_H
** --
** Offset : 0x47 - 8 MSBs of 16-bit High Interrupt Window Comparator Threshold Registers.
** ------------------------------*/
typedef uint8_t fxps7115_pin_int_hi_h_t;


/*--------------------------------
** Register: PIN_INT_LO_L
** Enum: FXPS7115_PIN_INT_LO_L
** --
** Offset : 0x48 - 8 LSBs of 16-bit Low Interrupt Window Comparator Threshold Registers.
** ------------------------------*/
typedef uint8_t fxps7115_pin_int_lo_l_t;


/*--------------------------------
** Register: PIN_INT_LO_H
** Enum: FXPS7115_PIN_INT_LO_H
** --
** Offset : 0x49 - 8 MSBs of 16-bit Low Interrupt Window Comparator Threshold Registers.
** ------------------------------*/
typedef uint8_t fxps7115_pin_int_lo_h_t;


/*--------------------------------
** Register: P_CAL_ZERO_L
** Enum: FXPS7115_P_CAL_ZERO_L
** --
** Offset : 0x4C - 8 LSBs of 16-bit Pressure Calibration Registers.
** ------------------------------*/
typedef uint8_t fxps7115_p_cal_zero_l_t;


/*--------------------------------
** Register: P_CAL_ZERO_H
** Enum: FXPS7115_P_CAL_ZERO_H
** --
** Offset : 0x4D - 8 MSBs of 16-bit Pressure Calibration Registers.
** ------------------------------*/
typedef uint8_t fxps7115_p_tgt2_lsb_t;


/*--------------------------------
** Register: DSP_STAT
** Enum: FXPS7115_DSP_STAT
** --
** Offset : 0x60 - DSP Specific Status Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t st_error     : 1; /* Self-Test Error Flag */
    uint8_t cm_error     : 1; /* Common Mode Error Status bit */
    uint8_t st_active    : 1; /* Self-Test Active Bit */
    uint8_t st_incmplt   : 1; /* Self-Test Incomplete Bit */
    uint8_t _reserved_   : 4; /* Reserved */
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t _reserved_   : 1; /* Reserved */
    uint8_t st_incmplt   : 1; /* Self-Test Incomplete Bit */
    uint8_t st_active    : 1; /* Self-Test Active Bit */
    uint8_t cm_error     : 1; /* Common Mode Error Status bit */
    uint8_t st_error     : 1; /* Self-Test Error Flag */
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_dsp_stat_t;


/*
** DSP_STAT - Bit field value definitions
*/
#define FXPS7115_DSP_STAT_ST_ERROR_CLR          	((uint8_t) 0x00)  /*  No Self-Test Error has been flagged.									*/
#define FXPS7115_DSP_STAT_ST_ERROR_FLAGGED      	((uint8_t) 0x01)  /*  A Self-Test Error has been flagged.									*/
#define FXPS7115_DSP_STAT_CM_ERROR_CLR       		((uint8_t) 0x00)  /*  No Common Mode Error has been flagged.								*/
#define FXPS7115_DSP_STAT_CM_ERROR_FLAGGED     		((uint8_t) 0x02)  /*  A Common Mode Error has been flagged.									*/
#define FXPS7115_DSP_STAT_ST_ACTIVE_INACTIVE    	((uint8_t) 0x00)  /*  No Self-Test Mode is currently active.								*/
#define FXPS7115_DSP_STAT_ST_ACTIVE_ACTIVE      	((uint8_t) 0x04)  /*  A Self-Test Mode is currently active.									*/
#define FXPS7115_DSP_STAT_ST_INCMPLT_FALSE    		((uint8_t) 0x00)  /*  An analog or digital Self-Test has been run since the last reset.		*/
#define FXPS7115_DSP_STAT_ST_INCMPLT_TRUE    		((uint8_t) 0x08)  /*  An analog or digital Self-Test has not been run since the last reset.	*/
#define FXPS7115_DSP_STAT_PABS_LOW_IN_RANGE			((uint8_t) 0x00)  /*  Absolute Pressure is below the out-of-range lower limit 				*/
#define FXPS7115_DSP_STAT_PABS_LOW_NOT_IN_RANGE		((uint8_t) 0x20)  /*  Absolute Pressure is above the out-of-range lower limit 				*/
#define FXPS7115_DSP_STAT_PABS_HIGH_IN_RANGE		((uint8_t) 0x00)  /*  Absolute Pressure is below the out-of-range higher limit 				*/
#define FXPS7115_DSP_STAT_PABS_HIGH_NOT_IN_RANGE	((uint8_t) 0x40)  /*  Absolute Pressure is above the out-of-range higher limit 				*/

/*--------------------------------
** Register: DEVSTAT_COPY
** Enum: FXPS7115_DEVSTAT_COPY
** --
** Offset : 0x61 - Device Status Copy Register.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t devinit      : 1;
    uint8_t devres       : 1;
    uint8_t testmode     : 1;
    uint8_t supply_err   : 1;
    uint8_t memtemp_err  : 1;
    uint8_t comm_err     : 1;
    uint8_t _reserved_   : 1;
    uint8_t dsp_err      : 1;
#elif DRV_BYTE_ORDER == DRV_BIG_ENDIAN
    uint8_t dsp_err      : 1;
    uint8_t _reserved_   : 1;
    uint8_t comm_err     : 1;
    uint8_t memtemp_err  : 1;
    uint8_t supply_err   : 1;
    uint8_t testmode     : 1;
    uint8_t devres       : 1;
    uint8_t devinit      : 1;
#endif /* DRV_BYTE_ORDER */
  } b;
  uint8_t w;
} fxps7115_devstat_copy_t;


/*
** DEVSTAT - Bit field value definitions
*/
#define FXPS7115_DEVSTAT_DEVINIT_INIT             ((uint8_t) 0x01)  /*  Indicates if the device is initializing. */
#define FXPS7115_DEVSTAT_DEVINIT_NOT_INIT         ((uint8_t) 0x00)  /*  Device is operating normally. */
#define FXPS7115_DEVSTAT_DEVRES_RESET             ((uint8_t) 0x02)  /*  Indicates if the device has reset. */
#define FXPS7115_DEVSTAT_DEVRES_NOT_RESET         ((uint8_t) 0x00)  /*  Device is operating normally. */
#define FXPS7115_DEVSTAT_TESTMODE_ISACTIVE        ((uint8_t) 0x04)  /*  Indicates if the device is in test mode. */
#define FXPS7115_DEVSTAT_TESTMODE_INACTIVE        ((uint8_t) 0x00)  /*  Test mode is not active. */
#define FXPS7115_DEVSTAT_SUPPLY_ERR               ((uint8_t) 0x08)  /*  Indicates if an error is flagged in DEVSTAT1. */
#define FXPS7115_DEVSTAT_NOT_SUPPLY_ERR           ((uint8_t) 0x00)  /*  No error is flagged in DEVSTAT1. */
#define FXPS7115_DEVSTAT_MEMTEMP_ERR              ((uint8_t) 0x10)  /*  Indicates if an error is flagged in DEVSTAT2. */
#define FXPS7115_DEVSTAT_NOT_MEMTEMP_ERR          ((uint8_t) 0x00)  /*  No error is flagged in DEVSTAT2. */
#define FXPS7115_DEVSTAT_COMM_ERR                 ((uint8_t) 0x20)  /*  Indicates if an error is flagged in DEVSTAT3. */
#define FXPS7115_DEVSTAT_NOT_COMM_ERR             ((uint8_t) 0x00)  /*  No error is flagged in DEVSTAT3. */
#define FXPS7115_DEVSTAT_DSP_ERR                  ((uint8_t) 0x80)  /*  Indicates if an error is flagged in the pressure. */
#define FXPS7115_DEVSTAT_NOT_DSP_ERR              ((uint8_t) 0x00)  /*  No error is flagged in the pressure DSP. */

/*--------------------------------
** Register: SNSDATA0_L
** Enum: FXPS7115_SNSDATA0_L
** --
** Offset : 0x62 - 8 LSBs of 16-bit Sensor Data #0 Registers.
** ------------------------------*/
typedef uint8_t fxps7115_snsdata0_l_t;


/*--------------------------------
** Register: SNSDATA0_H
** Enum: FXPS7115_SNSDATA0_H
** --
** Offset : 0x63 - 8 MSBs of 16-bit Sensor Data #0 Registers.
** ------------------------------*/
typedef uint8_t fxps7115_snsdata0_h_t;

/*--------------------------------
** Register: SNSDATA1_L
** Enum: FXPS7115_SNSDATA1_L
** --
** Offset : 0x64 - 8 LSBs of 16-bit Sensor Data #1 Registers.
** ------------------------------*/
typedef uint8_t fxps7115_snsdata1_l_t;


/*--------------------------------
** Register: SNSDATA1_H
** Enum: FXPS7115_SNSDATA1_H
** --
** Offset : 0x65 - 8 MSBs of 16-bit Sensor Data #1 Registers.
** ------------------------------*/
typedef uint8_t fxps7115_snsdata1_h_t;

/*--------------------------------
** Register: SNSDATA0_TIME0
** Enum: FXPS7115_SNSDATA0_TIME0
** --
** Offset : 0x66 - First 8 bits of 48-bit Sensor Data Time Stamp Register.
** ------------------------------*/
typedef uint8_t fxps7115_snsdata_time0_t;

/*--------------------------------
** Register: SNSDATA0_TIME1
** Enum: FXPS7115_SNSDATA0_TIME1
** --
** Offset : 0x67 - Second 8 bits of 48-bit Sensor Data 0 Time Stamp Register.
** ------------------------------*/
typedef uint8_t fxps7115_snsdata_time1_t;

/*--------------------------------
** Register: SNSDATA0_TIME2
** Enum: FXPS7115_SNSDATA0_TIME2
** --
** Offset : 0x68 - Third 8 bits of 48-bit Sensor Data Time Stamp Register.
** ------------------------------*/
typedef uint8_t fxps7115_snsdata_time2_t;

/*--------------------------------
** Register: SNSDATA0_TIME3
** Enum: FXPS7115_SNSDATA0_TIME3
** --
** Offset : 0x69 - Fourth 8 bits of 48-bit Sensor Data Time Stamp Register.
** ------------------------------*/
typedef uint8_t fxps7115_snsdata_time3_t;

/*--------------------------------
** Register: SNSDATA0_TIME4
** Enum: FXPS7115_SNSDATA0_TIME4
** --
** Offset : 0x6A - Fifth 8 bits of 48-bit Sensor Data Time Stamp Register.
** ------------------------------*/
typedef uint8_t fxps7115_snsdata_time4_t;

/*--------------------------------
** Register: SNSDATA0_TIME5
** Enum: FXPS7115_SNSDATA0_TIME5
** --
** Offset : 0x6B - Sixth 8 bits of 48-bit Sensor Data Time Stamp Register.
** ------------------------------*/
typedef uint8_t fxps7115_snsdata_time5_t;

/*--------------------------------
** Register: P_MAX_L
** Enum: FXPS7115_P_MAX_L
** --
** Offset : 0x6C - 8 LSBs of 16-bit Maximum Absolute Pressure Value Register.
** ------------------------------*/
typedef uint8_t fxps7115_p_max_l_t;

/*--------------------------------
** Register: P_MAX_H
** Enum: FXPS7115_P_MAX_H
** --
** Offset : 0x6D - 8 MSBs of 16-bit Maximum Absolute Pressure Value Register.
** ------------------------------*/
typedef uint8_t fxps7115_p_max_h_t;

/*--------------------------------
** Register: P_MIN_L
** Enum: FXPS7115_P_MIN_L
** --
** Offset : 0x6E - 8 LSBs of 16-bit Minimum Absolute Pressure Value Register.
** ------------------------------*/
typedef uint8_t fxps7115_p_min_l_t;

/*--------------------------------
** Register: P_MIN_L
** Enum: FXPS7115_P_MIN_L
** --
** Offset : 0x6F - 8 MSBs of 16-bit Minimum Absolute Pressure Value Register.
** ------------------------------*/
typedef uint8_t fxps7115_p_min_h_t;

/*--------------------------------
** Register: FRT0
** Enum: FXPS7115_FRT0
** --
** Offset : 0x78 - First 8 bits of 48-bit Free Running Timer Register.
** ------------------------------*/
typedef uint8_t fxps7115_frt0_t;

/*--------------------------------
** Register: FRT1
** Enum: FXPS7115_FRT1
** --
** Offset : 0x79 - Second 8 bits of 48-bit Free Running Timer Register.
** ------------------------------*/
typedef uint8_t fxps7115_frt1_t;

/*--------------------------------
** Register: FRT2
** Enum: FXPS7115_FRT2
** --
** Offset : 0x7A - Third 8 bits of 48-bit Free Running Timer Register.
** ------------------------------*/
typedef uint8_t fxps7115_frt2_t;

/*--------------------------------
** Register: FRT3
** Enum: FXPS7115_FRT3
** --
** Offset : 0x7B - Fourth 8 bits of 48-bit Free Running Timer Register.
** ------------------------------*/
typedef uint8_t fxps7115_frt3_t;

/*--------------------------------
** Register: FRT4
** Enum: FXPS7115_FRT4
** --
** Offset : 0x7C - Fifth 8 bits of 48-bit Free Running Timer Register.
** ------------------------------*/
typedef uint8_t fxps7115_frt4_t;

/*--------------------------------
** Register: FRT5
** Enum: FXPS7115_FRT5
** --
** Offset : 0x7D - Sixth 8 bits of 48-bit Free Running Timer Register.
** ------------------------------*/
typedef uint8_t fxps7115_frt5_t;

/*--------------------------------
** Register: ICTYPEID
** Enum: FXPS7115_ICTYPEID
** --
** Offset : 0xC0 - Contains IC type ID.
** ------------------------------*/
typedef uint8_t fxps7115_ictypeid_t;

/*--------------------------------
** Register: ICREVID
** Enum: FXPS7115_ICREVID
** --
** Offset : 0xC1 - Contains IC revision ID.
** ------------------------------*/
typedef uint8_t fxps7115_icrevid_t;

/*--------------------------------
** Register: ICMFGID
** Enum: FXPS7115_ICMFGID
** --
** Offset : 0xC2 - Identifies NXP as the IC Manufacturer.
** ------------------------------*/
typedef uint8_t fxps7115_icmfgid_t;

/*--------------------------------
** Register: PN0
** Enum: FXPS7115_PN0
** --
** Offset : 0xC4 - Contains 8 MSB's out of 16-bits that represent the numeric portion of the device ID.
** ------------------------------*/
typedef uint8_t fxps7115_pn0_t;

/*--------------------------------
** Register: PN1
** Enum: FXPS7115_PN1
** --
** Offset : 0xC5 - Contains 8 LSB's out of 16-bits that represent the numeric portion of the device ID.
** ------------------------------*/
typedef uint8_t fxps7115_pn1_t;

/*--------------------------------
** Register: SN0
** Enum: FXPS7115_SN0
** --
** Offset : 0xC6 - Contains the first set of 8 bits out of 40-bits that represent the device serial number.
** ------------------------------*/
typedef uint8_t fxps7115_sn0_t;

/*--------------------------------
** Register: SN1
** Enum: FXPS7115_SN1
** --
** Offset : 0xC7 - Contains the second set of 8 bits out of 40-bits that represent the device serial number.
** ------------------------------*/
typedef uint8_t fxps7115_sn1_t;

/*--------------------------------
** Register: SN2
** Enum: FXPS7115_SN2
** --
** Offset : 0xC8 - Contains the third set of 8 bits out of 40-bits that represent the device serial number.
** ------------------------------*/
typedef uint8_t fxps7115_sn2_t;

/*--------------------------------
** Register: SN3
** Enum: FXPS7115_SN3
** --
** Offset : 0xC9 - Contains the fourth set of 8 bits out of 40-bits that represent the device serial number.
** ------------------------------*/
typedef uint8_t fxps7115_sn3_t;

/*--------------------------------
** Register: SN4
** Enum: FXPS7115_SN4
** --
** Offset : 0xCA - Contains the fifth set of 8 bits out of 40-bits that represent the device serial number.
** ------------------------------*/
typedef uint8_t fxps7115_sn4_t;

/*--------------------------------
** Register: ASICWFR#
** Enum: FXPS7115_ASICWFR
** --
** Offset : 0xCB - Contains the device wafer ASIC number.
** ------------------------------*/
typedef uint8_t fxps7115_asicwfr_t;

/*--------------------------------
** Register: ASICWFR_X
** Enum: FXPS7115_ASICWFR_X
** --
** Offset : 0xCC - Contains the x coordinates for the device ASIC.
** ------------------------------*/
typedef uint8_t fxps7115_asicwfr_x_t;

/*--------------------------------
** Register: ASICWFR_Y
** Enum: FXPS7115_ASICWFR_Y
** --
** Offset : 0xCD - Contains the Y coordinates for the device ASIC.
** ------------------------------*/
typedef uint8_t fxps7115_asicwfr_y_t;

/*--------------------------------
** Register: ASICWLOT_L
** Enum: FXPS7115_ASICWLOT_L
** --
** Offset : 0xD0 - Contains 8 LSB's of the device wafer ASIC lot number.
** ------------------------------*/
typedef uint8_t fxps7115_asicwlot_l_t;

/*--------------------------------
** Register: ASICWLOT_H
** Enum: FXPS7115_ASICWLOT_H
** --
** Offset : 0xD1 - Contains 8 MSB's of the device wafer ASIC lot number.
** ------------------------------*/
typedef uint8_t fxps7115_asicwlot_h_t;

/*--------------------------------
** Register: TRNS1WFR_X
** Enum: FXPS7115_TRNS1WFR_X
** --
** Offset : 0xD2 - Contains the x coordinates for the device wafer transducer.
** ------------------------------*/
typedef uint8_t fxps7115_trns1wfr_x_t;

/*--------------------------------
** Register: TRNS1WFR_Y
** Enum: FXPS7115_TRNS1WFR_Y
** --
** Offset : 0xD3 - Contains the y coordinates for the device wafer transducer.
** ------------------------------*/
typedef uint8_t fxps7115_trns1wfr_y_t;

/*--------------------------------
** Register: TRNS1LOT_L
** Enum: FXPS7115_TRNS1LOT_L
** --
** Offset : 0xD4 - Contains 8 LSB's of the device transducer lot number.
** ------------------------------*/
typedef uint8_t fxps7115_trns1lot_l_t;

/*--------------------------------
** Register: TRNS1LOT_H
** Enum: FXPS7115_TRNS1LOT_H
** --
** Offset : 0xD5 - Contains 8 MSB's of the device transducer lot number.
** ------------------------------*/
typedef uint8_t fxps7115_trns1lot_h_t;


//-----------------------------------------------------------------------
// Typedefs  and macros
//-----------------------------------------------------------------------
// part table internal structure
typedef struct part_table
{
  uint8_t partNo;      // part number
  float pabOffSet;     // part offset
  float pabSense;      // trimmed sensitivity
} fxps7115_part_table_t;


/*!
* fxps7115 driver handler
*/
typedef struct fxps7115_driver
{
  //sensor_comm_handle_t comHandle;  /*!< Pointer to the communication handler*/
  float pressureOffset;              /*!< Pressure Offset of the sensor */
  float pressureSens;                /*!< Pressure Sensitivity of the sensor */
} fxps7115_driver_t ;


// self test fixed table
typedef struct fxps7115_st_t
{
  uint8_t regVal;      // self test fixed register settings
  uint16_t expected;   // self test expected sensor data register content
} fxps7115_st_t;


// regionc_registers typedef
typedef struct fxps7115_regionc_t
{
  uint8_t ic_type_id;
  uint8_t ic_rev_id;
  uint8_t ic_mfg_id;
  uint8_t PN0;
  uint8_t PN1;
  uint8_t dev_sn[5];
  uint8_t asic_wfr;
  uint8_t asic_wfr_x;
  uint8_t asic_wfr_y;
} fxps7115_regionc_t;


// regiond_registers typedef
typedef struct fxps7115_regiond_t
{
  uint8_t wlot[2];
  uint16_t asic_wlot;
} fxps7115_regiond_t;


/*!
 * @brief fxps7115 self test number
 */
typedef enum fxps7115_st_test_type
{
  FXPS7115_FIXED_ST               = 0,  /*!<self test fixed.*/
  FXPS7115_DIGITAL_ST             = 1,  /*!<self test digital.*/
  FXPS7115_COMMON_MODE_ST         = 2   /*!<self common mode.*/
} fxps7115_st_test_type_t;

/*!
 * @brief fxps7115 self test number
 */
typedef enum fxps7115_st_test
{
  FXPS7115_ST_1                   = 0,  /*!<self test 1.*/
  FXPS7115_ST_2                   = 1,  /*!<self test 2.*/
  FXPS7115_ST_3                   = 2,  /*!<self test 3.*/
  FXPS7115_ST_4                   = 3,  /*!<self test 4.*/
} fxps7115_st_test_t;

/*!
 * @brief fxps7115 error_code
 */
typedef enum fxps7115_error_code
{
  FXPS7115_SUCCESS           = 0,   /*!< Success value returned by sensor APIs. */
  FXPS7115_NOT_FOUND         = 1,   /*!< Device not found, wrong who I am value.*/
  FXPS7115_ERROR             = 2,   /*!< Device error, Wrong data.*/
  FXPS7115_REGION_ERROR      = 3,   /*!< Device region error.*/
  FXPS7115_ST_FAILED         = 4,   /*!< Self Test failed.*/
  FXPS7115_INVALIDPARAM_ERR  = 5,   /*!< Invalid Param Error value by SENSOR APIs. */
  FXPS7115_INIT_ERR          = 6,   /*!< SENSOR Init Error value returned by Init API. */
  FXPS7115_WRITE_ERR         = 7,   /*!< SENSOR Write Error value returned by Write API. */
  FXPS7115_READ_ERR          = 8,   /*!< SENSOR Read Error value returned by Read API. */
  FXPS7115_BAD_ADDRESS       = 9,   /*!< SENSOR Error value returned for bad address access. */
  FXPS7115_BAD_HANDLE        = 10,  /*!< SENSOR Error bad handle. */
  FXPS7115_WRONG_DATATYPE    = 11,  /*!< SENSOR wrong datatype setting. */
  FXPS7115_WRONG_FILTER      = 12,  /*!< SENSOR wrong filter setting. */
  FXPS7115_INVALID_I2C_ADDR  = 13,  /*!< SENSOR Invalid I2C Address, exceedes the limit. */
  FXPS7115_NOT_RESET         = 14,  /*!< SENSOR erros wehn trying to RESET. */
} fxps7115_error_code_t;


/*!
 * @brief This structure defines the Write command List.
 */
typedef struct registerwritelist
{
  uint16_t writeTo;              /*!< Address where the value is writes to.*/
  uint8_t value;                 /*!< value. Note that value should be shifted based on the bit position.*/
  uint8_t mask;                  /*!< mask of the field to be set with given value.*/
} registerwritelist_t;

/*!
 * @brief This structure defines the Read command List.
 */
typedef struct registerreadlist
{
  uint16_t readFrom;             /*!< Address where the value is read from .*/
  uint8_t numBytes;              /*!< Number of bytes to read.*/
} registerreadlist_t;


/*!
 *  @brief  eSeedType contains the "Cyclic Redundancy Check" settings which will be used to calculate the CRC
 */
typedef enum
{
  SEEDTYPE_DIRECT, /*!< enum value Uses Direct seed (NOT SUPPORTED YET). */
  SEEDTYPE_NON_DIRECT /*!< enum value Uses Non Direct seed. */
} seed_type_t;

/*!
 *  @brief  eLPFType contains the settings for the LPF
 */
typedef enum
{
  LPFTYPE_800HZ_4POLE = 2, /*!< enum value LPF = 800Hz 4-Pole. */
  LPFTYPE_1000HZ_4POLE = 3 /*!< enum value LPF = 1000Hz 4-Pole. (default) */
} lpf_type_t;


/*!
 *  @brief  eDATATYPE_setting contains the DATATYPE settings
 */
typedef enum
{
  DATATYPE_default = 0,      /* default value, needs to be set. */
  DATATYPE_PRESSURE_ABS = 1, /*!< enum value Datatype pressure abs. */
  DATATYPE_TEMPERATURE = 3 /*!< enum value Datatype temperature */
} datatype_type_t;


/*!
 *	@brief	eINT_OUT pin mode
 */
typedef enum
{
  INT_OUT_ACTIVE_HIGH = 0,      /* Open drain, active high with pull-down current */
  INT_OUT_ACTIVE_LOW = 1       /* Open drain, active low with pullup current. */
} int_out_type_t;


/*!
 *	@brief	eINT_PS set the programmable pulse stretch time for the interrupt output
 */
typedef enum
{ 
  INT_PS_DEFAULT = 0,      /* 0ms Pulse */
  INT_PS_16MS_PULSE = 1,   /*  16.000 ms to 16.512 ms */
  INT_PS_64MS_PULSE = 2,   /*  64.000 ms to 64.512 ms */
  INT_PS_256MS_PULSE = 3   /* 256.000 ms to 256.512 ms */
} int_ps_type_t;


/*!
 *  @brief  eINT_POLARITY controls whether the interrupt is activated for
 *                        values within or outside the window selected by the
 *                        high and low threshold registers
 */
typedef enum
{
  INT_POL_OUTSIDE_WIN = 0,      /* Interrupt activated, if the value is outside the window */
  INT_POL_INSIDE_WIN = 1       /*  Interrupt activated, if the value is inside the window */
} int_polarity_type_t;

/*!
 * @brief Sensor Interface Error Type.
 */
typedef struct sensor_comm_handle
{
    void *pComm;
	uint8_t* parm;
}sensor_comm_handle_t;

/*!
 *  @brief  Structure contains the "Cyclic Redundancy Check" settings which will be used to calculate the CRC
 */
typedef struct fxps7115_crc_param
{
  seed_type_t eType;  /*!<  Type of seed. */
  uint8_t initialValue; /*!<  Seed value. */
  uint16_t polynomial;  /*!<  Polynomial value. */
  uint8_t crcLength; /*!< Length of the CRC in bit.*/
  uint8_t dataBitStart; /*!< Initial padding to skip bit*/
  uint8_t dataLength;  /*!<  Length of the message to be encoded in bit. (including the CRC length)*/
} fxps7115_crc_param_t;


/*!
 *	@brief	Basics sensor status
 */
typedef enum
{
  eStandardSpiBasicStatus_DeviceInInitialization = 0,
  eStandardSpiBasicStatus_NormalMode = 1,
  eStandardSpiBasicStatus_SelfTest = 2,
  eStandardSpiBasicStatus_InternalErrorPresent = 3,
} eStandardSpiBasicStatus;

/*!
 *	@brief	Detailed sensor status
 */
typedef enum
{
  eStandardSpiDetailedStatus_DeviceInInitialization = 0,
  eStandardSpiDetailedStatus_MemoryError = 1,
  eStandardSpiDetailedStatus_Sypply_Reset_Error = 2,
  eStandardSpiDetailedStatus_CommunicationError = 3,
  eStandardSpiDetailedStatus_None = 0xFF,
} eStandardSpiDetailedStatus;

/*!
*	@brief	Structure with various status returned by sensor after a success transaction
*/
typedef struct
{
  eStandardSpiBasicStatus eBasicStatus;
  eStandardSpiDetailedStatus eDetailedStatus;
  bool bCrcError;
  bool bUnexpectedCommand;
} tStandardSpiTransactionStatus;

/*!
 *	@brief	Type of standard SPI command
 */
typedef enum
{
  eStandardSpiCommand_ReadReg = 0x0C, eStandardSpiCommand_WriteReg = 0x08,
  eStandardSpiCommand_DataRqt0 = 0x01, eStandardSpiCommand_DataRqt1 = 0x03,
  eStandardSpiCommand_DataRqt2 = 0x05, eStandardSpiCommand_DataRqt3 = 0x07,
  eStandardSpiCommand_DataRqt4 = 0x09, eStandardSpiCommand_DataRqt5 = 0x0B,
  eStandardSpiCommand_DataRqt6 = 0x0D, eStandardSpiCommand_DataRqt7 = 0x0F,
  eStandardSpiCommand_Unknown = 0xFF
} eStandardSpiCommand;


extern const fxps7115_st_t fixed_st[];
extern const fxps7115_st_t digital_st[];
extern const fxps7115_part_table_t part_tbl;
extern fxps7115_driver_t fxpsdev;

/**
  * @defgroup  FXPS7250X_Interfaces_Functions
  * @brief     This section provide a set of functions used to read and
  *            write a generic register of the device.
  *            MANDATORY: return 0 -> no Error.
  * @{
  *
  */

/* Generic read/write */
/**
  * @brief  Read generic device register
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  reg   first register address to read.
  * @param  data  buffer for data read.(ptr)
  * @param  len   number of consecutive register to read.
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_read_reg(stmdev_ctx_t *ctx, uint8_t reg,
                            uint8_t *data, uint16_t len);

/**
  * @brief  Write generic device register
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  reg   first register address to write.
  * @param  data  the buffer contains data to be written.(ptr)
  * @param  len   number of consecutive register to write.
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_write_reg(stmdev_ctx_t *ctx, uint8_t reg,
                             const uint8_t *data, uint16_t len);

/**
  * @}
  *
  */

/**
  * @defgroup  FXPS7115X_Common
  * @brief     This section groups common useful functions.
  * @{
  *
  */

/**
  * @brief  Get device identification (WHO_AM_I)
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  id    pointer to the buffer where the device ID (WHO_AM_I) is stored.(ptr)
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_device_id_get(stmdev_ctx_t *ctx, uint8_t *id);

/**
  * @}
  *
  */

/**
  * @defgroup  FXPS7115X_Output_Data
  * @brief     This section groups all the data output functions
  * @{
  *
  */

/**
  * @brief  The interface function to get the raw pressure data.
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  pPressure - return the pressure data
  * @retval returns the status of the operation.
  *
  */
int32_t fxps7115_get_pressure_raw(stmdev_ctx_t *ctx, uint16_t *pPressure);

/**
  * @brief  The interface function to get temperature data.
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  pTemp - return the temperature datart
  * @retval returns the status of the operation.
  *
  */
int32_t fxps7115_get_temperature_raw(stmdev_ctx_t *ctx, uint8_t *pTemp);

/**
  * @}
  *
  */

/**
  * @defgroup  FXPS7115X_Selftest
  * @brief     This section groups all functions for
  *            Self-Test configuration.
  * @{
  *
  */

/**
  * @brief  The interface function to startup self test
  *         This is the startup self test which will use to build complete self test
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  type - set test type
  * @param  testNo - self test number, test no does not matter for common mode self test
  * @param  delay- apply appropriate delay
  * @retval returns the status of the operation.
  *
  */
int32_t fxps7115_startup_self_test(stmdev_ctx_t *ctx, fxps7115_st_test_type_t type, fxps7115_st_test_t testNo, uint8_t delay);

/**
  * @}
  *
  */

/**
  * @defgroup  FXPS7115X_CRC
  * @brief     This section groups all functions for
  *            CRC calculation.
  * @{
  *
  */

/**
  * @brief  The interface CRC calculation for fxps7115
  *         This is CRC calculation function for fxps7115 sensor's SPI interfaces
  * @param  pCrcSettings - CRC Settings parameters.
  * @param  value - value to be encoded
  * @retval return CRC
  *
  */
uint8_t fxps7115_calculate_crc(fxps7115_crc_param_t *pCrcSettings, uint32_t value);

/**
  * @brief  The interface to check the CRC for fxps7115
  *         validate the given CRC value
  * @param  crc - expected crc value
  * @param  pCrcSettings - crcsettings parameters.
  * @param  value - value to be checked.
  * @return true is both crc value match, false if crc error
  *
  */
bool  fxps7115_crc_check(uint8_t crc, fxps7115_crc_param_t* pCrcSettings, uint32_t value);

/**
  * @}
  *
  */

/**
  * @defgroup  FXPS7115X_Status
  * @brief     This section groups all functions for
  *            various device status check.
  * @{
  *
  */

/**
  * @brief  Get device status register (DEVSTAT)
  *
  * @param  ctx     communication interface handler.(ptr)
  * @param  status  pointer to the device status structure.(ptr)
  * @retval         interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_devstat_get(stmdev_ctx_t *ctx, fxps7115_devstat_t *status);

/**
  * @brief  Get device status register 1 (DEVSTAT1)
  *
  * @param  ctx     communication interface handler.(ptr)
  * @param  status  pointer to the device status 1 structure.(ptr)
  * @retval         interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_devstat1_get(stmdev_ctx_t *ctx, fxps7115_devstat1_t *status);

/**
  * @brief  Get device status register 2 (DEVSTAT2)
  *
  * @param  ctx     communication interface handler.(ptr)
  * @param  status  pointer to the device status 2 structure.(ptr)
  * @retval         interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_devstat2_get(stmdev_ctx_t *ctx, fxps7115_devstat2_t *status);

/**
  * @brief  Get device status register 3 (DEVSTAT3)
  *
  * @param  ctx     communication interface handler.(ptr)
  * @param  status  pointer to the device status 3 structure.(ptr)
  * @retval         interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_devstat3_get(stmdev_ctx_t *ctx, fxps7115_devstat3_t *status);

/**
  * @brief  Get DSP status register
  *
  * @param  ctx     communication interface handler.(ptr)
  * @param  status  pointer to the DSP status structure.(ptr)
  * @retval         interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_dsp_stat_get(stmdev_ctx_t *ctx, fxps7115_dsp_stat_t *status);

/**
  * @brief  Set device lock control (ENDINIT bit)
  *
  * @param  ctx   communication interface handler.(ptr)
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  *
  */
int32_t fxps7115_dev_lock_set(stmdev_ctx_t *ctx);

/**
  * @brief  Reset the device
  *         This function triggers a device reset through the appropriate
  *         control mechanism, restoring the device to its default state
  *
  * @param  ctx   communication interface handler.(ptr)
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_reset(stmdev_ctx_t *ctx);

/**
  * @brief  Configure supply error reporting mode
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  val   enable or disable power supply error reporting.
  *               - true  : supply error reporting disaabled
  *               - false : supply error reporting enaabled
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_supply_error_mode(stmdev_ctx_t *ctx, bool val);

/**
  * @}
  *
  */

/**
  * @defgroup  FXPS7115X_I2C_address
  * @brief     This section groups all functions for
  *            I2C configuration.
  * @{
  *
  */

/**
  * @brief  Set user I2C address
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  addr  I2C address to be configured.
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_user_i2c_address_set(stmdev_ctx_t *ctx, fxps7115_i2c_address_t addr);

/**
  * @brief  Get user I2C address
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  addr  I2C address value.
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_user_i2c_address_get(stmdev_ctx_t *ctx, fxps7115_i2c_address_t *addr);

/**
  * @}
  *
  */

/**
  * @defgroup  FXPS7115X_LPF
  * @brief     This section groups all functions for
  *            LPF configuration.
  * @{
  *
  */

/**
  * @brief  Set low-pass filter (LPF) configuration
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  lpf   low-pass filter type to be applied.
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_lpf_set(stmdev_ctx_t *ctx, lpf_type_t lpf);

/**
  * @brief  Get low-pass filter (LPF) configuration
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  lpf   pointer to the low-pass filter type currently configured.(ptr)
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_lpf_get(stmdev_ctx_t *ctx, lpf_type_t *lpf);

/**
  * @}
  *
  */

/**
  * @defgroup  FXPS7115X_Datatype
  * @brief     This section groups all functions for
  *            Data type configuration.
  * @{
  *
  */

/**
  * @brief  Set data type 0 configuration
  *
  * @param  ctx    communication interface handler.(ptr)
  * @param  data0  data type 0 selection.
  * @retval        interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_datatype0_set(stmdev_ctx_t *ctx, datatype_type_t data0);

/**
  * @brief  Get data type 0 configuration
  *
  * @param  ctx    communication interface handler.(ptr)
  * @param  data0  pointer to the data type 0 configuration.(ptr)
  * @retval        interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_datatype0_get(stmdev_ctx_t *ctx, datatype_type_t *data0);

/**
  * @brief  Set data type 1 configuration
  *
  * @param  ctx    communication interface handler.(ptr)
  * @param  data1  data type 1 selection.
  * @retval        interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_datatype1_set(stmdev_ctx_t *ctx, datatype_type_t data1);

/**
  * @brief  Get data type 1 configuration
  *
  * @param  ctx    communication interface handler.(ptr)
  * @param  data1  pointer to the data type 1 configuration.(ptr)
  * @retval        interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_datatype1_get(stmdev_ctx_t *ctx, datatype_type_t *data1);

/**
  * @}
  *
  */

/**
  * @defgroup  FXPS7115X_Threshold
  * @brief     This section groups all functions for
  *            threshold configuration.
  * @{
  *
  */

/**
  * @brief  Set user pressure threshold HIGH limit configuration
  *
  * @param  ctx    communication interface handler.(ptr)
  * @param  high   high threshold value to be set.(value)
  * @retval        interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_threshold_high_set(stmdev_ctx_t *ctx, float high);


/**
  * @brief  Set user pressure threshold LOW limit configuration
  *
  * @param  ctx    communication interface handler.(ptr)
  * @param  low    low threshold value to be set.(value)
  * @retval        interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_threshold_low_set(stmdev_ctx_t *ctx, float low);


/**
  * @}
  *
  */

/**
  * @defgroup  FXPS7115X_Interrupt
  * @brief     This section groups allfunctions for
  *            interrupt configuration.
  * @{
  *
  */

/**
  * @brief  Configure interrupt output pin mode
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  mode  interrupt output pin configuration mode:
  *               - 0: Open-drain, active high with pull-down current
  *               - 1: Open-drain, active low with pull-up current
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_int_out_mode(stmdev_ctx_t *ctx, int_out_type_t mode);

/**
  * @brief  Set interrupt pulse stretch configuration
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  ps    interrupt pulse stretch time selection:
  *               - 0: No pulse stretch (interrupt follows evaluated condition)
  *               - 1: Pulse stretched to approximately 16 ms
  *               - 2: Pulse stretched to approximately 64 ms
  *               - 3: Pulse stretched to approximately 256 ms
  *               Pulse stretch timing is derived from the internal oscillator
  *               and subject to its tolerance.
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_int_pulse_stretch_set(stmdev_ctx_t *ctx, int_ps_type_t ps);

/**
  * @brief  Configure interrupt polarity mode
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  mode  interrupt polarity configuration:
  *               - 0: Interrupt activated when the value is outside
  *                    the window defined by the high and low thresholds
  *               - 1: Interrupt activated when the value is inside
  *                    the window defined by the high and low thresholds
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_int_polarity_mode(stmdev_ctx_t *ctx, int_polarity_type_t mode);

/**
  * @brief  Get sensor timestamp data
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  ts    pointer to the buffer where the timestamp data is stored.(ptr)
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_sensor_timestamp_get(stmdev_ctx_t *ctx, uint8_t *ts);

/**
  * @}
  *
  */

/**
  * @defgroup  FXPS7250X_Region
  * @brief     This section groups allfunctions to get
  *            region configuration.
  * @{
  *
  */
/**
  * @brief  Load UF Region data
  *
  * @param  ctx     communication interface handler.(ptr)
  * @param  region  device region to be loaded.
  * @retval         interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_load_region(stmdev_ctx_t *ctx, uint8_t region);

/**
  * @brief  The interface function read from the fxps7250 sensor register.
  *         This function read a register value from a fxps7250 sensor register. Note: it supports only single byte read at a time
  * @param  ctx   communication interface handler.(ptr)
  * @param  address - Address from the register to read.
  * @param  pReadBuffer - a pointer to read buffer to to store the requested data read.
  * @retval returns the status of the operation.
  *
  */
int32_t fxps7115_read_region(stmdev_ctx_t *ctx, uint16_t address, uint8_t *pReadBuffer);

/**
  * @brief  The interface function write to a fxps7250 sensor register.
  *         This function write to the fxps7250 sensor register.Note: it supports only single byte write at a time
  * @param  ctx   communication interface handler.(ptr)
  * @param  pWriteAddress - Address from the register to read.
  * @param  pWriteBuffer - a pointer to read buffer to store the requested data read.
  * @retval returns the status of the operation.
  *
  */
int32_t fxps7115_write_region(stmdev_ctx_t *ctx, uint16_t pWriteAddress, uint8_t *pWriteBuffer);
/**
  * @brief  Get region C configuration
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  val   pointer to the region C configuration structure.(ptr)
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_region_c_get(stmdev_ctx_t *ctx, fxps7115_regionc_t *val);

/**
  * @brief  Get region D configuration
  *
  * @param  ctx   communication interface handler.(ptr)
  * @param  val   pointer to the region D configuration structure.(ptr)
  * @retval       interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t fxps7115_region_d_get(stmdev_ctx_t *ctx, fxps7115_regiond_t *val);

/**
  * @}
  *
  */

/**
  * @defgroup  FXPS7115X_Sensitivity
  * @brief     These functions convert raw-data into engineering units.
  * @{
  *
  */

/**
  * @brief  FXPS7115 Raw Pressure to kPa unit
  *         This function convert raw-pressure into kPa unit.
  * @param  pressure  Raw pressure value
  * @retval returns compensated pressure value in kPa
  *
  */
float fxps7115_pressure_raw_to_kpa(uint16_t pressure_raw);


/**
  * @brief  FXPS7115 Pressure conversion from kPa to raw value
  *         This function converts pressure from KiloPascal (kPa) into raw sensor units.
  * @param  pressure_pa  Pressure value expressed in kPa
  * @retval returns raw pressure value
  *
  */
uint16_t fxps7115_pressure_kpa_to_raw(float pressure_kpa);


/**
  * @brief FXPS7115 Raw Temperature to DegC unit
  *        This function convert raw-temperature into DegC unit.
  * @param temperature  Raw temperature value
  * retval returns compensated temperature value in degC
  *
  */
int8_t fxps7115_temp_raw_to_degc(int8_t temperature);

/**
  * @}
  *
  */

#ifdef __cplusplus
}
#endif

#endif /* FXPS7250_REG_H */

