/**
  ******************************************************************************
  * @file    nbp8fd4s_reg.h
  * @author  Sensors Software Solution Team
  * @brief   This file contains all the functions prototypes for the
  *          nbp8fd4s_reg.c driver.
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
#ifndef NBP8FD4S_REG_H
#define NBP8FD4S_REG_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include "stdbool.h"
#include <math.h>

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

typedef int32_t (*nbp8fd4s_write_ptr)(void *, uint8_t *, uint8_t *, uint16_t);
typedef int32_t (*nbp8fd4s_read_ptr)(void *, uint8_t *, uint8_t *, uint16_t);
typedef void (*stmdev_mdelay_ptr)(uint32_t millisec);

/* STdC-style context */
typedef struct
{
  /** Component mandatory fields **/
  nbp8fd4s_write_ptr  write_reg;
  nbp8fd4s_read_ptr   read_reg;
  /** Component optional fields **/
  stmdev_mdelay_ptr   mdelay;
  /** Customizable optional pointer **/
  void *handle;

  /** private data **/
  void *priv_data;
} nbp8fd4s_ctx_t;

/**
  * @}
  *
  */

typedef struct
{
  /* per driver instance private data */
} nbp8fd4s_priv_t;


/* The NBP8FD4S Sensor Internal Register Map. */
#define NBP8FD4S_SPIOPS      0x38U

#define NBP8FD4S_PSP         0x50U
#define NBP8FD4S_STPER       0x51U
#define NBP8FD4S_PINCFG      0x52U
#define NBP8FD4S_INTTRIG     0x53U
#define NBP8FD4S_PCCFG       0x54U
#define NBP8FD4S_STATUS      0x55U
#define NBP8FD4S_SENSTATUS   0x56U
#define NBP8FD4S_CMD         0x57U
#define NBP8FD4S_PCDEBT      0x58U
#define NBP8FD4S_PCFIXTH     0x59U
#define NBP8FD4S_PCFIXTL     0x5AU
#define NBP8FD4S_PCMINT      0x5BU
#define NBP8FD4S_PCRELTH     0x5CU
#define NBP8FD4S_PCRELTL     0x5DU
#define NBP8FD4S_PCSLOPETH   0x5EU
#define NBP8FD4S_PCSLOPETL   0x5FU
#define NBP8FD4S_TCODE       0x70U
#define NBP8FD4S_VCODE       0x71U
#define NBP8FD4S_INDFIFO     0x75U
#define NBP8FD4S_PFIFOH1     0x76U
#define NBP8FD4S_PFIFOL1     0x77U
#define NBP8FD4S_PFIFOH2     0x78U
#define NBP8FD4S_PFIFOL2     0x79U
#define NBP8FD4S_PFIFOH3     0x7AU
#define NBP8FD4S_PFIFOL3     0x7BU
#define NBP8FD4S_PFIFOH4     0x7CU
#define NBP8FD4S_PFIFOL4     0x7DU
#define NBP8FD4S_PFIFOH5     0x7EU
#define NBP8FD4S_PFIFOL5     0x7FU
#define NBP8FD4S_PFIFOH6     0x80U
#define NBP8FD4S_PFIFOL6     0x81U
#define NBP8FD4S_PFIFOH7     0x82U
#define NBP8FD4S_PFIFOL7     0x83U
#define NBP8FD4S_PFIFOH8     0x84U
#define NBP8FD4S_PFIFOL8     0x85U
#define NBP8FD4S_PFIFOH9     0x86U
#define NBP8FD4S_PFIFOL9     0x87U
#define NBP8FD4S_PFIFOH10    0x88U
#define NBP8FD4S_PFIFOL10    0x89U
#define NBP8FD4S_PFIFOH11    0x8AU
#define NBP8FD4S_PFIFOL11    0x8BU
#define NBP8FD4S_PFIFOH12    0x8CU
#define NBP8FD4S_PFIFOL12    0x8DU

/* SPIOPS */
#define NBP8FD4S_SPIOPS_COMM_RDY	0x04

/* RDY/INT polarity */
#define INTPOL_ASSERT_HIGH			0x20
#define INTPOL_ASSERT_LOW			0x00

/* Traceability information */
#define NBP8FD4S_FW_VERSION         0x804U
#define NBP8FD4S_FW_DERIVATIVE      0x805U // Address of NBP WHO_AM_I
#define NBP8FD4S_UNIQUE_ID_B1       0x15FC
#define NBP8FD4S_UNIQUE_ID_B2       0x15FD
#define NBP8FD4S_UNIQUE_ID_B3       0x15FE
#define NBP8FD4S_UNIQUE_ID_B4       0x15FF

#define NBP8FD4S_FW_DERIVATIVE_VAL   0x85

/* FIFO info */
#define NBP8FD4S_FIFO_START  0x76U
#define NBP8FD4S_INDFIFO_RESET_VALUE	0x76


/* Sensors Offset and Sensitivity */
#define NBP8FD4S_PRESSURE_SENSITIVITY  		0.206f
#define NBP8FD4S_PRESSURE_OFFSET	   		39.6f
#define NBP8FD4S_TEMPERATURE_SENSITIVITY	1.f
#define NBP8FD4S_TEMPERATURE_OFFSET   		-55.f
#define NBP8FD4S_VOLTAGE_SENSITIVITY		0.01f
#define NBP8FD4S_VOLTAGE_OFFSET   			1.22f


/******************************************************************************/
/* REGISTER TYPES                                                             */
/******************************************************************************/

/*--------------------------------
** Register: SPIOPS
** Enum: NBP8FD4S_STATUS
** --
** Offset : 0x38 - SPI Operations.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN

    uint8_t flash_range : 2;   /* Configure the range of FLASH addresses accessible by SPI. */
    uint8_t core_tr_hold : 1;  /* Forces SPI to have exclusive access to internal registers. 
                                  0 = normal operation, 1 = CPU halted and SPI takes control. */
    uint8_t reserved : 5;

#else

    uint8_t reserved : 5;
    uint8_t core_tr_hold : 1;  /* Forces SPI to have exclusive access to internal registers. 
                                  0 = normal operation, 1 = CPU halted and SPI takes control. */
    uint8_t flash_range : 2;   /* Configure the range of FLASH addresses accessible by SPI. */

#endif
  } b;
  uint8_t w;
} nbp8fd4s_spiops_t;


/*--------------------------------
** Register: PSP
** Enum: NBP8FD4S_PSP
** --
** Offset : 0x50 - Pressure Sampling Period.
** ------------------------------*/
typedef uint8_t nbp8fd4s_psp_t;


/*--------------------------------
** Register: STPER
** Enum: NBP8FD4S_STPER
** --
** Offset : 0x51 - Self-Test Execution Period.
** ------------------------------*/
typedef uint8_t nbp8fd4s_stper_t;


/*--------------------------------
** Register: PINCFG
** Enum: NBP8FD4S_PINCFG
** --
** Offset : 0x52 - PIN Configuration.
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN
    uint8_t pincfg : 3;   /* It configures the PTB1 pin function. */
    uint8_t reserved : 5;
#else
    uint8_t reserved : 5;
    uint8_t pincfg : 3;   /* It configures the PTB1 pin function. */
#endif
  } b;
  uint8_t w;
} nbp8fd4s_pincfg_t;


/*--------------------------------
** Register: INTTRIG
** Enum: NBP8FD4S_INTTRIG
** --
** Offset : 0x53 - Interrupt pulse Trigger
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN

    uint8_t sensrdy : 1;  /* Generates an INT pulse when sensor data acquisition is completed. */
    uint8_t senserr : 1;  /* Generates an INT pulse when sensor failure occurs. */
    uint8_t sterr : 1;    /* Generates an INT pulse when ADC or Pcell self-test fails. */
    uint8_t fverr : 1;    /* Generates an INT pulse when firmware verification fails. */
    uint8_t intdur : 1;   /* INT pulse duration control. 0 = 4 ms, 1 = 8 ms. */
    uint8_t intpol : 1;   /* INT polarity. 0 = active low, 1 = active high. */
    uint8_t reserved : 2;

#else

    uint8_t reserved : 2;
    uint8_t intpol : 1;   /* INT polarity. 0 = active low, 1 = active high. */
    uint8_t intdur : 1;   /* INT pulse duration control. 0 = 4 ms, 1 = 8 ms. */
    uint8_t fverr : 1;    /* Generates an INT pulse when firmware verification fails. */
    uint8_t sterr : 1;    /* Generates an INT pulse when ADC or Pcell self-test fails. */
    uint8_t senserr : 1;  /* Generates an INT pulse when sensor failure occurs. */
    uint8_t sensrdy : 1;  /* Generates an INT pulse when sensor data acquisition is completed. */

#endif
  } b;
  uint8_t w;
} nbp8fd4s_inttrig_t;


/*--------------------------------
** Register: PCCFG
** Enum: NBP8FD4S_PCCFG
** --
** Offset : 0x54 - Pressure Change Configuration
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN

    uint8_t ften : 1;     /* Fixed Threshold Enable. 0 = disabled, 1 = enabled. */
    uint8_t rten : 1;     /* Relative Threshold Enable. 0 = disabled, 1 = enabled. */
    uint8_t sten : 1;     /* Slope Threshold Enable. 0 = disabled, 1 = enabled. */
    uint8_t reserved : 5;

#else

    uint8_t reserved : 5;
    uint8_t sten : 1;     /* Slope Threshold Enable. 0 = disabled, 1 = enabled. */
    uint8_t rten : 1;     /* Relative Threshold Enable. 0 = disabled, 1 = enabled. */
    uint8_t ften : 1;     /* Fixed Threshold Enable. 0 = disabled, 1 = enabled. */

#endif
  } b;
  uint8_t w;
} nbp8fd4s_pccfg_t;


/*--------------------------------
** Register: STATUS
** Enum: NBP8FD4S_STATUS
** --
** Offset : 0x55 - Status of the latest executions
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN

    uint8_t sensf : 1;    /* Latest sensor acquisition completed with errors detailed in SENSTATUS. */
    uint8_t adcstf : 1;   /* Latest ADC self-test completed with errors. */
    uint8_t pstf : 1;     /* Latest pressure cell self-test completed with errors. */
    uint8_t fvf : 1;      /* Latest firmware verification completed with errors. */
    uint8_t pcftf : 1;    /* Pressure exceeded fixed threshold. */
    uint8_t pcrtf : 1;    /* Pressure exceeded relative threshold. */
    uint8_t pcstf : 1;    /* Pressure slope exceeded slope threshold. */
    uint8_t intf : 1;     /* Condition for interrupt pulse generation is met. */

#else

    uint8_t intf : 1;     /* Condition for interrupt pulse generation is met. */
    uint8_t pcstf : 1;    /* Pressure slope exceeded slope threshold. */
    uint8_t pcrtf : 1;    /* Pressure exceeded relative threshold. */
    uint8_t pcftf : 1;    /* Pressure exceeded fixed threshold. */
    uint8_t fvf : 1;      /* Latest firmware verification completed with errors. */
    uint8_t pstf : 1;     /* Latest pressure cell self-test completed with errors. */
    uint8_t adcstf : 1;   /* Latest ADC self-test completed with errors. */
    uint8_t sensf : 1;    /* Latest sensor acquisition completed with errors detailed in SENSTATUS. */

#endif
  } b;
  uint8_t w;
} nbp8fd4s_status_t;


/*--------------------------------
** Register: SENSTATUS
** Enum: NBP8FD4S_SENSTATUS
** --
** Offset : 0x56 - Sensor Status
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN

    uint8_t vunder : 1;   /* Latest voltage measurement resulted in an underflow. */
    uint8_t vover : 1;    /* Latest voltage measurement resulted in an overflow. */
    uint8_t tunder : 1;   /* Latest temperature measurement resulted in an underflow. */
    uint8_t tover : 1;    /* Latest temperature measurement resulted in an overflow. */
    uint8_t punder : 1;   /* Latest pressure measurement resulted in an underflow. */
    uint8_t pover : 1;    /* Latest pressure measurement resulted in an overflow. */
    uint8_t lvw : 1;      /* Voltage suspected below operating range, pressure accuracy is not guaranteed. */
    uint8_t adcerr : 1;   /* ADC error occurred during latest sensor acquisition. */

#else

    uint8_t adcerr : 1;   /* ADC error occurred during latest sensor acquisition. */
    uint8_t lvw : 1;      /* Voltage suspected below operating range, pressure accuracy is not guaranteed. */
    uint8_t pover : 1;    /* Latest pressure measurement resulted in an overflow. */
    uint8_t punder : 1;   /* Latest pressure measurement resulted in an underflow. */
    uint8_t tover : 1;    /* Latest temperature measurement resulted in an overflow. */
    uint8_t tunder : 1;   /* Latest temperature measurement resulted in an underflow. */
    uint8_t vover : 1;    /* Latest voltage measurement resulted in an overflow. */
    uint8_t vunder : 1;   /* Latest voltage measurement resulted in an underflow. */

#endif
  } b;
  uint8_t w;
} nbp8fd4s_senstatus_t;


/*--------------------------------
** Register: CMD
** Enum: NBP8FD4S_CMD
** --
** Offset : 0x57 - Command Register
** ------------------------------*/
typedef union
{
  struct
  {
#if DRV_BYTE_ORDER == DRV_LITTLE_ENDIAN

    uint8_t adcst : 1;    /* Request one-time ADC self-test. */
    uint8_t pst : 1;      /* Request one-time pressure cell self-test. */
    uint8_t fv : 1;       /* Request one-time firmware verification. */
    uint8_t reset : 1;    /* Request one-time register reset. */
    uint8_t clrfifo : 1;  /* Request clearing of the pressure FIFO. */
    uint8_t reserved : 2;
    uint8_t ackintf : 1;  /* Clear STATUS and SENSTATUS registers. */

#else

    uint8_t ackintf : 1;  /* Clear STATUS and SENSTATUS registers. */
    uint8_t reserved : 2;
    uint8_t clrfifo : 1;  /* Request clearing of the pressure FIFO. */
    uint8_t reset : 1;    /* Request one-time register reset. */
    uint8_t fv : 1;       /* Request one-time firmware verification. */
    uint8_t pst : 1;      /* Request one-time pressure cell self-test. */
    uint8_t adcst : 1;    /* Request one-time ADC self-test. */

#endif
  } b;
  uint8_t w;
} nbp8fd4s_cmd_t;


/*--------------------------------
** Register: PCDEBT
** Enum: NBP8FD4S_PCDEBT
** --
** Offset : 0x58
** PCDEBT[7:0]: The debounce threshold defines the minimum
** debounce value to consider that a Pressure Change
** condition has been met.
** ------------------------------*/
typedef uint8_t nbp8fd4s_pcdebt_t;


/*--------------------------------
** Register: PCFIXTH
** Enum: NBP8FD4S_PCFIXTH
** --
** Offset : 0x59
** PCFIXT[15:8]: MSB byte of the fixed threshold value
** used in the Fixed Threshold algorithm.
** ------------------------------*/
typedef uint8_t nbp8fd4s_pcfixth_t;


/*--------------------------------
** Register: PCFIXTL
** Enum: NBP8FD4S_PCFIXTL
** --
** Offset : 0x5A
** PCFIXT[7:0]: LSB byte of the fixed threshold value
** used in the Fixed Threshold algorithm.
** ------------------------------*/
typedef uint8_t nbp8fd4s_pcfixtl_t;


/*--------------------------------
** Register: PCMINT
** Enum: NBP8FD4S_PCMINT
** --
** Offset : 0x5B
** PCMINT[7:0]: Minimum number of counts by which the
** current pressure value must exceed the previous
** pressure value.
** ------------------------------*/
typedef uint8_t nbp8fd4s_pcmint_t;


/*--------------------------------
** Register: PCRELTH
** Enum: NBP8FD4S_PCRELTH
** --
** Offset : 0x5C
** PCRELT[15:8]: MSB byte of the relative threshold
** value used in the Relative Threshold algorithm.
** ------------------------------*/
typedef uint8_t nbp8fd4s_pcrelth_t;


/*--------------------------------
** Register: PCRELTL
** Enum: NBP8FD4S_PCRELTL
** --
** Offset : 0x5D
** PCRELT[7:0]: LSB byte of the relative threshold
** value used in the Relative Threshold algorithm.
** ------------------------------*/
typedef uint8_t nbp8fd4s_pcreltl_t;


/*--------------------------------
** Register: PCSLOPETH
** Enum: NBP8FD4S_PCSLOPETH
** --
** Offset : 0x5E
** PCSLOPET[15:8]: MSB byte of the rate of change
** threshold value used in the Slope Threshold algorithm.
** ------------------------------*/
typedef uint8_t nbp8fd4s_pcslopeth_t;


/*--------------------------------
** Register: PCSLOPETL
** Enum: NBP8FD4S_PCSLOPETL
** --
** Offset : 0x5F
** PCSLOPET[7:0]: LSB byte of the rate of change
** threshold value used in the Slope Threshold algorithm.
** ------------------------------*/
typedef uint8_t nbp8fd4s_pcslopetl_t;


/*--------------------------------
** Register: TCODE
** Enum: NBP8FD4S_TCODE
** --
** Offset : 0x70
** TCODE[7:0]: Most recent compensated internal
** device temperature measurement.
** ------------------------------*/
typedef uint8_t nbp8fd4s_tcode_t;


/*--------------------------------
** Register: VCODE
** Enum: NBP8FD4S_VCODE
** --
** Offset : 0x71
** VCODE[7:0]: Most recent compensated internal
** device voltage measurement.
** ------------------------------*/
typedef uint8_t nbp8fd4s_vcode_t;


/*--------------------------------
** Register: INDFIFO
** Enum: NBP8FD4S_INDFIFO
** --
** Offset : 0x75
** INDFIFO[7:0]: Stores the address of the last
** byte written in the pressure PFIFO.
** ------------------------------*/
typedef uint8_t nbp8fd4s_indfifo_t;


/*--------------------------------
** Register: PFIFOH1
** Enum: NBP8FD4S_PFIFOH1
** --
** Offset : 0x76
** PFIFO1[15:8]: MSB of Pressure Sample 1.
** ------------------------------*/
typedef uint8_t nbp8fd4s_pfifoh1_t;


/*--------------------------------
** Register: PFIFOL1
** Enum: NBP8FD4S_PFIFOL1
** --
** Offset : 0x77
** PFIFO1[7:0]: LSB of Pressure Sample 1.
** ------------------------------*/
typedef uint8_t nbp8fd4s_pfifol1_t;

/******************************************************************************/
/* ENUMS                                                                      */
/******************************************************************************/

/*
 * PSP[7:0]:
 * It configures the period at which pressure measurement is triggered.
 */
typedef enum
{
  NBP8FD4S_PSP_10_MS   = 0x00,
  NBP8FD4S_PSP_20_MS   = 0x01,
  NBP8FD4S_PSP_40_MS   = 0x02,
  NBP8FD4S_PSP_70_MS   = 0x03,
  NBP8FD4S_PSP_135_MS  = 0x04,
  NBP8FD4S_PSP_510_MS  = 0x05,
  NBP8FD4S_PSP_1000_MS = 0x06,
} nbp8fd4s_psp_period_t;

typedef struct
{
  uint8_t polarity;
  uint8_t duration;
} nbp8fd4s_intpin_config_t;


/**
  * @defgroup  NBP8FD4S
  * @brief     This section provide a set of functions used to read and
  *            write a generic register of the device.
  *            MANDATORY: return 0 -> no Error.
  * @{
  *
  */

/**
  * @brief  NBP8FD4S generic device register read
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  reg   register to read
  * @param  data  pointer to buffer that store the data read(ptr)
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t nbp8fd4s_read_reg(nbp8fd4s_ctx_t *ctx, uint16_t reg, uint8_t *data);

/**
  * @brief  NBP8FD4S generic device register write
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @param  reg   register to write
  * @param  data  pointer to data to write in register reg(ptr)
  * @param  getWriteStatus   whether to get status to last write command
  * @retval Interface status (MANDATORY: return 0 -> no Error)
  *
  */
int32_t nbp8fd4s_write_reg(nbp8fd4s_ctx_t *ctx, uint16_t reg, uint8_t data, bool getWriteStatus);

/**
  * @}
  *
  */

/**
  * @defgroup  NBP8FD4S Communication
  * @brief     This section groups functions used to establish and release communication
  * @{
  *
  */

/**
  * @brief  NBP8FD4S dummy read
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_dummy_read(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S release communication
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_release_communication(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S check communication ready
  *
  * @param  ctx   read / write interface definitions(ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_check_communication_ready(nbp8fd4s_ctx_t *ctx);

/**
  * @}
  *
  */

/**
  * @defgroup  NBP8FD4S Traceability
  * @brief     This section groups functions used to read traceability information
  * @{
  *
  */

/**
  * @brief  NBP8FD4S get firmware info
  *
  * @param  ctx   			read / write interface definitions (ptr)
  * @param  fw_version   	pointer to firmware version read (ptr)
  * @param  fw_derivative   pointer to firmware derivative read (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_firmware_info_get(nbp8fd4s_ctx_t *ctx, uint8_t *fw_version, uint8_t *fw_derivative);

/**
  * @brief  NBP8FD4S get unique ID
  *
  * @param  ctx   			read / write interface definitions (ptr)
  * @param  unique_id   	pointer to unique ID read (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_unique_id_get(nbp8fd4s_ctx_t *ctx, uint32_t *unique_id);

/**
  * @}
  *
  */

/**
  * @defgroup  NBP8FD4S Sensor Data
  * @brief     This section groups functions for sensor data read and conversion
  * @{
  *
  */

/**
  * @brief  NBP8FD4S get raw temperature (in counts)
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @param  val   	pointer to raw temperature (in counts) read (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_temperature_raw_get(nbp8fd4s_ctx_t *ctx, uint8_t *val);

/**
  * @brief  NBP8FD4S get raw voltage (in counts)
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @param  val   	pointer to raw voltage (in counts) read (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_voltage_raw_get(nbp8fd4s_ctx_t *ctx, uint8_t *val);

/**
  * @brief  NBP8FD4S get raw pressure (in counts)
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @param  val   	pointer to raw pressure (in counts) read (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_pressure_raw_get(nbp8fd4s_ctx_t *ctx, uint16_t *val);

/**
  * @brief  NBP8FD4S get temperature (in degree celsius)
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @param  val   	pointer to temperature read (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_temperature_get(nbp8fd4s_ctx_t *ctx, float *val);

/**
  * @brief  NBP8FD4S get voltage (in volt)
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @param  val   	pointer to voltage read (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_voltage_get(nbp8fd4s_ctx_t *ctx, float *val);

/**
  * @brief  NBP8FD4S get pressure (in kPa)
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @param  val   	pointer to pressure read (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_pressure_get(nbp8fd4s_ctx_t *ctx, float *val);

/**
  * @}
  *
  */

/**
  * @defgroup  NBP8FD4S Commands
  * @brief     This section groups functions used to trigger commands
  * @{
  *
  */

/**
  * @brief  NBP8FD4S clear INT flag
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_clear_INTF_flag(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S reset registers
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_reset_registers(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S trigger ADC self-test
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_trig_ADC_self_test(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S trigger Pcell self-test
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_trig_Pcell_self_test(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S trigger firmware verification
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_trig_firmware_verification(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S clear FIFO
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_clear_fifo(nbp8fd4s_ctx_t *ctx);

/**
  * @}
  *
  */

/**
  * @defgroup  NBP8FD4S Pressure Change Algorithms
  * @brief     This section groups functions to configure the algorithms
  * @{
  *
  */

/**
  * @brief  NBP8FD4S enable fixed threshold algorithm
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_algo_fix_threshold_enable(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S disable fixed threshold algorithm
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_algo_fix_threshold_disable(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S enable relative threshold algorithm
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_algo_rel_threshold_enable(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S disable relative threshold algorithm
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_algo_rel_threshold_disable(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S enable slope threshold algorithm
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_algo_slope_threshold_enable(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S disable slope threshold algorithm
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_algo_slope_threshold_disable(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S set fixed threshold value
  *
  * @param  ctx   			read / write interface definitions (ptr)
  * @param  u16Threshold   	threshold value to write
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_fixed_threshold_set(nbp8fd4s_ctx_t *ctx, uint16_t u16Threshold);

/**
  * @brief  NBP8FD4S set relative threshold value
  *
  * @param  ctx   			read / write interface definitions (ptr)
  * @param  u16Threshold   	threshold value to write
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_relative_threshold_set(nbp8fd4s_ctx_t *ctx, uint16_t u16Threshold);

/**
  * @brief  NBP8FD4S set slope threshold value
  *
  * @param  ctx   			read / write interface definitions (ptr)
  * @param  u16Threshold   	threshold value to write
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_slope_threshold_set(nbp8fd4s_ctx_t *ctx, uint16_t u16Threshold);

/**
  * @}
  *
  */

/**
  * @defgroup  NBP8FD4S Data Ready Interrupt
  * @brief     This section groups functions used to configure the data ready interrupt
  * @{
  *
  */

/**
  * @brief  NBP8FD4S enable data ready interrupt
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_data_ready_int_enable(nbp8fd4s_ctx_t *ctx);

/**
  * @brief  NBP8FD4S disable data ready interrupt
  *
  * @param  ctx   	read / write interface definitions (ptr)
  * @retval       Interface status (MANDATORY: return 0 -> no Error)
  */
int32_t nbp8fd4s_data_ready_int_disable(nbp8fd4s_ctx_t *ctx);

/**
  * @}
  *
  */


#ifdef __cplusplus
}
#endif

#endif /* NBP8FD4S_REG_H */
