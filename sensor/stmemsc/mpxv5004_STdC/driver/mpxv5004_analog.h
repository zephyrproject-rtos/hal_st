/**
  ******************************************************************************
  * @file    mpxv5004_analog.h
  * @author  Sensors Software Solution Team
  * @brief   This file contains all the functions prototypes for the
  *          mpxv5004_analog.c driver.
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
#ifndef MPXV5004_REG_H
#define MPXV5004_REG_H


#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <stdbool.h>


/**
  * @defgroup  MPXV5004_sensor MPXV5004 Sensor driver definitions
  * @{
  *
  */

/** @defgroup MPXV5004_regs MPXV5004 Register section
  * @brief       This section provides sensor's register related definitions
  * @{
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

typedef struct mpxv5004_crc_param crc_param_t;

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
} mpxv5004_priv_t;

/**
  * @}
  *
  */

/** @defgroup MPXV5004_Infos MPXV Configuration constants
  * @{
  *
  */
  
#define MPXV5004_SETB         1  /* Set Bit */
#define MPXV5004_RSTB         0  /* Reset Bit */


#define CONFIG_RETRY          (0x05) /* Re try to see if the configuration is properly set */
#define MPXV5004_TEMP_OFFSET    (68)   /* Temperature offset */
#define MPXV5004_TEMP_SEN        (1)    /* temperature Sensitivity*/

#define MPXV5004_TIMESTAMP_SIZE 6U

//ADC values
#define VALUE_8BIT       (1 << 8)
#define VALUE_10BIT      (1 << 10)
#define VALUE_12BIT      (1 << 12)
#define VALUE_16BIT      (1 << 16)
#define ADC_MAX_8BIT     (VALUE_8BIT - 1)
#define ADC_MAX_10BIT    (VALUE_10BIT - 1)
#define ADC_MAX_12BIT    (VALUE_12BIT - 1)
#define ADC_MAX_16BIT    (VALUE_16BIT - 1)

/*---------------------------------------------------------------------------
 * Voltage divider used to scale the sensor output to the ADC input range.
 *
 * The MPXV5004 is powered from 5.0 V, while the MCU ADC reference is 3.3 V.
 * A resistor divider attenuates the sensor output voltage so that the sensor
 * full-scale output remains within the ADC input range.
 *
 * Ideal scaling factor:
 *     3.3 V / 5.0 V = 0.66
 */

/* Voltage divider resistor values (Ohms)
 *
 * Sensor Output ---- R1 ----+---- ADC Input
 *                            |
 *                            R2
 *                            |
 *                           GND
 *
 */
#define VDIV_R1_OHMS      (5100.0f)   /* Voltage divider resistor values (Ohms) */
#define VDIV_R2_OHMS     (10000.0f)   /* Voltage divider resistor values (Ohms) */

/* Divider ratio */
#define VDIV_K            (VDIV_R2_OHMS / (VDIV_R1_OHMS + VDIV_R2_OHMS))

/* ADC configuration */
#define ADC_VREF_VOLTS    (3.3f)
#define ADC_MAX_COUNTS    ADC_MAX_12BIT    /* 12-bit ADC */

/* MPXV5004 supply voltage */
#define SENSOR_VS_VOLTS   (5.0f)

//MPXV5004 Sensor
#define MPXV5004_OFFSET          0.2f
#define MPXV5004_SENS            0.2f

/**
  * @}
  *
  */
  


/*!
 * @brief MPXV5004 error codes.
 */
typedef enum mpxv5004_error_code
{
  MPXV5004_SUCCESS           = 0,   /**< Success value returned by sensor APIs. */
  MPXV5004_ERROR             = 1,   /**< Device error, Wrong data.*/
  MPXV5004_INVALIDPARAM_ERR  = 2,   /**< Invalid Param Error value by SENSOR APIs. */
  MPXV5004_INIT_ERR          = 3,   /**< SENSOR Init Error value returned by Init API. */
  MPXV5004_READ_ERR          = 4,   /**< SENSOR Read Error value returned by Read API. */
  MPXV5004_ERROR_READ_ONLY   = 5,   /**< SENSOR error, device is analog output (read only). */
} mpxv5004_error_code_t;

extern float CZPO; /* Sample Current Zero Offset */

/**
  * @} closing MPXV5004_regs section
  *
  */

/**
  * @defgroup  MPXV5004_APIs MPXV5004 APIs
  * @brief     This section provides a set of functions needed to drive the
  *            mpvx5004 enhanced inertial module.
  * @{
  *
  */

/*
 * These are the basic platform dependent I/O routines to read
 * and write device registers connected on a standard bus.
 * The driver keeps offering a default implementation based on function
 * pointers to read/write routines for backward compatibility.
 */

/**
  * @defgroup  Interface Interfaces functions
  * @brief     This section provide a set of functions used to read and
  *            write a generic register of the device.
  *            MANDATORY: return 0 -> no Error.
  * @{
  *
  */
  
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
int32_t mpxv5004_read_reg(stmdev_ctx_t *ctx, uint8_t reg,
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
int32_t mpxv5004_write_reg(stmdev_ctx_t *ctx, uint8_t reg,
                             const uint8_t *data, uint16_t len);


/**
  * @brief  Get device identification string (part number).
  *         The sensor part number is defined as a constant string:
  *         const char sensor_pn[] = "MPxx5004";
  * @param  ctx   Pointer to device context (unused).
  * @param  str   Pointer to the destination buffer where the string
  *               will be copied.
  * @retval None
  */
void mpxv5004_device_id_get(stmdev_ctx_t *ctx, char *str);



/**
  * @brief  Get raw pressure data from ADC conversion.
  *         The MPXV5004 sensor provides an analog output only.
  *         This function returns the raw ADC conversion value,
  *         which corresponds to the sensor output voltage.
  *         No scaling or pressure conversion is applied.
  * @param  ctx        Pointer to device context (ADC/IO interface handler).
  * @param  pPressure  Pointer to variable where the raw ADC value will be stored.
  * @retval            Status of the operation.
  */
int32_t mpxv5004_pressure_raw_get(stmdev_ctx_t *ctx, uint16_t *pPressure);


/**
  * @brief  Set pressure zero offset (baseline).
  *         This function stores the zero-pressure reference value
  *         (baseline). The stored offset is applied to subsequent pressure
  *         samples to compensate raw ADC readings.
  * @param  zero_offset  Pre-computed pressure baseline value obtained
  *                      under no applied pressure (ambient condition).
  * @retval None
  */
void mpxv5004_zero_offset_set(float zero_offset);


/**
  * @brief  Get pressure zero offset (baseline).
  *         The resulting value can be used as a baseline and provided to
  *         mpxv5004_zero_offset_set().
  * @param  zero_offset  Pointer to variable where the computed baseline
  *                      value will be stored.
  * @retval None
  */
void mpxv5004_zero_offset_get(float *zero_offset);


/**
  * @brief  Convert MPXV5004X raw pressure reading to kPa
  *         This function converts a raw pressure value into kPa units.
  *         The raw pressure is derived from ADC conversion (in LSB / voltage).
  *         Optionally applies auto-zero compensation when enabled.
  * @param  pressure_raw   Raw pressure value from ADC (LSB)
  * @param  auto_zero_en   Enable/disable auto-zero compensation
  *                        (true = apply offset correction)
  * @retval Returns compensated pressure value in kPa
  */
float mpxv5004_pressure_raw_to_kpa(uint32_t pressure_raw, bool auto_zero_en);

/**
  * @}
  *
  */

/**
  * @} closing MPXV5004_APIs section
  *
  */

/**
  * @} closing MPXV5004_sensor
  *
  */
  
#ifdef __cplusplus
}
#endif

#endif /* MPXV5004_REG_H */
