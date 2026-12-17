/**
  ******************************************************************************
  * @file    mpxv5004_analog.c
  * @author  Sensors Software Solution Team
  * @brief   MPXV5004 driver file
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

#include "mpxv5004_analog.h"
#include "string.h"


//-----------------------------------------------------------------------
// Global Variables
//-----------------------------------------------------------------------
float CZPO; /* Sample Current Zero Offset */
const char sensor_pn[] = "MPxx5004";

//-----------------------------------------------------------------------
// Functions
//-----------------------------------------------------------------------
int32_t mpxv5004_read_reg(stmdev_ctx_t *ctx, uint8_t reg,
                            uint8_t *data, uint16_t len)
{
  int32_t ret = MPXV5004_SUCCESS;

  if (ctx == NULL || ctx->read_reg == NULL)
  {
    return MPXV5004_INVALIDPARAM_ERR;
  }

  ret = ctx->read_reg(ctx->handle, reg, data, len);

  return ret;
}


int32_t mpxv5004_write_reg(stmdev_ctx_t *ctx, uint8_t reg,
                             const uint8_t *data, uint16_t len)
{
  int32_t ret = MPXV5004_ERROR_READ_ONLY;
  return ret;
}


void mpxv5004_device_id_get(stmdev_ctx_t *ctx, char *str)
{
  strcpy(str, sensor_pn);
}


int32_t mpxv5004_pressure_raw_get(stmdev_ctx_t *ctx, uint16_t *pPressure)
{
  int32_t ret = MPXV5004_SUCCESS;
  int16_t raw_pressure = 0;
  uint8_t buff[2] = {0};  //MPXV5004_DATA_SIZE

  ret = mpxv5004_read_reg(ctx, 0, buff, 2);
  raw_pressure = ((int16_t)((buff[1]<< 8) & 0xFF00) | buff[0]);

  *pPressure = raw_pressure;

  return ret;
}


void mpxv5004_zero_offset_set(float zero_offset)
{
  /* Set Sample Current Zero Pressure Offset */
  CZPO = zero_offset;
}


void mpxv5004_zero_offset_get(float *zero_offset)
{
  /* Get Sample Current Zero Pressure Offset */
  *zero_offset = CZPO;
}


float mpxv5004_pressure_raw_to_kpa(uint32_t pressure_raw, bool auto_zero_en)
{
  /* ADC counts -> ADC voltage */
  const float v_adc = ((float)pressure_raw * ADC_VREF_VOLTS) / ADC_MAX_COUNTS;
  float pressure_kPa;

  /* No additional transfer-function compensation is required.
   *
   * The external circuitry scales the sensor output to the ADC input range
   * (3.3 V reference) using a voltage divider with a ratio of approximately
   * 0.66. Pressure is therefore calculated directly from the ADC reading
   * using the inverse sensor transfer function.
   *
   * Refer to the sensor datasheet for transfer-function details.
   */

  /* Undo divider scaling to recover sensor output voltage */
  const float v_out = v_adc / VDIV_K;

  pressure_kPa =  (v_out / SENSOR_VS_VOLTS) - MPXV5004_OFFSET;
  pressure_kPa /= MPXV5004_SENS;

  if (auto_zero_en)
  {
    /* Apply zero-offset compensation */
    if (pressure_kPa > CZPO)
    {
      /* Remove the stored zero-pressure baseline */
      pressure_kPa -= CZPO;
    }
    else
      /* Prevent negative pressure caused by offset or measurement noise */
      pressure_kPa = 0;
  }

  return pressure_kPa;
}

