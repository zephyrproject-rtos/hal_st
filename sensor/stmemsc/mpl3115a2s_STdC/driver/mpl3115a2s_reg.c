/**
  ******************************************************************************
  * @file    mpl3115a2s_reg.c
  * @author  Sensors Software Solution Team
  * @brief   MPL3115A2S driver file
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

#include "mpl3115a2s_reg.h"

int32_t mpl3115a2s_read_reg(stmdev_ctx_t *ctx, uint8_t reg,
                            uint8_t *data, uint16_t len)
{
  int32_t ret;

  if (ctx == NULL || ctx->read_reg == NULL)
  {
      return -1;
  }

  ret = ctx->read_reg(ctx->handle, reg, data, len);

  return ret;
}

int32_t mpl3115a2s_write_reg(stmdev_ctx_t *ctx, uint8_t reg,
                             const uint8_t *data, uint16_t len)
{
  int32_t ret;

  if (ctx == NULL || ctx->write_reg == NULL)
  {
      return -1;
  }

  ret = ctx->write_reg(ctx->handle, reg, data, len);

  return ret;
}

int32_t mpl3115a2s_device_id_get(stmdev_ctx_t *ctx, uint8_t *id)
{
  if (id == NULL)
  {
    return -1;
  }

  return mpl3115a2s_read_reg(ctx, MPL3115A2S_WHO_AM_I, id, 1);

}

int32_t mpl3115a2s_dummy_read(stmdev_ctx_t *ctx)
{
  mpl3115a2s_pressuredata_t raw;

  return mpl3115a2s_pressure_raw_get(ctx, &raw);
}

int32_t mpl3115a2s_mode_set(stmdev_ctx_t *ctx, uint8_t mode)
{
  int32_t ret;

  MPL3115A2S_CTRL_REG1_t reg;

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_CTRL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.sbyb = (mode ? 1U : 0U);

  return mpl3115a2s_write_reg(ctx, MPL3115A2S_CTRL_REG1, (uint8_t *)&reg, 1);
}

int32_t mpl3115a2s_enable_data_ready(stmdev_ctx_t *ctx)
{
  int32_t ret;

  MPL3115A2S_PT_DATA_CFG_t reg;

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_PT_DATA_CFG, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.tdefe = MPL3115A2S_SETB;
  reg.b.pdefe = MPL3115A2S_SETB;
  reg.b.drem  = MPL3115A2S_SETB;

  return mpl3115a2s_write_reg(ctx, MPL3115A2S_PT_DATA_CFG, (uint8_t *)&reg, 1);
}

int32_t mpl3115a2s_config_set(stmdev_ctx_t *ctx, uint8_t config)
{
  int32_t ret;

  MPL3115A2S_CTRL_REG1_t reg;

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_CTRL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.alt  = config ;

  mpl3115a2s_mode_set(ctx, STANDBY);
  ret = mpl3115a2s_write_reg(ctx, MPL3115A2S_CTRL_REG1, (uint8_t *)&reg, 1);
  mpl3115a2s_mode_set(ctx, ACTIVE);

  return ret;
}

int32_t mpl3115a2s_osr_set(stmdev_ctx_t *ctx, mpl3115a2s_osr_t osr)
{
  int32_t ret;

  MPL3115A2S_CTRL_REG1_t reg;

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_CTRL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.os = (uint8_t)osr;

  mpl3115a2s_mode_set(ctx, STANDBY);
  ret = mpl3115a2s_write_reg(ctx, MPL3115A2S_CTRL_REG1, (uint8_t *)&reg, 1);
  mpl3115a2s_mode_set(ctx, ACTIVE);

  return ret;
}

int32_t mpl3115a2s_osr_get(stmdev_ctx_t *ctx, mpl3115a2s_osr_t *osr)
{
  int32_t ret;

  MPL3115A2S_CTRL_REG1_t reg;

  if (osr == NULL)
  {
    return -1;
  }

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_CTRL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }

  switch (reg.b.os)
  {
    case 0:

      *osr = mpl3115a2s_OSR_1;
      break;

    case 1:

      *osr = mpl3115a2s_OSR_2;
      break;

    case 2:

      *osr = mpl3115a2s_OSR_4;
      break;

    case 3:

      *osr = mpl3115a2s_OSR_8;
      break;

    case 4:

      *osr = mpl3115a2s_OSR_16;
      break;

    case 5:

      *osr = mpl3115a2s_OSR_32;
      break;

    case 6:

      *osr = mpl3115a2s_OSR_64;
      break;

    case 7:

      *osr = mpl3115a2s_OSR_128;
      break;

    default:
      ret = -1;
      break;
  }

  return ret;
}

int32_t mpl3115a2s_auto_aquisition_set(stmdev_ctx_t *ctx, uint8_t st)
{
  int32_t ret;

  MPL3115A2S_CTRL_REG2_t reg;

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_CTRL_REG2, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.st = st;

  mpl3115a2s_mode_set(ctx, STANDBY);
  ret = mpl3115a2s_write_reg(ctx, MPL3115A2S_CTRL_REG2, (uint8_t *)&reg, 1);
  mpl3115a2s_mode_set(ctx, ACTIVE);

  return ret;
}

int32_t mpl3115a2s_ost_set(stmdev_ctx_t *ctx)
{
  int32_t ret;

  MPL3115A2S_CTRL_REG1_t reg;

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_CTRL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }

  reg.b.ost = MPL3115A2S_SETB;

  mpl3115a2s_mode_set(ctx, STANDBY);
  ret = mpl3115a2s_write_reg(ctx, MPL3115A2S_CTRL_REG1, (uint8_t *)&reg, 1);

  return ret;
}

int32_t mpl3115a2s_ost_get(stmdev_ctx_t *ctx, uint8_t *ost_get)
{
  int32_t ret;

  MPL3115A2S_CTRL_REG1_t reg;

  if (ost_get == NULL)
  {
    return -1;
  }

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_CTRL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }

  *ost_get = reg.b.ost;

  return ret;
}


int32_t mpl3115a2s_device_reset(stmdev_ctx_t *ctx)
{
  int32_t ret;

  MPL3115A2S_CTRL_REG1_t reg;

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_CTRL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.rst = MPL3115A2S_SETB;

  mpl3115a2s_mode_set(ctx, STANDBY);
  return mpl3115a2s_write_reg(ctx, MPL3115A2S_CTRL_REG1, (uint8_t *)&reg, 1);
}


int32_t mpl3115a2s_check_data_ready(stmdev_ctx_t *ctx, uint8_t *data_ready)
{
  if (data_ready == NULL)
  {
    return -1;
  }

  return mpl3115a2s_read_reg(ctx, MPL3115A2S_STATUS, data_ready, 1);
}


int32_t mpl3115a2s_drdy_int_enable(stmdev_ctx_t *ctx)
{
  int32_t ret;

  MPL3115A2S_CTRL_REG4_t reg;

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_CTRL_REG4, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.int_en_drdy = MPL3115A2S_SETB;

  mpl3115a2s_mode_set(ctx, STANDBY);
  ret = mpl3115a2s_write_reg(ctx, MPL3115A2S_CTRL_REG4, (uint8_t *)&reg, 1);
  mpl3115a2s_mode_set(ctx, ACTIVE);

  return ret;
}

int32_t mpl3115a2s_pressure_int_enable(stmdev_ctx_t *ctx, mpl3115a2s_int_type_t type)
{
  int32_t ret;

  MPL3115A2S_CTRL_REG4_t reg;

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_CTRL_REG4, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.w |= type;

  mpl3115a2s_mode_set(ctx, STANDBY);
  ret = mpl3115a2s_write_reg(ctx, MPL3115A2S_CTRL_REG4, (uint8_t *)&reg, 1);
  mpl3115a2s_mode_set(ctx, ACTIVE);

  return ret;
}

int32_t mpl3115a2s_pressure_target_set(stmdev_ctx_t *ctx, uint16_t target)
{
  int32_t ret;
  uint8_t data[2];

  data[0] = (uint8_t)((target >> 8) & 0xFF); /* MSB */
  data[1] = (uint8_t)(target & 0xFF); /* LSB */

  ret = mpl3115a2s_write_reg(ctx, MPL3115A2S_P_TGT_MSB, data, 2);
  return ret;
}

int32_t mpl3115a2s_pressure_window_set(stmdev_ctx_t *ctx, uint16_t window)
{
  int32_t ret;
  uint8_t data[2];

  data[0] = (uint8_t)((window >> 8) & 0xFF); /* MSB */
  data[1] = (uint8_t)(window & 0xFF); /* LSB */

  ret = mpl3115a2s_write_reg(ctx, MPL3115A2S_P_WND_MSB, data, 2);
  return ret;
}

int32_t mpl3115a2s_pin_int_route_set(stmdev_ctx_t *ctx, mpl3115a2s_intpin_config_t int_config)
{
  int32_t ret;

  MPL3115A2S_CTRL_REG3_t reg3;
  MPL3115A2S_CTRL_REG5_t reg5;

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_CTRL_REG3, (uint8_t *)&reg3, 1);
  ret += mpl3115a2s_read_reg(ctx, MPL3115A2S_CTRL_REG5, (uint8_t *)&reg5, 1);

  if (ret != 0)
  {
    return ret;
  }

  switch (int_config.int_pin)
  {
    case MPL3115A2S_INT1:

      reg3.b.ipol1 = int_config.int_pol;
      reg5.w |= (uint8_t)int_config.int_type; /* Interruption routed to INT1. */

      break;

    case MPL3115A2S_INT2:

      reg3.b.ipol2 = int_config.int_pol;
      reg5.w &= ~(uint8_t)int_config.int_type; /* Interruption routed to INT2 */

      break;

    default:
      ret = -1;
      break;
  }

  mpl3115a2s_mode_set(ctx, STANDBY);
  ret = mpl3115a2s_write_reg(ctx, MPL3115A2S_CTRL_REG5, (uint8_t *)&reg5, 1);
  ret += mpl3115a2s_write_reg(ctx, MPL3115A2S_CTRL_REG3, (uint8_t *)&reg3, 1);
  mpl3115a2s_mode_set(ctx, ACTIVE);

  return ret;
}

int32_t mpl3115a2s_pressure_raw_get(stmdev_ctx_t *ctx,
                                        mpl3115a2s_pressuredata_t *val)
{
  int32_t ret;

  uint8_t buff[MPL3115A2S_DATA_SIZE];

  if (val == NULL)
  {
    return -1;
  }

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_OUT_P_MSB, buff, MPL3115A2S_DATA_SIZE);
  if (ret != 0)
  {
    return ret;
  }

  val->pressure     = (uint32_t)((buff[0] << 16) | (buff[1] << 8) | (buff[2])) >> 4;
  val->temperature  = (int16_t)(buff[3] << 8) | buff[4];

  return ret;
}

int32_t mpl3115a2s_altitude_raw_get(stmdev_ctx_t *ctx,
                                        mpl3115a2s_altitudedata_t *val)
{
  int32_t ret;

  uint8_t buff[MPL3115A2S_DATA_SIZE];

  if (val == NULL)
  {
    return -1;
  }

  ret = mpl3115a2s_read_reg(ctx, MPL3115A2S_OUT_P_MSB, buff, MPL3115A2S_DATA_SIZE);
  if (ret != 0)
  {
    return ret;
  }

  val->altitude     = (uint32_t)((buff[0] << 16) | (buff[1] << 8) | buff[2]) >> 4;
  val->temperature  = (int16_t)(buff[3] << 8) | buff[4];

  return ret;
}

float mpl3115a2s_pressure_raw_to_pa(uint32_t pressure)
{
  uint32_t integer;
  uint8_t frac;


  integer = pressure / MPL3115A2S_PRESSURE_CONV_FACTOR;
  frac = pressure & 0x03;

  float fpressure = (float)integer +
      ((frac & 0x02) ? 0.5f   : 0.0f) +
      ((frac & 0x01) ? 0.25f  : 0.0f);

  return fpressure;
}

float mpl3115a2s_altitude_raw_to_meter(uint32_t altitude)
{
  int16_t integer;
  uint8_t frac;

  integer = (int16_t)(altitude / MPL3115A2S_ALTITUDE_CONV_FACTOR);
  frac = altitude & 0x0F;

  float faltitude = (float)integer +
      ((frac & 0x8) ? 0.5f   : 0.0f) +
      ((frac & 0x4) ? 0.25f   : 0.0f) +
      ((frac & 0x2) ? 0.125f   : 0.0f) +
      ((frac & 0x1) ? 0.0625f  : 0.0f);

  return faltitude;
}

int16_t mpl3115a2s_temp_raw_to_degc(int16_t temperature)
{
  return (int16_t )(temperature / MPL3115A2S_TEMPERATURE_CONV_FACTOR);
}
