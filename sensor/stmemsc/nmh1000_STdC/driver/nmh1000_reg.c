/**
  ******************************************************************************
  * @file    nmh1000_reg.c
  * @author  Sensors Software Solution Team
  * @brief   NMH1000 driver file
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

#include "nmh1000_reg.h"


int32_t nmh1000_read_reg(stmdev_ctx_t *ctx, uint8_t reg,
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


int32_t nmh1000_write_reg(stmdev_ctx_t *ctx, uint8_t reg,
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

int32_t nmh1000_device_id_get(stmdev_ctx_t *ctx, uint8_t *id)
{
  if (id == NULL)
  {
    return -1;
  }

  return nmh1000_read_reg(ctx, NMH1000_WHO_AM_I, id, 1);
}


int32_t nmh1000_reset(stmdev_ctx_t *ctx)
{
  int32_t ret;
  nmh1000_control_reg1_t reg;

  ret = nmh1000_read_reg(ctx, NMH1000_CONTROL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }

  reg.b.rst = 1U;
  ret = nmh1000_write_reg(ctx, NMH1000_CONTROL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }

  if (ctx != NULL && ctx->mdelay != NULL)
  {
    ctx->mdelay(10U);
  }

  return ret;
}

int32_t nmh1000_auto_mode_set(stmdev_ctx_t *ctx, uint8_t mode)
{
  int32_t ret;
  nmh1000_control_reg1_t reg;

  ret = nmh1000_read_reg(ctx, NMH1000_CONTROL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.auto_mode = mode;

  return nmh1000_write_reg(ctx, NMH1000_CONTROL_REG1, (uint8_t *)&reg, 1);
}


int32_t nmh1000_one_shot_trigger(stmdev_ctx_t *ctx)
{
  int32_t ret;
  nmh1000_control_reg1_t reg;

  ret = nmh1000_read_reg(ctx, NMH1000_CONTROL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.one_shot = ONE_SHOT_TRIGGER;

  return nmh1000_write_reg(ctx, NMH1000_CONTROL_REG1, (uint8_t *)&reg, 1);
}


int32_t nmh1000_standlone_force(stmdev_ctx_t *ctx)
{
  int32_t ret;
  nmh1000_control_reg1_t reg;

  ret = nmh1000_read_reg(ctx, NMH1000_CONTROL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.i2c_dis = NMH_SETB;

  return nmh1000_write_reg(ctx, NMH1000_CONTROL_REG1, (uint8_t *)&reg, 1);
}

int32_t nmh1000_magnetic_field_get(stmdev_ctx_t *ctx, nmh1000_mag_t *val)
{
  int32_t ret;
  nmh1000_mag_data_t mag_reg;

  if (val == NULL)
  {
    return -1;
  }

  ret = nmh1000_read_reg(ctx, NMH1000_MAG_DATA, (uint8_t *)&mag_reg, 1);
  if (ret != 0)
  {
    return ret;
  }

  if (mag_reg.b.mag_data <= 0x3)
    val->mag_data = 0; //ignore lowest mag. field (noise)
  else
    val->mag_data = mag_reg.b.mag_data;

  return ret;
}

int32_t nmh1000_user_odr_set(stmdev_ctx_t *ctx, nmh1000_user_odr_val_t val)
{
  int32_t ret;
  nmh1000_user_odr_t reg;

  ret = nmh1000_read_reg(ctx, NMH1000_ODR, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.user_odr = (uint8_t)val;

  return nmh1000_write_reg(ctx, NMH1000_ODR, (uint8_t *)&reg, 1);
}

int32_t nmh1000_user_odr_get(stmdev_ctx_t *ctx, nmh1000_user_odr_val_t *val)
{
  int32_t ret;

  nmh1000_user_odr_t reg;

  if (val == NULL)
  {
    return -1;
  }

  ret = nmh1000_read_reg(ctx, NMH1000_ODR, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }

  switch (reg.b.user_odr)
  {
    case NMH1000_USER_ODR_LSP:

      *val = NMH1000_USER_ODR_LSP;
      break;

    case NMH1000_USER_ODR_5X_LSP:

      *val = NMH1000_USER_ODR_5X_LSP;
      break;

    case NMH1000_USER_ODR_MSP:

      *val = NMH1000_USER_ODR_MSP;
      break;

    case NMH1000_USER_ODR_5x_MSP:

      *val = NMH1000_USER_ODR_5x_MSP;
      break;

    case NMH1000_USER_ODR_HSP:

      *val = NMH1000_USER_ODR_HSP;
      break;

    case NMH1000_USER_ODR_5X_HSP:

      *val = NMH1000_USER_ODR_5X_HSP;
      break;

    case NMH1000_USER_ODR_10X_HSP:

      *val = NMH1000_USER_ODR_10X_HSP;
      break;

    case NMH1000_USER_ODR_CONFIG_ERR:

      *val = NMH1000_USER_ODR_CONFIG_ERR;
      break;

    default:
      *val = NMH1000_USER_ODR_LSP;
      ret = -1;
      break;
  }

  return ret;
}

int32_t nmh1000_high_thresh_set(stmdev_ctx_t *ctx, uint8_t usr_thresh)
{
  uint8_t high_threshold;
  nmh1000_user_high_thresh_t high = { .w = 0 };

  if (usr_thresh > NMH1000_THRESH_LIMIT)
  {
    high_threshold = NMH1000_THRESH_LIMIT;
  }
  else
  {
    high_threshold = usr_thresh;
  }

  high.b.user_high_thresh = (uint8_t)((high_threshold / NMH1000_SENS_G_LSB)) * 2; //assign assert threshold
  return nmh1000_write_reg(ctx, NMH1000_USER_HIGH_THRESH, (uint8_t *)&high, 1);
}


int32_t nmh1000_high_thresh_get(stmdev_ctx_t *ctx, nmh1000_user_high_thresh_t *val)
{
  int32_t ret;
  nmh1000_user_high_thresh_t high = { .w = 0 };

  if (val == NULL)
  {
    return -1;
  }

  ret = nmh1000_read_reg(ctx, NMH1000_USER_HIGH_THRESH, (uint8_t *)&high, 1);
  if (ret != 0)
  {
    return ret;
  }

  val->w = high.w;
  return ret;
}

int32_t nmh1000_low_thresh_set(stmdev_ctx_t *ctx, uint8_t usr_thresh)
{
  int32_t ret;
  uint8_t low_threshold;
  nmh1000_user_low_thresh_t low = { .w = 0 };

  if (usr_thresh > NMH1000_THRESH_LIMIT)
  {
    low_threshold = NMH1000_THRESH_LIMIT;
  }
  else
  {
    low_threshold = usr_thresh;
  }

  low.b.user_low_thresh = (uint8_t)((low_threshold / NMH1000_SENS_G_LSB)) * 2; //assign assert threshold
  ret = nmh1000_write_reg(ctx, NMH1000_USER_LOW_THRESH, (uint8_t *)&low, 1);

  return ret;
}


int32_t nmh1000_low_thresh_get(stmdev_ctx_t *ctx, nmh1000_user_low_thresh_t *val)
{
  int32_t ret;
  nmh1000_user_low_thresh_t low = { .w = 0 };

  if (val == NULL)
  {
    return -1;
  }

  ret = nmh1000_read_reg(ctx, NMH1000_USER_LOW_THRESH, (uint8_t *)&low, 1);
  if (ret != 0)
  {
    return ret;
  }

  val->w = low.w;
  return ret;
}

int32_t nmh1000_polarity_set(stmdev_ctx_t *ctx, uint8_t val)
{
  int32_t ret;
  nmh1000_control_reg1_t reg;

  ret = nmh1000_read_reg(ctx, NMH1000_CONTROL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.v_pol = val;
  ret = nmh1000_write_reg(ctx, NMH1000_CONTROL_REG1, (uint8_t *)&reg, 1);

  return ret;
}


int32_t nmh1000_polarity_get(stmdev_ctx_t *ctx, uint8_t *val)
{
  int32_t ret;
  nmh1000_control_reg1_t reg;

  if (val == NULL)
  {
    return -1;
  }

  ret = nmh1000_read_reg(ctx, NMH1000_CONTROL_REG1, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }

  *val = reg.b.v_pol;

  return ret;
}

int32_t nmh1000_status_mdr_clear(stmdev_ctx_t *ctx)
{
  int32_t ret;
  nmh1000_status_t reg;

  ret = nmh1000_read_reg(ctx, NMH1000_STATUS, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.mdr = NMH_RSTB;
  ret = nmh1000_write_reg(ctx, NMH1000_STATUS, (uint8_t *)&reg, 1);

  return ret;
}


int32_t nmh1000_status_mdo_clear(stmdev_ctx_t *ctx)
{
  int32_t ret;
  nmh1000_status_t reg;

  ret = nmh1000_read_reg(ctx, NMH1000_STATUS, (uint8_t *)&reg, 1);
  if (ret != 0)
  {
    return ret;
  }
  reg.b.mdo = NMH_RSTB;
  return nmh1000_write_reg(ctx, NMH1000_STATUS, (uint8_t *)&reg, 1);
}


int32_t nmh1000_status_get(stmdev_ctx_t *ctx, nmh1000_status_t *status)
{
  int32_t ret;
  nmh1000_status_t reg;

  if (status == NULL)
  {
    return -1;
  }

  ret = nmh1000_read_reg(ctx, NMH1000_STATUS, (uint8_t *)&reg, 1);

  *status = reg;

  return ret;
}

float nmh1000_convert_to_G(uint8_t lsb)
{
  return (float)(lsb * NMH1000_SENS_G_LSB);
}

