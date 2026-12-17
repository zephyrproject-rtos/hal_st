/**
  ******************************************************************************
  * @file    nbp8fd4s_reg.h
  * @author  Sensors Software Solution Team
  * @brief   NBP8FD4S driver file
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

#include "nbp8fd4s_reg.h"

/**
  * @defgroup    NBP8FD4S
  * @brief       This file provides a set of functions needed to drive the
  *              nbp8fd4s battery pressure monitor sensor.
  * @{
  *
  */

/*******************************************************************************
 * Local functions
 *******************************************************************************/
static void vfnCreateReadCommand (uint16_t u16addr_val, uint8_t *pu8MSByte, uint8_t *pu8LSByte);
static void vfnCreateWriteCommand (uint16_t u16addr_val, uint8_t *pu8MSByte, uint8_t *pu8LSByte);
static int32_t i32DecodeReadResponse (uint8_t u8MSByte, uint8_t u8LSByte, uint8_t* u8Data);
static int32_t i32CheckWriteAddrResponse (uint8_t u8MSByte, uint8_t u8LSByte, uint16_t u16exp_addr);
static int32_t i32CheckWriteValueResponse (uint8_t u8MSByte, uint8_t u8LSByte, uint8_t u8exp_value);
static bool bSpiGetEvenParity (uint8_t u8Parity_byte);
static uint8_t u8SpiGetStatus (uint16_t u16spi_response);
static uint8_t u8SpiGetData (uint16_t u16spi_response);
static uint16_t u16SpiGetAddr (uint16_t u16spi_response);
static uint8_t u8CheckParity (uint16_t u16SpiResponse);


/*******************************************************************************
 * Code
 *******************************************************************************/

int32_t nbp8fd4s_read_reg(nbp8fd4s_ctx_t *ctx, uint16_t reg, uint8_t *data)
{
	uint8_t au8TxData[2];
	uint8_t au8RxData[2];
    int32_t ret;

    if (ctx == NULL || ctx->read_reg == NULL)
    {
        return -1;
    }
  
    /* Format command as READ command and add parity bits */
	vfnCreateReadCommand(reg, &au8TxData[0], &au8TxData[1]);

    ret = ctx->read_reg(ctx->handle, au8TxData, au8RxData, 2); // one transaction is 2 bytes
    ret |= ctx->read_reg(ctx->handle, au8TxData, au8RxData, 2); // repeat to get the response

    /* Extract 8-bit data read, check SPI status and parity bits */
    ret |= i32DecodeReadResponse(au8RxData[0], au8RxData[1], data);

    return ret;
}

int32_t nbp8fd4s_write_reg(nbp8fd4s_ctx_t *ctx, uint16_t reg,
                             uint8_t data, bool getWriteStatus)
{
	uint8_t au8TxData[2];
	uint8_t au8RxData[2];
	int32_t ret;

    if (ctx == NULL || ctx->write_reg == NULL)
    {
        return -1;
    }

	/* Send address to write */
	vfnCreateWriteCommand(reg, &au8TxData[0], &au8TxData[1]);
    ret = ctx->write_reg(ctx->handle, au8TxData, au8RxData, 2); // one transaction is 2 bytes

    /* Send value to write */
    vfnCreateWriteCommand((uint16_t)data, &au8TxData[0], &au8TxData[1]);
    ret |= ctx->write_reg(ctx->handle, au8TxData, au8RxData, 2); // one transaction is 2 bytes

    /* Check the response frame which contains address actually written and parity bits */
    ret |= i32CheckWriteAddrResponse(au8RxData[0], au8RxData[1], reg);

    /* If applicable, perform one more transfer to read back the write value response */
    if (true == getWriteStatus)
    {
    	/* Perform one more transfer (dummy read) to get response to last write transfer */
    	vfnCreateReadCommand(NBP8FD4S_PSP, &au8TxData[0], &au8TxData[1]);
    	ret |= ctx->read_reg(ctx->handle, au8TxData, au8RxData, 2); // one transaction is 2 bytes

    	/* Check the response frame which contains data actually written, SPI status and parity bits */
    	ret |= i32CheckWriteValueResponse(au8RxData[0], au8RxData[1], data);
    }

    return ret;
}

/******************************************************************************/
/* Functions for communication                                                */
/******************************************************************************/

int32_t nbp8fd4s_dummy_read(nbp8fd4s_ctx_t *ctx)
{
	uint8_t au8TxData[2];
	uint8_t au8RxData[2];
    int32_t ret = 0;

    if (ctx == NULL || ctx->read_reg == NULL)
    {
        return -1;
    }

    /* Send one SPI dummy command to clear SPI error on NBP side */
	vfnCreateReadCommand(NBP8FD4S_SPIOPS, &au8TxData[0], &au8TxData[1]);
    ret = ctx->read_reg(ctx->handle, au8TxData, au8RxData, 2); // one transaction is 2 bytes

    return ret;
}

int32_t nbp8fd4s_check_communication_ready(nbp8fd4s_ctx_t *ctx)
{
	uint8_t u8Spiops = 0;
	int32_t ret;

	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_SPIOPS, &u8Spiops);

	if (NBP8FD4S_SPIOPS_COMM_RDY != (NBP8FD4S_SPIOPS_COMM_RDY & u8Spiops))
		ret = -1;

	return ret;
}

int32_t nbp8fd4s_release_communication(nbp8fd4s_ctx_t *ctx)
{
	uint8_t u8val = 0; // clear SPIOPS

	/* Write 0x00 to SPIOPS and do NOT get status to last write command as the additional transaction may trigger a new request */
	return nbp8fd4s_write_reg(ctx, NBP8FD4S_SPIOPS, u8val, false);
}

/******************************************************************************/
/* Functions to read traceability                                             */
/******************************************************************************/

int32_t nbp8fd4s_firmware_info_get(nbp8fd4s_ctx_t *ctx, uint8_t *fw_version, uint8_t *fw_derivative)
{
	int32_t ret;

	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_FW_VERSION, fw_version);
	ret |= nbp8fd4s_read_reg(ctx, NBP8FD4S_FW_DERIVATIVE, fw_derivative);

	return ret;
}

int32_t nbp8fd4s_unique_id_get(nbp8fd4s_ctx_t *ctx, uint32_t *unique_id)
{
	int32_t ret;
	uint8_t u8val;
	uint32_t u32Id = 0;

	/* Write value 7 to SPIOPS in order to access the unique ID */
	ret = nbp8fd4s_write_reg(ctx, NBP8FD4S_SPIOPS, 7, true);

	/* Read the four bytes of the unique ID */
	ret |= nbp8fd4s_read_reg(ctx, NBP8FD4S_UNIQUE_ID_B1, &u8val);
	u32Id = (u8val << 24) & 0xFF000000;
	ret |= nbp8fd4s_read_reg(ctx, NBP8FD4S_UNIQUE_ID_B2, &u8val);
	u32Id |= (u8val << 16) & 0xFFFF0000;
	ret |= nbp8fd4s_read_reg(ctx, NBP8FD4S_UNIQUE_ID_B3, &u8val);
	u32Id |= (u8val << 8) & 0xFFFFFF00;
	ret |= nbp8fd4s_read_reg(ctx, NBP8FD4S_UNIQUE_ID_B4, &u8val);
	u32Id |= u8val;

	*unique_id = u32Id;

	return ret;
}

/******************************************************************************/
/* Functions for sensor data                                                  */
/******************************************************************************/

int32_t nbp8fd4s_temperature_raw_get(nbp8fd4s_ctx_t *ctx, uint8_t *val)
{
    return nbp8fd4s_read_reg(ctx, NBP8FD4S_TCODE, val);
}

int32_t nbp8fd4s_voltage_raw_get(nbp8fd4s_ctx_t *ctx, uint8_t *val)
{
    return nbp8fd4s_read_reg(ctx, NBP8FD4S_VCODE, val);
}

int32_t nbp8fd4s_pressure_raw_get(nbp8fd4s_ctx_t *ctx, uint16_t *val)
{
	uint8_t u8Indfifo;
	uint8_t p_msb;
	uint8_t p_lsb;

	int32_t ret;

	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_INDFIFO, &u8Indfifo);

	if (NBP8FD4S_INDFIFO_RESET_VALUE == u8Indfifo)
	{
		/* No pressure value in FIFO yet */
		*val = 0;
	}
	else
	{
		ret |= nbp8fd4s_read_reg(ctx, (uint16_t)u8Indfifo, &p_lsb);
		ret |= nbp8fd4s_read_reg(ctx, (uint16_t)(u8Indfifo - 1), &p_msb);

		*val = 256*p_msb + p_lsb;
	}

  return ret;
}

int32_t nbp8fd4s_temperature_get(nbp8fd4s_ctx_t *ctx, float *val)
{
	uint8_t raw;
	int32_t ret;

	ret = nbp8fd4s_temperature_raw_get(ctx, &raw);

	if (raw != 0) /* If data is available, convert into degree celsius */

		*val = (float)(raw*NBP8FD4S_TEMPERATURE_SENSITIVITY + NBP8FD4S_TEMPERATURE_OFFSET);
	else
		*val = 0;

	return ret;
}

int32_t nbp8fd4s_voltage_get(nbp8fd4s_ctx_t *ctx, float *val)
{
	uint8_t raw;
	int32_t ret;

	ret = nbp8fd4s_voltage_raw_get(ctx, &raw);

	if (raw != 0) /* If data is available, convert into volt */
		*val = (float)(raw*NBP8FD4S_VOLTAGE_SENSITIVITY + NBP8FD4S_VOLTAGE_OFFSET);
	else
		*val = 0;

	return ret;
}

int32_t nbp8fd4s_pressure_get(nbp8fd4s_ctx_t *ctx, float *val)
{
	uint16_t raw;
	int32_t ret;

	ret = nbp8fd4s_pressure_raw_get(ctx, &raw);

	if (raw != 0) /* If data is available, convert into kPa */
		*val = (float)(raw*NBP8FD4S_PRESSURE_SENSITIVITY + NBP8FD4S_PRESSURE_OFFSET);
	else
		*val = 0;

	return ret;
}


/******************************************************************************/
/* Functions to trigger commands                                              */
/******************************************************************************/

int32_t nbp8fd4s_clear_INTF_flag(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_cmd_t cmd;
	int32_t ret;

	/* Read content of CMD register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_CMD, &cmd.w);

	cmd.b.ackintf = 1;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_CMD, cmd.w, true);

	return ret;
}

int32_t nbp8fd4s_reset_registers(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_cmd_t cmd;
	int32_t ret;

	/* Read content of CMD register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_CMD, &cmd.w);

	cmd.b.reset = 1;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_CMD, cmd.w, true);

	return ret;
}

int32_t nbp8fd4s_trig_ADC_self_test(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_cmd_t cmd;
	int32_t ret;

	/* Read content of CMD register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_CMD, &cmd.w);

	cmd.b.adcst = 1;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_CMD, cmd.w, true);

	return ret;
}

int32_t nbp8fd4s_trig_Pcell_self_test(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_cmd_t cmd;
	int32_t ret;

	/* Read content of CMD register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_CMD, &cmd.w);

	cmd.b.pst = 1;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_CMD, cmd.w, true);

	return ret;
}

int32_t nbp8fd4s_trig_firmware_verification(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_cmd_t cmd;
	int32_t ret;

	/* Read content of CMD register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_CMD, &cmd.w);

	cmd.b.fv = 1;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_CMD, cmd.w, true);

	return ret;
}

int32_t nbp8fd4s_clear_fifo(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_cmd_t cmd;
	int32_t ret;

	/* Read content of CMD register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_CMD, &cmd.w);

	cmd.b.clrfifo = 1;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_CMD, cmd.w, true);

	return ret;
}

/******************************************************************************/
/* Functions for algorithms                                                   */
/******************************************************************************/

int32_t nbp8fd4s_algo_fix_threshold_enable(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_pccfg_t pccfg;
	int32_t ret;

	/* Read content of PCCFG register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_PCCFG, &pccfg.w);

	pccfg.b.ften = 1;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_PCCFG, pccfg.w, true);

	return ret;
}

int32_t nbp8fd4s_algo_fix_threshold_disable(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_pccfg_t pccfg;
	int32_t ret;

	/* Read content of PCCFG register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_PCCFG, &pccfg.w);

	pccfg.b.ften = 0;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_PCCFG, pccfg.w, true);

	return ret;
}

int32_t nbp8fd4s_algo_rel_threshold_enable(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_pccfg_t pccfg;
	int32_t ret;

	/* Read content of PCCFG register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_PCCFG, &pccfg.w);

	pccfg.b.rten = 1;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_PCCFG, pccfg.w, true);

	return ret;
}

int32_t nbp8fd4s_algo_rel_threshold_disable(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_pccfg_t pccfg;
	int32_t ret;

	/* Read content of PCCFG register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_PCCFG, &pccfg.w);

	pccfg.b.rten = 0;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_PCCFG, pccfg.w, true);

	return ret;
}

int32_t nbp8fd4s_algo_slope_threshold_enable(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_pccfg_t pccfg;
	int32_t ret;

	/* Read content of PCCFG register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_PCCFG, &pccfg.w);

	pccfg.b.sten = 1;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_PCCFG, pccfg.w, true);

	return ret;
}

int32_t nbp8fd4s_algo_slope_threshold_disable(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_pccfg_t pccfg;
	int32_t ret;

	/* Read content of PCCFG register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_PCCFG, &pccfg.w);

	pccfg.b.sten = 0;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_PCCFG, pccfg.w, true);

	return ret;
}

int32_t nbp8fd4s_fixed_threshold_set(nbp8fd4s_ctx_t *ctx, uint16_t u16Threshold)
{
	int32_t ret;

	ret = nbp8fd4s_write_reg(ctx, NBP8FD4S_PCFIXTH, (uint8_t)(u16Threshold>>8), true);
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_PCFIXTL, (uint8_t)(u16Threshold), true);

	return ret;
}

int32_t nbp8fd4s_relative_threshold_set(nbp8fd4s_ctx_t *ctx, uint16_t u16Threshold)
{
	int32_t ret;

	ret = nbp8fd4s_write_reg(ctx, NBP8FD4S_PCRELTH, (uint8_t)(u16Threshold>>8), true);
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_PCRELTL, (uint8_t)(u16Threshold), true);

	return ret;
}

int32_t nbp8fd4s_slope_threshold_set(nbp8fd4s_ctx_t *ctx, uint16_t u16Threshold)
{
	int32_t ret;

	ret = nbp8fd4s_write_reg(ctx, NBP8FD4S_PCSLOPETH, (uint8_t)(u16Threshold>>8), true);
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_PCSLOPETL, (uint8_t)(u16Threshold), true);

	return ret;
}

/******************************************************************************/
/* Functions for interrupt configuration                                      */
/******************************************************************************/

int32_t nbp8fd4s_data_ready_int_enable(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_inttrig_t inttrig;
	int32_t ret;

	/* Read content of INTTRIG register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_INTTRIG, &inttrig.w);

	inttrig.b.sensrdy = 1;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_INTTRIG, inttrig.w, true);

	return ret;
}

int32_t nbp8fd4s_data_ready_int_disable(nbp8fd4s_ctx_t *ctx)
{
	nbp8fd4s_inttrig_t inttrig;
	int32_t ret;

	/* Read content of INTTRIG register first in order to not overwrite it, in case
	 * several consecutive writes are made to it in the application */
	ret = nbp8fd4s_read_reg(ctx, NBP8FD4S_INTTRIG, &inttrig.w);

	inttrig.b.sensrdy = 0;
	ret |= nbp8fd4s_write_reg(ctx, NBP8FD4S_INTTRIG, inttrig.w, true);

	return ret;
}

/******************************************************************************/
/* SPI functions                                                              */
/******************************************************************************/

static void vfnCreateReadCommand (uint16_t u16addr_val, uint8_t *pu8MSByte, uint8_t *pu8LSByte)
{
	/*
	 * 16 bits format
	 * OP Command for Write ---> 1 / for Read ---> 0
	 * OP | A12 A11 A10 A9 A8 A7 A6 A5 A4 A3 A2 A1 A0 | P1 P0
	 * x    Address    Address   Address  Address       Parity
	 * P1 -> Parity for OP A12 A11 A10 A9 A8 A7
	 * P2 -> Parity for A6  A5  A4  A3 A2 A1 A0
	 */

	uint8_t parityByteMSB=0, parityByteLSB=0;
	bool P0=0, P1=0;
	uint8_t parityDuo=0;
	uint16_t CommandtoTPMS=0;

	parityByteMSB = (uint8_t)(u16addr_val / 128);
	parityByteLSB = (uint8_t)(u16addr_val % 128);

	P1 = bSpiGetEvenParity(parityByteMSB);
	P0 = bSpiGetEvenParity(parityByteLSB);

	//combining P1 and P0
	parityDuo = 2*P1 + P0;

	CommandtoTPMS= (uint16_t)(u16addr_val<<2) + parityDuo;

	*pu8MSByte = (CommandtoTPMS >> 8) & 0xFF;
	*pu8LSByte = CommandtoTPMS & 0xFF;

	return;
}

static void vfnCreateWriteCommand (uint16_t u16addr_val, uint8_t *pu8MSByte, uint8_t *pu8LSByte)
{
	/*
	 * 16 bits format
	 * OP Command for Write ---> 1 / for Read ---> 0
	 * OP | A12 A11 A10 A9 A8 A7 A6 A5 A4 A3 A2 A1 A0 | P1 P0
	 * x    Address    Address   Address  Address       Parity
	 * P1 -> Parity for OP A12 A11 A10 A9 A8 A7
	 * P2 -> Parity for A6  A5  A4  A3 A2 A1 A0
	 */

	uint8_t parityByteMSB=0, parityByteLSB=0;
	bool P0=0, P1=0;
	uint8_t parityDuo=0;
	uint16_t CommandtoTPMS=0;

	u16addr_val += (1<<13);

	parityByteMSB = (uint8_t)(u16addr_val / 128);
	parityByteLSB = (uint8_t)(u16addr_val % 128);

	P1 = bSpiGetEvenParity(parityByteMSB);
	P0 = bSpiGetEvenParity(parityByteLSB);

	//combining P1 and P0
	parityDuo = 2*P1 + P0;

	CommandtoTPMS= (uint16_t)(u16addr_val<<2) + parityDuo;

	*pu8MSByte = (CommandtoTPMS >> 8) & 0xFF;
	*pu8LSByte = CommandtoTPMS & 0xFF;

	return;
}

static int32_t i32DecodeReadResponse (uint8_t u8MSByte, uint8_t u8LSByte, uint8_t* u8Data)
{
	uint16_t u16spi_response = 0;
	int32_t ret;

	u16spi_response = (uint16_t)(u8MSByte);
	u16spi_response <<= 8;
	u16spi_response &= 0xFF00;

	u16spi_response |= (uint16_t)(u8LSByte);

	*u8Data = u8SpiGetData(u16spi_response);

	if ((0 == u8SpiGetStatus(u16spi_response)) && (0 == u8CheckParity(u16spi_response)))
		ret = 0;
	else
		ret = -1;

	return ret;
}

static int32_t i32CheckWriteAddrResponse (uint8_t u8MSByte, uint8_t u8LSByte, uint16_t u16exp_addr)
{
	uint16_t u16spi_response = 0;
	uint16_t u16addr;
	int32_t ret;

	u16spi_response = (uint16_t)(u8MSByte);
	u16spi_response <<= 8;
	u16spi_response &= 0xFF00;

	u16spi_response |= (uint16_t)(u8LSByte);

	u16addr = u16SpiGetAddr(u16spi_response);

	if ((u16addr == u16exp_addr) && (0 == u8CheckParity(u16spi_response)))
		ret = 0;
	else
		ret = -1;

	return ret;
}

static int32_t i32CheckWriteValueResponse (uint8_t u8MSByte, uint8_t u8LSByte, uint8_t u8exp_value)
{
	uint16_t u16spi_response = 0;
	uint8_t u8value;
	int32_t ret;

	u16spi_response = (uint16_t)(u8MSByte);
	u16spi_response <<= 8;
	u16spi_response &= 0xFF00;

	u16spi_response |= (uint16_t)(u8LSByte);

	u8value = u8SpiGetData(u16spi_response);

	if ((u8value == u8exp_value) && (0 == u8CheckParity(u16spi_response)) && (0 == u8SpiGetStatus(u16spi_response)))
		ret = 0;
	else
		ret = -1;

	return ret;
}

static bool bSpiGetEvenParity (uint8_t u8Parity_byte)
{
	uint8_t i = 0;
	uint8_t count = 0;

	for (i=0; i< 7 ; i++)
	{
		if (u8Parity_byte%2 == 1) count++; //increment count
		u8Parity_byte /= 2;
	}

	return (count%2 != 0);
}

static uint8_t u8SpiGetStatus (uint16_t u16spi_response)
{
	return (u16spi_response>>10)& 0x1F;
}

static uint8_t u8SpiGetData (uint16_t u16spi_response)
{
	return (u16spi_response>>2)& 0xFF;
}

static uint16_t u16SpiGetAddr (uint16_t u16spi_response)
{
	return (u16spi_response>>2)& 0x1FFF;
}

static uint8_t u8CheckParity (uint16_t u16SpiResponse)
{
	uint16_t parityByteMSB, parityByteLSB;
	bool P0_calc, P1_calc, P0_rx, P1_rx;
	uint8_t u8Error;

	P1_rx = (u16SpiResponse & 0x02) >> 1;
	P0_rx = u16SpiResponse & 0x01;

	parityByteMSB = (uint8_t)(u16SpiResponse >> 9) & 0x7F; // P1 calculated for the contents of b15:9
	parityByteLSB = (uint8_t)(u16SpiResponse >> 2) & 0x7F; // P0 calculated for the contents of b8:2

	P1_calc = bSpiGetEvenParity(parityByteMSB);
	P0_calc = bSpiGetEvenParity(parityByteLSB);

	if ((P1_calc == P1_rx) && (P0_calc == P0_rx))
		u8Error = 0;
	else
		u8Error = 1;

	return u8Error;
}


/**
  * @}
  *
  */

/******************************************************************************/
/* END OF FILE                                                                */
/******************************************************************************/


