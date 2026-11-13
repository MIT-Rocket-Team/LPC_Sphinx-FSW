#include "rfm95w.h"
#include "cmsis_os2.h"                  // ::CMSIS:RTOS2
#include "spi_bus.h"


char MODEM_CONFIG_TABLE[5][3] =
{
	//  1d,     1e,      26
    { 0x72,   0x74,    0x00}, // Bw125Cr45Sf128 (the chip default)
    { 0x92,   0x74,    0x00}, // Bw500Cr45Sf128
    { 0x48,   0x94,    0x00}, // Bw31_25Cr48Sf512
    { 0x78,   0xc4,    0x00}, // Bw125Cr48Sf4096 (stronger error correction, slower, more)
	{ 0x73,   0x74,    0x00}, // IH_Bw125Cr45Sf128 (the chip default + Implicit header)
};

void RF95_RadioConfigure(RF95_Radio *radio)
{
	HAL_GPIO_WritePin(radio->cs_port, radio->cs_pin, GPIO_PIN_SET);
}

HAL_StatusTypeDef RF95_write(RF95_Radio *radio, char reg, char wValue)
{
	char buff[2]={0};
	HAL_StatusTypeDef err;
	
	buff[0] = RF_WRITE | reg;
	buff[1] = wValue;

	if (!spi_bus_lock())
		return HAL_TIMEOUT;
	HAL_GPIO_WritePin(radio->cs_port, radio->cs_pin, GPIO_PIN_RESET);
	err = HAL_SPI_Transmit(radio->spi, (uint8_t*)&buff, 2, 100);
	HAL_GPIO_WritePin(radio->cs_port, radio->cs_pin, GPIO_PIN_SET);
	spi_bus_unlock();
	
	return err;
}


HAL_StatusTypeDef RF95_write_burst(RF95_Radio *radio, char reg, const uint8_t* data, int length)
{
	uint8_t cmd = RF_WRITE | reg;
	HAL_StatusTypeDef err;
	
	if (!spi_bus_lock())
		return HAL_TIMEOUT;
	HAL_GPIO_WritePin(radio->cs_port, radio->cs_pin, GPIO_PIN_RESET);
	err = HAL_SPI_Transmit(radio->spi, (uint8_t*)&cmd, 1, 100);
	if (err == HAL_OK)
		err = HAL_SPI_Transmit(radio->spi, (uint8_t*)data, length, 100);
	HAL_GPIO_WritePin(radio->cs_port, radio->cs_pin, GPIO_PIN_SET);
	spi_bus_unlock();
	
	return err;
}

void RF95_Delay(uint32_t time){
#ifdef FREERTOS_ENABLED
	osDelay(time);
#else
	HAL_Delay(time);
#endif
}

char RF95_read(RF95_Radio *radio, char reg)
{
	char buff = RF_READ & reg;

	// On a bus timeout this reads as 0 (no IRQ flags set, nothing received)
	if (!spi_bus_lock())
		return 0;
	HAL_GPIO_WritePin(radio->cs_port, radio->cs_pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(radio->spi, (uint8_t*)&buff, 1, 100);
	HAL_SPI_Receive(radio->spi, (uint8_t*)&buff, 1, 100);
	HAL_GPIO_WritePin(radio->cs_port, radio->cs_pin, GPIO_PIN_SET);
	spi_bus_unlock();
	
	return buff;
}


HAL_StatusTypeDef RF95_read_burst(RF95_Radio *radio, char reg, char* buffer, int length)
{
	buffer[0] = RF_READ & reg;
	HAL_StatusTypeDef err;
	
	if (!spi_bus_lock())
		return HAL_TIMEOUT;
	HAL_GPIO_WritePin(radio->cs_port, radio->cs_pin, GPIO_PIN_RESET);
	err = HAL_SPI_Transmit(radio->spi, (uint8_t*)buffer, 1, 100);
	if (err == HAL_OK)
		err = HAL_SPI_Receive(radio->spi, (uint8_t*)buffer, length, 100);
	HAL_GPIO_WritePin(radio->cs_port, radio->cs_pin, GPIO_PIN_SET);
	spi_bus_unlock();
	
	return err;
}

uint8_t rfm95w_read_temp(RF95_Radio *radio)
{
	//Turn on shared FSK with LoRa mode
	RF95_write(radio, RH_RF95_REG_01_OP_MODE, (RH_RF95_REG_01_OP_MODE | 1<<6));
	// Read the temperature register (0x3C) and convert to degrees Celsius
	uint8_t temp_reg = RF95_read(radio, 0x3C);
	// 2's complement conversion
	uint8_t temperature = temp_reg & 0x7F;
	if (temp_reg & 0x80) {
		temperature *= -1;
	}
	//Turn off shared mode back to just LoRa
	RF95_write(radio, RH_RF95_REG_01_OP_MODE, (RH_RF95_REG_01_OP_MODE & (~(1<<6))));
	return temperature;
}


void RF95_Reset(RF95_Radio *radio)
{
	HAL_GPIO_WritePin(radio->reset_port, radio->reset_pin, GPIO_PIN_RESET);
	RF95_Delay(20);
	HAL_GPIO_WritePin(radio->reset_port, radio->reset_pin, GPIO_PIN_SET);
	RF95_Delay(20);
}

bool RF95_Init(RF95_Radio *radio)
{
	uint8_t rbuff;

	if (radio == NULL || radio->spi == NULL || radio->cs_port == NULL ||
		radio->cs_pin == 0 || radio->reset_port == NULL || radio->reset_pin == 0 ||
		(radio->frequency != RF95_FREQUENCY_868_MHZ &&
		 radio->frequency != RF95_FREQUENCY_924_MHZ))
		return false;

	RF95_Reset(radio);

	// Set sleep mode, so we can also set LORA mode:
	RF95_sleep(radio);
	
    RF95_write(radio, RH_RF95_REG_01_OP_MODE, RH_RF95_LONG_RANGE_MODE);
    RF95_Delay(100); // Wait for sleep mode to take over from say, CAD

    // Check we are in sleep mode, with LORA set
		rbuff = RF95_read(radio, RH_RF95_REG_01_OP_MODE);
    if (rbuff != (RH_RF95_LONG_RANGE_MODE))
    {
        return false; // No device present?
    }

    // Set up FIFO
    // We configure so that we can use the entire 256 byte FIFO for either receive
    // or transmit, but not both at the same time
	RF95_write(radio, RH_RF95_REG_0E_FIFO_TX_BASE_ADDR, 0);
	RF95_write(radio, RH_RF95_REG_0F_FIFO_RX_BASE_ADDR, 0);

    // Packet format is preamble + explicit-header + payload + crc
    // Explicit Header Mode
    // payload is TO + FROM + ID + FLAGS + message data
    // RX mode is implmented with RXCONTINUOUS
    // max message data length is 255 - 4 = 251 octets

	RF95_setModeIdle(radio);

    // Set up default configuration
    // No Sync Words in LORA mode.
	RF95_setModemConfig(radio, Bw125Cr45Sf128); // Radio default
    RF95_setPreambleLength(radio, 8); // Default is 8
    // An innocuous ISM frequency, same as RF22's
	RF95_setFrequency(radio, (float)radio->frequency);
    // Lowish power
	RF95_setTxPower(radio, 50, false);

    return true;
}


bool RF95_setModemConfig(RF95_Radio *radio, ModemConfigChoice index)
{
	RF95_write(radio, RH_RF95_REG_1D_MODEM_CONFIG1, MODEM_CONFIG_TABLE[index][0]);
	RF95_write(radio, RH_RF95_REG_1E_MODEM_CONFIG2, MODEM_CONFIG_TABLE[index][1]);
	RF95_write(radio, RH_RF95_REG_26_MODEM_CONFIG3, MODEM_CONFIG_TABLE[index][2]);

    return true;
}


void RF95_setPreambleLength(RF95_Radio *radio, uint16_t bytes)
{
	RF95_write(radio, RH_RF95_REG_20_PREAMBLE_MSB, bytes >> 8);
	RF95_write(radio, RH_RF95_REG_21_PREAMBLE_LSB, bytes & 0xff);
}


bool RF95_setFrequency(RF95_Radio *radio, float centre)
{
    // Frf = FRF / FSTEP
	uint64_t frf = (uint64_t)((centre * 1000000.0f) / RH_RF95_FSTEP); // division of the carrier frequency into discrete steps
	RF95_write(radio, RH_RF95_REG_06_FRF_MSB, (frf >> 16) & 0xff); 
	RF95_write(radio, RH_RF95_REG_07_FRF_MID, (frf >> 8) & 0xff);
	RF95_write(radio, RH_RF95_REG_08_FRF_LSB, frf & 0xff);

    return true;
}


void RF95_setTxPower(RF95_Radio *radio, int8_t power, bool useRFO)
{
    // Sigh, different behaviours depending on whther the module use PA_BOOST or the RFO pin
    // for the transmitter output
    if (useRFO)
    {
        if (power > 14)power = 14;
        if (power < -1)power = -1;
		RF95_write(radio, RH_RF95_REG_09_PA_CONFIG, RH_RF95_MAX_POWER | (power + 1));
    }
    else
    {
        if (power > 23)power = 23;
        if (power < 5)power = 5;

        // For RH_RF95_PA_DAC_ENABLE, manual says '+20dBm on PA_BOOST when OutputPower=0xf'
        // RH_RF95_PA_DAC_ENABLE actually adds about 3dBm to all power levels. We will use it for 21 and 23dBm
        if (power > 20)
        {
			RF95_write(radio, RH_RF95_REG_4D_PA_DAC, RH_RF95_PA_DAC_ENABLE);
            power -= 3;
        }
        else
        {
			RF95_write(radio, RH_RF95_REG_4D_PA_DAC, RH_RF95_PA_DAC_DISABLE);
        }

        // RFM95/96/97/98 does not have RFO pins connected to anything. Only PA_BOOST
        // pin is connected, so must use PA_BOOST
        // Pout = 2 + OutputPower.
        // The documentation is pretty confusing on this topic: PaSelect says the max power is 20dBm,
        // but OutputPower claims it would be 17dBm.
        // My measurements show 20dBm is correct
		RF95_write(radio, RH_RF95_REG_09_PA_CONFIG, RH_RF95_PA_SELECT | (power-5));
    }
}


bool RF95_receive(RF95_Radio *radio, uint8_t* data)
{
	int len = 0;
	
	if(radio->mode == RHModeRx)
	{
		while(!RF95_available(radio)){}

		if(RF95_Check_PayloadCRCError(radio))
			return false;
		

		len = RF95_read(radio, RH_RF95_REG_13_RX_NB_BYTES); // Register used to find out how many bytes arrived

		// Reset the fifo read ptr to the beginning of the packet
		RF95_write(radio, RH_RF95_REG_0D_FIFO_ADDR_PTR, RF95_read(radio, RH_RF95_REG_10_FIFO_RX_CURRENT_ADDR));
		
		RF95_read_burst(radio, RH_RF95_REG_00_FIFO, (char*)data, len);	

		RF95_setModeIdle(radio);
			
		RF95_Clear_IRQ(radio);

		return true;
	}
	else
		return false;
}


bool RF95_receive_Timeout(RF95_Radio *radio, uint8_t* buf, uint16_t timeout)
{
	int len = 0;

	if(radio->mode == RHModeRx)
	{
		if(!RF95_available_Timeout(radio, timeout))
		{
			return false;
		}

		if(RF95_Check_PayloadCRCError(radio))
			return false;


		len = RF95_read(radio, RH_RF95_REG_13_RX_NB_BYTES);

		// Reset the fifo read ptr to the beginning of the packet
		RF95_write(radio, RH_RF95_REG_0D_FIFO_ADDR_PTR, RF95_read(radio, RH_RF95_REG_10_FIFO_RX_CURRENT_ADDR));

		RF95_read_burst(radio, RH_RF95_REG_00_FIFO, (char*)buf, len);

		RF95_setModeIdle(radio);

		RF95_Clear_IRQ(radio);

		if(RF95_Check_PayloadCRCError(radio))
		{
			return false;
		}
		else
		{
			return true;
		}
	}
	else 
		return false;
}


bool RF95_tx_busy(RF95_Radio *radio)
{
	// The chip drops back to standby by itself when TxDone is set, so the cached
	// mode stays RHModeTx until the next send; TxDone is what says it finished.
	// After RF95_TX_TIMEOUT_MS the radio is treated as stuck (not busy), so the
	// next send restarts it instead of waiting forever.
	return radio->mode == RHModeTx && !RF95_Check_TxDone(radio) &&
	       (HAL_GetTick() - radio->tx_start_ms) < RF95_TX_TIMEOUT_MS;
}

bool RF95_send(RF95_Radio *radio, uint8_t* data, int len)
{
	#if Header == Header_used
	uint16_t header_len = sizeof(radio->tx_header_to);
	#endif

	if (radio == NULL || data == NULL || len <= 0 || len > RH_RF95_MAX_MESSAGE_LEN)
		return false;

	// Don't interrupt a packet that is still on air
	if (RF95_tx_busy(radio))
		return false;

	RF95_setModeIdle(radio);

	if (!RF95_waitCAD(radio))
		return false;  // Check channel activity

	RF95_setModeIdle(radio);

	// Clear the TxDone left over from the previous packet; otherwise
	// RF95_tx_busy would see it and think this packet had already finished.
	RF95_Clear_IRQ(radio);

    // Position at the beginning of the FIFO
	RF95_write(radio, RH_RF95_REG_0D_FIFO_ADDR_PTR, 0);

    // The headers
	#if Header == Header_used
	RF95_write(radio, RH_RF95_REG_00_FIFO, radio->tx_header_to);
	#endif

    // The message data
	RF95_write_burst(radio, RH_RF95_REG_00_FIFO, data, len);
		
	#if Header == No_header
	RF95_write(radio, RH_RF95_REG_22_PAYLOAD_LENGTH, len);
	#else
	RF95_write(radio, RH_RF95_REG_22_PAYLOAD_LENGTH, len + header_len);
	#endif
		
	// uint8_t rBuff[15] = {0};
	// uint16_t lenght_ = RF95_read(RH_RF95_REG_10_FIFO_RX_CURRENT_ADDR);
	// RF95_write(RH_RF95_REG_0D_FIFO_ADDR_PTR, lenght_);
	// RF95_read_burst(RH_RF95_REG_00_FIFO,(char*)rBuff, len);

	// Start the transmitter and return; the chip sends from its own FIFO and
	// returns to standby on TxDone. RF95_tx_busy() reports when it's finished.
	RF95_setModeTx(radio);
	radio->tx_start_ms = HAL_GetTick();
    return true;
}


bool RF95_waitCAD(RF95_Radio *radio)
{
	if (!radio->cad_timeout)
		return true;

    // Wait for any channel activity to finish or timeout
    // Sophisticated DCF function...
    // DCF : BackoffTime = random() x aSlotTime
    // 100 - 1000 ms
    // 10 sec timeout
			
	RF95_setModeCAD(radio);
		
    unsigned long t = HAL_GetTick();
	while (!RF95_Check_CADDone(radio))
    {
	  if (HAL_GetTick() - t > radio->cad_timeout) 
	     return false;
    }

    return true;
}


bool RF95_waitPacketSent(RF95_Radio *radio)
{
	// Blocks (yielding) until the current packet is done, or returns false if the
	// radio is still not done after RF95_TX_TIMEOUT_MS.
	while (RF95_tx_busy(radio))
	{
		RF95_Delay(1);
	}

	return !(radio->mode == RHModeTx && !RF95_Check_TxDone(radio));
}


bool RF95_available(RF95_Radio *radio)
{	
	while(!RF95_Check_RxDone(radio))
	{
		
	}

	if(RF95_Check_PayloadCRCError(radio))
		return false;

	#if Header == Header_used
	if(RF95_Check_ValidHeader(radio))
		return true;
	else
		return false;
	#else
	return true;
	#endif
}


bool RF95_available_Timeout(RF95_Radio *radio, uint16_t timeout)
{
	unsigned long t = HAL_GetTick();

	while(!RF95_Check_RxDone(radio))
	{
		if (HAL_GetTick() - t > timeout)
			return false;
	}

	if(RF95_Check_PayloadCRCError(radio))
		return false;

	#if Header == Header_used
	if(RF95_Check_ValidHeader(radio))
		return true;
	else
		return false;
	#else
	return true;
	#endif
}


void RF95_setModeCAD(RF95_Radio *radio)
{
	if (radio->mode != RHModeCad)
	{
			RF95_write(radio, RH_RF95_REG_01_OP_MODE, RH_RF95_MODE_CAD);
			RF95_write(radio, RH_RF95_REG_40_DIO_MAPPING1, 0x80); // Interrupt on CadDone
			radio->mode = RHModeCad; // RH: Radio Head, C library for wireless communication

	}
}

void RF95_setModeIdle(RF95_Radio *radio)
{
	uint8_t aux;
    if (radio->mode != RHModeIdle)
    {
				aux = RF95_read(radio, RH_RF95_REG_01_OP_MODE);
				aux &= 0xF8;
				aux |= RH_RF95_MODE_STDBY;
        RF95_write(radio, RH_RF95_REG_01_OP_MODE, aux);
		radio->mode = RHModeIdle;
    }
}


bool RF95_sleep(RF95_Radio *radio)
{
	uint8_t aux;
    if (radio->mode != RHModeSleep)
    {
				aux = RF95_read(radio, RH_RF95_REG_01_OP_MODE);
				aux &= 0xF8;
				aux |= RH_RF95_MODE_SLEEP;
		RF95_write(radio, RH_RF95_REG_01_OP_MODE, aux);
		radio->mode = RHModeSleep;
    }
    return true;
}


void RF95_setModeRx_Single(RF95_Radio *radio)
{
	uint8_t aux;
    if (radio->mode != RHModeRx)
    {
				aux = RF95_read(radio, RH_RF95_REG_01_OP_MODE);
				aux &= 0xF8;
				aux |= RH_RF95_MODE_RXSINGLE;
		RF95_write(radio, RH_RF95_REG_01_OP_MODE, aux);
		RF95_write(radio, RH_RF95_REG_40_DIO_MAPPING1, 0x00); // Interrupt on RxDone
		radio->mode = RHModeRx;
    }
}


void RF95_setModeRx_Continuous(RF95_Radio *radio)
{
	uint8_t aux;
    if (radio->mode != RHModeRx)
    {
				aux = RF95_read(radio, RH_RF95_REG_01_OP_MODE);
				aux &= 0xF8;
				aux |= RH_RF95_MODE_RXCONTINUOUS;
		RF95_write(radio, RH_RF95_REG_01_OP_MODE, aux);
		RF95_write(radio, RH_RF95_REG_40_DIO_MAPPING1, 0x00); // Interrupt on RxDone
		radio->mode = RHModeRx;
    }
}


void RF95_setModeTx(RF95_Radio *radio)
{
	uint8_t aux;
    if (radio->mode != RHModeTx)
    {
				aux = RF95_read(radio, RH_RF95_REG_01_OP_MODE);
				aux &= 0xF8;
				aux |= RH_RF95_MODE_TX;
		RF95_write(radio, RH_RF95_REG_01_OP_MODE, aux);
		RF95_write(radio, RH_RF95_REG_40_DIO_MAPPING1, 0x40); // Interrupt on TxDone
		radio->mode = RHModeTx;
    }
}


bool RF95_Check_RxTimeout(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_12_IRQ_FLAGS);
	reg_read = (reg_read & RH_RF95_RX_TIMEOUT) >> 7;
	
	return reg_read;
}


bool RF95_Check_RxDone(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_12_IRQ_FLAGS);
	reg_read = (reg_read & RH_RF95_RX_DONE) >> 6;
	
	return reg_read;
}


bool RF95_Check_PayloadCRCError(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_12_IRQ_FLAGS);
	reg_read = (reg_read & RH_RF95_PAYLOAD_CRC_ERROR) >> 5;
	
	return reg_read;
}


bool RF95_Check_ValidHeader(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_12_IRQ_FLAGS);
	
	reg_read = (reg_read & RH_RF95_VALID_HEADER) >> 4;

	return reg_read;
}


bool RF95_Check_TxDone(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_12_IRQ_FLAGS);
	
	reg_read = (reg_read & RH_RF95_TX_DONE) >> 3;

	return reg_read;
}


bool RF95_Check_CADDone(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_12_IRQ_FLAGS);
	reg_read = (reg_read & RH_RF95_CAD_DONE) >> 2;

	return reg_read;
}

bool RF95_Check_FhssChannelChange(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_12_IRQ_FLAGS);
	reg_read = (reg_read & RH_RF95_FHSS_CHANGE_CHANNEL) >> 1;
	
	return reg_read;
}


bool RF95_Check_CADDetect(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_12_IRQ_FLAGS);
	reg_read = (reg_read & RH_RF95_CAD_DETECTED);
	
	return reg_read;
}


void RF95_Clear_IRQ(RF95_Radio *radio)
{
	uint8_t irq_flags = 0;
	
	RF95_write(radio, RH_RF95_REG_12_IRQ_FLAGS, 0xFF);
	
	irq_flags = RF95_read(radio, RH_RF95_REG_12_IRQ_FLAGS);
	if(irq_flags != 0)
		RF95_write(radio, RH_RF95_REG_12_IRQ_FLAGS, 0xFF);
}


bool RF95_Check_ModemClear(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_18_MODEM_STAT);
	reg_read = (reg_read & RH_RF95_MODEM_STATUS_CLEAR) >> 4;
	
	return reg_read;
}


bool RF95_Check_HeaderInfoValid(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_18_MODEM_STAT);
	reg_read = (reg_read & RH_RF95_MODEM_STATUS_HEADER_INFO_VALID) >> 3;

	return reg_read;
}


bool RF95_Check_RxOnGoing(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_18_MODEM_STAT);
	reg_read = (reg_read & RH_RF95_MODEM_STATUS_RX_ONGOING) >> 2;

	return reg_read;
}

bool RF95_Check_SignalSyncronized(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_18_MODEM_STAT);
	reg_read = (reg_read & RH_RF95_MODEM_STATUS_SIGNAL_SYNCHRONIZED) >> 1;
	
	return reg_read;
}


bool RF95_Check_SignalDetect(RF95_Radio *radio)
{
	char reg_read = 0;
	reg_read = RF95_read(radio, RH_RF95_REG_18_MODEM_STAT);
	reg_read = (reg_read & RH_RF95_MODEM_STATUS_SIGNAL_DETECTED);
	
	return reg_read;
}


uint16_t ComputeCRC(uint16_t crc, uint8_t data, uint16_t polynomial)
{
	uint8_t i;
	for (i = 0; i < 8; i++)
	{
		bool feedback = (((crc >> 15) ^ (data >> 7)) & 1u) != 0;
		crc = (uint16_t)(crc << 1);
		if (feedback)
			crc ^= polynomial;
		data <<= 1;
	}
	return crc;
}

uint16_t RF95_ComputeCRC(uint8_t *buffer, uint8_t bufferLength, uint8_t crcType)
{
	uint8_t i;
	uint16_t crc;
	uint16_t polynomial;

	polynomial = (crcType == CRC_TYPE_IBM) ? POLYNOMIAL_IBM : POLYNOMIAL_CCITT;
	crc = (crcType == CRC_TYPE_IBM) ? CRC_IBM_SEED : CRC_CCITT_SEED;

	for(i = 0; i < bufferLength; i++)
	{
		crc = ComputeCRC(crc, buffer[i], polynomial);
	}

	if(crcType == CRC_TYPE_IBM)
	{
		return crc;
	}
	else
	{
		return (uint16_t)(~crc);
	}
}




//========================================================================
//=======================Communication protocol===========================
//========================================================================
/* The communication protocol uses three kinds of symbols
 * 		+ '?' -> to make petitions to a certain node
 * 		+ 'O' -> to say something has been done correctly or to continue
 * 		+ 'X' -> to say something has gone wrong or to stop
 * 	All of them are followed with the name of the node, which is only a number.
 */

// void Clear_Buffer(uint8_t* buffer)
// {
// 	memset(buffer, 0, strlen((const char *)buffer));
// }

// bool RF95_Master_Receive_from_Node(uint16_t node)
// {
// 	uint8_t command[3] = {0};
// 	uint8_t ACK_command[3] = {0};
// 	bool error = true; //No error happend
// 	bool end_flag = 0;

// 	//Prepare the ACK command
// 	sprintf((char*)ACK_command, "O%d", node);

// 	//We prepare the command to send, in this case a request for receiving from the master -> "?X"
// 	//where the X is the node ID
// 	sprintf((char*)command, "?%d", node);
// 	//Request a reception to the node X
// 	do
// 	{
// 		Clear_Buffer(LoRa_buff);
// 		// Set_Pin(TX_LED_GPIO_Port, TX_LED_Pin);
// 		HAL_Delay(2000);	//Wait to give time to the slave to change to receive mode
// 		strcpy((char*)LoRa_buff, (char*)command);
// 		RF95_send(LoRa_buff);		//Send the request "?x"
// 		// Reset_Pin(TX_LED_GPIO_Port, TX_LED_Pin);

// 		while(strcmp((char*)LoRa_buff, (char*)ACK_command) != 0)
// 		{
// 			//Receive the data
// 			Clear_Buffer(LoRa_buff);
// 			if(RF95_waitCAD())
// 			{
// 				// Set_Pin(RX_LED_GPIO_Port, RX_LED_Pin);
// 				RF95_setModeRx_Continuous();
// 				error = RF95_receive_Timeout(LoRa_buff, 7000); //Receive an answer and if we doesn't receive it in the time
// 															   //we send again the petition.
// 				HAL_Delay(1000);
// 				// Reset_Pin(RX_LED_GPIO_Port, RX_LED_Pin);
// 			}
// 		}
// 	} while(error == false);


// 	//Prepare the command Xx in order to check if the transaction has ended or has to stop
// 	sprintf((char*)command, "X%d", node);
// 	//Clear the LoRa buffer used for transactions to prevent errors

// 	Clear_Buffer(LoRa_buff);
// 	// Set_Pin(TX_LED_GPIO_Port, TX_LED_Pin);
// 	HAL_Delay(3000);	//Wait to give time to the slave to change to receive mode
// 	strcpy((char*)LoRa_buff, (char*)ACK_command);
// 	RF95_send(LoRa_buff);		//Send the ACK to indicate the slave to send the data
// 	// Reset_Pin(TX_LED_GPIO_Port, TX_LED_Pin);
// 	Clear_Buffer(LoRa_buff);

// 	//Receive the data from the node x
// 	while(end_flag == 0)
// 	{
// 		do
// 		{
// 			//Receive the data
// 			Clear_Buffer(LoRa_buff);
// 			if(RF95_waitCAD())
// 			{
// 				// Set_Pin(RX_LED_GPIO_Port, RX_LED_Pin);
// 				RF95_setModeRx_Continuous();
// 				error = RF95_receive_Timeout(LoRa_buff, 7000);
// 				HAL_Delay(1000);
// 				// Reset_Pin(RX_LED_GPIO_Port, RX_LED_Pin);

// 				if(strcmp((char *)LoRa_buff, (char *)command) == 0)
// 				{
// 					end_flag = 1;
// 					break;
// 				}
// 			}
// 			/*=====Insert here the code for processing the data received=====*/

// 			if(strcmp((char*)LoRa_buff, "This is text message!") == 0)
// 			{
// 				// Set_Pin(TX_LED_GPIO_Port, TX_LED_Pin);
// 				// Set_Pin(RX_LED_GPIO_Port, RX_LED_Pin);
// 				HAL_Delay(3000);
// 				// Reset_Pin(TX_LED_GPIO_Port, TX_LED_Pin);
// 				// Reset_Pin(RX_LED_GPIO_Port, RX_LED_Pin);
// 			}
// 			/*===============================================================*/
// 			if(error == true)
// 			{
// 				//Send ACK to the node x
// 				Clear_Buffer(LoRa_buff);
// 				// Set_Pin(TX_LED_GPIO_Port, TX_LED_Pin);
// 				HAL_Delay(2000);	//Wait to give time to the slave to change to receive mode
// 				strcpy((char*)LoRa_buff, (char *)ACK_command); //Send the ACK indicating we want to continue the transmission
// 				RF95_send(LoRa_buff);
// 				// Reset_Pin(TX_LED_GPIO_Port, TX_LED_Pin);
// 			}
// 		} while(error == false);
// 	}

// 	Clear_Buffer(LoRa_buff);
// 	return true;
// }


// bool RF95_Master_Receive_from_All_Nodes(void)
// {
// 	for(int i = 0; i < Num_of_Nodes; i++)
// 	{
// 		RF95_Master_Receive_from_Node(i + 1);
// 	}
// 	return true;
// }


// bool RF95_Slave_Send(void)
// {
// 	uint8_t command[3] = {0};
// 	uint8_t ACK_command[3] = {0};
// 	bool error = true; //No error happend

// 	//Prepare the ACK command
// 	sprintf((char*)ACK_command, "O%d", Node_ID);


// 	//We prepare the command to send, in this case a request for receiving from the master -> "?x"
// 	//where the x is the node ID
// 	sprintf((char*)command, "?%d", Node_ID);
// 	//Wait until a receive request is received from Master
// 	while(strcmp((char *)LoRa_buff, (char *)command) != 0)
// 	{
// 		//Receive the data
// 		Clear_Buffer(LoRa_buff);
// 		if(RF95_waitCAD())
// 		{
// 			// Set_Pin(RX_LED_GPIO_Port, RX_LED_Pin);
// 			RF95_setModeRx_Continuous();
// 			RF95_receive(LoRa_buff);
// 		}
// 	}
// 	HAL_Delay(1000);
// 	// Reset_Pin(RX_LED_GPIO_Port, RX_LED_Pin);


// 	//If a receive request has happened from the Master, we send the ACK to tell the master we are going to send as
// 	//soon as he send us the ACK
// 	do
// 	{
// 		Clear_Buffer(LoRa_buff);
// 		// Set_Pin(TX_LED_GPIO_Port, TX_LED_Pin);
// 		HAL_Delay(2000);
// 		strcpy((char*)LoRa_buff, (char *)ACK_command);
// 		RF95_send(LoRa_buff);
// 		// Reset_Pin(TX_LED_GPIO_Port, TX_LED_Pin);
// 		Clear_Buffer(LoRa_buff);
// 		//Wait until a receive The ACK from master, which tells us to start sending data
// 		while(strcmp((char *)LoRa_buff, (char *)ACK_command) != 0)
// 		{
// 			//Receive the data
// 			Clear_Buffer(LoRa_buff);
// 			if(RF95_waitCAD())
// 			{
// 				// Set_Pin(RX_LED_GPIO_Port, RX_LED_Pin);
// 				RF95_setModeRx_Continuous();
// 				error = RF95_receive_Timeout(LoRa_buff, 7000);
// 				HAL_Delay(1000);
// 				// Reset_Pin(RX_LED_GPIO_Port, RX_LED_Pin);
// 			}
// 		}
// 	} while(error == false);

// 	/*=====Insert here the code for send data / processing the data received=====*/

// 	do
// 	{
// 		//Send data to the master
// 		Clear_Buffer(LoRa_buff);
// 		// Set_Pin(TX_LED_GPIO_Port, TX_LED_Pin);
// 		HAL_Delay(3000);
// 		strcpy((char*) LoRa_buff, "This is text message!");
// 		RF95_send(LoRa_buff);
// 		// Reset_Pin(TX_LED_GPIO_Port, TX_LED_Pin);

// 		//Check for ACK
// 		Clear_Buffer(LoRa_buff);
// 		while(strcmp((char *)LoRa_buff, (char *)ACK_command) != 0)
// 		{
// 			//Receive the data
// 			if(RF95_waitCAD())
// 			{
// 				// Set_Pin(RX_LED_GPIO_Port, RX_LED_Pin);
// 				RF95_setModeRx_Continuous();
// 				error = RF95_receive_Timeout(LoRa_buff, 7000);
// 				HAL_Delay(2000);
// 				// Reset_Pin(RX_LED_GPIO_Port, RX_LED_Pin);
// 			}
// 		}
// 	} while(error == false);


// 	/*===============================================================*/
// 	//Prepare the command Xx in order to tell the transaction has ended or has to stop
// 	Clear_Buffer(LoRa_buff);
// 	// Set_Pin(TX_LED_GPIO_Port, TX_LED_Pin);
// 	sprintf((char*)LoRa_buff, "X%d", Node_ID);
// 	HAL_Delay(2000);
// 	RF95_send(LoRa_buff);
// 	// Reset_Pin(TX_LED_GPIO_Port, TX_LED_Pin);

// 	Clear_Buffer(LoRa_buff);
// 	return true;
// }