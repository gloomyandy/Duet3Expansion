/*
 * SharedI2CMaster.h
 *
 *  Created on: 13 Mar 2021
 *      Author: David
 */

#ifndef SRC_HARDWARE_SHAREDI2CMASTER_H_
#define SRC_HARDWARE_SHAREDI2CMASTER_H_

#include <RepRapFirmware.h>

#if SUPPORT_I2C_SENSORS

#include <RTOSIface/RTOSIface.h>
#if RP2040
# include "hardware/i2c.h"
#endif

class SharedI2CMaster
{
public:
#if RP2040
	SharedI2CMaster(uint8_t spiInstanceNum, Pin I2CSDAPin, GpioPinFunction I2CSDAPinPeriphMode, Pin I2CSCLPin, GpioPinFunction I2CSCLPinPeriphMode) noexcept;
#else
	SharedI2CMaster(uint8_t sercomNum, Pin p_sdaPin, GpioPinFunction p_sdaPinFunction, Pin p_sclPin, GpioPinFunction p_sclPinFunction) noexcept;
#endif
	void End() noexcept;						// wait for any transfer in progress to complete, then shut down
	void SetClockFrequency(uint32_t freq) noexcept;
	bool Transfer(uint16_t address, const uint8_t *txBuffer, uint8_t *rxBuffer, size_t numToWrite, size_t numToRead) noexcept;

	bool Take(uint32_t timeout) noexcept;		// get ownership of this I2C interface, return true if successful
	void Release() noexcept;

	void Diagnostics(const StringRef& reply) noexcept;

	void Interrupt() noexcept;

private:
	enum class I2cState : uint8_t
	{
		idle = 0, writing, sendingTenBitAddressForRead, reading, protocolError
	};

	void Enable() const noexcept;
	void Disable() const noexcept;
	void RecoverBus() noexcept;
	bool InternalTransfer(uint16_t address, const uint8_t *txBuffer, uint8_t *rxBuffer, size_t numToWrite, size_t numToRead) noexcept;
	void ProtocolError()  noexcept;

#if RP2040
	i2c_inst_t *hardware;
#else
	Sercom * const hardware;
	const Pin sdaPin, sclPin;
	const GpioPinFunction sdaPinFunction, sclPinFunction;
#endif

	TaskHandle taskWaiting;
	Mutex mutex;

	uint32_t currentClockRate;
	const uint8_t *txTransferBuffer;
	uint8_t *rxTransferBuffer;
	size_t numLeftToRead, numLeftToWrite;
	unsigned int busErrors, naks, contentions, otherErrors, recoveries;
	uint16_t currentAddress;
	volatile I2cState state;
};

#endif

#endif /* SRC_HARDWARE_SHAREDI2CMASTER_H_ */
