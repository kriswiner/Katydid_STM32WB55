/*
 * Copyright (c) 2020 Gregory Tomasch.  All rights reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to
 * deal with the Software without restriction, including without limitation the
 * rights to use, copy, modify, merge, publish, distribute, sublicense, and/or
 * sell copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 *  1. Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimers.
 *  2. Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimers in the
 *     documentation and/or other materials provided with the distribution.
 *  3. The names of Gregory Tomasch and his successors
 *     may not be used to endorse or promote products derived from this Software
 *     without specific prior written permission.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL THE
 * CONTRIBUTORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
 * WITH THE SOFTWARE.
 */

#include "Arduino.h"
#include "I2Cdev.h"

I2Cdev::I2Cdev(TwoWire* i2c_bus)
{
  _i2c_bus = i2c_bus;
}

// Use the STM32WB combined transfer and publish a read only after it succeeds.
// Command writes are issued once because the module may have acted before reporting a bus error.
bool I2Cdev::transfer(uint8_t address, const uint8_t* tx, size_t txSize, uint8_t* rx, size_t rxSize)
{
  if (_i2c_bus->transfer(address, tx, txSize, rx, rxSize) == 0) return true;
  ++_failures;
  return false;
}

bool I2Cdev::readByte(uint8_t address, uint8_t subAddress, uint8_t* dest)
{
  return readBytes(address, subAddress, 1, dest);
}

bool I2Cdev::readBytes(uint8_t address, uint8_t subAddress, uint8_t count, uint8_t* dest)
{
  if (!dest || !count) return false;
  uint8_t received[count];
  if (!transfer(address, &subAddress, 1, received, count)) return false;
  memcpy(dest, received, count);
  return true;
}

bool I2Cdev::writeByte(uint8_t devAddr, uint8_t regAddr, uint8_t data)
{
  return writeBytes(devAddr, regAddr, 1, &data);
}

bool I2Cdev::writeBytes(uint8_t address, uint8_t regAddr, uint8_t count, uint8_t* source)
{
  if (!source || !count) return false;
  uint8_t tx[count + 1];
  tx[0] = regAddr;
  memcpy(tx + 1, source, count);
  return transfer(address, tx, sizeof(tx), nullptr, 0);
}

void I2Cdev::configureTimeout()
{
#if defined(WIRE_HAS_CLOCK_LOW_TIMEOUT)
  _i2c_bus->setClockLowTimeout(25);
#endif
}

void I2Cdev::recover(uint32_t clock)
{
  _i2c_bus->end();
  _i2c_bus->begin();
  _i2c_bus->setClock(clock);
  configureTimeout();
}

uint8_t I2Cdev::probeAddress(uint8_t address)
{
  if (address < 0x08 || address > 0x77) return 4;
  _i2c_bus->beginTransmission(address);
  return _i2c_bus->endTransmission();
}


// Start the selected bus with the requested clock and the driver timeout.
void I2Cdev::begin(uint32_t clock)
{
  _i2c_bus->begin();
  _i2c_bus->setClock(clock);
  configureTimeout();
}


// Select the requested run-mode I2C clock on the configured bus.
void I2Cdev::setClock(uint32_t clock)
{
  _i2c_bus->setClock(clock);
}
