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

#ifndef _I2CDEV_H_
#define _I2CDEV_H_

#include "def.h"
#include <Wire.h>

class I2Cdev
{
    public:
                                        I2Cdev(TwoWire*);
         void                           begin(uint32_t clock);
         void                           setClock(uint32_t clock);
         bool                           readByte(uint8_t address, uint8_t subAddress, uint8_t* dest);
         bool                           readBytes(uint8_t address, uint8_t subAddress, uint8_t count, uint8_t * dest);
         bool                           writeByte(uint8_t devAddr, uint8_t regAddr, uint8_t data);
         bool                           writeBytes(uint8_t device_address, uint8_t regAddr, uint8_t count, uint8_t *source);
         uint8_t                        probeAddress(uint8_t address);
         uint32_t                       failures() const { return _failures; }
         void                           configureTimeout();
         void                           recover(uint32_t clock);
    private:
         bool                           transfer(uint8_t address, const uint8_t* tx, size_t txSize, uint8_t* rx, size_t rxSize);
         uint32_t                       _failures = 0;
         TwoWire*                       _i2c_bus;
};

#endif //_I2CDEV_H_
