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
#include "USFSMAX.h"

USFSMAX::USFSMAX(I2Cdev* i2c, uint8_t sensornum)
{
  _i2c = i2c;
  _sensornum = sensornum;
}

bool USFSMAX::init_USFSMAX()
{
  uint8_t STAT;
  uint8_t ConfigByte;

  if (!_i2c->readByte(MAX32660_SLV_ADDR, FIRMWARE_ID, &STAT)) return false;                                                                           // Read the coprocessor's firmware ID

  if (!_i2c->readByte(MAX32660_SLV_ADDR, FUSION_STATUS, &STAT)) return false;                                                                         // Read the coprocessor's current fusion status
  delay(100);
  
  if(STAT == 0)
  {
    if (!_i2c->writeByte(MAX32660_SLV_ADDR, FUSION_START_STOP, 0x00)) return false;                                                                   // Stop sensor fusion
    delay(100);

    // Upload configuration structure variable
    if (!USFSMAX::Upload_cfg(Cfg[_sensornum])) return false;

    // Re-start sensor fusion
    ConfigByte = ((0x01 | EulerQuatFlag << 1) | ScaledSensorDataFlag << 2);                                                        // Set bit0 to re-start fusion; adjust bit1, bit2 for desired output options
    if (!_i2c->writeByte(MAX32660_SLV_ADDR, FUSION_START_STOP, ConfigByte)) return false;
    delay(100);

    // Poll the FUSION_STATUS register to see if fusion has resumed
    const uint32_t fusionStart = millis();
    while (millis() - fusionStart < 2000)
    {
      delay(10);
      if (!_i2c->readByte(MAX32660_SLV_ADDR, FUSION_STATUS, &STAT)) return false;
      if((STAT & FUSION_RUNNING_MASK)) {break;}
    }
    if (!(STAT & FUSION_RUNNING_MASK)) return false;
  }

  // Check for sensor errors
  if (!_i2c->readByte(MAX32660_SLV_ADDR, SENS_ERR_STAT, &STAT)) return false;
  if(STAT !=0)
  {
    return false;
  }
  if(ENABLE_DHI_CORRECTOR)
  {
    if(USE_2D_DHI_CORRECTOR)
    {
      if (!_i2c->writeByte(MAX32660_SLV_ADDR, CALIBRATION_REQUEST, 0x50)) return false;                                                               // Enable DHI corrector, 2D (0x10|0x50)
    } else
    {
      if (!_i2c->writeByte(MAX32660_SLV_ADDR, CALIBRATION_REQUEST, 0x10)) return false;                                                               // Enable DHI corrector, 3D (0x10)
    }
  }
  Alarms::blink_blueLED(12,100,1);
  delay(100);
  
  if (!USFSMAX::Retreive_full_gyrocal()) return false;
  delay(100);
  Alarms::blink_blueLED(2,10,1);
  if (!USFSMAX::Retreive_full_accelcal()) return false;
  delay(100);
  Alarms::blink_blueLED(2,10,1);
  if (!USFSMAX::Retreive_ellip_magcal()) return false;
  delay(100);
  Alarms::blink_blueLED(2,10,1);
  if (!USFSMAX::Retreive_final_magcal()) return false;
  delay(500);
  Alarms::blink_blueLED(2,100,4);
  return true;
}

bool USFSMAX::GoToSleep()
{
  if (!_i2c->writeByte(MAX32660_SLV_ADDR, GO_TO_SLEEP, 0x01)) return false;                                                                           // Put the USFSMAX to sleep...
  return true;
}

bool USFSMAX::Upload_cfg(CoProcessorConfig_t Config)
{
  uint8_t STAT;
  uint8_t CmdByte;

  CmdByte = 0x08;                                                                                                                  // Clears bit0 to stop fusion an sets bit3 to specify configuration uplaod
  if (!_i2c->writeByte(MAX32660_SLV_ADDR, FUSION_START_STOP, CmdByte)) return false;
  delay(1000);
  
  // Assign configuration values
  Config.cal_points        = CAL_POINTS;
  Config.Ascale            = ACC_SCALE;
  Config.AODR              = ACC_ODR;
  Config.Alpf              = LSM6DSM_ACC_DLPF_CFG;
  Config.Ahpf              = LSM6DSM_ACC_DHPF_CFG;
  Config.Gscale            = GYRO_SCALE;
  Config.GODR              = GYRO_ODR;
  Config.Glpf              = LSM6DSM_GYRO_DLPF_CFG;
  Config.Ghpf              = LSM6DSM_GYRO_DHPF_CFG;
  Config.Mscale            = MAG_SCALE;
  Config.MODR              = MAG_ODR;
  Config.Mlpf              = MMC5983MA_MAG_LPF;
  Config.Mhpf              = MMC5983MA_MAG_HPF;
  Config.Pscale            = BARO_SCALE;
  Config.PODR              = BARO_ODR;
  Config.Plpf              = LPS22HB_BARO_LPF;
  Config.Phpf              = LPS22HB_BARO_HPF;
  Config.AUX1scale         = AUX1_SCALE;
  Config.AUX1ODR           = AUX1_ODR;
  Config.AUX1lpf           = AUX1_LPF;
  Config.AUX1hpf           = AUX1_HPF;
  Config.AUX2scale         = AUX2_SCALE;
  Config.AUX2ODR           = AUX2_ODR;
  Config.AUX2lpf           = AUX2_LPF;
  Config.AUX2hpf           = AUX2_HPF;
  Config.AUX3scale         = AUX3_SCALE;
  Config.AUX3ODR           = AUX3_ODR;
  Config.AUX3lpf           = AUX3_LPF;
  Config.AUX3hpf           = AUX3_HPF;
  Config.m_v               = M_V;
  Config.m_h               = M_H;
  Config.m_dec             = MAG_DECLINIATION;
  Config.quat_div          = QUAT_DIV;

  // Assign config structure to byte array upload
  memcpy(cfg_buff, &Config, sizeof(CoProcessorConfig_t));

  // Upload configuration bytes
  if (!_i2c->writeBytes(MAX32660_SLV_ADDR, COPRO_CFG_DATA0, 30, &cfg_buff[0])) return false;
  delay(100);
  if (!_i2c->writeBytes(MAX32660_SLV_ADDR, COPRO_CFG_DATA1, (sizeof(CoProcessorConfig_t) - 30), &cfg_buff[30])) return false;
  delay(100);
  return true;
}

bool USFSMAX::GyroAccelMagBaro_getADC()
{
  uint8_t bytes[21];

  if (!_i2c->readBytes(MAX32660_SLV_ADDR, G_X_L, 21, bytes)) return false;
  gyroADC[_sensornum][0] = ((int16_t)bytes[1] << 8) | bytes[0];
  gyroADC[_sensornum][1] = ((int16_t)bytes[3] << 8) | bytes[2];
  gyroADC[_sensornum][2] = ((int16_t)bytes[5] << 8) | bytes[4];
  accADC[_sensornum][0]  = ((int16_t)bytes[7] << 8) | bytes[6];
  accADC[_sensornum][1]  = ((int16_t)bytes[9] << 8) | bytes[8];
  accADC[_sensornum][2]  = ((int16_t)bytes[11] << 8) | bytes[10];
  magADC[_sensornum][0]  = ((int16_t)bytes[13] << 8) | bytes[12];
  magADC[_sensornum][1]  = ((int16_t)bytes[15] << 8) | bytes[14];
  magADC[_sensornum][2]  = ((int16_t)bytes[17] << 8) | bytes[16];
  baroADC[_sensornum]    = (int32_t)bytes[20] << 16 | (int32_t)bytes[19] << 8 | bytes[18];
  return true;
}

bool USFSMAX::GyroAccel_getADC()
{
  uint8_t bytes[12];

  if (!_i2c->readBytes(MAX32660_SLV_ADDR, G_X_L, 12, bytes)) return false;
  gyroADC[_sensornum][0] = ((int16_t)bytes[1] << 8) | bytes[0];
  gyroADC[_sensornum][1] = ((int16_t)bytes[3] << 8) | bytes[2];
  gyroADC[_sensornum][2] = ((int16_t)bytes[5] << 8) | bytes[4];
  accADC[_sensornum][0]  = ((int16_t)bytes[7] << 8) | bytes[6];
  accADC[_sensornum][1]  = ((int16_t)bytes[9] << 8) | bytes[8];
  accADC[_sensornum][2]  = ((int16_t)bytes[11] << 8) | bytes[10];
  return true;
}

bool USFSMAX::MagBaro_getADC()
{
  uint8_t bytes[9];

  if (!_i2c->readBytes(MAX32660_SLV_ADDR, M_X_L, 9, bytes)) return false;
  magADC[_sensornum][0] = ((int16_t)bytes[1] << 8) | bytes[0];
  magADC[_sensornum][1] = ((int16_t)bytes[3] << 8) | bytes[2];
  magADC[_sensornum][2] = ((int16_t)bytes[5] << 8) | bytes[4];
  baroADC[_sensornum]   = (int32_t)bytes[8] << 16 | (int32_t)bytes[7] << 8 | bytes[6];
  return true;
}

bool USFSMAX::Gyro_getADC()
{
  uint8_t bytes[6];
  
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, G_X_L, 6, bytes)) return false;
  gyroADC[_sensornum][0] = ((int16_t)bytes[1] << 8) | bytes[0];
  gyroADC[_sensornum][1] = ((int16_t)bytes[3] << 8) | bytes[2];
  gyroADC[_sensornum][2] = ((int16_t)bytes[5] << 8) | bytes[4];
  return true;
}

bool USFSMAX::ACC_getADC()
{
  uint8_t bytes[6];
  
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, A_X_L, 6, bytes)) return false;
  accADC[_sensornum][0] = ((int16_t)bytes[1] << 8) | bytes[0];
  accADC[_sensornum][1] = ((int16_t)bytes[3] << 8) | bytes[2];
  accADC[_sensornum][2] = ((int16_t)bytes[5] << 8) | bytes[4];
  return true;
}

bool USFSMAX::MAG_getADC()
{
  uint8_t bytes[6];
  
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, M_X_L, 6, bytes)) return false;
  magADC[_sensornum][0] = ((int16_t)bytes[1] << 8) | bytes[0];
  magADC[_sensornum][1] = ((int16_t)bytes[3] << 8) | bytes[2];
  magADC[_sensornum][2] = ((int16_t)bytes[5] << 8) | bytes[4];
  return true;
}

bool USFSMAX::GetMxMy()
{
  uint8_t bytes[4];
  int16_t H[2];

  if (!_i2c->readBytes(MAX32660_SLV_ADDR, MX_L, 4, bytes)) return false;

  H[0] = ((int16_t)bytes[1] << 8) | bytes[0];
  H[1] = ((int16_t)bytes[3] << 8) | bytes[2];

  Mx[_sensornum] = ((float)H[0])*UT_per_Count;
  My[_sensornum] = ((float)H[1])*UT_per_Count;
  return true;
}

bool USFSMAX::getQUAT()
{
  uint8_t bytes[16];
  
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, Q0_BYTE0, 16, bytes)) return false;
  qt[_sensornum][0] = uint32_reg_to_float (&bytes[0]);
  qt[_sensornum][1] = uint32_reg_to_float (&bytes[4]);
  qt[_sensornum][2] = uint32_reg_to_float (&bytes[8]);
  qt[_sensornum][3] = uint32_reg_to_float (&bytes[12]);
  return true;
}

bool USFSMAX::getQUAT_Lin()
{
  uint8_t bytes[28];

  if (!_i2c->readBytes(MAX32660_SLV_ADDR, Q0_BYTE0, 28, bytes)) return false;
  qt[_sensornum][0] = uint32_reg_to_float (&bytes[0]);
  qt[_sensornum][1] = uint32_reg_to_float (&bytes[4]);
  qt[_sensornum][2] = uint32_reg_to_float (&bytes[8]);
  qt[_sensornum][3] = uint32_reg_to_float (&bytes[12]);
  accLIN[_sensornum][0] = ((int16_t)bytes[17] << 8) | bytes[16];
  accLIN[_sensornum][1] = ((int16_t)bytes[19] << 8) | bytes[18];
  accLIN[_sensornum][2] = ((int16_t)bytes[21] << 8) | bytes[20];
  grav[_sensornum][0]   = ((int16_t)bytes[23] << 8) | bytes[22];
  grav[_sensornum][1]   = ((int16_t)bytes[25] << 8) | bytes[24];
  grav[_sensornum][2]   = ((int16_t)bytes[27] << 8) | bytes[26];
  return true;
}

bool USFSMAX::LIN_ACC_getADC()
{
  uint8_t bytes[12];
  
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, LIN_X_L, 12, bytes)) return false;
  accLIN[_sensornum][0] = ((int16_t)bytes[1] << 8) | bytes[0];
  accLIN[_sensornum][1] = ((int16_t)bytes[3] << 8) | bytes[2];
  accLIN[_sensornum][2] = ((int16_t)bytes[5] << 8) | bytes[4];
  grav[_sensornum][0]   = ((int16_t)bytes[7] << 8) | bytes[6];
  grav[_sensornum][1]   = ((int16_t)bytes[9] << 8) | bytes[8];
  grav[_sensornum][2]   = ((int16_t)bytes[11] << 8) | bytes[10];
  return true;
}

bool USFSMAX::BARO_getADC()
{
  uint8_t bytes[3];
  
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, BARO_XL, 3, bytes)) return false;
  baroADC[_sensornum] = (int32_t)bytes[2] << 16 | (int32_t)bytes[1] << 8 | bytes[0];
  return true;
}

bool USFSMAX::getDHI_Rsq()
{
  uint8_t bytes[2];

  if (!_i2c->readBytes(MAX32660_SLV_ADDR, DHI_RSQ_L, 2, bytes)) return false;
  Rsq = ((float)((int16_t)bytes[1] << 8 | bytes[0]))/10000.0f;
  return true;
}

bool USFSMAX::Reset_DHI()
{
  if(USE_2D_DHI_CORRECTOR)
  {
    if (!_i2c->writeByte(MAX32660_SLV_ADDR, CALIBRATION_REQUEST, 0x20)) return false;                                                                 // Assert DHI Reset-true
    delay(100);
    if (!_i2c->writeByte(MAX32660_SLV_ADDR, CALIBRATION_REQUEST, 0x50)) return false;                                                                 //Assert DHI Enable=true, 2D corrector=true (0x40|0x10)
  } else
  {
    if (!_i2c->writeByte(MAX32660_SLV_ADDR, CALIBRATION_REQUEST, 0x20)) return false;                                                                 // Assert DHI Reset-true
    delay(100);
    if (!_i2c->writeByte(MAX32660_SLV_ADDR, CALIBRATION_REQUEST, 0x10)) return false;                                                                 //Assert DHI Enable=true
  }
  return true;
}

bool USFSMAX::Retreive_cfg()
{
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, COPRO_CFG_DATA0, 30, &cfg_buff[0])) return false;
  delay(100);
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, COPRO_CFG_DATA1, (sizeof(CoProcessorConfig_t) - 30), &cfg_buff[30])) return false;
  memcpy(&Cfg[_sensornum + 1], cfg_buff, sizeof(CoProcessorConfig_t));
  return true;
}

bool USFSMAX::Retreive_full_accelcal()
{
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, ACCEL_CAL_DATA0, 30, &AccelCal_buff[0])) return false;
  delay(100);
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, ACCEL_CAL_DATA1, (sizeof(full_adv_cal_t) - 30), &AccelCal_buff[30])) return false;
  memcpy(&accelcal[_sensornum], AccelCal_buff, sizeof(full_adv_cal_t));
  return true;
}

void USFSMAX::Upload_full_accelcal(full_adv_cal_t Cal)
{
  // Future functionality
}

bool USFSMAX::Retreive_ellip_magcal()
{
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, ELLIP_MAG_CAL_DATA0, 30, &EllipMagCal_buff[0])) return false;
  delay(100);
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, ELLIP_MAG_CAL_DATA1, (sizeof(full_adv_cal_t) - 30), &EllipMagCal_buff[30])) return false;
  memcpy(&ellipsoid_magcal[_sensornum], EllipMagCal_buff, sizeof(full_adv_cal_t));
  return true;
}

void USFSMAX::Upload_ellip_magcal(full_adv_cal_t Cal)
{
  // Future functionality
}

bool USFSMAX::Retreive_final_magcal()
{
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, FINE_MAG_CAL_DATA0, 30, &FineMagCal_buff[0])) return false;
  delay(100);
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, FINE_MAG_CAL_DATA1, (sizeof(full_adv_cal_t) - 30), &FineMagCal_buff[30])) return false;
  memcpy(&final_magcal[_sensornum], FineMagCal_buff, sizeof(full_adv_cal_t));
  return true;
}

void USFSMAX::Upload_final_magcal(full_adv_cal_t Cal)
{
  // Future functionality
}

bool USFSMAX::Retreive_full_gyrocal()
{
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, GYRO_CAL_DATA0, 30, &GyroCal_buff[0])) return false;
  delay(100);
  if (!_i2c->readBytes(MAX32660_SLV_ADDR, GYRO_CAL_DATA1, (sizeof(full_adv_cal_t) - 30), &GyroCal_buff[30])) return false;
  memcpy(&gyrocal[_sensornum], GyroCal_buff, sizeof(full_adv_cal_t));
  return true;
}

void USFSMAX::Upload_full_gyrocal(full_adv_cal_t Cal)
{
  // Future functionality
}

float USFSMAX::uint32_reg_to_float (uint8_t *buf)
{
  union
  {
    uint32_t ui32;
    float f;
  } u;

  u.ui32 = (((uint32_t)buf[0]) +
           (((uint32_t)buf[1]) <<  8) +
           (((uint32_t)buf[2]) << 16) +
           (((uint32_t)buf[3]) << 24));
  return u.f;
}


// Read the status byte used to track a pending gyro calibration.
bool USFSMAX::readCalibrationStatus(uint8_t& status)
{
  return _i2c->readByte(MAX32660_SLV_ADDR, CALIBRATION_STATUS, &status);
}


// Read the pending sensor data-ready flags. Reading acknowledges the flags.
bool USFSMAX::readDataReadyStatus(uint8_t& status)
{
  return _i2c->readByte(MAX32660_SLV_ADDR, COMBO_DRDY_STAT, &status);
}


// Read the coprocessor firmware ID for the capture metadata.
bool USFSMAX::readFirmwareId(uint8_t& id)
{
  return _i2c->readByte(MAX32660_SLV_ADDR, FIRMWARE_ID, &id);
}
