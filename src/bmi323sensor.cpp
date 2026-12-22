// bmi323sensor.cpp
//
// This file is part of the VSCP (https://www.vscp.org)
//
// The MIT License (MIT)
//
// Copyright © 2000-2026 Ake Hedman and contributors, the VSCP Project
// <info@vscp.org>
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
// ----------------------------------------------------------------------------
//
//  The chip file of the BMI323 driver: the BMI323 with Bosch's BMI3XY
//  Sensor API (github.com/boschsensortec/BMI3XY_SensorAPI), and its
//  simulated sensor. See imusensor.h.
//
//  The BMI323's registers are 16 bits wide (LSB first). A read gives dummy
//  bytes first: two on I2C, one on SPI.
//

#include <cmath>
#include <vector>

#include <stdio.h>
#include <string.h>

#include "bmi323.h"
#include "imusensor.h"

#define BMI323_CHIP 1 // The driver's only chip

// Temperature: 23 °C + value / 512, 0x8000 when there is none
#define BMI323_TEMPERATURE_INVALID (-32768)

// The value the Bosch API writes to FEATURE_IO2 before it starts the
// feature engine
#define BMI323_FEATURE_IO2_START 0x012C

static const int g_accelRanges[] = { 2, 4, 8, 16 };

// A description of a Bosch API error
static std::string
fmtError(const char *what, int8_t rslt)
{
  switch (rslt) {
    case BMI3_E_COM_FAIL:
      return IMU_NO_ANSWER;
    case BMI3_E_DEV_NOT_FOUND:
      return "is not a BMI323";
    case BMI3_E_FEATURE_ENGINE_STATUS:
      return "did not start its feature engine";
    case BMI3_E_ACC_INVALID_CFG:
    case BMI3_E_GYRO_INVALID_CFG:
      return "refused the data rate, filter or range";
    default: {
      char buf[80];
      snprintf(buf, sizeof(buf), "failed in the %s (Bosch API error %d)", what, rslt);
      return buf;
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// CBmi323
//

class CBmi323 : public CImu {

public:
  CBmi323(void)
    : CImu(BMI323_CHIP)
  {
    memset(&m_dev, 0, sizeof(m_dev));
    memset(m_simWords, 0, sizeof(m_simWords));
  }

  bool init(const imu_settings_t &settings, std::string &errmsg);
  bool readData(imu_data_t &data);

  /*!
    @brief Read the chip id (the low byte of register 0) without the Bosch
      API
    @return true if the chip answered
  */
  bool readChipId(uint8_t &id);

protected:
  void simReset(void);
  void simData(int bus);
  void simRead(int bus, uint8_t reg, uint8_t *pdata, uint32_t len);
  void simWrite(int bus, uint8_t reg, const uint8_t *pdata, uint32_t len);

private:
  // The bus functions of the Bosch API (intf_ptr is the sensor)
  static BMI3_INTF_RET_TYPE apiRead(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf_ptr);
  static BMI3_INTF_RET_TYPE apiWrite(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf_ptr);
  static void apiDelay(uint32_t period, void *intf_ptr);

  /*!
    @brief Simulated sensor: a register was written
  */
  void simWriteWord(uint8_t reg, uint16_t value);

  struct bmi3_dev m_dev; // The Bosch API's device

  uint16_t m_simWords[128]; // Simulated sensor: the registers
};

///////////////////////////////////////////////////////////////////////////////
// Chip information
//

bool
CImu::chipFromName(const std::string &name, int &chip)
{
  std::string lower;
  for (char c : name) {
    lower += static_cast<char>(tolower(static_cast<unsigned char>(c)));
  }
  if ("auto" == lower) {
    chip = IMU_CHIP_AUTO;
    return true;
  }
  if ("bmi323" == lower) {
    chip = BMI323_CHIP;
    return true;
  }
  return false;
}

const char *
CImu::chipName(int chip)
{
  return (BMI323_CHIP == chip) ? "BMI323" : "unknown chip";
}

const char *
CImu::chipNames(void)
{
  return "auto or bmi323";
}

const char *
CImu::chipList(void)
{
  return "BMI323";
}

bool
CImu::isValidAccelRange(int range)
{
  for (int r : g_accelRanges) {
    if (r == range) {
      return true;
    }
  }
  return false;
}

const char *
CImu::accelRanges(void)
{
  return "2, 4, 8 or 16";
}

uint8_t
CImu::defaultAddress(int /*chip*/)
{
  return BMI3_ADDR_I2C_PRIM;
}

uint8_t
CImu::defaultGyroAddress(int /*chip*/)
{
  return 0;
}

bool
CImu::hasGyroBus(void)
{
  return false;
}

std::vector<std::pair<uint8_t, uint8_t>>
CImu::autodetectAddresses(void)
{
  return { { BMI3_ADDR_I2C_PRIM, 0 }, { BMI3_ADDR_I2C_SEC, 0 } };
}

CImu *
CImu::newChip(int /*chip*/)
{
  return new CBmi323();
}

int
CImu::simDefaultChip(void)
{
  return BMI323_CHIP;
}

bool
CImu::probe(const imu_where_t &where, uint32_t spiSpeed, int &chip, uint8_t &id, std::string &errmsg)
{
  CBmi323 sensor;
  chip = IMU_CHIP_AUTO;
  if (!sensor.openBus(where, spiSpeed, errmsg)) {
    return false;
  }
  if (!sensor.readChipId(id)) {
    errmsg = IMU_NO_ANSWER;
    return false;
  }
  if ((BMI323_CHIP_ID & 0xFF) == id) {
    chip = BMI323_CHIP;
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// Bus functions of the Bosch API
//

BMI3_INTF_RET_TYPE
CBmi323::apiRead(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf_ptr)
{
  CBmi323 *p = static_cast<CBmi323 *>(intf_ptr);
  return (NULL == p) ? -1 : p->busRead(IMU_BUS_MAIN, reg, pdata, len);
}

BMI3_INTF_RET_TYPE
CBmi323::apiWrite(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf_ptr)
{
  CBmi323 *p = static_cast<CBmi323 *>(intf_ptr);
  return (NULL == p) ? -1 : p->busWrite(IMU_BUS_MAIN, reg, pdata, len);
}

void
CBmi323::apiDelay(uint32_t period, void *intf_ptr)
{
  CBmi323 *p = static_cast<CBmi323 *>(intf_ptr);
  if (NULL != p) {
    p->busDelayUs(period);
  }
}

///////////////////////////////////////////////////////////////////////////////
// readChipId
//

bool
CBmi323::readChipId(uint8_t &id)
{
  id             = 0;
  uint8_t buf[4] = { 0, 0, 0, 0 };
  if (isSpi()) {
    // A rising edge of the chip select puts the chip in SPI mode: a first
    // read. On SPI a read gives one dummy byte first.
    busRead(IMU_BUS_MAIN, 0x80 | BMI3_REG_CHIP_ID, buf, 3);
    if (0 != busRead(IMU_BUS_MAIN, 0x80 | BMI3_REG_CHIP_ID, buf, 3)) {
      return false;
    }
    id = buf[1];
    return true;
  }
  // On I2C two dummy bytes
  if (0 != busRead(IMU_BUS_MAIN, BMI3_REG_CHIP_ID, buf, 4)) {
    return false;
  }
  id = buf[2];
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// init
//

bool
CBmi323::init(const imu_settings_t &settings, std::string &errmsg)
{
  m_bInitialized = false;
  if (!m_bOpen) {
    errmsg = "is not open";
    return false;
  }

  uint8_t id = 0;
  if (!readChipId(id)) {
    errmsg = IMU_NO_ANSWER;
    return false;
  }
  if ((BMI323_CHIP_ID & 0xFF) != id) {
    char buf[80];
    snprintf(buf, sizeof(buf), "chip id is 0x%02X, not 0x%02X: not a BMI323", id, BMI323_CHIP_ID & 0xFF);
    errmsg = buf;
    return false;
  }

  memset(&m_dev, 0, sizeof(m_dev));
  m_dev.intf     = isSpi() ? BMI3_SPI_INTF : BMI3_I2C_INTF;
  m_dev.intf_ptr = this;
  m_dev.read     = apiRead;
  m_dev.write    = apiWrite;
  m_dev.delay_us = apiDelay;

  // Resets the chip, starts its feature engine and checks the chip id
  int8_t rslt = bmi323_init(&m_dev);
  if (BMI323_OK != rslt) {
    errmsg = fmtError("init", rslt);
    return false;
  }

  // 100 Hz, filter at half the rate, high performance
  int range = pickRange(settings.accelRange, g_accelRanges, 4);
  struct bmi3_sens_config config[2];
  memset(config, 0, sizeof(config));
  config[0].type = BMI323_ACCEL;
  config[1].type = BMI323_GYRO;
  rslt           = bmi323_get_sensor_config(config, 2, &m_dev);
  if (BMI323_OK != rslt) {
    errmsg = fmtError("configuration", rslt);
    return false;
  }
  config[0].cfg.acc.odr      = BMI3_ACC_ODR_100HZ;
  config[0].cfg.acc.bwp      = BMI3_ACC_BW_ODR_HALF;
  config[0].cfg.acc.avg_num  = BMI3_ACC_AVG1;
  config[0].cfg.acc.acc_mode = BMI3_ACC_MODE_HIGH_PERF;
  config[0].cfg.acc.range    = (2 == range)   ? BMI3_ACC_RANGE_2G
                               : (4 == range) ? BMI3_ACC_RANGE_4G
                               : (8 == range) ? BMI3_ACC_RANGE_8G
                                              : BMI3_ACC_RANGE_16G;
  config[1].cfg.gyr.odr      = BMI3_GYR_ODR_100HZ;
  config[1].cfg.gyr.bwp      = BMI3_GYR_BW_ODR_HALF;
  config[1].cfg.gyr.avg_num  = BMI3_GYR_AVG1;
  config[1].cfg.gyr.gyr_mode = BMI3_GYR_MODE_HIGH_PERF;
  config[1].cfg.gyr.range    = (125 == settings.gyroRange)    ? BMI3_GYR_RANGE_125DPS
                               : (250 == settings.gyroRange)  ? BMI3_GYR_RANGE_250DPS
                               : (500 == settings.gyroRange)  ? BMI3_GYR_RANGE_500DPS
                               : (1000 == settings.gyroRange) ? BMI3_GYR_RANGE_1000DPS
                                                              : BMI3_GYR_RANGE_2000DPS;
  rslt                       = bmi323_set_sensor_config(config, 2, &m_dev);
  if (BMI323_OK != rslt) {
    errmsg = fmtError("configuration", rslt);
    return false;
  }

  m_settings            = settings;
  m_settings.accelRange = range;
  m_settings.gyroRange  = isValidGyroRange(settings.gyroRange) ? settings.gyroRange : 2000;
  m_bInitialized        = true;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// readData
//

bool
CBmi323::readData(imu_data_t &data)
{
  memset(&data, 0, sizeof(data));
  if (!m_bInitialized) {
    return false;
  }

  // A chip that has been reset (a power dip) has its accelerometer and
  // gyroscope off, and must be set up again
  uint8_t conf[4] = { 0, 0, 0, 0 };
  if ((BMI323_OK != bmi323_get_regs(BMI3_REG_ACC_CONF, conf, 4, &m_dev)) ||
      (0 == ((conf[1] << 8) & BMI3_ACC_MODE_MASK)) || (0 == ((conf[3] << 8) & BMI3_GYR_MODE_MASK))) {
    return false;
  }

  struct bmi3_sensor_data sd[3];
  memset(sd, 0, sizeof(sd));
  sd[0].type = BMI323_ACCEL;
  sd[1].type = BMI323_GYRO;
  sd[2].type = BMI323_TEMP;
  if (BMI323_OK != bmi323_get_sensor_data(sd, 3, &m_dev)) {
    return false;
  }
  double a = m_settings.accelRange * IMU_G / 32768.0;
  double g = m_settings.gyroRange / 32768.0;
  data.ax  = sd[0].sens_data.acc.x * a;
  data.ay  = sd[0].sens_data.acc.y * a;
  data.az  = sd[0].sens_data.acc.z * a;
  data.gx  = sd[1].sens_data.gyr.x * g;
  data.gy  = sd[1].sens_data.gyr.y * g;
  data.gz  = sd[1].sens_data.gyr.z * g;

  int16_t raw = static_cast<int16_t>(sd[2].sens_data.temp.temp_data);
  if (BMI323_TEMPERATURE_INVALID != raw) {
    data.bTemperature = true;
    data.temperature  = 23.0 + raw / 512.0;
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// Simulated sensor
//
// 16-bit registers: the chip id, the data and temperature registers, the
// configuration registers, the feature engine's start (FEATURE_IO2,
// FEATURE_IO_STATUS, FEATURE_CTRL and its status in FEATURE_IO1), the
// feature data port and the command register. A read gives two dummy
// bytes first, as on I2C.
//

void
CBmi323::simReset(void)
{
  memset(m_simWords, 0, sizeof(m_simWords));
  m_simWords[BMI3_REG_CHIP_ID]  = BMI323_CHIP_ID;
  m_simWords[BMI3_REG_ACC_CONF] = 0x0028; // Off, 100 Hz, 8 g
  m_simWords[BMI3_REG_GYR_CONF] = 0x0048; // Off, 100 Hz, 2000 °/s
}

void
CBmi323::simWriteWord(uint8_t reg, uint16_t value)
{
  if (reg >= 128) {
    return;
  }
  switch (reg) {
    case BMI3_REG_CMD:
      if (BMI3_CMD_SOFT_RESET == value) {
        simReset();
      }
      return;
    case BMI3_REG_FEATURE_CTRL:
      m_simWords[reg] = value;
      // The feature engine starts if it was set up the way Bosch says
      if ((value & 1) && (BMI323_FEATURE_IO2_START == m_simWords[BMI3_REG_FEATURE_IO2])) {
        m_simWords[BMI3_REG_FEATURE_IO1] = BMI3_FEATURE_ENGINE_ENABLE_MASK;
      }
      return;
    case BMI3_REG_FEATURE_DATA_TX:
      return; // The feature engine's settings: not simulated
    default:
      break;
  }
  // The data and status registers are read only
  if ((reg >= BMI3_REG_FEATURE_IO0) && (BMI3_REG_FEATURE_IO1 != reg)) {
    m_simWords[reg] = value;
  }
}

void
CBmi323::simWrite(int /*bus*/, uint8_t reg, const uint8_t *pdata, uint32_t len)
{
  // Two bytes (LSB first) per register. FEATURE_DATA_TX is a data port.
  uint8_t r = reg;
  for (uint32_t i = 0; i + 1 < len; i += 2) {
    simWriteWord(r, static_cast<uint16_t>(pdata[i] | (pdata[i + 1] << 8)));
    if (BMI3_REG_FEATURE_DATA_TX != r) {
      r++;
    }
  }
}

void
CBmi323::simRead(int bus, uint8_t reg, uint8_t *pdata, uint32_t len)
{
  simData(bus);
  // Two dummy bytes, then the registers from reg
  for (uint32_t i = 0; i < len; i++) {
    if (i < 2) {
      pdata[i] = 0;
      continue;
    }
    uint32_t w = reg + (i - 2) / 2;
    uint16_t v = (w < 128) ? m_simWords[w] : 0;
    pdata[i]   = static_cast<uint8_t>(((i - 2) & 1) ? (v >> 8) : (v & 0xFF));
  }
}

void
CBmi323::simData(int /*bus*/)
{
  uint16_t acc   = m_simWords[BMI3_REG_ACC_CONF];
  uint16_t gyr   = m_simWords[BMI3_REG_GYR_CONF];
  bool accelOn   = (0 != (acc & BMI3_ACC_MODE_MASK));
  bool gyroOn    = (0 != (gyr & BMI3_GYR_MODE_MASK));
  int accelRange = 2 << ((acc & BMI3_ACC_RANGE_MASK) >> BMI3_ACC_RANGE_POS & 0x03);
  int gyroRange  = 125 << (((gyr & BMI3_GYR_RANGE_MASK) >> BMI3_GYR_RANGE_POS) % 5);

  for (int i = 0; i < 3; i++) {
    m_simWords[BMI3_REG_ACC_DATA_X + i] =
      static_cast<uint16_t>(accelOn ? simCounts(m_simAccel[i], accelRange, 16) : 0x8000);
    m_simWords[BMI3_REG_GYR_DATA_X + i] =
      static_cast<uint16_t>(gyroOn ? simCounts(m_simGyro[i], gyroRange, 16) : 0x8000);
  }
  m_simWords[BMI3_REG_TEMP_DATA] =
    static_cast<uint16_t>((accelOn || gyroOn) ? lround((m_simTemperature - 23.0) * 512.0) : 0x8000);
}
