/*!
 *  @file BNO08X.cpp
 *
 *  @mainpage Adafruit BNO08x 9-DOF Orientation IMU Fusion Breakout
 *
 *  @section intro_sec Introduction
 *
 * 	I2C Driver for the Library for the BNO08x 9-DOF Orientation IMU Fusion
 * Breakout
 *
 * 	This is a library for the Adafruit BNO08x breakout:
 * 	https://www.adafruit.com/product/4754
 *
 * 	Adafruit invests time and resources providing this open source code,
 *  please support Adafruit and open-source hardware by purchasing products from
 * 	Adafruit!
 *
 *  @section dependencies Dependencies
 *  This library depends on the Adafruit BusIO library
 *
 *  This library depends on the Adafruit Unified Sensor library
 *
 *  @section author Author
 *
 *  Bryan Siepert for Adafruit Industries
 *
 * 	@section license License
 *
 * 	BSD (see license.txt)
 *
 * 	@section  HISTORY
 *
 *     v1.0 - First release
 */



#include "BNO08X.h"
#include <iostream>

static Serial *uart_dev = NULL;

static sh2_SensorValue_t *_sensor_value = NULL;
static bool _reset_occurred = false;


static int uarthal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len);
static int uarthal_read(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len,
                        uint32_t *t_us);
static void uarthal_close(sh2_Hal_t *self);
static int uarthal_open(sh2_Hal_t *self);

static uint32_t hal_getTimeUs(sh2_Hal_t *self);
static void hal_callback(void *cookie, sh2_AsyncEvent_t *pEvent);
static void sensorHandler(void *cookie, sh2_SensorEvent_t *pEvent);
// static void hal_hardwareReset(void);
static void softReset(void);

/**
 * @brief Construct a new BNO08X::BNO08X object
 *
 */

/**
 * @brief Construct a new BNO08X::BNO08X object
 *
 * @param reset_pin The arduino pin # connected to the BNO Reset pin
 */

BNO08X::BNO08X(void) {
  
}

/**
 * @brief Destroy the BNO08X::BNO08X object
 *
 */
BNO08X::~BNO08X(void) {
  uart_dev->closeSerial();
  // if (temp_sensor)
  //   delete temp_sensor;
}


/**
 *  @brief  Sets up the hardware and initializes UART
 *
 * @param serial Pointer to Stream (HardwareSerial/SoftwareSerial) interface
 * @param sensor_id
 *            The user-defined ID to differentiate different sensors
 * @return  true if initialization was successful, otherwise false.
 */
bool BNO08X::begin_UART(Serial *serial, int32_t sensor_id) {
  uart_dev = serial;

  _HAL.open = uarthal_open;
  _HAL.close = uarthal_close;
  _HAL.read = uarthal_read;
  _HAL.write = uarthal_write;
  _HAL.getTimeUs = hal_getTimeUs;

  return _init(sensor_id);
}

/*!  @brief Initializer for post i2c/spi init
 *   @param sensor_id Optional unique ID for the sensor set
 *   @returns True if chip identified and initialized
 */
bool BNO08X::_init(int32_t sensor_id) {
  int status;

  // Open SH2 interface (also registers non-sensor event handler.)
  // printf("sh2_1\n");
  status = sh2_open(&_HAL, hal_callback, NULL);
  if (status != SH2_OK) {
    return false;
  }
  // sleep(1);
  // Check connection partially by getting the product id's
  memset(&prodIds, 0, sizeof(prodIds));
  status = sh2_getProdIds(&prodIds);
  if (status != SH2_OK) {
    return false;
  }
  // Register sensor listener
  sh2_setSensorCallback(sensorHandler, NULL);

  return true;
}

/**
 * @brief Reset the device using the Reset pin
 *
 */
// void BNO08X::hardwareReset(void) { hal_hardwareReset(); }

/**
 * @brief Check if a reset has occured
 *
 * @return true: a reset has occured false: no reset has occoured
 */
bool BNO08X::wasReset(void) {
  bool x = _reset_occurred;
  _reset_occurred = false;

  return x;
}

/**
 * @brief Fill the given sensor value object with a new report
 *
 * @param value Pointer to an sh2_SensorValue_t struct to fil
 * @return true: The report object was filled with a new report
 * @return false: No new report available to fill
 */
int BNO08X::getSensorEvent(sh2_SensorValue_t *value) {
  _sensor_value = value;

  value->timestamp = 0;
  int status = sh2_service();
  if (status<0) return status;
  if (value->timestamp == 0 && value->sensorId != SH2_GYRO_INTEGRATED_RV) {
    // no new events
    return false;
  }
  return true;
}

/**
 * @brief Enable the given report type
 *
 * @param sensorId The report ID to enable
 * @param interval_us The update interval for reports to be generated, in
 * microseconds
 * @return true: success false: failure
 */
bool BNO08X::enableReport(sh2_SensorId_t sensorId,
                                   uint32_t interval_us) {
  static sh2_SensorConfig_t config;

  // These sensor options are disabled or not used in most cases
  config.changeSensitivityEnabled = false;
  config.wakeupEnabled = false;
  config.changeSensitivityRelative = false;
  config.alwaysOnEnabled = false;
  config.changeSensitivity = 0;
  config.batchInterval_us = 0;
  config.sensorSpecific = 0;

  config.reportInterval_us = interval_us;
  int status = sh2_setSensorConfig(sensorId, &config);

  if (status != SH2_OK) {
    return false;
  }

  return true;
}
/**************************************** UART interface
 * ***********************************************************/



static int uarthal_open(sh2_Hal_t *self) {
  while(uart_dev->availableBytes())
  {
    uint8_t a;
    uart_dev->readBytes(&a,1);
    std::this_thread::yield();
  }
  softReset();
  return 0;
}

static void softReset(void)
{
  uint8_t softreset_pkt[] = {0x7E, 1, 5, 0, 1, 0, 1, 0x7E};
  for (int i = 0; i < sizeof(softreset_pkt); i++) {
    uart_dev->writeByte(softreset_pkt[i]);
    usleep(1000);
  }
}


static void uarthal_close(sh2_Hal_t *self) {
  // Serial.println("UART HAL close");
  uart_dev->closeSerial();
}

static int uarthal_read(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len,
                        uint32_t *t_us) {
  uint8_t c;
  uint16_t packet_size = 0;
  // read packet start
  clock_t t_start = clock();
  while (1) {
    std::this_thread::yield();

    if (!uart_dev->availableBytes()) {
      if (((float)(clock()-t_start))/CLOCKS_PER_SEC > 1 ) return -1;
      continue;
    }
    if (!uart_dev->readBytes(&c,1))  return -1; // if not read return -1
    // std::cout<<std::hex<<c<<"\n";
    if (c == 0x7E) {
      break;
    }
  }

  // read protocol id
  while (uart_dev->availableBytes() < 2) {
    std::this_thread::yield();
  }
  uart_dev->readBytes(&c,1);
  // Serial.print(c, HEX); Serial.print(", ");
  if (c == 0x7E) {
    uart_dev->readBytes(&c,1);
    // Serial.print(c, HEX); Serial.print(", ");
    if (c != 0x01) {
      return 0;
    }
  } else if (c != 0x01) {
    return 0;
  }
  t_start = clock();
  while (true) {
    std::this_thread::yield();
    if (!uart_dev->availableBytes()) {
      if (((float)(clock()-t_start))/CLOCKS_PER_SEC > 1 ) return -1;
      continue;
    }
    if (!uart_dev->readBytes(&c,1))  return -1;
    // Serial.print(c, HEX); Serial.print(", ");
    if (c == 0x7E) {
      break;
    }
    if (c == 0x7D) {
      // escape!
      while (!uart_dev->availableBytes()) {
        continue;
      }
      if (!uart_dev->readBytes(&c,1))  return -1;
      c ^= 0x20;
    }
    pBuffer[packet_size] = c;
    packet_size++;
  }


  // Serial.print("Read UART packet size: ");
  // Serial.println(packet_size);
  // printf("pack_size: %d\n",packet_size);
  // for (int i=0; i<packet_size; i++) {
  //  printf("%d",pBuffer[i]);
  //  printf(",");
  // std::cout<<int(pBuffer[i])<<",";
  //   if (i % 16 == 15) std::cout<<std::endl;
  // }
  // std::cout<<std::endl;
  // printf("\n");
  // Serial.println();
  return packet_size;
}

static int uarthal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len) {
  uint8_t c;

  // Serial.print("UART HAL write packet size: ");
  // Serial.println(len);

  // start byte
  uart_dev->writeByte(0x7E);
  usleep(1000);
  // protocol id
  uart_dev->writeByte(0x01);
  usleep(1000);

  for (int i = 0; i < len; i++) {
    c = pBuffer[i];
    if ((c == 0x7E) || (c == 0x7D)) {
      uart_dev->writeByte(0x7D); // control
      usleep(1000);
      c ^= 0x20;
    }
    uart_dev->writeByte(c);
    usleep(1000);
  }
  // end byte
  uart_dev->writeByte(0x7E);

  return len;
}


/**************************************** HAL interface
 * ***********************************************************/

static uint32_t hal_getTimeUs(sh2_Hal_t *self) {
  uint32_t t = clock();
  // Serial.printf("I2C HAL get time: %d\n", t);
  return t;
}

static void hal_callback(void *cookie, sh2_AsyncEvent_t *pEvent) {
  // If we see a reset, set a flag so that sensors will be reconfigured.
  if (pEvent->eventId == SH2_RESET) {
    // Serial.println("Reset!");
    _reset_occurred = true;
  }
}

// Handle sensor events.
static void sensorHandler(void *cookie, sh2_SensorEvent_t *event) {
  int rc;

  // Serial.println("Got an event!");

  rc = sh2_decodeSensorEvent(_sensor_value, event);
  if (rc != SH2_OK) {
    std::cout<<"BNO08x - Error decoding sensor event"<<std::endl;
    _sensor_value->timestamp = 0;
    return;
  }
}
