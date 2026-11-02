#include "bluetooth_handling.hpp"
#include "config.h"
#include "sensors.h"
#include "display_handling.hpp"
#include "hmac.hpp"
#include "control_protocol.h"
#include "ble_encoding.h"

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <atomic>
#include <cstring>
#include <limits>

namespace {
unsigned long lastBleUpdate = 0;
std::atomic<bool> deviceConnected{false};
HmacValidator validator;
QueueHandle_t commandQueue = nullptr;
BLECharacteristic saltChar(BLE_SALT_CHAR_UUID,
  BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic commandChar(BLE_COMMAND_CHAR_UUID,
  BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE |
  BLECharacteristic::PROPERTY_NOTIFY);

void publishResult(uint8_t command, ControlResult result)
{
  uint8_t response[] = {command, static_cast<uint8_t>(result)};
  commandChar.setValue(response, sizeof(response));
  if (deviceConnected.load()) commandChar.notify();
}

class CommandCallbacks : public BLECharacteristicCallbacks
{
  void onWrite(BLECharacteristic *characteristic) override
  {
    // Copy before publishing any response to this same characteristic.
    const std::string packet = characteristic->getValue();
    const auto *bytes = reinterpret_cast<const uint8_t *>(packet.data());
    const uint8_t opcode = packet.empty() ? 0 : bytes[0];
    if (!validator.ready() || !commandQueue)
    {
      publishResult(opcode, ControlResult::Disabled);
      return;
    }
    PendingCommand command;
    if (packet.size() < HmacValidator::HashSize + 2 ||
        packet.size() > HmacValidator::HashSize + 3 ||
        !parseControlCommand(bytes, packet.size() - HmacValidator::HashSize, command))
    {
      publishResult(opcode, ControlResult::InvalidCommand);
      return;
    }
    if (!validator.verifyCommand(bytes, packet.size()))
    {
      publishResult(opcode, ControlResult::AuthenticationFailed);
      return;
    }
    // Only the BLE callback uses the reusable HMAC context and rotates salt.
    saltChar.setValue(const_cast<uint8_t *>(validator.salt()), HmacValidator::HashSize);
    saltChar.notify();
    if (xQueueSend(commandQueue, &command, 0) != pdTRUE)
      publishResult(opcode, ControlResult::Busy);
  }
};
CommandCallbacks commandCallbacks;
// BMP
BLECharacteristic bmpTemperatureCelsiusCharr("2A1F", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic bmpTemperatureCharr("2A6E", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic bmpPresureCharr("2A6D", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
// SCD30
BLECharacteristic scdTemperatureCelsiusCharr("2A1F", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic scdTemperatureCharr("2A6E", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic scdCo2ConcentrationCharr("2B8C", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic scdHumidityCharr("2A6F", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
// PMSA003
BLECharacteristic pmsPM1_0Charr("2BD5", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic pmsPM2_5Charr("2BD6", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic pmsPM10_0Charr("2BD7", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
// normal concentration
BLECharacteristic pmsN0_3Charr("b884812d-094f-4c0d-8ff0-f530f5ed7208", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic pmsN0_5Charr("517b441e-2d87-41cb-ae81-625ef34c2e49", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic pmsN1_0Charr("3402d95f-317c-4915-9efd-f73d13ef9b2c", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic pmsN2_5Charr("553ff836-97d2-4b6c-93ff-4abf7b00112f", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic pmsN5_0Charr("bc97c96c-072f-4b09-aa01-0deae4eb9a26", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
BLECharacteristic pmsN10_0Charr("058d6250-21a7-469d-ab7f-f3fe260388a2", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);

BLECharacteristic sensorStatusChar(BLE_SENSOR_STATUS_CHAR_UUID,
  BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);

struct SensorCharacteristic
{
  BLECharacteristic *value;
  uint8_t requiredStatus; // Retained values notify only while their sensor is valid.
};
SensorCharacteristic sensorCharacteristics[] = {
  {&sensorStatusChar, 0},
  {&bmpPresureCharr, 0},
  {&bmpTemperatureCelsiusCharr, 1},
  {&scdCo2ConcentrationCharr, 0},
  {&scdTemperatureCharr, 0},
  {&scdHumidityCharr, 0},
  {&pmsPM1_0Charr, 4},
  {&pmsPM2_5Charr, 4},
  {&pmsPM10_0Charr, 4},
  {&pmsN0_3Charr, 4},
  {&pmsN0_5Charr, 4},
  {&pmsN1_0Charr, 4},
  {&pmsN2_5Charr, 4},
  {&pmsN5_0Charr, 4},
  {&pmsN10_0Charr, 4}
};

BLEServer *pServer;
BLEService *pService;
BLEAdvertising *pAdvertising;



class MyServerCallbacks : public BLEServerCallbacks
{
  void onConnect(BLEServer *pServer) override
  {
    deviceConnected = true;
    Serial.println("***** Connect");
  }
  void onDisconnect(BLEServer *pServer) override
  {
    Serial.println("***** Disconnect");
    deviceConnected = false;
    BLEDevice::startAdvertising();
  }
};
MyServerCallbacks bleCallbacks;


} // namespace

void initBLE()
{
  BLEDevice::init("Air Quality Monitor");
  const bool mtuReady = BLEDevice::setMTU(BLE_ATT_MTU) == ESP_OK;
  if (!mtuReady) Serial.println("BLE MTU configuration failed; controls disabled");
  commandQueue = xQueueCreate(4, sizeof(PendingCommand));
  const bool authenticatedControls = mtuReady && commandQueue &&
    validator.begin(reinterpret_cast<const uint8_t *>(BLE_SECRET_KEY), strlen(BLE_SECRET_KEY));
  if (!authenticatedControls)
    Serial.println("BLE controls disabled: configure BLE_SECRET_KEY or check initialization");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(&bleCallbacks);
  // bmp
  BLEUUID ServiceUuid = BLEUUID(SERVICE_UUID);
  pService = pServer->createService(ServiceUuid, 50, 0);
  for (const auto &sensor : sensorCharacteristics)
  {
    sensor.value->addDescriptor(new BLE2902());
    pService->addCharacteristic(sensor.value);
  }

  pService->start();

  BLEService *controlService = pServer->createService(BLEUUID(BLE_CONTROL_SERVICE_UUID));
  saltChar.addDescriptor(new BLE2902());
  commandChar.addDescriptor(new BLE2902());
  commandChar.setCallbacks(&commandCallbacks);
  if (authenticatedControls)
    saltChar.setValue(const_cast<uint8_t *>(validator.salt()), HmacValidator::HashSize);
  uint8_t initialStatus[] = {0, static_cast<uint8_t>(authenticatedControls ?
    ControlResult::Ok : ControlResult::Disabled)};
  commandChar.setValue(initialStatus, sizeof(initialStatus));
  controlService->addCharacteristic(&saltChar);
  controlService->addCharacteristic(&commandChar);
  controlService->start();

  pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setAdvertisementType(ADV_TYPE_IND);
  pAdvertising->setScanResponse(true); // was true
  pAdvertising->setMinPreferred(0x06); // functions that help with iPhone connections issue
  pAdvertising->setMaxPreferred(0x12);
  pAdvertising->setAppearance(0x0542);

  uint8_t initialSensorStatus = 0;
  sensorStatusChar.setValue(&initialSensorStatus, 1);
  BLEDevice::startAdvertising();
}

bool bleDeviceConnected() { return deviceConnected.load(); }

void processBLECommands()
{
  if (!commandQueue) return;
  PendingCommand command;
  // Bound each tick so incoming writes cannot starve sensors and the UI.
  for (unsigned count = 0; count < 4 && xQueueReceive(commandQueue, &command, 0) == pdTRUE; ++count)
  {
    ControlResult result = ControlResult::Ok;
    if (displayCalibrationActive())
    {
      publishResult(static_cast<uint8_t>(command.command), ControlResult::Busy);
      continue;
    }
    switch (command.command)
    {
    case ControlCommand::DisplayAlwaysOn:
      setDisplayAlwaysOn(command.value != 0);
      break;
    case ControlCommand::DisplayMenu:
      setDisplayMenu(command.value);
      break;
    case ControlCommand::AutoCalibration:
      if (!scd30.selfCalibrationEnabled(command.value != 0))
        result = ControlResult::SensorError;
      break;
    case ControlCommand::ForceCalibration:
      if (!scd30.forceRecalibrationWithReference(command.value))
        result = ControlResult::SensorError;
      break;
    default:
      result = ControlResult::InvalidCommand;
      break;
    }
    publishResult(static_cast<uint8_t>(command.command), result);
  }
}

void updateBLEValues()
{
  if ((millis() - lastBleUpdate) > 10000)
  {
    lastBleUpdate = millis();
    const bool bmpValid = bmpDataValid(), scdValid = scdDataValid(), pmsValid = pmsDataValid();
    uint8_t status = sensorDataStatus();
    sensorStatusChar.setValue(&status, 1);
    if (bmpValid)
    {
      int temperature = std::lround(bmpTemp * 10);
      bmpTemperatureCelsiusCharr.setValue(temperature);
    }
    uint32_t pressure = bmpValid ? static_cast<uint32_t>(bmpPressure) * 10u : UINT32_MAX;
    bmpPresureCharr.setValue(pressure);

    const float unknown = std::numeric_limits<float>::quiet_NaN();
    auto temperature = encodeTemperature(scdValid ? scd30.temperature : unknown);
    scdTemperatureCharr.setValue(temperature.data(), temperature.size());
    auto humidity = encodeHumidity(scdValid ? scd30.relative_humidity : unknown);
    scdHumidityCharr.setValue(humidity.data(), humidity.size());
    uint16_t co2 = scdValid ? static_cast<uint16_t>(scd30.CO2) : UINT16_MAX;
    scdCo2ConcentrationCharr.setValue(co2);

    // PMSerial may decode a partial buffer even on a read error. Publish only
    // successful samples; the status characteristic marks retained values stale.
    if (pmsValid)
    {
      float pm1 = pms.pm01, pm25 = pms.pm25, pm10 = pms.pm10;
      pmsPM1_0Charr.setValue(pm1);
      pmsPM2_5Charr.setValue(pm25);
      pmsPM10_0Charr.setValue(pm10);
      pmsN0_3Charr.setValue(pms.n0p3);
      pmsN0_5Charr.setValue(pms.n0p5);
      pmsN1_0Charr.setValue(pms.n1p0);
      pmsN2_5Charr.setValue(pms.n2p5);
      pmsN5_0Charr.setValue(pms.n5p0);
      pmsN10_0Charr.setValue(pms.n10p0);
    }

    if (deviceConnected.load())
    {
      for (const auto &sensor : sensorCharacteristics)
      {
        if ((status & sensor.requiredStatus) != sensor.requiredStatus) continue;
        auto *characteristic = sensor.value;
        auto *subscription = static_cast<BLE2902 *>(
          characteristic->getDescriptorByUUID(static_cast<uint16_t>(0x2902)));
        if (subscription && subscription->getNotifications()) characteristic->notify();
      }
    }
  }
}
