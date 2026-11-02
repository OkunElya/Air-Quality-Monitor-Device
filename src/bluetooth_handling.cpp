#include "bluetooth_handling.hpp"
#include "config.h"
#include "sensors.h"
#include "display_handling.hpp"

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <atomic>

namespace {
unsigned long lastBleUpdate = 0;
std::atomic<bool> deviceConnected{false};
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
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(&bleCallbacks);
  // bmp
  BLEUUID ServiceUuid = BLEUUID(SERVICE_UUID);
  pService = pServer->createService(ServiceUuid, 50, 0);
  pService->addCharacteristic(&bmpPresureCharr);
  // pService->addCharacteristic(&bmpTemperatureCelsiusCharr);
  // pService->addCharacteristic(&bmpTemperatureCharr);

  // scd
  pService->addCharacteristic(&scdCo2ConcentrationCharr);
  // pService->addCharacteristic(&scdTemperatureCelsiusCharr);
  pService->addCharacteristic(&scdTemperatureCharr);
  pService->addCharacteristic(&bmpTemperatureCelsiusCharr); //!

  pService->addCharacteristic(&scdHumidityCharr);

  // pms
  pService->addCharacteristic(&pmsPM1_0Charr);
  pService->addCharacteristic(&pmsPM2_5Charr);
  pService->addCharacteristic(&pmsPM10_0Charr);

  pService->addCharacteristic(&pmsN0_3Charr);
  pService->addCharacteristic(&pmsN0_5Charr);
  pService->addCharacteristic(&pmsN1_0Charr);
  pService->addCharacteristic(&pmsN2_5Charr);
  pService->addCharacteristic(&pmsN5_0Charr);
  pService->addCharacteristic(&pmsN10_0Charr);

  pService->start();

  pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setAdvertisementType(ADV_TYPE_IND);
  pAdvertising->setScanResponse(true); // was true
  pAdvertising->setMinPreferred(0x06); // functions that help with iPhone connections issue
  pAdvertising->setMaxPreferred(0x12);
  pAdvertising->setAppearance(0x0542);

  BLEDevice::startAdvertising();
}

bool bleDeviceConnected() { return deviceConnected.load(); }

void updateBLEValues()
{
  if ((millis() - lastBleUpdate) > 10000)
  {
    lastBleUpdate = millis();
    // bmp
    int bmpTempCelsBuf = bmpTemp * 10;
    bmpTemperatureCelsiusCharr.setValue(bmpTempCelsBuf);
    bmpTempCelsBuf *= 10;
    bmpTemperatureCharr.setValue(bmpTempCelsBuf);

    int bmpPressurePasBuf = bmpPressure * 10;
    bmpPresureCharr.setValue(bmpPressurePasBuf);

    // scd
    int scdTempCelsBuf = scd30.temperature * 10;
    scdTemperatureCelsiusCharr.setValue(scdTempCelsBuf);
    scdTempCelsBuf *= 10;
    scdTemperatureCharr.setValue(scdTempCelsBuf);

    int scdHumidityBuf = scd30.relative_humidity * 100;
    scdHumidityCharr.setValue(scdHumidityBuf);

    uint16_t scdCo2ConcentrationBuf = scd30.CO2;
    scdCo2ConcentrationCharr.setValue(scdCo2ConcentrationBuf);

    // pms
    float pmsPM1_0 = pms.pm01;
    pmsPM1_0Charr.setValue(pmsPM1_0);

    float pmsPM2_5 = pms.pm25;
    pmsPM2_5Charr.setValue(pmsPM2_5);

    float pmsPM10_0 = pms.pm10;
    pmsPM10_0Charr.setValue(pmsPM10_0);

    pmsN0_3Charr.setValue(pms.n0p3);
    pmsN0_5Charr.setValue(pms.n0p5);
    pmsN1_0Charr.setValue(pms.n1p0);
    pmsN2_5Charr.setValue(pms.n2p5);
    pmsN5_0Charr.setValue(pms.n5p0);
    pmsN10_0Charr.setValue(pms.n10p0);
  }
}
