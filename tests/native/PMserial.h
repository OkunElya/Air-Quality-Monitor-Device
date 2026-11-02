#pragma once
#include <Arduino.h>
#define PMS_ERROR_TIMEOUT "timeout"
#define PMS_ERROR_MSG_UNKNOWN "unknown"
#define PMS_ERROR_MSG_HEADER "header"
#define PMS_ERROR_MSG_BODY "body"
#define PMS_ERROR_MSG_START "start"
#define PMS_ERROR_MSG_LENGTH "length"
#define PMS_ERROR_MSG_CKSUM "checksum"
#define PMS_ERROR_PMS_TYPE "type"
constexpr int PMSA003 = 1;
class SerialPM
{
public:
  enum STATUS { OK, ERROR_TIMEOUT, ERROR_MSG_UNKNOWN, ERROR_MSG_HEADER,
    ERROR_MSG_BODY, ERROR_MSG_START, ERROR_MSG_LENGTH, ERROR_MSG_CKSUM, ERROR_PMS_TYPE };
  STATUS status = OK, nextStatus = OK;
  uint16_t pm01 = 1, pm25 = 2, pm10 = 3;
  uint16_t n0p3 = 4, n0p5 = 5, n1p0 = 6, n2p5 = 7, n5p0 = 8, n10p0 = 9;
  SerialPM(int, HardwareSerial &) {}
  void init() {}
  void read() { status = nextStatus; }
};
