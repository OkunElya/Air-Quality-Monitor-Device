#pragma once
#include <stdint.h>

bool setupDisplay();
void finishDisplaySetup();
void simpleTextDisp(const char *text);
void showProgress(const char *text, int elapsed, int total);
void updateDisp();
void setDisplayAlwaysOn(bool enabled);
void setDisplayMenu(uint8_t menu);
bool displayCalibrationActive();
