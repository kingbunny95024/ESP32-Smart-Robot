#pragma once

#include <Arduino.h>

bool motorBegin();
void motorWrite(int leftSpeed, int rightSpeed);
void motorStop();
