#ifndef MAIN_H
#define MAIN_H

#include <Preferences.h>

#include <Arduino.h>

// Déclarations des fonctions
void setup_BLE();
void loop_BLE();
void setMode(char mode);
void gererAbaissement();
#endif