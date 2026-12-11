/**
 * @file led.hpp
 * @brief Declares Linux sysfs GPIO control for an LED.
 */
#ifndef LED_HPP
#define LED_HPP

// Управление светодиодами через sysfs GPIO.

#include <cstdio>   // fopen, fprintf, perror
#include <unistd.h> // usleep

class Led {
public:
  Led(int bank, char group, int x);

  ~Led();

  // Не копируем — объект единолично владеет своим GPIO.
  Led(const Led &) = delete;
  Led &operator=(const Led &) = delete;

  // Включить (true) или выключить (false) светодиод.
  void set(bool on);

private:
  int m_linuxPin;
};

#endif
