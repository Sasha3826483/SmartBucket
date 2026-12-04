#include "led.hpp"

Led::Led(int bank, char group, int x)
    : m_linuxPin(bank * 32 + ((group - 'A') * 8 + x)) {
  // 1. Экспорт пина
  FILE *exportFile = fopen("/sys/class/gpio/export", "w");
  if (exportFile != NULL) {
    fprintf(exportFile, "%d", m_linuxPin);
    fclose(exportFile);
  } else {
    perror("Warning: failed to open GPIO export");
  }

  // Небольшая задержка, чтобы udev/sysfs успел создать файлы пина
  usleep(10000);

  // 2. Настройка направления
  char directionPath[64];
  snprintf(directionPath, sizeof(directionPath),
           "/sys/class/gpio/gpio%d/direction", m_linuxPin);

  FILE *directionFile = fopen(directionPath, "w");
  if (directionFile == NULL) {
    perror("Failed to open GPIO direction file");
    return; // Не вызываем fprintf для NULL
  }
  fprintf(directionFile, "out");
  fclose(directionFile);
}

Led::~Led() {
  // Выгрузка пина при уничтожении объекта
  FILE *unexportFile = fopen("/sys/class/gpio/unexport", "w");
  if (unexportFile != NULL) {
    fprintf(unexportFile, "%d", m_linuxPin);
    fclose(unexportFile);
  }
}

void Led::set(bool on) {
  char valuePath[64];
  snprintf(valuePath, sizeof(valuePath), "/sys/class/gpio/gpio%d/value",
           m_linuxPin);

  FILE *valueFile = fopen(valuePath, "w");
  if (valueFile == NULL) {
    perror("Failed to open GPIO value file");
    return; // Обязательный выход при ошибке
  }

  fputc(on ? '1' : '0', valueFile);
  fclose(valueFile); // fclose автоматически делает fflush
}
