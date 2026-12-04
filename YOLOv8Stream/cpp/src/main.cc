#include "mjpeg_server.h" // HTTP-сервер для передачи обработанных кадров в формате MJPEG.
#include "robot_controller.hpp"
#include "timer.hpp"
#include "yolov8.h"  // Интерфейс проекта для RKNN, модели и постобработки YOLO.
#include <algorithm> // std::max для ограничения координаты подписи.
#include <cstdint>
#include <cstdio>
#include <opencv2/core/core.hpp> // Базовые типы OpenCV: Mat, Point, Scalar.
#include <opencv2/highgui/highgui.hpp> // Высокоуровневый ввод-вывод OpenCV, включая захват видео.
#include <opencv2/imgproc/imgproc.hpp> // Обработка изображений: resize, rectangle, putText.
#include <stdint.h> // Типы фиксированной разрядности, например uint8_t.
#include <stdio.h>  // Вывод сообщений и результатов в консоль.
#include <string.h> // Работа с C-строками и памятью.
#include <string>   // Строка подписи для OpenCV.

#define MODEL_INPUT_SIZE 640
#define CAMERA_DEV 11

#include <fcntl.h>            // Флаги для открытия файлов, например O_RDWR
#include <linux/spi/spidev.h> // Определения для работы с SPI в Linux
#include <sys/ioctl.h>        // ioctl для управления устройствами
#include <unistd.h>           // close() и другие системные вызовы

#include <stdlib.h>

typedef struct {
  int bank{0};     // Номер банка GPIO
  char group{'A'}; // Группа пина (A=0, B=1, и тд)
  int X;           // Порядковый номер пина группы
} Led;

/* about led name:
 * green - detection
 * blue - auto-mode
 * red - manual-mode
 */

enum nameLed { green, blue, red };
const int g_numOfLed{3};
bool receivedAutoMode{false};

Led led[g_numOfLed] = {{.bank = 1, .group = 'C', .X = 6},
                       {.bank = 1, .group = 'C', .X = 7},
                       {.bank = 0, .group = 'A', .X = 4}};

int g_linuxPin[g_numOfLed];

void gpioInit() {
  for (int i = 0; i < g_numOfLed; ++i) {
    int bank = led[i].bank;
    int group = led[i].group - 'A'; // Исправлено: положительный индекс группы
    int x = led[i].X;

    g_linuxPin[i] = bank * 32 + (group * 8 + x);

    // 1. Экспорт пина
    FILE *exportFile = fopen("/sys/class/gpio/export", "w");
    if (exportFile != NULL) {
      fprintf(exportFile, "%d", g_linuxPin[i]);
      fclose(exportFile);
    } else {
      perror("Warning: failed to open GPIO export");
    }

    // Небольшая задержка, чтобы udev/sysfs успел создать файлы пина
    usleep(10000);

    // 2. Настройка направления
    char directionPath[64];
    snprintf(directionPath, sizeof(directionPath),
             "/sys/class/gpio/gpio%d/direction", g_linuxPin[i]);

    FILE *directionFile = fopen(directionPath, "w");
    if (directionFile == NULL) {
      perror("Failed to open GPIO direction file");
      continue; // Не вызываем fprintf для NULL
    }
    fprintf(directionFile, "out");
    fclose(directionFile);
  }
}

void ledControl(int name, int command) {
  if (name < 0 || name >= g_numOfLed)
    return;

  char valuePath[64];
  snprintf(valuePath, sizeof(valuePath), "/sys/class/gpio/gpio%d/value",
           g_linuxPin[name]);

  FILE *valueFile = fopen(valuePath, "w");
  if (valueFile == NULL) {
    perror("Failed to open GPIO value file");
    return; // Обязательный выход при ошибке
  }

  fprintf(valueFile, "%c", (command == 0) ? '0' : '1');
  fclose(valueFile); // fclose автоматически делает fflush
}

// Вызывать один раз перед выходом из main()
void gpioDeinit() {
  for (int i = 0; i < g_numOfLed; ++i) {
    FILE *unexportFile = fopen("/sys/class/gpio/unexport", "w");
    if (unexportFile != NULL) {
      fprintf(unexportFile, "%d", g_linuxPin[i]);
      fclose(unexportFile);
    }
  }
}

#define SPI_DEVICE_PATH "/dev/spidev0.0"

// Отправляет команду управления на STM32 через SPI и обновляет режим
// Auto/Manual в контроллере.
static int updateSPI(RobotController &controller) {
  const ControlCommand &command = controller.getCommand();
  int spi_file;
  uint8_t tx_buffer[4] = {command.angle, static_cast<uint8_t>(command.vx),
                          static_cast<uint8_t>(command.vy),
                          static_cast<uint8_t>(command.vz)};
  uint8_t rx_buffer[4] = {};

  // Open the SPI device
  if ((spi_file = open(SPI_DEVICE_PATH, O_RDWR)) < 0) {
    perror("Failed to open SPI device");
    return -1;
  }

  uint8_t mode = SPI_MODE_0;
  if (ioctl(spi_file, SPI_IOC_WR_MODE, &mode) < 0) {
    perror("Failed to set SPI mode");
    close(spi_file);
    return -1;
  }

  struct spi_ioc_transfer transfer = {
      .tx_buf = (unsigned long)tx_buffer,
      .rx_buf = (unsigned long)rx_buffer,
      .len = sizeof(tx_buffer),
      .speed_hz = 100000, // SPI speed in Hz
      .delay_usecs = 0,
      .bits_per_word = 8,
  };

  if (ioctl(spi_file, SPI_IOC_MESSAGE(1), &transfer) < 0) {
    perror("Failed to perform SPI transfer");
    close(spi_file);
    return -1;
  }

  // Обновляем режим Auto/Manual на основе полученного байта.
  if (rx_buffer[0] <= 1) {
    receivedAutoMode = rx_buffer[0] != 0;
    controller.updateAutoControlMode(rx_buffer[0]);
    ledControl(nameLed::blue, rx_buffer[0]);
    ledControl(nameLed::red, !rx_buffer[0]);

  } else {
    fprintf(stderr, "Invalid STM32 mode byte over SPI: %u\n",
            static_cast<unsigned>(rx_buffer[0]));
  }

  close(spi_file);
  return 0;
}

// Возвращает стабильный различимый цвет для любого из 80 ID классов
static cv::Scalar classColor(int class_id) {
  if (class_id < 0 || class_id >= OBJ_CLASS_NUM) {
    return cv::Scalar(255, 255, 255);
  }

  return cv::Scalar(50 + (class_id * 71) % 206, 50 + (class_id * 139) % 206,
                    50 + (class_id * 197) % 206);
}

// Обрабатывает список детекций, рисует рамки и подписи на кадре, возвращает
// цель с наибольшей уверенностью.
static DetectionTarget
processDetections(cv::Mat &frame, const object_detect_result_list &results) {

  DetectionTarget target;
  float highestConfidence =
      -1.0f; // Инициализируем наименьшей возможной уверенностью, чтобы
             // гарантировать, что любая детекция будет выше.

  target.found = false;

  // Проходим по всем детекциям, рисуем рамки и подписи, ищем цель с наибольшей
  // уверенностью.
  for (int i = 0; i < results.count; i++) {
    const object_detect_result *detResult = &results.results[i];
    const int x1 = detResult->box.left;
    const int y1 = detResult->box.top;
    const int x2 = detResult->box.right;
    const int y2 = detResult->box.bottom;
    const cv::Rect box(x1, y1, x2 - x1, y2 - y1);
    const cv::Scalar color = classColor(detResult->cls_id);

    // Рисуем рамку вокруг обнаруженного объекта и выводим класс и уверенность в
    // консоль.
    printf("%s: %.2f\n", coco_cls_to_name(detResult->cls_id), detResult->prop);
    cv::rectangle(frame, box, color, 1, 8, 0);

    // Формируем подпись с именем класса и уверенностью, ограничиваем координату
    // Y, чтобы текст не выходил за верхнюю границу кадра.
    const std::string label = cv::format(
        "%s %.2f", coco_cls_to_name(detResult->cls_id), detResult->prop);
    cv::putText(frame, label, cv::Point(x1, std::max(y1 - 5, 15)),
                cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv::LINE_AA);

    // Если уверенность детекции выше, чем у текущей цели, обновляем цель.
    if (detResult->prop > highestConfidence) {
      highestConfidence = detResult->prop;
      target.x = (static_cast<float>(x1) + static_cast<float>(x2)) / 2.0f;
      target.y = (static_cast<float>(y1) + static_cast<float>(y2)) / 2.0f;
      target.found = true;
    }
  }

  ledControl(nameLed::green, target.found && highestConfidence > 0.70);

  return target;
}

int main(int argc, char **argv) {

  gpioInit();

  // Программа принимает ровно один аргумент — путь к RKNN-модели.
  if (argc != 2) {
    printf("%s <model_path>\n", argv[0]);
    return -1;
  }

  const char *model_path = argv[1];

  // Контекст приложения, который хранит дескриптор модели, атрибуты и буферы.
  rknn_app_context_t rknn_app_ctx;

  // Обнуляем контекст перед тем, как в него запишутся RKNN-ресурсы.
  memset(&rknn_app_ctx, 0, sizeof(rknn_app_context_t));

  // Загружаем имена классов, которые используются при печати и подписи рамок.
  init_post_process();

  // Создаём контекст NPU и выделяем входные/выходные буферы для модели.
  int ret = init_yolov8_model(model_path, &rknn_app_ctx);

  // Если модель не загрузилась, выводим сообщение и завершаем программу.
  if (ret != 0) {
    printf("init_yolov8_model fail! ret=%d model_path=%s\n", ret, model_path);
    return -1;
  }

  // OpenCV-матрица оборачивает память входного тензора RKNN без отдельного
  // буфера.
  cv::Mat bgr640(MODEL_INPUT_SIZE, MODEL_INPUT_SIZE, CV_8UC3,
                 rknn_app_ctx.input_mems[0]->virt_addr);

  // Создаём объект захвата видео с камеры
  cv::VideoCapture cap;

  // Запрашиваем у камеры размер кадра модели и открываем камеру с индексом
  // CAMERA_DEV.
  cap.set(cv::CAP_PROP_FRAME_WIDTH, MODEL_INPUT_SIZE);
  cap.set(cv::CAP_PROP_FRAME_HEIGHT, MODEL_INPUT_SIZE);
  cap.open(CAMERA_DEV);

  // Проверяем, удалось ли открыть камеру
  if (!cap.isOpened()) {
    fprintf(stderr, "Failed to open camera %d\n", CAMERA_DEV);
    return -1;
  }

  // OpenCV-матрица для хранения захваченного кадра с камеры.
  cv::Mat camFrame;

  // Запускаем MJPEG-сервер на всех сетевых интерфейсах, включая USB Ethernet.
  MjpegServer stream_server;
  if (!stream_server.start(8080)) {
    fprintf(stderr, "Failed to start MJPEG stream server\n");
    return -1;
  }

  // Контроллер робота, который управляет серво и платформой на основе детекции
  RobotController controller(MODEL_INPUT_SIZE / 2.0f);
  // Инициализируем серво и отправляем начальную команду на STM32.
  controller.initializeServo();
  updateSPI(controller);

  // Таймер для измерения времени обработки каждого кадра (для телеметрии)
  Timer frameTimer;

  // Непрерывная обработка кадров: захват → масштабирование → инференс →
  // детекции.
  while (1) {

    // Запускаем таймер для измерения времени обработки кадра
    frameTimer.start();

    cap >> camFrame;
    if (camFrame.empty()) {
      controller.handleMissingFrame();
      updateSPI(controller);
      continue;
    }

    if (receivedAutoMode) {

      // Масштабируем кадр до размера входа модели.
      cv::resize(camFrame, bgr640, cv::Size(MODEL_INPUT_SIZE, MODEL_INPUT_SIZE),
                 0, 0, cv::INTER_LINEAR);

      // Запускаем инференс YOLOv8 на RKNN и ждём завершения.
      rknn_run(rknn_app_ctx.rknn_ctx, nullptr);

      // Преобразуем выходы YOLO в список рамок и классов.
      object_detect_result_list od_results;
      post_process(&rknn_app_ctx, rknn_app_ctx.output_mems, 0.25, 0.45,
                   &od_results);

      // Обрабатываем результаты детекции.
      const DetectionTarget target = processDetections(camFrame, od_results);

      // Контроллер двигает серво и платформу только в Auto при наличии
      // детекции.
      controller.updateFromDetection(target);
    }

    // Отправляем обработанный кадр подключённому браузеру по USB-сети.
    stream_server.publish(camFrame);

    // Вычисляем время обработки кадра и выводим его в консоль.
    const float controlDt = frameTimer.elapsedSeconds();
    printf("Frame latency: %lf\n", controlDt);

    // Отправляем команду управления на STM32 через SPI и обновляем режим
    updateSPI(controller);
  }
  return 0;
}
