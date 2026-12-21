#ifndef _YOLOV8_MJPEG_SERVER_H_
#define _YOLOV8_MJPEG_SERVER_H_

#include <stddef.h>
#include <opencv2/core/core.hpp>

class MjpegServer
{
public:
    MjpegServer();
    ~MjpegServer();

    bool start(int port);
    void publish(const cv::Mat &frame);
    void stop();

private:
    void acceptClient(); // Принимает входящее соединение и сохраняет дескриптор сокета клиента.
    void closeClient();
    bool sendAll(const void *data, size_t size); // Отправляет все данные клиенту, обрабатывая частичные отправки и ошибки.

    int listen_fd_; // Дескриптор сокета для прослушивания входящих соединений
    int client_fd_; // Дескриптор сокета для клиента    
};

#endif // _YOLOV8_MJPEG_SERVER_H_