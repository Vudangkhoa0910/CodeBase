#include <iostream>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <chrono>
#include <thread>


class Serial
{
    public:
    Serial(void);
    Serial(const char *port,speed_t baudrate);
    int openSerial(const char *port,speed_t baudrate);
    void closeSerial();
    int availableBytes();
    std::string readString();
    int readBytes(uint8_t *buffer, size_t size);
    int writeBytes(uint8_t *buffer, size_t size);
    int writeByte(uint8_t data);

    private:
    int serialPort;


};