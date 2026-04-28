#include "serial_linux.h"
#include <ctime>
#include <string.h>

Serial::Serial(void){}

Serial::Serial(const char *port,speed_t baudrate)
{
    serialPort = openSerial(port,baudrate);
}

int Serial::openSerial(const char *port,speed_t baudrate)
{
    serialPort = open(port, O_RDWR | O_NOCTTY | O_NDELAY);
    
    if (serialPort == -1) {
        std::cerr << "Error opening serial port." << std::endl;
        return -1;
    }

    // Set options for the serial port
    struct termios options;
    tcgetattr(serialPort, &options);
    cfsetispeed(&options, baudrate); // Set baud rate to 9600
    cfsetospeed(&options, baudrate);
    options.c_cflag &= ~PARENB;   // No parity
    options.c_cflag &= ~CSTOPB;   // 1 stop bit
    options.c_cflag &= ~CSIZE;    // Clear data size bits
    options.c_cflag |= CS8;       // 8 data bits
    options.c_cflag &= ~CRTSCTS;  // No hardware flow control
    options.c_iflag &= ~(IXON | IXOFF | IXANY); // No software flow control
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG); // Raw input

    tcsetattr(serialPort, TCSANOW, &options);

    return serialPort;
}
void Serial::closeSerial()
{
    close(serialPort);
}

int Serial::availableBytes()
{
    int bytesAvailable;
    ioctl(serialPort, FIONREAD, &bytesAvailable);
    return bytesAvailable;
}
int Serial::writeBytes(uint8_t *buffer, size_t size)
{
    return write(serialPort, buffer, size);
}
int Serial::writeByte(uint8_t data)
{
    return write(serialPort, &data, 1);
}
int Serial::readBytes(uint8_t *buffer, size_t size)
{
    size_t bytesRead = 0;
    clock_t t_start = clock();
    while (bytesRead < size && (clock() - t_start)/CLOCKS_PER_SEC < 2)
    {
        uint8_t c;
        ssize_t result = read(serialPort, &c, 1);

        if (result > 0) {
            buffer[bytesRead] = c;
            bytesRead++;
        }
    }
    // if (bytesRead == 0 && (clock() - t_start)/CLOCKS_PER_SEC > 10) return -1;
    // ssize_t result = read(serialPort, buffer, 1);
    return bytesRead;
}

std::string Serial::readString()
{
    std::string str;
    clock_t t_start = clock();
    while ((clock() - t_start)/CLOCKS_PER_SEC < 1) {
        char c;
        ssize_t result = read(serialPort, &c, 1);

        if (result > 0) {
            str.push_back(c);
            if (c == '\n') {
                break; // Stop reading when a newline is encountered
            }
        }
    }
    return str;
}

