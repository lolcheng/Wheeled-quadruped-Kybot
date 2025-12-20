#include "serial_port.hpp"
#include <string.h>
#include <stdio.h>
#include <fcntl.h>
#include <errno.h>
#include <termio.h>
#include <stdlib.h>
#include <unistd.h>



int serial_port_open(const char *port_name) {
    char full_name[64];
    if (strncmp(port_name, "/dev/", 5) == 0) {
        strncpy(full_name, port_name, sizeof(port_name));
    } else {
        snprintf(full_name, sizeof(full_name), "/dev/%s", port_name);
    }
    int fd = open(full_name, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        fprintf(stderr, "Error opening %s: %s\n", full_name, strerror(errno));
    }
    return fd;
}

int serial_port_close(int fd) {
    close(fd);
    return 0;
}

int serial_port_config(int fd, int baud_rate) {
    struct termios options;
    tcgetattr(fd, &options);
    if (fd == -1) {
        perror("open_port: Unable to open SerialPort");
        puts("Please check the usb port name!!!");
        puts("such as \" sudo ./main ttyUSB0 \"");
        exit(0);
    }

    if (fcntl(fd, F_SETFL, 0) < 0) {
        printf("fcntl failed\n");
    } else {
        fcntl(fd, F_SETFL, 0); //
    }
    if (isatty(STDIN_FILENO) == 0) {
        printf("standard input is not a terminal device\n");
    } else {
        printf("isatty success!\n");
    }

    bzero(&options, sizeof(options));
    options.c_cflag = CS8 | CLOCAL | CREAD;

    switch (baud_rate) {
    case 9600:
        options.c_cflag |= B9600;
        break;
    case 115200:
        options.c_cflag |= B115200;
        break;
    case 230400:
        options.c_cflag |= B230400;
        break;
    case 460800:
        options.c_cflag |= B460800;
        break;
    case 921600:
        options.c_cflag |= B921600;
        break;
    default:
        printf("port baud input %d not support!\r\n", baud_rate);
        printf("support baudrates are 9600|115200|230400|460800|921600\n");
        exit(0);
    }
    options.c_iflag = IGNPAR;
    options.c_oflag = 0;
    options.c_lflag = 0;
    options.c_cc[VTIME] = 0;
    options.c_cc[VMIN] = 0;
    tcflush(fd, TCIFLUSH);
    tcsetattr(fd, TCSANOW, &options);
    return (fd);
}



