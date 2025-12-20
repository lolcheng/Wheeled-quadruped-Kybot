#pragma once

int serial_port_open(const char *port_name);
int serial_port_close(int fd);
int serial_port_config(int fd, int baud_rate);