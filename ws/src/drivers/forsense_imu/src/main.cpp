#include "serial_port.hpp"
#include "forsense.hpp"
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>

#define REFRESH_INTERVAL 1000 

int main(int argc, char *argv[]) {
    int baud_rate = 115200;
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <serial_port> [baud_rate]\n", argv[0]);
    }
    char *port_name = argv[1];
    if (argc > 2) {
        baud_rate = atoi(argv[2]);
    }
    int fd = serial_port_open(port_name);
    if (fd < 0)
        return 1;
    if (serial_port_config(fd, baud_rate) < 0) {
        fprintf(stderr, "cannot open %s\n", port_name);
        serial_port_close(fd);
        return 1;
    }
    printf("%s successfully open with %d\n", port_name, baud_rate);

    int fd2 = shm_open("/imu_shared", O_CREAT | O_RDWR, 0666);
    ftruncate(fd2, sizeof(imu_shm));
    forsense._shm = (imu_shm *)mmap(
        nullptr,
        sizeof(imu_shm),
        PROT_READ | PROT_WRITE,
        MAP_SHARED,
        fd2,
        0    
    );
    para_cfg_cmd_t cfg_cmd = {0};
    ahrs_stream_mode_open(&cfg_cmd);
    for (int i = 0; i < 10; i++)
	    write(fd, (uint8_t *)&cfg_cmd, sizeof(cfg_cmd));
    ahrs_cfg_save2flash(&cfg_cmd);
    for (int i = 0; i < 10; i++)
	    write(fd, (uint8_t *)&cfg_cmd, sizeof(cfg_cmd));
    ahrs_stream_mode_open(&cfg_cmd);
    for (int i = 0; i < 10; i++)
	    write(fd, (uint8_t *)&cfg_cmd, sizeof(cfg_cmd));

    uint8_t recv_buf[2048] = {0};
    int len = 0;
    while (1) {
        len = read(fd, recv_buf, sizeof(recv_buf));
        if (len>=sizeof(recv_buf))
            len = sizeof(recv_buf);
        for (int i = 0; i < len; i++) {
            ahrs_per_data_parse(recv_buf[i]);
        }
        usleep(REFRESH_INTERVAL);
    }
    return 0;
}