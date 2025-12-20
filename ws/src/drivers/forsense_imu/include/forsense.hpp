#include <stdint.h>
#include "imu_common/imu_common.hpp"

#define IMU_PARSE_STATE_SYNC1_ID      0xAA
#define IMU_PARSE_STATE_SYNC2_ID      0x55

enum 
{
     UART_STREAM_MODE_SEND_AHRS=1,
     UART_COMMAND_MODE=100,
};

typedef enum {
    IMU_PARSE_STATE_WAIT_SYNC1=0,
    IMU_PARSE_STATE_WAIT_SYNC2,
    IMU_PARSE_STATE_WAIT_ID1,
    IMU_PARSE_STATE_WAIT_ID,
    IMU_PARSE_STATE_WAIT_LENGTH1,
    IMU_PARSE_STATE_WAIT_LENGTH2,
    IMU_PARSE_STATE_PAYLOAD,
    IMU_PARSE_STATE_CHECK1,
    IMU_PARSE_STATE_CHECK2,
    IMU_PARSE_STATE_CHECK3,
    IMU_PARSE_STATE_CHECK4
} imu_parse_state_t; 

typedef struct {
    volatile uint8_t state;
    volatile uint32_t count;
    volatile uint32_t id;
    volatile uint32_t length;
    volatile uint32_t check;
    volatile uint8_t id_temp;
    volatile uint8_t length_temp;
    volatile uint8_t check_temp1;
    volatile uint8_t check_temp2;
    volatile uint8_t check_temp3;
    volatile uint8_t check_temp4;
} ParseStruct;


struct AHRS_PAYLOAD_9axies
{ 
  uint32_t time_us;
  float pitch;
  float roll;
  float yaw;
  float imu[7];
  float mag[3];
};

struct AHRS_PAYLOAD
{ 
  uint32_t time_us;
  float pitch;
  float roll;
  float yaw;
  float imu[7];
};

typedef struct Quaternion {
    double w, x, y, z;
} Quaternion;
typedef union 
{ 
  struct AHRS_PAYLOAD_9axies AHRS_DATA_9axis;
  unsigned char payload[1000]; 
} ParseUnion;

struct para_cfg_cmd
{
uint8_t header1;    
uint8_t header2;
uint16_t id;
uint16_t length;
float param1;
float param2;
uint32_t param3;
uint32_t param4;
int32_t param5;
int32_t param6;
uint32_t check_crc;
}__attribute__((packed));

struct forsense_handle
{
    double pitch;
    double roll;
    double yaw;
    double wx;
    double wy;
    double wz;
    double ax;
    double ay;
    double az;
    imu_shm *_shm;
};

typedef struct para_cfg_cmd para_cfg_cmd_t;

extern struct forsense_handle forsense;

void ahrs_stream_mode_open(para_cfg_cmd_t *cmd);
void ahrs_cfg_save2flash(para_cfg_cmd_t *cmd);
void ahrs_per_data_parse(uint8_t dat);