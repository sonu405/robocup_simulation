#include "MotorConfig.h"

uint8_t MotorComm::temp_receive_buffer[MotorComm::temp_buffer_size];
char MotorComm::registration_msg[MotorComm::msg_size];