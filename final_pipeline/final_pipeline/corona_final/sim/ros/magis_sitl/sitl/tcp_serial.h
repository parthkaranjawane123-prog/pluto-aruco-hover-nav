#pragma once
#include "drivers/serial.h"

void tcp_serial_configure(int port_number);
void tcp_serial_set_rx_delay(double seconds);
void tcp_serial_set_tx_delay(double seconds);
serialPort_t *tcp_serial_open(uint32_t baud, portMode_t mode, portOptions_t options);
bool tcp_serial_ok();
