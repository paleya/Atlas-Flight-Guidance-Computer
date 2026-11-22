#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
typedef enum { PORT_GNSS, PORT_RADIO, PORT_CAMERA, PORT_USB, PORT_COUNT } Port;
bool serial_pop(Port port, uint8_t *value);
/* GNSS receive-IRQ timestamp on the PPS/IMU timebase. Packet completion uses
 * the timestamp of its final checksum byte, not parser task execution time. */
bool serial_gnss_pop(uint8_t *byte, uint32_t *received_us);
void serial_usb_rx(const uint8_t *data, size_t length);
bool serial_writable(Port port);
bool serial_write(Port port, const uint8_t *data, size_t length);
uint32_t serial_drops(Port port);
void serial_rearm(void);
