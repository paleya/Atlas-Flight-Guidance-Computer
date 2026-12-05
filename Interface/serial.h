#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
typedef enum { PORT_GNSS, PORT_RADIO, PORT_CAMERA, PORT_USB, PORT_COUNT } Port;
bool serial_pop(Port port, uint8_t *value);
/* Radio and USB capture time, used to reject commands delayed in RX queues. */
bool serial_pop_timed(Port port, uint8_t *value, uint32_t *received_ms);
/* GNSS receive-IRQ timestamp on the PPS/IMU timebase. Packet completion uses
 * the timestamp of its final checksum byte, not parser task execution time. */
bool serial_gnss_pop(uint8_t *byte, uint32_t *received_us);
/* Completion of the last accepted GNSS write on the GNSS RX clock. */
bool serial_gnss_tx_completed(uint32_t *sent_us);
void serial_usb_rx(const uint8_t *data, size_t length);
void serial_usb_reset(void);
bool serial_writable(Port port);
bool serial_write(Port port, const uint8_t *data, size_t length);
uint32_t serial_drops(Port port);
/* Accepted UART transmissions aborted after their completion deadline. */
uint32_t serial_tx_failures(Port port);
void serial_rearm(void);
