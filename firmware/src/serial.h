#ifndef ACS_SERIAL_H
#define ACS_SERIAL_H

#include <stdint.h>
#include <stddef.h>

void serial_init(void);
void serial_send(const void *src, size_t length);
void serial_read(void *dst, size_t length);
void wait_tick(void);

#endif
