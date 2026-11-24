#ifndef CALIBRATION_TERMINAL_H
#define CALIBRATION_TERMINAL_H

#include <stdbool.h>
#include <stddef.h>

void calibration_print(const char *format, ...);
bool calibration_read_line(char *line, size_t size);
bool calibration_read_line_allow_empty(char *line, size_t size);

#endif
