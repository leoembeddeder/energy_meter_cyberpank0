#ifndef METER_RTC_H
#define METER_RTC_H

#include <stdbool.h>
#include <stdint.h>

void MeterRTC_Init(void);

// Десятичные поля: секунда, минута, час, день недели (вс = 0), день, месяц, год, век.
bool MeterRTC_Read(uint8_t fields[8]);
bool MeterRTC_Set(const uint8_t fields[8]);

#endif
