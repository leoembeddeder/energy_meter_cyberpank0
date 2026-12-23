#ifndef SDM120_H
#define SDM120_H

#include "nanomodbus.h"

// SDM120CTM V1.3: физические единицы без масштабирования DRT-301M.
typedef struct {
    float voltage, current, frequency;          // В, А, Гц
    float active, apparent, reactive;          // Вт, ВА, вар
    float power_factor;
    float import_kwh, export_kwh;
    float import_kvarh, export_kvarh;
    float demand[6];                          // Вт: итог, импорт, экспорт (текущее и максимум)
    float current_demand, max_current_demand;  // А
    float demand_time;                        // мин
} SDM120_Data;

extern SDM120_Data sdm120;

nmbs_error SDM120_ReadInputs(uint16_t address, uint16_t quantity, uint16_t* out);
nmbs_error SDM120_ReadHolding(uint16_t address, uint16_t quantity, uint16_t* out,
                             uint8_t slave_id, uint32_t serial);
nmbs_error SDM120_WriteHolding(uint16_t address, uint16_t quantity, const uint16_t* values,
                              uint8_t* pending_id);

#endif
