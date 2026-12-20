#ifndef DRT301M_H
#define DRT301M_H

#include "nanomodbus.h"

// Адреса первого 16-битного слова, DRT-301M V3.0.4, раздел 4.1.4.
enum {
    DRT_VOLTAGE       = 0x0010,
    DRT_FREQUENCY     = 0x004E,
    DRT_CURRENT       = 0x0050,
    DRT_ACTIVE        = 0x0090,
    DRT_APPARENT      = 0x00D0,
    DRT_REACTIVE      = 0x0110,
    DRT_POWER_FACTOR  = 0x0150,
    DRT_IMPORT        = 0x0160,
    DRT_EXPORT        = 0x0166,
    DRT_IMPORT_RATES  = 0x07D0,
    DRT_EXPORT_RATES  = 0x08D0,
    DRT_CLOCK         = 0xF000,
    DRT_HISTORY       = 0xF111,
    DRT_INTERVALS     = 0xF500,
    DRT_METER_NUMBER  = 0xF600,
    DRT_TARIFF        = 0xF700,
    DRT_BAUD          = 0xF800,
    DRT_IMPORT_DEMAND = 0xFA01,
    DRT_EXPORT_DEMAND = 0xFB01
};

// Значения хранятся в единицах протокола, без float.
typedef struct {
    uint32_t voltage[3];        // В, L1..L3
    uint32_t frequency;         // Гц
    uint32_t current[4];        // 0,01 А, L1..L3 и нейтраль
    uint32_t active[4];         // 0,0001 кВт, L1..L3 и сумма
    uint32_t apparent[4];       // 0,0001 кВА
    uint32_t reactive[4];       // 0,01 квар
    uint32_t power_factor[4];   // 0,001

    // В каждой пятёрке: итог, Т1, Т2, Т3, Т4.
    uint32_t import_energy[5];  // 0,01 кВт·ч
    uint32_t export_energy[5];
    uint32_t import_demand[5];  // 0,0001 кВт
    uint32_t export_demand[5];
    uint32_t history[4][12][5]; // Энергия (+/-), затем максимумы (+/-)

    // Десятичные поля; BCD используется только при обмене.
    uint8_t clock[8];           // с, мин, ч, день недели, день, месяц, год, век
    uint8_t intervals[4];
    uint8_t tariff[30];         // 10 троек: тариф, минута, час
    uint32_t meter_number;
    uint16_t baud_code;
} DRT301M_Data;

extern DRT301M_Data drt301m;

nmbs_error DRT301M_ReadRegisters(uint16_t address, uint16_t quantity, uint16_t* out);
nmbs_error DRT301M_WriteRegisters(uint16_t address, uint16_t quantity, const uint16_t* values);

#endif
