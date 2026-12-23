#include "meter_config.h"
#include "drt301m.h"
#include "meter_rtc.h"
#include <string.h>

#if METER_MODEL == METER_DRT301M

// Стендовый снимок Response.log. В журнале частота дублирует напряжение L3.
// Все ненулевые показания архива относятся к первому тарифу.
#define T1_ONLY(value) { (value), (value), 0, 0, 0 }
DRT301M_Data drt301m = {
    .voltage = {224, 230, 226},
    .frequency = 50,
    .current = {79, 157, 121, 156},
    .active = {1258, 2556, 2637, 6470},
    .apparent = {1517, 2780, 2627, 6976},
    .reactive = {8, 8, 3, 19},
    .power_factor = {831, 954, 993, 957},
    .import_energy = T1_ONLY(922451),
    .import_demand = T1_ONLY(23500),
    .history = {
        [0] = {
            T1_ONLY(919369), T1_ONLY(897272), T1_ONLY(862839), T1_ONLY(828844),
            T1_ONLY(815597), T1_ONLY(793768), T1_ONLY(751617), T1_ONLY(715998),
            T1_ONLY(683734), T1_ONLY(650769), T1_ONLY(627141), T1_ONLY(602875)
        },
        [2] = {
            T1_ONLY(32800), T1_ONLY(40200), T1_ONLY(42700), T1_ONLY(31000),
            T1_ONLY(44100), T1_ONLY(37600), T1_ONLY(50700), T1_ONLY(38200),
            T1_ONLY(42600), T1_ONLY(34700), T1_ONLY(28600), T1_ONLY(36000)
        }
    },
    .intervals = {15, 1, 60, 0},
    .tariff = {1,0,0, 1,0,0, 1,0,0, 1,0,0, 1,0,0,
               1,0,0, 1,0,0, 1,0,0, 1,0,0, 1,0,0}
};

typedef struct {
    uint16_t address;
    uint16_t count;
    const uint32_t* data;
} ValueBlock;

static const ValueBlock blocks[] = {
    {DRT_VOLTAGE,       3, drt301m.voltage},
    {DRT_FREQUENCY,     1, &drt301m.frequency},
    {DRT_CURRENT,       4, drt301m.current},
    {DRT_ACTIVE,        4, drt301m.active},
    {DRT_APPARENT,      4, drt301m.apparent},
    {DRT_REACTIVE,      4, drt301m.reactive},
    {DRT_POWER_FACTOR,  4, drt301m.power_factor},
    {DRT_IMPORT,        1, drt301m.import_energy},
    {DRT_EXPORT,        1, drt301m.export_energy},
    {DRT_IMPORT_RATES,  4, &drt301m.import_energy[1]},
    {DRT_EXPORT_RATES,  4, &drt301m.export_energy[1]},
    {DRT_METER_NUMBER,  1, &drt301m.meter_number},
    {DRT_IMPORT_DEMAND, 5, drt301m.import_demand},
    {DRT_EXPORT_DEMAND, 5, drt301m.export_demand}
};

typedef struct {
    uint16_t address;
    uint16_t bytes;
    uint8_t* fields;
} BcdBlock;

static const BcdBlock settings[] = {
    {DRT_CLOCK,     sizeof(drt301m.clock),     drt301m.clock},
    {DRT_INTERVALS, sizeof(drt301m.intervals), drt301m.intervals},
    {DRT_TARIFF,    sizeof(drt301m.tariff),    drt301m.tariff}
};

static uint8_t to_bcd(uint8_t value)
{
    return (uint8_t)((value / 10U) * 16U + value % 10U);
}

static uint16_t read_word(const uint32_t* data, unsigned offset)
{
    // Старшее слово идёт первым, даже если адрес начала блока нечётный.
    uint32_t value = data[offset / 2U];
    return (uint16_t)((offset & 1U) ? value : value >> 16);
}

static bool read_register(uint16_t address, uint16_t* out)
{
    if (address >= DRT_HISTORY && address < DRT_INTERVALS)
    {
        // Между группами 0x100, между месяцами 0x10, заняты лишь 10 слов.
        unsigned offset = address - DRT_HISTORY;
        unsigned group = offset / 0x100U;
        unsigned month = (offset % 0x100U) / 0x10U;
        unsigned word = offset % 0x10U;
        if (month >= 12U || word >= 10U)
            return false;
        *out = read_word(drt301m.history[group][month], word);
        return true;
    }

    for (size_t i = 0; i < sizeof(blocks) / sizeof(blocks[0]); i++)
    {
        const ValueBlock* block = &blocks[i];
        unsigned offset = (unsigned)address - block->address;
        if (offset < 2U * block->count)
        {
            *out = read_word(block->data, offset);
            return true;
        }
    }

    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); i++)
    {
        const BcdBlock* block = &settings[i];
        unsigned offset = 2U * ((unsigned)address - block->address);
        if (offset < block->bytes)
        {
            *out = (uint16_t)((to_bcd(block->fields[offset]) << 8) |
                              to_bcd(block->fields[offset + 1]));
            return true;
        }
    }
    return false;
}

static bool valid_clock(const uint8_t* clock);

nmbs_error DRT301M_ReadRegisters(uint16_t address, uint16_t quantity, uint16_t* out)
{
    // Один снимок на весь FC03, в том числе при чтении части блока F000.
    if (address >= DRT_CLOCK && address < DRT_CLOCK + 4U)
    {
        if (address + quantity > DRT_CLOCK + 4U)
            return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
        if (!MeterRTC_Read(drt301m.clock) || !valid_clock(drt301m.clock))
            return NMBS_EXCEPTION_SERVER_DEVICE_FAILURE;
    }

    for (uint16_t i = 0; i < quantity; i++)
    {
        if (!read_register((uint16_t)(address + i), &out[i]))
            return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }
    return NMBS_ERROR_NONE;
}

static bool valid_clock(const uint8_t* clock)
{
    static const uint8_t days[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    uint8_t month = clock[5];
    if (clock[0] > 59 || clock[1] > 59 || clock[2] > 23 || clock[3] > 6 ||
        month < 1 || month > 12 || clock[7] != 20)
        return false;

    unsigned year = clock[6];
    bool leap = year % 4U == 0U; // Диапазон календаря ограничен 2000–2099.
    if (clock[4] < 1 || clock[4] > days[month - 1] + (month == 2 && leap))
        return false;

    // STM32 меняет день недели независимо от даты. 01.01.2000 — суббота (6).
    unsigned elapsed = year * 365U + (year + 3U) / 4U + clock[4] - 1U;
    for (unsigned i = 1; i < month; i++)
        elapsed += days[i - 1];
    if (month > 2 && leap)
        elapsed++;
    return (6U + elapsed) % 7U == clock[3];
}

static nmbs_error write_bcd(const BcdBlock* block, const uint16_t* values)
{
    // Проверяем блок целиком до изменения настроек, в том числе все 10 тарифных зон.
    uint8_t fields[sizeof(drt301m.tariff)];
    for (unsigned i = 0; i < block->bytes; i++)
    {
        uint16_t word = values[i / 2U];
        uint8_t byte = (uint8_t)((i & 1U) ? word : word >> 8);
        if ((byte >> 4) > 9 || (byte & 15U) > 9)
            return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
        fields[i] = (uint8_t)((byte >> 4) * 10U + (byte & 15U));
    }

    if (block->address == DRT_CLOCK)
    {
        if (!valid_clock(fields))
            return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
        if (!MeterRTC_Set(fields))
            return NMBS_EXCEPTION_SERVER_DEVICE_FAILURE;
    }
    if (block->address == DRT_TARIFF)
    {
        for (unsigned i = 0; i < block->bytes; i += 3)
        {
            if (fields[i] < 1 || fields[i] > 4 || fields[i + 1] > 59 || fields[i + 2] > 23)
                return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
        }
    }
    memcpy(block->fields, fields, block->bytes);
    return NMBS_ERROR_NONE;
}

nmbs_error DRT301M_WriteRegisters(uint16_t address, uint16_t quantity, const uint16_t* values)
{
    if (address == DRT_METER_NUMBER && quantity == 2)
    {
        drt301m.meter_number = ((uint32_t)values[0] << 16) | values[1];
        return NMBS_ERROR_NONE;
    }
    if (address == DRT_BAUD && quantity == 1)
    {
        if (values[0] < 1 || values[0] > 4)
            return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
        // Эмуляция: запоминаем код, но не меняем скорость стендового USART1.
        drt301m.baud_code = values[0];
        return NMBS_ERROR_NONE;
    }
    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); i++)
    {
        if (address == settings[i].address && quantity * 2U == settings[i].bytes)
            return write_bcd(&settings[i], values);
    }
    return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
}

#endif
