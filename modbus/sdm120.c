#include "meter_config.h"
#include "sdm120.h"
#include <string.h>

#if METER_MODEL == METER_SDM120

// Стендовые показания, не результаты измерения на плате.
SDM120_Data sdm120 = {
    .voltage = 230.0f, .current = 2.0f, .frequency = 50.0f,
    .active = 368.0f, .apparent = 460.0f, .reactive = 276.0f, .power_factor = 0.8f,
    .import_kwh = 120.5f, .export_kwh = 5.25f,
    .import_kvarh = 30.0f, .export_kvarh = 1.5f
};

// Коды скорости и чётности хранятся в ОЗУ, USART1 стенда не перенастраивается.
static struct {
    uint16_t period, pulse_ms, parity, baud, ct1, ct2, pulse_mode;
    uint16_t scroll_bcd, pulse_weight, energy_mode;
} config = {
    .period = 60, .pulse_ms = 100, .ct1 = 5, .ct2 = 5, .pulse_mode = 4,
    .pulse_weight = 1, .energy_mode = 2
};

// IEEE 754: передаём биты float, старшее слово первым.
static void put_float(uint16_t* out, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    out[0] = (uint16_t)(bits >> 16);
    out[1] = (uint16_t)bits;
}

static float total(float imported, float exported)
{
    if (config.energy_mode == 1)
        return imported;
    return config.energy_mode == 2 ? imported + exported : imported - exported;
}

nmbs_error SDM120_ReadInputs(uint16_t address, uint16_t quantity, uint16_t* out)
{
    if ((address | quantity) & 1U)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    for (unsigned i = 0; i < quantity; i += 2)
    {
        unsigned reg = address + i;
        float value;
        switch (reg)
        {
            case 0x0000: value = sdm120.voltage; break;
            case 0x0006: value = sdm120.current; break;
            case 0x000C: value = sdm120.active; break;
            case 0x0012: value = sdm120.apparent; break;
            case 0x0018: value = sdm120.reactive; break;
            case 0x001E: value = sdm120.power_factor; break;
            case 0x0046: value = sdm120.frequency; break;
            case 0x0048: value = sdm120.import_kwh; break;
            case 0x004A: value = sdm120.export_kwh; break;
            case 0x004C: value = sdm120.import_kvarh; break;
            case 0x004E: value = sdm120.export_kvarh; break;
            case 0x0102: value = sdm120.current_demand; break;
            case 0x0108: value = sdm120.max_current_demand; break;
            case 0x0156: value = total(sdm120.import_kwh, sdm120.export_kwh); break;
            case 0x0158: value = total(sdm120.import_kvarh, sdm120.export_kvarh); break;
            default:
                if (reg < 0x0054 || reg > 0x005E)
                    return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
                value = sdm120.demand[(reg - 0x0054) / 2U];
                break;
        }
        put_float(out + i, value);
    }
    return NMBS_ERROR_NONE;
}

// Уставки передаются как float, но допускают только целые значения.
typedef struct {
    uint16_t address;
    uint16_t* field;
    uint16_t min, max;
} Setting;

static const Setting settings[] = {
    {0x0002, &config.period,      0, 60},
    {0x000C, &config.pulse_ms,   60, 200},
    {0x0012, &config.parity,      0, 3},
    {0x001C, &config.baud,        0, 5},
    {0x0032, &config.ct1,         5, 9999},
    {0x0034, &config.ct2,         1, 5},
    {0x0056, &config.pulse_mode,  1, 8}
};

static const Setting* find_setting(unsigned address)
{
    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); i++)
        if (settings[i].address == address)
            return &settings[i];
    return NULL;
}

nmbs_error SDM120_ReadHolding(uint16_t address, uint16_t quantity, uint16_t* out,
                             uint8_t slave_id, uint32_t serial)
{
    if (quantity == 1)
    {
        switch (address)
        {
            case 0xF900: *out = config.scroll_bcd; break;
            case 0xF910: *out = config.pulse_weight; break;
            case 0xF920: *out = config.energy_mode; break;
            default: return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
        }
        return NMBS_ERROR_NONE;
    }
    if (address == 0xFC00 && quantity == 2)
    {
        out[0] = (uint16_t)(serial >> 16);
        out[1] = (uint16_t)serial;
        return NMBS_ERROR_NONE;
    }
    if ((address | quantity) & 1U)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    for (unsigned i = 0; i < quantity; i += 2)
    {
        unsigned reg = address + i;
        if (reg == 0x0000)
            put_float(out + i, sdm120.demand_time);
        else if (reg == 0x0014)
            put_float(out + i, slave_id);
        else
        {
            const Setting* setting = find_setting(reg);
            if (!setting)
                return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
            put_float(out + i, *setting->field);
        }
    }
    return NMBS_ERROR_NONE;
}

static nmbs_error write_word(uint16_t address, uint16_t word)
{
    switch (address)
    {
        case 0xF010:
            if (word != 0)
                return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
            memset(sdm120.demand, 0, sizeof(sdm120.demand));
            sdm120.current_demand = sdm120.max_current_demand = sdm120.demand_time = 0;
            break;
        case 0xF900:
            if (word > 0x30 || (word & 0x0F) > 9)
                return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
            config.scroll_bcd = word;
            break;
        case 0xF910:
            if (word > 6)
                return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
            config.pulse_weight = word;
            break;
        case 0xF920:
            if (word < 1 || word > 3)
                return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
            config.energy_mode = word;
            break;
        default: return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }
    return NMBS_ERROR_NONE;
}

nmbs_error SDM120_WriteHolding(uint16_t address, uint16_t quantity, const uint16_t* values,
                              uint8_t* pending_id)
{
    // FC16 записывает только один параметр, даже если соседний тоже доступен.
    if (quantity == 1)
        return write_word(address, values[0]);
    const Setting* setting = find_setting(address);
    if (quantity != 2 || (!setting && address != 0x0014))
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    uint32_t bits = ((uint32_t)values[0] << 16) | values[1];
    float value;
    memcpy(&value, &bits, sizeof(value));
    // До преобразования в целое отсекаем также NaN и бесконечность.
    if (!(value >= 0 && value <= 9999) || value != (uint16_t)value)
        return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
    uint16_t n = (uint16_t)value;
    if (address == 0x0014)
    {
        if (n < 1 || n > 247)
            return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
        *pending_id = (uint8_t)n;
        return NMBS_ERROR_NONE;
    }
    if (n < setting->min || n > setting->max ||
        (address == 0x000C && n != 60 && n != 100 && n != 200) ||
        (address == 0x001C && n != 0 && n != 1 && n != 2 && n != 5) ||
        (address == 0x0034 && n != 1 && n != 5) ||
        (address == 0x0056 && (n == 3 || n == 7)))
        return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
    *setting->field = n;
    return NMBS_ERROR_NONE;
}

#endif
