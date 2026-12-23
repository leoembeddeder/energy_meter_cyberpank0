#include "meter_config.h"
#include "meter_rtc.h"
#include "main.h"

#if METER_MODEL == METER_DRT301M

// INITS не отличает 2000 год от сброшенного календаря. Метка живёт вместе с RTC.
#define CALENDAR_MARK 0x44525431U
#define RTC_SYNC_MS   10U

static bool ready;

static bool wait_flag(volatile const uint32_t* reg, uint32_t mask, uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    while ((*reg & mask) == 0U)
    {
        if (HAL_GetTick() - start >= timeout_ms)
            return false;
    }
    return true;
}

static bool start_clock(void)
{
    // Переключение с другого источника потребовало бы сброса всего домена VBAT.
    uint32_t source = __HAL_RCC_GET_RTC_SOURCE();
    if (source != RCC_RTCCLKSOURCE_DISABLE && source != RCC_RTCCLKSOURCE_LSE)
        return false;

    if ((RCC->BDCR & RCC_BDCR_LSEON) == 0U)
    {
        __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_MEDIUMLOW);
        __HAL_RCC_LSE_CONFIG(RCC_LSE_ON_RTC_ONLY);
    }
    if (!wait_flag(&RCC->BDCR, RCC_BDCR_LSERDY, LSE_STARTUP_TIMEOUT))
        return false;

    __HAL_RCC_RTC_CONFIG(RCC_RTCCLKSOURCE_LSE);
    __HAL_RCC_RTC_ENABLE();
    __HAL_RCC_RTCAPB_CLK_ENABLE();
    return __HAL_RCC_GET_RTC_SOURCE() == RCC_RTCCLKSOURCE_LSE &&
           (RCC->BDCR & RCC_BDCR_RTCEN) != 0U;
}

static uint32_t bcd(uint8_t value)
{
    return (value / 10U) * 16U + value % 10U;
}

static uint8_t decimal(uint32_t byte)
{
    return (uint8_t)((byte >> 4) * 10U + (byte & 0xFU));
}

static bool update_calendar(const uint8_t* fields)
{
    RTC->WPR = 0xCAU;
    RTC->WPR = 0x53U;

    bool ok = true;
    if (fields != NULL)
    {
        // Одна остановка счётчика для обоих регистров исключает смену даты между записями.
        SET_BIT(RTC->ICSR, RTC_ICSR_INIT);
        ok = wait_flag(&RTC->ICSR, RTC_ICSR_INITF, RTC_SYNC_MS);
        if (ok)
        {
            uint32_t weekday = fields[3] == 0U ? 7U : fields[3];
            CLEAR_BIT(RTC->CR, RTC_CR_FMT | RTC_CR_BYPSHAD);
            CLEAR_BIT(RTC->ICSR, RTC_ICSR_BIN);
            RTC->PRER = (127U << RTC_PRER_PREDIV_A_Pos) | 255U; // 32768 / 128 / 256 = 1 Гц
            RTC->TR = (bcd(fields[2]) << RTC_TR_HU_Pos) |
                      (bcd(fields[1]) << RTC_TR_MNU_Pos) | bcd(fields[0]);
            RTC->DR = (bcd(fields[6]) << RTC_DR_YU_Pos) | (weekday << RTC_DR_WDU_Pos) |
                      (bcd(fields[5]) << RTC_DR_MU_Pos) | bcd(fields[4]);
        }
    }

    // После сброса CPU и после установки времени ждём обновления теневых регистров.
    CLEAR_BIT(RTC->ICSR, RTC_ICSR_INIT);
    CLEAR_BIT(RTC->ICSR, RTC_ICSR_RSF);
    ok = ok && wait_flag(&RTC->ICSR, RTC_ICSR_RSF, RTC_SYNC_MS);
    RTC->WPR = 0xFFU;
    return ok;
}

void MeterRTC_Init(void)
{
    static const uint8_t initial[8] = {0, 0, 0, 6, 1, 1, 0, 20}; // 01.01.2000, суббота
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    ready = start_clock();
    if (ready)
    {
        // При обычном сбросе не перезаписываем ни дату, ни предделители.
        bool retained = TAMP->BKP0R == CALENDAR_MARK || (RTC->ICSR & RTC_ICSR_INITS) != 0U;
        ready = update_calendar(retained ? NULL : initial);
        if (ready)
            TAMP->BKP0R = CALENDAR_MARK;
    }
    HAL_PWR_DisableBkUpAccess();
}

bool MeterRTC_Read(uint8_t fields[8])
{
    if (!ready || !(RCC->BDCR & RCC_BDCR_LSERDY) || !(RTC->ICSR & RTC_ICSR_RSF))
        return false;

    // Чтение TR фиксирует дату до чтения DR, в том числе на границе суток.
    uint32_t time = RTC->TR;
    uint32_t date = RTC->DR;
    uint32_t weekday = (date & RTC_DR_WDU) >> RTC_DR_WDU_Pos;
    if (weekday == 0U)
        return false;
    fields[0] = decimal(time & 0x7FU);
    fields[1] = decimal((time >> RTC_TR_MNU_Pos) & 0x7FU);
    fields[2] = decimal((time >> RTC_TR_HU_Pos) & 0x3FU);
    fields[3] = (uint8_t)(weekday % 7U);
    fields[4] = decimal(date & 0x3FU);
    fields[5] = decimal((date >> RTC_DR_MU_Pos) & 0x1FU);
    fields[6] = decimal((date >> RTC_DR_YU_Pos) & 0xFFU);
    fields[7] = 20;
    return true;
}

bool MeterRTC_Set(const uint8_t fields[8])
{
    if (!ready || !(RCC->BDCR & RCC_BDCR_LSERDY))
        return false;
    HAL_PWR_EnableBkUpAccess();
    bool ok = update_calendar(fields);
    HAL_PWR_DisableBkUpAccess();
    return ok;
}

#endif
