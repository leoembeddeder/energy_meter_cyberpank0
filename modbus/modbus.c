#include "modbus.h"
#if METER_MODEL == METER_DRT301M
#include "drt301m.h"
#else
#include "sdm120.h"
#endif
#include "usart.h"
/*
   This example application sets up an RTU server and handles modbus requests

   SDM120: FC03, FC04, FC16. DRT-301M and legacy bench functions:
   
   FC 01 (0x01) Read Coils
   FC 02 (0x02) Read Discrete Inputs
   FC 03 (0x03) Read Holding Registers
   FC 04 (0x04) Read Input Registers
   FC 05 (0x05) Write Single Coil
   FC 06 (0x06) Write Single Register
   FC 15 (0x0F) Write Multiple Coils
   FC 16 (0x10) Write Multiple Registers
*/

static nmbs_platform_conf platform_conf;
static nmbs_callbacks callbacks;
static nmbs_t nmbs;

// usart recieve circular buffer
static volatile circular_buffer modbus_usart_rx_cb;
uint8_t  rx_byte;

//---------------------------------------------------------------------------
#if METER_MODEL == METER_DRT301M
// A single nmbs_bitfield variable can keep 2000 coils
nmbs_bitfield server_coils = {0};
uint16_t server_registers[REGS_ADDR_MAX + 1] = {0};
// Read-only data: discrete inputs and input registers
nmbs_bitfield server_discrete_inputs = {0};
uint16_t server_input_registers[INPUT_REGS_ADDR_MAX + 1] = {0};
#endif

//---------------------------------------------------------------------------
// measured sensor data variable
static uint32_t uid_32bit = 0;
static uint8_t modbus_slave_id = RTU_SERVER_ADDRESS;
static uint8_t pending_slave_id = 0;
#if METER_MODEL == METER_DRT301M
static uint16_t fw_version = 0x0100; // 1.0.0
static uint16_t measured_voltage_x100 = 1;      // 0 -> 0.00 V
static uint16_t measured_current_x1000 = 2;     // 0 -> 0.000 A
static uint16_t measured_power_x10 = 3;         // 0 -> 0.0 W
static uint32_t energy_counter_wh = 4;
static uint32_t uptime_seconds = 0;
static uint32_t last_uptime_ms = 0;
static uint16_t last_reset_cause = 2;
#endif

// 16 LED output coils
static uint8_t LED1 = 0;
static uint8_t LED2 = 0;
static uint8_t LED3 = 0;
static uint8_t LED4 = 0;
static uint8_t LED5 = 0;
static uint8_t LED6 = 0;
static uint8_t LED7 = 0;
static uint8_t LED8 = 0;
static uint8_t LED9 = 0;
static uint8_t LED10 = 0;
static uint8_t LED11 = 0;
static uint8_t LED12 = 0;
static uint8_t LED13 = 0;
static uint8_t LED14 = 0;
static uint8_t LED15 = 0;
static uint8_t LED16 = 0;

// 16 Button input coils
static uint8_t BTN1 = 0;
static uint8_t BTN2 = 0;
static uint8_t BTN3 = 0;
static uint8_t BTN4 = 0;
static uint8_t BTN5 = 0;
static uint8_t BTN6 = 0;
static uint8_t BTN7 = 0;
static uint8_t BTN8 = 0;
static uint8_t BTN9 = 0;
static uint8_t BTN10 = 0;
static uint8_t BTN11 = 0;
static uint8_t BTN12 = 0;
static uint8_t BTN13 = 0;
static uint8_t BTN14 = 0;
static uint8_t BTN15 = 0;
static uint8_t BTN16 = 0;

//---------------------------------------------------------------------------
int32_t read_serial(uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg);
int32_t write_serial(const uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg);
//---------------------------------------------------------------------------
void onError(void) 
{
    // Trap here
    while(1);
}

#if METER_MODEL == METER_DRT301M
static void update_runtime_counters(void) 
{
    uint32_t now_ms = HAL_GetTick();
    uint32_t elapsed_ms = now_ms - last_uptime_ms;
    if (elapsed_ms >= 1000U) 
	{
        uint32_t seconds = elapsed_ms / 1000U;
        uptime_seconds += seconds;
        last_uptime_ms += seconds * 1000U;
    }
}

static uint16_t get_reset_cause_code(void) 
{
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST)) 
	{
        return 1;
    }
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)) 
	{
        return 2;
    }
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) 
	{
        return 3;
    }
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)) 
	{
        return 4;
    }
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)) 
	{
        return 5;
    }
    return 1;
}

// FC01 и FC02 читают разные массивы, но первый запрошенный бит всегда идёт в бит 0 ответа.
static nmbs_error read_bits(uint16_t address, uint16_t quantity, const nmbs_bitfield source,
                            uint16_t max_address, nmbs_bitfield out)
{
    if (address + quantity > max_address + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    for (uint16_t i = 0; i < quantity; i++)
    {
        bool value = nmbs_bitfield_read(source, address + i);
        nmbs_bitfield_write(out, i, value);
    }

    return NMBS_ERROR_NONE;
}

//--------------------FC 01 (0x01) Read Coils-------------------------------------------------------
static nmbs_error handle_read_coils(uint16_t address, uint16_t quantity, nmbs_bitfield coils_out, uint8_t unit_id, void* arg)
{
    (void)unit_id;
    (void)arg;
    return read_bits(address, quantity, server_coils, COILS_ADDR_MAX, coils_out);
}

//--------------------FC 02 (0x02) Read Discrete Inputs-------------------------------------------------------
static nmbs_error handle_read_discrete_inputs(uint16_t address, uint16_t quantity, nmbs_bitfield inputs_out, uint8_t unit_id, void* arg)
{
    (void)unit_id;
    (void)arg;
    return read_bits(address, quantity, server_discrete_inputs, DISCRETE_INPUTS_ADDR_MAX, inputs_out);
}

//--------------------FC 03 (0x03) Read Holding Registers-------------------------------------------------------
static nmbs_error handle_read_holding_registers(uint16_t address, uint16_t quantity, uint16_t* registers_out, uint8_t unit_id, void* arg) 
{
    // Сохраняем служебные регистры стенда 0..2 отдельно от карты DRT-301M.
    if (address >= DRT_VOLTAGE)
        return DRT301M_ReadRegisters(address, quantity, registers_out);

    if (address + quantity > REGS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Read our registers values into registers_out
    for (int i = 0; i < quantity; i++)
    {
    	uint16_t addr = address + i;
        //registers_out[i] = server_registers[address + i];
		switch (addr) 
		{
			case 0x0000:
				registers_out[i] = uid_32bit;
				break;
			case 0x0001:
				registers_out[i] = modbus_slave_id;
				break;
			case 0x0002:
				registers_out[i] = 2;
				break;
			default:
				break;
		}
    }

    return NMBS_ERROR_NONE;
}

//--------------------FC 04 (0x04) Read Input Registers -------------------------------------------------------
static nmbs_error handle_read_input_registers(uint16_t address, uint16_t quantity, uint16_t* registers_out, uint8_t unit_id, void* arg) 
{
    if (address + quantity > INPUT_REGS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Read our input registers values into registers_out
    for (int i = 0; i < quantity; i++)
    {
    	uint16_t addr = address + i;
        //registers_out[i] = server_input_registers[address + i];
		switch (addr) {
			case 0x0000:
				registers_out[i] = measured_voltage_x100;
				break;
			case 0x0001:
				registers_out[i] = measured_current_x1000;
				break;
			case 0x0002:
				registers_out[i] = measured_power_x10;
				break;
			case 0x0003:
				registers_out[i] = (energy_counter_wh >> 16) & 0xFFFFU;
				break;
			case 0x0004:
				registers_out[i] = energy_counter_wh & 0xFFFFU;
				break;
			case 0x0005:
				registers_out[i] = (uptime_seconds >> 16) & 0xFFFFU;
				break;
			case 0x0006:
				registers_out[i] = uptime_seconds & 0xFFFFU;
				break;
			case 0x0007:
				registers_out[i] = fw_version;
				break;
			case 0x0008:
				registers_out[i] = last_reset_cause;
				break;
			default:
				break;
	    }
    }
	
    return NMBS_ERROR_NONE;
}

// FC05 и FC15 проверяют весь диапазон до записи первого бита.
static nmbs_error write_coils(uint16_t address, uint16_t quantity, const uint8_t* coils)
{
    if (address + quantity > COILS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    for (uint16_t i = 0; i < quantity; i++)
    {
        bool value = nmbs_bitfield_read(coils, i);
        nmbs_bitfield_write(server_coils, address + i, value);
    }

    return NMBS_ERROR_NONE;
}

//--------------------FC 05 (0x05) Write Single Coil -------------------------------------------------------
static nmbs_error handle_write_single_coil(uint16_t address, bool value, uint8_t unit_id, void* arg)
{
    (void)unit_id;
    (void)arg;
    uint8_t coil = (uint8_t)value;
    return write_coils(address, 1, &coil);
}

// FC06 и FC16 используют одни и те же правила записи.
static nmbs_error write_registers(uint16_t address, uint16_t quantity, const uint16_t* registers)
{
    bool reset_energy = false;
    uint8_t new_id = modbus_slave_id;

    // Сначала проверяем весь запрос, чтобы ошибка в следующем регистре не сбросила энергию.
    for (uint16_t i = 0; i < quantity; i++)
    {
        switch (address + i)
        {
            case 0x0000:
                if (registers[i] != 12345U)
                    return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
                reset_energy = true;
                break;
            case 0x0001:
                if (registers[i] < 1U || registers[i] > 247U)
                    return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
                new_id = (uint8_t)registers[i];
                break;
            default:
                return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
        }
    }

    if (reset_energy)
        energy_counter_wh = 0;
    if (new_id != modbus_slave_id)
        pending_slave_id = new_id;

    return NMBS_ERROR_NONE;
}

//--------------------FC 06 (0x06) Write Single Register -------------------------------------------------------
static nmbs_error handle_write_single_register(uint16_t address, uint16_t value, uint8_t unit_id, void* arg)
{
    (void)unit_id;
    (void)arg;
    return write_registers(address, 1, &value);
}

//--------------------FC 15 (0x0F) Write Multiple Coils -------------------------------------------------------
static nmbs_error handle_write_multiple_coils(uint16_t address, uint16_t quantity, const nmbs_bitfield coils, uint8_t unit_id, void* arg)
{
    (void)unit_id;
    (void)arg;
    return write_coils(address, quantity, coils);
}

//--------------------FC 16 (0x10) Write Multiple Registers -------------------------------------------------------
static nmbs_error handle_write_multiple_registers(uint16_t address, uint16_t quantity, const uint16_t* registers, uint8_t unit_id, void* arg) 
{
    (void)unit_id;
    (void)arg;

    // По протоколу DRT-301M настройки записываются только через FC16.
    if (address >= DRT_VOLTAGE)
        return DRT301M_WriteRegisters(address, quantity, registers);

    return write_registers(address, quantity, registers);
}

#else
// У SDM120 собственная карта с адреса 0, без служебных регистров стенда.
static nmbs_error handle_read_holding_registers(uint16_t address, uint16_t quantity, uint16_t* out,
                                              uint8_t unit_id, void* arg)
{
    (void)unit_id;
    (void)arg;
    return SDM120_ReadHolding(address, quantity, out, modbus_slave_id, uid_32bit);
}

static nmbs_error handle_read_input_registers(uint16_t address, uint16_t quantity, uint16_t* out,
                                            uint8_t unit_id, void* arg)
{
    (void)unit_id;
    (void)arg;
    return SDM120_ReadInputs(address, quantity, out);
}

static nmbs_error handle_write_multiple_registers(uint16_t address, uint16_t quantity,
                                                 const uint16_t* values, uint8_t unit_id, void* arg)
{
    (void)arg;
    if (unit_id == 0)
        return NMBS_ERROR_NONE;
    return SDM120_WriteHolding(address, quantity, values, &pending_slave_id);
}
#endif

static void configure_server(uint8_t slave_id)
{
    if (nmbs_server_create(&nmbs, slave_id, &platform_conf, &callbacks) != NMBS_ERROR_NONE)
        onError();

    // При создании сервера nanoMODBUS сбрасывает оба таймаута.
    nmbs_set_read_timeout(&nmbs, 10);
    nmbs_set_byte_timeout(&nmbs, 5);
    modbus_slave_id = slave_id;
}

void Modbus_Init(void)
{
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    // Squeeze 96-bit UID into 32-bit (XORing the 3 words)
    uint32_t uid0 = HAL_GetUIDw0();
    uint32_t uid1 = HAL_GetUIDw1();
    uint32_t uid2 = HAL_GetUIDw2();
    uid_32bit = uid0 ^ uid1 ^ uid2;
#if METER_MODEL == METER_DRT301M
    drt301m.meter_number = uid_32bit;
    last_reset_cause = get_reset_cause_code();
    last_uptime_ms = HAL_GetTick();
#endif
	
    // Initialize nanoMODBUS platform conf
    nmbs_platform_conf_create(&platform_conf);
    platform_conf.transport = NMBS_TRANSPORT_RTU;
    platform_conf.read = read_serial;
    platform_conf.write = write_serial;
    platform_conf.arg = NULL;
	
    // Initialize nanoMODBUS callbacks
    nmbs_callbacks_create(&callbacks);
#if METER_MODEL == METER_DRT301M
    callbacks.read_coils               = handle_read_coils;
    callbacks.read_discrete_inputs     = handle_read_discrete_inputs;
    callbacks.write_single_coil        = handle_write_single_coil;
    callbacks.write_single_register    = handle_write_single_register;
    callbacks.write_multiple_coils     = handle_write_multiple_coils;
#endif
    callbacks.read_holding_registers   = handle_read_holding_registers;
    callbacks.read_input_registers     = handle_read_input_registers;
    callbacks.write_multiple_registers = handle_write_multiple_registers;
    
    configure_server(RTU_SERVER_ADDRESS);
}

void Modbus_Process(void) 
{ 
    nmbs_error err;
#if METER_MODEL == METER_DRT301M
    update_runtime_counters();
#endif
    err = nmbs_server_poll(&nmbs);
    // Меняем адрес после обработки кадра: ответ должен уйти со старым адресом.
    if (err == NMBS_ERROR_NONE && pending_slave_id != 0)
    {
        configure_server(pending_slave_id);
    }
    pending_slave_id = 0;

    // This will probably never happen, since we don't return < 0 in our platform funcs
    if (err == NMBS_ERROR_TRANSPORT)
	{
        onError();
    }         
}

 
//*****************************************************************************
int32_t read_serial(uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg)
{
    (void)arg;
    const uint32_t start_tick = HAL_GetTick();
    uint16_t  i = 0;
    while (i < count)
    {
        if (!cb_is_empty(&modbus_usart_rx_cb))
        {
            // Ensure atomic access to modbus_usart_rx_cb
            __disable_irq();
            buf[i] = cb_consume(&modbus_usart_rx_cb);
            __enable_irq();
            i++;
        }
        else
        {
            // Abort in case of timeout
            const uint32_t this_tick = HAL_GetTick();
            const int32_t elapsed_ms = this_tick - start_tick;
            if (elapsed_ms > byte_timeout_ms && byte_timeout_ms >= 0)
            {
                break;
            }
        }
    };
    return i == count ? count : 0;
}

int32_t write_serial(const uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg)
{
	(void)arg; 
    HAL_StatusTypeDef status = HAL_UART_Transmit(&huart1, (uint8_t*)buf, count, byte_timeout_ms > 0 ? byte_timeout_ms * count : HAL_MAX_DELAY);
    return (status == HAL_OK) ? (int32_t)count : 0;
}//---------------------------------------------------------------------------


/* UART RX interrupt callback */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) 
{
    if (huart->Instance == USART1) 
    {
        cb_produce(&modbus_usart_rx_cb, rx_byte);
	    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);  // recieve again
    }
}
