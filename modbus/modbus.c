#include "modbus.h"
#include "usart.h"
/*
   This example application sets up an RTU server and handles modbus requests

   While the nanoModbus stack is compatible with all function codes, this server 
   implementation specifically supports the following function codes:
   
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
// A single nmbs_bitfield variable can keep 2000 coils
nmbs_bitfield server_coils = {0};
uint16_t server_registers[REGS_ADDR_MAX + 1] = {0};
// Read-only data: discrete inputs and input registers
nmbs_bitfield server_discrete_inputs = {0};
uint16_t server_input_registers[INPUT_REGS_ADDR_MAX + 1] = {0};

// Circular buffer for UART RX
static uint8_t rx_buffer[RX_BUFFER_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;
uint8_t  rx_byte;

static uint32_t uid_32bit = 0;
static uint16_t fw_version = 0x0100; // 1.0.0
static uint8_t modbus_slave_id = RTU_SERVER_ADDRESS;
static uint16_t measured_voltage_x100 = 1;      // 0 -> 0.00 V
static uint16_t measured_current_x1000 = 2;     // 0 -> 0.000 A
static uint16_t measured_power_x10 = 3;         // 0 -> 0.0 W
static uint32_t energy_counter_wh = 4;
static uint32_t uptime_seconds = 0;
static uint32_t last_uptime_ms = 0;
static uint16_t last_reset_cause = 2;

int32_t read_serial(uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg);
int32_t write_serial(const uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg);
//---------------------------------------------------------------------------
void onError(void) 
{
    // Trap here
    while(1);
}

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

//--------------------FC 01 (0x01) Read Coils-------------------------------------------------------
static nmbs_error handle_read_coils(uint16_t address, uint16_t quantity, nmbs_bitfield coils_out, uint8_t unit_id, void* arg) 
{
    if (address + quantity > COILS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Read our coils values into coils_out
    for (int i = 0; i < quantity; i++) {
        bool value = nmbs_bitfield_read(server_coils, address + i);
        nmbs_bitfield_write(coils_out, i, value);
    }

    return NMBS_ERROR_NONE;
}

//--------------------FC 02 (0x02) Read Discrete Inputs-------------------------------------------------------
static nmbs_error handle_read_discrete_inputs(uint16_t address, uint16_t quantity, nmbs_bitfield inputs_out, uint8_t unit_id, void* arg) 
{
    if (address + quantity > DISCRETE_INPUTS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Read our discrete input values into inputs_out
    for (int i = 0; i < quantity; i++) 
	{
        bool value = nmbs_bitfield_read(server_discrete_inputs, address + i);
        nmbs_bitfield_write(inputs_out, i, value);
    }

    return NMBS_ERROR_NONE;
}

//--------------------FC 03 (0x03) Read Holding Registers-------------------------------------------------------
static nmbs_error handle_read_holding_registers(uint16_t address, uint16_t quantity, uint16_t* registers_out, uint8_t unit_id, void* arg) 
{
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

//--------------------FC 05 (0x05) Write Single Coil -------------------------------------------------------
static nmbs_error handle_write_single_coil(uint16_t address, bool value, uint8_t unit_id, void* arg) 
{
    if (address > COILS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Write coils values to our server_coils
        nmbs_bitfield_write(server_coils, address, value);

    return NMBS_ERROR_NONE;
}

//--------------------FC 06 (0x06) Write Single Register -------------------------------------------------------
static nmbs_error handle_write_single_register(uint16_t address, uint16_t value, uint8_t unit_id, void* arg)
{
    (void)unit_id;
    (void)arg;

    if (address > REGS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Write registers values to our server_registers
    //server_registers[address] = value;
    switch (address) 
	{
        case 0x0000:
            if (value != 12345U) 
			{
                return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
            }
            energy_counter_wh = 0;
            break;
        case 0x0001:
            if (value < 1U || value > 247U) 
			{
                return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
            }
            modbus_slave_id = (uint8_t)value;
            nmbs_server_create(&nmbs, modbus_slave_id, &platform_conf, &callbacks);
            break;
        default:
            break;
    }

    return NMBS_ERROR_NONE;
    
}

//--------------------FC 15 (0x0F) Write Multiple Coils -------------------------------------------------------
static nmbs_error handle_write_multiple_coils(uint16_t address, uint16_t quantity, const nmbs_bitfield coils, uint8_t unit_id, void* arg) 
{
    if (address + quantity > COILS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Write coils values to our server_coils
    for (int i = 0; i < quantity; i++) 
	{
        nmbs_bitfield_write(server_coils, address + i, nmbs_bitfield_read(coils, i));
    }

    return NMBS_ERROR_NONE;
}

//--------------------FC 16 (0x10) Write Multiple Registers -------------------------------------------------------
static nmbs_error handle_write_multiple_registers(uint16_t address, uint16_t quantity, const uint16_t* registers, uint8_t unit_id, void* arg) 
{
    (void)unit_id;
    (void)arg;

    if (address + quantity > REGS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Write registers values to our server_registers
    for (int i = 0; i < quantity; i++)
    {
        //server_registers[address + i] = registers[i];
	    switch (address) 
		{
	        case 0x0000:
	            if (registers[0] != 12345U) 
				{
	                return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
	            }
	            energy_counter_wh = 0;
	            break;
	        case 0x0001:
	            if (registers[0] < 1U || registers[0] > 247U) 
				{
	                return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
	            }
	            modbus_slave_id = (uint8_t)registers[0];
	            nmbs_server_create(&nmbs, modbus_slave_id, &platform_conf, &callbacks);
	            break;
	        default:
	            break;
	    }

    }

    return NMBS_ERROR_NONE;
}

void Modbus_Init(void)
{
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    // Squeeze 96-bit UID into 32-bit (XORing the 3 words)
    uint32_t uid0 = HAL_GetUIDw0();
    uint32_t uid1 = HAL_GetUIDw1();
    uint32_t uid2 = HAL_GetUIDw2();
    uid_32bit = uid0 ^ uid1 ^ uid2;
    last_reset_cause = get_reset_cause_code();
    last_uptime_ms = HAL_GetTick();
	
    // Initialize nanoMODBUS platform conf
    nmbs_platform_conf_create(&platform_conf);
    platform_conf.transport = NMBS_TRANSPORT_RTU;
    platform_conf.read = read_serial;
    platform_conf.write = write_serial;
    platform_conf.arg = NULL;
	
    // Initialize nanoMODBUS callbacks
    nmbs_callbacks_create(&callbacks);
    callbacks.read_coils               = handle_read_coils;
    callbacks.read_discrete_inputs     = handle_read_discrete_inputs;
    callbacks.read_holding_registers   = handle_read_holding_registers;
    callbacks.read_input_registers     = handle_read_input_registers;
    callbacks.write_single_coil        = handle_write_single_coil;
	callbacks.write_single_register    = handle_write_single_register;
	callbacks.write_multiple_coils     = handle_write_multiple_coils;
    callbacks.write_multiple_registers = handle_write_multiple_registers;
    
    // Create the modbus server
    nmbs_error err = nmbs_server_create(&nmbs, RTU_SERVER_ADDRESS, &platform_conf, &callbacks);
    if (err != NMBS_ERROR_NONE) 
	{
        onError();
    }
    nmbs_set_read_timeout(&nmbs, 10);
    nmbs_set_byte_timeout(&nmbs, 5);
}

void Modbus_Process(void) 
{ 
    nmbs_error err;
	update_runtime_counters();
    err = nmbs_server_poll(&nmbs);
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
    uint16_t n = 0;
    uint32_t t0 = HAL_GetTick();
    while (n < count) 
	{
        if (rx_head != rx_tail) 
		{
            buf[n++] = rx_buffer[rx_tail];
            rx_tail = (uint16_t)((rx_tail + 1u) % RX_BUFFER_SIZE);
            t0 = HAL_GetTick();
        } 
		else if (byte_timeout_ms >= 0 && (HAL_GetTick() - t0) > (uint32_t)byte_timeout_ms) 
		{
            break;
        }
    }
    return n;  
}

int32_t write_serial(const uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg)
{
	(void)arg; 
    HAL_StatusTypeDef status = HAL_UART_Transmit(&huart1, (uint8_t*)buf, count, byte_timeout_ms > 0 ? byte_timeout_ms * count : HAL_MAX_DELAY);
	rx_tail = rx_head; /* throw away echo if RE doesn't turn off during transmission */
    return (status == HAL_OK) ? (int32_t)count : 0;
}//---------------------------------------------------------------------------


/* UART RX interrupt callback */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) 
{
    if (huart->Instance == USART1) 
    {
        uint16_t next_head = (rx_head + 1) % RX_BUFFER_SIZE;
        if (next_head != rx_tail) 
		{
            rx_buffer[rx_head] = rx_byte;
            rx_head = next_head;
        }
	    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);  // recieve again
    }
}

