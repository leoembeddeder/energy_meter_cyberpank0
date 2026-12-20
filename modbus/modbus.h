#ifndef MODBUS_H
#define	MODBUS_H

#include <stdint.h>
#include "uart_ring.h"
#include "nanomodbus.h"

#define RX_BUFFER_SIZE 256
// Define number of coils and registers for the server
#define COILS_ADDR_MAX 32
#define REGS_ADDR_MAX 2  // Только служебные регистры стенда, не карта DRT-301M.

// Define number of discrete inputs and input registers for the server
#define DISCRETE_INPUTS_ADDR_MAX 32
#define INPUT_REGS_ADDR_MAX 16

// Our RTU address
#define RTU_SERVER_ADDRESS 1

// Expose server data arrays for external population
extern nmbs_bitfield server_coils;
extern uint16_t server_registers[];
extern nmbs_bitfield server_discrete_inputs;
extern uint16_t server_input_registers[];
    
void Modbus_Init(void);
void Modbus_Process(void);


#endif	/* MODBUS_H */

