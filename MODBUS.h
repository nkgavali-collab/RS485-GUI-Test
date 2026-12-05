/* 
 * File:   MODBUS.h
 * Author: ng40740
 *
 * Created on August 31, 2018, 12:31 PM
 */

#ifndef MODBUS_H
#define	MODBUS_H

#include <xc.h>
#include "Macros.h"
#include "Schedular.h"
#include "bizLogic.h"

#ifdef	__cplusplus
extern "C" {
#endif
    
//    
//------------------------------------------------------------------------------     
// MODBUS Protocol - Read Holding Registers
//------------------------------------------------------------------------------
//                  ADDRESS - Fun Code - Start Address - Num of Reg  - CRC
// Master->Slave    0x80    -  0x03    - HByte-LByte   - HByte-LByte - CRC
// -----------------------------------------------------------------------------    
//                  ADDRESS - Fun Code - DataBytes - Data (n/2) - CRC    
// Slave->Master    0x80    -  0x03    - 2*NumReg  - Data       - CRC 
//------------------------------------------------------------------------------
    
//------------------------------------------------------------------------------    
// MODBUS Protocol - Preset Multiple Registers    
// -----------------------------------------------------------------------------
//                  ADDRESS - Fun Code - Start Address - Num of Reg  - NumBytes - Data  - CRC
// Master->Slave    0x80    -  0x10    - HByte-LByte   - HByte-LByte - Bytes    - Bytes - CRC
// -----------------------------------------------------------------------------    
//                  ADDRESS - Fun Code - Start Address - Num of Reg  - CRC 
// Slave->Master    0x80    -  0x10    - HByte-LByte   - HByte-LByte - CRC
//------------------------------------------------------------------------------
// 80 03 00 01 00 01 CB DB - Read one variable


// MODBUS Commands
#define THIS_DEVICE_ADDRESS         (uCHAR)0x80     // Align to KWP2K    
#define READ_HOLDING_REGISTERS      (uCHAR)0x03  
#define PRESET_SINGLE_REGISTER      (uCHAR)0x06
#define PRESET_MULTIPLE_REGISTERS   (uCHAR)0x10   
    
#define ENABLE_RX_ISR               (IEC0bits.U1RXIE = 1)  
#define DISBLE_RX_ISR               (IEC0bits.U1RXIE = 0)  

// Variables
extern uCHAR messageBuffer[100]; // 100bytes 
extern uCHAR receiveByteLen;
extern uINT  modbusTimeoutCounter;

extern uCHAR flagSlaveAdd; //= NO;


//functions
void createTableForMODBUS           (void);
uINT ModBus_CRC16                   (uCHAR * Buffer, uINT Length);
void stateMachineForReceiveFrame    (uCHAR recByte);
void decodeRecieveMessage           (void);
void clearBuffer                    (uCHAR *buffer, uCHAR index, uCHAR bufLen);


#ifdef	__cplusplus
}
#endif

#endif	/* MODBUS_H */

