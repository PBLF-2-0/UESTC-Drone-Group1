/* Keil MDK runtime entry hooks: vector table relocation and default fault handlers. */
#if defined(__ARMCC_VERSION)
#include "app.h"
#include "reg.h"
void SystemInit(void) { MMIO32(0xe000ed08u)=0x08000000u; }
void NMI_Handler(void) { app_panic(0xf001u); }
void HardFault_Handler(void) { app_panic(0xf003u); }
void MemManage_Handler(void) { app_panic(0xf001u); }
void BusFault_Handler(void) { app_panic(0xf001u); }
void UsageFault_Handler(void) { app_panic(0xf001u); }
void SVC_Handler(void) { app_panic(0xf001u); }
void DebugMon_Handler(void) { app_panic(0xf001u); }
#endif
