#ifndef INC_GMG12864_06D_
#define INC_GMG12864_06D_

#include "stdbool.h"

#define CS_ON GPIOA->BSRR = GPIO_BSRR_BR0; //Для
#define CS_OFF GPIOA->BSRR = GPIO_BSRR_BS0; //работы SPI1

#define DC_COMMAND GPIOA->BSRR = GPIO_BSRR_BR2; //Для
#define DC_DATA GPIOA->BSRR = GPIO_BSRR_BS2; //передачи данных/команд

#define RST_HIGH GPIOA->BSRR = GPIO_BSRR_BS1 //Пока дисплей работает должен быть HIGH
#define RST_LOW GPIOA->BSRR = GPIO_BSRR_BR1 //LOW для сброса, потом вернуть в HIGH

void CMSIS_GMG12854_SPI1_Init(void); //Transmit only master 36 MHz ВЫЗЫВАТЬ ПЕРЕД ИНИЦИАЛИЗАЦИЕЙ DMA
bool CMSIS_SPI_DMA_Transmit_Data_8bit(volatile char *data, uint16_t size_data); //Передача данных для GMG12864_06D
void CMSIS_DMA1_Channel3_Init(void); //Read from memory, memory size 8-bits, peripheral size 8-bits

#endif // INC_GMG12864_06D_

