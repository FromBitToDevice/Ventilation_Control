#include "main.h"
#include "stm32_cmsis_system_configuration.h"
#include "GMG12864_06D_lib.h"
#include "BME280_lib.h"

BME280_Status bme_status = BME280_ERR_NOT_INITIALIZED; //Статус датчика. Всегда виден в отладчике

int main(void)
{
	CMSIS_Serial_Wire_Enable();
	CMSIS_RCC_configuration_72MHz();
	CMSIS_SysTick_Timer_init();
	CMSIS_GMG12854_SPI1_Init();
	Delay_ms(10);
	//CMSIS_PC13_Output_PushPull_Init();
	//CMSIS_SPI_DMA_Transmit_Data_8bit(volatile char *data, uint16_t size_data);
	CMSIS_DMA1_Channel3_Init();
	CMSIS_BME280_I2C1_Init();
	
	bme_status = BME280_Init(); //Сканируем шину и идентифицируем датчик
	if (bme_status != BME280_OK)
	{
		//Тут обрабатываем ошибку
	}
	
	while (1)
	{
		//GPIOC->BSRR = GPIO_BSRR_BR13;
		//Delay_ms(250);
		//GPIOC->BSRR = GPIO_BSRR_BS13;
		//Delay_ms(250);
	}  //Конец главного while
}  // Конец main

