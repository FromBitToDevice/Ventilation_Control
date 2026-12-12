#include "main.h"
#include "GMG12864_06D_lib.h"


volatile bool dma_transmission_complete = true; //true - канал свободен, false - канал занят

/*------------------------------------------------------------Настройка SPI1-------------------------------------------------------------*/
void CMSIS_GMG12854_SPI1_Init(void) //Transmit only master 36 MHz
{
	SET_BIT(RCC->APB2ENR, RCC_APB2ENR_AFIOEN); //Включение альтернативных функций
	SET_BIT(RCC->APB2ENR, RCC_APB2ENR_SPI1EN); //Включение тактирования SPI1
	SET_BIT(RCC->APB2ENR, RCC_APB2ENR_IOPAEN); //Включение тактирования порта А
	
	//Chip select PA0
	MODIFY_REG(GPIOA->CRL, GPIO_CRL_CNF0_Msk, 0b00 << GPIO_CRL_CNF0_Pos); //PA0 Output Push-Pull 
	MODIFY_REG(GPIOA->CRL, GPIO_CRL_MODE0_Msk, 0b11 << GPIO_CRL_MODE0_Pos); //PA0 Output 50 MHz
	CS_OFF;
	
	//Reset PA1
	MODIFY_REG(GPIOA->CRL, GPIO_CRL_CNF1_Msk, 0b00 << GPIO_CRL_CNF1_Pos); //PA1 Output Push-Pull
	MODIFY_REG(GPIOA->CRL, GPIO_CRL_MODE1, 0b10 << GPIO_CRL_MODE1_Pos); //PA1 Output 2 MHz
	
	//DC (Data/Command) PA2
	MODIFY_REG(GPIOA->CRL, GPIO_CRL_CNF2_Msk, 0b00 << GPIO_CRL_CNF2_Pos); //PA2 Output Push-Pull
	MODIFY_REG(GPIOA->CRL, GPIO_CRL_MODE2_Msk, 0b11 << GPIO_CRL_MODE2_Pos); //PA2 Output 50 MHz 
	
	//SCK - PA5 (Alternate Function)
	MODIFY_REG(GPIOA->CRL, GPIO_CRL_CNF5_Msk, 0b10 << GPIO_CRL_CNF5_Pos); //PA5 Output Push-Pull (AF)
	MODIFY_REG(GPIOA->CRL, GPIO_CRL_MODE5_Msk, 0b11 << GPIO_CRL_MODE5_Pos); //PA5 Output 50 MHz
	
	//MOSI - PA7 (Alternate Function)
	MODIFY_REG(GPIOA->CRL, GPIO_CRL_CNF7_Msk, 0b10 << GPIO_CRL_CNF5_Pos); //PA7 Output Push-Pull (AF) Master
	MODIFY_REG(GPIOA->CRL, GPIO_CRL_MODE7_Msk, 0b11 << GPIO_CRL_MODE5_Pos); //PA7 Output 50 MHz
	
	MODIFY_REG(SPI1->CR1, SPI_CR1_BR_Msk, 0b000 << SPI_CR1_BIDIOE_Pos); // 72/2=36 МГц частота SPI
	
	SET_BIT(SPI1->CR1, SPI_CR1_CPOL); //Полярность 1
	SET_BIT(SPI1->CR1, SPI_CR1_CPHA); //Фаза 1
	
	CLEAR_BIT(SPI1->CR1, SPI_CR1_DFF); //8 битный формат
	
	CLEAR_BIT(SPI1->CR1, SPI_CR1_LSBFIRST); // MSB first
	
	SET_BIT(SPI1->CR1, SPI_CR1_SSM); //1 Softwarw slave management enabled
	SET_BIT(SPI1->CR1, SPI_CR1_SSI); //1 Softwarw slave management enabled (Internal SS high)
	
	SET_BIT(SPI1->CR1, SPI_CR1_MSTR); //Режим Master
	
	CLEAR_BIT(SPI1->CR1, SPI_CR1_RXONLY); //0, Full Duplex
	
	CLEAR_BIT(SPI1->CR1, SPI_CR1_BIDIMODE); //Отключить двунаправленный режим
	
	CLEAR_BIT(SPI1->CR1, SPI_CR1_CRCEN); //0 CRC Disabled
	CLEAR_BIT(SPI1->CR1, SPI_CR1_CRCNEXT); //0 Data phase (no CRC phase)
	
	CLEAR_BIT(SPI1->CR2, SPI_CR2_TXEIE); //0 TXE interrupt masked - Для корректной работы с DMA
	
	SET_BIT(SPI1->CR1, SPI_CR1_SPE); //Включить SPI
	
	CLEAR_BIT(SPI1->I2SCFGR, SPI_I2SCFGR_I2SMOD); //0 I2S нет на STM32F103C8T6
}
/*------------------------------------------------------------Настройка SPI1-------------------------------------------------------------*/



/*------------------------------------------------------------Настройка DMA--------------------------------------------------------------*/
void CMSIS_DMA1_Channel3_Init(void) //Read from memory, memory size 8-bits, peripheral size 8-bits
{
	SET_BIT(RCC->AHBENR, RCC_AHBENR_DMA1EN); //Включение тактирования DMA1
	
	WRITE_REG(DMA1_Channel3->CCR, 0); //Все биты регистра CCR в 0. Полный сброс настроек DMA1 Channel
	
	SET_BIT(DMA1_Channel3->CCR, DMA_CCR_DIR); //1 Read from memory enabled
	SET_BIT(DMA1_Channel3->CCR, DMA_CCR_MINC); //1 Инкремент адреса памяти включен для обхода буфера
	SET_BIT(DMA1_Channel3->CCR, DMA_CCR_TCIE); //Включить прерывание по полной передаче данных
	
	WRITE_REG(DMA1_Channel3->CPAR, (uint32_t)&(SPI1->DR)); //Адрес периферии (регистр DR SPI1)
	
	SET_BIT(SPI1->CR2, SPI_CR2_TXDMAEN); //Включить DMA в SPI1
	
	NVIC_EnableIRQ(DMA1_Channel3_IRQn); //Разрешить прерывание от DMA1_Channel3
	NVIC_SetPriority(DMA1_Channel3_IRQn, 1); //Высокий приоритет прерывания
}
/*------------------------------------------------------------Настройка DMA--------------------------------------------------------------*/





/*------------------------------------------------------------Передача данных по SPI1----------------------------------------------------*/

bool CMSIS_SPI_DMA_Transmit_Data_8bit(volatile char *data, uint16_t size_data)
{
	if (!dma_transmission_complete) //Если канал занят вернуть false
	{
		return false;
	}
	else 
	{
	
		CLEAR_BIT(DMA1_Channel3->CCR, DMA_CCR_EN); //Вылючить 3 канал DMA1 для настройки
	
		WRITE_REG(DMA1_Channel3->CMAR, (uint32_t) data); //Адрес памяти (начало буфера)
		WRITE_REG(DMA1_Channel3->CNDTR, size_data); //Количество передаваемых данных
	
		SET_BIT(DMA1->IFCR, DMA_IFCR_CGIF3); //1 для очистки всех флагов прерываний DMA_Channel3
	
		dma_transmission_complete = false;
		SET_BIT(DMA1_Channel3->CCR, DMA_CCR_EN); //Включить DMA1 канал 3
	
		return true;
	}
}

/*------------------------------------------------------------Передача данных по SPI1----------------------------------------------------*/



/*------------------------------------------------------------Обработчик DMA1_Channel3_IRQHandler----------------------------------------*/
void DMA1_Channel3_IRQHandler(void)
{
	if (READ_BIT(DMA1->ISR, DMA_ISR_TCIF3)) //Проверяем флаг завершения передачи
	{
		SET_BIT(DMA1->IFCR, DMA_IFCR_CTCIF3); //Сброс флага завершения передачи
		dma_transmission_complete = true;
	}
}
/*------------------------------------------------------------Обработчик DMA1_Channel3_IRQHandler----------------------------------------*/