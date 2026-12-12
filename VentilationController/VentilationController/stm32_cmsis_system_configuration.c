#include "main.h"
#include "stm32_cmsis_system_configuration.h"

volatile uint32_t SysTimer_ms = 0; //Переменная аналогичная HAL_GetTick();
volatile uint32_t delay_counter_ms = 0; //Счетчик для функции Delay_ms

/*--------------------------------------------------------Настройка RCC на 72 МГц--------------------------------------------------------*/
void CMSIS_RCC_configuration_72MHz(void)
{
	SET_BIT(RCC->CR, RCC_CR_HSION); //Запуск внутреннего RC генератора на 8 Мгц
	while (READ_BIT(RCC->CR, RCC_CR_HSIRDY) == 0) ; //Дожидаемся готовности

	SET_BIT(RCC->CR, RCC_CR_HSEON); //Запуск внешнего кварца
	while (READ_BIT(RCC->CR, RCC_CR_HSERDY) == 0) ; //Дожидаемся готовности

	CLEAR_BIT(RCC->CR, RCC_CR_HSEBYP); //Сброс бита байпаса в 0
	
	SET_BIT(RCC->CR, RCC_CR_CSSON); //Запуск CSS (Clock Detector)
	
	MODIFY_REG(RCC->CFGR, RCC_CFGR_SW, RCC_CFGR_SW_PLL); //Выбрать PLL в качестве System Clock
	
	MODIFY_REG(RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL); //Использовать PLL в качестве System Clock
	
	MODIFY_REG(RCC->CFGR, RCC_CFGR_HPRE, RCC_CFGR_HPRE_DIV1); //AHB Prescaler /1
	
	MODIFY_REG(FLASH->ACR, FLASH_ACR_LATENCY, FLASH_ACR_LATENCY_2); //010 Two wait states, if 48 MHz < SYSCLK <= 72 MHz
	SET_BIT(FLASH->ACR, FLASH_ACR_PRFTBE); //1: Prefetch is enabled
	SET_BIT(FLASH->ACR, FLASH_ACR_PRFTBS); //1: Prefetch buffer is enabled
	
	MODIFY_REG(RCC->CFGR, RCC_CFGR_PPRE1, RCC_CFGR_PPRE1_DIV2); //APB1 Prescaler /2, т.к. PCLK 1 максимум 36 MHz
	MODIFY_REG(RCC->CFGR, RCC_CFGR_PPRE2, RCC_CFGR_PPRE2_DIV1); //APB2 Prescaler /1
	
	MODIFY_REG(RCC->CFGR, RCC_CFGR_ADCPRE, RCC_CFGR_ADCPRE_DIV6); //АЦП на 12 MHz, т.к. 72/6=12, максимум - 14 MHz
	
	SET_BIT(RCC->CFGR, RCC_CFGR_PLLSRC); //Используем HSE для входного сигнала на PLL
	CLEAR_BIT(RCC->CFGR, RCC_CFGR_PLLXTPRE); //Деление перед PLL /1
	
	MODIFY_REG(RCC->CFGR, RCC_CFGR_PLLMULL, RCC_CFGR_PLLMULL9); //Умножаем частоту кварца (8 Mhz) на 9 для получения 72 MHz
	
	CLEAR_BIT(RCC->CFGR, RCC_CFGR_USBPRE); //Делим 72 на 1.5, чтобы получить 48 MHz для USB
	
	MODIFY_REG(RCC->CFGR, RCC_CFGR_MCO, RCC_CFGR_MCO_PLLCLK_DIV2); //MCO на PA8, настройка на 36 MHz
	
	SET_BIT(RCC->CR, RCC_CR_PLLON); //Запуск PLL
	while (READ_BIT(RCC->CR, RCC_CR_PLLRDY)) ; //Ожидание готовности включения PLL
	/*--------------------------------------------------------Настройка RCC на 72 МГц--------------------------------------------------------*/
}


	/*------------------------------------------------------------Настройка SysTick----------------------------------------------------------*/
void CMSIS_SysTick_Timer_init(void)
{
	CLEAR_BIT(SysTick->CTRL, SysTick_CTRL_ENABLE_Msk); //Отключить счетчик
	SET_BIT(SysTick->CTRL, SysTick_CTRL_TICKINT_Msk); //Разрешить прерывания по таймеру
	SET_BIT(SysTick->CTRL, SysTick_CTRL_CLKSOURCE_Msk); //Без предделителя, частота системного таймера 72 MHz
	MODIFY_REG(SysTick->LOAD, SysTick_LOAD_RELOAD_Msk, 71999 << SysTick_LOAD_RELOAD_Pos); //Настройка системного таймера на 1 мс (1кГц)
	MODIFY_REG(SysTick->LOAD, SysTick_VAL_CURRENT_Msk, 71999 << SysTick_VAL_CURRENT_Pos); //Начнем считать с 71999 до 0. COUNTFLAG сбрасывается
	SET_BIT(SysTick->CTRL, SysTick_CTRL_ENABLE_Msk); //Включить счетчик
}
	/*------------------------------------------------------------Настройка SysTick----------------------------------------------------------*/



	/*------------------------------------------------------------Настройка PC13-------------------------------------------------------------*/
void CMSIS_PC13_Output_PushPull_Init(void)
{
	SET_BIT(RCC->APB2ENR, RCC_APB2ENR_IOPCEN); //Запуск тактирования порта C
	MODIFY_REG(GPIOC->CRH, GPIO_CRH_CNF13_Msk, 0b00 << GPIO_CRH_CNF13_Pos); //PC13 Output Push-Pull
	MODIFY_REG(GPIOC->CRH, GPIO_CRH_MODE13_Msk, 0b11 << GPIO_CRH_MODE13_Pos); //Скорость ножки 50 МГЦ
}
	/*------------------------------------------------------------Настройка PC13-------------------------------------------------------------*/



	/*------------------------------------------------------------Включение Serial lWire-----------------------------------------------------*/
void CMSIS_Serial_Wire_Enable(void)
{
	SET_BIT(RCC->APB2ENR, RCC_APB2ENR_IOPAEN); //Включение тактирования порта А
	SET_BIT(RCC->APB2ENR, RCC_APB2ENR_AFIOEN); //Включение тактирования альтернативных функций
	AFIO->MAPR = 0b010 << AFIO_MAPR_SWJ_CFG_Pos; //Включаем Serial Wire
	
	GPIOA->LCKR = GPIO_LCKR_LCKK | GPIO_LCKR_LCK13 | GPIO_LCKR_LCK14;   //Блокируем
	GPIOA->LCKR = GPIO_LCKR_LCK13 | GPIO_LCKR_LCK14;					//PA13 (SWDIO) и PA14 (SWCLK)
	GPIOA->LCKR = GPIO_LCKR_LCKK | GPIO_LCKR_LCK13 | GPIO_LCKR_LCK14;	//От редактирования. Они используются для SerialWire
	GPIOA->LCKR;														//Считываем регистр и активируем блокировку
}
	/*------------------------------------------------------------Включение Serial lWire-----------------------------------------------------*/


	



void SysTick_Handler(void) //Прерывания системного таймера
{
	SysTimer_ms++; //Увеличивается на 1 каждую миллисекунду
	
	if (delay_counter_ms > 0)
	{
		delay_counter_ms--;
	}
}


void Delay_ms(uint32_t milliseconds) //Задержка в мс. Блокирует выполнение программы на время задержки
{
	delay_counter_ms = milliseconds;
	while (delay_counter_ms != 0) ;
}

uint32_t Millis(void) //Возвращает системное время в миллисекундах с момента старта
{
	return SysTimer_ms; //Увеличивается на 1 каждую миллисекунду в SysTick_Handler
}