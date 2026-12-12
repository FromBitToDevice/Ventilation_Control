#ifndef INC_STM32_CMSIS_CONF_
#define INC_STM32_CMSIS_CONF_


void CMSIS_Serial_Wire_Enable(void); //Включение Serial lWire. Включает тактирование порта А
void CMSIS_RCC_configuration_72MHz(void); //Настройка RCC на 72 МГц
void CMSIS_SysTick_Timer_init(void); //Настройка SysTick
void CMSIS_PC13_Output_PushPull_Init(void); //PC13 Output Push-Pull, 50MHz. Включает тактирование порта С
void SysTick_Handler(void); //Прерывания системного таймера
void Delay_ms(uint32_t milliseconds); //Задержка в мс. Блокирует выполнение программы на время задержки
uint32_t Millis(void); //Возвращает системное время в миллисекундах с момента старта

#endif /*INC_STM32_CMSIS_CONF_*/
