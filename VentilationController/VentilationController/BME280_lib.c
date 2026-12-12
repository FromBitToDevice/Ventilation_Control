#include "main.h"
#include "BME280_lib.h"
#include "stm32_cmsis_system_configuration.h"

static uint8_t address_device = 0; //Адрес устройства после сканирования шины I2C1. 0x76 для моего датчика
static const uint8_t BME280_ID = 0x60; //Идентификатор BME280



/*------------------------------------------------------------------Таблица сообщений об ошибках--------------------------------------------------------------*/
static const char * const BME280_Status_Text_Table[BME280_ERR_COUNT] =
{ 
	[BME280_OK] = "OK",
	[BME280_ERR_NACK] = "NACK",
	[BME280_ERR_NO_DEVICE] = "No device",
	[BME280_ERR_ID_MISMATCH] = "ID mismatch",
	[BME280_ERR_BUS] = "Bus error",
	[BME280_ERR_TIMEOUT] = "Timeout",
	[BME280_ERR_SWITCHING_MULTIPLEXER_CHANNEL] = "Not switching multiplexer channel",
	[BME280_ERR_READ] = "Read error",
	[BME280_ERR_NOT_INITIALIZED] = "Not initialized"
	
};
/*------------------------------------------------------------------Таблица сообщений об ошибках--------------------------------------------------------------*/



/*------------------------------------------------------------------Настройка I2C1----------------------------------------------------------------------------*/
void CMSIS_BME280_I2C1_Init(void)
{
	SET_BIT(RCC->APB2ENR, RCC_APB2ENR_IOPBEN); //Запуск тактирования порта B
	SET_BIT(RCC->APB2ENR, RCC_APB2ENR_AFIOEN); //Запуск тактирования альтернативных функций
	SET_BIT(RCC->APB1ENR, RCC_APB1ENR_I2C1EN); //Запуск тактирования I2C1
	
	//PB7 - SDA
	MODIFY_REG(GPIOB->CRL, GPIO_CRL_CNF7_Msk, 0b11 << GPIO_CRL_CNF7_Pos); //PB7 Output Open-Drain
	MODIFY_REG(GPIOB->CRL, GPIO_CRL_MODE7_Msk, 0b11 << GPIO_CRL_MODE7_Pos); //PB7 Output 50 MHz
	
	//PB6 - SCL
	MODIFY_REG(GPIOB->CRL, GPIO_CRL_CNF6_Msk, 0b11 << GPIO_CRL_CNF6_Pos); //PB6 Output Open-Drain
	MODIFY_REG(GPIOB->CRL, GPIO_CRL_MODE6_Msk, 0b11 << GPIO_CRL_MODE6_Pos); //PB6 Output 50 MHz
	
	Reset_I2C1();
}
/*------------------------------------------------------------------Настройка I2C1----------------------------------------------------------------------------*/



/*------------------------------------------------------------------Сброс I2C1--------------------------------------------------------------------------------*/
void Reset_I2C1(void) //Программный сброс шины I2C1
{
	CLEAR_BIT(I2C1->CR1, I2C_CR1_PE); //Отключить I2C1
	
	SET_BIT(I2C1->CR1, I2C_CR1_SWRST); //Программный сброс I2C1
	CLEAR_BIT(I2C1->CR1, I2C_CR1_SWRST); //Снять сброс
	
	MODIFY_REG(I2C1->CR2, I2C_CR2_FREQ_Msk, 36 << I2C_CR2_FREQ_Pos); // PCLK = 36 МГц

	CLEAR_BIT(I2C1->CCR, I2C_CCR_FS); //Standart Mode I2C1
	MODIFY_REG(I2C1->CCR, I2C_CCR_CCR_Msk, 180 << I2C_CCR_CCR_Pos); //Для 100 кГц
	MODIFY_REG(I2C1->TRISE, I2C_TRISE_TRISE_Msk, 37 << I2C_TRISE_TRISE_Pos); //Для 100 кГц
	
	SET_BIT(I2C1->CR1, I2C_CR1_PE); //Включить I2C1
}
/*------------------------------------------------------------------Сброс I2C1--------------------------------------------------------------------------------*/



/*------------------------------------------------------------------Проверка адреса шины I2C1-----------------------------------------------------------------*/
BME280_Status Check_I2C1_Address(uint8_t address) //Функция проверки заданного адреса шины I2C1
{
	BME280_Status result = BME280_ERR_NACK; //По умолчанию считаем, что устройство не ответило
	
	CLEAR_BIT(I2C1->CR1, I2C_CR1_POS); //Бит ACK управляет (N)ACK текущего байта, принимаемого в сдвиговом регистре
	SET_BIT(I2C1->CR1, I2C_CR1_START); //Отправить сигнал старт
	while (!(READ_BIT(I2C1->SR1, I2C_SR1_SB))); //Ждем пока SB (Start bit) не станет 1
	
	//Бит SB очищается программно путем чтения SR1 с последующей записью данных в DR или когда PE = 0
	I2C1->SR1;
	I2C1->DR = address << 1; //Адрес + запись
	
	
	
	while ((READ_BIT(I2C1->SR1, I2C_SR1_AF) == 0) && (READ_BIT(I2C1->SR1, I2C_SR1_ADDR) == 0)); //Ждем установки флага AF либо ADDR
	
	if (READ_BIT(I2C1->SR1, I2C_SR1_ADDR))
	{
		I2C1->SR1; //Сброс бита ADDR производится путем последовательного
		I2C1->SR2; //Чтения SR1 и SR2
		result = BME280_OK; //Устройство ответило
	}
	else
	{
		CLEAR_BIT(I2C1->SR1, I2C_SR1_AF); //Бит AF сбрасывается программно после NACK
	}
	SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Генерируем стоп в конце в любом случае
	while ((READ_BIT(I2C1->CR1, I2C_CR1_STOP))) ; //Ожидание STOP
	return result; //OK или NACK
}
/*------------------------------------------------------------------Проверка адреса шины I2C1-----------------------------------------------------------------*/



/*------------------------------------------------------------------Проверка BME280---------------------------------------------------------------------------*/
BME280_Status BME280_Identify(void) //Проверка BME280 и считывание калибровочных значений. Вызывать только после инициализации I2C1 и сканирования ее адресов
{
	uint8_t BME280_Read_ID = 0; //Текущий прочитанный ID с заданного адреса
	
	CLEAR_BIT(I2C1->CR1, I2C_CR1_POS); //Бит ACK управляет (N)ACK текущего байта, принимаемого в сдвиговом регистре
	SET_BIT(I2C1->CR1, I2C_CR1_START); //Отправить сигнал старт
	while (!(READ_BIT(I2C1->SR1, I2C_SR1_SB))); //Ждем пока SB (Start bit) не станет 1
	
	//Бит SB очищается программно путем чтения SR1 с последующей записью данных в DR или когда PE = 0
	I2C1->SR1;
	I2C1->DR = address_device << 1; //Адрес + запись
	
	while ((READ_BIT(I2C1->SR1, I2C_SR1_AF) == 0) && (READ_BIT(I2C1->SR1, I2C_SR1_ADDR) == 0)); //Ждем установки флага AF либо ADDR
	
	if (READ_BIT(I2C1->SR1, I2C_SR1_ADDR) == 0) //Если адрес записи не подтвержден
	{
		CLEAR_BIT(I2C1->SR1, I2C_SR1_AF); //Бит AF сбрасывается программно после NACK
		SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Сформировать STOP
		while ((READ_BIT(I2C1->CR1, I2C_CR1_STOP))) ; //Ожидание STOP
		return BME280_ERR_NACK; //Устройство не ответило
	}
	
	I2C1->SR1; //Сброс бита ADDR производится путем последовательного
	I2C1->SR2; //Чтения SR1 и SR2
			
	while (!READ_BIT(I2C1->SR1, I2C_SR1_TXE)); //Ждем пока TxE станет 1. 0 - не пуст, 1 - пуст
	I2C1->DR = 0xD0;
	while (!READ_BIT(I2C1->SR1, I2C_SR1_BTF)); //Ждем пока BTF станет 1. 0 Передача байта не завершена, 1 - завершена
			
	SET_BIT(I2C1->CR1, I2C_CR1_START); //Повторный старт (для чтения с ранее установленного адреса 0xD0)
	while (!(READ_BIT(I2C1->SR1, I2C_SR1_SB))); //Ждем пока SB (Start bit) не станет 1
			
	I2C1->SR1;
	I2C1->DR = address_device << 1 | 1; //Адрес + чтение
	while ((READ_BIT(I2C1->SR1, I2C_SR1_AF) == 0) && (READ_BIT(I2C1->SR1, I2C_SR1_ADDR) == 0)) ; //Ждем установки флага AF либо ADDR
			
	if (READ_BIT(I2C1->SR1, I2C_SR1_ADDR) == 0)  //Если адрес чтения не подтвержден
	{
		CLEAR_BIT(I2C1->SR1, I2C_SR1_AF); //Бит AF сбрасывается программно после NACK
		SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Сформировать STOP
		while ((READ_BIT(I2C1->CR1, I2C_CR1_STOP))); //Ожидание STOP
		return BME280_ERR_NACK; //Устройство не ответило
	}
	
	CLEAR_BIT(I2C1->CR1, I2C_CR1_ACK); //Запрещаем ACK после приема одного байта. На линии будет NACK
	
	I2C1->SR1; //Сброс бита ADDR производится путем последовательного
	I2C1->SR2; //Чтения SR1 и SR2
			
	while (!(READ_BIT(I2C1->SR1, I2C_SR1_RXNE))); //Ждем когда RxNE будет 1. 1 - DR не пуст, 0 - пуст
	BME280_Read_ID = I2C1->DR;
			
	SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Сформировать стоп
	while (READ_BIT(I2C1->CR1, I2C_CR1_STOP)); //Ожидание STOP
	
	if (BME280_Read_ID != BME280_ID)
	{
		return BME280_ERR_ID_MISMATCH; //ID не совпал с BME280
	}
	
	return BME280_OK;
}
/*------------------------------------------------------------------Проверка BME280---------------------------------------------------------------------------*/



/*------------------------------------------------------------------Сканирование адреса шины I2C1-------------------------------------------------------------*/
BME280_Status Scan_I2C1_Bus(uint8_t *found_address) //Сканирует шину I2C1
{
	uint8_t address;
	*found_address = 0; //Если устройство не найдено, то адрес останется нулевым
	
	for (address = 0x08; address <= 0x77; address++)
	{
		if (Check_I2C1_Address(address) == BME280_OK)
		{
			*found_address = address; //Возвращаем найденный адрес
			return BME280_OK; //Устройство найдено
		}
	}
	return BME280_ERR_NO_DEVICE; //Устройств на шине не найдено
}
/*------------------------------------------------------------------Сканирование адреса шины I2C1-------------------------------------------------------------*/



/*------------------------------------------------------------------Инициализация BME280----------------------------------------------------------------------*/
BME280_Status BME280_Init(void) //Функция инициализации BME280
{
	BME280_Status status;
	uint8_t address;
	
	status = Scan_I2C1_Bus(&address); //Сканируем шину
	
	if (status != BME280_OK)
	{
		return status; //Устройство не найдено
	}
	
	address_device = address; //Запоминаем найденный адрес для дальнейшей работы (потом здесь будем писать адрес в массив)
	
	return BME280_Identify(); //Проверяем, что это BME280 и читаем калибровку датчика
}
/*------------------------------------------------------------------Инициализация BME280----------------------------------------------------------------------*/



/*------------------------------------------------------------------Возвращение текста ошибки для вывода на экран---------------------------------------------*/
const char * BME280_Status_Text(BME280_Status status) //Возвращает текст ошибки по коду для вывода на экран
{
	const char *text = "Unknown error"; //По умолчанию, если кода ошибки нет в таблице
	if (status < BME280_ERR_COUNT) //Защита от выхода за пределы массива
	{
		if (BME280_Status_Text_Table[status] != NULL) //Ячейка заполнена
		{
			text = BME280_Status_Text_Table[status];
		}
	}
	return text;
}

/*------------------------------------------------------------------Возвращение текста ошибки для вывода на экран---------------------------------------------*/