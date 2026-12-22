#include "main.h"
#include "BME280_lib.h"
#include "stm32_cmsis_system_configuration.h"

/*------------------------------------------------------------------Прототипы статических функций-------------------------------------------------------------*/
static BME280_Status I2C1_Check_Bus_Error(void); //Проверка ошибок шины I2C1
static BME280_Status I2C1_Wait_Idle(void); //Ожидание освобождения шины I2C1
static BME280_Status I2C1_Wait_Set_SR1(uint32_t flag); //Ожидание установки флага в SR1
static BME280_Status I2C1_Wait_Addr(void); //Ожидание ответа по адресу
static BME280_Status I2C1_Wait_STOP(void); //Ожидание завершения STOP
static BME280_Status BME280_Read_Registers(uint8_t reg, uint8_t *buffer, uint8_t length); //Прочитать несколько регистров BME280 подряд
static BME280_Status BME280_Read_Calibration(void); //Читает калибровочные коэффициенты
/*------------------------------------------------------------------Прототипы статических функций-------------------------------------------------------------*/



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
	Delay_ms(1);
	
	CLEAR_BIT(I2C1->CR1, I2C_CR1_SWRST); //Снять сброс
	Delay_ms(1);
	
	MODIFY_REG(I2C1->CR2, I2C_CR2_FREQ_Msk, 36 << I2C_CR2_FREQ_Pos); // PCLK = 36 МГц

	CLEAR_BIT(I2C1->CCR, I2C_CCR_FS); //Standart Mode I2C1
	MODIFY_REG(I2C1->CCR, I2C_CCR_CCR_Msk, 180 << I2C_CCR_CCR_Pos); //Для 100 кГц
	MODIFY_REG(I2C1->TRISE, I2C_TRISE_TRISE_Msk, 37 << I2C_TRISE_TRISE_Pos); //Для 100 кГц
	
	SET_BIT(I2C1->CR1, I2C_CR1_PE); //Включить I2C1
}
/*------------------------------------------------------------------Сброс I2C1--------------------------------------------------------------------------------*/



/*------------------------------------------------------------------Вспомогательные функции для неблокирующего ожидания флагов I2C1---------------------------*/
static const uint32_t I2C1_TIMEOUT_MS = 50; //Таймаут ожидания флага (мс)

static BME280_Status I2C1_Check_Bus_Error(void) //Проверка ошибок шины I2C1
{
	if ((READ_BIT(I2C1->SR1, I2C_SR1_BERR)) || (READ_BIT(I2C1->SR1, I2C_SR1_ARLO))) //Аппаратная ошибка шины
	{
		Reset_I2C1();
		return BME280_ERR_BUS;
	}
	return BME280_OK;
} //Конец I2C1_Check_Bus_Error

static BME280_Status I2C1_Wait_Idle(void) //Ожидание освобождения шины I2C1
{
	BME280_Status status; //Результат проверки ошибок шины I2C1
	uint32_t start; //Счетчик для ожидания
	
	status = I2C1_Check_Bus_Error(); //Проверка ошибок до ожидания
	if (status != BME280_OK) //Ошибка уже была установлена
	{
		return status; //Вернуть код ошибки
	}
	
	start = Millis(); //Начало ожидания
	
	while (READ_BIT(I2C1->SR2, I2C_SR2_BUSY)) //Ждем пока шина освободится
	{
		status = I2C1_Check_Bus_Error(); //Проверяем ошибки шины во время ожидания
		if (status != BME280_OK)
		{
			return status; //Вернуть код ошибки
		}
		
		if ((Millis() - start) > I2C1_TIMEOUT_MS) //Истекло время ожидания
		{
			Reset_I2C1();
			return BME280_ERR_TIMEOUT;
		}
	}
	return BME280_OK; //Шина свободна
} //Конец I2C1_Wait_Idle

static BME280_Status I2C1_Wait_Set_SR1(uint32_t flag) //Ожидание установки флага в SR1
{
	BME280_Status status; //Результат проверки ошибок шины
	uint32_t start; //Счетчик для ожидания
	
	status = I2C1_Check_Bus_Error(); //Проверка ошибок шины до ожидания
	if (status != BME280_OK) //Ошибка уже была установлена
	{
		return status; //Вернуть код ошибки
	}
	
	start = Millis(); //Начало ожидания
	
	while (READ_BIT(I2C1->SR1, flag) == 0) //Ждем установки флага
	{
		status = I2C1_Check_Bus_Error(); //Проверка ошибок шины во время ожидания
		if (status != BME280_OK) //Ошибка шины
		{
			return status; //Вернуть код ошибки
		}
		
		if ((Millis() - start) > I2C1_TIMEOUT_MS) //Время ожидания вышло
		{
			Reset_I2C1();
			return BME280_ERR_TIMEOUT;
		}
	}
	return BME280_OK; //Флаг установлен
} //Конец  I2C1_Wait_Set_SR1

static BME280_Status I2C1_Wait_Addr(void) //Ожидание ответа по адресу
{
	BME280_Status status; //Результат проверки ошибок шины
	uint32_t start; //Счетчик для ожидания
	
	status = I2C1_Check_Bus_Error(); //Проверка ошибок шины до ожидания
	if (status != BME280_OK) //Ошибка уже была установлена
	{
		return status;
	}
	
	start = Millis(); //Начало ожидания
	
	while ((READ_BIT(I2C1->SR1, I2C_SR1_AF) == 0) && (READ_BIT(I2C1->SR1, I2C_SR1_ADDR) == 0)) //Ждём установки флага AF либо ADDR
	{
		status = I2C1_Check_Bus_Error(); //Проверка ошибок шины во время ожидания
		if (status != BME280_OK) //Ошибка уже была установлена
		{
			return status;
		}
		
		if ((Millis() - start) > I2C1_TIMEOUT_MS) //Время ожидания вышло
		{
			Reset_I2C1();
			return BME280_ERR_TIMEOUT;
		}
	}
	
	if (READ_BIT(I2C1->SR1, I2C_SR1_ADDR) == 0) //Адрес не подтвержден
	{
		CLEAR_BIT(I2C1->SR1, I2C_SR1_AF); //Бит AF сбрасывается программно после NACK
		SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Генерируем STOP в конце в любом случае
		return BME280_ERR_NACK; //Устройство не ответило
	}
	return BME280_OK; //Устройство ответило
} //Конец I2C1_Wait_Addr

static BME280_Status I2C1_Wait_STOP(void) //Ожидание завершения STOP
{
	BME280_Status status; //Результат проверки ошибок шины 
	uint32_t start; //Счетчик для ожидания
	
	status = I2C1_Check_Bus_Error(); //Проверка ошибок шины до ожидания
	if (status != BME280_OK) //Ошибка уже была установлена
	{
		return status;
	}
	
	start = Millis(); //Начало ожидания
	
	while (READ_BIT(I2C1->CR1, I2C_CR1_STOP)) //Ждем снятия бита STOP
	{
		status = I2C1_Check_Bus_Error(); //Проверка ошибок шины во время ожидания
		if (status != BME280_OK) //Ошибка шины
		{
			return status;
		}
		
		if ((Millis() - start) > I2C1_TIMEOUT_MS) //Время ожидания вышло
		{
			Reset_I2C1();
			return BME280_ERR_TIMEOUT;
		}
	}
	return BME280_OK; //STOP выполнен
} //Конец I2C1_Wait_STOP
/*------------------------------------------------------------------Вспомогательные функции для неблокирующего ожидания флагов I2C1---------------------------*/



/*------------------------------------------------------------------Чтение калибровочных коэффициентов BME280-------------------------------------------------*/
typedef struct 
{
	uint16_t dig_T1; //Температура T1
	int16_t dig_T2; //Температура T2
	int16_t dig_T3; //Температура T3
	uint16_t dig_P1; //Давление P1
	int16_t dig_P2; //Давление P2
	int16_t dig_P3; //Давление P3
	int16_t dig_P4; //Давление P4
	int16_t dig_P5; //Давление P5
	int16_t dig_P6; //Давление P6
	int16_t dig_P7; //Давление P7
	int16_t dig_P8; //Давление P8
	int16_t dig_P9; //Давление P9
	uint8_t dig_H1; //Влажность H1
	int16_t dig_H2; //Влажность H2
	uint8_t dig_H3; //Влажность H3
	int16_t dig_H4; //Влажность H4
	int16_t dig_H5; //Влажность H5
	int8_t dig_H6; //Влажность H6
	
} BME280_Calibration_Coefficients;

static BME280_Calibration_Coefficients calibration_coefficients; //Калибровочные коэффициенты, прочитанные при инициализации

static BME280_Status BME280_Read_Registers(uint8_t reg, uint8_t *buffer, uint8_t length) //Прочитать несколько регистров BME280 подряд
{
	BME280_Status status; //Результат ожидания флага
	uint8_t index; //Индекс принимаемого байта
	
	if (address_device == 0)
	{
		return BME280_ERR_NOT_INITIALIZED; //Датчик не инициализирован
	}
	
	if (buffer == NULL) //Буфер не задан
	{
		return BME280_ERR_READ; //Ошибка чтения
	}
	
	if ((length == 0) || (length == 2)) //Неподдерживаемая длина чтения
	{
		return BME280_ERR_READ; //Ошибка чтения
	}
	
	status = I2C1_Wait_Idle(); //Ожидание освобождения шины
	if (status != BME280_OK)
	{
		return status; //Вернуть код ошибки
	}
	
	CLEAR_BIT(I2C1->CR1, I2C_CR1_POS); //Бит ACK управляет (N)ACK текущего байта, принимаемого в сдвиговом регистре
	SET_BIT(I2C1->CR1, I2C_CR1_START); //Отправить сигнал старт
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_SB); //Ждем пока SB (Start bit) не станет 1
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
	
	//Бит SB очищается программно путем чтения SR1 с последующей записью данных в DR или когда PE = 0
	I2C1->SR1;
	I2C1->DR = address_device << 1; //Адрес + запись
	
	status = I2C1_Wait_Addr(); //Ждем установки флага AF либо ADDR
	if (status == BME280_ERR_NACK) //Если адрес записи не подтвержден
	{
		SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Сформировать стоп
		
		status = I2C1_Wait_STOP(); //Ожидание STOP
		if (status != BME280_OK) //Стоп не выполнился
		{
			return status; //Вернуть код ошибки
		}
		
		return BME280_ERR_NACK; //Устройство не ответило
	}
	
	if (status != BME280_OK) //Ошибка шины или таймаут
	{
		return status; //Вернуть код ошибки
	}
	
	I2C1->SR1; //Сброс бита ADDR производится путем последовательного
	I2C1->SR2; //Чтения SR1 и SR2
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_TXE); //Ждем пока TxE не станет 1. 0 - не пуст, 1 - пуст
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
	
	I2C1->DR = reg; //Адрес первого регистра
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_BTF); //Ждем пока BTF станет 1. 0 - Передача байта не завершена, 1 - завершена
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
	
	SET_BIT(I2C1->CR1, I2C_CR1_START); //Повторный старт для чтения с ранее установленного адреса
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_SB); //Ждем пока SB (Start bit) не станет 1
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
	
	//Бит SB очищается программно путем чтения SR1 с последующей записью данных в DR или когда PE = 0
	I2C1->SR1;
	I2C1->DR = address_device << 1 | 1; //Адрес + чтение
	
	status = I2C1_Wait_Addr(); //Ждем установки бита AF либо ADDR
	if (status == BME280_ERR_NACK) //Адрес чтения не подтвержден
	{
		SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Сформировать STOP
		status = I2C1_Wait_STOP(); //Ожидание STOP
		if (status != BME280_OK) //Стоп не выполнился
		{
			return status; //Вернуть код ошибки
		}
		
		return BME280_ERR_NACK; //Устройство не ответило
	}
	
	if (status != BME280_OK) //Ошибка шины или таймаут
	{
		return status; //Вернуть код ошибки
	}
	
	SET_BIT(I2C1->CR1, I2C_CR1_ACK); //Разрешаем ACK для приема байтов
	
	if (length == 1) //Нужно принять 1 байт
	{
		CLEAR_BIT(I2C1->CR1, I2C_CR1_ACK); //Запрещаем ACK после приема одного байта. На линии будет NACK
		
		I2C1->SR1; //Сброс бита ADDR производится путем последовательного
		I2C1->SR2; //Чтения SR1 и SR2
		
		SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Сформировать STOP до чтения байта
		
		status = I2C1_Wait_Set_SR1(I2C_SR1_RXNE); //Ждем когда RxNE будет 1. 1 - DR не пуст, 0 пуст
		if (status != BME280_OK) //Флаг не дождались
		{
			return status; //Вернуть код ошибки
		}
		
		buffer[0] = I2C1->DR; //Читаем принятый байт
		
		status = I2C1_Wait_STOP(); //Ожидание STOP
		if (status != BME280_OK) //STOP не выполнился
		{
			return status; //Вернуть код ошибки
		}
		
		return BME280_OK; //Чтение завершено
	}
	
	I2C1->SR1; //Сброс бита ADDR производится путем последовательного
	I2C1->SR2; //Чтения SR1 и SR2
	
	for (index = 0; index < (length - 3); index++)
	{
		status = I2C1_Wait_Set_SR1(I2C_SR1_RXNE); //Ждем когда RxNE будет 1. 1 - DR не пуст, 0 - пуст
		if (status != BME280_OK) //Флаг не дождались
		{
			return status; //Вернуть код ошибки
		}
		
		buffer[index] = I2C1->DR; //Читаем принятый байт
	}
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_BTF); //Ждем пока BTF станет 1. 0 - передача байта не завершена, 1 - завершена. (Предпоследний байт в DR, последний - в сдвиговом регистре)
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
	
	CLEAR_BIT(I2C1->CR1, I2C_CR1_ACK); //Запрещаем ACK после приема одного байта. На линии будет NACK (Отправляем NACK, потому что следующий байт будет последним)
	SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Сформировать STOP
	
	buffer[length - 3] = I2C1->DR; //Читаем байт N-2
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_RXNE); //Ждем байт N-1
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
	
	buffer[length - 2] = I2C1->DR; //Читаем байт N-1
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_RXNE); //Ждем последний байт
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
	
	buffer[length - 1] = I2C1->DR; //Читаем последний байт
	
	status = I2C1_Wait_STOP(); //Ожидание STOP
	if (status != BME280_OK) //Стоп не выполнился
	{
		return status; //Вернуть код ошибки
	}
	
	return BME280_OK; //Чтение завершено
}

static BME280_Status BME280_Read_Calibration(void) //Читает калибровочные коэффициенты
{
	uint8_t calib_TP[26]; //Буфер для коэффициентов давления и температуры (0x88...0xA1)
	uint8_t calib_H[7]; //Буфер для коэффициентов влажности (0xE1...0xE7)
	BME280_Status status; //Результат обмена по I2C
	
	status = BME280_Read_Registers(0x88, calib_TP, 26); //Читаем калибровочные значения температуры и давления
	if (status != BME280_OK) //Обмен не удался
	{
		return status; //Вернуть код ошибки
	}
	
	calibration_coefficients.dig_T1 = (calib_TP[1] << 8) | (calib_TP[0]); //T1, беззнаковый
	calibration_coefficients.dig_T2 = (calib_TP[3] << 8) | (calib_TP[2]); //T2, знаковый
	calibration_coefficients.dig_T3 = (calib_TP[5] << 8) | (calib_TP[4]); //T3, знаковый
	calibration_coefficients.dig_P1 = (calib_TP[7] << 8) | (calib_TP[6]); //P1, беззнаковый
	calibration_coefficients.dig_P2 = (calib_TP[9] << 8) | (calib_TP[8]); //P2, знаковый
	calibration_coefficients.dig_P3 = (calib_TP[11] << 8) | (calib_TP[10]); //P3, знаковый
	calibration_coefficients.dig_P4 = (calib_TP[13] << 8) | (calib_TP[12]); //P4, знаковый
	calibration_coefficients.dig_P5 = (calib_TP[15] << 8) | (calib_TP[14]); //P5, знаковый
	calibration_coefficients.dig_P6 = (calib_TP[17] << 8) | (calib_TP[16]); //P6, знаковый
	calibration_coefficients.dig_P7 = (calib_TP[19] << 8) | (calib_TP[18]); //P7, знаковый
	calibration_coefficients.dig_P8 = (calib_TP[21] << 8) | (calib_TP[20]); //P8, знаковый
	calibration_coefficients.dig_P9 = (calib_TP[23] << 8) | (calib_TP[22]); //P9, знаковый
	calibration_coefficients.dig_H1 = calib_TP[25]; //H1, беззнаковый (0xA1), байт 0xA0 зарезервирован
	
	status = BME280_Read_Registers(0xE1, calib_H, 7); //Читаем калибровочные значения влажности
	if (status != BME280_OK) //Обмен не удался
	{
		return status; //Вернуть код ошибки
	}
	
	calibration_coefficients.dig_H2 = (calib_H[1] << 8) | calib_H[0]; //H2, знаковый
	calibration_coefficients.dig_H3 = calib_H[2]; //H3, беззнаковый
	calibration_coefficients.dig_H4 = ((int8_t)calib_H[3] << 4) | (calib_H[4] & 0x0F); //H4, 12 бит (0xE4 / 0xE5[3:0])
	calibration_coefficients.dig_H5 = ((int8_t)calib_H[5] << 4) | (calib_H[4] >> 4); //H5, 12 бит (0xE5[7:4] / 0xE6)
	calibration_coefficients.dig_H6 = (int8_t)calib_H[6]; //H6, знаковый
	
	return BME280_OK; //Калибровка прочитана
}
/*------------------------------------------------------------------Чтение калибровочных коэффициентов BME280-------------------------------------------------*/



/*------------------------------------------------------------------Проверка адреса шины I2C1-----------------------------------------------------------------*/
BME280_Status Check_I2C1_Address(uint8_t address) //Функция проверки заданного адреса шины I2C1
{
	BME280_Status result = BME280_ERR_NACK; //По умолчанию считаем, что устройство не ответило
	BME280_Status status; //Результат ожидания флага
	
	status = I2C1_Wait_Idle(); //Ожидание освобождения шины
	if (status != BME280_OK) //Шина занята или ошибка шины
	{
		return status; //Вернуть код ошибки
	}
	
	CLEAR_BIT(I2C1->SR1, I2C_SR1_AF); //Сброс возможного залипшего AF
	CLEAR_BIT(I2C1->CR1, I2C_CR1_START); //Сброс взведенного START
	CLEAR_BIT(I2C1->CR1, I2C_CR1_STOP); //Сброс незавершенного STOP
	
	CLEAR_BIT(I2C1->CR1, I2C_CR1_POS); //Бит ACK управляет (N)ACK текущего байта, принимаемого в сдвиговом регистре
	SET_BIT(I2C1->CR1, I2C_CR1_START); //Отправить сигнал старт
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_SB); //Ждем пока SB (Start bit) не станет 1
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
	
	//Бит SB очищается программно путем чтения SR1 с последующей записью данных в DR или когда PE = 0
	I2C1->SR1;
	I2C1->DR = address << 1; //Адрес + запись
	
	status = I2C1_Wait_Addr(); //Ждем установки флага AF либо ADDR
	if (status == BME280_ERR_NACK) //Устройство не ответило
	{
		CLEAR_BIT(I2C1->SR1, I2C_SR1_AF); //Сброс AF ДО генерации STOP
		result = BME280_ERR_NACK; //Адрес не подтвержден
	}
	else if (status != BME280_OK) //Ошибка шины или таймаут
	{
		return status; //Вернуть код ошибки
	}
	else //Устройство ответило
	{
		I2C1->SR1; //Сброс бита ADDR производится путем последовательного
		I2C1->SR2; //Чтения SR1 и SR2
		result = BME280_OK; //Устройство ответило
	}
	
	SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Генерируем стоп в конце в любом случае
	
	status = I2C1_Wait_STOP(); //Ожидание STOP
	if (status != BME280_OK) //Стоп не выполнился
	{
		return status; //Вернуть код ошибки
	}
	
	return result; //OK или NACK
}
/*------------------------------------------------------------------Проверка адреса шины I2C1-----------------------------------------------------------------*/



/*------------------------------------------------------------------Проверка BME280---------------------------------------------------------------------------*/
BME280_Status BME280_Identify(void) //Проверка BME280. Вызывать только после инициализации I2C1 и сканирования ее адресов
{
	uint8_t BME280_Read_ID = 0; //Текущий прочитанный ID с заданного адреса
	BME280_Status status; //Результат ожидания флага
	
	status = I2C1_Wait_Idle(); //Ожидание освобождения шины
	if (status != BME280_OK) //Шина занята или ошибка шины
	{
		return status; //Вернуть код ошибки
	}
	
	CLEAR_BIT(I2C1->CR1, I2C_CR1_POS); //Бит ACK управляет (N)ACK текущего байта, принимаемого в сдвиговом регистре
	SET_BIT(I2C1->CR1, I2C_CR1_START); //Отправить сигнал старт
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_SB); //Ждем пока SB (Start bit) не станет 1
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
	
	//Бит SB очищается программно путем чтения SR1 с последующей записью данных в DR или когда PE = 0
	I2C1->SR1;
	I2C1->DR = address_device << 1; //Адрес + запись
	
	status = I2C1_Wait_Addr(); //Ждем установки флага AF либо ADDR
	if (status == BME280_ERR_NACK) //Если адрес записи не подтвержден
	{
		SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Сформировать STOP
		
		status = I2C1_Wait_STOP(); //Ожидание STOP
		if (status != BME280_OK) //Стоп не выполнился
		{
			return status; //Вернуть код ошибки
		}
		
		return BME280_ERR_NACK; //Устройство не ответило
	}
	
	if (status != BME280_OK) //Ошибка шины или таймаут
	{
		return status; //Вернуть код ошибки
	}
	
	I2C1->SR1; //Сброс бита ADDR производится путем последовательного
	I2C1->SR2; //Чтения SR1 и SR2
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_TXE); //Ждем пока TxE станет 1. 0 - не пуст, 1 - пуст
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
	I2C1->DR = 0xD0;
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_BTF); //Ждем пока BTF станет 1. 0 Передача байта не завершена, 1 - завершена
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
			
	SET_BIT(I2C1->CR1, I2C_CR1_START); //Повторный старт (для чтения с ранее установленного адреса 0xD0)
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_SB); //Ждем пока SB (Start bit) не станет 1
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
			
	I2C1->SR1;
	I2C1->DR = address_device << 1 | 1; //Адрес + чтение
	
	status = I2C1_Wait_Addr(); //Ждем установки флага AF либо ADDR
	if (status == BME280_ERR_NACK) //Адрес чтения не подтвержден
	{
		SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Сформировать STOP
		
		status = I2C1_Wait_STOP(); //Ожидание STOP
		if (status != BME280_OK) //Стоп не выполнился
		{
			return status; //Вернуть код ошибки
		}
		
		return BME280_ERR_NACK; //Устройство не ответило
	}
	
	if (status != BME280_OK) //Ошибка шины или таймаут
	{
		return status; //Вернуть код ошибки
	}
	
	CLEAR_BIT(I2C1->CR1, I2C_CR1_ACK); //Запрещаем ACK после приема одного байта. На линии будет NACK
	
	I2C1->SR1; //Сброс бита ADDR производится путем последовательного
	I2C1->SR2; //Чтения SR1 и SR2
	
	SET_BIT(I2C1->CR1, I2C_CR1_STOP); //Сформировать стоп до чтения байта
	
	status = I2C1_Wait_Set_SR1(I2C_SR1_RXNE); //Ждем когда RxNE будет 1. 1 - DR не пуст, 0 - пуст
	if (status != BME280_OK) //Флаг не дождались
	{
		return status; //Вернуть код ошибки
	}
	
	BME280_Read_ID = I2C1->DR;
			
	status = I2C1_Wait_STOP(); //Ожидание STOP
	if (status != BME280_OK) //Стоп не выполнился
	{
		return status; //Вернуть код ошибки
	}
	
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
	BME280_Status status; //Результат проверки очередного адреса
	*found_address = 0; //Если устройство не найдено, то адрес останется нулевым
	
	for (address = 0x08; address <= 0x77; address++)
	{
		status = Check_I2C1_Address(address); //Проверяем очередной адрес
		if (status == BME280_OK)
		{
			*found_address = address; //Возвращаем найденный адрес
			return BME280_OK; //Устройство найдено
		}
		
		if (status != BME280_ERR_NACK) //Здесь не просто NACK, а ошибка шины или таймаут
		{
			return status; //Прекращаем скан адресов, возвращаем ERR_BUS или ERR_TIMEOUT
		}
	}
	return BME280_ERR_NO_DEVICE; //Устройств на шине не найдено
}
/*------------------------------------------------------------------Сканирование адреса шины I2C1-------------------------------------------------------------*/



/*------------------------------------------------------------------Инициализация BME280----------------------------------------------------------------------*/
BME280_Status BME280_Init(void) //Функция инициализации BME280 и считывания калибровочных коэффициентов
{
	BME280_Status status;
	uint8_t address;
	
	status = Scan_I2C1_Bus(&address); //Сканируем шину
	
	if (status != BME280_OK)
	{
		return status; //Устройство не найдено
	}
	
	address_device = address; //Запоминаем найденный адрес для дальнейшей работы (потом здесь будем писать адрес в массив)
	
	status = BME280_Identify(); //Проверяем, что это BME280
	if (status != BME280_OK) //ID не совпал или ошибка шины
	{
		return status; //Вернуть код ошибки
	}
	
	return BME280_Read_Calibration(); //Читаем калибровочные значения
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