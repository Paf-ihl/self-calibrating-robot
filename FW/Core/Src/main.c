/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define I2C_MAX_DEVICES 128

// IMU definitions
// 7-bit device addresses
#define BMI088_ACCEL_ADDR   0x18U
#define BMI088_GYRO_ADDR    0x69U
#define BMP388_BARO_ADDR    0x77U

//Registers of the BMI088 Gyro
#define BMI088_GYRO_CHIP_ID_REG   0x00U  // Gyro ID register
#define BMI088_GYRO_CHIP_ID_VAL   0x0FU  // Expected ID value
#define BMI088_GYRO_RANGE_REG     0x0FU  // Gyro range Register
#define BMI088_GYRO_RANGE_500    0x02U   // ±500°/s range
#define BMI088_GYRO_RATE_X_LSB    0x02U  // First Data Address (X LSB)
#define BMI088_GYRO_BW_REG        0x10U	 // Band width register address
#define BMI088_GYRO_BW_400_47     0x03U  // ODR 400 Hz, and filter 47 Hz
#define BMI088_GYRO_BW_200_23     0x04U  // ODR 200 Hz, and filter 23 Hz

// Registri dell'accelerometro BMI088
#define BMI088_ACC_CHIP_ID_REG    0x00U
#define BMI088_ACC_CHIP_ID_VAL    0x1EU  // Expected ID
#define BMI088_ACC_X_LSB          0x12U  // First Data Address (X LSB)
#define BMI088_ACC_CONF_REG       0x40U  // Filter frequency
#define BMI088_ACC_RANGE_REG      0x41U  // Range
#define BMI088_ACC_PWR_CONF_REG   0x7CU  // Energy save mode
#define BMI088_ACC_PWR_CTRL_REG   0x7DU  // Switch on

#define BMI088_ACC_PWR_ACTIVE     0x00U  // Active mode (no suspend)
#define BMI088_ACC_ENABLE         0x04U  // Accelerometer on
#define BMI088_ACC_CONF_200HZ     0xA9U  // ODR 200 Hz, Normal filtering
#define BMI088_ACC_RANGE_6G       0x01U  // ±6 g

// Sensitivity at ±6 g: 32768 / 6 = 5461,33 LSB for g
#define BMI088_ACC_SENS_6G        5461.33f

// Addresses to pass to STM32 HAL I2C functions
#define BMI088_ACCEL_HAL_ADDR  (BMI088_ACCEL_ADDR << 1)
#define BMI088_GYRO_HAL_ADDR   (BMI088_GYRO_ADDR  << 1)
#define BMP388_BARO_HAL_ADDR   (BMP388_ADDR       << 1)

// Sensitivity gyroscope at ±500 °/s: 32768 / 500 = 65.536 LSB for °/s
#define BMI088_GYRO_SENS_500     65.536f

#define I2C_TIMEOUT_MS            100U

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c3;

TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C3_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


/*
int _write(int fd, char *ptr, int len) {

    if (fd == 1) {
        HAL_StatusTypeDef hstatus;
        hstatus = HAL_UART_Transmit(&huart2, (uint8_t*) ptr, len, HAL_MAX_DELAY);
        if (hstatus == HAL_OK)
            return len;
        else
            return -1;
    } else if (fd == 2) {
        for (int i = 0; i < len; i++) {
            ITM_SendChar(ptr[i]);
        }
        return len;
    } else {
        return -1;
    }
    return -1;
}
*/

// GYRO CODE
/**
 * Initialize the gyro: verify the ID and set the range at ±500 °/s.
 * Returns HAL_OK if no problems are encountered when executing the code?
 */

HAL_StatusTypeDef gyro_init(void)
{
    uint8_t id = 0;
    uint8_t range = BMI088_GYRO_RANGE_500;
    uint8_t bw = BMI088_GYRO_BW_400_47;
    uint8_t readback = 0;
    HAL_StatusTypeDef status;

    HAL_Delay(2);  // switch on timer

    // Read the ID to verify the sensor responds
    status = HAL_I2C_Mem_Read(&hi2c3, BMI088_GYRO_HAL_ADDR, BMI088_GYRO_CHIP_ID_REG,
                              I2C_MEMADD_SIZE_8BIT, &id, 1, I2C_TIMEOUT_MS);
    if (status != HAL_OK) return status;
    if (id != BMI088_GYRO_CHIP_ID_VAL) return HAL_ERROR;

    // set measurement range to  ±500 °/s
    status = HAL_I2C_Mem_Write(&hi2c3, BMI088_GYRO_HAL_ADDR, BMI088_GYRO_RANGE_REG,
                               I2C_MEMADD_SIZE_8BIT, &range, 1, I2C_TIMEOUT_MS);
    if (status != HAL_OK) return status;

    // Set sampling frequency(ODR) and low-pass filter(OSR)
    status = HAL_I2C_Mem_Write(&hi2c3, BMI088_GYRO_HAL_ADDR, BMI088_GYRO_BW_REG,
                               I2C_MEMADD_SIZE_8BIT, &bw, 1, I2C_TIMEOUT_MS);
    if (status != HAL_OK) return status;

    // Chack that the range is consistent
    status = HAL_I2C_Mem_Read(&hi2c3, BMI088_GYRO_HAL_ADDR, BMI088_GYRO_RANGE_REG,
                              I2C_MEMADD_SIZE_8BIT, &readback, 1, I2C_TIMEOUT_MS);
    if (status != HAL_OK) return status;
    if (readback != range) return HAL_ERROR;

    // Reads the band (the 7th bit is always at 1 therefore it is masked)
    status = HAL_I2C_Mem_Read(&hi2c3, BMI088_GYRO_HAL_ADDR, BMI088_GYRO_BW_REG,
                              I2C_MEMADD_SIZE_8BIT, &readback, 1, I2C_TIMEOUT_MS);
    if (status != HAL_OK) return status;
    if ((readback & 0x7FU) != bw) return HAL_ERROR;

    return HAL_OK;
}

/**
 * Read Gyro angular speed of the three axis in °/s
 * it returns HAL_OK if the reading went well
 */

HAL_StatusTypeDef gyro_read(float *gx, float *gy, float *gz){

	uint8_t buf[6];
	// it reads all three axes in an only transaction so X,Y and Z belongs to the same sampling
	HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c3, BMI088_GYRO_HAL_ADDR, BMI088_GYRO_RATE_X_LSB, I2C_MEMADD_SIZE_8BIT, &buf[0], 6, I2C_TIMEOUT_MS);

	if (status != HAL_OK){
		return status;
	}

	// Little endian data, first LSB and later MSB
	int16_t x =(uint16_t)((buf[1]<<8)|buf[0]);
	int16_t y =(uint16_t)((buf[3]<<8)|buf[2]);
	int16_t z =(uint16_t)((buf[5]<<8)|buf[4]);

	*gx = x/BMI088_GYRO_SENS_500;
	*gy = y/BMI088_GYRO_SENS_500;
	*gz = z/BMI088_GYRO_SENS_500;

	return HAL_OK;
}

// ACCELL CODE

/**
 * Initialize accelerometer: verify ID, Switch on,
 * and set frequency and range.
 */
HAL_StatusTypeDef accel_init(void)
{
    uint8_t id = 0, val, readback = 0;
    HAL_StatusTypeDef status;

    HAL_Delay(2);  // switch on timer

    // Verify ID Chip
    status = HAL_I2C_Mem_Read(&hi2c3, BMI088_ACCEL_HAL_ADDR, BMI088_ACC_CHIP_ID_REG,
                              I2C_MEMADD_SIZE_8BIT, &id, 1, I2C_TIMEOUT_MS);
    if (status != HAL_OK) return status;
    if (id != BMI088_ACC_CHIP_ID_VAL) return HAL_ERROR;

    // Exit from suspend state
    val = BMI088_ACC_PWR_ACTIVE;
    status = HAL_I2C_Mem_Write(&hi2c3, BMI088_ACCEL_HAL_ADDR, BMI088_ACC_PWR_CONF_REG,
                               I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);
    if (status != HAL_OK) return status;
    HAL_Delay(5);

    // Switch on accellerometer
    val = BMI088_ACC_ENABLE;
    status = HAL_I2C_Mem_Write(&hi2c3, BMI088_ACCEL_HAL_ADDR, BMI088_ACC_PWR_CTRL_REG,
                               I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);
    if (status != HAL_OK) return status;
    HAL_Delay(5);

    // Set sampling frequency and filter
    val = BMI088_ACC_CONF_200HZ;
    status = HAL_I2C_Mem_Write(&hi2c3, BMI088_ACCEL_HAL_ADDR, BMI088_ACC_CONF_REG,
                               I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);
    if (status != HAL_OK) return status;

    // Set range to ±6 g
    val = BMI088_ACC_RANGE_6G;
    status = HAL_I2C_Mem_Write(&hi2c3, BMI088_ACCEL_HAL_ADDR, BMI088_ACC_RANGE_REG,
                               I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);
    if (status != HAL_OK) return status;

    // Check if the correct range is written
    status = HAL_I2C_Mem_Read(&hi2c3, BMI088_ACCEL_HAL_ADDR, BMI088_ACC_RANGE_REG,
                              I2C_MEMADD_SIZE_8BIT, &readback, 1, I2C_TIMEOUT_MS);
    if (status != HAL_OK) return status;
    if (readback != BMI088_ACC_RANGE_6G) return HAL_ERROR;

    return HAL_OK;
}

/**
 * Read the Accelerometer value of the three axes in g.
 */
HAL_StatusTypeDef accel_read(float *ax, float *ay, float *az)
{
    uint8_t buf[6];

    // Reads X, Y an Z in one transaction
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c3, BMI088_ACCEL_HAL_ADDR,
                                                BMI088_ACC_X_LSB, I2C_MEMADD_SIZE_8BIT,
                                                buf, 6, I2C_TIMEOUT_MS);
    if (status != HAL_OK) return status;

    // Little endian, as the gyyro
    int16_t x = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t y = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t z = (int16_t)((buf[5] << 8) | buf[4]);

    *ax = x / BMI088_ACC_SENS_6G;
    *ay = y / BMI088_ACC_SENS_6G;
    *az = z / BMI088_ACC_SENS_6G;

    return HAL_OK;
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C3_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */


  /*
    i2cDeviceCount = 0;
    i2cScanDone = 0;

    for (uint16_t address = 0x08; address <= 0x77; address++)
    {
        HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(&hi2c3, (uint16_t)(address << 1), 3, 10);

        if (status == HAL_OK)
        {
            i2cDevices[i2cDeviceCount] = (uint8_t)address;
            i2cDeviceCount++;
        }
    }

    i2cScanDone = 1;
  */

    // HAL_GPIO_TogglePin(MOTOR_1_GPIO_Port, MOTOR_1_Pin);

     /*Gyro*/
     HAL_StatusTypeDef gyro_status = gyro_init();
     // if the gyro does not respond correctly go in an infinite loop
     if(gyro_status !=HAL_OK){
  	   while(1){}
     }
     //Gyro variables
     float gx, gy, gz;

     /* Acell*/
     HAL_StatusTypeDef acc_status = accel_init();
     if(acc_status !=HAL_OK){
     	   while(1){}
        }
     // Acc variables
     float ax, ay, az;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	 gyro_status = gyro_read(&gx, &gy, &gz);
	 acc_status = accel_read(&ax, &ay, &az);
	 HAL_Delay(1);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.ClockSpeed = 100000;
  hi2c3.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
