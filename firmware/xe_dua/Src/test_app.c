/**
 * @file    test_app.c
 * @brief   Menu chọn bài test. Gõ số 0..8 trong terminal (UART1 hoặc Bluetooth), 'q' để thoát bài test.
 */
#include "main.h"
#include "test_app.h"
#include "motor.h"

extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;

uint16_t t_ir_raw[4] __attribute__((aligned(4)));

static void menu(void)
{
    T_Print("\r\n========== TEST LINH KIEN XE_DUA ==========\r\n"
            " 0  Tu kiem tra nhanh (MPU, ToF, IR, I2C)\r\n"
            " 1  GPIO: LED, nut START, cong tac, DIP\r\n"
            " 2  IR: 4 cam bien do vach (ADC)\r\n"
            " 3  Encoder 2 banh (do CPR)\r\n"
            " 4  Motor + DRV8833 (NHAC XE LEN!)\r\n"
            " 5  Quet bus I2C\r\n"
            " 6  MPU6050 (gyro Z)\r\n"
            " 7  5 cam bien ToF VL53L0X\r\n"
            " 8  Bluetooth HC-06\r\n"
            " 9  SUT AP NGUON: motor + 5 ToF + gyro + IR cung chay (NHAC XE LEN!)\r\n"
            "Go so roi Enter (hoac chi go so). Trong bai test: q = thoat.\r\n> ");
}

void TestApp_Init(void)
{
    Motor_Init();                               /* PWM chạy, motor phanh (an toàn) */
    T_XshutAll(false);
    T_Leds(0x0F);

    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)t_ir_raw, 4);
    __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_TC | DMA_IT_HT);   /* tránh bão ngắt */

    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    T_EncReset();

    HAL_Delay(300);
    T_Leds(0x00);
    T_Print("\r\n[XE_DUA] Firmware TEST da khoi dong. HCLK=%lu Hz\r\n", (unsigned long)HAL_RCC_GetHCLKFreq());
    {   /* nguyen nhan reset lan truoc: BOR (khong POR) = sut ap nguon; chi PIN = chan NRST bi keo */
        uint32_t csr = RCC->CSR;
        T_Print("Reset:%s%s%s%s%s\r\n",
                (csr & RCC_CSR_PORRSTF) ? " POR(cap nguon)" : "",
                ((csr & RCC_CSR_BORRSTF) && !(csr & RCC_CSR_PORRSTF)) ? " BOR(SUT AP NGUON!)" : "",
                (csr & RCC_CSR_PINRSTF) ? " PIN" : "",
                (csr & RCC_CSR_SFTRSTF) ? " SW" : "",
                (csr & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF)) ? " WDG" : "");
        __HAL_RCC_CLEAR_RESET_FLAGS();
    }
    menu();
}

void TestApp_Loop(void)
{
    static uint32_t t_blink = 0;
    int k = T_GetKey();

    /* LED0 nháy chậm = đang ở menu, chương trình còn sống */
    if (HAL_GetTick() - t_blink > 500u) {
        t_blink = HAL_GetTick();
        HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
    }
    if (k < 0) return;

    T_Print("%c\r\n", k);
    T_Leds(0);
    switch (k) {
    case '0': Test_SelfCheck(); break;
    case '1': Test_Gpio();      break;
    case '2': Test_Ir();        break;
    case '3': Test_Encoder();   break;
    case '4': Test_Motor();     break;
    case '5': Test_I2cScan();   break;
    case '6': Test_Mpu6050();   break;
    case '7': Test_Tof();       break;
    case '8': Test_Bluetooth(); break;
    case '9': Test_Power();     break;
    default:  break;
    }
    Motor_Set_PWM(0, 0);
    T_Leds(0);
    menu();
}
