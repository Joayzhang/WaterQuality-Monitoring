
#include "stm32f10x.h"
#include <stdio.h>
#include <math.h>

/* ==============================================================================
 * 1. 滴答定时器延时函数 (极度精确，DS18B20必备)
 * ============================================================================== */
static uint8_t  fac_us = 0;
static uint16_t fac_ms = 0;

void Delay_Init(void) {
    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);
    fac_us = SystemCoreClock / 8000000;
    fac_ms = (uint16_t)fac_us * 1000;
}

void delay_us(uint32_t nus) {
    uint32_t temp;
    SysTick->LOAD = nus * fac_us;
    SysTick->VAL = 0x00;
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk ;
    do {
        temp = SysTick->CTRL;
    } while((temp & 0x01) && !(temp & (1 << 16)));
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->VAL = 0X00;
}

void delay_ms(uint16_t nms) {
    uint32_t temp;
    SysTick->LOAD = (uint32_t)nms * fac_ms;
    SysTick->VAL = 0x00;
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk ;
    do {
        temp = SysTick->CTRL;
    } while((temp & 0x01) && !(temp & (1 << 16)));
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->VAL = 0X00;
}

/* ==============================================================================
 * 2. 串口1初始化与 printf 重定向 (用于发送数据给LabVIEW)
 * ============================================================================== */
void UART1_Init(uint32_t bound) {
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    // TX - PA9
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // RX - PA10
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = bound;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(USART1, &USART_InitStructure);
    USART_Cmd(USART1, ENABLE);
}

// 重定向C库函数printf到USART1
int fputc(int ch, FILE *f) {
    while((USART1->SR & 0X40) == 0); // 循环发送,直到发送完毕
    USART1->DR = (u8) ch;
    return ch;
}

/* ==============================================================================
 * 3. ADC 初始化与多通道读取 (轮询方式，简单稳妥不翻车)
 * ============================================================================== */
void ADCx_Init(void) {
    ADC_InitTypeDef ADC_InitStructure;
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6); // 72M/6 = 12MHz (ADC时钟不能超过14M)

    // 配置 PA1(TDS), PA4(浑浊度), PA5(pH) 为模拟输入
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_4 | GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    ADC_DeInit(ADC1);
    ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
    ADC_InitStructure.ADC_ScanConvMode = DISABLE;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &ADC_InitStructure);

    ADC_Cmd(ADC1, ENABLE);
    ADC_ResetCalibration(ADC1);
    while(ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while(ADC_GetCalibrationStatus(ADC1));
}

uint16_t Get_Adc(uint8_t ch) {
    ADC_RegularChannelConfig(ADC1, ch, 1, ADC_SampleTime_239Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while(!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));
    return ADC_GetConversionValue(ADC1);
}

// 中位值平均滤波算法 (过滤水波纹干扰)
uint16_t Get_Adc_Filter(uint8_t ch, uint8_t count) {
    uint16_t value_buf[20];
    uint16_t temp, sum = 0;
    uint8_t i, j;
    if(count > 20) count = 20;

    for(i = 0; i < count; i++) {
        value_buf[i] = Get_Adc(ch);
        delay_ms(2);
    }
    for(j = 0; j < count - 1; j++) {
        for(i = 0; i < count - j - 1; i++) {
            if(value_buf[i] > value_buf[i+1]) {
                temp = value_buf[i];
                value_buf[i] = value_buf[i+1];
                value_buf[i+1] = temp;
            }
        }
    }
    for(i = 1; i < count - 1; i++) { sum += value_buf[i]; }
    return (sum / (count - 2));
}

/* ==============================================================================
 * 4. DS18B20 底层驱动 (单总线协议) 接在 PA0
 * ============================================================================== */
#define DS18B20_DQ_OUT(x) (x ? GPIO_SetBits(GPIOA, GPIO_Pin_0) : GPIO_ResetBits(GPIOA, GPIO_Pin_0))
#define DS18B20_DQ_IN     GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0)

void DS18B20_IO_OUT(void) {
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

void DS18B20_IO_IN(void) {
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; // 上拉输入
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

void DS18B20_Reset(void) {
    DS18B20_IO_OUT();
    DS18B20_DQ_OUT(0);
    delay_us(750);
    DS18B20_DQ_OUT(1);
    delay_us(15);
}

uint8_t DS18B20_Check(void) {
    uint8_t retry = 0;
    DS18B20_IO_IN();
    while (DS18B20_DQ_IN && retry < 200) { retry++; delay_us(1); }
    if(retry >= 200) return 1; else retry = 0;
    while (!DS18B20_DQ_IN && retry < 240) { retry++; delay_us(1); }
    if(retry >= 240) return 1;
    return 0;
}

uint8_t DS18B20_Read_Bit(void) {
    uint8_t data;
    DS18B20_IO_OUT();
    DS18B20_DQ_OUT(0);
    delay_us(2);
    DS18B20_DQ_OUT(1);
    DS18B20_IO_IN();
    delay_us(12);
    if(DS18B20_DQ_IN) data = 1; else data = 0;
    delay_us(50);
    return data;
}

uint8_t DS18B20_Read_Byte(void) {
    uint8_t i, j, dat = 0;
    for (i = 1; i <= 8; i++) {
        j = DS18B20_Read_Bit();
        dat = (j << 7) | (dat >> 1);
    }
    return dat;
}

void DS18B20_Write_Byte(uint8_t dat) {
    uint8_t j, testb;
    DS18B20_IO_OUT();
    for (j = 1; j <= 8; j++) {
        testb = dat & 0x01;
        dat = dat >> 1;
        if (testb) {
            DS18B20_DQ_OUT(0);
            delay_us(2);
            DS18B20_DQ_OUT(1);
            delay_us(60);
        } else {
            DS18B20_DQ_OUT(0);
            delay_us(60);
            DS18B20_DQ_OUT(1);
            delay_us(2);
        }
    }
}

void DS18B20_Start(void) {
    DS18B20_Reset();
    DS18B20_Check();
    DS18B20_Write_Byte(0xCC); // 跳过ROM
    DS18B20_Write_Byte(0x44); // 启动温度转换
}

uint8_t DS18B20_Init(void) {
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    DS18B20_Reset();
    return DS18B20_Check();
}

float DS18B20_Get_Temp(void) {
    uint8_t temp_L, temp_H;
    short temperature;
    float final_temp;
    
    DS18B20_Start();
    DS18B20_Reset();
    DS18B20_Check();
    DS18B20_Write_Byte(0xCC); // 跳过ROM
    DS18B20_Write_Byte(0xBE); // 读取寄存器

    temp_L = DS18B20_Read_Byte(); // 低八位
    temp_H = DS18B20_Read_Byte(); // 高八位
    temperature = temp_H;
    temperature <<= 8;
    temperature |= temp_L;
    
    final_temp = (float)temperature * 0.0625f;
    return final_temp;
}

/* ==============================================================================
 * 5. 主函数 Main
 * ============================================================================== */
int main(void) {
    // 传感器变量声明
    float temp_val = 0.0, ph_val = 0.0, tds_val = 0.0, turb_val = 0.0;
    float ph_voltage, tds_voltage, turb_voltage;

    // 系统初始化
    Delay_Init();              // 初始化精准延时
    UART1_Init(9600);          // 初始化串口，波特率9600 (LabVIEW里必须选9600)
    ADCx_Init();               // 初始化ADC模块
    
    printf("System Init OK...\r\n");
    
    // 初始化温度传感器
    if(DS18B20_Init() == 0) {
        printf("DS18B20 OK!\r\n");
    } else {
        printf("DS18B20 ERROR! Check wiring.\r\n");
    }

    // 主循环：采集、计算、发送
    while(1) {
        // --- 1. 读取水温 ---
        temp_val = DS18B20_Get_Temp();
        if(temp_val < 0 || temp_val > 100) temp_val = 25.0; // 容错机制

        // --- 2. 采集与计算 pH 值 (PA5 = ADC Channel 5) ---
        ph_voltage = (float)Get_Adc_Filter(5, 12) * 3.3f / 4096.0f;
        // 【校准提示】这里的1.50f是中性电压，-5.70f是斜率，你需要根据你实际买的pH模块调节电位器进行微调
        float ph_slope = -5.70f + 0.02f * (temp_val - 25.0f); 
        ph_val = 7.0f + (ph_voltage - 1.50f) * ph_slope;
        if(ph_val < 0.0f) ph_val = 0.0f;
        if(ph_val > 14.0f) ph_val = 14.0f;

        // --- 3. 采集与计算 TDS (PA1 = ADC Channel 1) ---
        tds_voltage = (float)Get_Adc_Filter(1, 12) * 3.3f / 4096.0f;
        float tds_comp_coeff = 1.0f + 0.02f * (temp_val - 25.0f); // 温度补偿系数
        float tds_comp_volt = tds_voltage / tds_comp_coeff;
        tds_val = (133.42f * pow(tds_comp_volt, 3) - 255.86f * pow(tds_comp_volt, 2) + 857.39f * tds_comp_volt) * 0.5f;
        if(tds_val < 0) tds_val = 0;

        // --- 4. 采集与计算 浑浊度 (PA4 = ADC Channel 4) ---
        turb_voltage = (float)Get_Adc_Filter(4, 12) * 3.3f / 4096.0f;
        // 简易映射模型：电压高=清澈，电压低=浑浊
        turb_val = -1120.4f * turb_voltage * turb_voltage + 5742.3f * turb_voltage - 4352.9f;
        if(turb_voltage > 2.5f) turb_val = 0.0f; 
        if(turb_val < 0.0f) turb_val = 0.0f;

        // --- 5. 串口组帧发送 (核心！LabVIEW就靠这行解析) ---
        // 格式: $T:25.3,P:7.21,D:150.5,U:12.4#\r\n
        printf("$T:%.1f,P:%.2f,D:%.1f,U:%.1f#\r\n", temp_val, ph_val, tds_val, turb_val);

        // 延时1秒，不要发太快，防止LabVIEW卡死
        delay_ms(1000); 
    }
}
