#include "stm32f051x8.h"
#include <stdio.h>

volatile uint32_t msTicks = 0; // millisecond counter

// SysTick Interrupt Handler - runs every 1 ms
void SysTick_Handler(void) {
    msTicks++;
}

// Get current time in ms
uint32_t millis(void) {
    return msTicks;
}

// UART1 TX init (PA9) @ 115200 baud, 8 MHz HSI
void USART1_Init(void) {
    RCC->AHBENR |= RCC_AHBENR_GPIOAEN;     // Enable GPIOA clock
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;  // Enable USART1 clock

    // PA9 → AF1 for USART1_TX
    GPIOA->MODER &= ~(3 << (9*2));
    GPIOA->MODER |=  (2 << (9*2));         // Alternate function mode
    GPIOA->AFR[1] &= ~(0xF << ((9-8)*4));
    GPIOA->AFR[1] |=  (1 << ((9-8)*4));    // AF1

    USART1->BRR = 8000000 / 115200;        // Baud rate
    USART1->CR1 = USART_CR1_TE | USART_CR1_UE; // Enable TX & USART
}

void USART1_SendChar(char c) {
    while (!(USART1->ISR & USART_ISR_TXE)); // Wait until TX ready
    USART1->TDR = c;
}

void USART1_SendString(char *str) {
    while (*str) USART1_SendChar(*str++);
}

// ADC init on PA0
void ADC1_Init(void) {
    RCC->AHBENR |= RCC_AHBENR_GPIOAEN;   // GPIOA clock
    GPIOA->MODER |= (3 << (0*2));        // PA0 analog
    GPIOA->PUPDR &= ~(3 << (0*2));       // No pull

    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;  // ADC1 clock
    ADC1->CR &= ~ADC_CR_ADEN;            // Disable ADC
    ADC1->CHSELR = ADC_CHSELR_CHSEL0;    // Channel 0 (PA0)
    ADC1->CFGR1 &= ~ADC_CFGR1_RES;       // 12-bit
    ADC1->CFGR1 &= ~ADC_CFGR1_CONT;      // Single conversion
    ADC1->SMPR = 0;                      // Short sample time

    ADC1->CR |= ADC_CR_ADCAL;            // Calibrate
    while (ADC1->CR & ADC_CR_ADCAL);

    ADC1->CR |= ADC_CR_ADEN;             // Enable ADC
    while (!(ADC1->ISR & ADC_ISR_ADRDY));
}

uint16_t ADC_Read(void) {
    ADC1->CR |= ADC_CR_ADSTART;          // Start conversion
    while (!(ADC1->ISR & ADC_ISR_EOC));  // Wait until complete
    return (uint16_t)ADC1->DR;
}

// TIM3 PWM init on PC8
void TIM3_PWM_Init(void) {
    RCC->AHBENR |= RCC_AHBENR_GPIOCEN;    // Enable GPIOC clock
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;   // Enable TIM3 clock

    // PC8 as AF1 (TIM3_CH3)
    GPIOC->MODER &= ~(3 << (8 * 2));
    GPIOC->MODER |=  (2 << (8 * 2));
    GPIOC->AFR[1] &= ~(0xF << ((8 - 8) * 4));
    GPIOC->AFR[1] |=  (1 << ((8 - 8) * 4));

    TIM3->PSC = 8 - 1;       // 8 MHz / 8 = 1 MHz
    TIM3->ARR = 1000 - 1;    // 1 MHz / 1000 = 1 kHz PWM

    TIM3->CCMR2 &= ~TIM_CCMR2_OC3M;
    TIM3->CCMR2 |= (6 << 4); // PWM mode 1
    TIM3->CCMR2 |= TIM_CCMR2_OC3PE;
    TIM3->CCER |= TIM_CCER_CC3E;
    TIM3->CCR3 = 0;
    TIM3->CR1 |= TIM_CR1_ARPE;
    TIM3->CR1 |= TIM_CR1_CEN;
}

int main(void) {
    char buffer[40];
    uint32_t lastPrintTime = 0;

    USART1_Init();
    ADC1_Init();
    TIM3_PWM_Init();

    // Configure SysTick for 1ms interrupts
    SysTick_Config(8000000 / 1000); // 8 MHz / 1000 = 1 ms

    while (1) {
        uint16_t adc_val = ADC_Read();
        float duty = ((float)adc_val / 4095.0f) * 100.0f;
        float voltage = ((float)adc_val / 4095.0f) * 3.3f;

        // Update PWM duty instantly
        TIM3->CCR3 = (adc_val * (TIM3->ARR + 1)) / 4095;

        // Print every 500 ms without blocking
        if ((millis() - lastPrintTime) >= 500) {
            lastPrintTime = millis();
            sprintf(buffer, "Duty: %.1f%%  Voltage: %.2fV\r\n", duty, voltage);
            USART1_SendString(buffer);
        }
    }
}
