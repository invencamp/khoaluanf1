//#include "stm32f10x.h" // Thu vi?n CMSIS chu?n cho dòng F1

//void delay(volatile uint32_t count) {
//    while(count--) {
//        __NOP(); // No operation
//    }
//}

//void SystemInit (){};

//int main(void) {
//    // 1. C?p xung clock cho Port C (Bit 4 trong thanh ghi RCC_APB2ENR)
//    RCC->APB2ENR |= (1 << 4);

//    // 2. C?u hình PC13 là Output, ch? d? Push-Pull, t?c d? max 2MHz
//    // PC13 thu?c thanh ghi CRH (t? chân 8 d?n 15)
//    GPIOC->CRH &= ~(0xF << 20); // Xóa c?u hình cu c?a PC13 (bit 20 d?n 23)
//    GPIOC->CRH |=  (0x2 << 20); // Ghi c?u hình m?i: Mode = 10 (Output 2MHz), CNF = 00 (Push-Pull)

//    while(1) {
//        // B?t LED (Kéo PC13 xu?ng 0)
//        // Dùng thanh ghi BSRR: Ghi 1 vào bit 29 (Reset bit 13)
//        GPIOC->BSRR = (1 << 29); 
//        delay(1000000); 

//        // T?t LED (Kéo PC13 lên 1)
//        // Dùng thanh ghi BSRR: Ghi 1 vào bit 13 (Set bit 13)
//        GPIOC->BSRR = (1 << 13); 
//        delay(1000000); 
//    }
//}

#include "stm32f10x.h"
#include "math.h"
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h> 

// M?c d?nh STM32F1 ch?y th?ch anh n?i HSI 8MHz n?u chua g?i SystemInit() c?u hình PLL.
// Hãy ch?nh l?i bi?n này thành 72000000U n?u b?n c?u hình chip ch?y ? 72MHz.
uint32_t SystemCoreClock = 8000000U; 
#define PULSES_PER_REVOLUTION 1320.0f

float Setpoint = 80.0;
float alpha_encoder = 0.2f; 
float d = 50.0;      
float h = 0.01; 

volatile uint32_t uwTick;
volatile uint32_t t_start = 0;       
volatile int16_t encoder_count_prev = 0;
volatile float Speed = 0.0;
volatile float Speed_prev1 = 0, Speed_prev2 = 0; 
volatile float a = 0.0;       
volatile float Tu = 0.0;      
volatile float Kp, Ki, Kd, Ti, Td;
volatile float q0, q1, q2;    
volatile float u = 0, u_prev = 0;      
volatile float error_prev = 0.0;     
volatile int crossing_count = 0;     
volatile float speed_max = 0.0;      
volatile float speed_min = 9999.0;   
volatile float e0 = 0, e1 = 0, e2 = 0; 
volatile bool tuning_done = false;   
volatile bool is_calculated = false; 

volatile float ad = 0.0, bd = 0.0;
volatile float delta_D_prev = 0.0; 
float N_filter = 10.0; 

// Khai báo bi?n toàn c?c
volatile char rx_buffer[16];
volatile uint8_t rx_index = 0;
volatile bool new_setpoint_received = false;

// N?u dã có c?u hình clock ngoài thì có th? b? tr?ng hàm này
void SystemInit(void){}

void Encoder_Init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN; // B?t Clock cho GPIOA
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN; // B?t Clock cho TIM3
    
    // Dùng PA6 và PA7 cho TIM3 Encoder
    // STM32F1: PA6 và PA7 c?u hình là Input Pull-up/Pull-down (0x8)
    GPIOA->CRL &= ~((0x0FU << (6 * 4)) | (0x0FU << (7 * 4))); // Xóa c?u hình cu c?a PA6, PA7
    GPIOA->CRL |= ((0x08U << (6 * 4)) | (0x08U << (7 * 4)));  // Ch?n ch? d? Input PU/PD
    GPIOA->ODR |= (1 << 6) | (1 << 7);                        // Kích ho?t Pull-up cho PA6, PA7
    
    // TIM3 -> Hardware Encoder
    TIM3->CCMR1 |= TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0; 
    // B?t b? l?c (Filter) m?c 3
    TIM3->CCMR1 |= (3U << 4) | (3U << 12); // IC1F ? bit 4, IC2F ? bit 12
    // Không d?o c?c (b?t c?nh lên)
    TIM3->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC2P); 
    // Ch?n ch? d? Encoder Mode 3
    TIM3->SMCR &= ~TIM_SMCR_SMS;
    TIM3->SMCR |= (3U << 0); // SMS ? bit 0
    // B?t Counter
    TIM3->CR1 |= TIM_CR1_CEN;
}
    
void PWM_Init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;  // B?t Clock cho GPIOA
    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN;  // B?t Clock cho Alternate Function (B?t bu?c)
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;  // B?t Clock cho TIM2
    
    // Dùng PA0 cho TIM2_CH1 PWM
    // STM32F1: PA0 c?u hình là Alternate Function Push-Pull (50MHz) -> 0xB
    GPIOA->CRL &= ~(0x0FU << (0 * 4));   // Xóa tr?ng thái cu chân PA0
    GPIOA->CRL |= (0x0BU << (0 * 4));    // Ch?n AF PP (1011)

    // C?u hình Timer 2 d? bam xung PWM (T?n s? 1kHz)
    TIM2->PSC = (SystemCoreClock / 1000000U) - 1; // Ð?m m?i 1 us
    TIM2->ARR = 1000 - 1;                         // Chu k? 1000 us = 1 ms (1kHz)
    TIM2->CCR1 = 0;                               // Duty Cycle = 0%
    
    // Kênh 1 (CH1) -> PWM Mode 1
    TIM2->CCMR1 &= ~TIM_CCMR1_OC1M;      
    TIM2->CCMR1 |= (6U << 4);            // 110 (6): PWM mode 1 (Bit 4)
    TIM2->CCMR1 |= TIM_CCMR1_OC1PE;      // Preload -> CCR1
    TIM2->CCER |= TIM_CCER_CC1E;         // B?t Output trên CH1
    TIM2->CR1 |= TIM_CR1_ARPE;           // B?t Auto-reload preload
    TIM2->EGR |= TIM_EGR_UG;             // C?p nh?t cu?ng b?c thanh ghi
    TIM2->CR1 |= TIM_CR1_CEN;            // B?t d?u d?m!
}

void Relay_AutoTune();
void Calculate_PID_ZieglerNichols();
void PID_Velocity_Control();

void SysTick_Handler(void) { // Ng?t SysTick 10ms
    uwTick += 10; 
    volatile int16_t encoder_count = TIM3->CNT;
    volatile int16_t delta_ticks = (int16_t)(encoder_count - encoder_count_prev);
    volatile float speed_rpm = (delta_ticks * 100.0f * 60.0f) / PULSES_PER_REVOLUTION;
    
    // L?c thông th?p EMA
    Speed = (alpha_encoder * speed_rpm) + ((1.0f - alpha_encoder) * Speed);
    encoder_count_prev = encoder_count;
    
    if (tuning_done == false) {
        Relay_AutoTune();
    } else {                                                                                                                                                                                    
        if (is_calculated == false) {
            Calculate_PID_ZieglerNichols();
            is_calculated = true;
        }
        PID_Velocity_Control();
    }
}

int main(void){
    // C?u hình ng?t SysTick m?i 10ms
    SysTick->LOAD = (SystemCoreClock / 100) - 1;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
    
    // C?u hình USART2 (PA2 = TX, PA3 = RX)
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;   // B?t Clock GPIOA
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN; // B?t Clock USART2
    
    // PA2: AF Push-Pull (0xB), PA3: Floating Input (0x4)
    GPIOA->CRL &= ~((0x0FU << (2 * 4)) | (0x0FU << (3 * 4)));
    GPIOA->CRL |= ((0x0BU << (2 * 4)) | (0x04U << (3 * 4)));
    
    // C?u hình Baudrate (Gi? d?nh PCLK1 = SystemCoreClock)
    USART2->BRR = SystemCoreClock / 115200;
    
    // STM32F1: Kích ho?t USART (UE bit 13), B?t TX (TE bit 3), B?t RX (RE bit 2), Ng?t RXNE (RXNEIE bit 5)
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    
    NVIC_EnableIRQ(USART2_IRQn); // Kích ho?t ng?t USART2 trong NVIC
    
    PWM_Init();
    Encoder_Init();
    
    volatile uint32_t last = 0;
    char text[48];
    char t[48];
    
    while (1){
			//TIM2->CCR1 = 500;
        if (new_setpoint_received) {
            float temp_setpoint = atof((const char*)rx_buffer); 
            if (temp_setpoint >= 0 && temp_setpoint <= 1000) { 
                Setpoint = temp_setpoint;
            }
            new_setpoint_received = false;
        }
        
        if (uwTick - last >= 80){
            if (tuning_done == false) {
                sprintf(text, "TUNING... enc=%.1f; pwm=%.1f\r\n", Speed, u);
                for (int i = 0; i < strlen(text); i++) {
                    USART2->DR = text[i]; // STM32F1 dùng DR thay vì TDR
                    while (!(USART2->SR & USART_SR_TXE)); // Ch? TXE trên thanh ghi SR
                }
            } else {
                sprintf(text, "PID RUN: enc=%.1f; pwm=%.1f\r\n", Speed, u);
                sprintf(t, "kp=%.1f; ki=%.1f; kd=%.1f\r\n", Kp, Ki, Kd); 
                for (int i = 0; i < strlen(text); i++) {
                    USART2->DR = text[i];
                    while (!(USART2->SR & USART_SR_TXE));
                }
                while (!(USART2->SR & USART_SR_TC)); // Ch? TC truy?n xong
                for (int j = 0; j < strlen(t); j++) {
                    USART2->DR = t[j];
                    while (!(USART2->SR & USART_SR_TXE));
                }
            }
            while (!(USART2->SR & USART_SR_TC));
            last = uwTick;
        }
    }
}

void Relay_AutoTune() {
    float hys = 5.0;     
    volatile float error = Setpoint - Speed;
    if (error > hys) {
        u = d;       
    } else if (error < -hys) {
        u = -d;      
    }
    if (Speed > speed_max) speed_max = Speed;
    if (Speed < speed_min) speed_min = Speed;
    
    if (error_prev > 0 && error <= 0) { 
        crossing_count++;
        if (crossing_count == 1) {
             t_start = uwTick; 
            speed_max = Setpoint; 
            speed_min = Setpoint;
        } else if (crossing_count == 3) {
            uint32_t t_end = uwTick;
            Tu = (t_end - t_start) / 1000.0; 
            a = (speed_max - speed_min) / 2.0;
            u_prev = u;
            crossing_count = 0;
            tuning_done = true; 
        }
    }
    error_prev = error;
    e2 = e1;
    e1 = error;
    if (u > 0.0) {
        TIM2->CCR1 = (uint32_t)(u * 10.0);
    } else {
        TIM2->CCR1 = 0;
    }
}

void Calculate_PID_ZieglerNichols() {
    volatile float Ku = (4.0 * d) / (3.14159 * a);
    Kp = 0.6 * Ku;
    Ti = 0.5 * Tu;
    Ki = Kp / Ti;
    
    // Test b? Kd
    Td = 0.0;      
    Kd = 0.0;
    
    ad = Td / (Td + N_filter * h);
    bd = (Kp * Td * N_filter) / (Td + N_filter * h);

    u_prev = u;                
    e1 = Setpoint - Speed;    
    Speed_prev1 = Speed;
    Speed_prev2 = Speed;
    delta_D_prev = 0.0; 
}

void PID_Velocity_Control() {
    e0 = Setpoint - Speed;
    float delta_P = Kp * (e0 - e1);
    float delta_I = Ki * h * e0;
    float delta_D = ad * delta_D_prev - bd * (Speed - 2.0 * Speed_prev1 + Speed_prev2);
    
    delta_D_prev = delta_D; 
    
    volatile float delta_u = delta_P + delta_I + delta_D;
    u = u_prev + delta_u; 
    
    if (u > 60.0) u = 60.0; 
    if (u < 0.0)   u = 0.0;   
    
    e1 = e0;
    Speed_prev2 = Speed_prev1; 
    Speed_prev1 = Speed;
    u_prev = u;

    TIM2->CCR1 = (uint32_t)(u * 10.0);
}

void USART2_IRQHandler(void)
{
    // Ki?m tra xem ng?t có ph?i do nh?n d? li?u (RXNE) không
    if (USART2->SR & USART_SR_RXNE) 
    {
        char c = (char)(USART2->DR); // Ð?c ký t? (F1 dùng DR)
        if (c == 't') {
            tuning_done = false;
            crossing_count = 0;
            speed_max = 0.0;
            speed_min = 9999.0;
            error_prev = 0.0;
            t_start = 0;
            
            u = 0; 
            TIM2->CCR1 = 0;
            return;
        }
        
        if (c == '\n' || c == '\r') 
        {
            if (rx_index > 0) 
            {
                rx_buffer[rx_index] = '\0'; 
                new_setpoint_received = true; 
            }
            rx_index = 0; 
        }
        else if (rx_index < sizeof(rx_buffer) - 1) 
        {
            rx_buffer[rx_index++] = c; 
        }
    }
}