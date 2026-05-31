#include <stdint.h>
#include <stdbool.h>
#include "MDR32F9Qx_config.h"

// Привязка сервоприводов
#define PIN_SERVO_BASE      4               // PA4 (Канал 4) - Поворот (myServo)
#define PIN_SERVO_ARM       1               // PA1 (Канал 2) - Подъем (myServo1)
#define PIN_SERVO_CLAW      0               // PA0 (Канал 1) - Хват (myServo2)

#define MOTORLATCH_PORT     MDR_PORTF
#define MOTORLATCH_PIN      0               // PF0 (D3)
#define MOTORCLK_PORT       MDR_PORTF
#define MOTORCLK_PIN        4               // PF4 (D4)
#define DATA_PORT           MDR_PORTA
#define MOTORDATA_PIN       6               // PA6 (D8)
#define EN_PORT             MDR_PORTA
#define MOTORENABLE_PIN     3               // PA3 (D7)

// Аппаратный ШИМ ходовых колес
#define PWM1_PORT           MDR_PORTA
#define PWM1_PIN            5               // PA5 (D11)
#define PWM2_PORT           MDR_PORTA
#define PWM2_PIN            2               // PA2 (D6)

// Дальномер HC-SR04
#define TRIG_PORT           MDR_PORTA
#define TRIG_PIN_POS        7               // PA7 (D9)
#define ECHO_PORT           MDR_PORTB
#define ECHO_PIN_POS        2               // PB2 (D13)

// Датчики линии (АЦП)
#define LINE_LEFT_PIN       3               // PD3 (A3)
#define LINE_CENTER_PIN     4               // PD4 (A4)
#define LINE_RIGHT_PIN      5               // PD5 (A5)

#define TX_PIN_POS          5               // PB5
#define RX_PIN_POS          6               // PB6

const int Dir_Forward = 92, Dir_Backward = 163, Dir_Turn_Left = 149, Dir_Turn_Right = 106;
const int Dir_Top_Left = 20, Dir_Bottom_Left = 129, Dir_Top_Right = 72, Dir_Bottom_Right = 34;
const int Dir_Stop = 0, Dir_Contrarotate = 172, Dir_Clockwise = 83;

int Black_Line = 500; // Порог чувствительности датчиков 
uint8_t model_var = 1, runMode = 0;

void delay_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        for (uint32_t j = 0; j < 2000; j++) __NOP();
    }
}
void delayMicroseconds(uint32_t us) {
    uint32_t start = MDR_TIMER2->CNT; 
    while (((MDR_TIMER2->CNT - start) & 0xFFFF) < us);
}
void pin_Mode(MDR_PORT_TypeDef* port, uint8_t pin_num, uint8_t mode) {
    if (port == MDR_PORTA) MDR_RST_CLK->PER_CLOCK |= (1 << 21);
    else if (port == MDR_PORTB) MDR_RST_CLK->PER_CLOCK |= (1 << 22);
    else if (port == MDR_PORTC) MDR_RST_CLK->PER_CLOCK |= (1 << 23);
    else if (port == MDR_PORTD) MDR_RST_CLK->PER_CLOCK |= (1 << 24);
    else if (port == MDR_PORTE) MDR_RST_CLK->PER_CLOCK |= (1 << 25);
    else if (port == MDR_PORTF) MDR_RST_CLK->PER_CLOCK |= (1 << 29);
    port->ANALOG |= (1 << pin_num);                 
    port->FUNC   &= ~(3 << (2 * pin_num));          
    port->PWR    |=  (3 << (2 * pin_num));          
    if (mode) port->OE |= (1 << pin_num);           
    else      port->OE &= ~(1 << pin_num);          
}
void digital_Write(MDR_PORT_TypeDef* port, uint8_t pin_num, uint8_t val) {
    if (val) port->RXTX |=  (1 << pin_num);
    else     port->RXTX &= ~(1 << pin_num);
}
void shiftOut(MDR_PORT_TypeDef* dPort, uint8_t dPin, MDR_PORT_TypeDef* cPort, uint8_t cPin, uint8_t val) {
    for (int i = 0; i < 8; i++) {
        if (val & (1 << (7 - i))) dPort->RXTX |= (1 << dPin);
        else                      dPort->RXTX &= ~(1 << dPin);
        cPort->RXTX |= (1 << cPin); delayMicroseconds(2);
        cPort->RXTX &= ~(1 << cPin); delayMicroseconds(2);
    }
}
void analog_Write(MDR_PORT_TypeDef* port, uint8_t pin_num, uint8_t spd) {
    if (port == MDR_PORTB && pin_num == 0) MDR_TIMER3->CCR1 = spd;
    else if (port == MDR_PORTA && pin_num == 5) MDR_TIMER1->CCR3 = (spd * 1999) / 255;
}
void Motor(int dir, int speed) {
    digital_Write(EN_PORT, MOTORENABLE_PIN, 0);
    analog_Write(PWM1_PORT, PWM1_PIN, speed);
    analog_Write(PWM2_PORT, PWM2_PIN, speed);
    digital_Write(MOTORLATCH_PORT, MOTORLATCH_PIN, 0);
    shiftOut(DATA_PORT, MOTORDATA_PIN, MOTORCLK_PORT, MOTORCLK_PIN, dir);
    digital_Write(MOTORLATCH_PORT, MOTORLATCH_PIN, 1);
}
void pwm_init(void) {
    MDR_RST_CLK->PER_CLOCK |= (1 << 22) | (1 << 16); MDR_RST_CLK->TIM_CLOCK |= (1 << 26);
    MDR_PORTB->OE |= (1 << PWM2_PIN); MDR_PORTB->FUNC &= ~(3 << (2 * PWM2_PIN));
    MDR_PORTB->FUNC |= (2 << (2 * PWM2_PIN)); MDR_PORTB->ANALOG |= (1 << PWM2_PIN); MDR_PORTB->PWR |= (3 << (2 * PWM2_PIN));
    MDR_TIMER3->CNTRL = 0; MDR_TIMER3->PSG = 80 - 1; MDR_TIMER3->ARR = 255;
    MDR_TIMER3->CH1_CNTRL = (0x6 << 9) | (1 << 8); MDR_TIMER3->CH1_CNTRL1 = (2 << 2) | (2 << 0); MDR_TIMER3->CNTRL |= (1 << 0);
    MDR_RST_CLK->PER_CLOCK |= (1 << 21) | (1 << 14); MDR_RST_CLK->TIM_CLOCK |= (1 << 24);
    MDR_PORTA->OE |= (1 << PWM1_PIN); MDR_PORTA->FUNC &= ~(3 << (2 * PWM1_PIN));
    MDR_PORTA->FUNC |= (2 << (2 * PWM1_PIN)); MDR_PORTA->ANALOG |= (1 << PWM1_PIN); MDR_PORTA->PWR |= (3 << (2 * PWM1_PIN));
    MDR_TIMER1->CH3_CNTRL = (0x6 << 9) | (1 << 8); MDR_TIMER1->CH3_CNTRL1 = (2 << 2) | (2 << 0);
}
void Servo_init(void) {
    MDR_RST_CLK->PER_CLOCK |= (1 << 21) | (1 << 14); MDR_RST_CLK->TIM_CLOCK |= (1 << 24);
    uint8_t pins[] = {PIN_SERVO_BASE, PIN_SERVO_ARM, PIN_SERVO_CLAW};
    for(int i=0; i<3; i++) {
        MDR_PORTA->OE |= (1 << pins[i]); MDR_PORTA->FUNC &= ~(0x3 << 2*pins[i]);
        MDR_PORTA->FUNC |= (0x2 << 2*pins[i]); MDR_PORTA->ANALOG |= (1 << pins[i]); MDR_PORTA->PWR |= (0x3 << 2*pins[i]);
    }
    MDR_TIMER1->CNTRL = 0; MDR_TIMER1->PSG = 80 - 1; MDR_TIMER1->ARR = 20000 - 1;
    MDR_TIMER1->CH4_CNTRL = (0x6 << 9) | (1 << 8); MDR_TIMER1->CH4_CNTRL1 = (2 << 2) | (2 << 0);
    MDR_TIMER1->CH2_CNTRL = (0x6 << 9) | (1 << 8); MDR_TIMER1->CH2_CNTRL1 = (2 << 2) | (2 << 0);
    MDR_TIMER1->CH1_CNTRL = (0x6 << 9) | (1 << 8); MDR_TIMER1->CH1_CNTRL1 = (2 << 2) | (2 << 0);
    MDR_TIMER1->CCR1 = 0; MDR_TIMER1->CCR2 = 0; MDR_TIMER1->CCR4 = 0; MDR_TIMER1->CNTRL |= (1 << 0);
}
void Servo_write(uint8_t index, uint8_t angle) {
    if (angle > 180) angle = 180;
    uint32_t ticks = 500 + (angle * 2000) / 180;
    if (index == 0)      MDR_TIMER1->CCR4 = ticks; // Поворот основание (PA4)
    else if (index == 1) MDR_TIMER1->CCR2 = ticks; // Подъем стрелы (PA1)
    else if (index == 2) MDR_TIMER1->CCR1 = ticks; // Хват клешни (PA0)
}
void HCSR04_Init(void) {
    MDR_RST_CLK->PER_CLOCK |= (1 << 21) | (1 << 22);
    MDR_PORTA->OE |= (1 << TRIG_PIN_POS); MDR_PORTA->FUNC &= ~(0x3 << 2*TRIG_PIN_POS);   
    MDR_PORTA->ANALOG |= (1 << TRIG_PIN_POS); MDR_PORTA->PWR |= (0x3 << 2 * TRIG_PIN_POS);
    MDR_PORTB->OE &= ~(1 << ECHO_PIN_POS); MDR_PORTB->FUNC &= ~(0x3 << 2 * ECHO_PIN_POS); MDR_PORTB->ANALOG |= (1 << ECHO_PIN_POS);
    MDR_RST_CLK->PER_CLOCK |= (1 << 15); MDR_RST_CLK->TIM_CLOCK |= (1 << 25);
    MDR_TIMER2->CNTRL = 0; MDR_TIMER2->PSG = 8 - 1; MDR_TIMER2->ARR = 0xFFFF; MDR_TIMER2->CNTRL |= (1 << 0);
}
unsigned long pulseIn(uint8_t pin, uint8_t state, unsigned long timeout) {
    uint32_t sw = MDR_TIMER2->CNT;
    while (((MDR_PORTB->RXTX >> pin) & 1) == state) { if (((MDR_TIMER2->CNT - sw) & 0xFFFF) > timeout) return 0; }
    sw = MDR_TIMER2->CNT;
    while (((MDR_PORTB->RXTX >> pin) & 1) != state) { if (((MDR_TIMER2->CNT - sw) & 0xFFFF) > timeout) return 0; }
    uint32_t ps = MDR_TIMER2->CNT;
    while (((MDR_PORTB->RXTX >> pin) & 1) == state) { if (((MDR_TIMER2->CNT - ps) & 0xFFFF) > timeout) return 0; }
    return (MDR_TIMER2->CNT - ps) & 0xFFFF;
}
float getDistance(void) {
    digital_Write(MDR_PORTA, TRIG_PIN_POS, 0); delayMicroseconds(2);
    digital_Write(MDR_PORTA, TRIG_PIN_POS, 1); delayMicroseconds(10);
    digital_Write(MDR_PORTA, TRIG_PIN_POS, 0);
    return (pulseIn(ECHO_PIN_POS, 1, 60000) * 34 / 100) / 2.0f;
}
void ADC_Init(void) {
    MDR_RST_CLK->PER_CLOCK |= (1 << 17) | (1 << 24); MDR_ADC->ADC1_CFG = (1 << 12) | (0 << 17);
    MDR_PORTD->ANALOG &= ~((1 << 3) | (1 << 4) | (1 << 5)); MDR_PORTD->OE &= ~((1 << 3) | (1 << 4) | (1 << 5));
    MDR_PORTD->FUNC &= ~((3 << (2*3)) | (3 << (2*4)) | (3 << (2*5)));
}
int analogRead(uint8_t channel) {
    MDR_ADC->ADC1_CFG = (1 << 12) | (channel << 4) | (1 << 11);
    while (!(MDR_ADC->ADC1_STATUS & (1 << 0)));
    return (MDR_ADC->ADC1_RESULT & 0x0FFF) >> 2;
}
void Serial_begin(void) {
    MDR_RST_CLK->PER_CLOCK |= (1 << 22);
    MDR_PORTB->OE |= (1 << TX_PIN_POS); MDR_PORTB->FUNC &= ~(3 << (2 * TX_PIN_POS));
    MDR_PORTB->FUNC |= (2 << (2 * TX_PIN_POS)); MDR_PORTB->ANALOG |= (1 << TX_PIN_POS); MDR_PORTB->PWR |= (3 << (2 * TX_PIN_POS));
    MDR_PORTB->OE &= ~(1 << RX_PIN_POS); MDR_PORTB->FUNC &= ~(3 << (2 * RX_PIN_POS));
    MDR_PORTB->FUNC |= (2 << (2 * RX_PIN_POS)); MDR_PORTB->ANALOG |= (1 << RX_PIN_POS); MDR_PORTB->PWR |= (3 << (2 * RX_PIN_POS));
    MDR_RST_CLK->PER_CLOCK |= (1 << 6); MDR_RST_CLK->UART_CLOCK = (1 << 24);
    MDR_UART1->CR = 0; MDR_UART1->IBRD = 58; MDR_UART1->FBRD = 5;
    MDR_UART1->LCR_H = (1 << 4) | (3 << 5); MDR_UART1->CR = (1 << 0) | (1 << 8) | (1 << 9);
}
uint8_t Serial_available(void) { return ((MDR_UART1->FR & (1 << 4)) == 0) ? 1 : 0; }
uint8_t Serial_read(void) { return (uint8_t)(MDR_UART1->DR & 0xFF); }

void ObstacleAvoidance(void) {
    float len_mm = getDistance(); delay_ms(100);
    if (len_mm >= 150.0f) { Motor(Dir_Forward, 240); }
    if (len_mm < 150.0f) {
        Motor(Dir_Stop, 0); delay_ms(50);
        Motor(Dir_Backward, 180); delay_ms(800);
        Motor(Dir_Contrarotate, 180); delay_ms(1500);
    }
}
void Follow(void) {
    float ut_dist = getDistance(); delay_ms(100);
    if (ut_dist < 150.0f && ut_dist > 0.0f) Motor(Dir_Backward, 180);
    else if (ut_dist >= 150.0f && ut_dist <= 250.0f) Motor(Dir_Stop, 0);
    else if (ut_dist >= 250.0f) Motor(Dir_Forward, 240);
}
void Tracking(void) {
    int L = analogRead(LINE_LEFT_PIN), C = analogRead(LINE_CENTER_PIN), R = analogRead(LINE_RIGHT_PIN);
    if (L < Black_Line && C >= Black_Line && R < Black_Line) Motor(Dir_Forward, 150);
    if (L >= Black_Line && L > R) Motor(Dir_Contrarotate, 100);
    if (R >= Black_Line && R > L) Motor(Dir_Clockwise, 100);
    if (L >= Black_Line && C >= Black_Line && R >= Black_Line) Motor(Dir_Stop, 0);
    if (L < Black_Line && C < Black_Line && R < Black_Line) Motor(Dir_Stop, 0);
}
void RX_Information(void) {
    if (!Serial_available()) return;
    uint8_t val = Serial_read();
    switch (val) {
        case '1': model_var = 1; break; case '2': model_var = 2; break; case '3': model_var = 3; break; case '4': model_var = 4; break;
        case 'B': if(model_var == 1) runMode = 0; break; case 'W': if(model_var == 1) runMode = 1; break;
        case 'S': if(model_var == 1) runMode = 2; break; case 'Q': if(model_var == 1) runMode = 3; break;
        case 'E': if(model_var == 1) runMode = 4; break; case 'R': if(model_var == 1) runMode = 6; break;
        case 'T': if(model_var == 1) runMode = 7; break; case 'Y': if(model_var == 1) runMode = 8; break;
        case 'U': if(model_var == 1) runMode = 9; break; case 'A': if(model_var == 1) runMode = 10; break;
        case 'D': if(model_var == 1) runMode = 11; break;
        
        // управление манипулятором 
        case 'I': if(model_var == 1) { runMode = 5; Servo_write(1, 0);   } break; // myServo1.write(0)
        case 'J': if(model_var == 1) { runMode = 5; Servo_write(1, 40);  } break; // myServo1.write(40)
        case 'K': if(model_var == 1) { runMode = 5; Servo_write(2, 120); } break; // myServo2.write(120)
        case 'L': if(model_var == 1) { runMode = 5; Servo_write(2, 90);  } break; // myServo2.write(90)
        case '5': if(model_var == 1) { runMode = 5; Servo_write(0, 30);  } break; // myServo.write(30)
        case '6': if(model_var == 1) { runMode = 5; Servo_write(0, 100); } break; // myServo.write(100)
        default: break;
    }
}
int main(void) {
    Serial_begin(); pwm_init(); HCSR04_Init(); Servo_init(); ADC_Init();
    pin_Mode(MOTORCLK_PORT, MOTORCLK_PIN, 1); pin_Mode(MOTORLATCH_PORT, MOTORLATCH_PIN, 1);
    pin_Mode(EN_PORT, MOTORENABLE_PIN, 1); pin_Mode(DATA_PORT, MOTORDATA_PIN, 1);
    
    Servo_write(0, 48); Servo_write(1, 48); Servo_write(2, 48);
    Motor(Dir_Stop, 0);
    while(1) {
        RX_Information();
       if (model_var == 1) {
           if (runMode == 0)       Motor(Dir_Forward, 70);
           else if (runMode == 1)  Motor(Dir_Forward, 240);
           else if (runMode == 2)  Motor(Dir_Backward, 180);
           else if (runMode == 3)  Motor(Dir_Turn_Left, 180);
           else if (runMode == 4)  Motor(Dir_Turn_Right, 180);
           else if (runMode == 6)  Motor(Dir_Top_Left, 180);
					 else if (runMode == 7)  Motor(Dir_Top_Right, 180);
           else if (runMode == 8)  Motor(Dir_Bottom_Left, 180);
           else if (runMode == 9)  Motor(Dir_Bottom_Right, 180);
           else if (runMode == 10) Motor(Dir_Contrarotate, 180);
           else if (runMode == 11) Motor(Dir_Clockwise, 180);
       } 
       else if (model_var == 2) { ObstacleAvoidance(); } 
       else if (model_var == 3) { Follow(); } 
       else if (model_var == 4) { Tracking(); }
    }
}


