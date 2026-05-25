/*
 * main.c
 * MSP430G2553 Firmware: Power Management and Control System
 * Comprehensive implementation with timer-driven state machine,
 * power sequencing, dual UARTs, I2C, and circular EEPROM buffer
 */

#include <msp430g2553.h>
#include <string.h>
#include <stdint.h>

/* ============================================================================
   CONFIGURATION DEFINES
   ============================================================================ */

#define SMCLK_FREQ       16000000UL  /* 16 MHz SMG oscillator */
#define TIMER_PERIOD     0.25        /* 0.25 second interrupt period */
#define TIMER_TICKS      (uint16_t)((SMCLK_FREQ * TIMER_PERIOD) / 8)  /* /8 divider */

#define HWUART_BAUD      19200
#define SWUART_BAUD      1200

#define I2C_EEPROM_ADDR  0x50
#define I2C_TEMP_ADDR    0x48

#define EEPROM_SIZE      32768
#define BUFFER_ENTRY_SIZE 5          /* 1 byte temp + 4 bytes epoch */
#define FIFO_SIZE        64
#define STRING_BUF_SIZE  32

/* GPIO Pin Definitions */
#define RED_LED_PORT     P1OUT
#define RED_LED_PIN      BIT1
#define GREEN_LED_PORT   P2OUT
#define GREEN_LED_PIN    BIT4
#define SWITCH_PORT      P1IN
#define SWITCH_PIN       BIT5

#define PI_OFF_PORT      P3OUT
#define PI_OFF_PIN       BIT3
#define PI_READY_OFF_PIN BIT4
#define PI_PWR_EN_PIN    BIT0
#define RADIO_PWR_EN_PIN BIT6
#define PWR_1V8_EN_PIN   BIT7

/* ============================================================================
   STATE MACHINE STATES
   ============================================================================ */

typedef enum {
    STATE_IDLE = 0,
    STATE_WAITING_INPUT = 1,
    STATE_POWER_ON_SEQ = 2,
    STATE_POWER_OFF_SEQ_START = 3,
    STATE_POWER_OFF_WAIT_REPLY = 4,
    STATE_POWER_OFF_SET_PIN = 5,
    STATE_POWER_OFF_WAIT_READY = 6,
    STATE_POWER_OFF_SHUTDOWN = 7
} system_state_t;

typedef enum {
    PWR_STATE_OFF = 0,
    PWR_STATE_ON = 1,
    PWR_STATE_POWERING_ON = 2,
    PWR_STATE_POWERING_OFF = 3
} power_state_t;

typedef enum {
    BATT_GOOD = 0,
    BATT_LOW = 1,
    BATT_CRITICAL = 2
} battery_state_t;

typedef enum {
    CHARGE_STATE_NOT_CHARGING = 0,
    CHARGE_STATE_CHARGING = 1,
    CHARGE_STATE_FULL = 2
} charge_state_t;

typedef enum {
    SWITCH_IDLE = 0,
    SWITCH_PRESSED = 1,
    SWITCH_SHORT_PRESS = 2,
    SWITCH_LONG_PRESS = 3,
    SWITCH_MULTI_PRESS = 4
} switch_state_t;

/* ============================================================================
   FIFO STRUCTURES
   ============================================================================ */

typedef struct {
    uint8_t buffer[FIFO_SIZE];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
} fifo_t;

typedef struct {
    char buffer[STRING_BUF_SIZE];
    uint16_t index;
    uint8_t complete;
} string_buffer_t;

/* ============================================================================
   GLOBAL STATE VARIABLES
   ============================================================================ */

volatile system_state_t system_state = STATE_IDLE;
volatile power_state_t power_state = PWR_STATE_OFF;
volatile battery_state_t battery_state = BATT_GOOD;
volatile charge_state_t charge_state = CHARGE_STATE_NOT_CHARGING;
volatile switch_state_t switch_state = SWITCH_IDLE;

volatile uint16_t timer_ticks = 0;
volatile uint16_t switch_press_count = 0;
volatile uint16_t switch_press_timer = 0;
volatile uint8_t switch_debounce_count = 0;
volatile uint8_t last_switch_state = 1;

volatile uint32_t epoch_time = 0;
volatile uint32_t pi_pwr_on_time = 0;
volatile uint32_t radio_pwr_on_time = 0;
volatile uint32_t power_off_timeout = 0;

volatile uint8_t reboot_requested = 0;
volatile uint8_t reboot_delay_count = 0;

fifo_t hwuart_rx_fifo;
fifo_t hwuart_tx_fifo;
fifo_t swuart_rx_fifo;
fifo_t swuart_tx_fifo;

string_buffer_t hwuart_string;
string_buffer_t swuart_string;

volatile uint8_t swuart_tx_bit_index = 0;
volatile uint16_t swuart_tx_shift = 0;
volatile uint8_t swuart_tx_active = 0;
volatile uint8_t swuart_rx_bit_count = 0;
volatile uint16_t swuart_rx_shift = 0;
volatile uint8_t swuart_rx_active = 0;
volatile uint16_t swuart_rx_char_timeout = 0;

volatile uint16_t i2c_byte_count = 0;
volatile uint8_t i2c_active = 0;
volatile uint8_t i2c_address = 0;
volatile uint16_t i2c_register = 0;
volatile uint8_t i2c_state = 0;

volatile uint16_t eeprom_write_ptr = 0;
volatile uint16_t eeprom_read_ptr = 0;

/* ============================================================================
   FIFO FUNCTIONS
   ============================================================================ */

void fifo_init(fifo_t *fifo) {
    fifo->head = 0;
    fifo->tail = 0;
    fifo->count = 0;
}

uint8_t fifo_put(fifo_t *fifo, uint8_t data) {
    if (fifo->count >= FIFO_SIZE) {
        return 0;
    }
    fifo->buffer[fifo->head] = data;
    fifo->head = (fifo->head + 1) % FIFO_SIZE;
    fifo->count++;
    return 1;
}

uint8_t fifo_get(fifo_t *fifo, uint8_t *data) {
    if (fifo->count == 0) {
        return 0;
    }
    *data = fifo->buffer[fifo->tail];
    fifo->tail = (fifo->tail + 1) % FIFO_SIZE;
    fifo->count--;
    return 1;
}

uint16_t fifo_available(fifo_t *fifo) {
    return fifo->count;
}

/* ============================================================================
   HARDWARE UART FUNCTIONS
   ============================================================================ */

void hwuart_init(void) {
    P1SEL |= BIT1 | BIT2;
    P1SEL2 |= BIT1 | BIT2;
    
    UCA0CTL1 |= UCSWRST;
    UCA0CTL0 = 0;
    UCA0CTL1 = UCSSEL_2;
    
    uint16_t brclk = SMCLK_FREQ / HWUART_BAUD;
    UCA0BR0 = brclk & 0xFF;
    UCA0BR1 = (brclk >> 8) & 0xFF;
    
    UCA0MCTL = 0;
    UCA0CTL1 &= ~UCSWRST;
    UCA0IE |= UCRXIE;
    
    fifo_init(&hwuart_rx_fifo);
    fifo_init(&hwuart_tx_fifo);
    hwuart_string.index = 0;
    hwuart_string.complete = 0;
}

void hwuart_putchar(uint8_t c) {
    while (!(IFG2 & UCA0TXIFG));
    UCA0TXBUF = c;
}

void hwuart_puts(const char *str) {
    while (*str) {
        hwuart_putchar(*str++);
    }
}

void hwuart_send_fifo(void) {
    uint8_t data;
    if (fifo_get(&hwuart_tx_fifo, &data)) {
        while (!(IFG2 & UCA0TXIFG));
        UCA0TXBUF = data;
    }
}

/* ============================================================================
   SOFTWARE UART (BIT-BANGED) FUNCTIONS
   ============================================================================ */

void swuart_init(void) {
    P2DIR |= BIT0;
    P2OUT |= BIT0;
    P2DIR &= ~BIT1;
    P2OUT |= BIT1;
    
    fifo_init(&swuart_rx_fifo);
    fifo_init(&swuart_tx_fifo);
    swuart_string.index = 0;
    swuart_string.complete = 0;
    swuart_tx_active = 0;
    swuart_rx_active = 0;
}

void swuart_putchar(uint8_t c) {
    fifo_put(&swuart_tx_fifo, c);
}

void swuart_puts(const char *str) {
    while (*str) {
        swuart_putchar(*str++);
    }
}

void swuart_tx_start(void) {
    if (swuart_tx_active == 0 && fifo_get(&swuart_tx_fifo, (uint8_t *)&swuart_tx_shift)) {
        swuart_tx_shift = (swuart_tx_shift << 1) | 0x200;
        swuart_tx_bit_index = 0;
        swuart_tx_active = 1;
    }
}

void swuart_tx_process(void) {
    if (swuart_tx_active) {
        if (swuart_tx_shift & 0x1) {
            P2OUT |= BIT0;
        } else {
            P2OUT &= ~BIT0;
        }
        swuart_tx_shift >>= 1;
        swuart_tx_bit_index++;
        
        if (swuart_tx_bit_index >= 10) {
            swuart_tx_active = 0;
            swuart_tx_start();
        }
    }
}

void swuart_rx_process(void) {
    if (P2IN & BIT1) {
        if (swuart_rx_active == 0) {
            swuart_rx_active = 1;
            swuart_rx_bit_count = 0;
            swuart_rx_shift = 0;
            swuart_rx_char_timeout = 10;
        }
    }
    
    if (swuart_rx_active) {
        swuart_rx_shift = (swuart_rx_shift >> 1);
        if ((P2IN & BIT1) == 0) {
            swuart_rx_shift |= 0x100;
        }
        swuart_rx_bit_count++;
        
        if (swuart_rx_bit_count >= 10) {
            uint8_t c = (swuart_rx_shift >> 1) & 0xFF;
            fifo_put(&swuart_rx_fifo, c);
            swuart_rx_active = 0;
        }
    }
}

/* ============================================================================
   I2C FUNCTIONS
   ============================================================================ */

void i2c_init(void) {
    P1SEL |= BIT6 | BIT7;
    P1SEL2 |= BIT6 | BIT7;
    
    UCB0CTL1 |= UCSWRST;
    UCB0CTL0 = UCMST | UCMODE_3 | UCSYNC;
    UCB0CTL1 = UCSSEL_2 | UCSWRST;
    
    uint16_t brclk = SMCLK_FREQ / 100000UL;
    UCB0BR0 = brclk & 0xFF;
    UCB0BR1 = (brclk >> 8) & 0xFF;
    
    UCB0CTL1 &= ~UCSWRST;
    UCB0IE |= UCTXIE | UCRXIE;
    
    i2c_active = 0;
}

void i2c_write_byte(uint8_t addr, uint16_t reg, uint8_t data) {
    while (UCB0CTL1 & UCTXSTP);
    
    i2c_address = addr;
    i2c_register = reg;
    i2c_byte_count = 1;
    UCB0I2CSA = addr;
    UCB0CTL1 |= UCTR | UCTXSTT;
    
    i2c_active = 1;
}

uint8_t i2c_read_byte(uint8_t addr, uint16_t reg) {
    while (UCB0CTL1 & UCTXSTP);
    
    i2c_address = addr;
    i2c_register = reg;
    i2c_byte_count = 1;
    UCB0I2CSA = addr;
    UCB0CTL1 |= UCTR | UCTXSTT;
    
    i2c_active = 1;
    
    while (i2c_active);
    
    return UCB0RXBUF;
}

/* ============================================================================
   EEPROM CIRCULAR BUFFER FUNCTIONS
   ============================================================================ */

void eeprom_circular_init(void) {
    eeprom_write_ptr = 0;
    eeprom_read_ptr = 0;
}

void eeprom_append_entry(uint8_t temp_compressed, uint32_t epoch) {
    uint8_t entry[BUFFER_ENTRY_SIZE];
    entry[0] = temp_compressed;
    entry[1] = (epoch >> 24) & 0xFF;
    entry[2] = (epoch >> 16) & 0xFF;
    entry[3] = (epoch >> 8) & 0xFF;
    entry[4] = epoch & 0xFF;
    
    for (int i = 0; i < BUFFER_ENTRY_SIZE; i++) {
        i2c_write_byte(I2C_EEPROM_ADDR, eeprom_write_ptr, entry[i]);
        eeprom_write_ptr = (eeprom_write_ptr + 1) % EEPROM_SIZE;
    }
}

uint8_t temp_to_compressed(int16_t temp_raw) {
    int16_t temp_c = temp_raw >> 4;
    if (temp_c < -40) temp_c = -40;
    if (temp_c > 87) temp_c = 87;
    
    uint8_t compressed = (uint8_t)(((temp_c + 40) * 2) & 0xFF);
    return compressed;
}

int16_t compressed_to_temp(uint8_t compressed) {
    int16_t temp_c = (compressed / 2) - 40;
    return temp_c << 4;
}

/* ============================================================================
   SYSTEM STATE MACHINE FUNCTIONS
   ============================================================================ */

void handle_battery_low(void) {
    if (battery_state == BATT_LOW && power_state == PWR_STATE_ON) {
        if (pi_pwr_on_time > 7200) {
            system_state = STATE_POWER_OFF_SEQ_START;
        }
    }
}

void handle_charge_status_change(void) {
    static charge_state_t last_charge_state = CHARGE_STATE_NOT_CHARGING;
    
    if (charge_state != last_charge_state) {
        if (last_charge_state == CHARGE_STATE_NOT_CHARGING && 
            charge_state != CHARGE_STATE_NOT_CHARGING) {
            system_state = STATE_POWER_OFF_SEQ_START;
        } else if (last_charge_state != CHARGE_STATE_NOT_CHARGING && 
                   charge_state == CHARGE_STATE_NOT_CHARGING) {
            system_state = STATE_POWER_ON_SEQ;
        }
        last_charge_state = charge_state;
    }
}

void power_on_sequence(void) {
    P3OUT |= PI_PWR_EN_PIN;
    pi_pwr_on_time = timer_ticks;
    
    timer_ticks++;
    if (timer_ticks % 8 >= 4) {
        P3OUT |= PWR_1V8_EN_PIN;
        timer_ticks++;
        if (timer_ticks % 8 >= 8) {
            P3OUT |= RADIO_PWR_EN_PIN;
            radio_pwr_on_time = timer_ticks;
            power_state = PWR_STATE_ON;
            system_state = STATE_IDLE;
        }
    }
}

void power_off_sequence_init(void) {
    system_state = STATE_POWER_OFF_SEQ_START;
    power_state = PWR_STATE_POWERING_OFF;
    power_off_timeout = timer_ticks;
    hwuart_puts("current status\r\n");
}

void power_off_sequence_process(void) {
    uint32_t time_elapsed = timer_ticks - power_off_timeout;
    
    switch (system_state) {
        case STATE_POWER_OFF_SEQ_START:
            hwuart_puts("current status\r\n");
            system_state = STATE_POWER_OFF_WAIT_REPLY;
            power_off_timeout = timer_ticks;
            break;
            
        case STATE_POWER_OFF_WAIT_REPLY:
            if (hwuart_string.complete) {
                if (strstr(hwuart_string.buffer, "OK")) {
                    system_state = STATE_POWER_OFF_SET_PIN;
                    hwuart_string.complete = 0;
                    hwuart_string.index = 0;
                } else if (time_elapsed > 30) {
                    system_state = STATE_POWER_OFF_SET_PIN;
                    hwuart_string.complete = 0;
                    hwuart_string.index = 0;
                }
            } else if (time_elapsed > 30) {
                system_state = STATE_POWER_OFF_SET_PIN;
            }
            break;
            
        case STATE_POWER_OFF_SET_PIN:
            P3OUT &= ~PI_OFF_PIN;
            system_state = STATE_POWER_OFF_WAIT_READY;
            power_off_timeout = timer_ticks;
            break;
            
        case STATE_POWER_OFF_WAIT_READY:
            if ((P3IN & PI_READY_OFF_PIN) || (time_elapsed > 30)) {
                system_state = STATE_POWER_OFF_SHUTDOWN;
                power_off_timeout = timer_ticks;
            }
            break;
            
        case STATE_POWER_OFF_SHUTDOWN:
            if (time_elapsed >= 2) {
                P3OUT &= ~PWR_1V8_EN_PIN;
                system_state = STATE_IDLE;
                power_state = PWR_STATE_OFF;
                pi_pwr_on_time = 0;
            }
            if (time_elapsed >= 4) {
                P3OUT &= ~PI_PWR_EN_PIN;
            }
            if (time_elapsed >= 6) {
                P3OUT &= ~RADIO_PWR_EN_PIN;
                system_state = STATE_IDLE;
                power_state = PWR_STATE_OFF;
            }
            break;
            
        default:
            break;
    }
}

void handle_switch_input(void) {
    switch (switch_state) {
        case SWITCH_SHORT_PRESS:
            system_state = STATE_WAITING_INPUT;
            switch_state = SWITCH_IDLE;
            break;
            
        case SWITCH_LONG_PRESS:
            if (power_state == PWR_STATE_ON) {
                system_state = STATE_POWER_OFF_SEQ_START;
            } else {
                system_state = STATE_POWER_ON_SEQ;
            }
            switch_state = SWITCH_IDLE;
            break;
            
        case SWITCH_MULTI_PRESS:
            system_state = STATE_WAITING_INPUT;
            switch_state = SWITCH_IDLE;
            break;
            
        default:
            break;
    }
}

void handle_uart_commands(void) {
    if (hwuart_string.complete) {
        if (strstr(hwuart_string.buffer, "reboot")) {
            reboot_requested = 1;
            reboot_delay_count = 0;
            system_state = STATE_POWER_OFF_SEQ_START;
        }
        hwuart_string.complete = 0;
        hwuart_string.index = 0;
    }
}

void handle_reboot_sequence(void) {
    if (reboot_requested) {
        if (reboot_delay_count < 120) {
            reboot_delay_count++;
        } else {
            system_state = STATE_POWER_ON_SEQ;
            reboot_requested = 0;
        }
    }
}

/* ============================================================================
   INTERRUPT SERVICE ROUTINES
   ============================================================================ */

#pragma vector=TIMER0_A0_VECTOR
__interrupt void Timer0_A0_ISR(void) {
    timer_ticks++;
    
    swuart_tx_process();
    
    if (timer_ticks % 4 == 0) {
        swuart_rx_process();
    }
    
    if (switch_debounce_count > 0) {
        switch_debounce_count--;
    }
    
    if (timer_ticks % 4 == 0) {
        switch_state_t current_switch = (SWITCH_PORT & SWITCH_PIN) ? SWITCH_IDLE : SWITCH_PRESSED;
        
        if (current_switch != last_switch_state) {
            switch_debounce_count = 2;
            last_switch_state = current_switch;
        } else if (switch_debounce_count == 0 && current_switch == SWITCH_PRESSED) {
            switch_press_count++;
            switch_press_timer = 0;
        }
    }
    
    if (switch_press_count > 0) {
        switch_press_timer++;
        
        if (switch_press_timer > 20 && switch_press_timer < 40) {
            if (switch_press_count == 1) {
                switch_state = SWITCH_SHORT_PRESS;
                switch_press_count = 0;
            }
        } else if (switch_press_timer >= 40) {
            if (switch_press_count == 1) {
                switch_state = SWITCH_LONG_PRESS;
            } else {
                switch_state = SWITCH_MULTI_PRESS;
            }
            switch_press_count = 0;
            switch_press_timer = 0;
        }
    }
    
    if (system_state == STATE_POWER_ON_SEQ) {
        power_on_sequence();
    }
    
    if (system_state >= STATE_POWER_OFF_SEQ_START && 
        system_state <= STATE_POWER_OFF_SHUTDOWN) {
        power_off_sequence_process();
    }
    
    handle_battery_low();
    handle_charge_status_change();
    handle_switch_input();
    handle_uart_commands();
    handle_reboot_sequence();
}

#pragma vector=PORT1_VECTOR
__interrupt void Port1_ISR(void) {
    if (P1IFG & SWITCH_PIN) {
        P1IFG &= ~SWITCH_PIN;
        switch_press_count++;
    }
    
    P1IFG = 0;
}

#pragma vector=USCIAB0RX_VECTOR
__interrupt void USCI_A0_RX_ISR(void) {
    uint8_t c = UCA0RXBUF;
    
    if (c == '\n' || c == '\r') {
        hwuart_string.buffer[hwuart_string.index] = '\0';
        hwuart_string.complete = 1;
        hwuart_string.index = 0;
    } else {
        if (hwuart_string.index < STRING_BUF_SIZE - 1) {
            hwuart_string.buffer[hwuart_string.index++] = c;
        }
    }
}

#pragma vector=USCIAB0TX_VECTOR
__interrupt void USCI_A0_TX_ISR(void) {
    hwuart_send_fifo();
}

/* ============================================================================
   GPIO INITIALIZATION
   ============================================================================ */

void gpio_init(void) {
    P1DIR = 0xFF;
    P1OUT = 0xFF;
    P2DIR = 0xFF;
    P2OUT = 0xFF;
    P3DIR = 0xFF;
    P3OUT = 0x00;
    
    P1DIR |= RED_LED_PIN;
    P1OUT |= RED_LED_PIN;
    
    P2DIR |= GREEN_LED_PIN;
    P2OUT |= GREEN_LED_PIN;
    
    P1DIR &= ~SWITCH_PIN;
    P1OUT |= SWITCH_PIN;
    P1IE |= SWITCH_PIN;
    P1IES |= SWITCH_PIN;
    P1IFG &= ~SWITCH_PIN;
    
    P3DIR |= PI_OFF_PIN | PI_PWR_EN_PIN | RADIO_PWR_EN_PIN | PWR_1V8_EN_PIN;
    P3DIR &= ~PI_READY_OFF_PIN;
    P3OUT &= ~(PI_OFF_PIN | PI_PWR_EN_PIN | RADIO_PWR_EN_PIN | PWR_1V8_EN_PIN);
}

/* ============================================================================
   TIMER INITIALIZATION
   ============================================================================ */

void timer_init(void) {
    TA0CCR0 = TIMER_TICKS;
    TA0CTL = TASSEL_2 | ID_3 | MC_1;
    TA0CCTL0 = CCIE;
}

/* ============================================================================
   CLOCK INITIALIZATION
   ============================================================================ */

void clock_init(void) {
    BCSCTL1 = CALBC1_16MHZ;
    DCOCTL = CALDCO_16MHZ;
    BCSCTL2 = 0;
}

/* ============================================================================
   MAIN FUNCTION
   ============================================================================ */

void main(void) {
    WDTCTL = WDTPW | WDTHOLD;
    
    clock_init();
    gpio_init();
    timer_init();
    hwuart_init();
    swuart_init();
    i2c_init();
    eeprom_circular_init();
    
    P1OUT &= ~RED_LED_PIN;
    P1OUT &= ~GREEN_LED_PIN;
    
    __bis_SR_register(LPM3_bits + GIE);
    
    while (1) {
        P1OUT |= RED_LED_PIN;
    }
}

/* ============================================================================
   END OF FILE
   ============================================================================ */

