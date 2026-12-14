// CPE 301: Embedded Systems Design - Final Project Part 3 
// Ivan Rios Arellano

// PIN MAPPING 

// 4x4 Keypad (Pins 1-8 from left to right):
//   Pin 1 (Row 1: 1, 2, 3, A) -> Digital Pin 22 (PA0)
//   Pin 2 (Row 2: 4, 5, 6, B) -> Digital Pin 23 (PA1)
//   Pin 3 (Row 3: 7, 8, 9, C) -> Digital Pin 24 (PA2)
//   Pin 4 (Row 4: *, 0, #, D) -> Digital Pin 25 (PA3)
//   Pin 5 (Col 1: 1, 4, 7, *) -> Digital Pin 2  (PE4 / INT4 - START Interrupt)
//   Pin 6 (Col 2: 2, 5, 8, 0) -> Digital Pin 26 (PA4)
//   Pin 7 (Col 3: 3, 6, 9, #) -> Digital Pin 27 (PA5)
//   Pin 8 (Col 4: A, B, C, D) -> Digital Pin 28 (PA6)
//
// Keypad Control Keys:
//   '1' = START (Wakes system from OFF via hardware interrupt on Pin 2)
//   '2' = OFF   (Turns system OFF from any active state)
//   '3' = RESET (Clears ERROR or ACTIVE back to IDLE)
//   'A' = Threshold UP (+5)
//   'B' = Threshold DOWN (-5)
//
// State LEDs (PORTC):
//   Pin 37 (PC0) = OFF LED
//   Pin 36 (PC1) = IDLE LED
//   Pin 35 (PC2) = ACTIVE LED
//   Pin 34 (PC3) = ERROR LED
//
// Analog Microphone: Pin A0 (ADC0)
// Servo Signal:      Digital Pin 11 (PB5 / OC1A)
// RTC Module:        Pin 20 (SDA), Pin 21 (SCL)
// 16x2 LCD (PORTL):  Pin 49=RS, 48=E, 47=D4, 46=D5, 45=D6, 44=D7

#define LED_OFF_MASK    (1 << PC0)
#define LED_IDLE_MASK   (1 << PC1)
#define LED_ACTIVE_MASK (1 << PC2)
#define LED_ERROR_MASK  (1 << PC3)

#define LCD_RS (1 << PL0)
#define LCD_E  (1 << PL1)

enum SystemState { STATE_OFF, STATE_IDLE, STATE_ACTIVE, STATE_ERROR };
volatile SystemState currentState = STATE_OFF;
SystemState previousState = STATE_ERROR;
volatile bool startFlag = false;

uint16_t currentNoise = 0;
uint16_t noiseThreshold = 600; // Adjust starting threshold here if needed
uint16_t lastNoise = 0;
uint16_t stuckCount = 0;

unsigned long prevMinuteMillis = 0;
unsigned long prevDebounceMillis = 0;
unsigned long lastLoudMillis = 0;
const unsigned long SERVO_HOLD_TIME = 800UL; // Holds servo extended for 3 seconds (3000 ms)


// UART SERIAL (Replaces Serial library)

void U0init(unsigned long baud) {
  UBRR0 = (16000000UL / 16 / baud) - 1;
  UCSR0B = (1 << RXEN0) | (1 << TXEN0);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

void U0putchar(char c) {
  while (!(UCSR0A & (1 << UDRE0)));
  UDR0 = c;
}

void U0print(const char* s) {
  while (*s) U0putchar(*s++);
}

void U0printNum(uint16_t n) {
  char buf[8];
  itoa(n, buf, 10);
  U0print(buf);
}

void U0print2Digit(uint8_t n) {
  if (n < 10) U0putchar('0');
  U0printNum(n);
}


// ADC 

void adc_init() {
  ADMUX = (1 << REFS0);
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
}

uint16_t adc_read(uint8_t ch) {
  ADMUX = (ADMUX & 0xF8) | (ch & 0x07);
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC));
  return ADC;
}


// HARDWARE I2C / TWI FOR RTC 

void i2c_init() {
  TWSR = 0x00;
  TWBR = 72; // 100kHz I2C clock at 16MHz
}

void i2c_start() {
  TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
  while (!(TWCR & (1 << TWINT)));
}

void i2c_stop() {
  TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
}

void i2c_write(uint8_t data) {
  TWDR = data;
  TWCR = (1 << TWINT) | (1 << TWEN);
  while (!(TWCR & (1 << TWINT)));
}

uint8_t i2c_read(bool ack) {
  TWCR = (1 << TWINT) | (1 << TWEN) | (ack ? (1 << TWEA) : 0);
  while (!(TWCR & (1 << TWINT)));
  return TWDR;
}

uint8_t bcdToDec(uint8_t val) {
  return ((val / 16) * 10) + (val % 16);
}

void printTimestamp() {
  i2c_start();
  i2c_write(0x68 << 1);
  i2c_write(0x00);
  i2c_start();
  i2c_write((0x68 << 1) | 1);
  uint8_t sec  = bcdToDec(i2c_read(true) & 0x7F);
  uint8_t min  = bcdToDec(i2c_read(true));
  uint8_t hour = bcdToDec(i2c_read(false) & 0x3F);
  i2c_stop();

  U0putchar('[');
  U0print2Digit(hour); U0putchar(':');
  U0print2Digit(min);  U0putchar(':');
  U0print2Digit(sec);
  U0print("] ");
}

void logEvent(const char* msg) {
  printTimestamp();
  U0print(msg);
  U0print("\r\n");
}


// SERVO PWM ON PIN 11 / OC1A 

void servo_init() {
  DDRB |= (1 << PB5); // Pin 11 as output
  TCCR1A = (1 << COM1A1) | (1 << WGM11);
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
  ICR1 = 39999; // 20ms period (50Hz)
  OCR1A = 2000; // 0 degrees (Normal volume)
}

void servo_set_lowered(bool lowered) {
  OCR1A = lowered ? 4000 : 2000; // 4000 = 90 degrees (Lowered volume)
}

// 16x2 LCD ON PORTL

void lcd_pulse() {
  PORTL |= LCD_E;
  delayMicroseconds(2);
  PORTL &= ~LCD_E;
  delayMicroseconds(50);
}

void lcd_send4(uint8_t nibble, bool isData) {
  PORTL = (PORTL & 0xC0) | (isData ? LCD_RS : 0) | ((nibble & 0x0F) << 2);
  lcd_pulse();
}

void lcd_byte(uint8_t val, bool isData) {
  lcd_send4(val >> 4, isData);
  lcd_send4(val & 0x0F, isData);
}

void lcd_cmd(uint8_t cmd) {
  lcd_byte(cmd, false);
  if (cmd == 0x01 || cmd == 0x02) delayMicroseconds(2000);
}

void lcd_print(const char* s) {
  while (*s) lcd_byte(*s++, true);
}

void lcd_printNum(uint16_t n) {
  char buf[8];
  itoa(n, buf, 10);
  lcd_print(buf);
}

void lcd_init() {
  DDRL |= 0x3F;
  delayMicroseconds(20000);
  lcd_send4(0x03, false); delayMicroseconds(5000);
  lcd_send4(0x03, false); delayMicroseconds(200);
  lcd_send4(0x03, false);
  lcd_send4(0x02, false);
  lcd_cmd(0x28);
  lcd_cmd(0x0C);
  lcd_cmd(0x06);
  lcd_cmd(0x01);
}

void updateDisplay() {
  lcd_cmd(0x01);
  lcd_cmd(0x80);

  if (currentState == STATE_OFF) {
    lcd_print("System OFF");
    lcd_cmd(0xC0);
    lcd_print("Press 1 to START");
    return;
  }
  if (currentState == STATE_ERROR) {
    lcd_print("STATE: ERROR");
    lcd_cmd(0xC0);
    lcd_print("Press 3 to RESET");
    return;
  }

  lcd_print(currentState == STATE_IDLE ? "STATE: IDLE" : "STATE: ACTIVE");
  lcd_cmd(0xC0);
  lcd_print("N:"); lcd_printNum(currentNoise);
  lcd_print(" T:"); lcd_printNum(noiseThreshold);
}


// 4x4 KEYPAD MATRIX & START INTERRUPT (Pin 2 / INT4)

void keypad_init() {
  // Rows 1-4 (PA0-PA3 / Pins 22-25) as OUTPUTS, initially HIGH
  DDRA |= 0x0F;
  PORTA |= 0x0F;

  // Columns 2-4 (PA4-PA6 / Pins 26-28) as INPUTS with internal pull-ups
  DDRA &= ~0x70;
  PORTA |= 0x70;

  // Column 1 (PE4 / Pin 2) as INPUT with internal pull-up (for START interrupt)
  DDRE &= ~(1 << PE4);
  PORTE |= (1 << PE4);
}

// Arms Row 1 LOW while in OFF so pressing key '1' pulls Pin 2 LOW & triggers ISR
void armStartKey() {
  PORTA |= 0x0F;        // All rows HIGH
  PORTA &= ~(1 << PA0); // Drive Row 1 (Pin 22) LOW
}

// Scans active control keys ('2'=OFF, '3'=RESET, 'A'=UP, 'B'=DOWN)
char scanKeypad() {
  const char keymap[4][4] = {
    {'1', '2', '3', 'A'},
    {'4', '5', '6', 'B'},
    {'7', '8', '9', 'C'},
    {'*', '0', '#', 'D'}
  };

  char pressed = '\0';
  for (uint8_t r = 0; r < 4; r++) {
    PORTA |= 0x0F;         
    PORTA &= ~(1 << r);     
    delayMicroseconds(10);  

    // Check Col 1 (PE4 / Pin 2)
    if (!(PINE & (1 << PE4))) pressed = keymap[r][0];
    // Check Col 2 (PA4 / Pin 26)
    else if (!(PINA & (1 << PA4))) pressed = keymap[r][1];
    // Check Col 3 (PA5 / Pin 27)
    else if (!(PINA & (1 << PA5))) pressed = keymap[r][2];
    // Check Col 4 (PA6 / Pin 28)
    else if (!(PINA & (1 << PA6))) pressed = keymap[r][3];

    if (pressed != '\0') break;
  }

  PORTA |= 0x0F; // Restore all rows HIGH
  return pressed;
}

void startISR() {
  if (currentState == STATE_OFF) {
    startFlag = true;
  }
}


// LEDS, SETUP & MAIN LOOP

void led_init() {
  DDRC |= (LED_OFF_MASK | LED_IDLE_MASK | LED_ACTIVE_MASK | LED_ERROR_MASK);
}

void updateLEDs() {
  PORTC &= ~(LED_OFF_MASK | LED_IDLE_MASK | LED_ACTIVE_MASK | LED_ERROR_MASK);
  if (currentState == STATE_OFF)         PORTC |= LED_OFF_MASK;
  else if (currentState == STATE_IDLE)   PORTC |= LED_IDLE_MASK;
  else if (currentState == STATE_ACTIVE) PORTC |= LED_ACTIVE_MASK;
  else if (currentState == STATE_ERROR)  PORTC |= LED_ERROR_MASK;
}

void setup() {
  led_init();
  keypad_init();
  adc_init();
  U0init(9600);
  i2c_init();
  servo_init();
  lcd_init();

  armStartKey();
  attachInterrupt(digitalPinToInterrupt(2), startISR, FALLING);
  logEvent("Booted -> OFF State (Press 1 to START)");
}

void loop() {
  unsigned long now = millis();

  // 1. Handle Start Button ISR Flag (Key '1')
  if (startFlag) {
    startFlag = false;
    if (currentState == STATE_OFF) {
      currentState = STATE_IDLE;
      prevMinuteMillis = now;
      prevDebounceMillis = now;
      logEvent("Key '1' (START) -> IDLE");
    }
  }

  // 2. Scan Keypad When Not in OFF State
  if (currentState != STATE_OFF && (now - prevDebounceMillis > 250)) {
    char key = scanKeypad();
    if (key != '\0') {
      prevDebounceMillis = now;

      // Key '2' = OFF
      if (key == '2') {
        currentState = STATE_OFF;
        logEvent("Key '2' (OFF) -> OFF");
      }
      // Key '3' = RESET
      else if (key == '3' && (currentState == STATE_ERROR || currentState == STATE_ACTIVE)) {
        stuckCount = 0;
        currentState = STATE_IDLE;
        logEvent("Key '3' (RESET) -> IDLE");
      }
      // Key 'A' = Threshold UP (+5)
      else if (key == 'A' && (currentState == STATE_IDLE || currentState == STATE_ACTIVE)) {
        if (noiseThreshold <= 1018) noiseThreshold += 5;
        updateDisplay();
        logEvent("Key 'A' -> Threshold UP");
      }
      // Key 'B' = Threshold DOWN (-5)
      else if (key == 'B' && (currentState == STATE_IDLE || currentState == STATE_ACTIVE)) {
        if (noiseThreshold >= 5) noiseThreshold -= 5;
        updateDisplay();
        logEvent("Key 'B' -> Threshold DOWN");
      }
    }
  }

  // 3. State Entry Actions
  if (currentState != previousState) {
    updateLEDs();
    updateDisplay();
    servo_set_lowered(currentState == STATE_ACTIVE);

    if (currentState == STATE_OFF) {
      armStartKey(); // Re-arm Row 1 LOW so key '1' can wake system via Pin 2 ISR
    }
    else if (currentState == STATE_ACTIVE) {
      logEvent("Noise High -> ACTIVE (Servo Lowered)");
    }
    else if (currentState == STATE_ERROR) {
      logEvent("ERROR -> Sensor Fault");
    }
    previousState = currentState;
  }

  // 4. Active State Sensor Logic & 1-Minute Update
  if (currentState == STATE_IDLE || currentState == STATE_ACTIVE) {
    currentNoise = adc_read(0);

    // Fault check: disconnected (0 / 1023) or frozen reading
    if (currentNoise == 0 || currentNoise >= 1020 || currentNoise == lastNoise) stuckCount++;
    else stuckCount = 0;
    lastNoise = currentNoise;

    if (stuckCount >= 5000) {
      currentState = STATE_ERROR;
    } else if (currentNoise > noiseThreshold) {
      lastLoudMillis = now; // Reset hold timer whenever noise is loud
      if (currentState == STATE_IDLE) {
        currentState = STATE_ACTIVE;
      }
    } else if (currentState == STATE_ACTIVE && (now - lastLoudMillis >= SERVO_HOLD_TIME)) {
      currentState = STATE_IDLE;
      logEvent("Noise Normal -> IDLE");
    }

    if (now - prevMinuteMillis >= 60000UL) {
      prevMinuteMillis = now;
      updateDisplay();
      printTimestamp();
      U0print("1-Min Log | Noise: "); U0printNum(currentNoise);
      U0print(" | Thresh: "); U0printNum(noiseThreshold);
      U0print("\r\n");
    }
  }
}
