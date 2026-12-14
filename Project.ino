
#include <Wire.h>
#include <RTClib.h>

RTC_DS3231 rtc;

// SYSTEM STATES
enum SystemState { OFF, IDLE, ACTIVE, ERROR };
SystemState currentState = IDLE;  // Allows OFF initialization to execute

// SETTINGS
const int POSTURE_THRESHOLD = 2;
const int SAFE_THRESHOLD = 1;

volatile bool onRequested = false;

int baseline = 0;
int flexValue = 0;

unsigned long lastDisplay = 0;
unsigned long lastButtonCheck = 0;

bool previousOff = false;
bool previousReset = false;

// =================================
// DIRECT UART: 9600 BAUD
// =================================

void uartInit() {
  UBRR0H = 0;
  UBRR0L = 103;
  UCSR0A = 0;
  UCSR0B = (1 << RXEN0) | (1 << TXEN0);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

void uartChar(char c) {
  while (!(UCSR0A & (1 << UDRE0)));
  UDR0 = c;
}

void uartPrint(const char *s) {
  while (*s) uartChar(*s++);
}

void uartNumber(int n) {
  char buffer[12];
  itoa(n, buffer, 10);
  uartPrint(buffer);
}

char uartRead() {
  if (UCSR0A & (1 << RXC0))
    return UDR0;
  return 0;
}

// =================================
// RTC LOGGING
// =================================

void logEvent(const char *message) {
  DateTime now = rtc.now();

  char timestamp[12];

  sprintf(timestamp, "%02d:%02d:%02d",
          now.hour(), now.minute(), now.second());

  uartPrint(timestamp);
  uartPrint(" - ");
  uartPrint(message);
  uartPrint("\r\n");
}

void logSensorReading() {
  DateTime now = rtc.now();

  char timestamp[12];

  sprintf(timestamp, "%02d:%02d:%02d",
          now.hour(), now.minute(), now.second());

  uartPrint(timestamp);
  uartPrint(" - Sensor reading: ");
  uartNumber(flexValue);
  uartPrint("\r\n");
}

// =================================
// FLEX SENSOR: ADC0 / A0
// =================================

void adcInit() {
  ADMUX = (1 << REFS0);

  ADCSRA = (1 << ADEN) |
           (1 << ADPS2) |
           (1 << ADPS1) |
           (1 << ADPS0);
}

int readFlex() {
  ADMUX = (1 << REFS0);
  ADCSRA |= (1 << ADSC);

  while (ADCSRA & (1 << ADSC));

  return ADC;
}

// =================================
// LCD: DIRECT PORTA CONTROL
// D22=PA0 RS
// D23=PA1 ENABLE
// D24-D27=PA2-PA5 DATA
// =================================

void lcdShortWait() {
  for (volatile unsigned int i = 0; i < 500; i++) {
    asm volatile("nop");
  }
}

void lcdLongWait() {
  for (volatile unsigned long i = 0; i < 40000; i++) {
    asm volatile("nop");
  }
}

void lcdInitialWait() {
  for (volatile unsigned long i = 0; i < 200000; i++) {
    asm volatile("nop");
  }
}

void lcdPulse() {
  PORTA |= (1 << PA1);
  lcdShortWait();

  PORTA &= ~(1 << PA1);
  lcdShortWait();
}

void lcdWrite4(byte value, bool data) {
  PORTA = (PORTA & 0xC0) |
          ((value & 0x0F) << 2) |
          (data ? (1 << PA0) : 0);

  lcdShortWait();
  lcdPulse();
}

void lcdSend(byte value, bool data) {
  lcdWrite4(value >> 4, data);
  lcdWrite4(value & 0x0F, data);
}

void lcdCommand(byte command) {
  lcdSend(command, false);

  if (command == 0x01 || command == 0x02)
    lcdLongWait();
  else
    lcdShortWait();
}

void lcdData(byte value) {
  lcdSend(value, true);
}

void lcdClear() {
  lcdCommand(0x01);
}

void lcdPosition(byte row, byte column) {
  lcdCommand((row == 0 ? 0x80 : 0xC0) + column);
}

void lcdText(const char *s) {
  while (*s) lcdData(*s++);
}

void lcdNumber(int n) {
  char buffer[8];
  itoa(n, buffer, 10);
  lcdText(buffer);
}

void lcdInit() {
  DDRA |= 0x3F;
  PORTA &= ~0x3F;

  lcdInitialWait();

  lcdWrite4(0x03, false);
  lcdLongWait();

  lcdWrite4(0x03, false);
  lcdShortWait();

  lcdWrite4(0x03, false);
  lcdShortWait();

  lcdWrite4(0x02, false);
  lcdShortWait();

  lcdCommand(0x28);
  lcdCommand(0x0C);
  lcdCommand(0x06);
  lcdClear();
}

// =================================
// LCD DISPLAY FUNCTIONS
// =================================

void displaySensorValue() {
  lcdPosition(1, 0);
  lcdText("Flex: ");
  lcdNumber(flexValue);
  lcdText("      ");
}

void displayCurrentState() {
  lcdClear();

  if (currentState == ACTIVE) {
    lcdText("POSTURE CHANGE");
  }
  else if (currentState == IDLE) {
    lcdText("System IDLE");
  }
  else if (currentState == OFF) {
    lcdText("System OFF");
    return;
  }
  else if (currentState == ERROR) {
    lcdText("ERROR: Sensor");
    lcdPosition(1, 0);
    lcdText("Fault");
    return;
  }

  displaySensorValue();
}

// =================================
// DIRECT REGISTER HARDWARE SETUP
// =================================

void hardwareInit() {

  // Red OFF LED: D4 = PG5
  DDRG |= (1 << PG5);

  // Green IDLE LED: D5 = PE3
  DDRE |= (1 << PE3);

  // Blue ACTIVE and yellow ERROR LEDs
  // D6 = PH3, D7 = PH4
  DDRH |= (1 << PH3) | (1 << PH4);

  // ON button: D2 = PE4
  DDRE &= ~(1 << PE4);
  PORTE |= (1 << PE4);

  // OFF and RESET buttons
  // D8 = PH5, D9 = PH6
  DDRH &= ~((1 << PH5) | (1 << PH6));
  PORTH |= (1 << PH5) | (1 << PH6);

  // Buzzer: D10 = PB4
  DDRB |= (1 << PB4);
  PORTB &= ~(1 << PB4);
}

void allLEDsOff() {
  PORTG &= ~(1 << PG5);
  PORTE &= ~(1 << PE3);
  PORTH &= ~((1 << PH3) | (1 << PH4));
}

void buzzerOn() {
  PORTB |= (1 << PB4);
}

void buzzerOff() {
  PORTB &= ~(1 << PB4);
}

// =================================
// INTERRUPT
// =================================

void onInterrupt() {
  onRequested = true;
}

// =================================
// STATE MACHINE
// =================================

void changeState(SystemState nextState) {

  if (currentState == nextState) return;

  // Log buzzer turning OFF when leaving ACTIVE
  if (currentState == ACTIVE) {
    logEvent("Buzzer OFF");
  }

  currentState = nextState;

  allLEDsOff();
  buzzerOff();

  switch (currentState) {

    case OFF:
      PORTG |= (1 << PG5);
      displayCurrentState();
      logEvent("OFF state entered");
      break;

    case IDLE:
      baseline = readFlex();
      flexValue = baseline;

      PORTE |= (1 << PE3);

      displayCurrentState();
      logEvent("IDLE state entered");
      break;

    case ACTIVE:
      PORTH |= (1 << PH3);
      buzzerOn();

      displayCurrentState();

      logEvent("ACTIVE state entered");
      logEvent("Buzzer ON");
      break;

    case ERROR:
      PORTH |= (1 << PH4);
      buzzerOff();

      displayCurrentState();

      logEvent("ERROR: Sensor Fault");
      logEvent("Buzzer OFF");
      break;
  }

  lastDisplay = millis();
}

// =================================
// SETUP
// =================================

void setup() {

  hardwareInit();
  adcInit();
  uartInit();

  Wire.begin();

  lcdInit();

  if (!rtc.begin()) {
    lcdClear();
    lcdText("RTC NOT FOUND");
    while (1);
  }

  if (rtc.lostPower()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }

  attachInterrupt(
    digitalPinToInterrupt(2),
    onInterrupt,
    FALLING
  );

  uartPrint("Posture Monitoring System Started\r\n");

  // Initialize the OFF state
  changeState(OFF);
}

// =================================
// MAIN LOOP
// =================================

void loop() {

  // Manual ERROR demonstration
  char command = uartRead();

  if (command == 'E' || command == 'e') {
    changeState(ERROR);
  }

  // ON interrupt
  bool start;

  noInterrupts();
  start = onRequested;
  onRequested = false;
  interrupts();

  if (start && currentState == OFF) {
    changeState(IDLE);
  }

  // OFF and RESET buttons
  if (millis() - lastButtonCheck >= 30) {

    lastButtonCheck = millis();

    bool offPressed = !(PINH & (1 << PH5));
    bool resetPressed = !(PINH & (1 << PH6));

    if (offPressed && !previousOff) {
      changeState(OFF);
    }

    if (resetPressed && !previousReset) {
      changeState(IDLE);
    }

    previousOff = offPressed;
    previousReset = resetPressed;
  }

  // Stop monitoring in OFF and ERROR
  if (currentState == OFF || currentState == ERROR) {
    return;
  }

  // Read flex sensor
  flexValue = readFlex();

  // ADC extreme fault detection
  if (flexValue <= 2 || flexValue >= 1021) {
    changeState(ERROR);
    return;
  }

  int difference = abs(flexValue - baseline);

  if (currentState == IDLE &&
      difference >= POSTURE_THRESHOLD) {

    changeState(ACTIVE);
  }

  else if (currentState == ACTIVE &&
           difference <= SAFE_THRESHOLD) {

    changeState(IDLE);
  }

  // Update LCD and log sensor data every minute
  if (millis() - lastDisplay >= 60000) {

    lastDisplay = millis();

    displayCurrentState();
    logSensorReading();
  }
}
