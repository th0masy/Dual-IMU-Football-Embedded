// Arduino SPI library
#include <SPI.h>
// Library that enables Serial function to work
#include <Adafruit_TinyUSB.h>

// Configure baud rate (bits/s)
const int BAUD = 115200;
// Configure maximum SPI clock speed (Hz)
const int MAXIMUMSPEED = 1000000;
// Configure SPISettings object
SPISettings mySetting(MAXIMUMSPEED, MSBFIRST, SPI_MODE0);
// Define register addresses
const uint8_t WHO_AM_I   = 0x0F;
const uint8_t CTRL1_XL   = 0x10;
const uint8_t CTRL2_G    = 0x11;
const uint8_t CTRL3_C    = 0x12;
const uint8_t STATUS_REG = 0x1E;
const uint8_t OUTX_L_G   = 0x22;

// Multi-byte read protocol
void readRegister(uint8_t address, uint8_t* buffer, size_t size) {
  // Begin IMU communication using configured SPI port
  SPI.beginTransaction(mySetting);
  // Begin IMU transmission by setting CS pin LOW
  digitalWrite(D3, LOW);
  // Transmit register address with READ bit set (MSB = 1)
  SPI.transfer(address | 0x80);
  // If single-byte, transmit dummy byte to generate another 8 clock pulses to receive
  // register value for first element of buffer
  if (size == 1) {
    buffer[0] = SPI.transfer(0x00);
  // If multi-byte, each element of buffer receives the register values for the
  // required clock cycles
  } else {
    SPI.transfer(buffer, size);
  }
  // End IMU transmission by setting CS pin HIGH
  digitalWrite(D3, HIGH);
  // End IMU communication
  SPI.endTransaction();
}

// Write protocol
void writeRegister(uint8_t address, uint8_t val) {
  // Begin IMU communication using configured SPI port
  SPI.beginTransaction(mySetting);
  // Begin IMU transmission by setting CS pin LOW
  digitalWrite(D3, LOW);
  // Transmit register address with WRITE bit set (MSB = 0)
  SPI.transfer(address & 0x7F);
  // Transmit register value byte over next 8 clock pulses
  SPI.transfer(val);
  // End IMU transmission by setting CS pin HIGH
  digitalWrite(D3, HIGH);
  // End IMU communication
  SPI.endTransaction();
}

void setup() {
  // Declare empty single-byte buffer
  uint8_t buffer[1];
  // High Charging Current
  pinMode(22, OUTPUT);
  digitalWrite(22, LOW);
  // Configure CS pin and set HIGH so no initial IMU transmission (active low)
  pinMode(D3, OUTPUT);
  digitalWrite(D3, HIGH);
  // Initialise SPI bus and configure other SPI pins
  SPI.begin();
  // Initialise serial communication and baud rate (bits/s)
  Serial.begin(BAUD);
  while (!Serial) { delay(1000); } // DEBUGGING
  // Print a new line
  Serial.println("");
  // Verify WHO_AM_I is 0x6B
  readRegister(WHO_AM_I, buffer, 1);
  if (buffer[0] == 0x6B) {
    Serial.println(buffer[0], HEX);
  } else {
    Serial.print("Error - WHO_AM_I equals ");
    Serial.print(buffer[0], HEX);
    Serial.println(", not 0x6B");
  }
  // Configure and verify CTRL3_C
  writeRegister(CTRL3_C, 0x44);
  readRegister(CTRL3_C, buffer, 1);
  if (buffer[0] == 0x44) {
    Serial.println(buffer[0], HEX);
  } else {
    Serial.print("Error - CTRL3_C equals ");
    Serial.print(buffer[0], HEX);
    Serial.println(", not 0x44");
  }
  // Configure and verify CTRL1_XL
  writeRegister(CTRL1_XL, 0x54);
  readRegister(CTRL1_XL, buffer, 1);
  if (buffer[0] == 0x54) {
    Serial.println(buffer[0], HEX);  
  } else {
    Serial.print("Error - CTRL1_XL equals ");
    Serial.print(buffer[0], HEX);
    Serial.println(", not 0x54");
  }
  // Configure and verify CTRL2_G
  writeRegister(CTRL2_G, 0x5C);
  readRegister(CTRL2_G, buffer, 1);
  if (buffer[0] == 0x5C) {
    Serial.println(buffer[0], HEX);
  } else {
    Serial.print("Error - CTRL2_G equals ");
    Serial.print(buffer[0], HEX);
    Serial.println(", not 0x5C");
  }
}

void loop() {
  // Declare empty single-byte buffer
  uint8_t buffer[1];
  // Check for new available measurements
  readRegister(STATUS_REG, buffer, 1);
  // If there are (ie STATUS_REG = 0x03 (TDA = 0) or STATUS_REG = 0x07
  // (TDA = 1)), read IMU data
  if ((buffer[0] == 0x03) || (buffer[0] == 0x07)) {
    // Record timestamps
    uint32_t timestamp = micros();
    // Initialise multi-byte buffer for IMU data
    uint8_t data[12] = {0};
    // OUTX_L_G to OUTZ_H_A will be automatically read
    readRegister(OUTX_L_G, data, 12);
    // Combine lower and upper data into raw IMU measurements
    // w = angular velocity (gyro), a = acceleration (accelerometer)
    int16_t wx = (int16_t)(data[0]  | (data[1]  << 8));
    int16_t wy = (int16_t)(data[2]  | (data[3]  << 8));
    int16_t wz = (int16_t)(data[4]  | (data[5]  << 8));
    int16_t ax = (int16_t)(data[6]  | (data[7]  << 8));
    int16_t ay = (int16_t)(data[8]  | (data[9]  << 8));
    int16_t az = (int16_t)(data[10] | (data[11] << 8));
    // Print raw IMU measurements in CSV format processor expects
    Serial.print(timestamp);
    Serial.print(",");
    Serial.print(ax);
    Serial.print(",");
    Serial.print(ay);
    Serial.print(",");
    Serial.print(az);
    Serial.print(",");
    Serial.print(wx);
    Serial.print(",");
    Serial.print(wy);
    Serial.print(",");
    Serial.println(wz);
  } 
}
