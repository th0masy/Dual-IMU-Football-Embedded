// Adafruit Bluefruit library for BLE
#include <bluefruit.h>

// Configure advertising intervals (0.625 ms)
const int FASTMODE = 32;  // Fast mode = 20 ms
const int SLOWMODE = 244; // Slow mode = 152.5 ms
// Configure timeout for fast mode (s)
const int TIMEOUT = 30;
// Configure baud rate (bits/s)
const int BAUD = 115200;
// Configure TX power (dBm)
const int POWER = 4;
// Declare BLE UART Service object
BLEUart bleuart;

// Set up advertising
void startAdv() {
  // Set up advertising packet
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  // Include bleuart 128-bit UUID
  Bluefruit.Advertising.addService(bleuart);
  // Set device name
  Bluefruit.ScanResponse.addName();
  // Enable automatic advertising if disconnected
  Bluefruit.Advertising.restartOnDisconnect(true);
  // Set advertising intervals
  Bluefruit.Advertising.setInterval(FASTMODE, SLOWMODE);
  // Set timeout for fast mode
  Bluefruit.Advertising.setFastTimeout(TIMEOUT);
  // Ensure unlimited advertising time until connection
  Bluefruit.Advertising.start(0);
}

// Callback invoked when central device connects
void connectCallback(uint16_t connHandle) {
  // Get reference to current connection
  BLEConnection* connection = Bluefruit.Connection(connHandle);
  // Initialise array for central device name
  char centralName[32] = {0};
  // Get central device name
  connection -> getPeerName(centralName, sizeof(centralName));
  // Confirm connection
  Serial.print("Connected to ");
  Serial.println(centralName);
}

// Callback invoked when a connection is dropped
void disconnectCallback(uint16_t connHandle, uint8_t reason) {
  // Ignore unusued connHandle parameter
  (void)connHandle;
  // Confirm disconnection alongside hexadecimal reason
  Serial.print("Disconnected, reason = 0x");
  Serial.println(reason, HEX);
}

void setup() {
  // Initialise serial communication and baud rate (bits/s)
  Serial.begin(BAUD);
  // Configure BLE connection resources for maximum bandwidth
  // BANDWIDTH_MAX is a predefined library constant in bluefruit.h
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  // Initialise BLE
  Bluefruit.begin();
  // Set Tx power
  Bluefruit.setTxPower(POWER);
  // Name MCU - change as necessary before uploading to IMUs A and B
  Bluefruit.setName("Football_IMU_B");
  // Set up callback invocations
  Bluefruit.Periph.setConnectCallback(connectCallback);
  Bluefruit.Periph.setDisconnectCallback(disconnectCallback);
  // Initialise BLE UART Service
  bleuart.begin();
  // Start advertising
  startAdv();
  // DEBUGGING SERIAL MESSAGE
  Serial.println("Use the LightBlue app on your iPhone to connect in UART mode");
  Serial.println("Once connected, enter character(s) you wish to send");
}

void loop() {
  // Serial -> BLE UART
  while (Serial.available()) {
    // Wait enough for input (ms)
    delay(2);
    // Declare buffer for incoming serial data
    uint8_t buffer[64];
    // Read serial data into buffer then return number of bytes read
    int count = Serial.readBytes(buffer, sizeof(buffer));
    // Transmit buffered data using notifications
    bleuart.write(buffer, count);
  }
  // DEBUGGING BLE UART -> Serial
  while (bleuart.available()) {
    // Read byte
    uint8_t character = (uint8_t)bleuart.read();
    // Output received byte
    Serial.write(character);
  }
}
