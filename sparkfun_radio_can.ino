#ifndef __IMXRT1062__
  #error "Teensy 4.x only"
#endif

#include <Wire.h>
#include <SparkFun_u-blox_GNSS_v3.h>
#include <ACAN_T4.h>

SFE_UBLOX_GNSS myGNSS;

// Pack a big-endian int32 into a CAN data buffer at offset
static void packInt32BE(uint8_t *buf, int offset, int32_t value) {
  buf[offset + 0] = (value >> 24) & 0xFF;
  buf[offset + 1] = (value >> 16) & 0xFF;
  buf[offset + 2] = (value >>  8) & 0xFF;
  buf[offset + 3] = (value >>  0) & 0xFF;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  // --- GPS ---
  Wire.begin();
  while (myGNSS.begin() == false) {
    Serial.println("u-blox GNSS not detected, retrying...");
    delay(1000);
  }
  myGNSS.setI2COutput(COM_TYPE_UBX);
  Serial.println("GNSS OK");

  // --- CAN2 @ 500 kbit/s (match your inverter/BMS bus speed) ---
  ACAN_T4_Settings settings(500 * 1000);
  uint32_t err = ACAN_T4::can2.begin(settings);
  if (err == 0) {
    Serial.println("CAN2 OK");
  } else {
    Serial.print("CAN2 error: 0x");
    Serial.println(err, HEX);
  }
}

void loop() {
  if (myGNSS.getPVT()) {
    int32_t lat = myGNSS.getLatitude();   // degrees * 1e-7
    int32_t lon = myGNSS.getLongitude();  // degrees * 1e-7
    int32_t alt = myGNSS.getAltitudeMSL(); // mm

    // Frame 1: lat + lon
    CANMessage msg1;
    msg1.id  = 0x700;
    msg1.len = 8;
    packInt32BE(msg1.data, 0, lat);
    packInt32BE(msg1.data, 4, lon);
    ACAN_T4::can2.tryToSend(msg1);

    // Frame 2: altitude + padding
    CANMessage msg2;
    msg2.id  = 0x701;
    msg2.len = 8;
    packInt32BE(msg2.data, 0, alt);
    msg2.data[4] = 0xFF;
    msg2.data[5] = 0xFF;
    msg2.data[6] = 0xFF;
    msg2.data[7] = 0xFF;
    ACAN_T4::can2.tryToSend(msg2);

    Serial.print("Lat: "); Serial.print(lat);
    Serial.print(" Lon: "); Serial.print(lon);
    Serial.print(" Alt(mm): "); Serial.println(alt);
  }
}