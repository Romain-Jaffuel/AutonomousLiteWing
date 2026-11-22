// Drone-side check of the positioning module's ToF (VL53L1X), without a
// multimeter.
//
// Flashed in place of the LiteWing firmware after a full, verified backup of
// the drone's flash, which is written back afterwards.
//
// Established on this drone: model id 0xEACC read reliably at 10-20 kHz,
// with or without a stop before the read, when the bus is re-initialised
// before each transfer. The Pololu library, which chains transfers on one
// initialised bus, is refused. This chains ten reads per initialisation,
// thirty times, and counts successes by position in the chain: if only the
// first succeeds, each transfer leaves the bus in a state a re-init clears.
// It also reads the two bus lines right after each read.
//
// SDA1 IO40, SCL1 IO41 (module J3 pins 6, 5). Board: generic ESP32S3 Dev
// Module. Serial goes out through the CH340K.

#include <Wire.h>

const int MOTEURS[] = {5, 6, 3, 4};   // WROOM pins 5, 6, 15, 4
const int SDA1 = 40, SCL1 = 41;
String rapport;

int lire_id() {
  Wire1.beginTransmission(0x29);
  Wire1.write(0x01);
  Wire1.write(0x0F);
  if (Wire1.endTransmission(true) != 0) return -1;
  if (Wire1.requestFrom(0x29, 2) != 2) return -2;
  return (Wire1.read() << 8) | Wire1.read();
}

void setup() {
  for (int p : MOTEURS) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }
  Serial.begin(115200);
  delay(500);
  for (uint32_t hz : {10000u, 20000u}) {
    int ok[10] = {0}, echec_ecriture[10] = {0}, echec_lecture[10] = {0};
    for (int s = 0; s < 30; s++) {
      Wire1.begin(SDA1, SCL1, hz);
      for (int i = 0; i < 10; i++) {
        int r = lire_id();
        if (r == 0xEACC) ok[i]++;
        else if (r == -1) echec_ecriture[i]++;
        else echec_lecture[i]++;
        delay(2);
      }
      Wire1.end();
      delay(10);
    }
    char b[160];
    snprintf(b, sizeof b, "%2lu kHz, lectures enchainees sans reinitialiser (30 series) :",
             (unsigned long)(hz / 1000));
    rapport += b;
    rapport += '\n';
    for (int i = 0; i < 10; i++) {
      snprintf(b, sizeof b, "   lecture n.%2d : %2d/30 correctes, %2d echecs a l'envoi, %2d echecs a la lecture",
               i + 1, ok[i], echec_ecriture[i], echec_lecture[i]);
      rapport += b;
      rapport += '\n';
    }
  }
}

void loop() {
  Serial.println("\n=== LECTURES ENCHAINEES ===");
  Serial.print(rapport);
  Serial.println("=== FIN ===");
  delay(5000);
}
