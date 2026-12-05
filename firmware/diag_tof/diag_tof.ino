// Drone-side check of the positioning module: does the flow sensor still
// answer while the ToF is ranging? Without a multimeter.
//
// Flashed in place of the LiteWing firmware after a full, verified backup of
// the drone's flash, which is written back afterwards.
//
// Alone, the flow sensor (PMW3901) answers its product id 60/60. The
// firmware's boot logs pair up instead: 22/11, ToF fails and flow starts;
// 05/12, ToF starts and flow fails, at every boot. The ToF fires its laser
// in pulses from the module's 3.3 V rail, which also feeds the flow
// sensor's 1.8 V regulator. This reads the flow sensor's id with the ToF
// idle, then ranging continuously, then idle again.
//
// SPI: CS IO42, MOSI IO35, CLK IO36, MISO IO37 (module J4 1-4).
// I2C1: SDA IO40, SCL IO41 (module J3 6, 5). Board: generic ESP32S3 Dev
// Module, Pololu VL53L1X library. Serial goes out through the CH340K.

#include <SPI.h>
#include <VL53L1X.h>
#include <Wire.h>

const int MOTEURS[] = {5, 6, 3, 4};   // WROOM pins 5, 6, 15, 4
const int CS = 42, MOSI_ = 35, CLK = 36, MISO_ = 37, SDA1 = 40, SCL1 = 41;
VL53L1X tof;
String rapport;

void note(const char *fmt, ...) {
  char b[200];
  va_list a;
  va_start(a, fmt);
  vsnprintf(b, sizeof b, fmt, a);
  va_end(a);
  rapport += b;
  rapport += '\n';
}

uint8_t lire(uint8_t reg) {
  digitalWrite(CS, LOW);
  delayMicroseconds(50);
  SPI.transfer(reg & 0x7F);
  delayMicroseconds(160);
  uint8_t v = SPI.transfer(0);
  delayMicroseconds(1);
  digitalWrite(CS, HIGH);
  delayMicroseconds(200);
  return v;
}

// Power-up reset as the driver does it, then 50 id reads.
int flux(const char *quand) {
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE3));
  digitalWrite(CS, LOW);
  delayMicroseconds(50);
  SPI.transfer(0x3A | 0x80);
  SPI.transfer(0x5A);
  digitalWrite(CS, HIGH);
  delay(5);
  int ok = 0;
  uint8_t id = 0;
  for (int i = 0; i < 50; i++) {
    id = lire(0x00);
    ok += (id == 0x49 && lire(0x5F) == 0xB6);
    delay(2);
  }
  SPI.endTransaction();
  note("%-34s : capteur de mouvement %2d/50 identifiants corrects (dernier 0x%02X)", quand, ok, id);
  return ok;
}

void setup() {
  for (int p : MOTEURS) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }
  pinMode(CS, OUTPUT);
  digitalWrite(CS, HIGH);
  Serial.begin(115200);
  delay(300);
  SPI.begin(CLK, MISO_, MOSI_, -1);

  flux("A. capteur de hauteur au repos");

  Wire1.begin(SDA1, SCL1, 100000);
  tof.setBus(&Wire1);
  tof.setTimeout(500);
  if (!tof.init()) {
    note("B. capteur de hauteur : initialisation ECHOUEE, test B impossible");
  } else {
    tof.setDistanceMode(VL53L1X::Short);
    tof.setMeasurementTimingBudget(20000);
    tof.startContinuous(20);
    delay(200);
    flux("B. capteur de hauteur EN MESURE");
    int n = 0;
    long somme = 0;
    for (int i = 0; i < 20; i++) {
      int mm = tof.read();
      if (!tof.timeoutOccurred()) { n++; somme += mm; }
    }
    note("   (pendant ce temps : %d mesures de hauteur, %ld mm en moyenne)", n, n ? somme / n : 0L);
    tof.stopContinuous();
  }
  delay(200);
  flux("C. capteur de hauteur arrete");
}

void loop() {
  Serial.println("\n=== HAUTEUR ET MOUVEMENT ENSEMBLE ===");
  Serial.print(rapport);
  Serial.println("=== FIN ===");
  delay(5000);
}
