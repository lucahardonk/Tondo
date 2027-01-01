// Tondo charger monitor firmware.
//
// Samples A0 (charging current, ACS712 20A), A1 (battery voltage) and
// A2 (charger voltage) every 10 ms, keeps a 30-sample moving average per
// channel and prints a frame every 50 ms (20 Hz):
//
//   $CHG,<seq>,<a0>,<a1>,<a2>*<XX>\n
//
// a0..a2 are the moving averages with 2 decimals; XX is the XOR of all
// bytes between '$' and '*', printed as two uppercase hex digits.
//
// Reply to a '?' byte with the plain ID line (no checksum):
//   $ID,tondo_charger_monitor,1.0.0\n

const uint8_t FSIZE = 30;
const uint32_t SAMPLE_MS = 10;
const uint32_t OUTPUT_MS = 50;

int16_t bufA0[FSIZE];
int16_t bufA1[FSIZE];
int16_t bufA2[FSIZE];
uint8_t idxA0 = 0;
uint8_t idxA1 = 0;
uint8_t idxA2 = 0;
uint32_t lastSample = 0;
uint32_t lastOutput = 0;
uint16_t seq = 0;

void setup() {
  Serial.begin(115200);

  // Prefill the buffers with the first readings so the averages are valid
  // from the very first frame (no false zeros).
  for (int i = 0; i < FSIZE; i++) {
    bufA0[i] = analogRead(A0);
    bufA1[i] = analogRead(A1);
    bufA2[i] = analogRead(A2);
  }

  lastSample = millis();
  lastOutput = millis();

  Serial.println(F("$ID,tondo_charger_monitor,1.0.0"));
}

void loop() {
  // Handle ID queries first so they do not wait for the 50 ms tick.
  if (Serial.available()) {
    char c = Serial.read();
    if (c == '?') {
      Serial.println(F("$ID,tondo_charger_monitor,1.0.0"));
    }
  }

  uint32_t now = millis();

  if (now - lastSample >= SAMPLE_MS) {
    lastSample = now;
    bufA0[idxA0] = analogRead(A0);
    bufA1[idxA1] = analogRead(A1);
    bufA2[idxA2] = analogRead(A2);
    idxA0 = (idxA0 + 1) % FSIZE;
    idxA1 = (idxA1 + 1) % FSIZE;
    idxA2 = (idxA2 + 1) % FSIZE;
  }

  if (now - lastOutput >= OUTPUT_MS) {
    lastOutput = now;
    transmitFrame();
  }
}

// Returns the moving average in hundredths of an ADC count, rounded.
unsigned long avgHundredths(const int16_t* buf) {
  long sum = 0;
  for (int i = 0; i < FSIZE; i++) {
    sum += buf[i];
  }
  return (unsigned long)((sum * 100 + FSIZE / 2) / FSIZE);
}

void printHex2(uint8_t v) {
  static const char hex[] = "0123456789ABCDEF";
  Serial.write(hex[v >> 4]);
  Serial.write(hex[v & 0x0F]);
}

void transmitFrame() {
  char frame[48];
  unsigned long h0 = avgHundredths(bufA0);
  unsigned long h1 = avgHundredths(bufA1);
  unsigned long h2 = avgHundredths(bufA2);

  int n = snprintf(frame, sizeof(frame), "$CHG,%u,%lu.%02lu,%lu.%02lu,%lu.%02lu",
                   seq, h0 / 100, h0 % 100, h1 / 100, h1 % 100, h2 / 100, h2 % 100);

  uint8_t cs = 0;
  for (int i = 1; i < n; i++) {  // skip the leading '$'
    cs ^= (uint8_t)frame[i];
  }

  Serial.print(frame);
  Serial.write(0x2A);  // '*'
  printHex2(cs);
  Serial.write(0x0A);  // '\n'

  seq++;
}
