#include <WiFi.h>
#include "ThingSpeak.h"
#include <DHT.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ====== WiFi ======
const char* ssid = "1";
const char* password = "99990000";

// ====== ThingSpeak ======
unsigned long myChannelNumber = 3012807;
const char* myWriteAPIKey = "MJBAAN31LRQ4ZVXD";

// ====== Pin Sensor ======
#define LDR_PIN   36      // ADC untuk LDR (0..4095)
#define SOIL_PIN  39      // ADC untuk Soil Moisture (0..4095)
#define DHT_PIN   26      // DHT11 data

// ====== Relay Pompa ======
#define RELAY_PIN 25             // Ganti sesuai wiring
const bool RELAY_ACTIVE_LOW = true;

// ====== DHT ======
#define DHTTYPE DHT11
DHT dht(DHT_PIN, DHTTYPE);

// ====== OLED ======
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ====== Scheduling Variables ======
unsigned long lastRunTime = 0;
const unsigned long INTERVAL_2_MIN = 120000 ; // 2 minutes in milliseconds
int readCounter = 0;
const int TARGET_READS = 15; // 15 cycles * 2 minutes = 30 minutes

// ====== Data Accumulators (for averaging) ======
float sum_suhu = 0;
float sum_udara = 0;
long sum_tanah = 0;
long sum_cahaya = 0;

WiFiClient client;

// ---------- Utilitas ----------
float clampf(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

// Triangular MF
float trimf(float x, float a, float b, float c) {
  if (a == b && b == c) {
    return (x == a) ? 1.0f : 0.0f;
  }
  float left = 0.0f, right = 0.0f;
  if (b != a) left  = (x - a) / (b - a);
  if (c != b) right = (c - x) / (c - b);
  float mu = fminf(fmaxf(fminf(left, right), 0.0f), 1.0f);
  return mu;
}

// Trapezoidal MF
float trapmf(float x, float a, float b, float c, float d) {
  if (x <= a || x >= d) return 0.0f;
  if (b > a && x > a && x < b) return clampf((x - a) / (b - a), 0, 1);
  if (x >= b && x <= c) return 1.0f;
  if (d > c && x > c && x < d) return clampf((d - x) / (d - c), 0, 1);
  return 0.0f;
}

// ---------- Membership sesuai .fis (menggunakan range asli) ----------
struct InMF {
  // Suhu: [14 38]
  static float dingin(float x) { return trapmf(x, 13, 14, 18, 22); }     // MF1
  static float normal(float x){ return trimf(x, 20, 25, 30); }           // MF2
  static float panas(float x)  { return trapmf(x, 28, 30, 38, 39); }     // MF3

  // Tanah: 0..100
  static float tanah_kering(float x){ return trapmf(x, -3  , 0, 15, 30); }
  static float tanah_normal(float x){ return trimf(x, 25, 45, 65); }
  static float tanah_basah(float x){ return trapmf(x, 60, 75, 100, 101); }

  // Cahaya: 0..1023
  static float cahaya_redup(float x){ return trapmf(x, -1, 0, 100, 300); }
  static float cahaya_sedang(float x){ return trimf(x, 200, 512, 800); }
  static float cahaya_terang(float x){ return trapmf(x, 700, 850, 1023, 1024); }

  // Udara (kelembapan udara): 0..100 (dalam %)
  static float udara_rendah(float x){ return trapmf(x, -1, 0, 35, 45); }
  static float udara_normal(float x){ return trimf(x, 40, 55, 70); }
  static float udara_tinggi(float x){ return trapmf(x, 65, 75, 100, 101); }

  // Output durasi (0..100)
  static float out_tidak(float y){ return trapmf(y, 0, 0, 0, 10); }
  static float out_cepat(float y){ return trimf(y, 5, 15, 35); }
  static float out_sedang(float y){ return trimf(y, 25, 45, 70); }
  static float out_lama(float y){ return trapmf(y, 60, 80, 100, 100); }
};

// ---------- Rule base (81 rules) ----------
// Format: {suhu, tanah, cahaya, udara, output}
// output: 1=tidak, 2=cepat, 3=sedang, 4=lama

struct Rule { int s,t,c,u,out; };
static const Rule rules81[81] = {
  {1,1,1,1,2},{1,1,1,2,2},{1,1,1,3,2},
  {1,1,2,1,2},{1,1,2,2,2},{1,1,2,3,2},
  {1,1,3,1,2},{1,1,3,2,2},{1,1,3,3,2},

  {2,1,1,1,2},{2,1,1,2,2},{2,1,1,3,2},
  {2,1,2,1,3},{2,1,2,2,2},{2,1,2,3,3},
  {2,1,3,1,4},{2,1,3,2,3},{2,1,3,3,4},

  {3,1,1,1,3},{3,1,1,2,3},{3,1,1,3,2},
  {3,1,2,1,4},{3,1,2,2,3},{3,1,2,3,3},
  {3,1,3,1,4},{3,1,3,2,4},{3,1,3,3,3},

  {1,2,1,1,1},{1,2,1,2,1},{1,2,1,3,1},
  {1,2,2,1,1},{1,2,2,2,2},{1,2,2,3,1},
  {1,2,3,1,2},{1,2,3,2,2},{1,2,3,3,1},

  {2,2,1,1,2},{2,2,1,2,2},{2,2,1,3,1},
  {2,2,2,1,2},{2,2,2,2,2},{2,2,2,3,1},
  {2,2,3,1,3},{2,2,3,2,3},{2,2,3,3,2},

  {3,2,1,1,3},{3,2,1,2,2},{3,2,1,3,2},
  {3,2,2,1,3},{3,2,2,2,3},{3,2,2,3,2},
  {3,2,3,1,4},{3,2,3,2,3},{3,2,3,3,2},

  {1,3,1,1,1},{1,3,1,2,1},{1,3,1,3,1},
  {1,3,2,1,1},{1,3,2,2,1},{1,3,2,3,1},
  {1,3,3,1,1},{1,3,3,2,1},{1,3,3,3,1},

  {2,3,1,1,1},{2,3,1,2,1},{2,3,1,3,1},
  {2,3,2,1,1},{2,3,2,2,1},{2,3,2,3,1},
  {2,3,3,1,1},{2,3,3,2,1},{2,3,3,3,1},

  {3,3,1,1,1},{3,3,1,2,1},{3,3,1,3,1},
  {3,3,2,1,1},{3,3,2,2,1},{3,3,2,3,1},
  {3,3,3,1,1},{3,3,3,2,1},{3,3,3,3,1}
};

// Cari output rule berdasarkan indeks (1..3 tiap input)
int getRuleOutput(int s, int t, int c, int u) {
  for (int i=0;i<81;i++) {
    if (rules81[i].s==s && rules81[i].t==t && rules81[i].c==c && rules81[i].u==u) {
      return rules81[i].out;
    }
  }
  return 1; // default: tidak siram
}

// ---------- Evaluasi FIS Mamdani (81 rule) ----------
float eval_fuzzy(float suhu, float cahaya_raw, float tanah_percent, float udara_percent) {
  // Himpunan input -> gunakan range asli seperti file .fis
  float mu_suhu[3] = {
    InMF::dingin(suhu),
    InMF::normal(suhu),
    InMF::panas(suhu)
  };
  float mu_tanah[3] = {
    InMF::tanah_kering(tanah_percent),
    InMF::tanah_normal(tanah_percent),
    InMF::tanah_basah(tanah_percent)
  };
  float mu_cahaya[3] = {
    InMF::cahaya_redup(cahaya_raw),
    InMF::cahaya_sedang(cahaya_raw),
    InMF::cahaya_terang(cahaya_raw)
  };
  float mu_udara[3] = {
    InMF::udara_rendah(udara_percent),
    InMF::udara_normal(udara_percent),
    InMF::udara_tinggi(udara_percent)
  };

  // Output MF helpers
  auto out_tidak = [&](float y){ return InMF::out_tidak(y); };
  auto out_cepat = [&](float y){ return InMF::out_cepat(y); };
  auto out_sedang = [&](float y){ return InMF::out_sedang(y); };
  auto out_lama = [&](float y){ return InMF::out_lama(y); };

  // Agregasi output via sampling (centroid)
  const int N = 201;           // sampel output 0..100
  const float yMin = 0.0f, yMax = 100.0f;
  static float mu_out[N];
  for (int i = 0; i < N; ++i) mu_out[i] = 0.0f;

  // Loop 81 rule: i=suhu(1..3), j=tanah(1..3), k=cahaya(1..3), l=udara(1..3)
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      for (int k = 0; k < 3; ++k) {
        for (int l = 0; l < 3; ++l) {
          float alpha = fminf(fminf(mu_suhu[i], mu_tanah[j]), fminf(mu_cahaya[k], mu_udara[l]));
          if (alpha <= 0.0f) continue;

          // Ambil konsekuen sesuai ruleBase
          int outIdx = getRuleOutput(i+1, j+1, k+1, l+1); // 1..4

          // Impikasi (min) + agregasi (max)
          for (int t = 0; t < N; ++t) {
            float y = yMin + (yMax - yMin) * t / (N - 1);
            float mu_c = 0.0f;
            if (outIdx == 1) mu_c = out_tidak(y);
            else if (outIdx == 2) mu_c = out_cepat(y);
            else if (outIdx == 3) mu_c = out_sedang(y);
            else if (outIdx == 4) mu_c = out_lama(y);

            float clipped = fminf(alpha, mu_c);
            if (clipped > mu_out[t]) mu_out[t] = clipped;
          }
        }
      }
    }
  }

  // Defuzzifikasi centroid
  float num = 0.0f, den = 0.0f;
  for (int t = 0; t < N; ++t) {
    float y = yMin + (yMax - yMin) * t / (N - 1);
    num += y * mu_out[t];
    den += mu_out[t];
  }
  if (den <= 1e-6f) return 0.0f;
  return num / den; // nilai 0..100
}

// ---------- Relay control ----------
void pumpOn() {
  digitalWrite(RELAY_PIN,   HIGH);
}
void pumpOff() {
  digitalWrite(RELAY_PIN,   LOW);
}
void setup() {
  Serial.begin(115200);

  pinMode(RELAY_PIN, OUTPUT);
  pumpOff();

  dht.begin();  

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("OLED tidak terdeteksi! Periksa kabel."));
    while (true) { delay(100); 
    }
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  WiFi.begin(ssid, password);
  Serial.print("Menghubungkan ke WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi Terhubung!");

  ThingSpeak.begin(client);
}

void loop() {
  if (millis() - lastRunTime >= INTERVAL_2_MIN) {
    lastRunTime = millis(); 
    readCounter++;

    float raw_s = dht.readTemperature();
    float raw_u = dht.readHumidity();
    int raw_t = analogRead(SOIL_PIN);
    int raw_c = analogRead(LDR_PIN);

    if (isnan(raw_s)) raw_s = 0;
    if (isnan(raw_u)) raw_u = 0;

    sum_suhu += raw_s;
    sum_udara += raw_u;
    sum_tanah += raw_t;
    sum_cahaya += raw_c;

    float display_suhu = raw_s;
    float display_udara = raw_u;
    int display_tanah = map(raw_t, 2620, 1040, 0, 100); 
    int display_cahaya = map(raw_c, 4095, 0,  0, 100); 
    
    float fuzzyOut = 0; 
    unsigned long pumpMs = 0;
    bool isActionTime = (readCounter >= TARGET_READS);
    
    if (isActionTime) {
      float avg_s = sum_suhu / TARGET_READS;
      float avg_u = sum_udara / TARGET_READS;
      float avg_t = (float)sum_tanah / TARGET_READS;
      float avg_c = (float)sum_cahaya / TARGET_READS;

      float suhuIn = clampf(avg_s, 10.0f, 50.0f);
      float udaraIn = clampf(avg_u, 10.0f, 100.0f);
      float tanahIn = clampf(map(avg_t, 2620, 1040, 0, 100),0,100); 
      float cahayaIn = clampf((float)map(avg_c, 4095, 0, 0, 1023),0, 1023);

      fuzzyOut = eval_fuzzy(suhuIn, cahayaIn, tanahIn, udaraIn);

      if (fuzzyOut < 10.0f) {
        pumpMs = 0;
      } else if (fuzzyOut < 45.0f) {
        pumpMs = 3000; // cepat (3s)
      } else if (fuzzyOut < 70.0f) {
        pumpMs = 5000; // sedang (5s)
      } else {
        pumpMs = 7000; // lama (7s)
      }

      // Show the AVERAGES used for decision
      display_suhu = avg_s;
      display_udara = avg_u;
      display_tanah = tanahIn;
      display_cahaya = map(avg_c, 4095, 0, 0, 100);
      
      Serial.println(">>> 30 MINUTE CYCLE: EXECUTING FUZZY LOGIC <<<");

    } else {
      Serial.print(">>> 2 MINUTE MONITORING (");
      Serial.print(readCounter);
      Serial.println("/15) <<<");
      // fuzzyOut remains 0
      // pumpMs remains 0
    }

    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(isActionTime ? "Action: PUMP CHECK" : "Monitor: IDLE");
    display.print("Cahaya : "); display.print(display_cahaya); display.println("%");
    display.print("Tanah  : "); display.print(display_tanah); display.println("%");
    display.print("Suhu   : "); display.print(display_suhu, 1); display.println("C");
    display.print("Udara   : "); display.print(display_udara, 1); display.println("%");
    display.print("Fuzzy  : "); display.print(fuzzyOut, 1); display.println("");
    display.print("Raw Tnh : "); display.print(raw_t); display.println("");
    display.print("Raw Chy : "); display.print(raw_c);
    display.display();

    ThingSpeak.setField(1, display_cahaya);
    ThingSpeak.setField(2, display_tanah);
    ThingSpeak.setField(3, display_suhu);
    ThingSpeak.setField(4, display_udara);
    ThingSpeak.setField(5, fuzzyOut);
    ThingSpeak.setField(6, (pumpMs > 0) ? 1 : 0);
    ThingSpeak.setField(7, (int)(pumpMs / 1000));

    int x = ThingSpeak.writeFields(myChannelNumber, myWriteAPIKey);
    if (x == 200) Serial.println("Data sent to ThingSpeak.");
    else Serial.println("ThingSpeak Error: " + String(x));

    if (isActionTime && pumpMs > 0) {
      Serial.print("Watering for "); Serial.print(pumpMs); Serial.println("ms");
      pumpOn();
      delay(pumpMs);
      pumpOff();
    }

    // Reset Counter
    if (isActionTime) {
      readCounter = 0;
      sum_suhu = 0;
      sum_udara = 0;
      sum_tanah = 0;
      sum_cahaya = 0;
    }
  }
}