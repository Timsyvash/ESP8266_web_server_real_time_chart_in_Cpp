#include <Arduino.h>
#include <Ticker.h>

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <LittleFS.h>
#include <WiFiUdp.h>
#include <NTPClient.h>
#include <Wire.h>
#include <RtcDS3231.h>

#define WIFI_SSID "EpsilonNET"
#define WIFI_PWD "zaq123456"

#define TRIG_PIN D6
#define ECHO_PIN D5

#define TICKER_PERIOD 2 // кожні 2 секунди для живого графіка
#define TIME_ZONE 2     // зміщення годин для NTP
#define MAX_DATA_SIZE 144

typedef struct
{
  char strTime[20];
  float distance;
} DistanceRecord;

short dataIndex = 0;
DistanceRecord data[MAX_DATA_SIZE];

bool tickerFlag = false;
bool rtcSynced = false;

Ticker ticker;
ESP8266WebServer server(80);
RtcDS3231<TwoWire> Rtc(Wire);

enum States
{
  CONNECTING,
  SUCCESS,
  AP_OFFLINE
};

States cur_state = CONNECTING;

unsigned long last_time_connecting = 0;
unsigned long start_attempt_time = 0;

// Стан неблокувального вимірювання HC-SR04 (3 заміри через мікросекунди/мілісекунди)
enum SonarState
{
  SONAR_IDLE,
  SONAR_TRIG_HIGH,
  SONAR_WAIT_ECHO_START,
  SONAR_WAIT_ECHO_END,
  SONAR_PAUSE_BETWEEN_SAMPLES
};

SonarState sonarState = SONAR_IDLE;
unsigned long sonarMicrosStart = 0;
unsigned long echoStartMicros = 0;
unsigned long sonarPauseStartMs = 0;
float sonarSamples[3];
short sonarSampleIdx = 0;
short sonarValidCount = 0;
bool sonarMeasurementPending = false;

void tickerHandler();
void syncRTCWithNTP();
void startSonarMeasurement();
void updateSonarMeasurement();
void recordDistanceValue(float dist);
void initWebServer();
void sendCurrentDistance();
void sendDailyDistance();

void setup()
{
  Serial.begin(115200);
  Serial.println("\nBooting ESP8266 Non-Blocking Distance Monitor...");

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);

  Rtc.Begin();
  if (!Rtc.GetIsRunning())
  {
    Rtc.SetIsRunning(true);
  }

  initWebServer();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PWD);
  start_attempt_time = millis();

  ticker.attach(TICKER_PERIOD, tickerHandler);
}

void loop()
{
  unsigned long cur_time = millis();

  // Вебсервер та неблокувальний опитувач HC-SR04 працюють завжди без delay()
  server.handleClient();
  updateSonarMeasurement();

  switch (cur_state)
  {
  case CONNECTING:
    if (WiFi.status() == WL_CONNECTED)
    {
      Serial.println("\nOK: WiFi connected");
      Serial.print("IP address: ");
      Serial.println(WiFi.localIP());

      if (!rtcSynced)
      {
        syncRTCWithNTP();
        rtcSynced = true;
      }

      startSonarMeasurement();
      cur_state = SUCCESS;
      break;
    }

    if (cur_time - last_time_connecting >= 1000)
    {
      last_time_connecting = cur_time;
      Serial.println("Connecting to WiFi...");
    }

    // Через 20 сек без роутера — локальна точка доступу для роботи без інтернету
    if (cur_time - start_attempt_time >= 20000)
    {
      Serial.println("\nWiFi unavailable -> Starting Offline AP: ESP8266-Monitor (12345678)");
      WiFi.mode(WIFI_AP);
      WiFi.softAP("ESP8266-Monitor", "12345678");
      Serial.print("AP IP address: ");
      Serial.println(WiFi.softAPIP());
      startSonarMeasurement();
      cur_state = AP_OFFLINE;
    }
    break;

  case SUCCESS:
  case AP_OFFLINE:
    if (tickerFlag)
    {
      tickerFlag = false;
      startSonarMeasurement();
    }
    break;
  }
}

void tickerHandler()
{
  tickerFlag = true;
}

void startSonarMeasurement()
{
  if (sonarMeasurementPending)
    return;

  sonarMeasurementPending = true;
  sonarSampleIdx = 0;
  sonarValidCount = 0;

  digitalWrite(TRIG_PIN, LOW);
  sonarMicrosStart = micros();
  sonarState = SONAR_TRIG_HIGH;
}

void updateSonarMeasurement()
{
  if (!sonarMeasurementPending)
    return;

  unsigned long nowUs = micros();
  unsigned long nowMs = millis();

  switch (sonarState)
  {
  case SONAR_TRIG_HIGH:
    // Короткий 2 мкс спад + 10 мкс імпульс TRIG без блокування loop()
    if (nowUs - sonarMicrosStart >= 2)
    {
      digitalWrite(TRIG_PIN, HIGH);
      sonarMicrosStart = nowUs;
      sonarState = SONAR_WAIT_ECHO_START;
    }
    break;

  case SONAR_WAIT_ECHO_START:
    if (nowUs - sonarMicrosStart >= 10)
    {
      digitalWrite(TRIG_PIN, LOW);
      sonarMicrosStart = nowUs;
      sonarState = SONAR_WAIT_ECHO_END;
    }
    break;

  case SONAR_WAIT_ECHO_END:
    if (digitalRead(ECHO_PIN) == HIGH)
    {
      if (echoStartMicros == 0)
      {
        echoStartMicros = nowUs;
      }
      // Обмеження максимальної тривалості імпульсу (~30 мс ≈ 5 м)
      if (nowUs - echoStartMicros >= 30000)
      {
        echoStartMicros = 0;
        sonarPauseStartMs = nowMs;
        sonarState = SONAR_PAUSE_BETWEEN_SAMPLES;
      }
    }
    else if (echoStartMicros != 0)
    {
      unsigned long duration = nowUs - echoStartMicros;
      echoStartMicros = 0;
      if (duration > 0 && sonarValidCount < 3)
      {
        sonarSamples[sonarValidCount++] = duration * 0.0343f / 2.0f;
      }
      sonarPauseStartMs = nowMs;
      sonarState = SONAR_PAUSE_BETWEEN_SAMPLES;
    }
    else if (nowUs - sonarMicrosStart >= 30000)
    {
      // Таймаут очікування фронту ECHO
      sonarPauseStartMs = nowMs;
      sonarState = SONAR_PAUSE_BETWEEN_SAMPLES;
    }
    break;

  case SONAR_PAUSE_BETWEEN_SAMPLES:
    if (nowMs - sonarPauseStartMs >= 30)
    {
      sonarSampleIdx++;
      if (sonarSampleIdx < 3)
      {
        digitalWrite(TRIG_PIN, LOW);
        sonarMicrosStart = micros();
        sonarState = SONAR_TRIG_HIGH;
      }
      else
      {
        sonarMeasurementPending = false;
        sonarState = SONAR_IDLE;

        if (sonarValidCount == 0)
        {
          Serial.println("HC-SR04: out of range");
          return;
        }

        float result = 0.0f;
        if (sonarValidCount == 1)
        {
          result = sonarSamples[0];
        }
        else if (sonarValidCount == 2)
        {
          result = (sonarSamples[0] + sonarSamples[1]) / 2.0f;
        }
        else
        {
          float a = sonarSamples[0], b = sonarSamples[1], c = sonarSamples[2];
          if (a > b)
          {
            float t = a;
            a = b;
            b = t;
          }
          if (b > c)
          {
            float t = b;
            b = c;
            c = t;
          }
          if (a > b)
          {
            float t = a;
            a = b;
            b = t;
          }
          result = b;
        }

        recordDistanceValue(result);
      }
    }
    break;

  case SONAR_IDLE:
  default:
    sonarMeasurementPending = false;
    break;
  }
}

void syncRTCWithNTP()
{
  WiFiUDP udp;
  NTPClient timeClient(udp, "pool.ntp.org", TIME_ZONE * 3600);
  timeClient.begin();

  Serial.println("Getting NTP time...");
  if (timeClient.update())
  {
    unsigned long rawEpoch = timeClient.getEpochTime();
    if (rawEpoch >= 946684800UL)
    {
      unsigned long secondsSince2000 = rawEpoch - 946684800UL;
      RtcDateTime dt;
      dt.InitWithEpoch32Time(secondsSince2000);
      Rtc.SetDateTime(dt);
      Serial.println("RTC updated from NTP");
    }
  }
  else
  {
    Serial.println("NTP update failed (will use RTC or uptime)");
  }
}

void recordDistanceValue(float dist)
{
  if (dataIndex >= MAX_DATA_SIZE)
  {
    for (short i = 1; i < MAX_DATA_SIZE; i++)
    {
      data[i - 1] = data[i];
    }
    dataIndex = MAX_DATA_SIZE - 1;
  }

  if (Rtc.IsDateTimeValid())
  {
    RtcDateTime now = Rtc.GetDateTime();
    snprintf(data[dataIndex].strTime, sizeof(data[dataIndex].strTime),
             "%04u-%02u-%02u %02u:%02u:%02u",
             now.Year(), now.Month(), now.Day(),
             now.Hour(), now.Minute(), now.Second());
  }
  else
  {
    unsigned long sec = millis() / 1000;
    snprintf(data[dataIndex].strTime, sizeof(data[dataIndex].strTime),
             "%02lu:%02lu:%02lu",
             (sec / 3600) % 24, (sec / 60) % 60, sec % 60);
  }

  data[dataIndex].distance = dist;
  dataIndex++;

  Serial.printf("[%s] Distance: %.1f cm (points: %d)\n",
                data[dataIndex - 1].strTime, dist, dataIndex);
}

void initWebServer()
{
  Serial.println("Initialize LittleFS...");
  if (!LittleFS.begin())
  {
    Serial.println("ERROR: LittleFS.begin");
  }

  server.on("/currentdist", sendCurrentDistance);
  server.on("/dailydist", sendDailyDistance);

  server.serveStatic("/img", LittleFS, "/img");
  server.serveStatic("/", LittleFS, "/index.html");

  Serial.println("Initialize Web Server...");
  server.begin();
}

void sendCurrentDistance()
{
  if (dataIndex > 0)
  {
    DistanceRecord rec = data[dataIndex - 1];
    String json = "{\"time\":\"" + String(rec.strTime) + "\",\"distance\":" + String(rec.distance, 1) + "}";
    server.send(200, "application/json", json);
  }
  else
  {
    server.send(503, "application/json", "{\"error\":\"no data\"}");
  }
}

void sendDailyDistance()
{
  if (dataIndex <= 0)
  {
    server.send(503, "application/json", "{\"error\":\"no data\"}");
    return;
  }

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json", "[");
  for (short i = 0; i < dataIndex; i++)
  {
    char buf[96];
    snprintf(buf, sizeof(buf), "%s{\"time\":\"%s\",\"distance\":%.1f}",
             (i == 0 ? "" : ","), data[i].strTime, data[i].distance);
    server.sendContent(buf);
  }
  server.sendContent("]");
}