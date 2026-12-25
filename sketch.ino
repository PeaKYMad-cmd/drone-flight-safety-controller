#include <Wire.h>
#include <LiquidCrystal_I2C.h>

#define BTN_TAKEOFF 25
#define BTN_LAND    26
#define BTN_RTH     27
#define BAT_PIN     34
#define LED_GREEN   18
#define LED_YELLOW  19
#define LED_RED     23
#define BUZZER      5

// battery limits (percent)
#define BAT_WARN 30
#define BAT_RTH  20
#define BAT_LAND 10

#define TARGET_ALT 10.0   // m
#define MAX_DIST   50.0   // m
#define CTRL_MS    50

enum Mode { GROUND, TAKEOFF, FLYING, RTH, LANDING };
const char *modeName[] = { "GROUND", "TAKEOFF", "FLYING", "RTH", "LANDING" };

struct Drone {
  Mode mode;
  float alt;
  float dist;
  int bat;
};

Drone drone = { GROUND, 0, 0, 100 };

LiquidCrystal_I2C lcd(0x27, 20, 4);
SemaphoreHandle_t lock;
QueueHandle_t btnQueue;

void IRAM_ATTR pushButton(int pin) {
  static uint32_t last = 0;
  uint32_t now = xTaskGetTickCountFromISR() * portTICK_PERIOD_MS;
  if (now - last < 200) return;   // debounce
  last = now;
  BaseType_t woken = pdFALSE;
  xQueueSendFromISR(btnQueue, &pin, &woken);
  if (woken) portYIELD_FROM_ISR();
}

void IRAM_ATTR isrTakeoff() { pushButton(BTN_TAKEOFF); }
void IRAM_ATTR isrLand()    { pushButton(BTN_LAND); }
void IRAM_ATTR isrRth()     { pushButton(BTN_RTH); }

Drone readDrone() {
  xSemaphoreTake(lock, portMAX_DELAY);
  Drone d = drone;
  xSemaphoreGive(lock);
  return d;
}

void setMode(Drone &d, Mode m, const char *why) {
  if (d.mode == m) return;
  Serial.printf("[%lu ms] %s -> %s (%s) bat=%d%%\n",
                millis(), modeName[d.mode], modeName[m], why, d.bat);
  d.mode = m;
}

void handleButton(Drone &d, int btn) {
  if (btn == BTN_TAKEOFF && d.mode == GROUND) {
    if (d.bat > BAT_WARN) setMode(d, TAKEOFF, "button");
    else Serial.println("takeoff rejected, low battery");
  }
  else if (btn == BTN_LAND && d.mode != GROUND) {
    setMode(d, LANDING, "button");
  }
  else if (btn == BTN_RTH && (d.mode == TAKEOFF || d.mode == FLYING)) {
    setMode(d, RTH, "button");
  }
}

void checkBattery(Drone &d) {
  if (d.mode == GROUND || d.mode == LANDING) return;
  if (d.bat <= BAT_LAND) setMode(d, LANDING, "battery critical");
  else if (d.bat <= BAT_RTH) setMode(d, RTH, "battery low");
}

void moveDrone(Drone &d) {
  const float dt = CTRL_MS / 1000.0;
  switch (d.mode) {
    case GROUND:
      break;
    case TAKEOFF:
      d.alt += 2.0 * dt;
      if (d.alt >= TARGET_ALT) {
        d.alt = TARGET_ALT;
        setMode(d, FLYING, "altitude ok");
      }
      break;
    case FLYING:
      d.dist = min(d.dist + 3.0 * dt, MAX_DIST);
      break;
    case RTH:
      d.dist -= 5.0 * dt;
      if (d.dist <= 0) {
        d.dist = 0;
        setMode(d, LANDING, "home");
      }
      break;
    case LANDING:
      d.alt -= 1.5 * dt;
      if (d.alt <= 0) {
        d.alt = 0;
        d.dist = 0;   // next flight starts from here
        setMode(d, GROUND, "landed");
      }
      break;
  }
}

void controlTask(void *) {
  TickType_t t = xTaskGetTickCount();
  for (;;) {
    int btn;
    xSemaphoreTake(lock, portMAX_DELAY);
    while (xQueueReceive(btnQueue, &btn, 0)) handleButton(drone, btn);
    checkBattery(drone);
    moveDrone(drone);
    xSemaphoreGive(lock);
    vTaskDelayUntil(&t, pdMS_TO_TICKS(CTRL_MS));
  }
}

void batteryTask(void *) {
  TickType_t t = xTaskGetTickCount();
  for (;;) {
    int p = map(analogRead(BAT_PIN), 0, 4095, 0, 100);
    xSemaphoreTake(lock, portMAX_DELAY);
    drone.bat = p;
    xSemaphoreGive(lock);
    vTaskDelayUntil(&t, pdMS_TO_TICKS(200));
  }
}

void alarmTask(void *) {
  bool on = false;
  for (;;) {
    Drone d = readDrone();
    on = !on;
    digitalWrite(LED_GREEN, d.bat > BAT_WARN);
    digitalWrite(LED_YELLOW, d.bat <= BAT_WARN && d.bat > BAT_RTH);
    digitalWrite(LED_RED, d.bat <= BAT_RTH && on);

    if (d.bat <= BAT_WARN && on) tone(BUZZER, d.bat <= BAT_LAND ? 2000 : 1000);
    else noTone(BUZZER);

    int wait = d.bat <= BAT_LAND ? 150 : d.bat <= BAT_RTH ? 300 : 700;
    vTaskDelay(pdMS_TO_TICKS(wait));
  }
}

void displayTask(void *) {
  char line[21];
  for (;;) {
    Drone d = readDrone();
    lcd.setCursor(0, 0);
    snprintf(line, sizeof(line), "Mode: %-14s", modeName[d.mode]);
    lcd.print(line);
    lcd.setCursor(0, 1);
    snprintf(line, sizeof(line), "Alt:%4.1fm Dist:%3.0fm ", d.alt, d.dist);
    lcd.print(line);
    lcd.setCursor(0, 2);
    snprintf(line, sizeof(line), "Battery: %3d%%       ", d.bat);
    lcd.print(line);
    lcd.setCursor(0, 3);
    const char *msg = d.bat <= BAT_LAND ? "CRITICAL! LAND NOW"
                    : d.bat <= BAT_RTH  ? "LOW! RETURN HOME"
                    : d.bat <= BAT_WARN ? "BATTERY WARNING"
                    : "OK";
    snprintf(line, sizeof(line), "%-20s", msg);
    lcd.print(line);
    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(BTN_TAKEOFF, INPUT_PULLUP);
  pinMode(BTN_LAND, INPUT_PULLUP);
  pinMode(BTN_RTH, INPUT_PULLUP);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  lcd.init();
  lcd.backlight();

  lock = xSemaphoreCreateMutex();
  btnQueue = xQueueCreate(5, sizeof(int));
  drone.bat = map(analogRead(BAT_PIN), 0, 4095, 0, 100);

  attachInterrupt(digitalPinToInterrupt(BTN_TAKEOFF), isrTakeoff, FALLING);
  attachInterrupt(digitalPinToInterrupt(BTN_LAND), isrLand, FALLING);
  attachInterrupt(digitalPinToInterrupt(BTN_RTH), isrRth, FALLING);

  xTaskCreate(controlTask, "control", 4096, NULL, 4, NULL);
  xTaskCreate(batteryTask, "battery", 2048, NULL, 3, NULL);
  xTaskCreate(alarmTask, "alarm", 2048, NULL, 2, NULL);
  xTaskCreate(displayTask, "display", 4096, NULL, 1, NULL);
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}
