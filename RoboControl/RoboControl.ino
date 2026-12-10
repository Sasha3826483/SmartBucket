// RoboControl.ino
// Программа для ESP8266, которая запускает веб-интерфейс и WebSocket-сервер.
// Она получает команды управления от браузера и передаёт их по UART
// на контроллер моторов STM32. При потере связи робот останавливается.

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <LittleFS.h>
#include <ArduinoJson.h>
#define NODEBUG_WEBSOCKETS
#include <WebSocketsServer.h>

// ======= Wi-Fi =======
// Параметры подключения к Wi-Fi в режиме станции STA. При неудаче подключения
// ESP8266 запускает собственную точку доступа (AP) с именем "RobotAP".
//const char* ssid = "Redmi_9A";
const char* ssid = "Dedmi_9A";
const char* password = "96444335020";
void debugPrint(const String& message) {
  Serial.println(message);
}
const unsigned long WIFI_CONNECT_TIMEOUT = 15000; // Время ожидания подключения, мс

// ======= HTTP- и WebSocket-серверы =======
ESP8266WebServer server(80);
WebSocketsServer webSocket(81);

// ======= Heartbeat / Safety =======
// Если команда не поступает дольше SAFETY_TIMEOUT, отправляется команда остановки.
const unsigned long SAFETY_TIMEOUT = 1000; // ms
const int16_t MAX_COMMAND = 70;
unsigned long lastCommandTime = 0;  // Время получения последней команды, мс
int16_t currentVx = 0;
int16_t currentVy = 0;
int16_t currentVz = 0;
bool currentAutoControlEnabled = false;

// ======= Вспомогательные функции =======
// Определяет Content-Type по расширению файла для HTTP-ответа.
String getContentType(const String& path) {
  if (path.endsWith(".html")) return "text/html";
  if (path.endsWith(".htm"))  return "text/html";
  if (path.endsWith(".js"))   return "application/javascript";
  if (path.endsWith(".css"))  return "text/css";
  if (path.endsWith(".png"))  return "image/png";
  if (path.endsWith(".jpg"))  return "image/jpeg";
  if (path.endsWith(".ico"))  return "image/x-icon";
  if (path.endsWith(".json")) return "application/json";
  return "text/plain";
}

// ======= UART для связи со STM32 =======
// Serial (UART0) используется для передачи команд на STM32.
// UART0 ESP8266: TX = GPIO1, RX = GPIO3. RX STM32 подключается к TX ESP8266,
// а TX STM32 — к RX ESP8266. Земля устройств должна быть общей.
// Формат кадра: 0xAA 0x55 vx vy vz mode checksum, значения команд -70..70.
const uint8_t FRAME_START_1 = 0xAA;
const uint8_t FRAME_START_2 = 0x55;
const uint8_t FRAME_TYPE_TELEMETRY = 0x20;
const uint8_t FRAME_TELEMETRY_PAYLOAD_SIZE = 10;

struct TelemetryData {
  int16_t lf = 0;
  int16_t rf = 0;
  int16_t lb = 0;
  int16_t rb = 0;
  uint8_t status = 0;
  uint8_t angle = 0;
};

TelemetryData latestTelemetry;

// Явный прототип
void sendTelemetryToClients(const TelemetryData& telemetry);

void sendToStm(int16_t vx, int16_t vy, int16_t vz, bool autoMode) {

  uint8_t payload[4] = {
    (uint8_t)(int8_t)vx,
    (uint8_t)(int8_t)vy,
    (uint8_t)(int8_t)vz,
    autoMode ? 1 : 0
  };
  uint8_t checksum = payload[0] ^ payload[1] ^ payload[2] ^ payload[3];

  Serial.write(0xAA);
  Serial.write(0x55);
  Serial.write(payload, sizeof(payload));
  Serial.write(checksum);
}

void processMotion(int16_t vx, int16_t vy, int16_t vz) {
  currentVx = constrain(vx, -MAX_COMMAND, MAX_COMMAND);
  currentVy = constrain(vy, -MAX_COMMAND, MAX_COMMAND);
  currentVz = constrain(vz, -MAX_COMMAND, MAX_COMMAND);
  lastCommandTime = millis();
  sendToStm(currentVx, currentVy, currentVz, currentAutoControlEnabled);
}

void sendTelemetryToClients(const TelemetryData& telemetry) {
  StaticJsonDocument<192> doc;
  doc["type"] = "telemetry";
  doc["lf"] = telemetry.lf;
  doc["rf"] = telemetry.rf;
  doc["lb"] = telemetry.lb;
  doc["rb"] = telemetry.rb;
  doc["status"] = telemetry.status;
  doc["angle"] = telemetry.angle;

  String payload;
  serializeJson(doc, payload);
  webSocket.broadcastTXT(payload);
}

void parseTelemetry(uint8_t byte) {
  static enum class ParserState : uint8_t {
    WaitStart1,
    WaitStart2,
    ReadType,
    ReadLen,
    ReadPayload,
    ReadChecksum
  } state = ParserState::WaitStart1;

  static uint8_t checksum = 0;
  static uint8_t payload[FRAME_TELEMETRY_PAYLOAD_SIZE];
  static uint8_t payloadIndex = 0;
  static uint8_t frameLen = 0;
  static uint8_t frameType = 0;

  switch (state) {
    case ParserState::WaitStart1:
      if (byte == FRAME_START_1) {
        state = ParserState::WaitStart2;
      }
      break;

    case ParserState::WaitStart2:
      if (byte == FRAME_START_2) {
        checksum = 0;
        state = ParserState::ReadType;
      } else {
        state = ParserState::WaitStart1;
      }
      break;

    case ParserState::ReadType:
      frameType = byte;
      checksum ^= byte;
      state = ParserState::ReadLen;
      break;

    case ParserState::ReadLen:
      frameLen = byte;
      checksum ^= byte;
      payloadIndex = 0;
      state = (frameLen == FRAME_TELEMETRY_PAYLOAD_SIZE)
        ? ParserState::ReadPayload
        : ParserState::WaitStart1;
      break;

    case ParserState::ReadPayload:
      if (payloadIndex < FRAME_TELEMETRY_PAYLOAD_SIZE) {
        payload[payloadIndex++] = byte;
        checksum ^= byte;
      }
      if (payloadIndex >= frameLen) {
        state = ParserState::ReadChecksum;
      }
      break;

    case ParserState::ReadChecksum:
      if (byte == checksum && frameType == FRAME_TYPE_TELEMETRY) {
        latestTelemetry.lf = static_cast<int16_t>(
          static_cast<uint16_t>(payload[0]) | (static_cast<uint16_t>(payload[1]) << 8));
        latestTelemetry.rf = static_cast<int16_t>(
          static_cast<uint16_t>(payload[2]) | (static_cast<uint16_t>(payload[3]) << 8));
        latestTelemetry.lb = static_cast<int16_t>(
          static_cast<uint16_t>(payload[4]) | (static_cast<uint16_t>(payload[5]) << 8));
        latestTelemetry.rb = static_cast<int16_t>(
          static_cast<uint16_t>(payload[6]) | (static_cast<uint16_t>(payload[7]) << 8));
        latestTelemetry.status = payload[8];
        latestTelemetry.angle = payload[9];
        sendTelemetryToClients(latestTelemetry);
      }
      state = ParserState::WaitStart1;
      break;
  }
}

// ======= Обработчики HTTP-запросов =======
// Отправляет index.html из LittleFS для загрузки веб-интерфейса.
void handleRoot() {
  File f = LittleFS.open("/index.html", "r");
  if (!f) {
    server.send(500, "text/plain", "index.html not found");
    return;
  }
  server.streamFile(f, "text/html");
  f.close();
}

// Обрабатывает запросы к файлам: если файл найден в LittleFS, отправляет его,
// иначе возвращает ошибку 404.
void handleNotFound() {
  String path = server.uri();
  if (path == "/") { handleRoot(); return; }
  if (LittleFS.exists(path)) {
    File f = LittleFS.open(path, "r");
    if (!f) {
      server.send(500, "text/plain", "File open failed");
      return;
    }
    server.streamFile(f, getContentType(path));
    f.close();
    return;
  }
  server.send(404, "text/plain", "Not found");
}

// ======= WebSocket =======
void webSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
  if (type == WStype_TEXT && length > 0) {
    StaticJsonDocument<128> doc;
    DeserializationError error = deserializeJson(doc, payload, length);
    if (error) {
      webSocket.sendTXT(num, "ERROR");
      return;
    }

    int vx = doc["vx"] | 0;
    int vy = doc["vy"] | 0;
    int vz = doc["vz"] | 0;
    if (doc.containsKey("auto")) {
      currentAutoControlEnabled = doc["auto"].as<bool>();
    }
    processMotion(vx, vy, vz);
    webSocket.sendTXT(num, "OK");
  }
}

// ======= Инициализация и главный цикл =======
void setup() {
  // Встроенный светодиод ESP8266 обычно включается уровнем LOW.
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  // Инициализация последовательного порта Serial (UART0).
  Serial.begin(57600); // UART0: TX=GPIO1, RX=GPIO3, двоичная передача на STM32
  debugPrint("ESP boot");
  delay(100);

  // Подключение файловой системы LittleFS для веб-сервера.
  if (!LittleFS.begin()) {
    if (!LittleFS.format() || !LittleFS.begin()) {
      // Не удалось подключить или отформатировать LittleFS.
    }
  }

  // Подключение к указанной Wi-Fi-сети в режиме STA. При неудаче
  // запускается собственная точка доступа для управления роботом.
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  debugPrint("WiFi: connecting to " + String(ssid));
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED &&
         millis() - start < WIFI_CONNECT_TIMEOUT) {
    delay(500);
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
    digitalWrite(LED_BUILTIN, HIGH);
    debugPrint("WiFi: STA failed, starting AP RobotAP");
    // При неудаче подключения запускается точка доступа ESP8266.
    WiFi.mode(WIFI_AP);
    WiFi.softAP("RobotAP");
    debugPrint("WiFi: AP IP " + WiFi.softAPIP().toString());
  } else {
    digitalWrite(LED_BUILTIN, LOW);
    debugPrint("WiFi: connected, IP " + WiFi.localIP().toString());
  }

  // HTTP-сервер отдаёт файлы веб-интерфейса, а WebSocket принимает команды.
  server.on("/", HTTP_GET, handleRoot);
  server.onNotFound(handleNotFound);
  server.begin();
  debugPrint("HTTP server: started");

  // Запуск WebSocket-сервера.
  webSocket.begin();
  webSocket.onEvent(webSocketEvent);
  debugPrint("WebSocket server: started on port 81");

  lastCommandTime = millis();
}

void loop() {
  // Обработка HTTP-запросов и WebSocket-соединений.
  server.handleClient();
  webSocket.loop();

  while (Serial.available() > 0) {
    parseTelemetry(static_cast<uint8_t>(Serial.read()));
  }

  // При потере связи остановить робота.
  if (millis() - lastCommandTime > SAFETY_TIMEOUT) {
    if (currentVx != 0 || currentVy != 0 || currentVz != 0)
      processMotion(0, 0, 0);
  }
}