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
const char* const g_ssid = "rtk26-28";
const char* const g_password = "96444335020";
void debugPrint(const String& message) {
  Serial.println(message);
}
constexpr unsigned long g_WIFI_CONNECT_TIMEOUT = 3000; // Время ожидания подключения, мс

// ======= HTTP- и WebSocket-серверы =======
ESP8266WebServer g_server(80);
WebSocketsServer g_webSocket(81);

// ======= Heartbeat / Safety =======
// Если команда не поступает дольше g_SAFETY_TIMEOUT, отправляется команда остановки.
constexpr unsigned long g_SAFETY_TIMEOUT = 1000; // ms
constexpr int16_t g_MAX_COMMAND = 127;
unsigned long g_lastCommandTime = 0;  // Время получения последней команды, мс
int8_t g_currentVx = 0;
int8_t g_currentVy = 0;
int8_t g_currentVz = 0;
bool g_currentAutoControlEnabled = false;
bool g_littleFsReady = false;

// ======= UART для связи со STM32 =======
constexpr uint8_t g_FRAME_START_1 = 0xAA;
constexpr uint8_t g_FRAME_START_2 = 0x55;
constexpr uint8_t g_FRAME_TYPE_TELEMETRY = 0x20;
constexpr uint8_t g_FRAME_TELEMETRY_PAYLOAD_SIZE = 10;

struct TelemetryData {
  int16_t lf = 0;
  int16_t rf = 0;
  int16_t lb = 0;
  int16_t rb = 0;
  uint8_t status = 0;
  uint8_t angle = 0;
};

TelemetryData g_latestTelemetry;

// Явный прототип
void sendTelemetryToClients(const TelemetryData& telemetry);

void sendToStm(int8_t vx, int8_t vy, int8_t vz, bool autoMode) {

  uint8_t payload[4] = {
    static_cast<uint8_t>(vx),
    static_cast<uint8_t>(vy),
    static_cast<uint8_t>(vz),
    autoMode ? 1 : 0
  };
  uint8_t checksum = payload[0] ^ payload[1] ^ payload[2] ^ payload[3];

  Serial.write(g_FRAME_START_1);
  Serial.write(g_FRAME_START_2);
  Serial.write(payload, sizeof(payload));
  Serial.write(checksum);
}

void processMotion(int32_t vx, int32_t vy, int32_t vz) {
  g_currentVx = static_cast<int8_t>(constrain(vx, -g_MAX_COMMAND, g_MAX_COMMAND));
  g_currentVy = static_cast<int8_t>(constrain(vy, -g_MAX_COMMAND, g_MAX_COMMAND));
  g_currentVz = static_cast<int8_t>(constrain(vz, -g_MAX_COMMAND, g_MAX_COMMAND));
  g_lastCommandTime = millis();
  sendToStm(g_currentVx, g_currentVy, g_currentVz, g_currentAutoControlEnabled);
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
  g_webSocket.broadcastTXT(payload);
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
  static uint8_t payload[g_FRAME_TELEMETRY_PAYLOAD_SIZE];
  static uint8_t payloadIndex = 0;
  static uint8_t frameLen = 0;
  static uint8_t frameType = 0;

  switch (state) {
    case ParserState::WaitStart1:
      if (byte == g_FRAME_START_1) {
        state = ParserState::WaitStart2;
      }
      break;

    case ParserState::WaitStart2:
      if (byte == g_FRAME_START_2) {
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
      state = (frameLen == g_FRAME_TELEMETRY_PAYLOAD_SIZE)
        ? ParserState::ReadPayload
        : ParserState::WaitStart1;
      break;

    case ParserState::ReadPayload:
      if (payloadIndex < g_FRAME_TELEMETRY_PAYLOAD_SIZE) {
        payload[payloadIndex++] = byte;
        checksum ^= byte;
      }
      if (payloadIndex >= frameLen) {
        state = ParserState::ReadChecksum;
      }
      break;

    case ParserState::ReadChecksum:
      if (byte == checksum && frameType == g_FRAME_TYPE_TELEMETRY) {
        g_latestTelemetry.lf = static_cast<int16_t>(
          static_cast<uint16_t>(payload[0]) | (static_cast<uint16_t>(payload[1]) << 8));
        g_latestTelemetry.rf = static_cast<int16_t>(
          static_cast<uint16_t>(payload[2]) | (static_cast<uint16_t>(payload[3]) << 8));
        g_latestTelemetry.lb = static_cast<int16_t>(
          static_cast<uint16_t>(payload[4]) | (static_cast<uint16_t>(payload[5]) << 8));
        g_latestTelemetry.rb = static_cast<int16_t>(
          static_cast<uint16_t>(payload[6]) | (static_cast<uint16_t>(payload[7]) << 8));
        g_latestTelemetry.status = payload[8];
        g_latestTelemetry.angle = payload[9];
        sendTelemetryToClients(g_latestTelemetry);
      }
      state = ParserState::WaitStart1;
      break;
  }
}

// ======= Обработчики HTTP-запросов =======
void sendLittleFsError() {
  g_server.send(503, "text/plain", "LittleFS mount failed; web interface is unavailable");
}

// Функция-обработчик объекта g_server. Отправляет index.html из LittleFS для загрузки веб-интерфейса.
void handleRoot() {
  if (!g_littleFsReady) {
    sendLittleFsError();
    return;
  }

  File f = LittleFS.open("/index.html", "r");
  
  // Если файл index.html не найден, возвращается ошибка 500.
  if (!f) {
    g_server.send(500, "text/plain", "index.html not found");
    return;
  }
  g_server.streamFile(f, "text/html");
  f.close();
}

// ======= WebSocket =======
void webSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
  if (type == WStype_TEXT && length > 0) {
    StaticJsonDocument<128> doc;
    const DeserializationError error = deserializeJson(doc, payload, length);
    if (error) {
      g_webSocket.sendTXT(num, "ERROR");
      return;
    }

    const int32_t vx = doc["vx"] | 0;
    const int32_t vy = doc["vy"] | 0;
    const int32_t vz = doc["vz"] | 0;
    if (doc.containsKey("auto")) {
      g_currentAutoControlEnabled = doc["auto"].as<bool>();
    }
    processMotion(vx, vy, vz);
    g_webSocket.sendTXT(num, "OK");
  }
}

// ======= Инициализация =======
void setup() {

  // Инициализация встроенного светодиода на плате ESP8266.
  pinMode(LED_BUILTIN, OUTPUT); 
  // Выключение встроенного светодиода на плате ESP8266 (HIGH = выключен, LOW = включен).
  digitalWrite(LED_BUILTIN, HIGH);

  // Инициализация последовательного порта Serial (UART0).
  Serial.begin(57600); // UART0: TX=GPIO1, RX=GPIO3
  debugPrint("ESP boot");
  delay(100);

  // Подключение файловой системы LittleFS для веб-сервера.
  if (LittleFS.begin()) {
    g_littleFsReady = true;
  } else {
    debugPrint("LittleFS: mount failed; filesystem was not formatted");
  }

  // Подключение к указанной Wi-Fi-сети в режиме STA. При неудаче
  // запускается собственная точка доступа для управления роботом.
  WiFi.mode(WIFI_STA);
  WiFi.begin(g_ssid, g_password);
  debugPrint("WiFi: connecting to " + String(g_ssid));
  const unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED &&
         millis() - start < g_WIFI_CONNECT_TIMEOUT) {
    delay(250);
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); // Мигаем встроенным светодиодом, чтобы показать, что идёт попытка подключения.
    Serial.print(".");
  }

  // Переход на новую строку после попытки подключения к Wi-Fi.
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
    // При неудаче подключения запускается точка доступа ESP8266.
    digitalWrite(LED_BUILTIN, HIGH);
    debugPrint("WiFi: STA failed, starting AP RobotAP");
    WiFi.mode(WIFI_AP);
    WiFi.softAP("RobotAP");
    debugPrint("WiFi: AP IP " + WiFi.softAPIP().toString());
  } else {
    digitalWrite(LED_BUILTIN, LOW);
    debugPrint("WiFi: connected, IP " + WiFi.localIP().toString());
  }

  // HTTP-сервер отдаёт файлы веб-интерфейса, WebSocket принимает команды:
  
  // Настройка HTTP-сервера.
  g_server.on("/", HTTP_GET, handleRoot); // Регистрирует обработчик для корневого URL "/", который отдаёт index.html из LittleFS при GET-запросе (handleRoot - функция-обработчик).
  g_server.begin(); // Запуск HTTP-сервера.
  debugPrint("HTTP server: started");

  // Запуск WebSocket-сервера.
  g_webSocket.begin();
  g_webSocket.onEvent(webSocketEvent); // Регистрация функции-обработчика событий WebSocket.
  debugPrint("WebSocket server: started on port 81");

  g_lastCommandTime = millis();
}

// ======= Главный цикл =======
void loop() {
  // Обработка HTTP-запросов и WebSocket-соединений.
  g_server.handleClient();
  g_webSocket.loop();

  while (Serial.available() > 0) {
    parseTelemetry(static_cast<uint8_t>(Serial.read()));
  }

  // При потере связи остановить робота.
  if (millis() - g_lastCommandTime > g_SAFETY_TIMEOUT) {
    if (g_currentVx != 0 || g_currentVy != 0 || g_currentVz != 0)
      processMotion(0, 0, 0);
  }
}