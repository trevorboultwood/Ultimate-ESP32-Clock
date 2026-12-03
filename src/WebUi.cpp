#include "WebUi.h"
#include "Config.h"
#include "Display.h"
#include "LocalTime.h"
#include "Settings.h"
#include "TetrisClock.h"
#include "WebPage.h"
#include "patterns/PatternManager.h"

#include <ESPmDNS.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>

static WebServer server(80);

// ---- Helpers ------------------------------------------------------------------

// Changes need the password, if one is set. Returns false (and asks the
// browser for it) when it's missing or wrong.
static bool authorised()
{
  if (OTA_PASSWORD[0] == '\0' || server.authenticate("admin", OTA_PASSWORD))
    return true;
  server.requestAuthentication();
  return false;
}

static void appendJsonString(String &out, const String &value)
{
  out += '"';
  for (char c : value)
  {
    if (c == '"' || c == '\\')
      out += '\\';
    if (c >= 0x20)
      out += c;
  }
  out += '"';
}

static void sendResult(bool ok, const String &error = "")
{
  String json = "{\"ok\":";
  json += ok ? "true" : "false";
  if (!ok)
  {
    json += ",\"error\":";
    appendJsonString(json, error);
  }
  json += '}';
  server.send(ok ? 200 : 400, "application/json", json);
}

// ---- Handlers -------------------------------------------------------------------

static void handlePage()
{
  server.send_P(200, "text/html", WEB_PAGE);
}

static void handleState()
{
  DisplayStats stats = displayStats();

  String json;
  json.reserve(1600);
  json += "{\"time\":";
  appendJsonString(json, localTime.dateTime(settings.twelveHour ? "g:i:s A" : "H:i:s"));
  json += ",\"date\":";
  appendJsonString(json, localTime.dateTime("l j F Y"));
  json += ",\"pattern\":";
  appendJsonString(json, patterns.current().name());
  json += ",\"patternIndex\":" + String(patterns.index());
  json += ",\"fps\":" + String(patterns.fps());
  json += ",\"refreshPerSec\":" + String(stats.refreshPerSec);
  json += ",\"imagesPerSec\":" + String(stats.imagesPerSec);
  json += ",\"refreshCpu\":" + String(stats.cpuPercent);
  json += ",\"uptime\":" + String(millis() / 1000);
  json += ",\"freeHeap\":" + String(ESP.getFreeHeap());
  json += ",\"rssi\":" + String(WiFi.RSSI());
  json += ",\"ip\":";
  appendJsonString(json, WiFi.localIP().toString());
  json += ",\"firmware\":";
  appendJsonString(json, String(__DATE__) + " " + __TIME__);
  json += ",\"passwordSet\":";
  json += OTA_PASSWORD[0] ? "true" : "false";

  json += ",\"brightness\":" + String(settings.brightness);
  json += ",\"twelveHour\":";
  json += settings.twelveHour ? "true" : "false";
  json += ",\"timezone\":";
  appendJsonString(json, settings.timezone);

  json += ",\"patterns\":[";
  for (int i = 0; i < patterns.count(); i++)
  {
    if (i)
      json += ',';
    json += "{\"name\":";
    appendJsonString(json, patterns.at(i).name());
    json += ",\"enabled\":";
    json += patterns.isEnabled(i) ? "true" : "false";
    json += '}';
  }
  json += "]}";

  server.send(200, "application/json", json);
}

// Form fields, all optional: brightness, twelveHour (0/1), timezone,
// patterns (bit mask). Only the ones sent are changed.
static void handleSettings()
{
  if (!authorised())
    return;

  if (server.hasArg("timezone"))
  {
    String timezone = server.arg("timezone");
    timezone.trim();
    if (timezone != settings.timezone)
    {
      if (timezone.isEmpty() || !setTimezone(timezone.c_str()))
      {
        sendResult(false, "Couldn't find timezone \"" + timezone + "\". Use a name like Europe/London.");
        return;
      }
      settings.timezone = timezone;
      tetrisClock.replay(); // show the new time
    }
  }

  if (server.hasArg("brightness"))
  {
    settings.brightness = constrain(server.arg("brightness").toInt(), 1, 255);
    displaySetBrightness(settings.brightness);
  }

  if (server.hasArg("twelveHour"))
  {
    settings.twelveHour = server.arg("twelveHour") == "1";
    tetrisClock.setTwelveHour(settings.twelveHour);
  }

  if (server.hasArg("patterns"))
  {
    settings.enabledPatterns = strtoul(server.arg("patterns").c_str(), nullptr, 10);
    patterns.setEnabled(settings.enabledPatterns);
  }

  settingsSave();
  sendResult(true);
}

// ?pattern=N: drop the digits in and start that pattern, like a new minute.
static void handleShow()
{
  if (!authorised())
    return;

  int index = server.arg("pattern").toInt();
  if (!server.hasArg("pattern") || index < 0 || index >= patterns.count())
  {
    sendResult(false, "No such pattern");
    return;
  }
  patterns.showNext(index);
  tetrisClock.replay();
  sendResult(true);
}

// ---- Firmware upload --------------------------------------------------------

static bool uploadRejected = false;

static void handleUploadData()
{
  HTTPUpload &upload = server.upload();

  if (upload.status == UPLOAD_FILE_START)
  {
    uploadRejected = OTA_PASSWORD[0] != '\0' && !server.authenticate("admin", OTA_PASSWORD);
    if (uploadRejected)
      return;
    Serial.printf("Web update: receiving %s\n", upload.filename.c_str());
    // Same as OTA: the panel refresh can't run while flash is written.
    displayStop();
    if (!Update.begin(UPDATE_SIZE_UNKNOWN))
      Update.printError(Serial);
  }
  else if (upload.status == UPLOAD_FILE_WRITE && !uploadRejected)
  {
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize)
      Update.printError(Serial);
  }
  else if (upload.status == UPLOAD_FILE_END && !uploadRejected)
  {
    if (Update.end(true))
      Serial.printf("Web update: %u bytes written\n", upload.totalSize);
    else
      Update.printError(Serial);
  }
  else if (upload.status == UPLOAD_FILE_ABORTED)
  {
    Update.abort();
  }
}

static void handleUploadDone()
{
  if (uploadRejected)
  {
    server.requestAuthentication();
    return;
  }

  bool ok = !Update.hasError();
  server.sendHeader("Connection", "close");
  sendResult(ok, ok ? "" : String("Update failed: ") + Update.errorString());

  // Restart either way: on success to run the new firmware, on failure
  // because the panel refresh was stopped.
  delay(500);
  ESP.restart();
}

// ---- Setup ------------------------------------------------------------------------

void webBegin()
{
  server.on("/", HTTP_GET, handlePage);
  server.on("/api/state", HTTP_GET, handleState);
  server.on("/api/settings", HTTP_POST, handleSettings);
  server.on("/api/show", HTTP_POST, handleShow);
  server.on("/update", HTTP_POST, handleUploadDone, handleUploadData);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();

  // ArduinoOTA has already started mDNS as OTA_HOSTNAME.local.
  MDNS.addService("http", "tcp", 80);

  Serial.printf("Web dashboard: http://%s/ or http://%s.local/\n",
                WiFi.localIP().toString().c_str(), OTA_HOSTNAME);
}

void webHandle()
{
  server.handleClient();
}
