#pragma once
#if defined(TARGET_RX)
class AsyncWebServer;
// Adds http://10.0.0.1/hwesc (page) and /hwesc.json, /hwesc/read, /hwesc/write,
// /hwesc/output to the WiFi web server.
void hwEscRegisterWeb(AsyncWebServer &server);
#endif
