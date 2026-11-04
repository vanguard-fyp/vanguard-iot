// Copy this file to secrets.h and fill it in. secrets.h stays on this computer.
// Left blank, the node runs without uploading.

// 2.4 GHz only: the ESP32-S3 has no 5 GHz Wi-Fi.
#define WIFI_SSID ""
#define WIFI_PASSWORD ""

// Your backend, with no trailing slash. On a laptop, use its IP address on the same
// network, such as "http://192.168.1.20:8000". A deployed backend uses https://.
#define BACKEND_URL ""

// Must match IOT_UPLOAD_KEY in the backend's environment.
#define UPLOAD_KEY "change-me"
