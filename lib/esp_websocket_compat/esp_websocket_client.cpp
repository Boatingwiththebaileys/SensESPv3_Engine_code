#include "esp_websocket_client.h"
#include <string.h>
#include <stdlib.h>
// Include Arduino API so `Serial` is available when building under Arduino
#ifdef ARDUINO
#include <Arduino.h>
#endif

#include <WebSocketsClient.h>
#include <functional>
#include <memory>
#include "sensesp.h"

// Small compatibility wrapper that maps a subset of the IDF websocket
// client's behaviour to the Arduino WebSocketsClient implementation.
struct esp_websocket_client_wrapper_t {
  WebSocketsClient ws;
  char host[128];
  uint16_t port;
  char path[128];
  char extra_headers[512];  // extra HTTP headers for the WS handshake (e.g. Authorization)
  bool use_ssl;
  uint32_t generation;      // incremented on each init/destroy; loop lambdas stop when generation changes

  // Simple fixed-size handler list
  struct Handler { int event; void (*cb)(void*, esp_event_base_t, int32_t, void*); void* arg; };
  Handler handlers[8];
  int handler_count = 0;
};

/* Very small no-op implementations for compilation. These functions do not
   implement a working websocket client. They simply provide symbols so that
   SensESP can be compiled in environments without the IDF websocket
   component. */

static void call_registered(esp_websocket_client_wrapper_t* w, int event, void* event_data) {
  for (int i = 0; i < w->handler_count; ++i) {
    if (w->handlers[i].event == WEBSOCKET_EVENT_ANY || w->handlers[i].event == event) {
      w->handlers[i].cb(w->handlers[i].arg, NULL, event, event_data);
    }
  }
}

// Very small URI parser for ws://host[:port]/path
static void parse_ws_uri(const char* uri, esp_websocket_client_wrapper_t* w) {
  // default values
  w->port = 80; w->use_ssl = false;
  w->host[0] = '\0'; w->path[0] = '\0';
  if (uri == NULL) return;
  String s = String(uri);
  if (s.startsWith("wss://")) { w->use_ssl = true; s = s.substring(6); w->port = 443; }
  else if (s.startsWith("ws://")) { s = s.substring(5); }

  int slash = s.indexOf('/');
  String hostport = (slash == -1) ? s : s.substring(0, slash);
  String path = (slash == -1) ? String("/") : s.substring(slash);
  int colon = hostport.indexOf(':');
  String host = (colon == -1) ? hostport : hostport.substring(0, colon);
  if (colon != -1) {
    w->port = hostport.substring(colon + 1).toInt();
  }
  host.toCharArray(w->host, sizeof(w->host));
  path.toCharArray(w->path, sizeof(w->path));
}

// We keep a single static wrapper instance in this shim to avoid dynamic
// allocation complications across different toolchains. This should be
// sufficient for typical SensESP usage which instantiates a single
// websocket client.
static esp_websocket_client_wrapper_t global_ws_instance;

esp_websocket_client_handle_t esp_websocket_client_init(const esp_websocket_client_config_t* cfg) {
  esp_websocket_client_wrapper_t* w = &global_ws_instance;
  // Re-initialize fields without memset-ing the whole struct which would
  // clobber C++ object internals (WebSocketsClient) and lead to crashes.
  w->ws = WebSocketsClient();
  w->host[0] = '\0';
  w->path[0] = '\0';
  w->extra_headers[0] = '\0';
  w->port = 0;
  w->use_ssl = false;
  w->handler_count = 0;
  w->generation++;          // invalidate any stale loop lambdas from a previous start()
  parse_ws_uri(cfg ? cfg->uri : NULL, w);
  // Copy extra headers from config (e.g. Authorization: Bearer <token>)
  if (cfg && cfg->headers && cfg->headers[0] != '\0') {
    strncpy(w->extra_headers, cfg->headers, sizeof(w->extra_headers) - 1);
    w->extra_headers[sizeof(w->extra_headers) - 1] = '\0';
  }
  return (esp_websocket_client_handle_t)w;
}

esp_err_t esp_websocket_register_events(esp_websocket_client_handle_t client,
                                       int event, void (*cb)(void*, esp_event_base_t, int32_t, void*),
                                       void* arg) {
  esp_websocket_client_wrapper_t* w = (esp_websocket_client_wrapper_t*)client;
  if (!w || !cb) return ESP_OK;
  if (w->handler_count < (int)(sizeof(w->handlers)/sizeof(w->handlers[0]))) {
    w->handlers[w->handler_count++] = {event, cb, arg};
  }
  return ESP_OK;
}

static void ws_event_cb(WStype_t type, uint8_t* payload, size_t length) {
  // find the active wrapper by using a global pointer since we only create a
  // single client in this shim.
  extern esp_websocket_client_wrapper_t* global_ws_wrapper;
  esp_websocket_client_wrapper_t* w = global_ws_wrapper;
  if (!w) return;
  switch (type) {
    case WStype_CONNECTED:
      call_registered(w, WEBSOCKET_EVENT_CONNECTED, NULL);
      break;
    case WStype_DISCONNECTED:
      call_registered(w, WEBSOCKET_EVENT_DISCONNECTED, NULL);
      break;
    case WStype_TEXT: {
      static esp_websocket_event_data_t ev;
      ev.op_code = 0x01; // text
      ev.data_ptr = (const char*)payload;
      ev.data_len = length;
      call_registered(w, WEBSOCKET_EVENT_DATA, &ev);
      break;
    }
    case WStype_ERROR:
      call_registered(w, WEBSOCKET_EVENT_ERROR, NULL);
      break;
    default:
      break;
  }
}

esp_websocket_client_wrapper_t* global_ws_wrapper = nullptr;

esp_err_t esp_websocket_client_start(esp_websocket_client_handle_t client) {
  esp_websocket_client_wrapper_t* w = (esp_websocket_client_wrapper_t*)client;
  if (!w) return ESP_OK;
  Serial.printf("[esp_websocket] connecting to %s:%u%s\n", w->host, w->port, w->path);
  global_ws_wrapper = w;
  // Set Authorization (and any other extra) headers before the WS handshake.
  // Trim any trailing \r\n in-place on the persistent w->extra_headers buffer
  // (NOT a local copy) because setExtraHeaders() only stores a pointer.
  // A local/stack buffer would be freed after this function returns, leaving
  // a dangling pointer that gets dereferenced during the TCP handshake.
  if (w->extra_headers[0] != '\0') {
    int len = (int)strlen(w->extra_headers);
    while (len > 0 && (w->extra_headers[len - 1] == '\r' || w->extra_headers[len - 1] == '\n')) {
      w->extra_headers[--len] = '\0';
    }
    Serial.printf("[esp_websocket] setting extra headers: %s\n", w->extra_headers);
    w->ws.setExtraHeaders(w->extra_headers);
  }
  if (w->use_ssl) {
    // Use TLS-enabled begin when connecting to wss://
    w->ws.beginSSL(w->host, w->port, w->path);
  } else {
    w->ws.begin(w->host, w->port, w->path);
  }
  w->ws.onEvent(ws_event_cb);
  // Schedule the loop to run periodically on the SensESP event loop.
  // Capture the current generation — if it changes (due to destroy/reinit)
  // the lambda self-terminates, preventing multiple concurrent loopers.
  uint32_t my_gen = w->generation;
  auto loop_fn = std::make_shared<std::function<void()>>();
  *loop_fn = [w, loop_fn, my_gen]() {
    if (w->generation != my_gen) {
      // A new init/destroy has occurred; stop this lambda.
      return;
    }
    w->ws.loop();
    ::sensesp::event_loop()->onDelay(10, [loop_fn]() { (*loop_fn)(); });
  };
  ::sensesp::event_loop()->onDelay(10, [loop_fn]() { (*loop_fn)(); });
  return ESP_OK;
}

esp_err_t esp_websocket_client_stop(esp_websocket_client_handle_t client) {
  esp_websocket_client_wrapper_t* w = (esp_websocket_client_wrapper_t*)client;
  if (!w) return ESP_OK;
  w->ws.disconnect();
  return ESP_OK;
}

esp_err_t esp_websocket_client_close(esp_websocket_client_handle_t client, int timeout_ms) {
  esp_websocket_client_wrapper_t* w = (esp_websocket_client_wrapper_t*)client;
  if (!w) return ESP_OK;
  (void)timeout_ms;
  w->ws.disconnect();
  return ESP_OK;
}

esp_err_t esp_websocket_client_destroy(esp_websocket_client_handle_t client) {
  esp_websocket_client_wrapper_t* w = (esp_websocket_client_wrapper_t*)client;
  if (!w) return ESP_OK;
  w->ws.disconnect();
  // Reinitialize members without memset to avoid corrupting C++ internals.
  w->ws = WebSocketsClient();
  w->host[0] = '\0';
  w->path[0] = '\0';
  w->extra_headers[0] = '\0';
  w->port = 0;
  w->use_ssl = false;
  w->handler_count = 0;
  w->generation++;          // invalidate any running loop lambdas
  global_ws_wrapper = nullptr;
  return ESP_OK;
}

esp_err_t esp_websocket_client_send_text(esp_websocket_client_handle_t client, const char* text, size_t len, int timeout_ms) {
  esp_websocket_client_wrapper_t* w = (esp_websocket_client_wrapper_t*)client;
  if (!w || !text) return ESP_OK;
  // WebSocketsClient expects a null-terminated string for sendTXT
  size_t to_send = len;
  if (text[len - 1] != '\0') {
    char* buf = (char*)malloc(len + 1);
    if (!buf) return ESP_OK;
    memcpy(buf, text, len);
    buf[len] = '\0';
    w->ws.sendTXT(buf);
    free(buf);
  } else {
    w->ws.sendTXT(text);
  }
  (void)timeout_ms;
  return ESP_OK;
}
