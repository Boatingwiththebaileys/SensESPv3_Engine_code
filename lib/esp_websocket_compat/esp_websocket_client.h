#ifndef ESP_WEBSOCKET_CLIENT_COMPAT_H
#define ESP_WEBSOCKET_CLIENT_COMPAT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Minimal compatibility layer for esp_websocket_client.h used by SensESP
   This file provides type definitions and no-op functions so SensESP can
   compile under Arduino-based PlatformIO builds that do not provide the
   IDF `esp_websocket_client` component.

   NOTE: This is a compile-time shim only. It does not implement full
   websocket functionality. If you need working websockets, replace this
   shim with the real IDF component or a proper wrapper that maps the
   required functions to another websocket implementation.
*/

typedef const char* esp_event_base_t; /* placeholder */

typedef void* esp_websocket_client_handle_t;

typedef struct {
  const char* uri;
  const char* headers;
} esp_websocket_client_config_t;

/* Opaque wrapper for the Arduino WebSockets client implementation. */
typedef struct esp_websocket_client_wrapper_t esp_websocket_client_wrapper_t;

typedef struct {
  int op_code;      /* 0x01 text */
  const char* data_ptr;
  size_t data_len;
} esp_websocket_event_data_t;

/* Event id constants used by SensESP. Values are arbitrary but stable. */
enum {
  WEBSOCKET_EVENT_ANY = -1,
  WEBSOCKET_EVENT_CONNECTED = 0,
  WEBSOCKET_EVENT_DISCONNECTED = 1,
  WEBSOCKET_EVENT_DATA = 2,
  WEBSOCKET_EVENT_ERROR = 3
};

typedef int esp_err_t;
#define ESP_OK 0

/* Minimal function prototypes used by SensESP */
esp_websocket_client_handle_t esp_websocket_client_init(const esp_websocket_client_config_t* cfg);
esp_err_t esp_websocket_register_events(esp_websocket_client_handle_t client,
                                       int event, void (*cb)(void*, esp_event_base_t, int32_t, void*),
                                       void* arg);
esp_err_t esp_websocket_client_start(esp_websocket_client_handle_t client);
esp_err_t esp_websocket_client_stop(esp_websocket_client_handle_t client);
esp_err_t esp_websocket_client_close(esp_websocket_client_handle_t client, int timeout_ms);
esp_err_t esp_websocket_client_destroy(esp_websocket_client_handle_t client);
esp_err_t esp_websocket_client_send_text(esp_websocket_client_handle_t client, const char* text, size_t len, int timeout_ms);

#ifdef __cplusplus
}
#endif

#endif // ESP_WEBSOCKET_CLIENT_COMPAT_H
