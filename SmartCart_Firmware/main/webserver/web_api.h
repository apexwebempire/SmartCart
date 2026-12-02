
#ifndef WEB_API_H
#define WEB_API_H

#include "esp_err.h"
#include "esp_http_server.h"

esp_err_t web_api_register_handlers(httpd_handle_t server);

#endif
