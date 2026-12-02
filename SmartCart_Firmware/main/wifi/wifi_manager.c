
#include <string.h>
#include <stdbool.h>

#include "wifi_manager.h"
#include "web_api.h"

#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_http_server.h"
#include "esp_log.h"

#define WIFI_SSID       "SmartCart_AP"
#define WIFI_PASSWORD   "SmartCart123"
#define WIFI_CHANNEL    1
#define MAX_CONNECTIONS 4

static const char *TAG = "SMARTCART_WIFI";

static httpd_handle_t server = NULL;
static esp_netif_t *ap_netif = NULL;
static bool wifi_driver_initialized = false;
static bool wifi_started = false;
static bool wifi_manager_initialized = false;

static esp_err_t wifi_manager_cleanup(void)
{
    esp_err_t first_error = ESP_OK;
    esp_err_t err;

    if (server != NULL) {
        err = httpd_stop(server);
        if (err == ESP_OK) {
            server = NULL;
        } else {
            ESP_LOGE(TAG, "HTTP server cleanup failed: %s",
                     esp_err_to_name(err));
            first_error = err;
        }
    }

    if (wifi_started) {
        err = esp_wifi_stop();
        if (err == ESP_OK || err == ESP_ERR_WIFI_NOT_INIT) {
            wifi_started = false;
        } else {
            ESP_LOGE(TAG, "Wi-Fi stop during cleanup failed: %s",
                     esp_err_to_name(err));
            if (first_error == ESP_OK) {
                first_error = err;
            }
        }
    }

    if (wifi_driver_initialized && !wifi_started) {
        err = esp_wifi_deinit();
        if (err == ESP_OK || err == ESP_ERR_WIFI_NOT_INIT) {
            wifi_driver_initialized = false;
        } else {
            ESP_LOGE(TAG, "Wi-Fi driver cleanup failed: %s",
                     esp_err_to_name(err));
            if (first_error == ESP_OK) {
                first_error = err;
            }
        }
    }

    if (ap_netif != NULL && !wifi_driver_initialized &&
        !wifi_started && server == NULL) {
        esp_netif_destroy_default_wifi(ap_netif);
        ap_netif = NULL;
    }

    if (server == NULL && !wifi_started &&
        !wifi_driver_initialized && ap_netif == NULL) {
        wifi_manager_initialized = false;
    }

    return first_error;
}


/* =========================================================
   SMARTCART SHOPPING DASHBOARD
   ========================================================= */

static const char index_html[] =

"<!DOCTYPE html>"
"<html lang='en'>"

"<head>"
"<meta charset='UTF-8'>"
"<meta name='viewport' content='width=device-width, initial-scale=1'>"
"<title>SmartCart Dashboard</title>"

"<style>"

"*{box-sizing:border-box;}"

"body{"
"margin:0;"
"font-family:Arial,sans-serif;"
"background:#f3f6fa;"
"color:#263445;"
"}"

"header{"
"background:#123b65;"
"color:white;"
"padding:20px 25px;"
"}"

"header h1{"
"margin:0;"
"font-size:26px;"
"}"

"header p{"
"margin:6px 0 0;"
"color:#d5e5f5;"
"}"

".container{"
"max-width:1050px;"
"margin:25px auto;"
"padding:0 16px;"
"}"

".status{"
"background:white;"
"padding:15px 20px;"
"border-radius:10px;"
"margin-bottom:20px;"
"display:flex;"
"justify-content:space-between;"
"}"

".online{"
"color:#16834a;"
"font-weight:bold;"
"}"

".offline{"
"color:#c0392b;"
"font-weight:bold;"
"}"

".card{"
"background:white;"
"padding:20px;"
"border-radius:12px;"
"margin-bottom:20px;"
"box-shadow:0 2px 8px rgba(0,0,0,.06);"
"}"

"h2{"
"font-size:20px;"
"margin-top:0;"
"}"

"table{"
"width:100%;"
"border-collapse:collapse;"
"}"

"th,td{"
"text-align:left;"
"padding:12px 8px;"
"border-bottom:1px solid #e7edf3;"
"}"

"th{"
"color:#64748b;"
"font-size:13px;"
"}"

".total{"
"font-size:24px;"
"font-weight:bold;"
"color:#123b65;"
"}"

"button{"
"border:0;"
"border-radius:6px;"
"padding:10px 14px;"
"cursor:pointer;"
"font-weight:bold;"
"}"

".remove{"
"background:#fee2e2;"
"color:#b42318;"
"}"

".clear{"
"background:#b42318;"
"color:white;"
"}"

".refresh{"
"background:#e3efff;"
"color:#123b65;"
"}"

".empty{"
"text-align:center;"
"padding:25px;"
"color:#718096;"
"}"

".actions{"
"display:flex;"
"gap:10px;"
"flex-wrap:wrap;"
"margin-top:18px;"
"}"

"#message{"
"margin-top:12px;"
"color:#64748b;"
"font-size:14px;"
"}"

"@media(max-width:600px){"
"header{padding:18px;}"
"th,td{padding:9px 5px;font-size:12px;}"
".card{padding:14px;}"
"}"

"</style>"
"</head>"

"<body>"

"<header>"
"<h1>SmartCart</h1>"
"<p>Autonomous Shopping Cart Management</p>"
"</header>"

"<main class='container'>"

"<section class='status'>"
"<span>System connection</span>"
"<span id='connection' class='offline'>Checking...</span>"
"</section>"

"<section class='card'>"
"<h2>Obstacle Sensors</h2>"
"<p>Front: <strong id='sensor-front'>Loading...</strong> cm</p>"
"<p>Left: <strong id='sensor-left'>Loading...</strong> cm</p>"
"<p>Right: <strong id='sensor-right'>Loading...</strong> cm</p>"
"<button class='refresh' onclick='loadSensors()'>Refresh Sensors</button>"
"</section>"
"<section class='card'>"
"<h2>UWB Tag Range</h2>"
"<p>Anchor 1 distance: <strong id='uwb-distance'>Loading...</strong></p>"
"<p>Last update: <strong id='uwb-age'>Loading...</strong></p>"
"<p>Anchor 2 distance: <strong id='uwb2-distance'>Loading...</strong></p>"
"<p>Last update: <strong id='uwb2-age'>Loading...</strong></p>"
"<p>Tag position: <strong id='uwb-position'>Waiting for both anchors</strong></p>"
"</section>"
"<section class='card'>"

"<h2>Shopping Cart</h2>"

"<table>"

"<thead>"
"<tr>"
"<th>Product</th>"
"<th>Price</th>"
"<th>Qty</th>"
"<th>Action</th>"
"</tr>"
"</thead>"

"<tbody id='cart-items'>"
"<tr>"
"<td colspan='4' class='empty'>Loading cart...</td>"
"</tr>"
"</tbody>"

"</table>"

"<div class='actions'>"
"<button class='refresh' onclick='loadCart()'>Refresh Cart</button>"
"<button class='clear' onclick='clearCart()'>Clear Cart</button>"
"</div>"

"<p id='message'></p>"

"<hr style='border:0;border-top:1px solid #e7edf3;margin:20px 0;'>"

"<p>Total Items: <strong id='item-count'>0</strong></p>"

"<p>Total Amount</p>"

"<div class='total' id='cart-total'>0.00</div>"

"</section>"

"<section class='card'>"

"<h2>Shopping Instructions</h2>"

"<p>"
"Scan a product barcode using the GM65 scanner "
"to add it to your shopping cart."
"</p>"

"<p>"
"The cart will update automatically when products are scanned."
"</p>"

"</section>"

"</main>"

"<script>"

/* Check ESP32 connection */

"async function checkStatus(){"

"try{"

"const response=await fetch('/api/status');"

"if(!response.ok){"
"throw new Error('Status request failed');"
"}"

"const data=await response.json();"

"const el=document.getElementById('connection');"

"el.textContent=data.status.toUpperCase();"

"el.className='online';"

"}catch(error){"

"const el=document.getElementById('connection');"

"el.textContent='OFFLINE';"

"el.className='offline';"

"}"

"}"


/* Load ultrasonic sensor readings */
"async function loadSensors(){"
"try{"
"const response=await fetch('/api/sensors');"
"if(!response.ok){throw new Error('Sensor request failed');}"
"const data=await response.json();"
"for(const side of ['front','left','right']){"
"const value=data[side+'_cm'];"
"document.getElementById('sensor-'+side).textContent=value===null?'Unavailable':Number(value).toFixed(1);"
"}"
"}catch(error){"
"for(const side of ['front','left','right']){document.getElementById('sensor-'+side).textContent='Unavailable';}"
"}"
"}"
/* Load latest UWB distance and reading age. */
"async function loadUwb(){"
"try{"
"const response=await fetch('/api/uwb');"
"if(!response.ok){throw new Error('UWB request failed');}"
"const data=await response.json();"
"for(const anchor of data.anchors){"
"const suffix=anchor.id===1?'':'2';"
"const distance=document.getElementById('uwb'+suffix+'-distance');"
"const age=document.getElementById('uwb'+suffix+'-age');"
"if(!anchor.enabled){distance.textContent=anchor.detected?'Radio found; ranging pending':'Not detected';age.textContent='—';continue;}"
"if(anchor.distance_cm===null){distance.textContent='Waiting for range';age.textContent='No reading yet';continue;}"
"distance.textContent=Number(anchor.distance_cm).toFixed(0)+' cm';"
"age.textContent=anchor.age_ms<1000?'just now':(Number(anchor.age_ms)/1000).toFixed(1)+' s ago';"
"}"
"const position=document.getElementById('uwb-position');"
"if(data.position){position.textContent='forward '+Number(data.position.forward_cm).toFixed(1)+' cm, lateral '+Number(data.position.lateral_cm).toFixed(1)+' cm';}"
"else{position.textContent='Waiting for a fresh pair from both anchors';}"
"}catch(error){"
"document.getElementById('uwb-distance').textContent='Unavailable';"
"document.getElementById('uwb-age').textContent='Unavailable';"
"document.getElementById('uwb2-distance').textContent='Unavailable';"
"document.getElementById('uwb2-age').textContent='Unavailable';"
"document.getElementById('uwb-position').textContent='Unavailable';"
"}"
"}"
/* Load shopping cart */

"async function loadCart(){"

"const message=document.getElementById('message');"

"try{"

"const response=await fetch('/api/cart');"

"if(!response.ok){"
"throw new Error('Could not load cart');"
"}"

"const data=await response.json();"

"const tbody=document.getElementById('cart-items');"

"tbody.innerHTML='';"

"if(!data.items||data.items.length===0){"

"tbody.innerHTML="
"'<tr><td colspan=\"4\" class=\"empty\">Your cart is empty</td></tr>';"

"}else{"

"data.items.forEach(item=>{"

"const row=document.createElement('tr');"

"const name=document.createElement('td');"
"name.textContent=item.name;"

"const price=document.createElement('td');"
"price.textContent=Number(item.price).toFixed(2);"

"const quantity=document.createElement('td');"
"quantity.textContent=item.quantity;"

"const action=document.createElement('td');"

"const button=document.createElement('button');"

"button.textContent='Remove';"
"button.className='remove';"

"button.onclick=()=>removeProduct(item.barcode);"

"action.appendChild(button);"

"row.append(name,price,quantity,action);"

"tbody.appendChild(row);"

"});"

"}"

"document.getElementById('item-count').textContent=data.item_count;"

"document.getElementById('cart-total').textContent="
"Number(data.total).toFixed(2);"

"message.textContent='Cart updated successfully.';"

"}catch(error){"

"message.textContent='Unable to retrieve cart. Please try again.';"

"console.error(error);"

"}"

"}"


/* Remove one product quantity */

"async function removeProduct(barcode){"

"try{"

"const response=await fetch("
"'/api/cart/remove?barcode='+encodeURIComponent(barcode),"
"{method:'POST'}"
");"

"if(!response.ok){"
"throw new Error('Remove operation failed');"
"}"

"await loadCart();"

"}catch(error){"

"document.getElementById('message').textContent="
"'Could not remove product.';"

"}"

"}"


/* Clear the shopping cart */

"async function clearCart(){"

"if(!confirm('Are you sure you want to clear the entire cart?')){"
"return;"
"}"

"try{"

"const response=await fetch("
"'/api/cart/clear',"
"{method:'POST'}"
");"

"if(!response.ok){"
"throw new Error('Clear operation failed');"
"}"

"await loadCart();"

"}catch(error){"

"document.getElementById('message').textContent="
"'Could not clear cart.';"

"}"

"}"


/* Start dashboard updates */

"checkStatus();"

"loadCart();"
"loadSensors();"
"loadUwb();"

"setInterval(checkStatus,5000);"

"setInterval(loadCart,3000);"
"setInterval(loadSensors,5000);"
"setInterval(loadUwb,1000);"

"</script>"

"</body>"

"</html>";


/* =========================================================
   WEBPAGE ROOT HANDLER
   ========================================================= */

static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");

    return httpd_resp_send(
        req,
        index_html,
        HTTPD_RESP_USE_STRLEN
    );
}


/* =========================================================
   START HTTP SERVER AND REGISTER API
   ========================================================= */

esp_err_t wifi_manager_start_webserver(void)
{
    if (server != NULL) {
        return ESP_OK;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();

    config.server_port = 80;
    config.max_uri_handlers = 16;

    esp_err_t err = httpd_start(&server, &config);

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "HTTP server failed: %s",
            esp_err_to_name(err)
        );

        return err;
    }

    /* Register main webpage */

    httpd_uri_t root_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = root_handler,
        .user_ctx = NULL
    };

    err = httpd_register_uri_handler(server, &root_uri);

    if (err != ESP_OK) {

        ESP_LOGE(TAG, "Root webpage registration failed");

        httpd_stop(server);
        server = NULL;

        return err;
    }

    /* Register SmartCart API endpoints */

    err = web_api_register_handlers(server);

    if (err != ESP_OK) {

        ESP_LOGE(TAG, "Web API registration failed");

        httpd_stop(server);
        server = NULL;

        return err;
    }

    ESP_LOGI(TAG, "Web server and API started");

    ESP_LOGI(TAG, "Webpage: http://192.168.4.1");

    ESP_LOGI(TAG, "API: http://192.168.4.1/api/status");

    return ESP_OK;
}


/* =========================================================
   INITIALIZE ESP32 WI-FI ACCESS POINT
   ========================================================= */

esp_err_t wifi_manager_init(void)
{
    if (wifi_manager_initialized) {
        return ESP_OK;
    }

    esp_err_t err = ESP_OK;
    esp_err_t cleanup_err;

    /* Retry cleanup if a previous startup attempt left owned state behind. */
    if (server != NULL || wifi_started ||
        wifi_driver_initialized || ap_netif != NULL) {
        err = wifi_manager_cleanup();
        if (err != ESP_OK) {
            return err;
        }
    }

    /* Initialize NVS. */
    err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        err = nvs_flash_erase();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "NVS erase failed: %s",
                     esp_err_to_name(err));
            goto fail;
        }
        err = nvs_flash_init();
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS initialization failed: %s",
                 esp_err_to_name(err));
        goto fail;
    }

    /* These services are shared globally; keep them initialized. */
    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Network interface initialization failed: %s",
                 esp_err_to_name(err));
        goto fail;
    }

    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Event loop initialization failed: %s",
                 esp_err_to_name(err));
        goto fail;
    }

    ap_netif = esp_netif_create_default_wifi_ap();
    if (ap_netif == NULL) {
        ESP_LOGE(TAG, "Failed to create Wi-Fi AP interface");
        err = ESP_FAIL;
        goto fail;
    }

    wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&init_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi initialization failed: %s",
                 esp_err_to_name(err));
        goto fail;
    }
    wifi_driver_initialized = true;

    wifi_config_t wifi_config = {0};
    memcpy(wifi_config.ap.ssid, WIFI_SSID, sizeof(WIFI_SSID));
    memcpy(wifi_config.ap.password, WIFI_PASSWORD,
           sizeof(WIFI_PASSWORD));
    wifi_config.ap.ssid_len = strlen(WIFI_SSID);
    wifi_config.ap.channel = WIFI_CHANNEL;
    wifi_config.ap.max_connection = MAX_CONNECTIONS;
    wifi_config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_config.ap.pmf_cfg.required = false;

    err = esp_wifi_set_mode(WIFI_MODE_AP);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Setting Wi-Fi mode failed: %s",
                 esp_err_to_name(err));
        goto fail;
    }

    err = esp_wifi_set_config(WIFI_IF_AP, &wifi_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi configuration failed: %s",
                 esp_err_to_name(err));
        goto fail;
    }

    err = esp_wifi_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi start failed: %s",
                 esp_err_to_name(err));
        goto fail;
    }
    wifi_started = true;

    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, "SMARTCART WI-FI STARTED");
    ESP_LOGI(TAG, "SSID: %s", WIFI_SSID);
    ESP_LOGI(TAG, "IP Address: http://192.168.4.1");
    ESP_LOGI(TAG, "================================");

    err = wifi_manager_start_webserver();
    if (err != ESP_OK) {
        goto fail;
    }

    wifi_manager_initialized = true;
    return ESP_OK;

fail:
    cleanup_err = wifi_manager_cleanup();
    if (cleanup_err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi startup cleanup incomplete: %s",
                 esp_err_to_name(cleanup_err));
    }
    return err;
}
