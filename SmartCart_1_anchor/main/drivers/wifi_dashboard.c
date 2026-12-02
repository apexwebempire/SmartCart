#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "esp_check.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "wifi_dashboard.h"
#include "product_catalog.h"

#define DASHBOARD_AP_SSID "SmartCart-Setup"
#define DASHBOARD_AP_PASSWORD "cartsetup5"

static const char *TAG = "wifi_dashboard";
static httpd_handle_t server;
static portMUX_TYPE snapshot_lock = portMUX_INITIALIZER_UNLOCKED;
static bool mcp_ready;
static bool sd_ready;
static bool gm65_ready;
static bool sensor_valid[WIFI_DASHBOARD_SENSOR_COUNT];
static uint32_t sensor_cm[WIFI_DASHBOARD_SENSOR_COUNT];
static bool uwb_radio_ready;
static bool uwb_ranging;
static bool uwb_distance_valid;
static uint32_t uwb_distance_cm;

static esp_err_t index_handler(httpd_req_t *req)
{
    static const char page[] =
        "<!doctype html><html lang='en'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1,viewport-fit=cover'>"
        "<meta name='theme-color' content='#f3f7f4'><title>SmartCart | Live Cart</title><style>"
        ":root{color-scheme:light;--ink:#172923;--muted:#6c7d75;--green:#126b4e;--green2:#1b8b64;--mint:#e6f5ed;--paper:#fff;--line:#e9efeb;--bg:#f3f7f4;--amber:#9b6209;--amberbg:#fff5df;--red:#a44336}"
        "*{box-sizing:border-box}body{margin:0;background:radial-gradient(ellipse at 15% 0%,#e7f5ed 0,transparent 36%),var(--bg);color:var(--ink);font:15px/1.45 system-ui,-apple-system,BlinkMacSystemFont,'Segoe UI',sans-serif;min-height:100vh}"
        ".wrap{width:min(100% - 32px,720px);margin:0 auto;padding:26px 0 34px}.top{display:flex;align-items:center;justify-content:space-between;margin:0 2px 22px}.brand{display:flex;align-items:center;gap:11px;font-size:20px;font-weight:780;letter-spacing:-.5px}.mark{display:grid;place-items:center;width:40px;height:40px;border-radius:14px;background:var(--green);color:white;font-size:15px;letter-spacing:-1px;box-shadow:0 5px 14px #126b4e30}.live{display:flex;align-items:center;gap:7px;border:1px solid #d8e8de;background:#f8fcf9;color:var(--green);padding:7px 11px;border-radius:99px;font-size:11px;font-weight:750;letter-spacing:.7px}.dot{width:7px;height:7px;border-radius:50%;background:#20a56e;box-shadow:0 0 0 3px #20a56e20}.hero{background:linear-gradient(125deg,#10583f,#167852 68%,#26916b);color:white;border-radius:24px;padding:23px 24px;margin-bottom:16px;box-shadow:0 12px 26px #145b4022;position:relative;overflow:hidden}.hero:after{content:'';position:absolute;width:190px;height:190px;border:1px solid #ffffff20;border-radius:50%;right:-75px;top:-96px;box-shadow:0 0 0 22px #ffffff09,0 0 0 44px #ffffff07}.eyebrow{font-size:11px;text-transform:uppercase;letter-spacing:1.35px;color:#c9e9d8;font-weight:700}.hero h1{font-size:26px;line-height:1.13;letter-spacing:-.8px;margin:7px 0 6px}.hero p{color:#d8eee2;margin:0;font-size:13px;max-width:440px}.grid{display:grid;grid-template-columns:1fr 1fr;gap:12px}.card{background:var(--paper);border:1px solid #e8eee9;border-radius:20px;padding:18px;box-shadow:0 4px 14px #173b2a0a}.sensors{grid-column:1/-1}.heading{display:flex;align-items:center;justify-content:space-between;gap:10px;margin-bottom:14px}.heading h2{font-size:15px;letter-spacing:-.2px;margin:0}.sub{color:var(--muted);font-size:12px}.sensor-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:9px}.sensor{min-width:0;border-radius:15px;background:#f7faf8;padding:12px 13px;border:1px solid #edf2ee}.sensor-label{display:flex;align-items:center;gap:6px;color:var(--muted);font-size:11px;font-weight:700;text-transform:uppercase;letter-spacing:.65px}.sensor-value{font-size:20px;font-weight:760;letter-spacing:-.55px;margin-top:7px;white-space:nowrap}.sensor-value small{font-size:12px;font-weight:600;color:var(--muted);letter-spacing:0}.sensor.bad .sensor-value{color:var(--amber)}.sensor.bad{background:var(--amberbg);border-color:#f2e2bc}.sensor.bad .sensor-value small{color:var(--amber)}.s-dot{width:7px;height:7px;border-radius:50%;background:#25a66e}.sensor.bad .s-dot{background:#d69423}.systems{grid-column:1/-1}.chips{display:flex;flex-wrap:wrap;gap:8px}.chip{display:inline-flex;align-items:center;gap:7px;padding:7px 10px;border:1px solid var(--line);border-radius:99px;background:#fafcfb;color:#52635b;font-size:11px;font-weight:650}.chip i{width:7px;height:7px;border-radius:50%;background:#b8c5be}.chip.ok{color:#176548;background:#eff8f2;border-color:#dcefe3}.chip.ok i{background:#21a36b}.chip.warn{color:var(--amber);background:#fff8e9;border-color:#f1e3c2}.chip.warn i{background:#d69423}.cart{grid-column:1/-1;padding:0;overflow:hidden}.cart-head{padding:18px 19px 14px;border-bottom:1px solid var(--line)}.cart-title{display:flex;justify-content:space-between;align-items:center}.cart-title h2{margin:0;font-size:16px}.count{border-radius:99px;background:var(--mint);color:var(--green);padding:4px 9px;font-weight:750;font-size:11px}.cart-body{padding:0 19px}.empty{padding:22px 0;color:var(--muted);font-size:13px}.item{display:flex;align-items:center;justify-content:space-between;gap:14px;padding:14px 0;border-bottom:1px solid var(--line)}.item:last-child{border-bottom:0}.item-main{min-width:0}.item-name{font-size:14px;font-weight:650;overflow-wrap:anywhere}.item-qty{font-size:12px;color:var(--muted);margin-top:2px}.item-price{font-size:14px;font-weight:680;white-space:nowrap}.cart-foot{margin:2px 19px 0;padding:15px 0 17px;border-top:1px solid var(--line)}.totalrow{display:flex;justify-content:space-between;align-items:center}.total-label{font-size:13px;color:var(--muted);font-weight:650}.total{font-size:24px;font-weight:800;letter-spacing:-.7px;color:var(--green)}.note{font-size:11px;color:var(--muted);margin:8px 0 0}.footer{text-align:center;color:#78877f;font-size:11px;line-height:1.65;padding:15px 12px 0}.footer strong{color:#56675e}.offline{color:var(--red)!important;background:#fff0ed!important;border-color:#f3d7d2!important}.hidden{display:none!important}"
        "@media(max-width:480px){.wrap{width:min(100% - 22px,720px);padding-top:16px}.top{margin-bottom:15px}.hero{padding:20px;border-radius:20px}.hero h1{font-size:23px}.card{padding:15px;border-radius:17px}.sensor-grid{gap:7px}.sensor{padding:10px 9px}.sensor-label{font-size:10px;gap:4px}.sensor-value{font-size:18px}.cart{padding:0}.cart-head{padding:16px 15px 12px}.cart-body{padding:0 15px}.cart-foot{margin-left:15px;margin-right:15px}.item-name{font-size:13px}}@media(max-width:360px){.sensor-label{letter-spacing:.25px}.sensor-value{font-size:16px}.live{font-size:10px;padding:6px 8px}}"
        "</style></head><body><main class='wrap'><header class='top'><div class='brand'><span class='mark'>SC</span><span>SmartCart</span></div><div class='live' id='connection'><i class='dot'></i><span>LIVE CART</span></div></header>"
        "<section class='hero'><div class='eyebrow'>Your cart at a glance</div><h1>Shopping made simple.</h1><p>Scan a product and it will appear here automatically.</p></section>"
        "<div class='grid'><section class='card sensors'><div class='heading'><h2>Nearby sensors</h2><span class='sub'>Live readings</span></div><div class='sensor-grid'>"
        "<article class='sensor' id='sensor0'><div class='sensor-label'><i class='s-dot'></i>Front</div><div class='sensor-value' id='reading0'>—</div></article>"
        "<article class='sensor' id='sensor1'><div class='sensor-label'><i class='s-dot'></i>Left</div><div class='sensor-value' id='reading1'>—</div></article>"
        "<article class='sensor' id='sensor2'><div class='sensor-label'><i class='s-dot'></i>Right</div><div class='sensor-value' id='reading2'>—</div></article></div></section>"
        "<section class='card systems'><div class='heading'><h2>Cart systems</h2><span class='sub'>Connection status</span></div><div class='chips'>"
        "<span class='chip' id='mcp'><i></i>MCP23017</span><span class='chip' id='sd'><i></i>MicroSD</span><span class='chip' id='scanner'><i></i>Barcode reader</span><span class='chip warn'><i></i>Motors stopped</span><span class='chip warn' id='uwb'><i></i>UWB waiting</span></div></section>"
        "<section class='card cart'><div class='cart-head'><div class='cart-title'><h2>Cart review</h2><span class='count' id='count'>0 ITEMS</span></div><div class='sub' id='cartState' style='margin-top:5px'>Loading your cart...</div></div><div class='cart-body' id='items'><div class='empty'>Connecting to your cart…</div></div>"
        "<div class='cart-foot'><div class='totalrow'><span class='total-label'>Estimated total</span><span class='total' id='total'>$0.00</span></div><p class='note'>Review only. No payment or cart changes happen on this page.</p></div></section></div>"
        "<footer class='footer'><strong>SmartCart is ready to scan.</strong><br>Motors have no web control · UWB starts only after phone setup</footer></main>"
        "<script>const names=['Front','Left','Right'];function money(n){return '$'+(n/100).toFixed(2)}function setChip(id,value,good){let e=document.getElementById(id);e.className='chip '+(good?'ok':'warn');e.lastChild.textContent=' '+value;}"
        "async function refresh(){try{let r=await fetch('/api/status',{cache:'no-store'});if(!r.ok)throw Error();let d=await r.json();document.getElementById('connection').classList.remove('offline');"
        "d.sensors.forEach((s,i)=>{let box=document.getElementById('sensor'+i),value=document.getElementById('reading'+i);box.classList.toggle('bad',!s.valid);value.textContent=s.valid?s.cm+' cm':'No reading';});"
        "setChip('mcp','MCP23017 · '+d.mcp23017,d.mcp23017==='ready');setChip('sd','MicroSD · '+d.microsd,d.microsd==='mounted');setChip('scanner','Barcode reader · '+d.gm65,d.gm65==='running');let u=d.uwb;let label=u.distance_valid?'UWB · '+u.distance_cm+' cm':u.ranging?'UWB · ranging':u.radio_ready?'UWB · waiting for phone':'UWB · unavailable';setChip('uwb',label,u.distance_valid);}catch(e){document.getElementById('connection').classList.add('offline');document.getElementById('connection').lastElementChild.textContent='CART OFFLINE';}}"
        "async function refreshCart(){let state=document.getElementById('cartState'),list=document.getElementById('items'),total=document.getElementById('total'),count=document.getElementById('count');try{let r=await fetch('/api/cart',{cache:'no-store'});if(!r.ok)throw Error();let c=await r.json();list.replaceChildren();"
        "if(!c.catalog_ready){state.textContent='Product catalogue unavailable';count.textContent='UNAVAILABLE';total.textContent='—';return;}let units=c.products.reduce((n,p)=>n+p.quantity,0);count.textContent=units+' '+(units===1?'ITEM':'ITEMS');"
        "if(!c.products.length){state.textContent='Your cart is waiting for its first scan';let empty=document.createElement('div');empty.className='empty';empty.textContent='Scan a barcode to add a product.';list.append(empty);total.textContent=money(c.total_minor);return;}state.textContent='Updates automatically after product scans';"
        "for(const p of c.products){let row=document.createElement('div');row.className='item';let main=document.createElement('div');main.className='item-main';let name=document.createElement('div');name.className='item-name';name.textContent=p.name;let qty=document.createElement('div');qty.className='item-qty';qty.textContent='Quantity: '+p.quantity+' × '+money(p.price_minor);let price=document.createElement('div');price.className='item-price';price.textContent=money(p.price_minor*p.quantity);main.append(name,qty);row.append(main,price);list.append(row);}total.textContent=money(c.total_minor);}catch(e){state.textContent='Cart connection unavailable';count.textContent='OFFLINE';list.replaceChildren();total.textContent='—';}}refresh();refreshCart();setInterval(refresh,2000);setInterval(refreshCart,2000);</script></body></html>";    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t status_handler(httpd_req_t *req)
{
    bool local_mcp, local_sd, local_gm65;
    bool valid[WIFI_DASHBOARD_SENSOR_COUNT];
    uint32_t cm[WIFI_DASHBOARD_SENSOR_COUNT];
    bool local_uwb_ready, local_uwb_ranging, local_uwb_distance_valid;
    uint32_t local_uwb_cm;
    portENTER_CRITICAL(&snapshot_lock);
    local_mcp = mcp_ready;
    local_sd = sd_ready;
    local_gm65 = gm65_ready;
    memcpy(valid, sensor_valid, sizeof(valid));
    memcpy(cm, sensor_cm, sizeof(cm));
    local_uwb_ready = uwb_radio_ready;
    local_uwb_ranging = uwb_ranging;
    local_uwb_distance_valid = uwb_distance_valid;
    local_uwb_cm = uwb_distance_cm;
    portEXIT_CRITICAL(&snapshot_lock);

    char body[640];
    const int len = snprintf(body, sizeof(body),
        "{\"sensors\":[{\"valid\":%s,\"cm\":%lu},{\"valid\":%s,\"cm\":%lu},{\"valid\":%s,\"cm\":%lu}],"
        "\"mcp23017\":\"%s\",\"microsd\":\"%s\",\"gm65\":\"%s\","
        "\"motors\":\"stopped; no web control\","
        "\"uwb\":{\"radio_ready\":%s,\"ranging\":%s,\"distance_valid\":%s,\"distance_cm\":%lu}}",
        valid[0] ? "true" : "false", (unsigned long)cm[0],
        valid[1] ? "true" : "false", (unsigned long)cm[1],
        valid[2] ? "true" : "false", (unsigned long)cm[2],
        local_mcp ? "ready" : "unavailable", local_sd ? "mounted" : "unavailable",
        local_gm65 ? "running" : "unavailable",
        local_uwb_ready ? "true" : "false", local_uwb_ranging ? "true" : "false",
        local_uwb_distance_valid ? "true" : "false", (unsigned long)local_uwb_cm);
    if (len < 0 || len >= (int)sizeof(body)) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "status response overflow");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body, len);
}

static esp_err_t cart_handler(httpd_req_t *req)
{
    char body[2048];
    esp_err_t err = product_catalog_format_cart_json(body, sizeof(body));
    if (err != ESP_OK) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "cart response unavailable");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}
esp_err_t wifi_dashboard_start(void)
{
    if (server != NULL) return ESP_OK;
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "network interface init failed");
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    if (esp_netif_create_default_wifi_ap() == NULL) return ESP_FAIL;

    const wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init_cfg), TAG, "Wi-Fi init failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_AP), TAG, "AP mode setup failed");
    wifi_config_t ap_cfg = {0};
    memcpy(ap_cfg.ap.ssid, DASHBOARD_AP_SSID, sizeof(DASHBOARD_AP_SSID) - 1);
    memcpy(ap_cfg.ap.password, DASHBOARD_AP_PASSWORD, sizeof(DASHBOARD_AP_PASSWORD) - 1);
    ap_cfg.ap.ssid_len = sizeof(DASHBOARD_AP_SSID) - 1;
    ap_cfg.ap.channel = 1;
    ap_cfg.ap.max_connection = 2;
    ap_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg), TAG, "AP config failed");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "AP start failed");

    httpd_config_t http_cfg = HTTPD_DEFAULT_CONFIG();
    http_cfg.max_uri_handlers = 4;
    ESP_RETURN_ON_ERROR(httpd_start(&server, &http_cfg), TAG, "HTTP server start failed");
    const httpd_uri_t root_uri = { .uri = "/", .method = HTTP_GET, .handler = index_handler };
    const httpd_uri_t status_uri = { .uri = "/api/status", .method = HTTP_GET, .handler = status_handler };
    const httpd_uri_t cart_uri = { .uri = "/api/cart", .method = HTTP_GET, .handler = cart_handler };
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(server, &root_uri), TAG, "dashboard route registration failed");
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(server, &status_uri), TAG, "status route registration failed");
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(server, &cart_uri), TAG, "cart route registration failed");
    ESP_LOGI(TAG, "read-only dashboard ready; connect to Wi-Fi '%s' then open http://192.168.4.1", DASHBOARD_AP_SSID);
    return ESP_OK;
}

void wifi_dashboard_set_subsystems(bool mcp, bool sd, bool gm65)
{
    portENTER_CRITICAL(&snapshot_lock);
    mcp_ready = mcp;
    sd_ready = sd;
    gm65_ready = gm65;
    portEXIT_CRITICAL(&snapshot_lock);
}

void wifi_dashboard_set_sensor(wifi_dashboard_sensor_t sensor, bool valid, uint32_t cm)
{
    if ((unsigned)sensor >= WIFI_DASHBOARD_SENSOR_COUNT) return;
    portENTER_CRITICAL(&snapshot_lock);
    sensor_valid[sensor] = valid;
    sensor_cm[sensor] = cm;
    portEXIT_CRITICAL(&snapshot_lock);
}



void wifi_dashboard_set_uwb(bool radio_ready, bool ranging, bool distance_valid, uint32_t distance_cm)
{
    portENTER_CRITICAL(&snapshot_lock);
    uwb_radio_ready = radio_ready;
    uwb_ranging = ranging;
    uwb_distance_valid = distance_valid;
    uwb_distance_cm = distance_cm;
    portEXIT_CRITICAL(&snapshot_lock);
}
