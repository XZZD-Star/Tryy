#include "ESP8266.h"

#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "debug_uart7.h"
#include "./delay/delay.h"
#include "usart.h"

#define ESP8266_RX_CACHE_SIZE              256U
#define ONENET_CMD_BUFFER_SIZE             512U
#define ONENET_PAYLOAD_BUFFER_SIZE         256U
#define ONENET_DEFAULT_TIMEOUT_MS         3000U
#define ONENET_MQTT_TIMEOUT_MS           10000U
#define ONENET_WIFI_JOIN_TIMEOUT_MS      40000U
#define ONENET_WIFI_JOIN_TIMEOUT_SEC        40U
#define ONENET_IMAGE_RESULT_TIMEOUT_MS    8000U
#define ONENET_CMD_SETTLE_DELAY_MS        1000U
#define ONENET_WIFI_SMOKE_TEST_ONLY         0U
#define ONENET_AUTO_REQUEST_IMAGE          0U

typedef enum
{
    ONENET_REQ_NONE = 0,
    ONENET_REQ_AT_SYNC,
    ONENET_REQ_ATE_OFF,
    ONENET_REQ_WIFI_STATE,
    ONENET_REQ_GMR,
    ONENET_REQ_WIFI_DISCONNECT,
    ONENET_REQ_WIFI_MODE,
    ONENET_REQ_WIFI_DHCP,
    ONENET_REQ_WIFI_JOIN,
    ONENET_REQ_MQTT_QUERY,
    ONENET_REQ_MQTT_CLEAN,
    ONENET_REQ_MQTT_USERCFG,
    ONENET_REQ_MQTT_CONNECT,
    ONENET_REQ_MQTT_SUB,
    ONENET_REQ_IMAGE_GET,
    ONENET_REQ_IMAGE_UPDATE
} onenet_request_t;

typedef struct
{
    volatile onenet_request_t pending_request;
    volatile uint8_t request_ok;
    volatile uint8_t request_fail;
    volatile uint8_t wifi_state;
    volatile uint8_t mqtt_state;
    volatile uint8_t mqtt_connected;
    volatile uint8_t image_get_accepted;
    volatile uint8_t image_update_accepted;
    volatile uint8_t image_update_rejected;
    volatile uint8_t image_delta_received;
} onenet_runtime_t;

static void ESP8266_SendByte(uint8_t byte);
static void ESP8266_SendRaw(const uint8_t *data, uint16_t len);
static uint32_t OneNET_GetTickMs(void);
static void OneNET_SleepMs(uint32_t delay_ms_value);
static void OneNET_ResetRuntimeState(void);
static void OneNET_BeginRequest(onenet_request_t request);
static uint8_t OneNET_WaitRequestDone(uint32_t timeout_ms);
static uint8_t OneNET_SendCommandAndWait(const char *cmd, onenet_request_t request, uint32_t timeout_ms);
static uint8_t OneNET_SubscribeTopic(const char *topic);
static uint8_t OneNET_PublishTopic(const char *topic, const char *payload, onenet_request_t request, uint32_t timeout_ms);
static uint8_t OneNET_PrepareWifi(void);
static uint8_t OneNET_WifiJoinWithRetry(void);
static void OneNET_QueryWifiState(void);
static void OneNET_QueryMqttState(void);
static void OneNET_HandleMqttState(const char *message);
static void OneNET_HandleWifiState(const char *message);
static void OneNET_HandleSubReceive(const char *message);
static void OneNET_TrimCrlf(char *text);
static const char *OneNET_FindPayloadStart(const char *topic_end);

static onenet_runtime_t g_onenet = {0};
static char esp8266_rx_cache[ESP8266_RX_CACHE_SIZE];
static char g_image_delta_payload[ONENET_PAYLOAD_BUFFER_SIZE];
static char g_wifi_ssid[64];

static void ESP8266_SendByte(uint8_t byte)
{
    HAL_UART_Transmit(&huart6, &byte, 1, HAL_MAX_DELAY);
}

static void ESP8266_SendRaw(const uint8_t *data, uint16_t len)
{
    if ((data == NULL) || (len == 0U))
    {
        return;
    }

    HAL_UART_Transmit(&huart6, (uint8_t *)data, len, HAL_MAX_DELAY);
}

static uint32_t OneNET_GetTickMs(void)
{
    if (osKernelGetState() == osKernelRunning)
    {
        return osKernelGetTickCount();
    }

    return HAL_GetTick();
}

static void OneNET_SleepMs(uint32_t delay_ms_value)
{
    if (delay_ms_value == 0U)
    {
        return;
    }

    if (osKernelGetState() == osKernelRunning)
    {
        osDelay(delay_ms_value);
        return;
    }

    delay_ms((uint16_t)delay_ms_value);
}

static void OneNET_ResetRuntimeState(void)
{
    g_onenet.pending_request = ONENET_REQ_NONE;
    g_onenet.request_ok = 0U;
    g_onenet.request_fail = 0U;
    g_onenet.wifi_state = 0U;
    g_onenet.mqtt_state = 0U;
    g_onenet.mqtt_connected = 0U;
    g_onenet.image_get_accepted = 0U;
    g_onenet.image_update_accepted = 0U;
    g_onenet.image_update_rejected = 0U;
    g_onenet.image_delta_received = 0U;
    memset(esp8266_rx_cache, 0, sizeof(esp8266_rx_cache));
    memset(g_image_delta_payload, 0, sizeof(g_image_delta_payload));
    memset(g_wifi_ssid, 0, sizeof(g_wifi_ssid));
}

static void OneNET_BeginRequest(onenet_request_t request)
{
    g_onenet.pending_request = request;
    g_onenet.request_ok = 0U;
    g_onenet.request_fail = 0U;
}

static uint8_t OneNET_WaitRequestDone(uint32_t timeout_ms)
{
    uint32_t start = OneNET_GetTickMs();
    uint32_t last_progress_log = start;

    while ((OneNET_GetTickMs() - start) < timeout_ms)
    {
        if (g_onenet.request_ok != 0U)
        {
            g_onenet.request_ok = 0U;
            g_onenet.request_fail = 0U;
            g_onenet.pending_request = ONENET_REQ_NONE;
            return 1U;
        }

        if (g_onenet.request_fail != 0U)
        {
            g_onenet.request_ok = 0U;
            g_onenet.request_fail = 0U;
            g_onenet.pending_request = ONENET_REQ_NONE;
            return 0U;
        }

        if ((g_onenet.pending_request == ONENET_REQ_WIFI_JOIN) &&
            ((OneNET_GetTickMs() - last_progress_log) >= 5000U))
        {
            Debug_Printf("WIFI JOIN WAIT %lu ms\r\n", (unsigned long)(OneNET_GetTickMs() - start));
            last_progress_log = OneNET_GetTickMs();
        }

        OneNET_SleepMs(10);
    }

    if (g_onenet.pending_request == ONENET_REQ_WIFI_JOIN)
    {
        Debug_Printf("WIFI JOIN TIMEOUT %lu ms\r\n", (unsigned long)timeout_ms);
    }

    g_onenet.request_ok = 0U;
    g_onenet.request_fail = 0U;
    g_onenet.pending_request = ONENET_REQ_NONE;
    return 0U;
}

static uint8_t OneNET_SendCommandAndWait(const char *cmd, onenet_request_t request, uint32_t timeout_ms)
{
    if ((cmd == NULL) || (*cmd == '\0'))
    {
        return 0U;
    }

    OneNET_BeginRequest(request);
    ESP8266_SendString(cmd);
    return OneNET_WaitRequestDone(timeout_ms);
}

static uint8_t OneNET_SubscribeTopic(const char *topic)
{
    char cmd[ONENET_CMD_BUFFER_SIZE];

    if ((topic == NULL) || (*topic == '\0'))
    {
        return 0U;
    }

    snprintf(cmd, sizeof(cmd), "AT+MQTTSUB=0,\"%s\",1", topic);
    return OneNET_SendCommandAndWait(cmd, ONENET_REQ_MQTT_SUB, ONENET_DEFAULT_TIMEOUT_MS);
}

static uint8_t OneNET_PublishTopic(const char *topic, const char *payload, onenet_request_t request, uint32_t timeout_ms)
{
    char cmd[ONENET_CMD_BUFFER_SIZE];
    const char *safe_payload = (payload != NULL) ? payload : "";

    if ((topic == NULL) || (*topic == '\0'))
    {
        return 0U;
    }

    snprintf(cmd, sizeof(cmd), "AT+MQTTPUB=0,\"%s\",\"%s\",0,0", topic, safe_payload);
    return OneNET_SendCommandAndWait(cmd, request, timeout_ms);
}

static uint8_t OneNET_WifiJoinWithRetry(void)
{
    char cmd[ONENET_CMD_BUFFER_SIZE];
    uint8_t attempt = 0U;

    for (attempt = 0U; attempt < 3U; attempt++)
    {
        snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"",
                 WIFI_SSID,
                 WIFI_PASSWORD);
        if (OneNET_SendCommandAndWait(cmd, ONENET_REQ_WIFI_JOIN, ONENET_WIFI_JOIN_TIMEOUT_MS))
        {
            return 1U;
        }

        Debug_Printf("WIFI JOIN RETRY %u/3\r\n", (unsigned int)(attempt + 1U));
        ESP8266_SendString("AT+CWQAP");
        OneNET_SleepMs(1000);
        ESP8266_SendString("AT");
        OneNET_SleepMs(300);
    }

    ESP8266_SendString("AT+CWSTATE?");
    OneNET_SleepMs(300);
    ESP8266_SendString("AT+CWJAP?");
    OneNET_SleepMs(300);
    return 0U;
}

static uint8_t OneNET_PrepareWifi(void)
{
    if (!OneNET_SendCommandAndWait("AT", ONENET_REQ_AT_SYNC, ONENET_DEFAULT_TIMEOUT_MS))
    {
        Debug_Printf("AT FAIL\r\n");
        return 0U;
    }

    if (!OneNET_SendCommandAndWait("ATE0", ONENET_REQ_ATE_OFF, ONENET_DEFAULT_TIMEOUT_MS))
    {
        Debug_Printf("ATE0 FAIL\r\n");
        return 0U;
    }

    Debug_Printf("ESP GMR QUERY\r\n");
    if (!OneNET_SendCommandAndWait("AT+GMR", ONENET_REQ_GMR, ONENET_DEFAULT_TIMEOUT_MS))
    {
        Debug_Printf("GMR FAIL\r\n");
    }

    OneNET_QueryWifiState();
    if ((g_onenet.wifi_state == 2U) && (strcmp(g_wifi_ssid, WIFI_SSID) == 0))
    {
        Debug_Printf("WIFI ALREADY READY\r\n");
        return 1U;
    }

    if (!OneNET_SendCommandAndWait("AT+CWQAP", ONENET_REQ_WIFI_DISCONNECT, ONENET_DEFAULT_TIMEOUT_MS))
    {
        Debug_Printf("WIFI DISCONNECT SKIP\r\n");
    }

    if (!OneNET_SendCommandAndWait("AT+CWMODE=1", ONENET_REQ_WIFI_MODE, ONENET_DEFAULT_TIMEOUT_MS))
    {
        Debug_Printf("WIFI MODE FAIL\r\n");
        return 0U;
    }

    if (!OneNET_SendCommandAndWait("AT+CWDHCP=1,1", ONENET_REQ_WIFI_DHCP, ONENET_DEFAULT_TIMEOUT_MS))
    {
        Debug_Printf("WIFI DHCP SKIP\r\n");
    }

    if (!OneNET_WifiJoinWithRetry())
    {
        Debug_Printf("WIFI JOIN FAIL\r\n");
        return 0U;
    }

    Debug_Printf("WIFI READY OK\r\n");
    return 1U;
}

static void OneNET_QueryWifiState(void)
{
    Debug_Printf("ESP WIFI STATE QUERY\r\n");
    OneNET_BeginRequest(ONENET_REQ_WIFI_STATE);
    ESP8266_SendString("AT+CWSTATE?");
    (void)OneNET_WaitRequestDone(ONENET_DEFAULT_TIMEOUT_MS);
}

static void OneNET_QueryMqttState(void)
{
    Debug_Printf("ESP MQTT STATE QUERY\r\n");
    OneNET_BeginRequest(ONENET_REQ_MQTT_QUERY);
    ESP8266_SendString("AT+MQTTCONN?");
    (void)OneNET_WaitRequestDone(ONENET_DEFAULT_TIMEOUT_MS);
}

static void OneNET_HandleWifiState(const char *message)
{
    const char *state_text = NULL;
    const char *ssid_begin = NULL;
    const char *ssid_end = NULL;
    int state = 0;
    size_t ssid_len = 0U;

    if (message == NULL)
    {
        return;
    }

    state_text = strstr(message, "+CWSTATE:");
    if (state_text == NULL)
    {
        return;
    }

    if (sscanf(state_text, "+CWSTATE:%d", &state) == 1)
    {
        if ((state >= 0) && (state <= 4))
        {
            g_onenet.wifi_state = (uint8_t)state;
        }
    }

    memset(g_wifi_ssid, 0, sizeof(g_wifi_ssid));
    ssid_begin = strchr(state_text, '\"');
    if (ssid_begin == NULL)
    {
        return;
    }

    ssid_begin++;
    ssid_end = strchr(ssid_begin, '\"');
    if (ssid_end == NULL)
    {
        return;
    }

    ssid_len = (size_t)(ssid_end - ssid_begin);
    if (ssid_len >= sizeof(g_wifi_ssid))
    {
        ssid_len = sizeof(g_wifi_ssid) - 1U;
    }

    memcpy(g_wifi_ssid, ssid_begin, ssid_len);
    g_wifi_ssid[ssid_len] = '\0';
}

static void OneNET_HandleMqttState(const char *message)
{
    const char *state_text = NULL;
    int link_id = 0;
    int state = 0;

    if (message == NULL)
    {
        return;
    }

    state_text = strstr(message, "+MQTTCONN:");
    if (state_text == NULL)
    {
        return;
    }

    if (sscanf(state_text, "+MQTTCONN:%d,%d", &link_id, &state) == 2)
    {
        if ((state >= 0) && (state <= 6))
        {
            g_onenet.mqtt_state = (uint8_t)state;
            g_onenet.mqtt_connected = (state >= 4) ? 1U : 0U;
        }
    }
}

static void OneNET_TrimCrlf(char *text)
{
    size_t len = 0U;

    if (text == NULL)
    {
        return;
    }

    len = strlen(text);
    while ((len > 0U) && ((text[len - 1U] == '\r') || (text[len - 1U] == '\n')))
    {
        text[len - 1U] = '\0';
        len--;
    }
}

static const char *OneNET_FindPayloadStart(const char *topic_end)
{
    const char *cursor = NULL;

    if (topic_end == NULL)
    {
        return NULL;
    }

    cursor = topic_end + 1;
    while ((*cursor == ',') || (*cursor == ' ') || (*cursor == '\r') || (*cursor == '\n'))
    {
        cursor++;
    }

    /* Some ESP AT firmwares insert a payload-length field before the payload. */
    if ((*cursor >= '0') && (*cursor <= '9'))
    {
        while ((*cursor >= '0') && (*cursor <= '9'))
        {
            cursor++;
        }

        if (*cursor == ',')
        {
            cursor++;
        }
    }

    while ((*cursor == ' ') || (*cursor == '\r') || (*cursor == '\n'))
    {
        cursor++;
    }

    return cursor;
}

static void OneNET_HandleSubReceive(const char *message)
{
    const char *topic_start = NULL;
    const char *topic_end = NULL;
    const char *payload_start = NULL;
    size_t topic_len = 0U;
    size_t payload_len = 0U;
    char topic[160] = {0};
    char payload[ONENET_PAYLOAD_BUFFER_SIZE] = {0};

    if (message == NULL)
    {
        return;
    }

    topic_start = strchr(message, '"');
    if (topic_start == NULL)
    {
        return;
    }
    topic_start++;

    topic_end = strchr(topic_start, '"');
    if (topic_end == NULL)
    {
        return;
    }

    topic_len = (size_t)(topic_end - topic_start);
    if (topic_len >= sizeof(topic))
    {
        topic_len = sizeof(topic) - 1U;
    }
    memcpy(topic, topic_start, topic_len);
    topic[topic_len] = '\0';

    payload_start = OneNET_FindPayloadStart(topic_end);
    if (payload_start == NULL)
    {
        return;
    }

    payload_len = strlen(payload_start);
    if (payload_len >= sizeof(payload))
    {
        payload_len = sizeof(payload) - 1U;
    }
    memcpy(payload, payload_start, payload_len);
    payload[payload_len] = '\0';
    OneNET_TrimCrlf(payload);

    if (strcmp(topic, ONENET_TOPIC_IMAGE_UPDATE_ACCEPTED) == 0)
    {
        g_onenet.image_update_accepted = 1U;
        Debug_Printf("IMAGE UPDATE OK\r\n");
        return;
    }

    if (strcmp(topic, ONENET_TOPIC_IMAGE_UPDATE_REJECTED) == 0)
    {
        g_onenet.image_update_rejected = 1U;
        Debug_Printf("IMAGE UPDATE FAIL\r\n");
        return;
    }

    if (strcmp(topic, ONENET_TOPIC_IMAGE_UPDATE_DELTA) == 0)
    {
        g_onenet.image_delta_received = 1U;
        strncpy(g_image_delta_payload, payload, sizeof(g_image_delta_payload) - 1U);
        Debug_Printf("IMAGE DELTA RX: %s\r\n", g_image_delta_payload);
        return;
    }

    if (strcmp(topic, ONENET_TOPIC_IMAGE_GET_ACCEPTED) == 0)
    {
        g_onenet.image_get_accepted = 1U;
        if (*payload != '\0')
        {
            Debug_Printf("IMAGE GET OK\r\n");
        }
    }
}

void ESP8266_SendString(const char *str)
{
    if (str == NULL)
    {
        return;
    }

    Debug_LogEspTx(str);

    while (*str != '\0')
    {
        ESP8266_SendByte((uint8_t)(*str));
        str++;
    }

    ESP8266_SendByte('\r');
    ESP8266_SendByte('\n');
}

void ESP8266_HandleRxData(const uint8_t *data, uint16_t len)
{
    size_t copy_len = 0U;

    if ((data == NULL) || (len == 0U))
    {
        return;
    }

    Debug_LogEspRx(data, len);

    copy_len = (size_t)len;
    if (copy_len >= sizeof(esp8266_rx_cache))
    {
        copy_len = sizeof(esp8266_rx_cache) - 1U;
    }

    memcpy(esp8266_rx_cache, data, copy_len);
    esp8266_rx_cache[copy_len] = '\0';
    OneNET_TrimCrlf(esp8266_rx_cache);

    if (strstr(esp8266_rx_cache, "+CWSTATE:") != NULL)
    {
        OneNET_HandleWifiState(esp8266_rx_cache);
    }

    if (strstr(esp8266_rx_cache, "+MQTTCONN:") != NULL)
    {
        OneNET_HandleMqttState(esp8266_rx_cache);
    }

    if (strstr(esp8266_rx_cache, "+MQTTSUBRECV") != NULL)
    {
        OneNET_HandleSubReceive(esp8266_rx_cache);
    }

    if (strstr(esp8266_rx_cache, "+MQTTCONNECTED:") != NULL)
    {
        g_onenet.mqtt_connected = 1U;
        g_onenet.mqtt_state = 4U;
    }

    if (strstr(esp8266_rx_cache, "+MQTTDISCONNECTED:") != NULL)
    {
        g_onenet.mqtt_connected = 0U;
        g_onenet.mqtt_state = 3U;
    }

    if ((strstr(esp8266_rx_cache, "ERROR") != NULL) || (strstr(esp8266_rx_cache, "FAIL") != NULL))
    {
        g_onenet.request_fail = 1U;
        return;
    }

    if ((g_onenet.pending_request == ONENET_REQ_WIFI_JOIN) &&
        (strstr(esp8266_rx_cache, "WIFI GOT IP") != NULL))
    {
        g_onenet.request_ok = 1U;
        return;
    }

    if (strstr(esp8266_rx_cache, "OK") != NULL)
    {
        g_onenet.request_ok = 1U;
    }
}

uint8_t OneNET_MqttConnect(void)
{
    char cmd[ONENET_CMD_BUFFER_SIZE];

    if (!OneNET_PrepareWifi())
    {
        return 0U;
    }

    OneNET_QueryMqttState();
    if (g_onenet.mqtt_state >= 4U)
    {
        Debug_Printf("MQTT CLEAN OLD SESSION\r\n");
        if (!OneNET_SendCommandAndWait("AT+MQTTCLEAN=0", ONENET_REQ_MQTT_CLEAN, ONENET_MQTT_TIMEOUT_MS))
        {
            Debug_Printf("MQTT CLEAN SKIP\r\n");
        }
        OneNET_SleepMs(ONENET_CMD_SETTLE_DELAY_MS);
        g_onenet.mqtt_connected = 0U;
        g_onenet.mqtt_state = 0U;
    }

    Debug_Printf("MQTT STEP USERCFG\r\n");
    snprintf(cmd, sizeof(cmd),
             "AT+MQTTUSERCFG=0,1,\"%s\",\"%s\",\"%s\",0,0,\"\"",
             ONENET_CLIENT_ID,
             ONENET_USERNAME,
             ONENET_PASSWORD);
    if (!OneNET_SendCommandAndWait(cmd, ONENET_REQ_MQTT_USERCFG, ONENET_MQTT_TIMEOUT_MS))
    {
        Debug_Printf("MQTT USERCFG FAIL\r\n");
        return 0U;
    }

    OneNET_SleepMs(ONENET_CMD_SETTLE_DELAY_MS);

    Debug_Printf("MQTT STEP CONNECT\r\n");
    snprintf(cmd, sizeof(cmd), "AT+MQTTCONN=0,\"%s\",%u,1", ONENET_HOST, (unsigned int)ONENET_PORT);
    if (!OneNET_SendCommandAndWait(cmd, ONENET_REQ_MQTT_CONNECT, ONENET_MQTT_TIMEOUT_MS))
    {
        Debug_Printf("MQTT CONNECT FAIL\r\n");
        return 0U;
    }

    OneNET_SleepMs(ONENET_CMD_SETTLE_DELAY_MS);

    g_onenet.mqtt_connected = 1U;
    Debug_Printf("MQTT CONNECT OK\r\n");
    return 1U;
}

uint8_t OneNET_SubscribeImageTopics(void)
{
    if (!OneNET_SubscribeTopic(ONENET_TOPIC_IMAGE_UPDATE_ACCEPTED) ||
        !OneNET_SubscribeTopic(ONENET_TOPIC_IMAGE_UPDATE_REJECTED) ||
        !OneNET_SubscribeTopic(ONENET_TOPIC_IMAGE_UPDATE_DELTA) ||
        !OneNET_SubscribeTopic(ONENET_TOPIC_IMAGE_GET_ACCEPTED))
    {
        Debug_Printf("MQTT SUB FAIL\r\n");
        return 0U;
    }

    Debug_Printf("MQTT SUB OK\r\n");
    return 1U;
}

uint8_t OneNET_RequestImage(void)
{
    g_onenet.image_get_accepted = 0U;
    return OneNET_PublishTopic(ONENET_TOPIC_IMAGE_GET, "", ONENET_REQ_IMAGE_GET, ONENET_DEFAULT_TIMEOUT_MS);
}

uint8_t OneNET_PublishImageUpdateReported(void)
{
    static const char reported_payload[] =
        "{\\\"state\\\":{\\\"reported\\\":{\\\"net_status\\\":\\\"online\\\",\\\"esp_ready\\\":1,\\\"work_mode\\\":\\\"test\\\",\\\"upload_interval\\\":60}}}";
    uint32_t start = 0U;

    g_onenet.image_update_accepted = 0U;
    g_onenet.image_update_rejected = 0U;

    if (!OneNET_PublishTopic(ONENET_TOPIC_IMAGE_UPDATE,
                             reported_payload,
                             ONENET_REQ_IMAGE_UPDATE,
                             ONENET_DEFAULT_TIMEOUT_MS))
    {
        Debug_Printf("IMAGE UPDATE FAIL\r\n");
        return 0U;
    }

    start = OneNET_GetTickMs();
    while ((OneNET_GetTickMs() - start) < ONENET_IMAGE_RESULT_TIMEOUT_MS)
    {
        if (g_onenet.image_update_accepted != 0U)
        {
            return 1U;
        }

        if (g_onenet.image_update_rejected != 0U)
        {
            return 0U;
        }

        OneNET_SleepMs(10);
    }

    Debug_Printf("IMAGE UPDATE FAIL\r\n");
    return 0U;
}

void OneNET_RunMinimalImageFlow(void)
{
    OneNET_ResetRuntimeState();
    Debug_Printf("ONENET FLOW START\r\n");

#if ONENET_WIFI_SMOKE_TEST_ONLY
    Debug_Printf("WIFI SMOKE TEST ONLY\r\n");
    if (OneNET_PrepareWifi())
    {
        Debug_Printf("WIFI SMOKE TEST OK\r\n");
    }
    else
    {
        Debug_Printf("WIFI SMOKE TEST FAIL\r\n");
    }
#else
    if (!OneNET_MqttConnect())
    {
        return;
    }

    if (!OneNET_SubscribeImageTopics())
    {
        return;
    }

#if ONENET_AUTO_REQUEST_IMAGE
    (void)OneNET_RequestImage();
    OneNET_SleepMs(500);
#endif
    OneNET_SleepMs(ONENET_CMD_SETTLE_DELAY_MS);
    (void)OneNET_PublishImageUpdateReported();
#endif
}
