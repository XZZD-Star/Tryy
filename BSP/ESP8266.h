#ifndef __ESP8266_H
#define __ESP8266_H

#include <stdint.h>

/* Keep Wi-Fi settings unchanged for the local ESP-01S connection. */
#define WIFI_SSID                  "www"
#define WIFI_PASSWORD              "www123456"

#define ONENET_PRODUCT_ID          "S9U9FY9ZdS"
#define ONENET_DEVICE_NAME         "Bracelet"
#define ONENET_CLIENT_ID           ONENET_DEVICE_NAME
#define ONENET_USERNAME            "S9U9FY9ZdS"
#define ONENET_PASSWORD            "version=2018-10-31&res=products%2FS9U9FY9ZdS%2Fdevices%2FBracelet&et=1900047418&method=md5&sign=xw9O4rYcpqy1IJZLG2TIuw%3D%3D"
#define ONENET_HOST                "mqtts.heclouds.com"
#define ONENET_PORT                1883

#define ONENET_TOPIC_IMAGE_UPDATE_ACCEPTED "$sys/" ONENET_PRODUCT_ID "/" ONENET_DEVICE_NAME "/image/update/accepted"
#define ONENET_TOPIC_IMAGE_UPDATE_REJECTED "$sys/" ONENET_PRODUCT_ID "/" ONENET_DEVICE_NAME "/image/update/rejected"
#define ONENET_TOPIC_IMAGE_UPDATE_DELTA    "$sys/" ONENET_PRODUCT_ID "/" ONENET_DEVICE_NAME "/image/update/delta"
#define ONENET_TOPIC_IMAGE_GET_ACCEPTED    "$sys/" ONENET_PRODUCT_ID "/" ONENET_DEVICE_NAME "/image/get/accepted"
#define ONENET_TOPIC_IMAGE_GET             "$sys/" ONENET_PRODUCT_ID "/" ONENET_DEVICE_NAME "/image/get"
#define ONENET_TOPIC_IMAGE_UPDATE          "$sys/" ONENET_PRODUCT_ID "/" ONENET_DEVICE_NAME "/image/update"

void ESP8266_SendString(const char *str);
void ESP8266_HandleRxData(const uint8_t *data, uint16_t len);

uint8_t OneNET_MqttConnect(void);
uint8_t OneNET_SubscribeImageTopics(void);
uint8_t OneNET_RequestImage(void);
uint8_t OneNET_PublishImageUpdateReported(void);
void OneNET_RunMinimalImageFlow(void);

#endif /* __ESP8266_H */
