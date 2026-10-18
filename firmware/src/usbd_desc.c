/*
 * USB tanımlayıcıları: PC'ye "ben bir sanal seri portum" diyen kimlik bilgisi.
 * VID/PID ST'nin sanal COM portu (0483:5740); Windows 10+ standart usbser.sys
 * sürücüsünü kendiliğinden yükler, ayrı sürücü kurmak gerekmez.
 */
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_conf.h"

#define USBD_VID            0x0483
#define USBD_PID            0x5740
#define USBD_LANGID         0x0409
#define USBD_MANUFACTURER   "HIL Flight Testbed"
#define USBD_PRODUCT        "STM32F411 HIL"
#define USBD_SERIAL         "HIL0001"
#define USBD_CONFIG_STR     "CDC Config"
#define USBD_INTERFACE_STR  "CDC Interface"

static uint8_t str_desc[USBD_MAX_STR_DESC_SIZ];

static uint8_t dev_desc[USB_LEN_DEV_DESC] = {
    0x12,                       /* bLength */
    USB_DESC_TYPE_DEVICE,       /* bDescriptorType */
    0x00, 0x02,                 /* bcdUSB 2.00 */
    0x02,                       /* bDeviceClass: CDC */
    0x02,                       /* bDeviceSubClass */
    0x00,                       /* bDeviceProtocol */
    USB_MAX_EP0_SIZE,           /* bMaxPacketSize */
    LOBYTE(USBD_VID), HIBYTE(USBD_VID),
    LOBYTE(USBD_PID), HIBYTE(USBD_PID),
    0x00, 0x02,                 /* bcdDevice 2.00 */
    USBD_IDX_MFC_STR,
    USBD_IDX_PRODUCT_STR,
    USBD_IDX_SERIAL_STR,
    USBD_MAX_NUM_CONFIGURATION
};

static uint8_t langid_desc[USB_LEN_LANGID_STR_DESC] = {
    USB_LEN_LANGID_STR_DESC,
    USB_DESC_TYPE_STRING,
    LOBYTE(USBD_LANGID), HIBYTE(USBD_LANGID)
};

static uint8_t *string_desc(const char *s, uint16_t *length)
{
    USBD_GetString((uint8_t *)s, str_desc, length);
    return str_desc;
}

static uint8_t *get_device(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    *length = sizeof(dev_desc);
    return dev_desc;
}

static uint8_t *get_langid(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    *length = sizeof(langid_desc);
    return langid_desc;
}

static uint8_t *get_manufacturer(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string_desc(USBD_MANUFACTURER, length);
}

static uint8_t *get_product(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string_desc(USBD_PRODUCT, length);
}

static uint8_t *get_serial(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string_desc(USBD_SERIAL, length);
}

static uint8_t *get_config(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string_desc(USBD_CONFIG_STR, length);
}

static uint8_t *get_interface(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string_desc(USBD_INTERFACE_STR, length);
}

USBD_DescriptorsTypeDef FS_Desc = {
    .GetDeviceDescriptor = get_device,
    .GetLangIDStrDescriptor = get_langid,
    .GetManufacturerStrDescriptor = get_manufacturer,
    .GetProductStrDescriptor = get_product,
    .GetSerialStrDescriptor = get_serial,
    .GetConfigurationStrDescriptor = get_config,
    .GetInterfaceStrDescriptor = get_interface,
};
