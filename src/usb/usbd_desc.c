/*
 * usbd_desc.c - USB device and string descriptors.
 *
 * VID/PID: 0x1209/0x0001 is the pid.codes "test PID", fine for a personal
 * device.  PLACEHOLDER: request your own PID from pid.codes if you share
 * the firmware.  Do not reuse Kensington's VID/PID.
 */
#include "usbd_desc.h"

#include "usbd_core.h"
#include "usbd_ctlreq.h"

#define USB_VID                 0x1209
#define USB_PID                 0x0001
#define USB_DEVICE_VERSION      0x0100      /* bcdDevice 1.00 */
#define USB_LANGUAGE_ID         0x0409      /* English (US)   */

#define MANUFACTURER_STRING     "DIY"
#define PRODUCT_STRING          "Dual-sensor trackball (custom firmware)"
#define CONFIGURATION_STRING    "Default"
#define INTERFACE_STRING        "Trackball"

/* STM32F4 96-bit unique device ID, used to build a serial number. */
#define UID_BASE_ADDRESS        0x1FFF7A10u

__ALIGN_BEGIN static uint8_t device_descriptor[USB_LEN_DEV_DESC] __ALIGN_END = {
    USB_LEN_DEV_DESC,
    USB_DESC_TYPE_DEVICE,
    0x00, 0x02,                     /* bcdUSB 2.00                    */
    0x00,                           /* bDeviceClass: per interface    */
    0x00,                           /* bDeviceSubClass                */
    0x00,                           /* bDeviceProtocol                */
    USB_MAX_EP0_SIZE,               /* bMaxPacketSize0                */
    LOBYTE(USB_VID), HIBYTE(USB_VID),
    LOBYTE(USB_PID), HIBYTE(USB_PID),
    LOBYTE(USB_DEVICE_VERSION), HIBYTE(USB_DEVICE_VERSION),
    USBD_IDX_MFC_STR,
    USBD_IDX_PRODUCT_STR,
    USBD_IDX_SERIAL_STR,
    1,                              /* bNumConfigurations             */
};

__ALIGN_BEGIN static uint8_t language_id_descriptor[USB_LEN_LANGID_STR_DESC] __ALIGN_END = {
    USB_LEN_LANGID_STR_DESC,
    USB_DESC_TYPE_STRING,
    LOBYTE(USB_LANGUAGE_ID), HIBYTE(USB_LANGUAGE_ID),
};

/* Scratch buffer the string descriptors are built in. */
__ALIGN_BEGIN static uint8_t string_buffer[USBD_MAX_STR_DESC_SIZ] __ALIGN_END;

static uint8_t *string_descriptor(const char *text, uint16_t *length)
{
    USBD_GetString((uint8_t *)text, string_buffer, length);
    return string_buffer;
}

static uint8_t *get_device_descriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    *length = sizeof(device_descriptor);
    return device_descriptor;
}

static uint8_t *get_language_id(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    *length = sizeof(language_id_descriptor);
    return language_id_descriptor;
}

static uint8_t *get_manufacturer(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string_descriptor(MANUFACTURER_STRING, length);
}

static uint8_t *get_product(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string_descriptor(PRODUCT_STRING, length);
}

/* Serial number: the 96-bit chip ID folded into 8 hex digits. */
static uint8_t *get_serial(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    const volatile uint32_t *uid = (const volatile uint32_t *)UID_BASE_ADDRESS;
    uint32_t folded = uid[0] ^ uid[1] ^ uid[2];
    char text[9];
    for (int i = 0; i < 8; i++) {
        uint32_t nibble = (folded >> (28 - 4 * i)) & 0xF;
        text[i] = (char)(nibble < 10 ? '0' + nibble : 'A' + nibble - 10);
    }
    text[8] = '\0';
    return string_descriptor(text, length);
}

static uint8_t *get_configuration(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string_descriptor(CONFIGURATION_STRING, length);
}

static uint8_t *get_interface(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string_descriptor(INTERFACE_STRING, length);
}

USBD_DescriptorsTypeDef usb_descriptors = {
    .GetDeviceDescriptor = get_device_descriptor,
    .GetLangIDStrDescriptor = get_language_id,
    .GetManufacturerStrDescriptor = get_manufacturer,
    .GetProductStrDescriptor = get_product,
    .GetSerialStrDescriptor = get_serial,
    .GetConfigurationStrDescriptor = get_configuration,
    .GetInterfaceStrDescriptor = get_interface,
};
