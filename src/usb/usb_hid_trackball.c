/*
 * usb_hid_trackball.c - USB HID mouse class with high-resolution scrolling.
 *
 * Written against the ST USB Device Library core (usbd_core / usbd_ctlreq /
 * usbd_ioreq).  It keeps its state in static variables instead of
 * pdev->pClassData, so it works across library versions; the price is that
 * only one instance can exist, which is all a trackball needs.
 */
#include "usb_hid_trackball.h"

#include <string.h>
#include "usbd_core.h"
#include "usbd_ctlreq.h"
#include "usbd_ioreq.h"
#include "motion.h"     /* WHEEL_HIRES_PER_NOTCH */

/* ---- HID constants ------------------------------------------------------ */
#define HID_DESCRIPTOR_TYPE         0x21
#define HID_REPORT_DESCRIPTOR_TYPE  0x22

#define HID_REQ_GET_REPORT          0x01
#define HID_REQ_GET_IDLE            0x02
#define HID_REQ_GET_PROTOCOL        0x03
#define HID_REQ_SET_REPORT          0x09
#define HID_REQ_SET_IDLE            0x0A
#define HID_REQ_SET_PROTOCOL        0x0B

#define HID_REPORT_TYPE_INPUT       0x01
#define HID_REPORT_TYPE_FEATURE     0x03

#define REPORT_ID_MOUSE             1
#define REPORT_ID_MULTIPLIER        2

#define HID_EP_IN                   0x81
#define HID_EP_SIZE                 16
#define HID_POLL_INTERVAL_MS        1

/* ---- Report descriptor -------------------------------------------------- */
/*
 * Input report 1 (10 bytes):
 *   [0] report id = 1
 *   [1] buttons 1-5 (bits 0-4)
 *   [2..3] X       int16, + = right
 *   [4..5] Y       int16, + = down
 *   [6..7] wheel   int16, + = scroll up
 *   [8..9] AC pan  int16, + = scroll right
 *   [10]   status  (RAW_SENSOR_REPORT builds only; vendor-defined, so the
 *                   host's mouse driver ignores it.  See RAW_STATUS_*.)
 *
 * Feature report 2 (2 bytes):
 *   [0] report id = 2
 *   [1] bits 0-1 wheel resolution multiplier (0 = x1, 1 = x120)
 *       bits 2-3 pan resolution multiplier
 *
 * The layout follows Microsoft's "Enhanced Wheel Support" example: each
 * Resolution Multiplier sits in a Logical collection together with the
 * axis it applies to.
 */
static const uint8_t report_descriptor[] = {
    0x05, 0x01,             /* Usage Page (Generic Desktop)          */
    0x09, 0x02,             /* Usage (Mouse)                         */
    0xA1, 0x01,             /* Collection (Application)              */
    0x09, 0x01,             /*   Usage (Pointer)                     */
    0xA1, 0x00,             /*   Collection (Physical)               */
    0x85, REPORT_ID_MOUSE,  /*     Report ID (1)                     */

    /* Buttons 1-5, then 3 bits of padding */
    0x05, 0x09,             /*     Usage Page (Button)               */
    0x19, 0x01,             /*     Usage Minimum (1)                 */
    0x29, 0x05,             /*     Usage Maximum (5)                 */
    0x15, 0x00,             /*     Logical Minimum (0)               */
    0x25, 0x01,             /*     Logical Maximum (1)               */
    0x75, 0x01,             /*     Report Size (1)                   */
    0x95, 0x05,             /*     Report Count (5)                  */
    0x81, 0x02,             /*     Input (Data, Variable, Absolute)  */
    0x75, 0x03,             /*     Report Size (3)                   */
    0x95, 0x01,             /*     Report Count (1)                  */
    0x81, 0x01,             /*     Input (Constant)                  */

    /* X and Y, 16-bit relative */
    0x05, 0x01,             /*     Usage Page (Generic Desktop)      */
    0x09, 0x30,             /*     Usage (X)                         */
    0x09, 0x31,             /*     Usage (Y)                         */
    0x16, 0x01, 0x80,       /*     Logical Minimum (-32767)          */
    0x26, 0xFF, 0x7F,       /*     Logical Maximum (32767)           */
    0x75, 0x10,             /*     Report Size (16)                  */
    0x95, 0x02,             /*     Report Count (2)                  */
    0x81, 0x06,             /*     Input (Data, Variable, Relative)  */

    /* Vertical wheel + its resolution multiplier */
    0xA1, 0x02,             /*     Collection (Logical)              */
    0x85, REPORT_ID_MULTIPLIER, /*   Report ID (2)                   */
    0x09, 0x48,             /*       Usage (Resolution Multiplier)   */
    0x15, 0x00,             /*       Logical Minimum (0)             */
    0x25, 0x01,             /*       Logical Maximum (1)             */
    0x35, 0x01,             /*       Physical Minimum (1)            */
    0x45, 0x78,             /*       Physical Maximum (120)          */
    0x75, 0x02,             /*       Report Size (2)                 */
    0x95, 0x01,             /*       Report Count (1)                */
    0xB1, 0x02,             /*       Feature (Data, Variable, Abs)   */
    0x85, REPORT_ID_MOUSE,  /*       Report ID (1)                   */
    0x09, 0x38,             /*       Usage (Wheel)                   */
    0x35, 0x00,             /*       Physical Minimum (0)            */
    0x45, 0x00,             /*       Physical Maximum (0)            */
    0x16, 0x01, 0x80,       /*       Logical Minimum (-32767)        */
    0x26, 0xFF, 0x7F,       /*       Logical Maximum (32767)         */
    0x75, 0x10,             /*       Report Size (16)                */
    0x95, 0x01,             /*       Report Count (1)                */
    0x81, 0x06,             /*       Input (Data, Variable, Relative)*/
    0xC0,                   /*     End Collection                    */

    /* Horizontal pan + its resolution multiplier */
    0xA1, 0x02,             /*     Collection (Logical)              */
    0x85, REPORT_ID_MULTIPLIER, /*   Report ID (2)                   */
    0x09, 0x48,             /*       Usage (Resolution Multiplier)   */
    0x15, 0x00,             /*       Logical Minimum (0)             */
    0x25, 0x01,             /*       Logical Maximum (1)             */
    0x35, 0x01,             /*       Physical Minimum (1)            */
    0x45, 0x78,             /*       Physical Maximum (120)          */
    0x75, 0x02,             /*       Report Size (2)                 */
    0x95, 0x01,             /*       Report Count (1)                */
    0xB1, 0x02,             /*       Feature (Data, Variable, Abs)   */
    0x75, 0x04,             /*       Report Size (4)                 */
    0xB1, 0x01,             /*       Feature (Constant): padding     */
    0x85, REPORT_ID_MOUSE,  /*       Report ID (1)                   */
    0x35, 0x00,             /*       Physical Minimum (0)            */
    0x45, 0x00,             /*       Physical Maximum (0)            */
    0x16, 0x01, 0x80,       /*       Logical Minimum (-32767)        */
    0x26, 0xFF, 0x7F,       /*       Logical Maximum (32767)         */
    0x75, 0x10,             /*       Report Size (16)                */
    0x95, 0x01,             /*       Report Count (1)                */
    0x05, 0x0C,             /*       Usage Page (Consumer)           */
    0x0A, 0x38, 0x02,       /*       Usage (AC Pan)                  */
    0x81, 0x06,             /*       Input (Data, Variable, Relative)*/
    0xC0,                   /*     End Collection                    */

#if RAW_SENSOR_REPORT
    /* Sensor status byte, still in report 1 */
    0x06, 0x00, 0xFF,       /*     Usage Page (Vendor 0xFF00)        */
    0x09, 0x01,             /*     Usage (1)                         */
    0x15, 0x00,             /*     Logical Minimum (0)               */
    0x26, 0xFF, 0x00,       /*     Logical Maximum (255)             */
    0x75, 0x08,             /*     Report Size (8)                   */
    0x95, 0x01,             /*     Report Count (1)                  */
    0x81, 0x02,             /*     Input (Data, Variable, Absolute)  */
#endif

    0xC0,                   /*   End Collection (Physical)           */
    0xC0,                   /* End Collection (Application)          */
};

/* ---- Configuration descriptor ------------------------------------------ */
#define CONFIG_DESC_SIZE  (9 + 9 + 9 + 7)
#define HID_DESC_OFFSET   (9 + 9)

__ALIGN_BEGIN static uint8_t config_descriptor[CONFIG_DESC_SIZE] __ALIGN_END = {
    /* Configuration */
    9, USB_DESC_TYPE_CONFIGURATION,
    LOBYTE(CONFIG_DESC_SIZE), HIBYTE(CONFIG_DESC_SIZE),
    1,                      /* bNumInterfaces                        */
    1,                      /* bConfigurationValue                   */
    0,                      /* iConfiguration                        */
    0x80,                   /* bmAttributes: bus powered             */
    50,                     /* bMaxPower: 100 mA (2 mA units)        */

    /* Interface 0: HID */
    9, USB_DESC_TYPE_INTERFACE,
    0,                      /* bInterfaceNumber                      */
    0,                      /* bAlternateSetting                     */
    1,                      /* bNumEndpoints                         */
    0x03,                   /* bInterfaceClass: HID                  */
    0x00,                   /* bInterfaceSubClass: no boot interface */
    0x00,                   /* bInterfaceProtocol: none              */
    0,                      /* iInterface                            */

    /* HID descriptor */
    9, HID_DESCRIPTOR_TYPE,
    0x11, 0x01,             /* bcdHID 1.11                           */
    0,                      /* bCountryCode                          */
    1,                      /* bNumDescriptors                       */
    HID_REPORT_DESCRIPTOR_TYPE,
    LOBYTE(sizeof(report_descriptor)), HIBYTE(sizeof(report_descriptor)),

    /* Endpoint 1 IN: interrupt */
    7, USB_DESC_TYPE_ENDPOINT,
    HID_EP_IN,
    USBD_EP_TYPE_INTR,
    LOBYTE(HID_EP_SIZE), HIBYTE(HID_EP_SIZE),
    HID_POLL_INTERVAL_MS,   /* bInterval: 1 ms = 1000 reports/s      */
};

/* Only used if the core ever runs at high speed (it does not here). */
__ALIGN_BEGIN static uint8_t device_qualifier[USB_LEN_DEV_QUALIFIER_DESC] __ALIGN_END = {
    USB_LEN_DEV_QUALIFIER_DESC, USB_DESC_TYPE_DEVICE_QUALIFIER,
    0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x01, 0x00,
};

/* ---- Class state -------------------------------------------------------- */
typedef struct __attribute__((packed)) {
    uint8_t report_id;
    uint8_t buttons;
    int16_t x;
    int16_t y;
    int16_t wheel;
    int16_t pan;
#if RAW_SENSOR_REPORT
    uint8_t status;
#endif
} mouse_report_t;

static struct {
    volatile bool busy;         /* report in flight; cleared in the USB IRQ */

    /* Timing, in DWT cycles (see hid_frame_timing / hid_take_collection). */
    volatile uint32_t frame_count;      /* SOFs seen                        */
    volatile uint32_t sof_cycles;       /* at the latest SOF                */
    uint32_t armed_cycles;              /* when the last report was armed   */
    volatile bool collected;            /* a report was collected, unread   */
    volatile uint32_t collected_phase_cycles;   /* latest SOF -> collection */
    volatile uint32_t collected_wait_cycles;    /* armed -> collection      */

    uint8_t protocol;
    uint8_t idle;
    uint8_t alt_setting;
    bool hires_wheel;           /* host enabled the resolution multiplier   */
    bool hires_pan;
    bool set_report_pending;    /* waiting for SET_REPORT data on EP0       */
    uint8_t ep0_buffer[8];
    uint8_t last_buttons;

    /* Motion waiting to be sent. */
    int32_t pending_x, pending_y, pending_wheel, pending_pan;
    int32_t wheel_hires_carry, pan_hires_carry;   /* for notch-only hosts */
    uint8_t raw_status;                           /* raw mode only        */

    __ALIGN_BEGIN mouse_report_t tx_report __ALIGN_END;
} hid;

/* ---- Helpers ------------------------------------------------------------ */

static uint8_t multiplier_feature_byte(void)
{
    return (uint8_t)((hid.hires_wheel ? 0x01 : 0x00) | (hid.hires_pan ? 0x04 : 0x00));
}

static void apply_multiplier_feature(uint8_t value)
{
    hid.hires_wheel = (value & 0x03) != 0;
    hid.hires_pan = (value & 0x0C) != 0;
}

/* Convert 1/120-notch units to what the host currently expects. */
static int32_t to_host_units(int32_t hires, bool host_hires, int32_t *carry)
{
    if (host_hires) {
        return hires;
    }
    *carry += hires;
    int32_t notches = *carry / WHEEL_HIRES_PER_NOTCH;     /* toward zero */
    *carry -= notches * WHEEL_HIRES_PER_NOTCH;
    return notches;
}

/* Take as much of `*pending` as fits in an int16 field. */
static int16_t take_int16(int32_t *pending)
{
    int32_t v = *pending;
    if (v > 32767) {
        v = 32767;
    } else if (v < -32767) {
        v = -32767;
    }
    *pending -= v;
    return (int16_t)v;
}

/* ---- Class callbacks ---------------------------------------------------- */

static uint8_t hid_init(USBD_HandleTypeDef *pdev, uint8_t cfgidx)
{
    (void)cfgidx;
    USBD_LL_OpenEP(pdev, HID_EP_IN, USBD_EP_TYPE_INTR, HID_EP_SIZE);
    pdev->ep_in[HID_EP_IN & 0x0F].is_used = 1U;

    hid.busy = false;
    hid.protocol = 1;           /* report protocol */
    hid.idle = 0;
    hid.alt_setting = 0;
    hid.hires_wheel = false;    /* every new enumeration starts in notch mode */
    hid.hires_pan = false;
    hid.set_report_pending = false;
    return USBD_OK;
}

static uint8_t hid_deinit(USBD_HandleTypeDef *pdev, uint8_t cfgidx)
{
    (void)cfgidx;
    USBD_LL_CloseEP(pdev, HID_EP_IN);
    pdev->ep_in[HID_EP_IN & 0x0F].is_used = 0U;
    hid.busy = false;
    return USBD_OK;
}

static uint8_t handle_class_request(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
    uint8_t report_type = HIBYTE(req->wValue);
    uint8_t report_id = LOBYTE(req->wValue);

    switch (req->bRequest) {
    case HID_REQ_SET_PROTOCOL:
        hid.protocol = LOBYTE(req->wValue);
        return USBD_OK;

    case HID_REQ_GET_PROTOCOL:
        USBD_CtlSendData(pdev, &hid.protocol, 1);
        return USBD_OK;

    case HID_REQ_SET_IDLE:
        hid.idle = HIBYTE(req->wValue);
        return USBD_OK;

    case HID_REQ_GET_IDLE:
        USBD_CtlSendData(pdev, &hid.idle, 1);
        return USBD_OK;

    case HID_REQ_GET_REPORT:
        if (report_type == HID_REPORT_TYPE_FEATURE && report_id == REPORT_ID_MULTIPLIER) {
            hid.ep0_buffer[0] = REPORT_ID_MULTIPLIER;
            hid.ep0_buffer[1] = multiplier_feature_byte();
            USBD_CtlSendData(pdev, hid.ep0_buffer, MIN(req->wLength, 2U));
            return USBD_OK;
        }
        if (report_type == HID_REPORT_TYPE_INPUT && report_id == REPORT_ID_MOUSE) {
            static mouse_report_t idle_report;
            idle_report.report_id = REPORT_ID_MOUSE;
            idle_report.buttons = hid.last_buttons;
            USBD_CtlSendData(pdev, (uint8_t *)&idle_report,
                             MIN(req->wLength, (uint16_t)sizeof(idle_report)));
            return USBD_OK;
        }
        break;

    case HID_REQ_SET_REPORT:
        if (report_type == HID_REPORT_TYPE_FEATURE && report_id == REPORT_ID_MULTIPLIER &&
            req->wLength <= sizeof(hid.ep0_buffer)) {
            hid.set_report_pending = true;
            USBD_CtlPrepareRx(pdev, hid.ep0_buffer, req->wLength);
            return USBD_OK;
        }
        break;

    default:
        break;
    }
    USBD_CtlError(pdev, req);
    return USBD_FAIL;
}

static uint8_t handle_standard_request(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
    static uint8_t status[2] = {0, 0};

    switch (req->bRequest) {
    case USB_REQ_GET_STATUS:
        USBD_CtlSendData(pdev, status, 2);
        return USBD_OK;

    case USB_REQ_GET_DESCRIPTOR:
        if (HIBYTE(req->wValue) == HID_REPORT_DESCRIPTOR_TYPE) {
            USBD_CtlSendData(pdev, (uint8_t *)report_descriptor,
                             MIN(req->wLength, (uint16_t)sizeof(report_descriptor)));
            return USBD_OK;
        }
        if (HIBYTE(req->wValue) == HID_DESCRIPTOR_TYPE) {
            USBD_CtlSendData(pdev, &config_descriptor[HID_DESC_OFFSET], MIN(req->wLength, 9U));
            return USBD_OK;
        }
        break;

    case USB_REQ_GET_INTERFACE:
        USBD_CtlSendData(pdev, &hid.alt_setting, 1);
        return USBD_OK;

    case USB_REQ_SET_INTERFACE:
        hid.alt_setting = LOBYTE(req->wValue);
        return USBD_OK;

    case USB_REQ_CLEAR_FEATURE:
        return USBD_OK;

    default:
        break;
    }
    USBD_CtlError(pdev, req);
    return USBD_FAIL;
}

static uint8_t hid_setup(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
    switch (req->bmRequest & USB_REQ_TYPE_MASK) {
    case USB_REQ_TYPE_CLASS:
        return handle_class_request(pdev, req);
    case USB_REQ_TYPE_STANDARD:
        return handle_standard_request(pdev, req);
    default:
        USBD_CtlError(pdev, req);
        return USBD_FAIL;
    }
}

/* SET_REPORT data has arrived on EP0. */
static uint8_t hid_ep0_rx_ready(USBD_HandleTypeDef *pdev)
{
    (void)pdev;
    if (hid.set_report_pending) {
        hid.set_report_pending = false;
        if (hid.ep0_buffer[0] == REPORT_ID_MULTIPLIER) {
            apply_multiplier_feature(hid.ep0_buffer[1]);
        }
    }
    return USBD_OK;
}

/* The host has collected our report: the endpoint is free again. */
static uint8_t hid_data_in(USBD_HandleTypeDef *pdev, uint8_t epnum)
{
    (void)pdev;
    (void)epnum;
    uint32_t now = DWT->CYCCNT;
    hid.collected_phase_cycles = now - hid.sof_cycles;
    hid.collected_wait_cycles = now - hid.armed_cycles;
    hid.collected = true;
    hid.busy = false;
    return USBD_OK;
}

/* Start of a 1 ms USB frame (only called while configured). */
static uint8_t hid_sof(USBD_HandleTypeDef *pdev)
{
    (void)pdev;
    hid.sof_cycles = DWT->CYCCNT;
    hid.frame_count++;
    return USBD_OK;
}

static uint8_t *hid_get_config_descriptor(uint16_t *length)
{
    *length = sizeof(config_descriptor);
    return config_descriptor;
}

static uint8_t *hid_get_device_qualifier(uint16_t *length)
{
    *length = sizeof(device_qualifier);
    return device_qualifier;
}

USBD_ClassTypeDef usb_hid_trackball_class = {
    .Init = hid_init,
    .DeInit = hid_deinit,
    .Setup = hid_setup,
    .EP0_TxSent = NULL,
    .EP0_RxReady = hid_ep0_rx_ready,
    .DataIn = hid_data_in,
    .DataOut = NULL,
    .SOF = hid_sof,
    .IsoINIncomplete = NULL,
    .IsoOUTIncomplete = NULL,
    .GetHSConfigDescriptor = hid_get_config_descriptor,
    .GetFSConfigDescriptor = hid_get_config_descriptor,
    .GetOtherSpeedConfigDescriptor = hid_get_config_descriptor,
    .GetDeviceQualifierDescriptor = hid_get_device_qualifier,
};

/* ---- Public API --------------------------------------------------------- */

void hid_queue_motion(int32_t dx, int32_t dy, int32_t wheel_hires, int32_t pan_hires)
{
    hid.pending_x += dx;
    hid.pending_y += dy;
    hid.pending_wheel += to_host_units(wheel_hires, hid.hires_wheel, &hid.wheel_hires_carry);
    hid.pending_pan += to_host_units(pan_hires, hid.hires_pan, &hid.pan_hires_carry);
}

void hid_queue_raw(int32_t x, int32_t y, int32_t wheel, int32_t pan, uint8_t status)
{
    hid.raw_status = status;
    hid.pending_x += x;
    hid.pending_y += y;
    hid.pending_wheel += wheel;
    hid.pending_pan += pan;
}

bool hid_flush(USBD_HandleTypeDef *pdev, uint8_t buttons)
{
    if (pdev->dev_state != USBD_STATE_CONFIGURED || hid.busy) {
        return false;
    }
#if !RAW_SENSOR_REPORT     /* raw mode reports every frame, to show the status */
    bool moved = hid.pending_x || hid.pending_y || hid.pending_wheel || hid.pending_pan;
    if (!moved && buttons == hid.last_buttons) {
        return false;
    }
#endif

    hid.tx_report.report_id = REPORT_ID_MOUSE;
    hid.tx_report.buttons = buttons;
    hid.tx_report.x = take_int16(&hid.pending_x);
    hid.tx_report.y = take_int16(&hid.pending_y);
    hid.tx_report.wheel = take_int16(&hid.pending_wheel);
    hid.tx_report.pan = take_int16(&hid.pending_pan);
#if RAW_SENSOR_REPORT
    hid.tx_report.status = hid.raw_status;
#endif
    hid.last_buttons = buttons;

    hid.busy = true;            /* set before starting: DataIn may fire at once */
    hid.armed_cycles = DWT->CYCCNT;
    USBD_LL_Transmit(pdev, HID_EP_IN, (uint8_t *)&hid.tx_report, sizeof(hid.tx_report));
    return true;
}

bool hid_hires_wheel_enabled(void)
{
    return hid.hires_wheel;
}

void hid_frame_timing(uint32_t *frame_count, uint32_t *sof_cycles)
{
    uint32_t frame;
    do {                        /* re-read if a SOF arrived in between */
        frame = hid.frame_count;
        *sof_cycles = hid.sof_cycles;
    } while (frame != hid.frame_count);
    *frame_count = frame;
}

bool hid_take_collection(uint32_t *phase_cycles, uint32_t *wait_cycles)
{
    if (!hid.collected) {
        return false;
    }
    __disable_irq();
    *phase_cycles = hid.collected_phase_cycles;
    *wait_cycles = hid.collected_wait_cycles;
    hid.collected = false;
    __enable_irq();
    return true;
}
