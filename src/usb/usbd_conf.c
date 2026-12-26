/*
 * usbd_conf.c - Glue between the ST USB Device Library and the HAL PCD
 *               (USB peripheral) driver.
 *
 * Two directions:
 *   HAL_PCD_xxxCallback()  : hardware events  -> USB library (USBD_LL_xxx)
 *   USBD_LL_xxx()          : library requests -> hardware (HAL_PCD_xxx)
 *
 * Adapted from the STM32CubeMX output of the 2020 study.
 */
#include "usbd_conf.h"
#include "usbd_core.h"
#include "board.h"

PCD_HandleTypeDef usb_pcd;

static USBD_StatusTypeDef to_usbd_status(HAL_StatusTypeDef status)
{
    switch (status) {
    case HAL_OK:   return USBD_OK;
    case HAL_BUSY: return USBD_BUSY;
    default:       return USBD_FAIL;
    }
}

/* ---- Peripheral set-up, called by HAL_PCD_Init() ------------------------ */

void HAL_PCD_MspInit(PCD_HandleTypeDef *pcd)
{
    if (pcd->Instance != USB_OTG_FS) {
        return;
    }
    /* PA11 = D-, PA12 = D+ */
    GPIO_InitTypeDef init = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    init.Pin = GPIO_PIN_11 | GPIO_PIN_12;
    init.Mode = GPIO_MODE_AF_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    init.Alternate = GPIO_AF10_OTG_FS;
    HAL_GPIO_Init(GPIOA, &init);

    __HAL_RCC_USB_OTG_FS_CLK_ENABLE();
    /* USB gets the highest priority: it has hard response deadlines. */
    HAL_NVIC_SetPriority(OTG_FS_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
}

void HAL_PCD_MspDeInit(PCD_HandleTypeDef *pcd)
{
    if (pcd->Instance != USB_OTG_FS) {
        return;
    }
    __HAL_RCC_USB_OTG_FS_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11 | GPIO_PIN_12);
    HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
}

/* ---- Hardware events -> USB library ------------------------------------- */

void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *pcd)
{
    USBD_LL_SetupStage((USBD_HandleTypeDef *)pcd->pData, (uint8_t *)pcd->Setup);
}

void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *pcd, uint8_t epnum)
{
    USBD_LL_DataOutStage((USBD_HandleTypeDef *)pcd->pData, epnum, pcd->OUT_ep[epnum].xfer_buff);
}

void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *pcd, uint8_t epnum)
{
    USBD_LL_DataInStage((USBD_HandleTypeDef *)pcd->pData, epnum, pcd->IN_ep[epnum].xfer_buff);
}

void HAL_PCD_SOFCallback(PCD_HandleTypeDef *pcd)
{
    USBD_LL_SOF((USBD_HandleTypeDef *)pcd->pData);
}

void HAL_PCD_ResetCallback(PCD_HandleTypeDef *pcd)
{
    USBD_LL_SetSpeed((USBD_HandleTypeDef *)pcd->pData, USBD_SPEED_FULL);
    USBD_LL_Reset((USBD_HandleTypeDef *)pcd->pData);
}

void HAL_PCD_SuspendCallback(PCD_HandleTypeDef *pcd)
{
    USBD_LL_Suspend((USBD_HandleTypeDef *)pcd->pData);
    __HAL_PCD_GATE_PHYCLOCK(pcd);
}

void HAL_PCD_ResumeCallback(PCD_HandleTypeDef *pcd)
{
    __HAL_PCD_UNGATE_PHYCLOCK(pcd);
    USBD_LL_Resume((USBD_HandleTypeDef *)pcd->pData);
}

void HAL_PCD_ISOOUTIncompleteCallback(PCD_HandleTypeDef *pcd, uint8_t epnum)
{
    USBD_LL_IsoOUTIncomplete((USBD_HandleTypeDef *)pcd->pData, epnum);
}

void HAL_PCD_ISOINIncompleteCallback(PCD_HandleTypeDef *pcd, uint8_t epnum)
{
    USBD_LL_IsoINIncomplete((USBD_HandleTypeDef *)pcd->pData, epnum);
}

void HAL_PCD_ConnectCallback(PCD_HandleTypeDef *pcd)
{
    USBD_LL_DevConnected((USBD_HandleTypeDef *)pcd->pData);
}

void HAL_PCD_DisconnectCallback(PCD_HandleTypeDef *pcd)
{
    USBD_LL_DevDisconnected((USBD_HandleTypeDef *)pcd->pData);
}

/* ---- USB library -> hardware -------------------------------------------- */

USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *pdev)
{
    usb_pcd.pData = pdev;
    pdev->pData = &usb_pcd;

    usb_pcd.Instance = USB_OTG_FS;
    usb_pcd.Init.dev_endpoints = 4;
    usb_pcd.Init.speed = PCD_SPEED_FULL;
    usb_pcd.Init.dma_enable = DISABLE;
    usb_pcd.Init.phy_itface = PCD_PHY_EMBEDDED;
    usb_pcd.Init.Sof_enable = ENABLE;     /* frame timing: see frame_sync.h */
    usb_pcd.Init.low_power_enable = DISABLE;
    usb_pcd.Init.lpm_enable = DISABLE;
    usb_pcd.Init.vbus_sensing_enable = DISABLE;   /* PA9 left free */
    usb_pcd.Init.use_dedicated_ep1 = DISABLE;
    if (HAL_PCD_Init(&usb_pcd) != HAL_OK) {
        board_panic();
    }

    /* FIFO RAM (1.25 kB, in 32-bit words): shared RX, EP0 TX, EP1 TX. */
    HAL_PCDEx_SetRxFiFo(&usb_pcd, 0x80);
    HAL_PCDEx_SetTxFiFo(&usb_pcd, 0, 0x40);
    HAL_PCDEx_SetTxFiFo(&usb_pcd, 1, 0x40);
    return USBD_OK;
}

USBD_StatusTypeDef USBD_LL_DeInit(USBD_HandleTypeDef *pdev)
{
    return to_usbd_status(HAL_PCD_DeInit(pdev->pData));
}

USBD_StatusTypeDef USBD_LL_Start(USBD_HandleTypeDef *pdev)
{
    return to_usbd_status(HAL_PCD_Start(pdev->pData));
}

USBD_StatusTypeDef USBD_LL_Stop(USBD_HandleTypeDef *pdev)
{
    return to_usbd_status(HAL_PCD_Stop(pdev->pData));
}

USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr,
                                  uint8_t ep_type, uint16_t ep_mps)
{
    return to_usbd_status(HAL_PCD_EP_Open(pdev->pData, ep_addr, ep_mps, ep_type));
}

USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr)
{
    return to_usbd_status(HAL_PCD_EP_Close(pdev->pData, ep_addr));
}

USBD_StatusTypeDef USBD_LL_FlushEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr)
{
    return to_usbd_status(HAL_PCD_EP_Flush(pdev->pData, ep_addr));
}

USBD_StatusTypeDef USBD_LL_StallEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr)
{
    return to_usbd_status(HAL_PCD_EP_SetStall(pdev->pData, ep_addr));
}

USBD_StatusTypeDef USBD_LL_ClearStallEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr)
{
    return to_usbd_status(HAL_PCD_EP_ClrStall(pdev->pData, ep_addr));
}

uint8_t USBD_LL_IsStallEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr)
{
    PCD_HandleTypeDef *pcd = pdev->pData;
    if (ep_addr & 0x80) {
        return pcd->IN_ep[ep_addr & 0x7F].is_stall;
    }
    return pcd->OUT_ep[ep_addr & 0x7F].is_stall;
}

USBD_StatusTypeDef USBD_LL_SetUSBAddress(USBD_HandleTypeDef *pdev, uint8_t dev_addr)
{
    return to_usbd_status(HAL_PCD_SetAddress(pdev->pData, dev_addr));
}

USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *pdev, uint8_t ep_addr,
                                    uint8_t *pbuf, uint32_t size)
{
    return to_usbd_status(HAL_PCD_EP_Transmit(pdev->pData, ep_addr, pbuf, size));
}

USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *pdev, uint8_t ep_addr,
                                          uint8_t *pbuf, uint32_t size)
{
    return to_usbd_status(HAL_PCD_EP_Receive(pdev->pData, ep_addr, pbuf, size));
}

uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *pdev, uint8_t ep_addr)
{
    return HAL_PCD_EP_GetRxCount((PCD_HandleTypeDef *)pdev->pData, ep_addr);
}

void USBD_LL_Delay(uint32_t delay_ms)
{
    HAL_Delay(delay_ms);
}
