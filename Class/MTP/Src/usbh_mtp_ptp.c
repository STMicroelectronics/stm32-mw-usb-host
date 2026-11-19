/**
  ******************************************************************************
  * @file    usbh_mtp_ptp.c
  * @author  MCD Application Team
  * @brief   This file includes the PTP operations layer
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2015 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/* BSPDependencies
- "stm32xxxxx_{eval}{discovery}.c"
- "stm32xxxxx_{eval}{discovery}_io.c"
- "stm32xxxxx_{eval}{discovery}_audio.c"
- "stm32xxxxx_{eval}{discovery}_sd.c"
- "stm32xxxxx_{eval}{discovery}_lcd.c"
- "stm32xxxxx_{eval}{discovery}_sdram.c"
EndBSPDependencies */

/* Includes ------------------------------------------------------------------*/
#include "usbh_mtp_ptp.h"
#include "usbh_mtp.h"

/** @addtogroup USBH_LIB
  * @{
  */

/** @addtogroup USBH_CLASS
  * @{
  */

/** @addtogroup USBH_MTP_CLASS
  * @{
  */

/** @defgroup USBH_MTP_PTP
  * @brief    This file includes the mass storage related functions
  * @{
  */


/** @defgroup USBH_MTP_PTP_Private_TypesDefinitions
  * @{
  */
/**
  * @}
  */

/** @defgroup USBH_MTP_PTP_Private_Defines
  * @{
  */
/**
  * @}
  */

/** @defgroup USBH_MTP_PTP_Private_Macros
  * @{
  */
/**
  * @}
  */


/** @defgroup USBH_MTP_PTP_Private_Variables
  * @{
  */

/**
  * @}
  */


/** @defgroup USBH_MTP_PTP_Private_FunctionPrototypes
  * @{
  */
static void PTP_DecodeDeviceInfo(USBH_HandleTypeDef *phost, PTP_DeviceInfoTypedef *dev_info);
static void PTP_GetStorageIDs(USBH_HandleTypeDef *phost, PTP_StorageIDsTypedef *stor_ids);
static void PTP_GetStorageInfo(USBH_HandleTypeDef *phost, uint32_t storage_id, PTP_StorageInfoTypedef *stor_info);
static void PTP_GetObjectInfo(USBH_HandleTypeDef *phost, PTP_ObjectInfoTypedef *object_info);
static void PTP_GetObjectPropDesc(USBH_HandleTypeDef *phost, PTP_ObjectPropDescTypeDef *opd, uint32_t opdlen);
static void PTP_DecodeDeviceInfo(USBH_HandleTypeDef *phost, PTP_DeviceInfoTypedef *dev_info);

static uint8_t PTP_GetDevicePropValue(USBH_HandleTypeDef *phost, uint32_t *offset,
                                      uint32_t total, PTP_PropertyValueTypedef *value, uint16_t datatype);

static uint32_t PTP_GetObjectPropList(USBH_HandleTypeDef *phost,
                                      MTP_PropertiesTypedef *props,
                                      uint32_t len,
                                      uint32_t max_props);

static void PTP_BufferFullCallback(USBH_HandleTypeDef *phost);
static uint16_t PTP_GetDataOutXferLen(MTP_HandleTypeDef *MTP_Handle);
static uint32_t PTP_GetReceivedPayloadLen(MTP_HandleTypeDef *MTP_Handle);
static uint32_t PTP_RemBytes(uint32_t base);
static void PTP_GetString(uint8_t *str, uint8_t *data, uint16_t *len, uint16_t dest_max, uint32_t data_size);
static uint32_t PTP_GetArray16(uint16_t *array, uint8_t *data, uint32_t offset, uint32_t array_max, uint32_t data_size);
static uint32_t PTP_GetArray32(uint32_t *array, uint8_t *data, uint32_t offset, uint32_t array_max, uint32_t data_size);
/**
  * @}
  */


/** @defgroup USBH_MTP_PTP_Exported_Variables
  * @{
  */
/**
  * @}
  */


/** @defgroup USBH_MTP_PTP_Private_Functions
  * @{
  */
/**
  * @brief  USBH_PTP_Init
  *         The function Initializes the BOT protocol.
  * @param  phost: Host handle
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_Init(USBH_HandleTypeDef *phost)
{
  MTP_HandleTypeDef *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;

  /* Set state to idle to be ready for operations */
  MTP_Handle->ptp.state = PTP_IDLE;
  MTP_Handle->ptp.req_state = PTP_REQ_SEND;
  MTP_Handle->ptp.object_max = 0U;
  MTP_Handle->ptp.info_valid = 0U;

  return USBH_OK;
}

/**
  * @brief  USBH_PTP_Process
  *         The function handle the BOT protocol.
  * @param  phost: Host handle
  * @param  lun: Logical Unit Number
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_Process(USBH_HandleTypeDef *phost)
{
  USBH_StatusTypeDef   status = USBH_BUSY;
  USBH_URBStateTypeDef URB_Status = USBH_URB_IDLE;
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef  ptp_container;
  uint32_t  len;

  switch (MTP_Handle->ptp.state)
  {
    case PTP_IDLE:
      /*Do Nothing */
      break;

    case PTP_OP_REQUEST_STATE:
      (void)USBH_BulkSendData(phost,
                              (uint8_t *)(void *) & (MTP_Handle->ptp.op_container),
                              (uint16_t)MTP_Handle->ptp.op_container.length,
                              MTP_Handle->DataOutPipe,
                              1U);
      MTP_Handle->ptp.state = PTP_OP_REQUEST_WAIT_STATE;
      break;

    case PTP_OP_REQUEST_WAIT_STATE:
      URB_Status = USBH_LL_GetURBState(phost, MTP_Handle->DataOutPipe);

      if (URB_Status == USBH_URB_DONE)
      {
        if (MTP_Handle->ptp.flags == PTP_DP_NODATA)
        {
          MTP_Handle->ptp.state = PTP_RESPONSE_STATE;
        }
        else  if (MTP_Handle->ptp.flags == PTP_DP_SENDDATA)
        {
          MTP_Handle->ptp.state = PTP_DATA_OUT_PHASE_STATE;
        }
        else  if (MTP_Handle->ptp.flags == PTP_DP_GETDATA)
        {
          MTP_Handle->ptp.state = PTP_DATA_IN_PHASE_STATE;
        }
        else
        {
          /* .. */
        }

#if (USBH_USE_OS == 1U)
        USBH_OS_PutMessage(phost, USBH_URB_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      }
      else if (URB_Status == USBH_URB_NOTREADY)
      {
        /* Resend Request */
        MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;

#if (USBH_USE_OS == 1U)
        USBH_OS_PutMessage(phost, USBH_URB_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      }
      else if (URB_Status == USBH_URB_STALL)
      {
        MTP_Handle->ptp.state  = PTP_ERROR;

#if (USBH_USE_OS == 1U)
        USBH_OS_PutMessage(phost, USBH_URB_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      }
      else
      {
      }
      break;

    case PTP_DATA_OUT_PHASE_STATE:

      (void)USBH_BulkSendData(phost,
                              MTP_Handle->ptp.data_ptr,
                              PTP_GetDataOutXferLen(MTP_Handle),
                              MTP_Handle->DataOutPipe,
                              1U);

      MTP_Handle->ptp.state = PTP_DATA_OUT_PHASE_WAIT_STATE;
      break;

    case PTP_DATA_OUT_PHASE_WAIT_STATE:
      URB_Status = USBH_LL_GetURBState(phost, MTP_Handle->DataOutPipe);

      if (URB_Status == USBH_URB_DONE)
      {
        /* Adjust Data pointer and data length */
        if (MTP_Handle->ptp.data_length > MTP_Handle->DataOutEpSize)
        {
          MTP_Handle->ptp.data_ptr += MTP_Handle->DataOutEpSize;
          MTP_Handle->ptp.data_length -= MTP_Handle->DataOutEpSize;
          MTP_Handle->ptp.data_packet += MTP_Handle->DataOutEpSize;

          if (MTP_Handle->ptp.data_packet >= PTP_USB_BULK_PAYLOAD_LEN_READ)
          {
            PTP_BufferFullCallback(phost);
            MTP_Handle->ptp.data_packet = 0U;
            MTP_Handle->ptp.iteration++;
          }
        }
        else
        {
          MTP_Handle->ptp.data_length = 0U;
        }

        /* More Data To be Sent */
        if (MTP_Handle->ptp.data_length > 0U)
        {
          (void)USBH_BulkSendData(phost,
                                  MTP_Handle->ptp.data_ptr,
                                  PTP_GetDataOutXferLen(MTP_Handle),
                                  MTP_Handle->DataOutPipe,
                                  1U);
        }
        else
        {
          /* If value was 0, and successful transfer, then change the state */
          MTP_Handle->ptp.state  = PTP_RESPONSE_STATE;
        }

#if (USBH_USE_OS == 1U)
        USBH_OS_PutMessage(phost, USBH_URB_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      }
      else if (URB_Status == USBH_URB_NOTREADY)
      {
        /* Resend same data */
        MTP_Handle->ptp.state = PTP_DATA_OUT_PHASE_STATE;

#if (USBH_USE_OS == 1U)
        USBH_OS_PutMessage(phost, USBH_URB_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      }
      else if (URB_Status == USBH_URB_STALL)
      {
        MTP_Handle->ptp.state  = PTP_ERROR;

#if (USBH_USE_OS == 1U)
        USBH_OS_PutMessage(phost, USBH_URB_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      }
      else
      {
        /* .. */
      }
      break;

    case PTP_DATA_IN_PHASE_STATE:
      /* Send first packet */
      (void)USBH_BulkReceiveData(phost,
                                 MTP_Handle->ptp.data_ptr,
                                 MTP_Handle->DataInEpSize,
                                 MTP_Handle->DataInPipe);

#if defined (USBH_IN_NAK_PROCESS) && (USBH_IN_NAK_PROCESS == 1U)
      phost->NakTimer = phost->Timer;
#endif  /* defined (USBH_IN_NAK_PROCESS) && (USBH_IN_NAK_PROCESS == 1U) */

      MTP_Handle->ptp.state  = PTP_DATA_IN_PHASE_WAIT_STATE;
      break;

    case PTP_DATA_IN_PHASE_WAIT_STATE:
      URB_Status = USBH_LL_GetURBState(phost, MTP_Handle->DataInPipe);

      if (URB_Status == USBH_URB_DONE)
      {
        len = USBH_LL_GetLastXferSize(phost, MTP_Handle->DataInPipe);

        if (MTP_Handle->ptp.data_packet_counter++ == 0U)
        {
          /* This is the first packet; so retrieve exact data length from payload */
          MTP_Handle->ptp.data_length = *(uint32_t *)(void *)(MTP_Handle->ptp.data_ptr);

          if ((MTP_Handle->ptp.op_container.code != PTP_OC_GetObject) &&
              (MTP_Handle->ptp.op_container.code != PTP_OC_GetPartialObject))
          {
            /* Non-streaming opcodes decode into the fixed data_container buffer. */
            if (MTP_Handle->ptp.data_length > PTP_USB_BULK_HS_MAX_PACKET_LEN_READ)
            {
              MTP_Handle->ptp.data_length = PTP_USB_BULK_HS_MAX_PACKET_LEN_READ;
            }
          }
          else
          {
            /* The object does not fit in the caller buffer: the device still sends the
               whole data phase, so read it in data_container and fail the operation.
               Compare payload sizes so that object_max + header cannot wrap */
            if ((MTP_Handle->ptp.data_length > PTP_USB_BULK_HDR_LEN) &&
                ((MTP_Handle->ptp.data_length - PTP_USB_BULK_HDR_LEN) > MTP_Handle->ptp.object_max))
            {
              MTP_Handle->ptp.data_discard = 1U;
            }
          }

          MTP_Handle->ptp.iteration = 0U;
        }

        if ((len >=  MTP_Handle->DataInEpSize) && (MTP_Handle->ptp.data_length > 0U))
        {
          MTP_Handle->ptp.data_ptr += len;

          if (len >= MTP_Handle->ptp.data_length)
          {
            MTP_Handle->ptp.data_length = 0U;
          }
          else
          {
            MTP_Handle->ptp.data_length -= len;
          }

          MTP_Handle->ptp.data_packet += len;

          if (MTP_Handle->ptp.data_discard != 0U)
          {
            /* Dropped data: always received at the start of data_container */
            MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
            MTP_Handle->ptp.data_packet = 0U;
          }

          /* data_container is full: data_packet also counts its 12-byte header */
          if (MTP_Handle->ptp.data_packet >= PTP_USB_BULK_HS_MAX_PACKET_LEN_READ)
          {
            PTP_BufferFullCallback(phost);
            MTP_Handle->ptp.data_packet = 0U;
            MTP_Handle->ptp.iteration++;
          }

          if (MTP_Handle->ptp.data_length > 0U)
          {
            uint16_t rx_size = MTP_Handle->DataInEpSize;

            if ((uint32_t)rx_size > MTP_Handle->ptp.data_length)
            {
              rx_size = (uint16_t)MTP_Handle->ptp.data_length;
            }

            /* Bytes are still expected: continue receiving data, but never
               request more than the bytes still remaining in this transfer
               (rx_size), or a device that keeps sending data past its own
               declared/bounded length can drive data_ptr past the end of
               the destination buffer. */
            (void)USBH_BulkReceiveData(phost,
                                       MTP_Handle->ptp.data_ptr,
                                       rx_size,
                                       MTP_Handle->DataInPipe);

#if defined (USBH_IN_NAK_PROCESS) && (USBH_IN_NAK_PROCESS == 1U)
            phost->NakTimer = phost->Timer;
#endif  /* defined (USBH_IN_NAK_PROCESS) && (USBH_IN_NAK_PROCESS == 1U) */
          }
          else
          {
            /* All declared data has been received: do not post another IN
               transfer (which would write past the data container for
               non-streaming opcodes). Proceed to the response phase. */
            MTP_Handle->ptp.state = PTP_RESPONSE_STATE;

#if (USBH_USE_OS == 1U)
            USBH_OS_PutMessage(phost, USBH_URB_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
          }
        }
        else
        {
          if (len >= MTP_Handle->ptp.data_length)
          {
            MTP_Handle->ptp.data_length = 0U;
          }
          else
          {
            MTP_Handle->ptp.data_length -= len;
          }

          MTP_Handle->ptp.state = PTP_RESPONSE_STATE;

#if (USBH_USE_OS == 1U)
          USBH_OS_PutMessage(phost, USBH_URB_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
        }
      }
#if defined (USBH_IN_NAK_PROCESS) && (USBH_IN_NAK_PROCESS == 1U)
      else if (URB_Status == USBH_URB_NAK_WAIT)
      {
        MTP_Handle->ptp.state = PTP_DATA_IN_PHASE_WAIT_STATE;

        if ((phost->Timer - phost->NakTimer) > phost->NakTimeout)
        {
          phost->NakTimer = phost->Timer;
          USBH_ActivatePipe(phost, MTP_Handle->DataInPipe);
        }

#if (USBH_USE_OS == 1U)
        USBH_OS_PutMessage(phost, USBH_URB_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      }
#endif /* defined (USBH_IN_NAK_PROCESS) && (USBH_IN_NAK_PROCESS == 1U) */
      else if (URB_Status == USBH_URB_STALL)
      {
        MTP_Handle->ptp.state  = PTP_ERROR;

#if (USBH_USE_OS == 1U)
        USBH_OS_PutMessage(phost, USBH_URB_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      }
      else
      {
        /* .. */
      }
      break;

    case PTP_RESPONSE_STATE:
      /* A response container has at most 5 parameters: never receive more than its size */
      (void)USBH_BulkReceiveData(phost,
                                 (uint8_t *)(void *) & (MTP_Handle->ptp.resp_container),
                                 (uint16_t)sizeof(MTP_Handle->ptp.resp_container),
                                 MTP_Handle->DataInPipe);

      MTP_Handle->ptp.state = PTP_RESPONSE_WAIT_STATE;

#if defined (USBH_IN_NAK_PROCESS) && (USBH_IN_NAK_PROCESS == 1U)
      phost->NakTimer = phost->Timer;
#endif  /* defined (USBH_IN_NAK_PROCESS) && (USBH_IN_NAK_PROCESS == 1U) */
      break;

    case PTP_RESPONSE_WAIT_STATE:
      URB_Status = USBH_LL_GetURBState(phost, MTP_Handle->DataInPipe);

      if (URB_Status == USBH_URB_DONE)
      {
        (void)USBH_PTP_GetResponse(phost, &ptp_container);

        /* An object larger than the caller buffer was dropped: the operation fails */
        if ((ptp_container.Code == PTP_RC_OK) && (MTP_Handle->ptp.data_discard == 0U))
        {
          status = USBH_OK;
        }
        else
        {
          status = USBH_FAIL;
        }
        MTP_Handle->ptp.req_state = PTP_REQ_SEND;
      }
#if defined (USBH_IN_NAK_PROCESS) && (USBH_IN_NAK_PROCESS == 1U)
      else if (URB_Status == USBH_URB_NAK_WAIT)
      {
        MTP_Handle->ptp.state = PTP_RESPONSE_WAIT_STATE;

        if ((phost->Timer - phost->NakTimer) > phost->NakTimeout)
        {
          phost->NakTimer = phost->Timer;
          USBH_ActivatePipe(phost, MTP_Handle->DataInPipe);
        }

#if (USBH_USE_OS == 1U)
        USBH_OS_PutMessage(phost, USBH_URB_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      }
#endif /* defined (USBH_IN_NAK_PROCESS) && (USBH_IN_NAK_PROCESS == 1U) */
      else if (URB_Status == USBH_URB_STALL)
      {
        MTP_Handle->ptp.state  = PTP_ERROR;

#if (USBH_USE_OS == 1U)
        USBH_OS_PutMessage(phost, USBH_URB_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      }
      else
      {
        /* .. */
      }
      break;

    case PTP_ERROR:
      MTP_Handle->ptp.req_state = PTP_REQ_SEND;
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_OpenSession
  *         Open a new session
  * @param  phost: Host handle
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_SendRequest(USBH_HandleTypeDef *phost, PTP_ContainerTypedef  *req)
{
  USBH_StatusTypeDef status = USBH_OK;
  MTP_HandleTypeDef *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;

  /* Clear PTP Data container*/
  (void)USBH_memset(&(MTP_Handle->ptp.op_container), 0, sizeof(PTP_OpContainerTypedef));
  MTP_Handle->ptp.data_discard = 0U;

  /* build appropriate USB container */
  MTP_Handle->ptp.op_container.length = PTP_USB_BULK_REQ_LEN - ((sizeof(uint32_t) * (5U - (uint32_t)req->Nparam)));
  MTP_Handle->ptp.op_container.type = PTP_USB_CONTAINER_COMMAND;
  MTP_Handle->ptp.op_container.code = req->Code;
  MTP_Handle->ptp.op_container.trans_id = req->Transaction_ID;
  MTP_Handle->ptp.op_container.param1 = req->Param1;
  MTP_Handle->ptp.op_container.param2 = req->Param2;
  MTP_Handle->ptp.op_container.param3 = req->Param3;
  MTP_Handle->ptp.op_container.param4 = req->Param4;
  MTP_Handle->ptp.op_container.param5 = req->Param5;

  return status;
}

/**
  * @brief  USBH_PTP_OpenSession
  *         Open a new session
  * @param  phost: Host handle
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetResponse(USBH_HandleTypeDef *phost, PTP_ContainerTypedef  *resp)
{
  USBH_StatusTypeDef status = USBH_OK;
  MTP_HandleTypeDef  *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;

  /* build an appropriate PTPContainer */
  resp->Code = MTP_Handle->ptp.resp_container.code;
  resp->SessionID = MTP_Handle->ptp.session_id;
  resp->Transaction_ID = MTP_Handle->ptp.resp_container.trans_id;
  resp->Param1 = MTP_Handle->ptp.resp_container.param1;
  resp->Param2 = MTP_Handle->ptp.resp_container.param2;
  resp->Param3 = MTP_Handle->ptp.resp_container.param3;
  resp->Param4 = MTP_Handle->ptp.resp_container.param4;
  resp->Param5 = MTP_Handle->ptp.resp_container.param5;

  return status;
}

/**
  * @brief  PTP_GetDataOutXferLen
  *         Length of the next data phase OUT transfer: the endpoint size,
  *         limited to the number of bytes still to send
  * @param  MTP_Handle: MTP handle
  * @retval Length to send
  */
static uint16_t PTP_GetDataOutXferLen(MTP_HandleTypeDef *MTP_Handle)
{
  uint32_t len = MTP_Handle->DataOutEpSize;

  if (len > MTP_Handle->ptp.data_length)
  {
    len = MTP_Handle->ptp.data_length;
  }

  return (uint16_t)len;
}

/**
  * @brief  PTP_GetReceivedPayloadLen
  *         Number of payload bytes received in the data container by the
  *         last data IN phase of a non-streaming operation. data_length is
  *         set from the container length (limited to the container size)
  *         when the first packet is received and reduced by each packet.
  * @param  MTP_Handle: MTP handle
  * @retval Number of valid bytes in data_container.payload.data
  */
static uint32_t PTP_GetReceivedPayloadLen(MTP_HandleTypeDef *MTP_Handle)
{
  uint32_t expected = MTP_Handle->ptp.data_container.length;
  uint32_t received;

  if (expected > PTP_USB_BULK_HS_MAX_PACKET_LEN_READ)
  {
    expected = PTP_USB_BULK_HS_MAX_PACKET_LEN_READ;
  }

  if (MTP_Handle->ptp.data_length > expected)
  {
    return 0U;
  }

  received = expected - MTP_Handle->ptp.data_length;

  return (received > PTP_USB_BULK_HDR_LEN) ? (received - PTP_USB_BULK_HDR_LEN) : 0U;
}

/**
  * @brief  The function informs user that data buffer is full
  *  @param  phost: host handle
  * @retval None
  */
static void PTP_BufferFullCallback(USBH_HandleTypeDef *phost)
{
  MTP_HandleTypeDef *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  uint32_t payload_len;

  switch (MTP_Handle->ptp.op_container.code)
  {
    case PTP_OC_GetDeviceInfo:
      PTP_DecodeDeviceInfo(phost, &(MTP_Handle->info.devinfo));
      break;

    case PTP_OC_GetPartialObject:
    case PTP_OC_GetObject:

      /* first packet is in the PTP data payload buffer */
      if (MTP_Handle->ptp.iteration == 0U)
      {
        payload_len = PTP_USB_BULK_PAYLOAD_LEN_READ;

        /* Never more than the caller object buffer capacity, nothing when it is 0 */
        if (payload_len > MTP_Handle->ptp.object_max)
        {
          payload_len = MTP_Handle->ptp.object_max;
        }

        /* copy it to object */
        (void)USBH_memcpy(MTP_Handle->ptp.object_ptr, MTP_Handle->ptp.data_container.payload.data,
                          payload_len);

        /* next packet should be directly copied to object */
        MTP_Handle->ptp.data_ptr = (MTP_Handle->ptp.object_ptr + PTP_USB_BULK_PAYLOAD_LEN_READ);
      }
      break;

    case PTP_OC_SendObject:
      /* first packet is in the PTP data payload buffer */
      if (MTP_Handle->ptp.iteration == 0U)
      {
        /* next packet should be directly copied to object */
        MTP_Handle->ptp.data_ptr = (MTP_Handle->ptp.object_ptr + PTP_USB_BULK_PAYLOAD_LEN_READ);
      }
      break;

    default:
      break;
  }
}

/**
  * @brief  PTP_GetDeviceInfo
  *         Gets device info dataset and fills deviceinfo structure.
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval None
  */
static void PTP_DecodeDeviceInfo(USBH_HandleTypeDef *phost, PTP_DeviceInfoTypedef *dev_info)
{
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  uint8_t *data = MTP_Handle->ptp.data_container.payload.data;
  uint32_t totallen;
  uint16_t len;

  /* Max device info is PTP_USB_BULK_HS_MAX_PACKET_LEN_READ */
  USBH_DbgLog(" MTP device info size exceeds internal buffer size.\
               only available data are decoded.");

  if (MTP_Handle->ptp.iteration == 0U)
  {
    dev_info->StandardVersion = LE16(&data[PTP_di_StandardVersion]);
    dev_info->VendorExtensionID = LE32(&data[PTP_di_VendorExtensionID]);
    dev_info->VendorExtensionVersion = LE16(&data[PTP_di_VendorExtensionVersion]);
    PTP_GetString(dev_info->VendorExtensionDesc, &data[PTP_di_VendorExtensionDesc], &len, PTP_MAX_STR_SIZE,
                  PTP_RemBytes(PTP_di_VendorExtensionDesc));

    totallen = (uint32_t)(len * 2U) + 1U;
    dev_info->FunctionalMode = LE16(&data[PTP_di_FunctionalMode + totallen]);
    dev_info->OperationsSupported_len = PTP_GetArray16((uint16_t *)(void *)&dev_info->OperationsSupported,
                                                       data, PTP_di_OperationsSupported + totallen,
                                                       PTP_SUPPORTED_OPERATIONS_NBR,
                                                       PTP_USB_BULK_PAYLOAD_LEN_READ);

    totallen = totallen + (dev_info->OperationsSupported_len * sizeof(uint16_t)) + sizeof(uint32_t);
    dev_info->EventsSupported_len = PTP_GetArray16((uint16_t *)(void *)&dev_info->EventsSupported,
                                                   data, PTP_di_OperationsSupported + totallen,
                                                   PTP_SUPPORTED_EVENTS_NBR,
                                                   PTP_USB_BULK_PAYLOAD_LEN_READ);

    totallen = totallen + (dev_info->EventsSupported_len * sizeof(uint16_t)) + sizeof(uint32_t);
    dev_info->DevicePropertiesSupported_len = PTP_GetArray16((uint16_t *)(void *)&dev_info->DevicePropertiesSupported,
                                                             data, PTP_di_OperationsSupported + totallen,
                                                             PTP_SUPPORTED_PROPRIETIES_NBR,
                                                             PTP_USB_BULK_PAYLOAD_LEN_READ);

    totallen = totallen + (dev_info->DevicePropertiesSupported_len * sizeof(uint16_t)) + sizeof(uint32_t);

    dev_info->CaptureFormats_len = PTP_GetArray16((uint16_t *)(void *)&dev_info->CaptureFormats,
                                                  data, PTP_di_OperationsSupported + totallen,
                                                  PTP_CAPTURE_FORMATS_NBR,
                                                  PTP_USB_BULK_PAYLOAD_LEN_READ);

    totallen = totallen + (dev_info->CaptureFormats_len * sizeof(uint16_t)) + sizeof(uint32_t);
    dev_info->ImageFormats_len =  PTP_GetArray16((uint16_t *)(void *)&dev_info->ImageFormats,
                                                 data, PTP_di_OperationsSupported + totallen,
                                                 PTP_IMAGE_FORMATS_NBR,
                                                 PTP_USB_BULK_PAYLOAD_LEN_READ);

    totallen = totallen + (dev_info->ImageFormats_len * sizeof(uint16_t)) + sizeof(uint32_t);
    PTP_GetString(dev_info->Manufacturer, &data[PTP_di_OperationsSupported + totallen], &len, PTP_MAX_STR_SIZE,
                  PTP_RemBytes(PTP_di_OperationsSupported + totallen));

    totallen += (uint32_t)(len * 2U) + 1U;
    PTP_GetString(dev_info->Model, &data[PTP_di_OperationsSupported + totallen], &len, PTP_MAX_STR_SIZE,
                  PTP_RemBytes(PTP_di_OperationsSupported + totallen));

    totallen += (uint32_t)(len * 2U) + 1U;
    PTP_GetString(dev_info->DeviceVersion, &data[PTP_di_OperationsSupported + totallen], &len, PTP_MAX_STR_SIZE,
                  PTP_RemBytes(PTP_di_OperationsSupported + totallen));

    totallen += (uint32_t)(len * 2U) + 1U;
    PTP_GetString(dev_info->SerialNumber, &data[PTP_di_OperationsSupported + totallen], &len, PTP_MAX_STR_SIZE,
                  PTP_RemBytes(PTP_di_OperationsSupported + totallen));
  }
}

/**
  * @brief  PTP_GetStorageIDs
  *         Gets Storage Ids and fills stor_ids structure.
  * @param  phost: Host handle
  * @param  stor_ids: Storage IDsstructure
  * @retval None
  */
static void PTP_GetStorageIDs(USBH_HandleTypeDef *phost, PTP_StorageIDsTypedef *stor_ids)
{
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  uint8_t *data = MTP_Handle->ptp.data_container.payload.data;

  stor_ids->n = PTP_GetArray32(stor_ids->Storage, data, 0U, PTP_MAX_STORAGE_UNITS_NBR,
                               PTP_USB_BULK_PAYLOAD_LEN_READ);
}


/**
  * @brief  PTP_GetStorageInfo
  *         Gets Storage Info and fills stor_info structure.
  * @param  phost: Host handle
  * @param  stor_ids: Storage IDsstructure
  * @retval None
  */
static void PTP_GetStorageInfo(USBH_HandleTypeDef *phost, uint32_t storage_id, PTP_StorageInfoTypedef *stor_info)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(storage_id);

  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  uint8_t *data = MTP_Handle->ptp.data_container.payload.data;
  uint16_t len;

  stor_info->StorageType = LE16(&data[PTP_si_StorageType]);
  stor_info->FilesystemType = LE16(&data[PTP_si_FilesystemType]);
  stor_info->AccessCapability = LE16(&data[PTP_si_AccessCapability]);
  stor_info->MaxCapability = LE64(&data[PTP_si_MaxCapability]);
  stor_info->FreeSpaceInBytes = LE64(&data[PTP_si_FreeSpaceInBytes]);
  stor_info->FreeSpaceInImages = LE32(&data[PTP_si_FreeSpaceInImages]);

  PTP_GetString(stor_info->StorageDescription, &data[PTP_si_StorageDescription], &len, PTP_MAX_STR_SIZE,
                PTP_RemBytes(PTP_si_StorageDescription));
  PTP_GetString(stor_info->VolumeLabel, &data[PTP_si_StorageDescription + (len * 2U) + 1U], &len, PTP_MAX_STR_SIZE,
                PTP_RemBytes((uint32_t)PTP_si_StorageDescription + ((uint32_t)len * 2U) + 1U));
}

/**
  * @brief  PTP_GetObjectInfo
  *         Gets objectInfo and fills object_info structure.
  * @param  phost: Host handle
  * @param  object_info: object info structure
  * @retval None
  */
static void PTP_GetObjectInfo(USBH_HandleTypeDef *phost, PTP_ObjectInfoTypedef *object_info)
{
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  uint8_t *data = MTP_Handle->ptp.data_container.payload.data;
  uint16_t filenamelen;

  object_info->StorageID = LE32(&data[PTP_oi_StorageID]);
  object_info->ObjectFormat = LE16(&data[PTP_oi_ObjectFormat]);
  object_info->ProtectionStatus = LE16(&data[PTP_oi_ProtectionStatus]);
  object_info->ObjectCompressedSize = LE32(&data[PTP_oi_ObjectCompressedSize]);

  /* Some devices return a non-standard ObjectInfo layout in which fields after the
     32-bit ObjectCompressedSize are shifted by four bytes. Detect the shifted
     filename length and parse the remaining fields from the adjusted layout. */
  if ((data[PTP_oi_filenamelen] == 0U) && (data[PTP_oi_filenamelen + 4U] != 0U))
  {
    data += 4;
  }

  object_info->ThumbFormat = LE16(&data[PTP_oi_ThumbFormat]);
  object_info->ThumbCompressedSize = LE32(&data[PTP_oi_ThumbCompressedSize]);
  object_info->ThumbPixWidth = LE32(&data[PTP_oi_ThumbPixWidth]);
  object_info->ThumbPixHeight = LE32(&data[PTP_oi_ThumbPixHeight]);
  object_info->ImagePixWidth = LE32(&data[PTP_oi_ImagePixWidth]);
  object_info->ImagePixHeight = LE32(&data[PTP_oi_ImagePixHeight]);
  object_info->ImageBitDepth = LE32(&data[PTP_oi_ImageBitDepth]);
  object_info->ParentObject = LE32(&data[PTP_oi_ParentObject]);
  object_info->AssociationType = LE16(&data[PTP_oi_AssociationType]);
  object_info->AssociationDesc = LE32(&data[PTP_oi_AssociationDesc]);
  object_info->SequenceNumber = LE32(&data[PTP_oi_SequenceNumber]);

  PTP_GetString(object_info->Filename, &data[PTP_oi_filenamelen], &filenamelen, PTP_MAX_STR_SIZE,
                PTP_RemBytes((uint32_t)(data - MTP_Handle->ptp.data_container.payload.data) + PTP_oi_filenamelen));
}


/**
  * @brief  PTP_GetObjectPropDesc
  *         Gets objectInfo and fills object_info structure.
  * @param  phost: Host handle
  * @param  opd: object prop descriptor structure
  * @retval None
  */
static void PTP_GetObjectPropDesc(USBH_HandleTypeDef *phost, PTP_ObjectPropDescTypeDef *opd, uint32_t opdlen)
{
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  uint8_t *data = MTP_Handle->ptp.data_container.payload.data;
  uint32_t offset = 0U, i;
  uint32_t limit;

  limit = (opdlen < PTP_USB_BULK_PAYLOAD_LEN_READ) ? opdlen : PTP_USB_BULK_PAYLOAD_LEN_READ;

  opd->ObjectPropertyCode = LE16(&data[PTP_opd_ObjectPropertyCode]);
  opd->DataType = LE16(&data[PTP_opd_DataType]);
  opd->GetSet = *(uint8_t *)(&data[PTP_opd_GetSet]);

  offset = PTP_opd_FactoryDefaultValue;
  (void)PTP_GetDevicePropValue(phost, &offset, opdlen, &opd->FactoryDefaultValue, opd->DataType);

  /* GroupCode (4) + FormFlag (1) must fit in the buffer before being read. */
  if ((offset > limit) || ((limit - offset) < (sizeof(uint32_t) + sizeof(uint8_t))))
  {
    return;
  }

  opd->GroupCode = LE32(&data[offset]);
  offset += sizeof(uint32_t);

  opd->FormFlag = *(uint8_t *)(&data[offset]);
  offset += sizeof(uint8_t);

  switch (opd->FormFlag)
  {
    case PTP_OPFF_Range:
      (void)PTP_GetDevicePropValue(phost, &offset, opdlen, &opd->FORM.Range.MinimumValue, opd->DataType);
      (void)PTP_GetDevicePropValue(phost, &offset, opdlen, &opd->FORM.Range.MaximumValue, opd->DataType);
      (void)PTP_GetDevicePropValue(phost, &offset, opdlen, &opd->FORM.Range.StepSize, opd->DataType);
      break;

    case PTP_OPFF_Enumeration:

      /* NumberOfValues (2) must fit before being read. */
      if ((offset > limit) || ((limit - offset) < sizeof(uint16_t)))
      {
        break;
      }

      opd->FORM.Enum.NumberOfValues = LE16(&data[offset]);
      offset += sizeof(uint16_t);

      for (i = 0U; i < opd->FORM.Enum.NumberOfValues; i++)
      {
        if (i >= PTP_SUPPORTED_PROPRIETIES_NBR)
        {
          break;
        }

        if (PTP_GetDevicePropValue(phost, &offset, opdlen, &opd->FORM.Enum.SupportedValue[i], opd->DataType) == 0U)
        {
          break;
        }
      }

      /* Report only the values stored in SupportedValue[] */
      opd->FORM.Enum.NumberOfValues = (uint16_t)i;
      break;

    default:
      break;
  }
}

/**
  * @brief  PTP_GetDevicePropValue
  *         Gets objectInfo and fills object_info structure.
  * @param  phost: Host handle
  * @param  opd: object prop descriptor structure
  * @retval 1 when a value was decoded, 0 when not enough data or unknown type
  */
static uint8_t PTP_GetDevicePropValue(USBH_HandleTypeDef *phost,
                                      uint32_t *offset,
                                      uint32_t total,
                                      PTP_PropertyValueTypedef *value,
                                      uint16_t datatype)
{
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  uint8_t *data = MTP_Handle->ptp.data_container.payload.data;
  uint16_t len;
  uint32_t limit;
  uint32_t width;

  limit = (total < PTP_USB_BULK_PAYLOAD_LEN_READ) ? total : PTP_USB_BULK_PAYLOAD_LEN_READ;

  switch (datatype)
  {
    case PTP_DTC_INT8:
    case PTP_DTC_UINT8:
      width = 1U;
      break;
    case PTP_DTC_INT16:
    case PTP_DTC_UINT16:
      width = 2U;
      break;
    case PTP_DTC_INT32:
    case PTP_DTC_UINT32:
      width = 4U;
      break;
    case PTP_DTC_INT64:
    case PTP_DTC_UINT64:
      width = 8U;
      break;
    case PTP_DTC_UINT128:
    case PTP_DTC_INT128:
      width = 16U;
      break;
    default:
      width = 0U;
      break;
  }

  /* For fixed-width scalar types, stop if the read would exceed the buffer. */
  if ((datatype != PTP_DTC_STR) && (width != 0U))
  {
    if ((*offset > limit) || ((limit - *offset) < width))
    {
      *offset = limit;
      return 0U;
    }
  }

  switch (datatype)
  {
    case PTP_DTC_INT8:
      value->i8 = *(int8_t *)(void *) & (data[*offset]);
      *offset += 1U;
      break;
    case PTP_DTC_UINT8:
      value->u8 = *(uint8_t *) & (data[*offset]);
      *offset += 1U;
      break;
    case PTP_DTC_INT16:
      value->i16 = *(int16_t *)(void *) & (data[*offset]);
      *offset += 2U;
      break;
    case PTP_DTC_UINT16:
      value->u16 = LE16(&(data[*offset]));
      *offset += 2U;
      break;
    case PTP_DTC_INT32:
      value->i32 = *(int32_t *)(void *)(&(data[*offset]));
      *offset += 4U;
      break;
    case PTP_DTC_UINT32:
      value->u32 = LE32(&(data[*offset]));
      *offset += 4U;
      break;
    case PTP_DTC_INT64:
      value->i64 = *(int64_t *)(void *)(&(data[*offset]));
      *offset += 8U;
      break;
    case PTP_DTC_UINT64:
      value->u64 = LE64(&(data[*offset]));
      *offset += 8U;
      break;

    case PTP_DTC_UINT128:
      *offset += 16U;
      break;
    case PTP_DTC_INT128:
      *offset += 16U;
      break;

    case PTP_DTC_STR:

      PTP_GetString((uint8_t *)(void *)value->str, (uint8_t *) & (data[*offset]), &len, PTP_MAX_STR_SIZE,
                    (limit > *offset) ? (limit - *offset) : 0U);
      *offset += (uint32_t)(len * 2U) + 1U;
      break;
    default:
      return 0U;
  }

  return 1U;
}


/**
  * @brief  PTP_GetDevicePropValue
  *         Gets objectInfo and fills object_info structure.
  * @param  phost: Host handle
  * @param  opd: object prop descriptor structure
  * @retval None
  */
static uint32_t PTP_GetObjectPropList(USBH_HandleTypeDef *phost,
                                      MTP_PropertiesTypedef *props,
                                      uint32_t len,
                                      uint32_t max_props)
{
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  uint8_t *data = MTP_Handle->ptp.data_container.payload.data;
  uint32_t prop_count;
  uint32_t offset = 0U, start, i;

  prop_count = LE32(data);

  if (prop_count == 0U)
  {
    return 0U;
  }

  if (len < sizeof(uint32_t))
  {
    return 0U;
  }

  if (prop_count > max_props)
  {
    prop_count = max_props;
  }

  data += sizeof(uint32_t);
  len -= sizeof(uint32_t);

  for (i = 0U; i < prop_count; i++)
  {
    if (len < sizeof(uint32_t))
    {
      return i;
    }

    props[i].ObjectHandle = LE32(data);
    data += sizeof(uint32_t);
    len -= sizeof(uint32_t);

    if (len < sizeof(uint16_t))
    {
      return i;
    }

    props[i].property = LE16(data);
    data += sizeof(uint16_t);
    len -= sizeof(uint16_t);

    if (len < sizeof(uint16_t))
    {
      return i;
    }

    props[i].datatype = LE16(data);
    data += sizeof(uint16_t);
    len -= sizeof(uint16_t);

    /* The value starts at the current position in the payload */
    offset = (uint32_t)(data - MTP_Handle->ptp.data_container.payload.data);
    start = offset;

    (void)PTP_GetDevicePropValue(phost, &offset, start + len, &props[i].propval, props[i].datatype);

    if ((offset - start) > len)
    {
      return i;
    }

    data += (offset - start);
    len -= (offset - start);
  }

  return prop_count;
}

/**
  * @brief  PTP_RemBytes
  *         Returns the number of valid bytes remaining in the PTP payload
  *         data buffer from the given base offset (saturating at 0).
  * @param  base: byte offset into payload.data
  * @retval remaining byte count
  */
static uint32_t PTP_RemBytes(uint32_t base)
{
  return (base < PTP_USB_BULK_PAYLOAD_LEN_READ) ? (PTP_USB_BULK_PAYLOAD_LEN_READ - base) : 0U;
}

/**
  * @brief  PTP_GetString
  *         Gets ASCII String from device payload.
  * @param  str: destination ascii string
  * @param  data: pointer to the source (length-prefixed) UNICODE string
  * @param  len: returned device-reported string length (chars)
  * @param  dest_max: capacity of the destination buffer
  * @param  data_size: number of valid source bytes available from data
  * @retval None
  */
static void PTP_GetString(uint8_t *str, uint8_t *data, uint16_t *len, uint16_t dest_max, uint32_t data_size)
{
  uint16_t strlength;
  uint16_t idx;
  uint32_t maxsrc;

  *len = 0U;

  /* Need at least the 1-byte length prefix inside the source buffer. */
  if (data_size == 0U)
  {
    *str = 0U;
    return;
  }

  *len = data[0];
  strlength = (uint16_t)(2U * (uint32_t)data[0]);
  data++; /* Adjust the offset ignoring the String Len */

  /* Bound against destination capacity. */
  if (strlength > (dest_max - 1U))
  {
    strlength = (uint16_t)(dest_max - 1U);
  }

  /* Bound against the bytes actually available in the source buffer. */
  maxsrc = data_size - 1U;
  if ((uint32_t)strlength > maxsrc)
  {
    strlength = (uint16_t)maxsrc;
  }

  for (idx = 0U; idx < strlength; idx += 2U)
  {
    /* Copy Only the string and ignore the UNICODE ID, hence add the src */
    *str = data[idx];
    str++;
  }
  *str = 0U; /* mark end of string */
}

/**
  * @brief  PTP_GetArray16
  *         Decode a length-prefixed array of 16-bit values from the payload.
  * @param  array: destination array
  * @param  data: source payload buffer
  * @param  offset: byte offset of the array count prefix in data
  * @param  array_max: capacity of the destination array
  * @param  data_size: number of valid bytes in data
  * @retval number of elements written
  */
static uint32_t PTP_GetArray16(uint16_t *array, uint8_t *data, uint32_t offset, uint32_t array_max, uint32_t data_size)
{
  uint32_t size, idx = 0U;
  uint32_t src;

  /* Need the 4-byte count prefix inside the buffer. */
  if ((offset > data_size) || ((data_size - offset) < sizeof(uint32_t)))
  {
    return 0U;
  }

  size = LE32(&data[offset]);

  if (size > array_max)
  {
    size = array_max;
  }

  while (size > idx)
  {
    src = offset + (sizeof(uint16_t) * (idx + 2U));

    /* Stop before reading past the end of the source buffer. */
    if ((src + sizeof(uint16_t)) > data_size)
    {
      break;
    }

    array[idx] = LE16(&data[src]);
    idx++;
  }
  return idx;
}

/**
  * @brief  PTP_GetArray32
  *         Decode a length-prefixed array of 32-bit values from the payload.
  * @param  array: destination array
  * @param  data: source payload buffer
  * @param  offset: byte offset of the array count prefix in data
  * @param  array_max: capacity of the destination array
  * @param  data_size: number of valid bytes in data
  * @retval number of elements written
  */
static uint32_t PTP_GetArray32(uint32_t *array, uint8_t *data, uint32_t offset, uint32_t array_max, uint32_t data_size)
{
  uint32_t size, idx = 0U;
  uint32_t src;

  /* Need the 4-byte count prefix inside the buffer. */
  if ((offset > data_size) || ((data_size - offset) < sizeof(uint32_t)))
  {
    return 0U;
  }

  size = LE32(&data[offset]);

  if (size > array_max)
  {
    size = array_max;
  }

  while (size > idx)
  {
    src = offset + (sizeof(uint32_t) * (idx + 1U));

    /* Stop before reading past the end of the source buffer. */
    if ((src + sizeof(uint32_t)) > data_size)
    {
      break;
    }

    array[idx] = LE32(&data[src]);
    idx++;
  }
  return idx;
}

/*******************************************************************************

                          PTP Requests

  *******************************************************************************/
/**
  * @brief  USBH_PTP_OpenSession
  *         Open a new session
  * @param  phost: Host handle
  * @param  session: Session ID (MUST BE > 0U)
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_OpenSession(USBH_HandleTypeDef *phost, uint32_t session)
{
  USBH_StatusTypeDef   status = USBH_BUSY;
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef  ptp_container;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:
      /* Init session params */
      MTP_Handle->ptp.transaction_id = 0x00000000U;
      MTP_Handle->ptp.session_id = session;
      MTP_Handle->ptp.flags = PTP_DP_NODATA;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_OpenSession;
      ptp_container.SessionID = session;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id ++;
      ptp_container.Param1 = session;
      ptp_container.Nparam = 1U;

      /* convert request packet inti USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_GetDevicePropDesc
  *         Gets object partially
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetDevicePropDesc(USBH_HandleTypeDef *phost,
                                              uint16_t propcode,
                                              PTP_DevicePropDescTypdef *devicepropertydesc)
{
  USBH_StatusTypeDef status = USBH_BUSY;
  MTP_HandleTypeDef *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef ptp_container;
  uint8_t *data = MTP_Handle->ptp.data_container.payload.data;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:
      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_GETDATA;
      MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
      MTP_Handle->ptp.data_length = 0U;
      MTP_Handle->ptp.data_packet_counter = 0U;
      MTP_Handle->ptp.data_packet = 0U;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_GetDevicePropDesc;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id ++;
      ptp_container.Param1 = propcode;
      ptp_container.Nparam = 1U;

      /* convert request packet into USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);

      if (status == USBH_OK)
      {
        devicepropertydesc->DevicePropertyCode = LE16(&data[PTP_dpd_DevicePropertyCode]);
        devicepropertydesc->DataType = LE16(&data[PTP_dpd_DataType]);
        devicepropertydesc->GetSet = *(uint8_t *)(&data[PTP_dpd_GetSet]);
        devicepropertydesc->FormFlag = PTP_DPFF_None;
      }
      break;

    default:
      break;
  }
  return status;
}
/**
  * @brief  USBH_PTP_GetDeviceInfo
  *         Gets device info dataset and fills deviceinfo structure.
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetDeviceInfo(USBH_HandleTypeDef *phost, PTP_DeviceInfoTypedef *dev_info)
{
  USBH_StatusTypeDef status = USBH_BUSY;
  MTP_HandleTypeDef *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef ptp_container;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:
      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_GETDATA;
      MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
      MTP_Handle->ptp.data_length = 0U;
      MTP_Handle->ptp.data_packet_counter = 0U;
      MTP_Handle->ptp.data_packet = 0U;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_GetDeviceInfo;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id++;
      ptp_container.Nparam = 0U;

      /* convert request packet inti USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);

      if (status == USBH_OK)
      {
        PTP_DecodeDeviceInfo(phost, dev_info);
      }
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_GetStorageIds
  *         Gets device info dataset and fills deviceinfo structure.
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetStorageIds(USBH_HandleTypeDef *phost, PTP_StorageIDsTypedef *storage_ids)
{
  USBH_StatusTypeDef status = USBH_BUSY;
  MTP_HandleTypeDef *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef ptp_container;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:
      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_GETDATA;
      MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
      MTP_Handle->ptp.data_length = 0U;
      MTP_Handle->ptp.data_packet_counter = 0U;
      MTP_Handle->ptp.data_packet = 0U;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_GetStorageIDs;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id++;
      ptp_container.Nparam = 0U;

      /* convert request packet inti USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);

      if (status == USBH_OK)
      {
        PTP_GetStorageIDs(phost, storage_ids);
      }
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_GetDeviceInfo
  *         Gets device info dataset and fills deviceinfo structure.
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetStorageInfo(USBH_HandleTypeDef *phost,
                                           uint32_t storage_id,
                                           PTP_StorageInfoTypedef *storage_info)
{
  USBH_StatusTypeDef   status = USBH_BUSY;
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef  ptp_container;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:
      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_GETDATA;
      MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
      MTP_Handle->ptp.data_length = 0U;
      MTP_Handle->ptp.data_packet_counter = 0U;
      MTP_Handle->ptp.data_packet = 0U;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_GetStorageInfo;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id++;
      ptp_container.Param1 = storage_id;
      ptp_container.Nparam = 1U;

      /* convert request packet inti USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);

      if (status == USBH_OK)
      {
        PTP_GetStorageInfo(phost, storage_id, storage_info);
      }
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_GetNumObjects
  *         Gets device info dataset and fills deviceinfo structure.
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetNumObjects(USBH_HandleTypeDef *phost,
                                          uint32_t storage_id,
                                          uint32_t objectformatcode,
                                          uint32_t associationOH,
                                          uint32_t *numobs)
{
  USBH_StatusTypeDef   status = USBH_BUSY;
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef  ptp_container;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:
      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_NODATA;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_GetNumObjects;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id++;
      ptp_container.Param1 = storage_id;
      ptp_container.Param2 = objectformatcode;
      ptp_container.Param3 = associationOH;
      ptp_container.Nparam = 3U;

      /* convert request packet into USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);

      if (status == USBH_OK)
      {
        *numobs = MTP_Handle->ptp.resp_container.param1;
      }
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_GetObjectHandles
  *         Gets device info dataset and fills deviceinfo structure.
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetObjectHandles(USBH_HandleTypeDef *phost,
                                             uint32_t storage_id,
                                             uint32_t objectformatcode,
                                             uint32_t associationOH,
                                             PTP_ObjectHandlesTypedef *objecthandles)
{
  USBH_StatusTypeDef   status = USBH_BUSY;
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef  ptp_container;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:
      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_GETDATA;
      MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
      MTP_Handle->ptp.data_length = 0U;
      MTP_Handle->ptp.data_packet_counter = 0U;
      MTP_Handle->ptp.data_packet = 0U;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_GetObjectHandles;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id++;
      ptp_container.Param1 = storage_id;
      ptp_container.Param2 = objectformatcode;
      ptp_container.Param3 = associationOH;
      ptp_container.Nparam = 3U;

      /* convert request packet into USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);

      if (status == USBH_OK)
      {
        objecthandles->n = PTP_GetArray32(objecthandles->Handler,
                                          MTP_Handle->ptp.data_container.payload.data,
                                          0U, PTP_MAX_HANDLER_NBR,
                                          PTP_USB_BULK_PAYLOAD_LEN_READ);
      }
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_GetObjectInfo
  *         Gets objert info
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetObjectInfo(USBH_HandleTypeDef *phost,
                                          uint32_t handle,
                                          PTP_ObjectInfoTypedef *object_info)
{
  USBH_StatusTypeDef   status = USBH_BUSY;
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef  ptp_container;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:
      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_GETDATA;
      MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
      MTP_Handle->ptp.data_length = 0U;
      MTP_Handle->ptp.data_packet_counter = 0U;
      MTP_Handle->ptp.data_packet = 0U;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_GetObjectInfo;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id++;
      ptp_container.Param1 = handle;
      ptp_container.Nparam = 1U;

      /* convert request packet into USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);

      if (status == USBH_OK)
      {
        PTP_GetObjectInfo(phost, object_info);

        /* Keep the object size: it bounds a following USBH_PTP_GetObject on this handle */
        MTP_Handle->ptp.info_handle = handle;
        MTP_Handle->ptp.info_size = (object_info->ObjectCompressedSize > 0xFFFFFFFFU) ?
                                    0xFFFFFFFFU : (uint32_t)object_info->ObjectCompressedSize;
        MTP_Handle->ptp.info_valid = 1U;
      }
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_DeleteObject
  *         Delete an object.
  * @param  phost: Host handle
  * @param  handle : Object Handle
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_DeleteObject(USBH_HandleTypeDef *phost,
                                         uint32_t handle,
                                         uint32_t objectformatcode)
{
  USBH_StatusTypeDef   status = USBH_BUSY;
  MTP_HandleTypeDef    *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef  ptp_container;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:
      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_NODATA;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_DeleteObject;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id++;
      ptp_container.Param1 = handle;
      ptp_container.Param2 = objectformatcode;
      ptp_container.Nparam = 2U;

      /* convert request packet into USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_GetObject
  *         Gets object
  *         The object buffer must hold USBH_PTP_GETOBJECT_MAX_SIZE bytes
  *         (default PTP_USB_BULK_PAYLOAD_LEN_READ): no more than that is
  *         written, whatever the device declares. When USBH_PTP_GetObjectInfo
  *         was called for the same handle before, no more than the object size
  *         it returned is written either. A larger object is read but not
  *         written, and USBH_FAIL is returned: define
  *         USBH_PTP_GETOBJECT_MAX_SIZE to the object buffer size, or use
  *         USBH_PTP_GetPartialObject with an explicit buffer size.
  * @param  phost: Host handle
  * @param  handle: Object handle
  * @param  object: Object buffer
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetObject(USBH_HandleTypeDef *phost,
                                      uint32_t handle,
                                      uint8_t *object)
{
  USBH_StatusTypeDef status = USBH_BUSY;
  MTP_HandleTypeDef *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef ptp_container;
  uint32_t app_max;
  uint8_t info_size_known;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:

      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_GETDATA;
      MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
      MTP_Handle->ptp.data_length = 0U;
      MTP_Handle->ptp.data_packet_counter = 0U;
      MTP_Handle->ptp.data_packet = 0U;

      /* set object control params */
      MTP_Handle->ptp.object_ptr = object;
      info_size_known = ((MTP_Handle->ptp.info_valid != 0U) &&
                         (MTP_Handle->ptp.info_handle == handle)) ? 1U : 0U;
      MTP_Handle->ptp.object_max = (info_size_known != 0U) ? MTP_Handle->ptp.info_size : 0U;

      /* The application object buffer size, when configured, is never exceeded */
      app_max = (uint32_t)(USBH_PTP_GETOBJECT_MAX_SIZE);
      if ((app_max != 0U) &&
          ((info_size_known == 0U) || (MTP_Handle->ptp.object_max > app_max)))
      {
        MTP_Handle->ptp.object_max = app_max;
      }

      /* No size known for this handle: no more than one data container payload */
      if ((info_size_known == 0U) && (MTP_Handle->ptp.object_max == 0U))
      {
        MTP_Handle->ptp.object_max = PTP_USB_BULK_PAYLOAD_LEN_READ;
      }

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_GetObject;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id++;
      ptp_container.Param1 = handle;
      ptp_container.Nparam = 1U;


      /* convert request packet into USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);

      if (status == USBH_OK)
      {
        /* first packet is in the PTP data payload buffer */
        if (MTP_Handle->ptp.iteration == 0U)
        {
          uint32_t payload_len = MTP_Handle->ptp.data_container.length;
          if (payload_len > PTP_USB_BULK_HDR_LEN)
          {
            payload_len -= PTP_USB_BULK_HDR_LEN;
          }
          else
          {
            payload_len = 0U;
          }

          if (payload_len > PTP_USB_BULK_PAYLOAD_LEN_READ)
          {
            payload_len = PTP_USB_BULK_PAYLOAD_LEN_READ;
          }

          if (payload_len > MTP_Handle->ptp.object_max)
          {
            payload_len = MTP_Handle->ptp.object_max;
          }

          (void)USBH_memcpy(MTP_Handle->ptp.object_ptr,
                            MTP_Handle->ptp.data_container.payload.data,
                            payload_len);
        }
      }
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_GetPartialObject
  *         Gets object partially
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetPartialObject(USBH_HandleTypeDef *phost,
                                             uint32_t handle,
                                             uint32_t offset,
                                             uint32_t maxbytes,
                                             uint8_t *object,
                                             uint32_t *len)
{
  USBH_StatusTypeDef status = USBH_BUSY;
  MTP_HandleTypeDef *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef ptp_container;
  uint32_t payload_len;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:
      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_GETDATA;
      MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
      MTP_Handle->ptp.data_length = 0U;
      MTP_Handle->ptp.data_packet_counter = 0U;
      MTP_Handle->ptp.data_packet = 0U;

      /* set object control params */
      MTP_Handle->ptp.object_ptr = object;
      MTP_Handle->ptp.object_max = maxbytes;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_GetPartialObject;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id++;
      ptp_container.Param1 = handle;
      ptp_container.Param2 = offset;
      ptp_container.Param3 = maxbytes;
      ptp_container.Nparam = 3U;

      /* convert request packet into USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);

      if (status == USBH_OK)
      {
        *len = MTP_Handle->ptp.resp_container.param1;
        /* first packet is in the PTP data payload buffer */
        if (MTP_Handle->ptp.iteration == 0U)
        {
          payload_len = *len;

          if (payload_len > PTP_USB_BULK_PAYLOAD_LEN_READ)
          {
            payload_len = PTP_USB_BULK_PAYLOAD_LEN_READ;
          }

          if (payload_len > maxbytes)
          {
            payload_len = maxbytes;
          }

          /* copy it to object */
          (void)USBH_memcpy(MTP_Handle->ptp.object_ptr,
                            MTP_Handle->ptp.data_container.payload.data, payload_len);
        }
      }
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_GetObjectPropsSupported
  *         Gets object partially
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetObjectPropsSupported(USBH_HandleTypeDef *phost,
                                                    uint16_t ofc,
                                                    uint32_t *propnum,
                                                    uint16_t *props)
{
  USBH_StatusTypeDef status = USBH_BUSY;
  MTP_HandleTypeDef *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef ptp_container;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:
      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_GETDATA;
      MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
      MTP_Handle->ptp.data_length = 0U;
      MTP_Handle->ptp.data_packet_counter = 0U;
      MTP_Handle->ptp.data_packet = 0U;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_GetObjectPropsSupported;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id++;
      ptp_container.Param1 = ofc;
      ptp_container.Nparam = 1U;

      /* convert request packet into USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);

      if (status == USBH_OK)
      {
        *propnum = PTP_GetArray16(props, MTP_Handle->ptp.data_container.payload.data, 0U,
                                  PTP_SUPPORTED_PROPRIETIES_NBR,
                                  PTP_USB_BULK_PAYLOAD_LEN_READ);
      }
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_GetObjectPropDesc
  *         Gets object partially
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetObjectPropDesc(USBH_HandleTypeDef *phost,
                                              uint16_t opc,
                                              uint16_t ofc,
                                              PTP_ObjectPropDescTypeDef *opd)
{
  USBH_StatusTypeDef status = USBH_BUSY;
  MTP_HandleTypeDef *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef ptp_container;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:

      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_GETDATA;
      MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
      MTP_Handle->ptp.data_length = 0U;
      MTP_Handle->ptp.data_packet_counter = 0U;
      MTP_Handle->ptp.data_packet = 0U;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_GetObjectPropDesc;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id++;
      ptp_container.Param1 = opc;
      ptp_container.Param2 = ofc;
      ptp_container.Nparam = 2U;

      /* convert request packet into USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);

      if (status == USBH_OK)
      {
        PTP_GetObjectPropDesc(phost, opd, PTP_GetReceivedPayloadLen(MTP_Handle));
      }
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_GetObjectPropList
  *         Gets object partially
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_GetObjectPropList(USBH_HandleTypeDef *phost,
                                              uint32_t handle,
                                              MTP_PropertiesTypedef *pprops,
                                              uint32_t *nrofprops)
{
  USBH_StatusTypeDef status = USBH_BUSY;
  MTP_HandleTypeDef *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef ptp_container;
  uint32_t prop_count;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:

      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_GETDATA;
      MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
      MTP_Handle->ptp.data_length = 0U;
      MTP_Handle->ptp.data_packet_counter = 0U;
      MTP_Handle->ptp.data_packet = 0U;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_GetObjPropList;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id++;
      ptp_container.Param1 = handle;
      ptp_container.Param2 = 0x00000000U;  /* 0x00000000U should be "all formats" */
      ptp_container.Param3 = 0xFFFFFFFFU;  /* 0xFFFFFFFFU should be "all properties" */
      ptp_container.Param4 = 0x00000000U;
      ptp_container.Param5 = 0xFFFFFFFFU;  /* Return full tree below the Param1 handle */
      ptp_container.Nparam = 5U;

      /* convert request packet into USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);

      if (status == USBH_OK)
      {
        prop_count = PTP_GetObjectPropList(phost, pprops, PTP_GetReceivedPayloadLen(MTP_Handle),
                                           PTP_MAX_NUM_PROPS);

        if (nrofprops != NULL)
        {
          *nrofprops = prop_count;
        }
      }
      break;

    default:
      break;
  }
  return status;
}

/**
  * @brief  USBH_PTP_SendObject
  *         Send an object
  * @param  phost: Host handle
  * @param  dev_info: Device info structure
  * @retval USBH Status
  */
USBH_StatusTypeDef USBH_PTP_SendObject(USBH_HandleTypeDef *phost,
                                       uint32_t handle,
                                       uint8_t *object,
                                       uint32_t size)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(handle);

  USBH_StatusTypeDef status = USBH_BUSY;
  MTP_HandleTypeDef *MTP_Handle = (MTP_HandleTypeDef *)phost->pActiveClassData;
  PTP_ContainerTypedef ptp_container;

  switch (MTP_Handle->ptp.req_state)
  {
    case PTP_REQ_SEND:
      /* Set operation request type */
      MTP_Handle->ptp.flags = PTP_DP_SENDDATA;
      MTP_Handle->ptp.data_ptr = (uint8_t *)(void *) & (MTP_Handle->ptp.data_container);
      MTP_Handle->ptp.data_packet_counter = 0U;
      MTP_Handle->ptp.data_packet = 0U;
      MTP_Handle->ptp.iteration = 0U;

      /* set object control params */
      MTP_Handle->ptp.object_ptr = object;
      MTP_Handle->ptp.data_length = size;

      /* Fill operation request params */
      ptp_container.Code = PTP_OC_SendObject;
      ptp_container.SessionID = MTP_Handle->ptp.session_id;
      ptp_container.Transaction_ID = MTP_Handle->ptp.transaction_id ++;
      ptp_container.Nparam = 0U;

      /* convert request packet into USB raw packet*/
      (void)USBH_PTP_SendRequest(phost, &ptp_container);

      /* Setup State machine and start transfer */
      MTP_Handle->ptp.state = PTP_OP_REQUEST_STATE;
      MTP_Handle->ptp.req_state = PTP_REQ_WAIT;
      status = USBH_BUSY;

#if (USBH_USE_OS == 1U)
      USBH_OS_PutMessage(phost, USBH_STATE_CHANGED_EVENT, 0U, 0U);
#endif /* (USBH_USE_OS == 1U) */
      break;

    case PTP_REQ_WAIT:
      status = USBH_PTP_Process(phost);
      break;

    default:
      break;
  }
  return status;
}
/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */


