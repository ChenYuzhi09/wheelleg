/* Includes ------------------------------------------------------------------*/
#include "remote_control.h"
#include "ramp.h"
#include "stm32h7xx.h"

/* Exported variables ---------------------------------------------------------*/
/**
 * @brief remote control structure variable
 */
Remote_Info_Typedef remote_ctrl = {
    .online_cnt = 0xFAU,
    .rc_lost = true,
};

/**
 * @brief remote control usart RxDMA MultiBuffer
 */
__attribute__((section (".AXI_SRAM"))) uint8_t SBUS_MultiRx_Buf[2][SBUS_RX_BUF_NUM];

/* Private variables ---------------------------------------------------------*/
/**
 * @brief structure that contains the information of keyboard
 */
KeyBoard_Info_Typedef KeyBoard_Info;

/* Private function prototypes -----------------------------------------------*/
static uint8_t AT9S_Channel_To_Switch(uint16_t raw_value);

/**
  * @brief  convert the remote control received message
  * @param  sbus_buf: pointer to a array that contains the information of the received message.
  * @param  remote_ctrl: pointer to a Remote_Info_Typedef structure that
  *         contains the information  for the remote control.
  * @retval none
  */
void DT7_DBUS_TO_RC(volatile const uint8_t* sbus_buf, Remote_Info_Typedef* remote_ctrl)
{
    if (sbus_buf == NULL || remote_ctrl == NULL) return;

    /* Decode and center into local variables first so no task or debugger ever
     * observes the raw un-centered (+1024) values between decode and offset subtraction. */
    int16_t ch[5];
    ch[0] = (int16_t)(((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff) - (int32_t)RC_CH_VALUE_OFFSET);
    ch[1] = (int16_t)((((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff) - (int32_t)RC_CH_VALUE_OFFSET);
    ch[2] = (int16_t)((((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff) - (int32_t)RC_CH_VALUE_OFFSET);
    ch[3] = (int16_t)((((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff) - (int32_t)RC_CH_VALUE_OFFSET);
    ch[4] = (int16_t)(((sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07ff) - (int32_t)RC_CH_VALUE_OFFSET);

    const uint8_t s0 = (uint8_t)((sbus_buf[5] >> 4) & 0x03U);
    const uint8_t s1 = (uint8_t)((sbus_buf[5] >> 6) & 0x03U);

    /* Reject byte-shifted or corrupted DBUS frames before touching remote_ctrl
     * (valid DT7 channels are in [-660, +660] and 3-way switches are in {1, 2, 3}). */
    if (s0 == 0U || s1 == 0U)
    {
        return;
    }
    for (uint8_t i = 0U; i < 5U; ++i)
    {
        if (ch[i] < -660 || ch[i] > 660)
        {
            return;
        }
    }

    /* Publish validated frame fields atomically with interrupts masked. */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    for (uint8_t i = 0U; i < 5U; ++i)
    {
        remote_ctrl->DT7_rc.ch[i] = ch[i];
    }
    /* Count actual DBUS frames, never repeated 2 ms reads of one frame. */
    const uint32_t now = HAL_GetTick();
    if (remote_ctrl->rc_lost || !remote_ctrl->switch_frames ||
        now - remote_ctrl->switch_last_ms > DT7_SWITCH_GAP_MS ||
        remote_ctrl->DT7_rc.s[0] != s0 || remote_ctrl->DT7_rc.s[1] != s1)
    {
        remote_ctrl->switch_frames = 0;
        remote_ctrl->switch_since_ms = now;
    }
    if (remote_ctrl->switch_frames < UINT8_MAX) ++remote_ctrl->switch_frames;
    remote_ctrl->switch_last_ms = now;
    remote_ctrl->DT7_rc.s[0] = s0;
    remote_ctrl->DT7_rc.s[1] = s1;

    /* Mouse axis: X, Y, Z */
    remote_ctrl->mouse.x = (int16_t)(sbus_buf[6] | (sbus_buf[7] << 8));
    remote_ctrl->mouse.y = (int16_t)(sbus_buf[8] | (sbus_buf[9] << 8));
    remote_ctrl->mouse.z = (int16_t)(sbus_buf[10] | (sbus_buf[11] << 8));

    /* Mouse Left, Right Is Press */
    remote_ctrl->mouse.press_l = sbus_buf[12];
    remote_ctrl->mouse.press_r = sbus_buf[13];

    /* KeyBoard value */
    remote_ctrl->key.v = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));

    /* Reset online watchdog only on valid frames. */
    remote_ctrl->online_cnt = 0xFAU;
    remote_ctrl->rc_lost = false;

    __set_PRIMASK(primask);
}

//------------------------------------------------------------------------------

void AT9S_SBUS_TO_RC(volatile const uint8_t* sbus_buf, Remote_Info_Typedef* remote_ctrl)
{
    if (remote_ctrl == NULL) return;

    //     有效数据                    帧头                         遥控器状态
    if (sbus_buf == NULL || sbus_buf[0] != 0x0FU || ((sbus_buf[23] & 0x0CU) != 0U))
    {
        memset(remote_ctrl, 0, sizeof(Remote_Info_Typedef));
        remote_ctrl->rc_lost = true;
        return;
    }

    /* Bytes 1..22 contain sixteen consecutive 11-bit channels. */
    remote_ctrl->AT9S_rc.value[0] = (int16_t)((sbus_buf[1] | (sbus_buf[2] << 8U)) & 0x07FFU);
    remote_ctrl->AT9S_rc.value[1] = (int16_t)(((sbus_buf[2] >> 3U) | (sbus_buf[3] << 5U)) & 0x07FFU);
    remote_ctrl->AT9S_rc.value[2] = (int16_t)(((sbus_buf[3] >> 6U) | (sbus_buf[4] << 2U) | (sbus_buf[5] << 10U)) &
        0x07FFU);
    remote_ctrl->AT9S_rc.value[3] = (int16_t)(((sbus_buf[5] >> 1U) | (sbus_buf[6] << 7U)) & 0x07FFU);
    remote_ctrl->AT9S_rc.value[4] = (int16_t)(((sbus_buf[6] >> 4U) | (sbus_buf[7] << 4U)) & 0x07FFU);
    remote_ctrl->AT9S_rc.value[5] = (int16_t)(((sbus_buf[7] >> 7U) | (sbus_buf[8] << 1U) | (sbus_buf[9] << 9U)) &
        0x07FFU);
    remote_ctrl->AT9S_rc.value[6] = (int16_t)(((sbus_buf[9] >> 2U) | (sbus_buf[10] << 6U)) & 0x07FFU);
    remote_ctrl->AT9S_rc.value[7] = (int16_t)(((sbus_buf[10] >> 5U) | (sbus_buf[11] << 3U)) & 0x07FFU);
    remote_ctrl->AT9S_rc.value[8] = (int16_t)((sbus_buf[12] | (sbus_buf[13] << 8U)) & 0x07FFU);
    remote_ctrl->AT9S_rc.value[9] = (int16_t)(((sbus_buf[13] >> 3U) | (sbus_buf[14] << 5U)) & 0x07FFU);
    remote_ctrl->AT9S_rc.value[10] = (int16_t)(((sbus_buf[14] >> 6U) | (sbus_buf[15] << 2U) | (sbus_buf[16] << 10U)) &
        0x07FFU);
    remote_ctrl->AT9S_rc.value[11] = (int16_t)(((sbus_buf[16] >> 1U) | (sbus_buf[17] << 7U)) & 0x07FFU);
    remote_ctrl->AT9S_rc.value[12] = (int16_t)(((sbus_buf[17] >> 4U) | (sbus_buf[18] << 4U)) & 0x07FFU);
    remote_ctrl->AT9S_rc.value[13] = (int16_t)(((sbus_buf[18] >> 7U) | (sbus_buf[19] << 1U) | (sbus_buf[20] << 9U)) &
        0x07FFU);
    remote_ctrl->AT9S_rc.value[14] = (int16_t)(((sbus_buf[20] >> 2U) | (sbus_buf[21] << 6U)) & 0x07FFU);
    remote_ctrl->AT9S_rc.value[15] = (int16_t)(((sbus_buf[21] >> 5U) | (sbus_buf[22] << 3U)) & 0x07FFU);

    //摇杆通道选择  中位校准
    remote_ctrl->AT9S_rc.ch[0] = remote_ctrl->AT9S_rc.value[0] - AT9S_SBUS_CH_VALUE_OFFSET;
    remote_ctrl->AT9S_rc.ch[1] = remote_ctrl->AT9S_rc.value[1] - AT9S_SBUS_CH_VALUE_OFFSET;
    remote_ctrl->AT9S_rc.ch[2] = remote_ctrl->AT9S_rc.value[2] - AT9S_SBUS_CH_VALUE_OFFSET;
    remote_ctrl->AT9S_rc.ch[3] = remote_ctrl->AT9S_rc.value[3] - AT9S_SBUS_CH_VALUE_OFFSET;
    remote_ctrl->AT9S_rc.ch[4] = remote_ctrl->AT9S_rc.value[9] - AT9S_SBUS_CH_VALUE_OFFSET;
    //开关选择 中位校准
    remote_ctrl->AT9S_rc.s[0] = AT9S_Channel_To_Switch((uint16_t)remote_ctrl->AT9S_rc.value[4]);
    remote_ctrl->AT9S_rc.s[1] = AT9S_Channel_To_Switch((uint16_t)remote_ctrl->AT9S_rc.value[5]);
    remote_ctrl->AT9S_rc.s[2] = AT9S_Channel_To_Switch((uint16_t)remote_ctrl->AT9S_rc.value[6]);
    remote_ctrl->AT9S_rc.s[3] = AT9S_Channel_To_Switch((uint16_t)remote_ctrl->AT9S_rc.value[7]);
    remote_ctrl->AT9S_rc.s[4] = AT9S_Channel_To_Switch((uint16_t)remote_ctrl->AT9S_rc.value[8]);
    //其余通道如果需要请在遥控器上修改辅助通道 .......
    //

    /* Standard SBUS has no DJI mouse, keyboard, or two-bit switch fields. */
    memset(&remote_ctrl->mouse, 0, sizeof(remote_ctrl->mouse));
    remote_ctrl->key.v = 0U;
    remote_ctrl->online_cnt = 0xFAU;
    remote_ctrl->rc_lost = false;
}

//------------------------------------------------------------------------------

bool Remote_Control_Decode(volatile const uint8_t* rx_buf, uint16_t length, Remote_Info_Typedef* remote_ctrl)
{
    if (rx_buf == NULL || remote_ctrl == NULL || length != REMOTE_RX_FRAME_LENGTH)
    {
        return false;
    }

#if REMOTE_CONTROL_AT9S_SBUS_ENABLE
    AT9S_SBUS_TO_RC(rx_buf, remote_ctrl);
    return !remote_ctrl->rc_lost;
#else
    DT7_DBUS_TO_RC(rx_buf, remote_ctrl);
    return true;
#endif
}

//------------------------------------------------------------------------------

/**
  * @brief  clear the remote control data while the device offline
  * @param  remote_ctrl: pointer to a Remote_Info_Typedef structure that
  *         contains the information  for the remote control.
  * @retval none
  */
void Remote_Message_Moniter(Remote_Info_Typedef* remote_ctrl)
{
    if (remote_ctrl == NULL)
    {
        return;
    }

    /* Mask interrupts across the read-modify-write so the UART5 DMA IDLE ISR
     * (which resets online_cnt = 0xFA and decodes a fresh frame) cannot race
     * with the timeout decrement or zeroing of stale RC channels. */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (remote_ctrl->online_cnt <= 0x32U)
    {
        /* Signal lost: latch rc_lost and clear all sticks/switches so stale
         * commands can never keep the chassis enabled or moving after RC loss. */
        memset(&remote_ctrl->DT7_rc, 0, sizeof(remote_ctrl->DT7_rc));
        memset(&remote_ctrl->AT9S_rc, 0, sizeof(remote_ctrl->AT9S_rc));
        memset(&remote_ctrl->mouse, 0, sizeof(remote_ctrl->mouse));
        remote_ctrl->key.v = 0U;
        remote_ctrl->rc_lost = true;
    }
    else
    {
        /* Decrement watchdog counter (reset to 0xFA on each valid RX frame). */
        remote_ctrl->online_cnt--;
    }

    __set_PRIMASK(primask);
}

//------------------------------------------------------------------------------

static uint8_t AT9S_Channel_To_Switch(uint16_t raw_value)
{
    int16_t value = (int16_t)raw_value - AT9S_SBUS_CH_VALUE_OFFSET;
    if (value < -300) return 1U;
    else if (value > 300) return 2U;
    return 3U;
}

//----------------------------------------------------------------------------
