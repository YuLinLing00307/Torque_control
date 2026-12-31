#include "app_link.h"
#include "usart.h"
#include "app_joint.h"
#include <stdio.h>

/* =====================================================================
 *  USART1 上行链路（921600 8N1，DMA TX/RX）
 *
 *  TX：printf -> fputc -> App_Link_TxPutc 只入环；主循环 App_Link_Task
 *      调 Link_TxPump 把环里一段连续数据拷进 s_tx_chunk 交给
 *      HAL_UART_Transmit_DMA，发完由 HAL_UART_TxCpltCallback 推进 tail。
 *      环满时 TxPutc 自旋等最多 LINK_TX_WAIT_MS，超时丢字节（不死等）。
 *
 *  RX：HAL_UARTEx_ReceiveToIdle_DMA 收一行；START / STOP 只置标志，
 *      App_Joint_Adm_Start/Stop 在主循环里执行（里面有 printf/HAL_Delay）。
 *
 *  遥测帧（RUN 中 25 Hz，23 B）：
 *      AA 55 12 | t_ms u32 | raw i16 | f i16 | vel i32 | pos i32 | cur i16 | crc16
 *      raw/f 单位 mN.m，vel 速度指令 counts/s，pos 相对启动锚点 counts，
 *      cur 0x6078 permil；t_ms = HAL_GetTick() 绝对毫秒。
 *  尾段帧（停机后补发 4 ms/行，24 B）：
 *      AA 55 13 01 | 后面 18 B 与遥测帧相同 | crc16
 *      kind=1 放在 offset 3；t_ms = 启动时刻 RunT0 + 相对启动毫秒。
 *  两者都是小端；crc16 = CCITT(poly 0x1021, init 0xFFFF)，覆盖帧头到数据尾。
 *
 *  约束：不能在中断里 printf / 调 App_Link_TxPutc（环满会自旋等）。
 * ===================================================================== */

#define LINK_TX_RING        (2048u)     /* 2 的幂 */
#define LINK_TX_MASK        (LINK_TX_RING - 1u)
#define LINK_TX_CHUNK       (256u)      /* 单次 DMA 连续段上限 */
#define LINK_TX_WAIT_MS     (200u)      /* fputc 环满自旋上限，超时丢字节 */
#define LINK_RX_BUF         (32u)
#define LINK_TM_MS          (40u)       /* 在线遥测 25 Hz */
#define LINK_TAIL_BURST     (8u)        /* 主循环一圈最多补发几帧尾段 */
#define LINK_FRAME_MAX      (24u)
#define LINK_CMD_START      (1u)
#define LINK_CMD_STOP       (2u)

/* ---- TX 环形缓冲（单生产者：主循环 / 单消费者：DMA 完成中断）---- */
static uint8_t  s_tx_ring[LINK_TX_RING];
static volatile uint16_t s_tx_head = 0u;     /* 写入位置（主循环） */
static volatile uint16_t s_tx_tail = 0u;     /* 已发完位置（中断推进） */
static uint8_t  s_tx_chunk[LINK_TX_CHUNK];
static volatile uint16_t s_tx_chunk_n = 0u;
static volatile uint8_t  s_tx_busy = 0u;
static uint32_t s_tx_drop = 0u;              /* 环满超时丢弃字节数 */

/* ---- RX 命令 ---- */
static uint8_t s_rx_buf[LINK_RX_BUF];
static char    s_rx_line[24];
static uint8_t s_rx_len = 0u;
static volatile uint8_t s_cmd = 0u;

/* ---- 在线帧节拍 ---- */
static uint32_t s_tm_t = 0u;

/* ---- 尾段发送状态 ---- */
static uint8_t  s_tail_active = 0u;
static uint16_t s_tail_n = 0u;
static uint16_t s_tail_i = 0u;
static uint32_t s_tail_t0 = 0u;
static uint32_t s_tail_prev = 0u;
static uint32_t s_tail_tadd = 0u;

/* ---- CRC16-CCITT：poly 0x1021，init 0xFFFF，高位先出（与 Qt frameparser 一致）---- */
static uint16_t Link_Crc16(const uint8_t *p, uint16_t n)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t  b;

    for (i = 0u; i < n; i++)
    {
        crc ^= (uint16_t)((uint16_t)p[i] << 8);
        for (b = 0u; b < 8u; b++)
        {
            if ((crc & 0x8000u) != 0u) crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else                        crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void Link_PutU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void Link_PutU32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint16_t Link_TxFree(void)
{
    return (uint16_t)(LINK_TX_RING - (uint16_t)(s_tx_head - s_tx_tail));
}

/* 把环里一段连续数据交给 USART1 TX DMA；完成中断推进 tail */
static void Link_TxPump(void)
{
    uint16_t n, i, tail, cont;

    if (s_tx_busy != 0u) return;
    tail = s_tx_tail;
    if (s_tx_head == tail) return;

    n = (uint16_t)(s_tx_head - tail);
    if (n > LINK_TX_CHUNK) n = LINK_TX_CHUNK;
    cont = (uint16_t)(LINK_TX_RING - (uint16_t)(tail & LINK_TX_MASK));
    if (n > cont) n = cont;

    for (i = 0u; i < n; i++)
    {
        s_tx_chunk[i] = s_tx_ring[(uint16_t)((tail + i) & LINK_TX_MASK)];
    }

    s_tx_chunk_n = n;
    s_tx_busy    = 1u;
    if (HAL_UART_Transmit_DMA(&huart1, s_tx_chunk, n) != HAL_OK)
    {
        s_tx_busy = 0u;      /* 状态没就绪，下次主循环再试 */
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        s_tx_tail = (uint16_t)(s_tx_tail + s_tx_chunk_n);
        s_tx_busy = 0u;
    }
}

void App_Link_TxPutc(int ch)
{
    uint32_t t0;

    if (Link_TxFree() == 0u)
    {
        t0 = HAL_GetTick();
        while (Link_TxFree() == 0u)
        {
            Link_TxPump();
            if ((uint32_t)(HAL_GetTick() - t0) > LINK_TX_WAIT_MS)
            {
                s_tx_drop++;
                return;
            }
        }
    }
    s_tx_ring[(uint16_t)(s_tx_head & LINK_TX_MASK)] = (uint8_t)ch;
    s_tx_head = (uint16_t)(s_tx_head + 1u);
}

/* 组一帧：is_tail=0 实时 23 B（len=18），is_tail=1 尾段 24 B（len=19, kind=1） */
static uint8_t Link_BuildFrame(uint8_t *buf, uint8_t is_tail,
                               const app_joint_snap_t *s, uint32_t t_ms)
{
    uint8_t  k = 0u, len;
    uint16_t crc;

    len = (is_tail != 0u) ? 19u : 18u;
    buf[k++] = 0xAAu;
    buf[k++] = 0x55u;
    buf[k++] = len;
    if (is_tail != 0u) buf[k++] = 1u;

    Link_PutU32(&buf[k], t_ms);                    k = (uint8_t)(k + 4u);
    Link_PutU16(&buf[k], (uint16_t)s->raw_mNm);    k = (uint8_t)(k + 2u);
    Link_PutU16(&buf[k], (uint16_t)s->f_mNm);      k = (uint8_t)(k + 2u);
    Link_PutU32(&buf[k], (uint32_t)s->vel_cps);    k = (uint8_t)(k + 4u);
    Link_PutU32(&buf[k], (uint32_t)s->pos_cnt);    k = (uint8_t)(k + 4u);
    Link_PutU16(&buf[k], (uint16_t)s->cur_permil); k = (uint8_t)(k + 2u);

    crc = Link_Crc16(buf, k);                      /* k = 3+len：实时 21 / 尾段 22 */
    Link_PutU16(&buf[k], crc);
    k = (uint8_t)(k + 2u);
    return k;                                      /* 实时 23 / 尾段 24 */
}

static void Link_SendFrame(uint8_t is_tail, const app_joint_snap_t *s, uint32_t t_ms)
{
    uint8_t buf[LINK_FRAME_MAX];
    uint8_t n, i;

    if (Link_TxFree() < LINK_FRAME_MAX) return;    /* 环满：这帧不要，不阻塞主循环 */
    n = Link_BuildFrame(buf, is_tail, s, t_ms);
    for (i = 0u; i < n; i++)
    {
        App_Link_TxPutc((int)buf[i]);
    }
}

/* 在线遥测：RUN 中每 40 ms 一帧 */
static void Link_TmTask(void)
{
    uint32_t now = HAL_GetTick();
    app_joint_snap_t s;

    if ((uint32_t)(now - s_tm_t) < LINK_TM_MS) return;
    s_tm_t = now;

    App_Joint_GetSnap(&s);
    if (s.run != 0u)
    {
        Link_SendFrame(0u, &s, s.t_ms);
    }
}

/* 停机尾段：把 Stop() 留下的 4 ms/行缓存异步补发；发完清缓存 */
static void Link_TailTask(void)
{
    app_joint_tail_t row;
    app_joint_snap_t s;
    uint8_t  k;
    uint32_t tabs, t_abs;

    if (App_Joint_Adm_IsBusy() != 0u)
    {
        s_tail_active = 0u;      /* 新一轮启动/运行：丢掉没发完的旧尾段 */
        return;
    }

    if (s_tail_active == 0u)
    {
        if (App_Joint_TailPending() == 0u) return;
        s_tail_n = App_Joint_TailCount();
        if (s_tail_n == 0u)
        {
            App_Joint_TailRelease();
            return;
        }
        s_tail_i    = 0u;
        s_tail_t0   = 0u;
        s_tail_prev = 0u;
        s_tail_tadd = 0u;
        s_tail_active = 1u;
    }

    for (k = 0u; k < LINK_TAIL_BURST; k++)
    {
        if (s_tail_i >= s_tail_n)
        {
            s_tail_active = 0u;
            App_Joint_TailRelease();
            return;
        }
        if (Link_TxFree() < LINK_FRAME_MAX) return;   /* 等 TX 泵送走再继续 */

        if (App_Joint_TailRead(s_tail_i, &row) == 0u)
        {
            s_tail_active = 0u;
            App_Joint_TailRelease();
            return;
        }

        tabs = (uint32_t)row.t_ms + s_tail_tadd;
        if ((s_tail_i > 0u) && (tabs < s_tail_prev))   /* u16 回绕（运行超过 65.5 s） */
        {
            s_tail_tadd += 65536u;
            tabs += 65536u;
        }
        if (s_tail_i == 0u) s_tail_t0 = tabs;
        s_tail_prev = tabs;

        s.t_ms       = row.t_ms;
        s.raw_mNm    = row.raw_mNm;
        s.f_mNm      = row.f_mNm;
        s.vel_cps    = row.vel_cps;
        s.pos_cnt    = row.pos_cnt;
        s.cur_permil = row.cur_permil;
        s.run        = 1u;

        t_abs = App_Joint_RunT0() + (tabs - s_tail_t0);
        Link_SendFrame(1u, &s, t_abs);

        s_tail_i++;
    }
}

static uint8_t Link_Match(const char *line, uint8_t len, const char *cmd)
{
    uint8_t i;

    for (i = 0u; i < len; i++)
    {
        if ((cmd[i] == '\0') || (line[i] != cmd[i])) return 0u;
    }
    return (cmd[len] == '\0') ? 1u : 0u;
}

/* USART1 RX 事件（在 USART1 中断上下文里调）：拼行、置命令标志、重挂 DMA */
void App_Link_RxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
    uint16_t i;
    uint8_t  c;

    /* DMA Normal + ReceiveToIdle：收到一半(HT)也会回调，但接收还在进行、
     * 不能重启也不能重复处理前半段；只等 IDLE / 收满(TC)事件 */
    if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT) return;

    if (size > LINK_RX_BUF) size = LINK_RX_BUF;
    for (i = 0u; i < size; i++)
    {
        c = s_rx_buf[i];
        if (c == (uint8_t)'\r') continue;
        if (c == (uint8_t)'\n')
        {
            s_rx_line[s_rx_len] = '\0';
            if (Link_Match(s_rx_line, s_rx_len, "START") != 0u)      s_cmd = LINK_CMD_START;
            else if (Link_Match(s_rx_line, s_rx_len, "STOP") != 0u)  s_cmd = LINK_CMD_STOP;
            s_rx_len = 0u;
        }
        else if (s_rx_len < (uint8_t)(sizeof(s_rx_line) - 1u))
        {
            s_rx_line[s_rx_len++] = (char)c;
        }
        else
        {
            s_rx_len = 0u;      /* 一行太长，丢掉重来 */
        }
    }
    (void)HAL_UARTEx_ReceiveToIdle_DMA(huart, s_rx_buf, (uint16_t)LINK_RX_BUF);
}

void App_Link_Init(void)
{
    s_tx_head     = 0u;
    s_tx_tail     = 0u;
    s_tx_chunk_n  = 0u;
    s_tx_busy     = 0u;
    s_tx_drop     = 0u;
    s_rx_len      = 0u;
    s_cmd         = 0u;
    s_tail_active = 0u;
    s_tm_t        = HAL_GetTick();
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx_buf, (uint16_t)LINK_RX_BUF);
}

void App_Link_Task(void)
{
    uint8_t cmd;

    Link_TxPump();

    cmd = s_cmd;
    if (cmd != 0u)
    {
        s_cmd = 0u;
        if (cmd == LINK_CMD_START)
        {
            printf("[LINK] RX 命令 START\r\n");
            App_Joint_Adm_Start();
        }
        else if (cmd == LINK_CMD_STOP)
        {
            printf("[LINK] RX 命令 STOP\r\n");
            App_Joint_Adm_Stop();
        }
    }

    Link_TmTask();
    Link_TailTask();
    Link_TxPump();
}
