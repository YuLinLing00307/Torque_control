#include "dev_joint.h"
#include <stdio.h>

/* =====================================================================
 *  CANopen CiA402 从站 · 设备层
 *
 *  职责：SDO 单通道收发、TPDO1 解析、NMT 控制、位置缓存。
 *  不含关节语义，APP 层只通过 Dev_Joint_* 访问。
 *
 *  SDO 是"一次只能有一条在飞"的通道，三条铁律：
 *    1. 发请求前必须 state == IDLE。终态(OK/ABORT/TIMEOUT)没被上层取走时
 *       不许覆盖，否则那个结果就丢了 —— 读位置正是这样丢的。
 *    2. 应答必须校验 index/sub 与当前请求一致，对不上就丢（s_sdo_ghost++）。
 *    3. 写确认(0x60) 和读应答(0x40~0x4F) 都会把 state 置 OK，
 *       但写确认时 s_sdo_value = 0。上层必须用"我发起过读"的标志区分，
 *       否则会把 0 当成位置反馈。
 *
 *  收帧走 CAN 中断：
 *    HAL_CAN_RxFifo0MsgPendingCallback -> Dev_Joint_RxDispatch -> 各 COB 分支
 * ===================================================================== */

/* ---- SDO 应答命令字（请求命令字见 dev_joint_od.h）---- */
#define SDO_SCS_WRITE_OK    0x60u
#define SDO_SCS_ABORT       0x80u

/* ---- TPDO1 映射条目（写 0x1A00 用）---- */
#define TPDO_MAP_STATUSWORD   0x60410010u   /* 0x6041 状态字，16 位 */
#define TPDO_MAP_POSITION     0x60640020u   /* 0x6064 实际位置，32 位 */
#define TPDO_MAP_CURRENT      0x60780010u   /* 0x6078 电流实际值，16 位，‰ 额定 */

/* ---- 0x6064 读取节流周期：app_nj70 每解一帧（1000 Hz）调这里，节流到 20 Hz ---- */
#define DEV_POS_PERIOD_MS   50u

/* =====================================================================
 *  内部变量
 * ===================================================================== */

/* ---- SDO 通道（一次只能有一条在飞）---- */
static uint8_t       s_node        = 1;
static JointSdoState s_sdo_state   = JOINT_SDO_IDLE;
static uint32_t      s_sdo_value   = 0;
static uint32_t      s_sdo_abort   = 0;
static uint32_t      s_sdo_t0      = 0;
static uint32_t      s_sdo_timeout = 50;
static uint16_t      s_sdo_index   = 0xFFFFu;  /* 当前在等的请求身份 */
static uint8_t       s_sdo_sub     = 0xFFu;
static uint32_t      s_sdo_ghost   = 0;        /* 被丢弃的迟到/错序应答数 */

/* ---- 对象字典缓存（来自 TPDO/EMCY 中断）---- */
static uint16_t s_status  = 0;                 /* 0x6041 */
static uint32_t s_di      = 0;                 /* 0x60FD */
static uint8_t  s_mode    = 0;                 /* 0x6061 */
static uint16_t s_emcy    = 0;                 /* 最近一次 EMCY 错误码 */
static volatile uint32_t s_emcy_cnt = 0;       /* EMCY 帧数，给故障打时间戳 */

/* ---- TPDO1 位置 ----
 * 默认映射 {0x6041, 0x60FD, 0x6061} 里没有位置，运行期只能 SDO 轮询 0x6064。
 * 改成 {0x6041, 0x6064} + 可选 0x6078 后位置/电流每帧跟状态字一起上来，
 * 运行期一条 SDO 都不发。 */
static uint8_t           s_tpdo_pos_layout = 0u;
static volatile int32_t  s_tpdo_pos        = 0;
static volatile uint32_t s_tpdo_pos_cnt    = 0u;
static volatile int16_t  s_tpdo_cur        = 0;    /* 0x6078 电流实际值 [‰ 额定] */
static volatile uint32_t s_tpdo_cur_cnt    = 0u;

/* ---- 0x6064 读缓存（给重力补偿和调试用，不是控制环反馈）---- */
static int32_t  s_pos_cache  = 0;
static uint32_t s_pos_t0     = 0;
static uint8_t  s_pos_freeze = 0u;             /* 1 = 只返回缓存，不碰 SDO */

/* ---- 统计 ---- */
static uint32_t s_rx_cnt      = 0;
static uint32_t s_boot_cnt    = 0;
static uint8_t  s_nmt_state   = 0xFFu;   /* 心跳里的 NMT 状态：5=Operational 127=Pre-op */
static uint32_t s_sdo_to_cnt  = 0;
static uint32_t s_tx_fail_cnt = 0;
static uint32_t s_tpdo1_cnt   = 0;       /* 为 0 说明状态字通道没走通 */
/* =====================================================================
 *  一、底层发送
 * ===================================================================== */

/* =====================================================================
 *  SDO 发送
 * ===================================================================== */
static uint8_t sdo_send(uint8_t cmd, uint16_t index, uint8_t sub, uint32_t value)
{
    uint8_t d[8];

    d[0] = cmd;
    d[1] = (uint8_t)(index & 0xFFu);
    d[2] = (uint8_t)(index >> 8);
    d[3] = sub;
    d[4] = (uint8_t)(value);
    d[5] = (uint8_t)(value >> 8);
    d[6] = (uint8_t)(value >> 16);
    d[7] = (uint8_t)(value >> 24);

    if (Bsp_Can_SendData(CAN_ID_STD, COB_SDO_RX(s_node), d, 8) != HAL_OK)
    {
        s_tx_fail_cnt++;
        return 0;
    }

    s_sdo_abort = 0;
    s_sdo_t0    = HAL_GetTick();
    s_sdo_state = JOINT_SDO_WAIT;
    return 1;
}

/* =====================================================================
 *  NMT：链路层探针
 * ===================================================================== */
static uint8_t nmt_send(uint8_t cs, uint8_t node)
{
    uint8_t d[2];

    d[0] = cs;          /* 命令字 */
    d[1] = node;        /* 目标节点，0 = 全部 */

    if (Bsp_Can_SendData(CAN_ID_STD, COB_NMT, d, 2) != HAL_OK)
    {
        s_tx_fail_cnt++;
        return 0;
    }
    return 1;
}
/* =====================================================================
 *  二、中断接收（只取帧 + 解析，不打印、不阻塞）
 * ===================================================================== */

/* =====================================================================
 *  SDO 应答处理（中断上下文）
 * ===================================================================== */
static void sdo_on_response(const uint8_t *d, uint8_t dlc)
{
    uint8_t  cmd = d[0];
    uint16_t idx = (uint16_t)((uint16_t)d[1] | ((uint16_t)d[2] << 8));
    uint8_t  sub = d[3];

    /* 只认"当前真正在等的那条请求"的应答，两道关卡缺一不可：
     *   1) 没有请求在等（state != WAIT）-> 这帧是某种迟到的残响，丢掉；
     *   2) 索引/子索引对不上 -> 是别的请求的数据，丢掉。
     * 原来读应答分支两个都不查，抓到 0x4X 就无条件写 s_sdo_value。
     * 结果：一次超时之后迟到的应答会顶掉下一次读的位置值，
     * 主循环拿旧位置当新反馈，fdb 看上去"卡住"或"跳变"；
     * 0x6062 反复读出 -5.0e8 / 7.3e7 / 1.7e9 这种垃圾也是同一个原因。 */
    if (s_sdo_state != JOINT_SDO_WAIT || idx != s_sdo_index || sub != s_sdo_sub)
    {
        s_sdo_ghost++;
        return;
    }

    /* ---------- 情况一：写指令成功（0x60）---------- */
    if (cmd == SDO_SCS_WRITE_OK)
    {
        /* 只有"这条写确实是我们在等的那条"才清值。
         * 原来是无条件 s_sdo_value = 0 —— 读应答刚把位置存进去，
         * 紧跟其后的写确认就把值冲成 0，主循环拿到 0 当位置反馈，
         * 看门狗立刻误判，位置年龄也永远不会更新（表现为"反馈断流"）。 */
        if (s_sdo_state == JOINT_SDO_WAIT)
        {
            s_sdo_value = 0;
            s_sdo_state = JOINT_SDO_OK;
        }
        return;
    }

    /* ---------- 情况二：读指令的应答 ---------- */
    if ((cmd & 0xE0u) == SDO_READ)
    {
        /* 命令字 bit2~3 = 4-n，反算出这次回了几个有效字节 */
        uint8_t  n = (uint8_t)(4u - ((cmd >> 2) & 0x03u));
        uint32_t v = 0;
        uint8_t  i;

        /* 小端拼接有效字节 */
        for (i = 0; i < n && i < 4u; i++)
            v |= (uint32_t)d[4 + i] << (8u * i);

        s_sdo_value = v;
        if (s_sdo_state == JOINT_SDO_WAIT) s_sdo_state = JOINT_SDO_OK;
        return;
    }

    /* ---------- 情况三：指令被拒绝（0x80 Abort）---------- */
    if (cmd == SDO_SCS_ABORT)
    {
        s_sdo_abort = (uint32_t)d[4]
                    | ((uint32_t)d[5] << 8)
                    | ((uint32_t)d[6] << 16)
                    | ((uint32_t)d[7] << 24);
        s_sdo_value = 0;
        if (s_sdo_state == JOINT_SDO_WAIT) s_sdo_state = JOINT_SDO_ABORT;
        return;
    }
}

static void tpdo1_on_rx(const uint8_t *d, uint8_t dlc)
{
    s_tpdo1_cnt++;

    if (dlc >= 2u)
        s_status = (uint16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));

    if (s_tpdo_pos_layout != 0u)
    {
        /* 位置布局：第 2..5 字节 = 0x6064（i32 小端）
         *            第 6..7 字节 = 0x6078 电流实际值（i16 小端，‰ 额定）
         * 加 0x6078 是为了拿到 500 Hz 的“力”信号：NJ70 力信号只到 19 Hz（一阶低通），
         * 耳朵里的高频嗡嗡声在力通道里被滤掉了。
         * 论文 Table 3/4 判振动用的就是电机电流 getActualCurrent，靠这条对齐。 */
        if (dlc >= 6u)
        {
            s_tpdo_pos = (int32_t)((uint32_t)d[2]
                       | ((uint32_t)d[3] << 8)
                       | ((uint32_t)d[4] << 16)
                       | ((uint32_t)d[5] << 24));
            s_tpdo_pos_cnt++;
        }
        if (dlc >= 8u)
        {
            s_tpdo_cur = (int16_t)((uint16_t)d[6] | ((uint16_t)d[7] << 8));
            s_tpdo_cur_cnt++;
        }
        return;
    }

    if (dlc >= 6u)
        s_di = (uint32_t)d[2]
             | ((uint32_t)d[3] << 8)
             | ((uint32_t)d[4] << 16)
             | ((uint32_t)d[5] << 24);

    if (dlc >= 7u)
        s_mode = d[6];
}


/* =====================================================================
 *  CAN 接收回调（HAL 弱函数的强定义，全局唯一）
 *  中断上下文：只取帧 + 分派，不打印、不阻塞
 * ===================================================================== */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rxHeader = {0};
    uint8_t rxData[8] = {0};

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, rxData) != HAL_OK)
        return;
    if (rxHeader.IDE == CAN_ID_STD)
        Dev_Joint_RxDispatch((uint16_t)rxHeader.StdId, rxData, (uint8_t)rxHeader.DLC);
}
/* =====================================================================
 *  三、收帧分派与初始化
 * ===================================================================== */

void Dev_Joint_RxDispatch(uint16_t std_id, const uint8_t *data, uint8_t dlc)
{
    s_rx_cnt++;

    if (std_id == COB_SDO_TX(s_node))
    {
        if (dlc >= 8u) sdo_on_response(data, dlc);
        return;
    }

    if (std_id == COB_TPDO1(s_node))
    {
        tpdo1_on_rx(data, dlc);
        return;
    }

    if (std_id == COB_EMCY(s_node))
    {
        if (dlc >= 2u) s_emcy = (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
        s_emcy_cnt++;
        return;
    }

    if (std_id == COB_HEARTBEAT(s_node))
    {
        s_boot_cnt++;                 /* boot-up 或心跳，证明链路是通的 */
        /* 心跳第一字节是 NMT 状态，这是判断"PDO 到底能不能用"的唯一直接证据：
         *   0 = Boot-up   4 = Stopped   5 = Operational   127 = Pre-operational
         * Pre-operational 下 PDO 一律不处理（SDO 照常）。
         * 之前 TPDO1 全程 0 帧，就是因为节点一直停在 Pre-op，从没发过 NMT Start。 */
        if (dlc >= 1u) s_nmt_state = data[0];
        return;
    }

    /* 其他帧（NMT / 心跳）暂时忽略 */
}

/* =====================================================================
 *  对外接口
 * ===================================================================== */
void Dev_Joint_Init(uint8_t node_id)
{
    s_node        = node_id;
    s_sdo_state   = JOINT_SDO_IDLE;
    s_sdo_timeout = 50;
    s_status      = 0;
    s_di          = 0;
    s_mode        = 0;
    s_emcy        = 0;
    s_tpdo1_cnt   = 0;
    s_tpdo_cur    = 0;
    s_tpdo_cur_cnt = 0u;
}
/* =====================================================================
 *  四、SDO 单步：发起 / 轮询 / 复位
 * ===================================================================== */

uint8_t Dev_Joint_SdoRead(uint16_t index, uint8_t sub)
{
    /* 检查 + 占位必须原子：TIM3 中断(500 Hz) 和主循环都会调这里，
     * 中间被插进来的话两个请求会共用同一套静态缓冲，拼出半帧垃圾值写进对象字典。 */
    __disable_irq();
    /* 必须要求 IDLE 而不是"只要不是 WAIT"。
     * 终态 OK 意味着有一个结果还没被主循环取走；此时放行新请求，
     * 结果就被覆盖了 —— 读位置正是这样丢的。 */
    if (s_sdo_state != JOINT_SDO_IDLE)
    {
        __enable_irq();
        return 0;
    }
    s_sdo_index = index;                            /* 记下身份，应答要对得上 */
    s_sdo_sub   = sub;
    s_sdo_t0    = HAL_GetTick();                    /* 占位同时起表，避免被判超时 */
    s_sdo_state = JOINT_SDO_WAIT;                   /* 先占位，挡住后来者 */
    __enable_irq();

    if (!sdo_send(SDO_READ, index, sub, 0))
    {
        s_sdo_state = JOINT_SDO_IDLE;               /* 发送失败，释放 */
        return 0;
    }
    return 1;
}

uint8_t Dev_Joint_SdoWrite(uint16_t index, uint8_t sub, uint32_t value, uint8_t width)
{
    uint8_t cmd;

    switch (width)
    {
        case 1:  cmd = SDO_WRITE_1B; break;
        case 2:  cmd = SDO_WRITE_2B; break;
        case 3:  cmd = SDO_WRITE_3B; break;
        default: cmd = SDO_WRITE_4B; break;
    }

    /* 同 Dev_Joint_SdoRead：先关中断占位，再在中断开启状态下发送。
     * 占位这几条指令不能包含 Bsp_Can_SendData —— 它里面有等待邮箱的循环，
     * 总线故障时会拖很久，关中断期间等待会让 SysTick 一起停摆。 */
    __disable_irq();
    if (s_sdo_state != JOINT_SDO_IDLE)      /* 同上：终态没被取走时不许覆盖 */
    {
        __enable_irq();
        return 0;
    }
    s_sdo_index = index;
    s_sdo_sub   = sub;
    s_sdo_t0    = HAL_GetTick();
    s_sdo_state = JOINT_SDO_WAIT;
    __enable_irq();

    if (!sdo_send(cmd, index, sub, value))
    {
        s_sdo_state = JOINT_SDO_IDLE;
        return 0;
    }
    return 1;
}

JointSdoState Dev_Joint_SdoPoll(uint32_t *value)
{
    JointSdoState st;

    /* 读终态 + 清回 IDLE 必须原子。
     * TIM3 中断的写会在这里插进来：读到的还是 OK，清 IDLE 时把 ISR
     * 刚占的 WAIT 一起覆盖掉，那条请求从此失联，而它的确认帧晚到时
     * 又会冲掉下一次读回的值。 */
    __disable_irq();
    st = s_sdo_state;
    if (st == JOINT_SDO_OK || st == JOINT_SDO_ABORT || st == JOINT_SDO_TIMEOUT)
    {
        if (value != 0) *value = s_sdo_value;
        s_sdo_state = JOINT_SDO_IDLE;       /* 终态只报一次 */
    }
    __enable_irq();

    return st;
}

/* 强制把 SDO 通道打回 IDLE。
 * 用途只有一个：停机或启动前，可能有上一条 SDO 请求还挂在 WAIT 上、
 * 永远不会有人应答。而 Dev_Joint_SdoRead 要求 state == IDLE
 * 才肯发请求 —— 于是停机后所有诊断读会在 1 us 内全部返回失败，
 * 日志上写一片“读失败”，看着像驱动器死了，其实是我们自己把通道焊死了。
 * 停机和启动前都要调一次。 */
void Dev_Joint_SdoReset(void)
{
    __disable_irq();
    s_sdo_state = JOINT_SDO_IDLE;
    s_sdo_value = 0;
    s_sdo_index = 0xFFFFu;
    s_sdo_sub   = 0xFFu;
    __enable_irq();
}
/* =====================================================================
 *  五、SDO 阻塞版（主循环专用，内部自己轮询）
 * ===================================================================== */

uint8_t Dev_Joint_SdoReadBlock(uint16_t index, uint8_t sub, uint32_t *value, uint32_t timeout_ms)
{
    uint32_t      t0 = HAL_GetTick();
    uint32_t      v  = 0;
    JointSdoState st;

    if (!Dev_Joint_SdoRead(index, sub)) return 0;

    while ((HAL_GetTick() - t0) < timeout_ms)
    {
        Dev_Joint_Task();
        st = Dev_Joint_SdoPoll(&v);

        if (st == JOINT_SDO_OK)
        {
            if (value != 0) *value = v;
            return 1;
        }
        if (st == JOINT_SDO_ABORT || st == JOINT_SDO_TIMEOUT) return 0;

        HAL_Delay(1);
    }

    /* 超时退出：必须把状态清回 IDLE，否则下一帧读会被 WAIT 直接挡掉 */
    if (s_sdo_state == JOINT_SDO_WAIT) s_sdo_state = JOINT_SDO_IDLE;

    return 0;
}

uint8_t Dev_Joint_SdoWriteBlock(uint16_t index, uint8_t sub, uint32_t value, uint8_t width)
{
    uint32_t      t0 = HAL_GetTick();
    JointSdoState st;

    if (!Dev_Joint_SdoWrite(index, sub, value, width)) return 0;

    while ((HAL_GetTick() - t0) < 100)
    {
        Dev_Joint_Task();
        st = Dev_Joint_SdoPoll(0);

        if (st == JOINT_SDO_OK) return 1;
        if (st == JOINT_SDO_ABORT || st == JOINT_SDO_TIMEOUT) return 0;

        HAL_Delay(1);
    }

    return 0;
}
/* =====================================================================
 *  六、周期任务：SDO 超时检测
 * ===================================================================== */

void Dev_Joint_Task(void)
{
    /* 收帧走 CAN 中断 -> HAL_CAN_RxFifo0MsgPendingCallback -> Dev_Joint_RxDispatch，
       这里只做 SDO 超时检测，不碰 FIFO。 */
    if (s_sdo_state == JOINT_SDO_WAIT)
    {
        if ((HAL_GetTick() - s_sdo_t0) > s_sdo_timeout)
        {
            s_sdo_state = JOINT_SDO_TIMEOUT;
            s_sdo_to_cnt++;
        }
    }
}
/* =====================================================================
 *  七、TPDO1 改映射：状态字 + 实际位置
 * ===================================================================== */

uint8_t Dev_Joint_Tpdo1SetupPos(void)
{
    uint32_t cob = 0u, typ = 0u, num = 0u, m1 = 0u, m2 = 0u, m3 = 0u;
    uint32_t want = (uint32_t)(0x180u + s_node);

    /* 改映射必须在 Pre-operational 下做。上一轮跑完节点可能还停在
     * Operational，这里先退回去，否则写 0x1A00 会被 abort。 */
    Dev_Joint_NmtPreOp(s_node);
    HAL_Delay(20u);
    s_nmt_state = 0xFFu;

    if (!Dev_Joint_SdoReadBlock(OD_TPDO1_COB, 1u, &cob, 100u)) goto fail;
    if (!Dev_Joint_SdoReadBlock(OD_TPDO1_COB, 2u, &typ, 100u)) goto fail;
    if (!Dev_Joint_SdoReadBlock(OD_TPDO1_MAP, 0u, &num, 100u)) goto fail;
    if (!Dev_Joint_SdoReadBlock(OD_TPDO1_MAP, 1u, &m1,  100u)) goto fail;
    if (!Dev_Joint_SdoReadBlock(OD_TPDO1_MAP, 2u, &m2,  100u)) goto fail;
    (void)Dev_Joint_SdoReadBlock(OD_TPDO1_MAP, 3u, &m3,  100u);

    printf("[ADM] TPDO1 原状 COB=0x%08lX 类型=%lu 项数=%lu [0x%08lX, 0x%08lX, 0x%08lX]\r\n",
           (unsigned long)cob, (unsigned long)typ, (unsigned long)num,
           (unsigned long)m1, (unsigned long)m2, (unsigned long)m3);

    if (!(num == 3u && m1 == TPDO_MAP_STATUSWORD && m2 == TPDO_MAP_POSITION
                        && m3 == TPDO_MAP_CURRENT))
    {
        uint32_t want_n = 2u;

        if (!Dev_Joint_SdoWriteBlock(OD_TPDO1_COB, 1u, cob | 0x80000000u, 4u)) goto fail;
        if (!Dev_Joint_SdoWriteBlock(OD_TPDO1_MAP, 0u, 0u, 1u)) goto fail;
        if (!Dev_Joint_SdoWriteBlock(OD_TPDO1_MAP, 1u, TPDO_MAP_STATUSWORD, 4u)) goto fail;
        if (!Dev_Joint_SdoWriteBlock(OD_TPDO1_MAP, 2u, TPDO_MAP_POSITION, 4u)) goto fail;

        /* 0x6078 是"可选增强"：只用来测振动（论文 Table 3/4 的口径）。
         * 驱动器不认（老固件 / EDS 没开这一项）就退回 2 项 —— 位置反馈是命根子，
         * 绝不能因为多加一个观测量把整条 TPDO1 搞废。 */
        if (Dev_Joint_SdoWriteBlock(OD_TPDO1_MAP, 3u, TPDO_MAP_CURRENT, 4u))
        {
            want_n = 3u;
        }
        else
        {
            printf("[ADM] 0x6078 电流挂 TPDO 被拒，退回 2 项（振动只看 F_meas）\r\n");
        }
        if (!Dev_Joint_SdoWriteBlock(OD_TPDO1_MAP, 0u, want_n, 1u)) goto fail;

        if (want_n == 3u)
            printf("[ADM] TPDO1 已重映射：3 项 -> [0x60410010, 0x60640020, 0x60780010]\r\n");
        else
            printf("[ADM] TPDO1 已重映射：2 项 -> [0x60410010, 0x60640020]\r\n");
    }

    Dev_Joint_SdoWriteBlock(OD_TPDO1_COB, 2u, 255u, 1u);    /* 异步，变化就发 */

    /* ---- PDO 发送时序：抑制时间 + 事件定时器 ----
     * 实测：sub5 写 5 ms、回读也是 5 ms，但 TPDO 实际只有约 11 帧/秒
     * （57 帧 / 5 s）。说明卡住的不是事件定时器，是"抑制时间" sub3
     * （单位 100 us，出厂常见 1000 = 100 ms），两次发送之间被它锁死。
     * 这里 sub3 写 0、sub5 写 2 ms，写完把两个都读回来打印 —— 看得见才算数。 */
    {
        uint32_t inb = 0u, evt = 0u;
        uint8_t  ok3 = 0u, ok5 = 0u;

        Dev_Joint_SdoReadBlock(OD_TPDO1_COB, 3u, &inb, 100u);
        Dev_Joint_SdoReadBlock(OD_TPDO1_COB, 5u, &evt, 100u);
        printf("[ADM] 0x1800 原状：sub3(抑制) = %lu (= %lu ms)，sub5(定时) = %lu ms\r\n",
               (unsigned long)inb, (unsigned long)(inb / 10u), (unsigned long)evt);

        ok3 = Dev_Joint_SdoWriteBlock(OD_TPDO1_COB, 3u, 0u, 2u);
        ok5 = Dev_Joint_SdoWriteBlock(OD_TPDO1_COB, 5u, 2u, 2u);

        Dev_Joint_SdoReadBlock(OD_TPDO1_COB, 3u, &inb, 100u);
        Dev_Joint_SdoReadBlock(OD_TPDO1_COB, 5u, &evt, 100u);
        printf("[ADM] 0x1800 新值：sub3 = %lu (%s)，sub5 = %lu ms (%s)\r\n",
               (unsigned long)inb, ok3 ? "OK" : "写失败",
               (unsigned long)evt, ok5 ? "OK" : "写失败");
        if ((inb > 10u) || (evt > 10u))
            printf("[ADM] 警告：PDO 发送间隔仍被限制在约 %lu ms，反馈会偏慢\r\n",
                   (unsigned long)(((inb / 10u) > evt) ? (inb / 10u) : evt));
    }

    if (!Dev_Joint_SdoWriteBlock(OD_TPDO1_COB, 1u, want, 4u)) goto fail;

    if (!Dev_Joint_SdoReadBlock(OD_TPDO1_MAP, 0u, &num, 100u)) goto fail;
    if (!Dev_Joint_SdoReadBlock(OD_TPDO1_MAP, 2u, &m2,  100u)) goto fail;
    (void)Dev_Joint_SdoReadBlock(OD_TPDO1_MAP, 3u, &m3,  100u);
    if (!Dev_Joint_SdoReadBlock(OD_TPDO1_COB, 1u, &cob, 100u)) goto fail;

    /* 2 项（状态字+位置）永远必须是这个布局；3 项时才要求第 3 项是 0x6078 */
    if (((num != 2u) && (num != 3u)) || m2 != TPDO_MAP_POSITION
        || ((num == 3u) && (m3 != TPDO_MAP_CURRENT))
        || ((cob & 0x80000000u) != 0u))
    {
        printf("[ADM] TPDO1 回读不一致：%lu 项 m2=0x%08lX m3=0x%08lX cob=0x%08lX\r\n",
               (unsigned long)num, (unsigned long)m2, (unsigned long)m3,
               (unsigned long)cob);
        goto fail;
    }

    s_tpdo_pos_cnt    = 0u;
    s_tpdo_cur_cnt    = 0u;
    s_tpdo_pos_layout = 1u;
    return 1u;

fail:
    printf("[ADM] TPDO1 配置失败 abort=0x%08lX\r\n",
           (unsigned long)Dev_Joint_SdoAbortCode());
    s_tpdo_pos_layout = 0u;
    return 0u;
}

int32_t Dev_Joint_TpdoGetPos(void)
{
    return s_tpdo_pos;
}

uint32_t Dev_Joint_TpdoPosCount(void)
{
    return s_tpdo_pos_cnt;
}

int16_t Dev_Joint_TpdoGetCur(void)
{
    return s_tpdo_cur;
}

uint32_t Dev_Joint_TpdoCurCount(void)
{
    return s_tpdo_cur_cnt;
}
/* =====================================================================
 *  七之二、RPDO1：速度 / 力矩指令通道
 *
 *  为什么要有这个：SDO 写一次 0x60FF 要 2~3 ms（一问一答，且整条 SDO 通道是
 *  单通道阻塞的），2 ms 一拍的控制环根本喂不进去。RPDO 是单向广播帧，
 *  Dev_Joint_Rpdo1Send() 只是把 7 个字节塞进邮箱，不阻塞、不等应答。
 *
 *  出厂映射（EDS 的 [1600]）刚好就是我们要的三样：
 *      sub1 = 0x60400010  控制字
 *      sub2 = 0x60FF0020  目标速度（PV 力控，7 字节帧）
 *      sub3 = 0x60600008  运行模式
 *  所以正常情况下连映射都不用改，只改一处：传输类型。
 *  PT 扫频把 sub2 换成 0x60710010（目标力矩，16 位），帧变 5 字节，
 *  由 Dev_Joint_Rpdo1SetupTorque() / Dev_Joint_Rpdo1SendTorque() 配套使用。
 *
 *  注意传输类型出厂是 1（SYNC 同步）。同步型的 RPDO 要收到 SYNC 才把数据搬进
 *  对象字典；不发 SYNC 的话，帧发出去、驱动器也收到了，但目标速度一直是旧值，
 *  现象和"死机"一样。这里优先改 255（收到就生效），改不动就记下 need_sync，
 *  由调用方每拍补一帧 SYNC。
 * ===================================================================== */

static uint32_t s_rpdo_sent  = 0;
static uint8_t  s_rpdo_sync  = 0;   /* 1 = 传输类型没改成 255，每拍要发 SYNC */

/* 公共实现：映射固定为 3 项 [控制字(16) | 指令 | 模式(8)]。
 *   m2_want = RPDO_MAP_TARGET_VEL    -> 0x60FF 目标速度(32 位)，帧 7 字节
 *   m2_want = RPDO_MAP_TARGET_TORQUE -> 0x6071 目标力矩(16 位)，帧 5 字节
 * 两种通道一次只用一个（扫频宏 SWEEP_CH_PT 选择），由下面两个包装函数调用。 */
static uint8_t Rpdo1SetupMap(uint32_t m2_want, uint8_t nbyte, const char *what)
{
    uint32_t cob = 0u, typ = 0u, num = 0u, m1 = 0u, m2 = 0u, m3 = 0u;
    uint32_t want = (uint32_t)(0x200u + s_node);
    uint8_t  ok   = 1u;

    Dev_Joint_NmtPreOp(s_node);
    HAL_Delay(20u);
    s_nmt_state = 0xFFu;

    if (!Dev_Joint_SdoReadBlock(OD_RPDO1_COB, 1u, &cob, 100u)) goto fail;
    if (!Dev_Joint_SdoReadBlock(OD_RPDO1_COB, 2u, &typ, 100u)) goto fail;
    if (!Dev_Joint_SdoReadBlock(OD_RPDO1_MAP, 0u, &num, 100u)) goto fail;
    if (!Dev_Joint_SdoReadBlock(OD_RPDO1_MAP, 1u, &m1,  100u)) goto fail;
    if (!Dev_Joint_SdoReadBlock(OD_RPDO1_MAP, 2u, &m2,  100u)) goto fail;
    if (!Dev_Joint_SdoReadBlock(OD_RPDO1_MAP, 3u, &m3,  100u)) goto fail;

    printf("[RPDO] 原状 COB=0x%08lX 类型=%lu 项数=%lu [0x%08lX, 0x%08lX, 0x%08lX]\r\n",
           (unsigned long)cob, (unsigned long)typ, (unsigned long)num,
           (unsigned long)m1, (unsigned long)m2, (unsigned long)m3);

    if (!(num == 3u && m1 == RPDO_MAP_CONTROLWORD &&
          m2 == m2_want && m3 == RPDO_MAP_MODES))
    {
        ok  = Dev_Joint_SdoWriteBlock(OD_RPDO1_COB, 1u, cob | 0x80000000u, 4u);
        ok &= Dev_Joint_SdoWriteBlock(OD_RPDO1_MAP, 0u, 0u, 1u);
        ok &= Dev_Joint_SdoWriteBlock(OD_RPDO1_MAP, 1u, RPDO_MAP_CONTROLWORD, 4u);
        ok &= Dev_Joint_SdoWriteBlock(OD_RPDO1_MAP, 2u, m2_want, 4u);
        ok &= Dev_Joint_SdoWriteBlock(OD_RPDO1_MAP, 3u, RPDO_MAP_MODES, 4u);
        ok &= Dev_Joint_SdoWriteBlock(OD_RPDO1_MAP, 0u, 3u, 1u);
        if (ok == 0u) goto fail;
        printf("[RPDO] 已重映射：3 项 -> [0x60400010, 0x%08lX, 0x60600008]\r\n",
               (unsigned long)m2_want);
    }

    /* 传输类型 1 -> 255：不等 SYNC，收到就生效 */
    Dev_Joint_SdoWriteBlock(OD_RPDO1_COB, 2u, 255u, 1u);
    Dev_Joint_SdoReadBlock(OD_RPDO1_COB, 2u, &typ, 100u);
    if (typ == 255u)
    {
        s_rpdo_sync = 0u;
        printf("[RPDO] 传输类型 = 255（异步，收到就生效）\r\n");
    }
    else
    {
        s_rpdo_sync = 1u;
        printf("[RPDO] 传输类型 = %lu（改不动），改为每拍补一帧 SYNC(0x080)\r\n",
               (unsigned long)typ);
    }

    if (!Dev_Joint_SdoWriteBlock(OD_RPDO1_COB, 1u, want, 4u)) goto fail;

    Dev_Joint_SdoReadBlock(OD_RPDO1_COB, 1u, &cob, 100u);
    Dev_Joint_SdoReadBlock(OD_RPDO1_MAP, 0u, &num, 100u);
    Dev_Joint_SdoReadBlock(OD_RPDO1_MAP, 3u, &m3, 100u);
    if ((cob & 0x80000000u) != 0u || num != 3u || m3 != RPDO_MAP_MODES)
    {
        printf("[RPDO] 回读不一致：cob=0x%08lX 项数=%lu m3=0x%08lX\r\n",
               (unsigned long)cob, (unsigned long)num, (unsigned long)m3);
        goto fail;
    }

    s_rpdo_sent = 0u;
    printf("[RPDO] 已就绪 COB=0x%03lX，%u 字节 [控制字|%s|模式]\r\n",
           (unsigned long)want, (unsigned int)nbyte, what);
    return 1u;

fail:
    printf("[RPDO] 配置失败 abort=0x%08lX\r\n", (unsigned long)Dev_Joint_SdoAbortCode());
    s_rpdo_sync = 0u;
    return 0u;
}

uint8_t Dev_Joint_Rpdo1SetupVel(void)
{
    return Rpdo1SetupMap(RPDO_MAP_TARGET_VEL, 7u, "目标速度");
}

uint8_t Dev_Joint_Rpdo1SetupTorque(void)
{
    return Rpdo1SetupMap(RPDO_MAP_TARGET_TORQUE, 5u, "目标力矩");
}

uint8_t Dev_Joint_Rpdo1Send(uint16_t cw, int32_t vel, int8_t mode)
{
    uint8_t d[7];
    uint32_t u = (uint32_t)vel;

    d[0] = (uint8_t)(cw & 0xFFu);
    d[1] = (uint8_t)((cw >> 8) & 0xFFu);
    d[2] = (uint8_t)(u & 0xFFu);
    d[3] = (uint8_t)((u >> 8) & 0xFFu);
    d[4] = (uint8_t)((u >> 16) & 0xFFu);
    d[5] = (uint8_t)((u >> 24) & 0xFFu);
    d[6] = (uint8_t)mode;

    if (Bsp_Can_SendData(CAN_ID_STD, (uint32_t)COB_RPDO1(s_node), d, 7u) != HAL_OK)
    {
        s_tx_fail_cnt++;
        return 0u;
    }
    s_rpdo_sent++;
    return 1u;
}

/* PT 扫频：5 字节 [控制字(16) | 目标力矩 0x6071(16) | 模式(8)]，
 * 和 Dev_Joint_Rpdo1SetupTorque() 的映射配套。 */
uint8_t Dev_Joint_Rpdo1SendTorque(uint16_t cw, int16_t tau, int8_t mode)
{
    uint8_t d[5];
    uint16_t u = (uint16_t)tau;

    d[0] = (uint8_t)(cw & 0xFFu);
    d[1] = (uint8_t)((cw >> 8) & 0xFFu);
    d[2] = (uint8_t)(u & 0xFFu);
    d[3] = (uint8_t)((u >> 8) & 0xFFu);
    d[4] = (uint8_t)mode;

    if (Bsp_Can_SendData(CAN_ID_STD, (uint32_t)COB_RPDO1(s_node), d, 5u) != HAL_OK)
    {
        s_tx_fail_cnt++;
        return 0u;
    }
    s_rpdo_sent++;
    return 1u;
}

uint8_t Dev_Joint_RpdoNeedSync(void)   { return s_rpdo_sync; }
uint32_t Dev_Joint_RpdoSendCount(void) { return s_rpdo_sent; }

/* SYNC 广播：只有传输类型改不成 255 时才需要 */
uint8_t Dev_Joint_SyncSend(void)
{
    uint8_t d[1] = { 0u };
    if (Bsp_Can_SendData(CAN_ID_STD, (uint32_t)COB_SYNC, d, 0u) != HAL_OK)
    {
        s_tx_fail_cnt++;
        return 0u;
    }
    return 1u;
}

/* =====================================================================
 *  八、位置缓存（APP 层不直接碰 0x6064，统一走这里）
 * ===================================================================== */
void Dev_Joint_SetPosFreeze(uint8_t on)
{
    s_pos_freeze = on;
}

uint8_t Dev_Joint_ReadPos(int32_t *pos)
{
    uint32_t v   = 0;
    uint32_t now = HAL_GetTick();

    /* 冻结态：只返回缓存，不碰 SDO。控制环运行期间必开。 */
    if (s_pos_freeze != 0u)
    {
        if (pos != 0) *pos = s_pos_cache;
        return 1;
    }

    /* 节流到 20 Hz。原来 app_nj70 每收到一帧传感器数据（100 Hz）就读一次 0x6064，
     * 和导纳环 100 Hz 写 0x607A 完全同频，两个请求挤同一个 SDO 状态机；
     * 读还带 50 ms 阻塞超时，一旦超时就把主循环卡住，目标位置下发跟着断。
     * 20 Hz 对重力补偿显示和跟随偏差看门狗都够用。 */
    if (s_pos_t0 != 0u && (now - s_pos_t0) < DEV_POS_PERIOD_MS)
    {
        if (pos != 0) *pos = s_pos_cache;
        return 1;
    }
    s_pos_t0 = now;

    if (!Dev_Joint_SdoReadBlock(OD_POSITION_ACTUAL, 0, &v, 20))
        return 0;

    s_pos_cache = (int32_t)v;
    if (pos != 0) *pos = s_pos_cache;
    return 1;
}
/* =====================================================================
 *  查询接口（单行转发，按状态字 / SDO / NMT / 统计归类）
 * ===================================================================== */

/* ---- SDO 状态 ---- */
JointSdoState Dev_Joint_SdoState(void)      { return s_sdo_state; }
uint32_t      Dev_Joint_SdoAbortCode(void)  { return s_sdo_abort; }
uint32_t      Dev_Joint_SdoGhostCnt(void)   { return s_sdo_ghost; }
void          Dev_Joint_SetSdoTimeout(uint32_t ms) { s_sdo_timeout = ms; }

/* ---- 驱动器状态 ---- */
uint16_t Dev_Joint_Status(void)         { return s_status; }
uint32_t Dev_Joint_DigitalInputs(void)  { return s_di; }
uint8_t  Dev_Joint_ModeDisplay(void)    { return s_mode; }
uint16_t Dev_Joint_Emcy(void)           { return s_emcy; }
uint32_t Dev_Joint_EmcyCount(void)      { return s_emcy_cnt; }

/* ---- NMT ---- */
uint8_t  Dev_Joint_NmtResetNode(uint8_t node) { return nmt_send(NMT_RESET_NODE, node); }
uint8_t  Dev_Joint_NmtStart(uint8_t node)     { return nmt_send(NMT_START_NODE, node); }
uint8_t  Dev_Joint_NmtPreOp(uint8_t node)     { return nmt_send(NMT_PREOP_NODE, node); }
uint32_t Dev_Joint_BootCount(void)            { return s_boot_cnt; }
uint8_t  Dev_Joint_NmtState(void)             { return s_nmt_state; }

/* ---- 统计计数 ---- */
uint32_t Dev_Joint_RxCount(void)          { return s_rx_cnt; }
uint32_t Dev_Joint_SdoTimeoutCount(void)  { return s_sdo_to_cnt; }
uint32_t Dev_Joint_TxFailCount(void)      { return s_tx_fail_cnt; }
uint32_t Dev_Joint_Tpdo1Count(void)       { return s_tpdo1_cnt; }
