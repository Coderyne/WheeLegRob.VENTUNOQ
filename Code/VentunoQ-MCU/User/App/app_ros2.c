#include "app_ros2.h"
#include "communication_config.h"
#include "ux_api.h"
#include "ux_device_class_cdc_acm.h"

_Static_assert(TX_TIMER_TICKS_PER_SECOND == 1000, "CDC expects milliseconds");
static TX_THREAD rx_thread, tx_thread;
static _Alignas(8) ULONG rx_stack[1024], tx_stack[1024];
static UX_SLAVE_CLASS_CDC_ACM *volatile cdc;
static volatile uint32_t session;
static RosInput mailbox;
static RosTelemetry latest;
volatile uint32_t ros_tx_ok, ros_tx_errors, ros_rx_errors;

void App_RosConnect(void *instance)
{
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    cdc = instance;
    ++session;
    mailbox.connected = instance != NULL;
    mailbox.disconnected |= !instance;
    mailbox.valid = mailbox.fresh = false;
    mailbox.cmd = (RosCommand){0};
    /* 断连时清除运动指令，保留待处理的停止请求。 */
    TX_RESTORE
}

void App_RosTake(RosInput *out)
{
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    *out = mailbox;
    mailbox.fresh = mailbox.stop = mailbox.emergency = mailbox.disconnected = false;
    TX_RESTORE
}

void App_RosPublish(const Chassis *c, const INS_t *imu, uint32_t ms)
{
    static uint32_t previous;
    static uint64_t uptime;
    uptime += (uint32_t)(ms - previous);
    previous = ms;
    RosTelemetry sample;
    Control_Telemetry(&sample, c, imu, (float)uptime * 0.001f);
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    latest = sample;
    TX_RESTORE
}

static void receive(ULONG arg)
{
    (void)arg;
    RosParser parser = {0};
    uint32_t epoch = 0, last_read = 0;
    UCHAR data[512];
    for (;;)
    {
        uint32_t current = session;
        UX_SLAVE_CLASS_CDC_ACM *dev = cdc;
        if (!dev || current != session)
        {
            tx_thread_sleep(10);
            continue;
        }
        if (epoch != current)
        {
            parser.used = 0;
            epoch = current;
        }
        /* 每次读取一个 OUT 包，兼容满包后无零长度包的情况。 */
        UX_SLAVE_INTERFACE *iface = dev->ux_slave_class_cdc_acm_interface;
        UX_SLAVE_ENDPOINT *ep = iface ? iface->ux_slave_interface_first_endpoint : NULL;
        while (ep && (ep->ux_slave_endpoint_descriptor.bEndpointAddress & UX_ENDPOINT_DIRECTION))
            ep = ep->ux_slave_endpoint_next_endpoint;
        ULONG size = ep ? ep->ux_slave_endpoint_descriptor.wMaxPacketSize : 0;
        if (!size || size > sizeof data || current != session)
        {
            tx_thread_sleep(5);
            continue;
        }
        ULONG actual = 0;
        UINT rc = ux_device_class_cdc_acm_read(dev, data, size, &actual);
        /* 读取期间若发生重连，丢弃旧连接的数据。 */
        if (current != session)
            continue;
        if (rc != UX_SUCCESS)
        {
            ++ros_rx_errors;
            parser.used = 0;
            tx_thread_sleep(2);
            continue;
        }
        /* 同批指令一次提交，确保停止请求优先。 */
        RosInput batch = {0};
        uint32_t stamp = tx_time_get();
        if (!actual)
            continue;
        if (parser.used && stamp - last_read > ROS_FRAME_GAP_MS)
        {
            parser.used = 0;
            ++parser.bad;
        }
        last_read = stamp;
        for (ULONG i = 0; i < actual; ++i)
        {
            RosCommand cmd;
            if (Ros_ParseByte(&parser, data[i], &cmd))
                Control_Receive(&batch, &cmd, stamp);
        }
        TX_INTERRUPT_SAVE_AREA
        TX_DISABLE
        if (current == session)
        {
            if (batch.fresh)
            {
                mailbox.cmd = batch.cmd;
                mailbox.stamp_ms = stamp;
                mailbox.received += batch.received;
                mailbox.valid = mailbox.fresh = true;
                mailbox.emergency |= batch.emergency;
                mailbox.stop |= batch.stop;
            }
            mailbox.rejected += parser.bad;
        }
        TX_RESTORE
        parser.bad = 0;
    }
}

static void transmit(ULONG arg)
{
    (void)arg;
    ULONG next = tx_time_get();
    for (;;)
    {
        UX_SLAVE_CLASS_CDC_ACM *dev = cdc;
        if (dev)
        {
            RosTelemetry t;
            UCHAR frame[ROS_TLM_BYTES];
            ULONG actual = 0;
            TX_INTERRUPT_SAVE_AREA
            TX_DISABLE
            t = latest;
            TX_RESTORE
            Ros_Pack(&t, frame);
            if (ux_device_class_cdc_acm_write(dev, frame, sizeof frame, &actual) == UX_SUCCESS &&
                actual == sizeof frame)
                ++ros_tx_ok;
            else
                ++ros_tx_errors;
        }
        next += ROS_TELEMETRY_PERIOD_MS;
        ULONG now = tx_time_get();
        if ((LONG)(next - now) <= 0)
            next = now + ROS_TELEMETRY_PERIOD_MS;
        tx_thread_sleep(next - now);
    }
}

UINT App_RosInit(void)
{
    UINT rc = tx_thread_create(&rx_thread, "ROS2 RX", receive, 0, rx_stack, sizeof rx_stack, 10, 10,
                               TX_NO_TIME_SLICE, TX_AUTO_START);
    if (rc != TX_SUCCESS)
        return rc;
    return tx_thread_create(&tx_thread, "ROS2 TX", transmit, 0, tx_stack, sizeof tx_stack, 21, 21,
                            TX_NO_TIME_SLICE, TX_AUTO_START);
}
