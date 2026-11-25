#include "runtime.h"
#include "serial.h"
#include "ubx.h"
#include "onboard.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

volatile uint32_t gnss_bad, pps_overruns;
static volatile uint32_t edge_count, capture, capture_imu_tick;
void gnss_pps_irq(uint32_t us) {
    capture = us;
    capture_imu_tick=imu_edges;
    edge_count++;
}

void ReadGnssTask(void *argument) {
    (void)argument;
    UbxReader parser = {0};
    uint32_t previous_edge = 0, last_pvt = 0, last_config = 0, old_drops = 0, last_byte = 0;
    uint32_t config_sent_us = 0;
    bool configured = false, recent_pvt = false, attempted = false, awaiting_ack = false;
    bool configuration_rejected = false;
    uint32_t generation = setup_generation();
    for (;;) {
        service_alive(TASK_GNSS);
        if (ATLAS_GROUND) {
            osDelay(500);
            continue;
        }
        uint32_t now = HAL_GetTick(), dropped = serial_drops(PORT_GNSS);
        uint32_t requested = setup_generation();
        if (requested != generation) {
            generation = requested;
            configured = recent_pvt = attempted = awaiting_ack = configuration_rejected = false;
            parser.state = 0;
        }
        if (dropped != old_drops || (parser.state && now - last_byte > 250)) {
            old_drops = dropped;
            parser.state = 0;
            parser.bad++;
        }
        /* Queueing a UART write is not receiver acceptance. Retry missing/NAK
         * acknowledgments with backoff, even if old NAV-PVT packets still flow. */
        if (!attempted || (now-last_config >= 5000u && (!configured || now-last_pvt > 5000u))) {
            uint8_t cmd[UBX_CONFIG_CAPACITY];
            size_t n = ubx_enable_pvt(cmd);
            /* Use the UART RX clock and prevent scheduling between queueing
             * the write and capturing its timestamp. */
            taskENTER_CRITICAL();
            bool sent = serial_write(PORT_GNSS, cmd, n);
            if (sent) config_sent_us = __HAL_TIM_GET_COUNTER(&htim2);
            taskEXIT_CRITICAL();
            if (sent) {
                configured = false;
                awaiting_ack = true;
                configuration_rejected = false;
            }
            attempted = true;
            last_config = now;
        }
        uint8_t b;
        uint32_t byte_us;
        /* A continuously refilled/faulting UART must still yield to replay,
         * PPS publication and the scheduler. This exceeds normal 10 Hz traffic. */
        for (unsigned consumed=0; consumed<256 && serial_gnss_pop(&b,&byte_us); consumed++) {
            last_byte = now;
            bool pvt = ubx_read(&parser, b);
            /* A matching ACK already buffered before this write belongs to
             * an earlier attempt. The attempt interval fits in half a TIM2 wrap. */
            if (awaiting_ack && parser.config_ack && (int32_t)(byte_us - config_sent_us) > 0) {
                configured = parser.config_ack > 0;
                configuration_rejected = !configured;
                awaiting_ack = false;
            }
            if (pvt) {
                /* Do not turn UART task backlog into a fresh flight observation.
                 * byte_us is the captured arrival time of the final frame byte.
                 * Unsigned subtraction also rejects future captures, across the
                 * 32-bit TIM2 wrap. Count discarded stale frames in gnss_bad;
                 * publishing their raw contents would refresh runtime latest. */
                if (__HAL_TIM_GET_COUNTER(&htim2)-byte_us>100000u) {
                    parser.bad++;
                    continue;
                }
                Record r = {.kind = GNSS};
                memcpy(r.pvt, parser.data, PVT_BYTES);
                uint32_t before, after, pps;
                do {
                    before=edge_count; __DMB(); pps=capture; __DMB(); after=edge_count;
                } while (before!=after);
                estimator_pvt(r.pvt,byte_us,pps,after!=0);
                publish(&r);
                recent_pvt = true;
                last_pvt = now;
            }
        }
        gnss_bad = parser.bad;
        /* Once stale, only a new packet can restore the transport status across tick wraps. */
        if (now - last_pvt >= 3000u) recent_pvt = false;
        set_device_status(DEV_GNSS, configuration_rejected ? 3 : !configured ? 2 : recent_pvt ? 0 : 1);
        uint32_t a, before, after, imu_tick;
        do {
            before = edge_count;
            __DMB();
            a = capture;
            imu_tick=capture_imu_tick;
            __DMB();
            after = edge_count;
        } while (before != after);
        if (after != previous_edge) {
            pps_overruns += after - previous_edge - 1;
            previous_edge = after;
            Record r = {.kind = PPS, .value = {(int32_t)after, (int32_t)a, (int32_t)imu_tick}};
            publish(&r);
        }
        uint32_t replay_began=__HAL_TIM_GET_COUNTER(&htim2);
        estimator_background();
        estimator_replay_timing(__HAL_TIM_GET_COUNTER(&htim2)-replay_began);
        osDelay(3);
    }
}
