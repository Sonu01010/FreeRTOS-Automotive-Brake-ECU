#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <fcntl.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#define PRIO_CAN_PRODUCER   4
#define PRIO_CAN_DECODE     3   /* Task 1: High Priority */
#define PRIO_SENSOR_CTRL    2   /* Task 2: Medium Priority */
#define PRIO_DIAGNOSTICS    1   /* Task 3: Low Priority */

typedef struct {
    float    speed_kmh;
    uint16_t obstacle_dist_cm;
    uint8_t  brake_pressure_pct;
    bool     aeb_active;
    bool     reverse_flag;
    uint8_t  last_alive_ctr;
    uint32_t rx_frames;
    uint32_t e2e_faults;
    uint32_t sem_triggers;
    uint8_t  raw_bytes[8];
    char     phase_name[36];
    char     status_msg[48];
} VehicleState_t;

static QueueHandle_t     xCanRxQueue = NULL;
static SemaphoreHandle_t xBrakeSem   = NULL;
static SemaphoreHandle_t xStateMutex = NULL;
static VehicleState_t    g_state;
static bool              g_use_vcan0 = false;

static void safe_print(const char *str) {
    vTaskSuspendAll();
    size_t len = strlen(str);
    ssize_t unused = write(STDOUT_FILENO, str, len);
    (void)unused;
    xTaskResumeAll();
}

static uint8_t compute_xor(const uint8_t *d) {
    uint8_t x = 0;
    for (int i = 0; i < 7; ++i) x ^= d[i];
    return x;
}

static struct can_frame make_aeb_frame(bool aeb, uint16_t dist_cm, uint8_t alive, bool corrupt_crc) {
    struct can_frame f;
    memset(&f, 0, sizeof(f));
    f.can_id  = 0x101;
    f.can_dlc = 8;
    f.data[0] = aeb ? 0x01 : 0x00;
    f.data[1] = aeb ? 0xFF : 0x00;
    f.data[2] = (uint8_t)((dist_cm >> 8) & 0xFF);
    f.data[3] = (uint8_t)(dist_cm & 0xFF);
    f.data[4] = 0x00;
    f.data[5] = 0x00;
    f.data[6] = alive & 0x0F;
    f.data[7] = compute_xor(f.data);
    if (corrupt_crc) f.data[7] ^= 0xAA;
    return f;
}

static void make_bar(char *out, int width, float ratio) {
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;
    int fill = (int)(ratio * width + 0.5f);
    out[0] = '[';
    for (int i = 0; i < width; ++i) {
        out[i + 1] = (i < fill) ? '#' : '-';
    }
    out[width + 1] = ']';
    out[width + 2] = '\0';
}

static void vCanProducerTask(void *pvParams) {
    (void)pvParams;
    int can_sock = -1;
    if (g_use_vcan0) {
        can_sock = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (can_sock >= 0) {
            struct ifreq ifr;
            strncpy(ifr.ifr_name, "vcan0", IFNAMSIZ - 1);
            if (ioctl(can_sock, SIOCGIFINDEX, &ifr) == 0) {
                struct sockaddr_can addr;
                memset(&addr, 0, sizeof(addr));
                addr.can_family = AF_CAN;
                addr.can_ifindex = ifr.ifr_ifindex;
                bind(can_sock, (struct sockaddr *)&addr, sizeof(addr));
                fcntl(can_sock, F_SETFL, O_NONBLOCK);
            }
        }
    }

    TickType_t xLastWake = xTaskGetTickCount();
    uint32_t step = 0;
    uint8_t alive = 0;

    for (;;) {
        if (g_use_vcan0 && can_sock >= 0) {
            struct can_frame f;
            while (read(can_sock, &f, sizeof(f)) == sizeof(f)) {
                if ((f.can_id & CAN_EFF_MASK) == 0x101) {
                    xQueueSend(xCanRxQueue, &f, 0);
                }
            }
        } else {
            struct can_frame f;
            uint32_t t_ms = step * 100;
            const char *phase = "PHASE 1: HIGHWAY CRUISE";
            if (t_ms < 3500) {
                uint16_t d = (uint16_t)(4500 - (step * 100));
                f = make_aeb_frame(false, d, alive, false);
                alive = (alive + 1) & 0x0F;
                phase = "PHASE 1: HIGHWAY CRUISE";
            } else if (t_ms < 8000) {
                uint16_t d = (t_ms < 5500) ? (uint16_t)(54 - ((t_ms - 3500) / 100)) : 32;
                f = make_aeb_frame(true, d, alive, false);
                alive = (alive + 1) & 0x0F;
                phase = "PHASE 2: AEB EMERGENCY BRAKE";
            } else if (t_ms < 11000) {
                f = make_aeb_frame(false, 900, alive, true);
                alive = (alive + 1) & 0x0F;
                phase = "PHASE 3: E2E CRC FAULT INJECT";
            } else if (t_ms < 14000) {
                f = make_aeb_frame(false, 1200, alive, false);
                phase = "PHASE 4: ALIVE COUNTER FREEZE";
            } else if (t_ms < 17500) {
                f = make_aeb_frame(false, 2500, alive, false);
                alive = (alive + 1) & 0x0F;
                phase = "PHASE 5: SAFE RECOVERY";
            } else {
                step = 0;
                continue;
            }
            if (xSemaphoreTake(xStateMutex, pdMS_TO_TICKS(5)) == pdPASS) {
                snprintf(g_state.phase_name, sizeof(g_state.phase_name), "%s", phase);
                xSemaphoreGive(xStateMutex);
            }
            xQueueSend(xCanRxQueue, &f, pdMS_TO_TICKS(10));
            step++;
        }
        vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(100));
    }
}

static void vCanDecodeTask(void *pvParams) {
    (void)pvParams;
    struct can_frame frame;
    bool first_frame = true;

    for (;;) {
        if (xQueueReceive(xCanRxQueue, &frame, portMAX_DELAY) == pdPASS) {
            if ((frame.can_id & CAN_EFF_MASK) != 0x101 || frame.can_dlc != 8) continue;

            uint8_t calc_crc = compute_xor(frame.data);
            uint8_t rx_crc   = frame.data[7];
            uint8_t alive    = frame.data[6] & 0x0F;

            if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdPASS) {
                g_state.rx_frames++;
                memcpy(g_state.raw_bytes, frame.data, 8);

                if (calc_crc != rx_crc) {
                    g_state.e2e_faults++;
                    snprintf(g_state.status_msg, sizeof(g_state.status_msg),
                             "E2E_CRC_FAIL (EXP:%02X RX:%02X)", calc_crc, rx_crc);
                } else if (!first_frame && (alive == g_state.last_alive_ctr)) {
                    g_state.e2e_faults++;
                    snprintf(g_state.status_msg, sizeof(g_state.status_msg),
                             "ALIVE_CTR_STALE (CTR=%u)", alive);
                } else {
                    first_frame = false;
                    g_state.last_alive_ctr     = alive;
                    g_state.aeb_active         = (frame.data[0] == 0x01);
                    g_state.brake_pressure_pct = (frame.data[1] == 0xFF) ? 100 : (uint8_t)((frame.data[1] * 100) / 255);
                    g_state.obstacle_dist_cm   = (uint16_t)(((uint16_t)frame.data[2] << 8) | frame.data[3]);
                    g_state.reverse_flag       = (frame.data[4] == 0x01);

                    if (g_state.aeb_active) {
                        snprintf(g_state.status_msg, sizeof(g_state.status_msg), "AEB_ENGAGED_100PCT");
                        g_state.sem_triggers++;
                        xSemaphoreGive(xBrakeSem);
                    } else {
                        snprintf(g_state.status_msg, sizeof(g_state.status_msg), "NOMINAL_E2E_OK");
                    }
                }
                xSemaphoreGive(xStateMutex);
            }
        }
    }
}

static void vSensorControlTask(void *pvParams) {
    (void)pvParams;
    TickType_t xLastWake = xTaskGetTickCount();
    const float dt = 0.05f;

    for (;;) {
        bool emergency_sem = (xSemaphoreTake(xBrakeSem, 0) == pdPASS);

        if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdPASS) {
            if (emergency_sem || g_state.aeb_active) {
                g_state.speed_kmh -= 32.4f * dt;
                if (g_state.speed_kmh < 0.0f) g_state.speed_kmh = 0.0f;
            } else {
                if (g_state.speed_kmh < 65.0f) {
                    g_state.speed_kmh += 12.0f * dt;
                    if (g_state.speed_kmh > 65.0f) g_state.speed_kmh = 65.0f;
                }
            }
            xSemaphoreGive(xStateMutex);
        }
        vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(50));
    }
}

static void vDiagnosticsTask(void *pvParams) {
    (void)pvParams;
    TickType_t xLastWake = xTaskGetTickCount();
    char buf[2048];
    char spd_bar[24];
    char brk_bar[24];

    safe_print("\033[2J\033[H");
    for (;;) {
        VehicleState_t snap;
        if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdPASS) {
            snap = g_state;
            xSemaphoreGive(xStateMutex);
        }

        UBaseType_t stackFree = uxTaskGetStackHighWaterMark(NULL);
        size_t heapFree = xPortGetFreeHeapSize();
        TickType_t now_ms = xTaskGetTickCount();

        bool is_fault = (strstr(snap.status_msg, "FAIL") != NULL || strstr(snap.status_msg, "STALE") != NULL);
        const char *color = is_fault ? "\033[1;33m" : (snap.aeb_active ? "\033[1;31m" : "\033[1;32m");

        make_bar(spd_bar, 16, snap.speed_kmh / 65.0f);
        make_bar(brk_bar, 16, snap.brake_pressure_pct / 100.0f);

        snprintf(buf, sizeof(buf),
            "\033[H"
            "========================================================================\n"
            "   FREERTOS AUTOMOTIVE BRAKE ECU SIMULATOR (GCC_POSIX | 1kHz TICK)      \n"
            "========================================================================\n"
            " RTOS Tick   : %-8lu ms | Mode     : %s\n"
            " Active Phase: \033[1;36m%-32s\033[0m\n"
            " CAN ID 0x101: %02X %02X %02X %02X %02X %02X %02X %02X | RX Count: %-6u\n"
            "------------------------------------------------------------------------\n"
            " [T1 High P3] ECU Status    : %s%-29s\033[0m\n"
            " [T1 High P3] Brake Request : %s %3u%%  Dist: %4u cm (%4.2fm)\n"
            " [T2 Med  P2] Vehicle Speed : %s %5.1f km/h\n"
            " [T2 Med  P2] Alive Counter : %-2u / 15      | E2E Faults: %-5u\n"
            " [T3 Low  P1] Sem Triggers  : %-6u       | Heap Free : %zu B\n"
            " [T3 Low  P1] Free Stack    : %-6lu words | Primitives: Q+Sem+Mutex\n"
            "========================================================================\n"
            " Press Ctrl+C to stop ECU simulator.\033[K\n",
            (unsigned long)now_ms,
            g_use_vcan0 ? "LIVE SocketCAN (vcan0)" : "AUTO DRIVE+FAULT CYCLE",
            g_use_vcan0 ? "EXTERNAL ROS2 vcan0 FEED" : snap.phase_name,
            snap.raw_bytes[0], snap.raw_bytes[1], snap.raw_bytes[2], snap.raw_bytes[3],
            snap.raw_bytes[4], snap.raw_bytes[5], snap.raw_bytes[6], snap.raw_bytes[7],
            snap.rx_frames,
            color, snap.status_msg,
            brk_bar, snap.brake_pressure_pct, snap.obstacle_dist_cm, snap.obstacle_dist_cm / 100.0f,
            spd_bar, snap.speed_kmh,
            snap.last_alive_ctr, snap.e2e_faults,
            snap.sem_triggers, heapFree,
            (unsigned long)stackFree
        );
        safe_print(buf);
        vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(150));
    }
}

int main(int argc, char **argv) {
    if (argc > 1 && strcmp(argv[1], "--vcan0") == 0) {
        g_use_vcan0 = true;
    }

    memset(&g_state, 0, sizeof(g_state));
    g_state.speed_kmh = 65.0f;
    snprintf(g_state.phase_name, sizeof(g_state.phase_name), "BOOTING_ECU");
    snprintf(g_state.status_msg, sizeof(g_state.status_msg), "BOOTING_ECU");

    xCanRxQueue = xQueueCreate(16, sizeof(struct can_frame));
    xBrakeSem   = xSemaphoreCreateBinary();
    xStateMutex = xSemaphoreCreateMutex();

    xTaskCreate(vCanProducerTask,   "CAN_RX_PROD", 2048, NULL, PRIO_CAN_PRODUCER, NULL);
    xTaskCreate(vCanDecodeTask,     "T1_CAN_DEC",  2048, NULL, PRIO_CAN_DECODE,   NULL);
    xTaskCreate(vSensorControlTask, "T2_VEH_CTRL", 2048, NULL, PRIO_SENSOR_CTRL,  NULL);
    xTaskCreate(vDiagnosticsTask,   "T3_ECU_DIAG", 2048, NULL, PRIO_DIAGNOSTICS,  NULL);

    vTaskStartScheduler();
    return 0;
}
