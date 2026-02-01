#include "inverter.h"
#ifdef SOLAX_CAN
#include "config/allocations.h"
#include "config/limits.h"
#include "config/pins.h"
#include "sys/events/events.h"
#include "app/model.h"
#include "can2040.h"

#include <pico/stdlib.h>

// Solax inverter state machine states
static const int BATTERY_ANNOUNCE = 0;
static const int WAITING_FOR_CONTACTOR = 1;
static const int CONTACTOR_CLOSED = 2;

// Default Solax configuration values
static const int SolaxTimeout = 2000;

// CAN message translations from Solax protocol
static struct can2040_msg SOLAX_1801 = {
    .id = 0x1801,
    .dlc = 8,
    .data = {0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}
};

static struct can2040_msg SOLAX_1872 = {
    .id = 0x1872,
    .dlc = 8,
    .data = {0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}
};

static struct can2040_msg SOLAX_1873 = {
    .id = 0x1873,
    .dlc = 8,
    .data = {0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}
};

static struct can2040_msg SOLAX_1874 = {
    .id = 0x1874,
    .dlc = 8,
    .data = {0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}
};

static struct can2040_msg SOLAX_1875 = {
    .id = 0x1875,
    .dlc = 8,
    .data = {0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}
};

static struct can2040_msg SOLAX_1876 = {
    .id = 0x1876,
    .dlc = 8,
    .data = {0x0, 0x0, 0xE2, 0x0C, 0x0, 0x0, 0xD7, 0x0C}
};

static struct can2040_msg SOLAX_1877 = {
    .id = 0x1877,
    .dlc = 8,
    .data = {0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}
};

static struct can2040_msg SOLAX_1878 = {
    .id = 0x1878,
    .dlc = 8,
    .data = {0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}
};

static struct can2040_msg SOLAX_187E = {
    .id = 0x187E,
    .dlc = 8,
    .data = {0x60, 0xEA, 0x0, 0x0, 0x64, 0x0, 0x0, 0x0}
};

static struct can2040_msg SOLAX_187A = {
    .id = 0x187A,
    .dlc = 8,
    .data = {0x01, 0x50, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}
};

static struct can2040_msg SOLAX_1881 = {
    .id = 0x1881,
    .dlc = 8,
    .data = {0x10, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}
};

static struct can2040_msg SOLAX_1882 = {
    .id = 0x1882,
    .dlc = 8,
    .data = {0x10, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}
};

static struct can2040_msg SOLAX_100A001 = {
    .id = 0x100A001,
    .dlc = 0
};

static struct can2040 cbus;
static bool inverter_present = false;

static uint8_t state = BATTERY_ANNOUNCE;
static unsigned long LastFrameTime = 0;

static void PIOx_IRQHandler(void)
{
    can2040_pio_irq_handler(&cbus);
}

static void can2040_cb(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg)
{
    if (notify != CAN2040_NOTIFY_RX) return;
    (void)cd;

    if (msg->id == 0x1871) {
        inverter_present = true;

        // Process Solax inverter messages
        if ((msg->data[0] == 0x01) || (msg->data[0] == 0x02)) {
            LastFrameTime = millis();

            // Check for contactor commands from inverter
            if (msg->data[4] == 0x01) {
                // Inverter requests contactor close
                if (state == BATTERY_ANNOUNCE) {
                    // Set contactor request to close
                    state = WAITING_FOR_CONTACTOR;
                }
            } else if (msg->data[4] == 0x00) {
                // Inverter requests contactor open
                if (state == CONTACTOR_CLOSED) {
                    // Set contactor request to open
                    state = BATTERY_ANNOUNCE;
                }
            }
            transmit_can_messages();
            raise_bms_event(ERR_INVERTER_DETECTED, msg->id);
        }
    }
}

void init_inverter() {
    const int can_bitrate = 500000; // 500 kbps

    can2040_setup(&cbus, CAN2040_PIO_NUM);
    can2040_callback_config(&cbus, can2040_cb);

    // Enable irqs
    irq_set_exclusive_handler(CAN2040_PIO_IRQ0, PIOx_IRQHandler);
    irq_set_priority(CAN2040_PIO_IRQ0, 1);
    irq_set_enabled(CAN2040_PIO_IRQ0, 1);

    // Start canbus
    can2040_start(&cbus, SYS_CLK_HZ, can_bitrate, PIN_CAN_RX, PIN_CAN_TX);

    // Initialize state
    state = BATTERY_ANNOUNCE;
    inverter_present = false;
}

static void update_values(bms_model_t *model) {
    // Calculate required values
    int16_t temperature_average = (model->temperature_max_dC + model->temperature_min_dC) / 2;
    uint16_t capped_capacity_Wh;
    uint16_t capped_remaining_capacity_Wh;

    // Handle capacity limits
    if (model->working_capacity_mC > 65000 * 3600 * 100) {
        capped_capacity_Wh = 65000;
    } else {
        capped_capacity_Wh = model->working_capacity_mC / 3600 / 100;
    }

    if (model->working_capacity_mC > 65000 * 3600 * 100) {
        capped_remaining_capacity_Wh = 65000;
    } else {
        capped_remaining_capacity_Wh = model->working_capacity_mC / 3600 / 100;
    }

    // Update CAN messages
    SOLAX_1872.data[0] = (uint8_t)model->cell_voltage_working_max_mV / 100;
    SOLAX_1872.data[1] = ((model->cell_voltage_working_max_mV / 100) >> 8);
    SOLAX_1872.data[2] = (uint8_t)model->cell_voltage_working_min_mV / 100;
    SOLAX_1872.data[3] = ((model->cell_voltage_working_min_mV / 100) >> 8);
    SOLAX_1872.data[4] = (uint8_t)model->charge_current_limit_dA;
    SOLAX_1872.data[5] = (model->charge_current_limit_dA >> 8);
    SOLAX_1872.data[6] = (uint8_t)model->discharge_current_limit_dA;
    SOLAX_1872.data[7] = (model->discharge_current_limit_dA >> 8);

    SOLAX_1873.data[0] = (uint8_t)model->battery_voltage_mV / 100;
    SOLAX_1873.data[1] = ((model->battery_voltage_mV / 100) >> 8);
    SOLAX_1873.data[2] = (int8_t)model->current_mA / 100;
    SOLAX_1873.data[3] = ((model->current_mA / 100) >> 8);
    SOLAX_1873.data[4] = (uint8_t)(model->soc / 100);
    SOLAX_1873.data[6] = (uint8_t)(capped_remaining_capacity_Wh / 10);
    SOLAX_1873.data[7] = ((capped_remaining_capacity_Wh / 10) >> 8);

    SOLAX_1874.data[0] = (int8_t)model->temperature_max_dC;
    SOLAX_1874.data[1] = (model->temperature_max_dC >> 8);
    SOLAX_1874.data[2] = (int8_t)model->temperature_min_dC;
    SOLAX_1874.data[3] = (model->temperature_min_dC >> 8);
    SOLAX_1874.data[4] = (uint8_t)(model->cell_voltage_max_mV);
    SOLAX_1874.data[5] = (model->cell_voltage_max_mV >> 8);
    SOLAX_1874.data[6] = (uint8_t)(model->cell_voltage_min_mV);
    SOLAX_1874.data[7] = (model->cell_voltage_min_mV >> 8);

    SOLAX_1875.data[0] = (uint8_t)temperature_average;
    SOLAX_1875.data[1] = (temperature_average >> 8);
    SOLAX_1875.data[2] = SOLAX_NUMBER_OF_MODULES;
    SOLAX_1875.data[4] = (uint8_t)(state == CONTACTOR_CLOSED ? 0x01 : 0x00);

    SOLAX_1876.data[0] = (int8_t)model->temperature_max_dC;
    SOLAX_1876.data[1] = (model->temperature_max_dC >> 8);
    SOLAX_1876.data[2] = (uint8_t)model->cell_voltage_max_mV;
    SOLAX_1876.data[3] = (model->cell_voltage_max_mV >> 8);
    SOLAX_1876.data[4] = (int8_t)model->temperature_min_dC;
    SOLAX_1876.data[5] = (model->temperature_min_dC >> 8);
    SOLAX_1876.data[6] = (uint8_t)model->cell_voltage_min_mV;
    SOLAX_1876.data[7] = (model->cell_voltage_min_mV >> 8);

    SOLAX_1877.data[4] = SOLAX_BATTERY_TYPE;
    SOLAX_1877.data[6] = (uint8_t)0x22;
    SOLAX_1877.data[7] = (uint8_t)0x02;

    SOLAX_1878.data[0] = (uint8_t)model->battery_voltage_mV / 100;
    SOLAX_1878.data[1] = ((model->battery_voltage_mV / 100) >> 8);
    SOLAX_1878.data[4] = (uint8_t)model->nameplate_capacity_mC / 3600 / 100;
    SOLAX_1878.data[5] = ((model->nameplate_capacity_mC / 3600 / 100) >> 8);
    SOLAX_1878.data[6] = ((model->nameplate_capacity_mC / 3600 / 100) >> 16);
    SOLAX_1878.data[7] = ((model->nameplate_capacity_mC / 3600 / 100) >> 24);

    SOLAX_187E.data[0] = (uint8_t)model->nameplate_capacity_mC / 3600 / 100;
    SOLAX_187E.data[1] = ((model->nameplate_capacity_mC / 3600 / 100) >> 8);
    SOLAX_187E.data[2] = ((model->nameplate_capacity_mC / 3600 / 100) >> 16);
    SOLAX_187E.data[3] = ((model->nameplate_capacity_mC / 3600 / 100) >> 24);
    SOLAX_187E.data[4] = (uint8_t)(model->soh / 100);
    SOLAX_187E.data[5] = (uint8_t)(model->soc / 100);
}

static void transmit_can_messages() {
    // Send all Solax CAN messages
    can2040_transmit(&cbus, &SOLAX_187E);
    can2040_transmit(&cbus, &SOLAX_187A);
    can2040_transmit(&cbus, &SOLAX_1872);
    can2040_transmit(&cbus, &SOLAX_1873);
    can2040_transmit(&cbus, &SOLAX_1874);
    can2040_transmit(&cbus, &SOLAX_1875);
    can2040_transmit(&cbus, &SOLAX_1876);
    can2040_transmit(&cbus, &SOLAX_1877);
    can2040_transmit(&cbus, &SOLAX_1878);
    can2040_transmit(&cbus, &SOLAX_100A001);
}

void inverter_tick(bms_model_t *model) {
    // This should get called every 100ms

    if (!inverter_present) {
        // We haven't received any CAN messages from the inverter yet
        return;
    }

    // Update values from model
    update_values(model);

    // we never change model in the interrupt function as this could cause race conditions
    // therefore we have to do it here

    // contactors open and inverter requests closing
    if(model->contactor_sm.state == CONTACTORS_STATE_OPEN && state == WAITING_FOR_CONTACTOR) {
        model->contactor_req = CONTACTORS_REQUEST_CLOSE;
    }

    // contactors closed after inverter requested closing
    if(model->contactor_sm.state == CONTACTORS_STATE_CLOSED && state == WAITING_FOR_CONTACTOR) {
        state = CONTACTOR_CLOSED;
    }

    // state went back to announce, open contactors
    if(model->contactor_sm.state == CONTACTORS_STATE_CLOSED && state == BATTERY_ANNOUNCE) {
        model->contactor_req = CONTACTORS_REQUEST_OPEN;
    }

    if (millis() - LastFrameTime >= SolaxTimeout) {
        model->contactor_req = CONTACTORS_REQUEST_OPEN;
        state = BATTERY_ANNOUNCE;
        inverter_present = false;
    }
}
#endif