/*
  One-way copy ("tee") of selected u-blox UBX messages from the internal
  GPS UART onto the external serial port, while the GPS keeps being used
  normally over DroneCAN.

  Enabled with SER_UBX_TEE=1. Has no effect in serial/I2C mode
  (SER_I2C_MODE=1), where the external port is already a full passthrough.

  Output: 115200 8N1 (the port's existing baud), complete checksum-verified
  UBX frames only:
    NAV-PVT    (0x01 0x07)  position/velocity/time
    SEC-SIG    (0x27 0x09)  jamming / spoofing state
    MON-RF     (0x0A 0x38)  per-band jamming indicators
    NAV-STATUS (0x01 0x03)  only if something else makes the GPS send it

  NAV-PVT is already streamed by the GPS driver. SEC-SIG and MON-RF are
  polled here at 1Hz; the GPS driver ignores the replies. NAV-STATUS is
  deliberately not polled: the driver turns it off once it has NAV-PVT and
  would flag the GPS as unconfigured each time one arrived.

  Nothing received on the external port is passed to the GPS.
 */

#include "AP_Periph.h"

#ifdef HAL_PERIPH_UBX_TEE_PORT

extern const AP_HAL::HAL &hal;

#define UBX_TEE_POLL_INTERVAL_MS 1000U
#define UBX_TEE_MAX_SKIP_LEN     4096U

static bool ubx_tee_wanted(uint8_t cls, uint8_t id)
{
    return (cls == 0x01 && (id == 0x07 || id == 0x03)) ||
           (cls == 0x27 && id == 0x09) ||
           (cls == 0x0A && id == 0x38);
}

void AP_Periph_FW::ubx_tee_update()
{
    if (g.ubx_tee <= 0) {
        return;
    }
#ifdef I2C_SLAVE_ENABLED
    if (g.serial_i2c_mode) {
        return;
    }
#endif
    const int8_t gps_port = get_default_tunnel_serial_port();
    auto *out = hal.serial(HAL_PERIPH_UBX_TEE_PORT);
    if (gps_port < 0 || gps_port == HAL_PERIPH_UBX_TEE_PORT || out == nullptr) {
        return;
    }
    auto *gps_uart = hal.serial(gps_port);
    if (gps_uart == nullptr) {
        return;
    }
    auto &t = ubx_tee;
    if (t.buffer == nullptr) {
        t.buffer = new ByteBuffer(2048);
        if (t.buffer == nullptr) {
            return;
        }
    }

    // the DroneCAN serial tunnel (u-center via the autopilot) uses the same
    // single monitor slot on the GPS uart. Stand down while it is active.
    if (monitor.uart != nullptr) {
        t.attached = false;
        return;
    }
    if (!t.attached) {
        t.buffer->clear();
        t.state = 0;
        t.skip = 0;
        gps_uart->set_monitor_read_buffer(t.buffer);
        t.attached = true;
        if (!t.announced) {
            t.announced = true;
            can_printf("UBX tee on SERIAL%u", unsigned(HAL_PERIPH_UBX_TEE_PORT));
        }
    }

    // poll the messages the GPS driver does not stream
    const uint32_t now_ms = AP_HAL::millis();
    if (gps.status() != AP_GPS::NO_GPS &&
        now_ms - t.last_poll_ms >= UBX_TEE_POLL_INTERVAL_MS) {
        t.last_poll_ms = now_ms;
        static const uint8_t polls[] = {
            0xB5, 0x62, 0x27, 0x09, 0x00, 0x00, 0x30, 0xB7,  // SEC-SIG
            0xB5, 0x62, 0x0A, 0x38, 0x00, 0x00, 0x42, 0xD0,  // MON-RF
        };
        if (gps_uart->txspace() >= sizeof(polls)) {
            gps_uart->write(polls, sizeof(polls));
        }
    }

    // parse what the GPS driver has read since last time
    uint8_t chunk[128];
    for (uint8_t loops = 0; loops < 16; loops++) {
        const uint32_t n = t.buffer->read(chunk, sizeof(chunk));
        if (n == 0) {
            break;
        }
        for (uint32_t i = 0; i < n; i++) {
            const uint8_t b = chunk[i];
            if (t.skip > 0) {
                // body of a frame we are not forwarding
                t.skip--;
                continue;
            }
            switch (t.state) {
            case 0:
                if (b == 0xB5) {
                    t.frame[0] = b;
                    t.state = 1;
                }
                break;
            case 1:
                if (b == 0x62) {
                    t.frame[1] = b;
                    t.state = 2;
                } else {
                    t.state = (b == 0xB5) ? 1 : 0;
                }
                break;
            default:
                t.frame[t.state++] = b;
                if (t.state == 6) {
                    // header complete
                    const uint16_t len = t.frame[4] | (uint16_t(t.frame[5]) << 8);
                    t.frame_len = len + 8U;
                    if (!ubx_tee_wanted(t.frame[2], t.frame[3]) ||
                        t.frame_len > sizeof(t.frame)) {
                        // step over payload and checksum. An implausible
                        // length means we lost sync, so just resync
                        t.skip = (len <= UBX_TEE_MAX_SKIP_LEN) ? (len + 2U) : 0;
                        t.state = 0;
                    }
                } else if (t.state > 6 && t.state == t.frame_len) {
                    uint8_t ck_a = 0, ck_b = 0;
                    for (uint16_t k = 2; k < t.frame_len - 2U; k++) {
                        ck_a += t.frame[k];
                        ck_b += ck_a;
                    }
                    if (ck_a == t.frame[t.frame_len - 2U] &&
                        ck_b == t.frame[t.frame_len - 1U] &&
                        out->txspace() >= t.frame_len) {
                        // single write so a frame is never split
                        out->write(t.frame, t.frame_len);
                    }
                    t.state = 0;
                }
                break;
            }
        }
    }
}

#endif // HAL_PERIPH_UBX_TEE_PORT
