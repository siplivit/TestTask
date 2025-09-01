#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cerrno>
#include <cmath>

static uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

int open_uart(const char* dev, speed_t baud = B115200) {
    int fd = ::open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) { std::perror("open"); return -1; }

    termios tio{};
    if (tcgetattr(fd, &tio) < 0) { std::perror("tcgetattr"); ::close(fd); return -1; }
    cfmakeraw(&tio);
    cfsetispeed(&tio, baud);
    cfsetospeed(&tio, baud);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cc[VMIN]  = 1;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &tio) < 0) { std::perror("tcsetattr"); ::close(fd); return -1; }
    return fd;
}

int main() {
    const char* dev = "/dev/serial0";
    int fd = open_uart(dev);
    if (fd < 0) return 1;

    enum State { WAIT_START, READ_HDR, READ_PAYLOAD, READ_CRC, READ_END };
    State st = WAIT_START;

    const uint8_t START = 0xA5, END = 0x5A;
    uint8_t hdr[3];  // MSGID, SEQ, LEN
    uint8_t payload[256];
    uint8_t crc_le[2];
    size_t idx = 0;
    uint8_t last_seq = 0, have_seq = 0;

    while (true) {
        uint8_t b;
        ssize_t n = ::read(fd, &b, 1);
        if (n <= 0) { usleep(1000); continue; }

        switch (st) {
        case WAIT_START:
            if (b == START) { st = READ_HDR; idx = 0; }
            break;
        case READ_HDR:
            hdr[idx++] = b;
            if (idx == sizeof(hdr)) {
                if (hdr[2] > sizeof(payload)) { st = WAIT_START; break; }
                idx = 0; st = READ_PAYLOAD;
            }
            break;
        case READ_PAYLOAD:
            payload[idx++] = b;
            if (idx == hdr[2]) { idx = 0; st = READ_CRC; }
            break;
        case READ_CRC:
            crc_le[idx++] = b;
            if (idx == 2) { st = READ_END; }
            break;
        case READ_END:
            if (b != END) { st = WAIT_START; break; }
            {
                // Check CRC
                uint16_t want = (uint16_t)crc_le[0] | ((uint16_t)crc_le[1] << 8);
                uint16_t crc = crc16_ccitt(hdr, sizeof(hdr));
                uint8_t tmp[3 + 256];
                memcpy(tmp, hdr, 3);
                memcpy(tmp + 3, payload, hdr[2]);
                crc = crc16_ccitt(tmp, 3 + hdr[2]);

                if (crc == want && hdr[0] == 0x01 && hdr[2] == 16) {
                    uint8_t seq = hdr[1];
                    if (have_seq) {
                        uint8_t lost = (uint8_t)((seq - last_seq) & 0xFF);
                        if (lost > 1) {
                            printf("[WARN] Lost %u frames\n", (unsigned)(lost - 1));
                        }
                    }
                    last_seq = seq; have_seq = 1;

                    // Parse payload (LE)
                    uint32_t ts_us = (uint32_t)payload[0] |
                                     ((uint32_t)payload[1] << 8) |
                                     ((uint32_t)payload[2] << 16) |
                                     ((uint32_t)payload[3] << 24);
                    auto rd_i32 = [](const uint8_t* p)->int32_t {
                        return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                                         ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
                    };
                    int32_t roll_md  = rd_i32(&payload[4]);
                    int32_t pitch_md = rd_i32(&payload[8]);
                    int32_t yaw_md   = rd_i32(&payload[12]);

                    float roll_deg  = roll_md  / 1000.0f;
                    float pitch_deg = pitch_md / 1000.0f;
                    float yaw_deg   = yaw_md   / 1000.0f;

                    printf("SEQ=%3u ts=%10u us  R=%.2f°  P=%.2f°  Y=%.2f°\n",
                           seq, ts_us, roll_deg, pitch_deg, yaw_deg);
                    fflush(stdout);
                } else {
                    // CRC did not match - ignore, looking for the next frame
                }
                st = WAIT_START;
            }
            break;
        }
    }
    ::close(fd);
    return 0;
}