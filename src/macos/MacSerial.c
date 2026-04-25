// MacSerial.c — macOS serial port implementation for ardopcf PTT/CAT control
//
// Nearly identical to src/linux/LinSerial.c.  macOS uses the same POSIX
// termios + ioctl(TIOCMSET) interface as Linux; only the device path
// prefixes differ (/dev/tty.usbserial-* and /dev/tty.usbmodem*).

#ifdef __APPLE__

#define HANDLE int

#include <stdlib.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <errno.h>
#include <stdio.h>
#include <unistd.h>
#include <string.h>
#include <dirent.h>

#include "common/log.h"

void Debugprintf(const char * format, ...);
int WriteCOMBlock(HANDLE fd, char * Block, int BytesToWrite);

extern HANDLE hCATDevice;
extern char HostPort[80];

int ReadCOMBlock(HANDLE fd, char * Block, int MaxLength) {
    int len = (int)read(fd, Block, (size_t)MaxLength);
    return (len < 0) ? 0 : len;
}

static struct {
    int      user_speed;
    speed_t  termios_speed;
} speed_table[] = {
    {300,    B300},
    {600,    B600},
    {1200,   B1200},
    {2400,   B2400},
    {4800,   B4800},
    {9600,   B9600},
    {19200,  B19200},
    {38400,  B38400},
    {57600,  B57600},
    {115200, B115200},
    {-1,     B0}
};

HANDLE OpenCOMPort(void *Port, int speed, int SetDTR, int SetRTS, int Quiet, int Stopbits) {
    (void)SetDTR; (void)SetRTS; (void)Quiet; (void)Stopbits;

    int fd;
    u_long nb = 1;
    struct termios term;

    if ((fd = open((const char *)Port, O_RDWR | O_NDELAY)) == -1) {
        ZF_LOGE("COM Open failed: %s could not be opened", (const char *)Port);
        return 0;
    }

    // Locate speed in table
    int i;
    for (i = 0; speed_table[i].user_speed != -1; i++)
        if (speed_table[i].user_speed == speed) break;

    if (speed_table[i].user_speed == -1) {
        fprintf(stderr, "OpenCOMPort: invalid speed %d\n", speed);
        close(fd);
        return 0;
    }

    if (tcgetattr(fd, &term) == -1) { perror("tcgetattr"); close(fd); return 0; }
    cfmakeraw(&term);
    cfsetispeed(&term, speed_table[i].termios_speed);
    cfsetospeed(&term, speed_table[i].termios_speed);
    if (tcsetattr(fd, TCSANOW, &term) == -1) { perror("tcsetattr"); close(fd); return 0; }

    ioctl(fd, FIONBIO, &nb);

    ZF_LOGI("MacSerial opened %s fd=%d", (const char *)Port, fd);
    return fd;
}

int WriteCOMBlock(HANDLE fd, char *Block, int BytesToWrite) {
    int toSend = BytesToWrite, sent = 0, ret;
    while (toSend) {
        ret = (int)write(fd, &Block[sent], (size_t)toSend);
        if (ret >= toSend) return 1;
        if (ret == -1) {
            if (errno != 11 && errno != 35) return 0;  // EAGAIN / EWOULDBLOCK
            usleep(10000);
            ret = 0;
        }
        sent  += ret;
        toSend -= ret;
    }
    return 1;
}

void CloseCOMPort(HANDLE fd) {
    close(fd);
}

void COMSetDTR(HANDLE fd) {
    int status;
    ioctl(fd, TIOCMGET, &status);
    status |= TIOCM_DTR;
    ioctl(fd, TIOCMSET, &status);
}

void COMClearDTR(HANDLE fd) {
    int status;
    ioctl(fd, TIOCMGET, &status);
    status &= ~TIOCM_DTR;
    ioctl(fd, TIOCMSET, &status);
}

void COMSetRTS(HANDLE fd) {
    int status;
    if (ioctl(fd, TIOCMGET, &status) == -1) perror("ARDOP PTT TIOCMGET");
    status |= TIOCM_RTS;
    if (ioctl(fd, TIOCMSET, &status) == -1) perror("ARDOP PTT TIOCMSET");
}

void COMClearRTS(HANDLE fd) {
    int status;
    if (ioctl(fd, TIOCMGET, &status) == -1) perror("ARDOP PTT TIOCMGET");
    status &= ~TIOCM_RTS;
    if (ioctl(fd, TIOCMSET, &status) == -1) perror("ARDOP PTT TIOCMSET");
}

#endif  // __APPLE__
