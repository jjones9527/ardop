// CoreAudioSound.c — macOS CoreAudio backend for ardopcf
//
// Replaces ALSASound.c (Linux) and Waveout.c (Windows) for macOS.
//
// Architecture
// ------------
// ardopcf's common code is polling-based: it calls PollReceivedSamples()
// every ~100 ms from its main loop and writes TX audio in 1200-sample
// (100 ms) bursts via SendtoCard().  CoreAudio is callback-based; its I/O
// thread runs asynchronously on a real-time thread.
//
// The bridge between the two models is a pair of lock-free power-of-2 ring
// buffers (one for RX, one for TX).  The CoreAudio input callback writes
// captured 16-bit mono samples into the RX ring buffer; SoundCardRead()
// drains from it.  PackSamplesAndSend() writes 16-bit mono samples into the
// TX ring buffer; the CoreAudio output callback drains from it.
//
// Sample format: 12000 Hz, signed 16-bit PCM, mono (same as ALSA backend).
// CoreAudio natively works in 32-bit float; we convert on the boundary.
//
// Compile: part of the macOS build only — see Makefile Darwin section.

#ifdef __APPLE__

#include <AudioToolbox/AudioToolbox.h>
#include <CoreAudio/CoreAudio.h>
#include <signal.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <stdbool.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <mach/mach_time.h>
#include <stdarg.h>
#include <pthread.h>

#define HANDLE int

#include "common/ardopcommon.h"
#include "common/wav.h"
#include "rockliff/rrs.h"

// ---------------------------------------------------------------------------
// Forward declarations (functions defined in other platform files)
// ---------------------------------------------------------------------------

void Debugprintf(const char * format, ...);
int WriteCOMBlock(HANDLE fd, char * Block, int BytesToWrite);
int ReadCOMBlock(HANDLE fd, char * Block, int MaxLength);

HANDLE OpenCOMPort(void * pPort, int speed, BOOL SetDTR, BOOL SetRTS, BOOL Quiet, int Stopbits);
VOID COMSetDTR(HANDLE fd);
VOID COMClearDTR(HANDLE fd);
VOID COMSetRTS(HANDLE fd);
VOID COMClearRTS(HANDLE fd);
VOID RadioPTT(int PTTState);
VOID SerialHostPoll();
VOID TCPHostPoll();
int CloseSoundCard();
int PackSamplesAndSend(short * input, int nSamples);
BOOL WriteCOMBlock(HANDLE fd, char * Block, int BytesToWrite);
VOID processargs(int argc, char * argv[]);
int wg_send_currentlevel(int cnum, unsigned char level);
int wg_send_pttled(int cnum, bool isOn);
int wg_send_pixels(int cnum, unsigned char *data, size_t datalen);
void WebguiPoll();
int add_noise(short *samples, unsigned int nSamples, short stddev);

short InputNoiseStdDev = 0;

extern BOOL blnDISCRepeating;
extern char * CM108Device;
extern int SampleNo;
extern unsigned int pttOnTime;

BOOL UseLeftRX  = TRUE;
BOOL UseRightRX = TRUE;
BOOL UseLeftTX  = TRUE;
BOOL UseRightTX = TRUE;

extern BOOL WriteRxWav;
extern BOOL WriteTxWav;
extern BOOL FixTiming;
extern char DecodeWav[5][256];
extern int WavNow;

extern struct sockaddr HamlibAddr;
extern int useHamLib;

// ---------------------------------------------------------------------------
// Ring buffer — lock-free, power-of-2 size, single producer / single consumer
// ---------------------------------------------------------------------------

#define RING_SIZE 65536   // must be power of 2; holds ~5.4 s at 12 kHz
#define RING_MASK (RING_SIZE - 1)

typedef struct {
    short     buf[RING_SIZE];
    volatile uint32_t head;   // written by producer
    volatile uint32_t tail;   // written by consumer
} RingBuffer;

static RingBuffer rxRing;  // CoreAudio input callback → SoundCardRead
static RingBuffer txRing;  // PackSamplesAndSend → CoreAudio output callback

static inline uint32_t ring_count(const RingBuffer *r) {
    return r->head - r->tail;
}

static inline uint32_t ring_space(const RingBuffer *r) {
    return RING_SIZE - ring_count(r);
}

// Write nSamples into ring; returns samples actually written.
static uint32_t ring_write(RingBuffer *r, const short *src, uint32_t n) {
    uint32_t space = ring_space(r);
    if (n > space) n = space;
    for (uint32_t i = 0; i < n; i++)
        r->buf[(r->head + i) & RING_MASK] = src[i];
    __sync_synchronize();
    r->head += n;
    return n;
}

// Read nSamples from ring into dst; returns samples actually read.
static uint32_t ring_read(RingBuffer *r, short *dst, uint32_t n) {
    uint32_t avail = ring_count(r);
    if (n > avail) n = avail;
    for (uint32_t i = 0; i < n; i++)
        dst[i] = r->buf[(r->tail + i) & RING_MASK];
    __sync_synchronize();
    r->tail += n;
    return n;
}

// ---------------------------------------------------------------------------
// Audio Queue state
// ---------------------------------------------------------------------------

#define AQ_NUM_BUFFERS    4
#define AQ_BUFFER_FRAMES  240   // must match ReceiveSize

static AudioQueueRef      aqInput  = NULL;
static AudioQueueRef      aqOutput = NULL;
static AudioQueueBufferRef aqInputBufs[AQ_NUM_BUFFERS];
static AudioQueueBufferRef aqOutputBufs[AQ_NUM_BUFFERS];

// Working sample rate.  CoreAudio may not support 12 kHz directly on all
// devices; we handle conversion via AudioQueue's built-in rate conversion.
static const double kARDOPSampleRate = 12000.0;

// Stereo flag per direction (some devices are stereo-only)
static int aqInputChannels  = 1;
static int aqOutputChannels = 1;

// Device UID strings chosen by the user (or default)
static char SavedCaptureDevice[256]  = "";
static char SavedPlaybackDevice[256] = "";
static int  SavedCaptureRate   = 12000;
static int  SavedPlaybackRate  = 12000;

// Two 1200-sample TX staging buffers, same layout as ALSA backend
short buffer[2][1200];
short inbuffer[2][1200];
static int Index   = 0;  // current TX buffer (0 or 1)
static int inIndex = 0;  // current RX buffer (0 or 1)

BOOL Loopback = FALSE;

char CaptureDevice[80]  = "ARDOP";
char PlaybackDevice[80] = "ARDOP";
char * CaptureDevices  = CaptureDevice;
char * PlaybackDevices = CaptureDevice;

static int m_playchannels = 1;
static int m_recchannels  = 1;

int Ticks    = 0;
int LastNow  = 0;

extern int Number;

// WAV file handles
struct WavFile *rxwf    = NULL;
struct WavFile *txwff   = NULL;
unsigned int rxwf_EndNow = 0;

// ---------------------------------------------------------------------------
// Monotonic millisecond clock
// ---------------------------------------------------------------------------

static mach_timebase_info_data_t s_timebase;
static uint64_t                  s_startTicks = 0;

unsigned int getTicks(void) {
    if (DecodeWav[0][0])
        return WavNow;

    if (s_startTicks == 0) {
        mach_timebase_info(&s_timebase);
        s_startTicks = mach_absolute_time();
    }
    uint64_t elapsed = mach_absolute_time() - s_startTicks;
    // Convert to milliseconds: elapsed * numer / denom / 1e6
    return (unsigned int)(elapsed * s_timebase.numer / s_timebase.denom / 1000000ULL);
}

void Sleep(int mS) {
    if (strcmp(PlaybackDevice, "NOSOUND") != 0)
        usleep((useconds_t)(mS * 1000));
}

void printtick(char * msg) {
    ZF_LOGI("%s %i", msg, Now - LastNow);
    LastNow = Now;
}

// ---------------------------------------------------------------------------
// Signal name helper
// ---------------------------------------------------------------------------

const char* PlatformSignalAbbreviation(int sig) {
    switch (sig) {
        case SIGABRT: return "SIGABRT";
        case SIGINT:  return "SIGINT";
        case SIGHUP:  return "SIGHUP";
        case SIGPIPE: return "SIGPIPE";
        case SIGTERM: return "SIGTERM";
        default:      return "UNKNOWN";
    }
}

// ---------------------------------------------------------------------------
// WAV recording helpers (identical logic to ALSASound.c)
// ---------------------------------------------------------------------------

void extendRxwf(void) {
    rxwf_EndNow = Now + 10000;  // 10 seconds
}

void StartRxWav(void) {
    if (rxwf != NULL) { extendRxwf(); return; }

    char pathname[1024];
    time_t T = time(NULL);
    struct tm *tm = gmtime(&T);

    if (ardop_log_get_directory()[0])
        snprintf(pathname, sizeof(pathname),
            "%s/ARDOP_rxaudio_%d_%04d%02d%02d_%02d%02d%02d.wav",
            ardop_log_get_directory(), port,
            tm->tm_year+1900, tm->tm_mon+1, tm->tm_mday,
            tm->tm_hour, tm->tm_min, tm->tm_sec);
    else
        snprintf(pathname, sizeof(pathname),
            "ARDOP_rxaudio_%d_%04d%02d%02d_%02d%02d%02d.wav",
            port,
            tm->tm_year+1900, tm->tm_mon+1, tm->tm_mday,
            tm->tm_hour, tm->tm_min, tm->tm_sec);

    rxwf = OpenWavW(pathname);
    extendRxwf();
}

void StartTxWav(void) {
    if (txwff != NULL) { ZF_LOGW("Tx WAV already open"); return; }

    char pathname[1024];
    time_t T = time(NULL);
    struct tm *tm = gmtime(&T);

    if (ardop_log_get_directory()[0])
        snprintf(pathname, sizeof(pathname),
            "%s/ARDOP_txfaudio_%d_%04d%02d%02d_%02d%02d%02d.wav",
            ardop_log_get_directory(), port,
            tm->tm_year+1900, tm->tm_mon+1, tm->tm_mday,
            tm->tm_hour, tm->tm_min, tm->tm_sec);
    else
        snprintf(pathname, sizeof(pathname),
            "ARDOP_txfaudio_%d_%04d%02d%02d_%02d%02d%02d.wav",
            port,
            tm->tm_year+1900, tm->tm_mon+1, tm->tm_mday,
            tm->tm_hour, tm->tm_min, tm->tm_sec);

    txwff = OpenWavW(pathname);
}

// ---------------------------------------------------------------------------
// Device enumeration
// ---------------------------------------------------------------------------

// Returns a human-readable name for a CoreAudio device.
static void get_device_name(AudioDeviceID devID, char *buf, size_t bufsz) {
    CFStringRef name = NULL;
    AudioObjectPropertyAddress addr = {
        kAudioDevicePropertyDeviceNameCFString,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    UInt32 sz = sizeof(name);
    if (AudioObjectGetPropertyData(devID, &addr, 0, NULL, &sz, &name) == noErr && name) {
        CFStringGetCString(name, buf, (CFIndex)bufsz, kCFStringEncodingUTF8);
        CFRelease(name);
    } else {
        snprintf(buf, bufsz, "Device %u", devID);
    }
}

// Enumerate all audio devices; print those supporting the requested scope.
static void enumerate_devices(AudioObjectPropertyScope scope, const char *label) {
    AudioObjectPropertyAddress addr = {
        kAudioHardwarePropertyDevices,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    UInt32 sz = 0;
    if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject, &addr, 0, NULL, &sz) != noErr)
        return;

    int n = (int)(sz / sizeof(AudioDeviceID));
    AudioDeviceID *devs = malloc(sz);
    if (!devs) return;
    AudioObjectGetPropertyData(kAudioObjectSystemObject, &addr, 0, NULL, &sz, devs);

    ZF_LOGI("%s audio devices:", label);
    for (int i = 0; i < n; i++) {
        AudioObjectPropertyAddress streamAddr = {
            kAudioDevicePropertyStreams,
            scope,
            kAudioObjectPropertyElementMain
        };
        UInt32 streamSz = 0;
        if (AudioObjectGetPropertyDataSize(devs[i], &streamAddr, 0, NULL, &streamSz) == noErr
            && streamSz > 0) {
            char name[256];
            get_device_name(devs[i], name, sizeof(name));
            ZF_LOGI("  [%u] %s", devs[i], name);
        }
    }
    free(devs);
}

void GetInputDeviceCollection(void) {
    enumerate_devices(kAudioDevicePropertyScopeInput, "Capture");
}

void GetOutputDeviceCollection(void) {
    enumerate_devices(kAudioDevicePropertyScopeOutput, "Playback");
}

// ---------------------------------------------------------------------------
// CoreAudio input callback
//
// Called by AudioQueue on a real-time thread.  Converts float32 → int16 and
// writes into the RX ring buffer.  Never blocks.
// ---------------------------------------------------------------------------

static void input_callback(
    void *                          userData,
    AudioQueueRef                   inAQ,
    AudioQueueBufferRef             inBuffer,
    const AudioTimeStamp *          inStartTime,
    UInt32                          inNumPackets,
    const AudioStreamPacketDescription *inPacketDesc)
{
    (void)userData; (void)inAQ; (void)inStartTime;
    (void)inNumPackets; (void)inPacketDesc;

    // Buffer contains float32 samples (CoreAudio native format)
    const float *src = (const float *)inBuffer->mAudioData;
    UInt32 nFrames   = inBuffer->mAudioDataByteSize / sizeof(float) / (UInt32)aqInputChannels;

    // Downmix to mono and convert to int16
    short tmp[4096];
    if (nFrames > 4096) nFrames = 4096;

    if (aqInputChannels == 1) {
        for (UInt32 i = 0; i < nFrames; i++) {
            float s = src[i];
            if (s >  1.0f) s =  1.0f;
            if (s < -1.0f) s = -1.0f;
            tmp[i] = (short)(s * 32767.0f);
        }
    } else {
        // Stereo: pick left or right per UseLeftRX/UseRightRX
        int ch = UseLeftRX ? 0 : 1;
        for (UInt32 i = 0; i < nFrames; i++) {
            float s = src[i * aqInputChannels + ch];
            if (s >  1.0f) s =  1.0f;
            if (s < -1.0f) s = -1.0f;
            tmp[i] = (short)(s * 32767.0f);
        }
    }

    ring_write(&rxRing, tmp, nFrames);

    // Re-enqueue the buffer so AudioQueue keeps delivering data
    AudioQueueEnqueueBuffer(inAQ, inBuffer, 0, NULL);
}

// ---------------------------------------------------------------------------
// CoreAudio output callback
//
// Called by AudioQueue when it needs more audio to play.  Drains the TX ring
// buffer, converting int16 → float32.  Pads with silence when underrun.
// ---------------------------------------------------------------------------

static void output_callback(
    void *          userData,
    AudioQueueRef   inAQ,
    AudioQueueBufferRef inBuffer)
{
    (void)userData; (void)inAQ;

    float *dst    = (float *)inBuffer->mAudioData;
    UInt32 nFrames = inBuffer->mAudioDataByteSize / sizeof(float) / (UInt32)aqOutputChannels;

    short tmp[4096];
    if (nFrames > 4096) nFrames = 4096;
    uint32_t got = ring_read(&txRing, tmp, (uint32_t)nFrames);

    if (aqOutputChannels == 1) {
        for (UInt32 i = 0; i < got; i++)
            dst[i] = tmp[i] / 32768.0f;
        for (UInt32 i = got; i < nFrames; i++)
            dst[i] = 0.0f;
    } else {
        // Mono TX audio broadcast to both channels
        for (UInt32 i = 0; i < got; i++) {
            float s = tmp[i] / 32768.0f;
            dst[i * aqOutputChannels + 0] = UseLeftTX  ? s : 0.0f;
            dst[i * aqOutputChannels + 1] = UseRightTX ? s : 0.0f;
        }
        for (UInt32 i = got; i < nFrames; i++) {
            dst[i * aqOutputChannels + 0] = 0.0f;
            dst[i * aqOutputChannels + 1] = 0.0f;
        }
    }

    AudioQueueEnqueueBuffer(inAQ, inBuffer, 0, NULL);
}

// ---------------------------------------------------------------------------
// Open / close sound card
// ---------------------------------------------------------------------------

static bool open_input_queue(const char *deviceName) {
    // Build ASBD: float32, native-endian, non-interleaved not needed for AQ
    AudioStreamBasicDescription fmt = {0};
    fmt.mSampleRate       = kARDOPSampleRate;
    fmt.mFormatID         = kAudioFormatLinearPCM;
    fmt.mFormatFlags      = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    fmt.mBitsPerChannel   = 32;
    fmt.mChannelsPerFrame = (UInt32)aqInputChannels;
    fmt.mBytesPerFrame    = (UInt32)(4 * aqInputChannels);
    fmt.mFramesPerPacket  = 1;
    fmt.mBytesPerPacket   = fmt.mBytesPerFrame;

    OSStatus err = AudioQueueNewInput(&fmt, input_callback, NULL, NULL,
                                      kCFRunLoopCommonModes, 0, &aqInput);
    if (err != noErr) {
        ZF_LOGE("AudioQueueNewInput failed: %d", (int)err);
        return false;
    }

    // Override default device if a name was specified
    if (deviceName && strlen(deviceName) > 0
        && strcmp(deviceName, "ARDOP") != 0
        && strcmp(deviceName, "default") != 0) {

        CFStringRef uid = CFStringCreateWithCString(NULL, deviceName,
                                                    kCFStringEncodingUTF8);
        AudioQueueSetProperty(aqInput,
            kAudioQueueProperty_CurrentDevice, &uid, sizeof(uid));
        CFRelease(uid);
    }

    // Allocate input buffers
    UInt32 bufBytes = (UInt32)(AQ_BUFFER_FRAMES * 4 * aqInputChannels);
    for (int i = 0; i < AQ_NUM_BUFFERS; i++) {
        err = AudioQueueAllocateBuffer(aqInput, bufBytes, &aqInputBufs[i]);
        if (err != noErr) {
            ZF_LOGE("AudioQueueAllocateBuffer (input %d) failed: %d", i, (int)err);
            return false;
        }
        // Pre-fill and enqueue
        aqInputBufs[i]->mAudioDataByteSize = bufBytes;
        AudioQueueEnqueueBuffer(aqInput, aqInputBufs[i], 0, NULL);
    }

    err = AudioQueueStart(aqInput, NULL);
    if (err != noErr) {
        ZF_LOGE("AudioQueueStart (input) failed: %d", (int)err);
        return false;
    }

    ZF_LOGI("CoreAudio input queue started at %.0f Hz, %d ch",
            kARDOPSampleRate, aqInputChannels);
    return true;
}

static bool open_output_queue(const char *deviceName) {
    AudioStreamBasicDescription fmt = {0};
    fmt.mSampleRate       = kARDOPSampleRate;
    fmt.mFormatID         = kAudioFormatLinearPCM;
    fmt.mFormatFlags      = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    fmt.mBitsPerChannel   = 32;
    fmt.mChannelsPerFrame = (UInt32)aqOutputChannels;
    fmt.mBytesPerFrame    = (UInt32)(4 * aqOutputChannels);
    fmt.mFramesPerPacket  = 1;
    fmt.mBytesPerPacket   = fmt.mBytesPerFrame;

    OSStatus err = AudioQueueNewOutput(&fmt, output_callback, NULL, NULL,
                                       kCFRunLoopCommonModes, 0, &aqOutput);
    if (err != noErr) {
        ZF_LOGE("AudioQueueNewOutput failed: %d", (int)err);
        return false;
    }

    if (deviceName && strlen(deviceName) > 0
        && strcmp(deviceName, "ARDOP") != 0
        && strcmp(deviceName, "default") != 0) {

        CFStringRef uid = CFStringCreateWithCString(NULL, deviceName,
                                                    kCFStringEncodingUTF8);
        AudioQueueSetProperty(aqOutput,
            kAudioQueueProperty_CurrentDevice, &uid, sizeof(uid));
        CFRelease(uid);
    }

    // Allocate output buffers and pre-fill with silence
    UInt32 bufBytes = (UInt32)(1200 * 4 * aqOutputChannels);  // 100 ms
    for (int i = 0; i < AQ_NUM_BUFFERS; i++) {
        err = AudioQueueAllocateBuffer(aqOutput, bufBytes, &aqOutputBufs[i]);
        if (err != noErr) {
            ZF_LOGE("AudioQueueAllocateBuffer (output %d) failed: %d", i, (int)err);
            return false;
        }
        aqOutputBufs[i]->mAudioDataByteSize = bufBytes;
        memset(aqOutputBufs[i]->mAudioData, 0, bufBytes);
        AudioQueueEnqueueBuffer(aqOutput, aqOutputBufs[i], 0, NULL);
    }

    err = AudioQueueStart(aqOutput, NULL);
    if (err != noErr) {
        ZF_LOGE("AudioQueueStart (output) failed: %d", (int)err);
        return false;
    }

    ZF_LOGI("CoreAudio output queue started at %.0f Hz, %d ch",
            kARDOPSampleRate, aqOutputChannels);
    return true;
}

int OpenSoundCard(char *cap, char *play, int capRate, int playRate, char *errMsg) {
    (void)capRate; (void)playRate;  // We always use kARDOPSampleRate

    // Reset ring buffers
    memset(&rxRing, 0, sizeof(rxRing));
    memset(&txRing, 0, sizeof(txRing));

    // Close any existing queues first
    CloseSoundCard();

    strncpy(SavedCaptureDevice,  cap,  sizeof(SavedCaptureDevice)  - 1);
    strncpy(SavedPlaybackDevice, play, sizeof(SavedPlaybackDevice) - 1);

    if (!open_input_queue(cap)) {
        if (errMsg) snprintf(errMsg, 256, "Failed to open capture device: %s", cap);
        return 0;
    }
    if (!open_output_queue(play)) {
        if (errMsg) snprintf(errMsg, 256, "Failed to open playback device: %s", play);
        return 0;
    }
    return 1;
}

int CloseSoundCard(void) {
    if (aqInput) {
        AudioQueueStop(aqInput, true);
        AudioQueueDispose(aqInput, true);
        aqInput = NULL;
    }
    if (aqOutput) {
        AudioQueueStop(aqOutput, true);
        AudioQueueDispose(aqOutput, true);
        aqOutput = NULL;
    }
    return 1;
}

int OpenSoundPlayback(char *dev, int rate, int channels, char *errMsg) {
    (void)rate;
    aqOutputChannels = (channels > 0) ? channels : 1;
    if (aqOutput) {
        AudioQueueStop(aqOutput, true);
        AudioQueueDispose(aqOutput, true);
        aqOutput = NULL;
    }
    strncpy(SavedPlaybackDevice, dev, sizeof(SavedPlaybackDevice) - 1);
    if (!open_output_queue(dev)) {
        if (errMsg) snprintf(errMsg, 256, "Failed to open playback: %s", dev);
        return 0;
    }
    return 1;
}

int OpenSoundCapture(char *dev, int rate, char *errMsg) {
    (void)rate;
    if (aqInput) {
        AudioQueueStop(aqInput, true);
        AudioQueueDispose(aqInput, true);
        aqInput = NULL;
    }
    strncpy(SavedCaptureDevice, dev, sizeof(SavedCaptureDevice) - 1);
    if (!open_input_queue(dev)) {
        if (errMsg) snprintf(errMsg, 256, "Failed to open capture: %s", dev);
        return 0;
    }
    return 1;
}

// ---------------------------------------------------------------------------
// ardopcf polling interface
// ---------------------------------------------------------------------------

// Non-blocking read of nSamples from the RX ring buffer.
// Returns nSamples on success, 0 if not enough samples are available.
int SoundCardRead(short *input, unsigned int nSamples) {
    if (aqInput == NULL) return 0;
    if (ring_count(&rxRing) < nSamples) return 0;
    ring_read(&rxRing, input, nSamples);
    return (int)nSamples;
}

// Write nSamples of TX audio into the TX ring buffer.
// PackSamplesAndSend handles mono/stereo expansion; the CoreAudio output
// callback drains the ring buffer on its own schedule.
int PackSamplesAndSend(short *input, int nSamples) {
    ring_write(&txRing, input, (uint32_t)nSamples);
    return nSamples;
}

// Called by the common code each TX burst: copies buffer[Index] to ring,
// advances Index, returns pointer to the next staging buffer.
short * SendtoCard(short *buf, int n) {
    if (Loopback)
        ProcessNewSamples(buf, 1200);

    if (aqOutput)
        PackSamplesAndSend(&buffer[Index][0], n);

    if (txwff != NULL)
        WriteWav(&buffer[Index][0], n, txwff);

    Index ^= 1;
    return &buffer[Index][0];
}

// Returns a pointer to the current TX staging buffer (called at TX start).
unsigned short * SoundInit(void) {
    Index = 0;
    return (unsigned short *)&buffer[0][0];
}

// Called every ~100 ms from the main loop.  Drains the RX ring in 240-sample
// chunks and feeds them to ProcessNewSamples().
void PollReceivedSamples(void) {
    if (strcmp(PlaybackDevice, "NOSOUND") == 0) return;

    static int min = 0, max = 0, lastlevelreport = 0, lastlevelGUI = 0;
    static UCHAR CurrentLevel = 0;

    if (SoundCardRead(&inbuffer[0][0], ReceiveSize)) {
        short *ptr = &inbuffer[0][0];

        if (add_noise(&inbuffer[0][0], ReceiveSize, InputNoiseStdDev) > 0) {
            max = 32767; min = -32768;
        } else {
            for (int i = 0; i < ReceiveSize; i++, ptr++) {
                if (*ptr < min) min = *ptr;
                else if (*ptr > max) max = *ptr;
            }
        }

        CurrentLevel = (UCHAR)(((max - min) * 75) / 32768);
        wg_send_currentlevel(0, CurrentLevel);

        if ((Now - lastlevelGUI) > 2000) {
            if (WaterfallActive == 0 && SpectrumActive == 0)
                SendtoGUI('L', &CurrentLevel, 1);
            lastlevelGUI = Now;

            if ((Now - lastlevelreport) > 10000) {
                lastlevelreport = Now;
                if (max >= 32000 || ardop_log_get_level_console() <= ZF_LOG_DEBUG) {
                    char cmd[64];
                    snprintf(cmd, sizeof(cmd), "INPUTPEAKS %d %d", min, max);
                    SendCommandToHostQuiet(cmd);
                    ZF_LOGD("Input peaks = %d, %d", min, max);
                }
            }
            min = max = 0;
        }

        if (rxwf != NULL) {
            if (rxwf_EndNow < Now) {
                CloseWav(rxwf);
                rxwf = NULL;
            } else {
                WriteWav(&inbuffer[0][0], ReceiveSize, rxwf);
            }
        }

        if (Capturing && !Loopback)
            ProcessNewSamples(&inbuffer[0][0], ReceiveSize);
    }
}

// Called at start of TX: pause capture, open playback.
void StopCapture(void) {
    Capturing = FALSE;
    if (strcmp(PlaybackDevice, "NOSOUND") == 0) return;
    // On macOS we keep both queues running; silence is sent by the output
    // callback when the TX ring is empty.
}

void StartCapture(void) {
    Capturing = TRUE;
    DiscardOldSamples();
    ClearAllMixedSamples();
    State = SearchingForLeader;
}

void StartCodec(char *strFault) {
    strFault[0] = 0;
    OpenSoundCard(CaptureDevice, PlaybackDevice, 12000, 12000, strFault);
}

void StopCodec(char *strFault) {
    strFault[0] = 0;
    CloseSoundCard();
}

void CloseSound(void) {
    CloseSoundCard();
}

// Called at end of TX burst: wait for the TX ring to drain then flip PTT.
void SoundFlush(void) {
    AddTrailer();

    if (Loopback)
        ProcessNewSamples(&buffer[Index][0], Number);

    SendtoCard(&buffer[Index][0], Number);

    // Wait for all queued TX audio to play out (ring drains to empty)
    int txlenMs = SampleNo / 12 + 20;  // 12000 sps + 20 ms tail

    ZF_LOGD("Tx Time %d Time till end = %d", txlenMs, (pttOnTime + txlenMs) - Now);

    if (strcmp(PlaybackDevice, "NOSOUND") != 0) {
        while (Now < (pttOnTime + txlenMs))
            usleep(2000);
    }

    SoundIsPlaying = FALSE;

    if (blnEnbARQRpt > 0 || blnDISCRepeating)
        dttNextPlay = Now + intFrameRepeatInterval + extraDelay;

    KeyPTT(FALSE);

    if (txwff != NULL) {
        CloseWav(txwff);
        txwff = NULL;
    }

    if (strcmp(PlaybackDevice, "NOSOUND") != 0)
        OpenSoundCapture(SavedCaptureDevice, SavedCaptureRate, NULL);

    StartCapture();

    if (WriteRxWav)
        StartRxWav();
}

// ---------------------------------------------------------------------------
// CM108 USB HID PTT stub
//
// CM108-based PTT (via Linux hidraw) is not supported on macOS.
// Use RTS/DTR serial PTT or Hamlib instead.
// ---------------------------------------------------------------------------

void CM108_set_ptt(int PTTState) {
    (void)PTTState;
    ZF_LOGW("CM108 PTT is not supported on macOS — use RTS/DTR or Hamlib PTT instead.");
}

// ---------------------------------------------------------------------------
// PTT
// ---------------------------------------------------------------------------

VOID RadioPTT(int PTTState) {
    if (PTTMode & PTTRTS) {
        if (PTTState) COMSetRTS(hPTTDevice);
        else          COMClearRTS(hPTTDevice);
    }
    if (PTTMode & PTTDTR) {
        if (PTTState) COMSetDTR(hPTTDevice);
        else          COMClearDTR(hPTTDevice);
    }
    if (PTTMode & PTTCI_V) {
        if (PTTState) WriteCOMBlock(hCATDevice, PTTOnCmd, PTTOnCmdLen);
        else          WriteCOMBlock(hCATDevice, PTTOffCmd, PTTOffCmdLen);
    }
    if (PTTMode & PTTCM108)
        CM108_set_ptt(PTTState);

    if (PTTMode & PTTHAMLIB) {
        char cmd[32];
        snprintf(cmd, sizeof(cmd), "T %d\n", PTTState);
        sendto(useHamLib, cmd, strlen(cmd), 0, &HamlibAddr, sizeof(HamlibAddr));
    }
}

// ---------------------------------------------------------------------------
// InitSound — called from platform_main before the main loop
// ---------------------------------------------------------------------------

int InitSound(BOOL Quiet) {
    (void)Quiet;
    if (strcmp(PlaybackDevice, "NOSOUND") == 0) return 1;
    GetInputDeviceCollection();
    GetOutputDeviceCollection();
    return OpenSoundCard(CaptureDevice, PlaybackDevice, 12000, 12000, NULL);
}

// ---------------------------------------------------------------------------
// GUI / display / LED stubs (WebGUI handled by common Webgui.c)
// ---------------------------------------------------------------------------

unsigned int PKTLEDTimer = 0;

static UCHAR Leds[8] = {0};

void SetLED(int LED, int State) {
    Leds[LED] = (UCHAR)State;
    SendtoGUI('D', Leds, 8);
}

void DrawTXMode(const char *Mode) {
    unsigned char Msg[64];
    strncpy((char *)Msg, Mode, sizeof(Msg) - 1);
    SendtoGUI('T', Msg, strlen(Mode) + 1);
}

void DrawTXFrame(const char *Frame) {
    unsigned char Msg[64];
    strncpy((char *)Msg, Frame, sizeof(Msg) - 1);
    SendtoGUI('T', Msg, strlen(Frame) + 1);
}

void DrawRXFrame(int State, const char *Frame) {
    unsigned char Msg[64];
    Msg[0] = (unsigned char)State;
    strncpy((char *)&Msg[1], Frame, sizeof(Msg) - 2);
    SendtoGUI('R', Msg, strlen(Frame) + 1);
}

static UCHAR Pixels[9108];
static UCHAR *pixelPointer = Pixels;

void mySetPixel(unsigned char x, unsigned char y, unsigned int Colour) {
    *(pixelPointer++) = x;
    *(pixelPointer++) = y;
    *(pixelPointer++) = (UCHAR)Colour;
}

void clearDisplay(void) {
    pixelPointer = Pixels;
}

void updateDisplay(void) {
    // no-op: WebGUI handles display
}

void DrawAxes(int Qual, char *Mode) {
    UCHAR Msg[80];
    SendtoGUI('C', Pixels, (int)(pixelPointer - Pixels));
    wg_send_pixels(0, Pixels, (size_t)(pixelPointer - Pixels));
    pixelPointer = Pixels;
    snprintf((char *)Msg, sizeof(Msg), "%s Quality: %d", Mode, Qual);
    SendtoGUI('Q', Msg, (int)strlen((char *)Msg) + 1);
}

void DrawDecode(char *Decode) {
    (void)Decode;
}

// ---------------------------------------------------------------------------
// Timing: txSleep — run background tasks while waiting for TX buffer space
// ---------------------------------------------------------------------------

void txSleep(int mS) {
    TCPHostPoll();
    WebguiPoll();
    if (strcmp(PlaybackDevice, "NOSOUND") != 0)
        Sleep(mS);
    if (PKTLEDTimer && Now > PKTLEDTimer) {
        PKTLEDTimer = 0;
        SetLED(PKTLED, 0);
    }
}

// ---------------------------------------------------------------------------
// KeyPTT — key/unkey the transmitter
// ---------------------------------------------------------------------------

BOOL KeyPTT(BOOL blnPTT) {
    extern int blnLastPTT;
    extern int dttStartRTMeasure;
    extern BOOL RadioControl;

    if (blnLastPTT && !blnPTT)
        dttStartRTMeasure = Now;

    if (!RadioControl) {
        if (blnPTT)
            SendCommandToHostQuiet("PTT TRUE");
        else
            SendCommandToHostQuiet("PTT FALSE");
    } else {
        RadioPTT(blnPTT);
    }

    blnLastPTT = blnPTT;
    wg_send_pttled(0, (bool)blnPTT);
    return TRUE;
}

// ---------------------------------------------------------------------------
// CurrentLevel — peak input level used by UpdateBusyDetector
// ---------------------------------------------------------------------------

UCHAR CurrentLevel = 0;

// ---------------------------------------------------------------------------
// PlatformSleep
// ---------------------------------------------------------------------------

void PlatformSleep(int mS) {
    TCPHostPoll();
    WebguiPoll();
    if (strcmp(PlaybackDevice, "NOSOUND") != 0)
        Sleep(mS);
    if (PKTLEDTimer && Now > PKTLEDTimer) {
        PKTLEDTimer = 0;
        SetLED(PKTLED, 0);
    }
}

// ---------------------------------------------------------------------------
// platform_main — mirrors ALSASound.c's platform_main with ALSA parts removed
// ---------------------------------------------------------------------------

int platform_main(int argc, char *argv[]) {
    struct sigaction act;
    int rslen_set[] = {2, 4, 8, 16, 32, 36, 50, 64};
    init_rs(rslen_set, 8);

    // Log full command line
    char cmdstr[3000] = "";
    for (int i = 0; i < argc; i++) {
        if ((int)(sizeof(cmdstr) - strlen(cmdstr))
            <= snprintf(cmdstr + strlen(cmdstr),
                        sizeof(cmdstr) - strlen(cmdstr),
                        "%s ", argv[i])) {
            printf("ERROR: cmdstr insufficient\n");
            break;
        }
    }

    processargs(argc, argv);
    setlinebuf(stdout);

    ZF_LOGI("%s Version %s (https://www.github.com/pflarue/ardop)",
            ProductName, ProductVersion);
    ZF_LOGI("Copyright (c) 2014-2024 Rick Muething, John Wiseman, Peter LaRue");
    ZF_LOGI("See https://github.com/pflarue/ardop/blob/master/LICENSE for licence details.");
    ZF_LOGD("Command line: %s", cmdstr);

    if (DecodeWav[0][0]) {
        decode_wav();
        return 0;
    }

    if (HostPort[0])
        port = atoi(HostPort);

    // CAT port
    if (CATPort[0]) {
        char *baud = strlop(CATPort, ':');
        if (baud) CATBAUD = atoi(baud);
        hCATDevice = OpenCOMPort(CATPort, CATBAUD, FALSE, FALSE, FALSE, 0);
    }

    // PTT port
    if (PTTPort[0]) {
        char *baud = strlop(PTTPort, ':');
        if (baud) PTTBAUD = atoi(baud);

        if (strcmp(CATPort, PTTPort) == 0) {
            hPTTDevice = hCATDevice;
        } else {
            hPTTDevice = OpenCOMPort(PTTPort, PTTBAUD, FALSE, FALSE, FALSE, 0);
            if (hPTTDevice) {
                PTTMode |= PTTRTS;
                RadioControl = TRUE;
                ZF_LOGI("Using %s for PTT", PTTPort);
            } else {
                ZF_LOGE("Failed to open PTT port %s", PTTPort);
            }
        }
    }

    // Set up signal handlers (same as ALSA backend)
    memset(&act, 0, sizeof(act));
    act.sa_handler = SIG_IGN;
    sigaction(SIGPIPE, &act, NULL);

    // Initialise the modem core
    ardopmain();

    return 0;
}

#endif  // __APPLE__
