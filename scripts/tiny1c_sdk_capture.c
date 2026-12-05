/* Tiny1-C raw capture helper; see external/tiny1c_sdk/SOURCE.md.
 * Only USB 0bda:5840 is opened. stdout contains 256*384*2-byte frames,
 * optionally prefixed by the 40-byte --framed transport header.
 * No flash writes, calibration, USB resets, CAN or robot control.
 */
#define _GNU_SOURCE
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <libusb.h>
/* Vendor header tests the legacy spelling rather than __linux__. */
#if defined(__linux__) && !defined(linux)
#define linux 1
#endif
#include "libiruvc.h"

#define FRAME_BYTES (256u * 384u * 2u)
static volatile sig_atomic_t stopping;
static pthread_mutex_t frame_lock = PTHREAD_MUTEX_INITIALIZER;
static unsigned char latest_frame[FRAME_BYTES];
static unsigned long sequence;
static uint64_t latest_monotonic_ns, latest_wall_ns;
static int debug_frames, debug_packets, debug_control;
static _Atomic unsigned long transport_frames;
static _Atomic unsigned long standard_controls, vendor_controls;
static uint8_t target_bus, target_address;
static int target_identity_confirmed;
static double monotonic_seconds(void);

static int is_selected_usb_handle(libusb_device_handle *handle) {
    if (!target_identity_confirmed || !handle) return 0;
    libusb_device *device = libusb_get_device(handle);
    struct libusb_device_descriptor descriptor;
    return libusb_get_bus_number(device) == target_bus &&
           libusb_get_device_address(device) == target_address &&
           !libusb_get_device_descriptor(device, &descriptor) &&
           descriptor.idVendor == 0x0bda && descriptor.idProduct == 0x5840;
}

int LIBUSB_CALL libusb_control_transfer(libusb_device_handle *handle,
        uint8_t request_type, uint8_t request, uint16_t value, uint16_t index,
        unsigned char *data, uint16_t length, unsigned int timeout) {
    typedef int (LIBUSB_CALL *control_function_t)(libusb_device_handle *,
        uint8_t, uint8_t, uint16_t, uint16_t, unsigned char *, uint16_t, unsigned int);
    void *symbol = dlsym(RTLD_NEXT, "libusb_control_transfer");
    control_function_t original;
    _Static_assert(sizeof(original) == sizeof(symbol), "libusb control pointer representation mismatch");
    if (!symbol) return LIBUSB_ERROR_OTHER;
    memcpy(&original, &symbol, sizeof(original));
    int traced = debug_control && is_selected_usb_handle(handle);
    int rc = original(handle, request_type, request, value, index, data, length, timeout);
    if (traced) {
        int vendor = (request_type & LIBUSB_REQUEST_TYPE_VENDOR) == LIBUSB_REQUEST_TYPE_VENDOR;
        unsigned long count = atomic_fetch_add(vendor ? &vendor_controls : &standard_controls, 1) + 1;
        /* Separate budgets keep enumeration/probe reads from hiding the first
         * vendor commands, which are the subject of this diagnostic. */
        if (count <= 30 || rc < 0) {
            fprintf(stderr, "USB_CONTROL group=%s n=%lu handle=%p bmRequestType=0x%02x request=0x%02x value=0x%04x index=0x%04x length=%u timeout=%u rc=%d data=",
                    vendor ? "vendor" : "standard_or_class", count, (void *)handle,
                    request_type, request, value, index, length, timeout, rc);
            size_t size = length < 32 ? length : 32;
            if ((request_type & LIBUSB_ENDPOINT_IN) && (rc < 0 || rc < (int)size)) size = rc > 0 ? (size_t)rc : 0;
            if (data) for (size_t i = 0; i < size; i++) fprintf(stderr, "%02x", data[i]);
            fputc('\n', stderr);
        }
    }
    return rc;
}

int LIBUSB_CALL libusb_claim_interface(libusb_device_handle *handle, int interface_number) {
    typedef int (LIBUSB_CALL *claim_function_t)(libusb_device_handle *, int);
    void *symbol = dlsym(RTLD_NEXT, "libusb_claim_interface");
    claim_function_t original;
    _Static_assert(sizeof(original) == sizeof(symbol), "libusb claim pointer representation mismatch");
    if (!symbol) return LIBUSB_ERROR_OTHER;
    memcpy(&original, &symbol, sizeof(original));
    int rc = original(handle, interface_number);
    if (debug_control && is_selected_usb_handle(handle))
        fprintf(stderr, "USB_INTERFACE action=claim handle=%p interface=%d rc=%d\n", (void *)handle, interface_number, rc);
    return rc;
}

/* Debug-only callback interposition observes the target's IN video transfers.
 * SDK user_data, buffer contents, endpoints and transfer parameters stay intact.
 * Records are bounded and never allocated in the libusb callback thread. */
struct packet_callback_record {
    struct libusb_transfer *transfer;
    libusb_transfer_cb_fn callback;
};
static struct packet_callback_record packet_callbacks[128];
static pthread_mutex_t packet_lock = PTHREAD_MUTEX_INITIALIZER;
struct packet_totals {
    unsigned long submissions, submit_errors, completions, packets, nonempty;
    unsigned long status[7], iso_status[7], header_errors, uvc_errors, eof, fid_changes;
    uint64_t bytes, payload_bytes;
};
static struct packet_totals packet_totals;
static int packet_last_fid = -1;

static void observe_payload(const unsigned char *data, size_t size,
                            unsigned char sample[16], size_t *sample_size) {
    if (!size) return;
    packet_totals.nonempty++;
    packet_totals.bytes += size;
    if (!*sample_size) {
        *sample_size = size < 16 ? size : 16;
        memcpy(sample, data, *sample_size);
    }
    if (size < 2 || data[0] < 2 || data[0] > size) {
        packet_totals.header_errors++;
        return;
    }
    unsigned char info = data[1];
    packet_totals.payload_bytes += size - data[0];
    if (info & 0x40) packet_totals.uvc_errors++;
    if (info & 0x02) packet_totals.eof++;
    int fid = info & 1;
    if (packet_last_fid >= 0 && packet_last_fid != fid) packet_totals.fid_changes++;
    packet_last_fid = fid;
}

static void LIBUSB_CALL trace_packet_completion(struct libusb_transfer *transfer) {
    libusb_transfer_cb_fn original = NULL;
    unsigned char sample[16] = {0};
    size_t sample_size = 0;
    pthread_mutex_lock(&packet_lock);
    for (size_t i = 0; i < sizeof(packet_callbacks)/sizeof(packet_callbacks[0]); i++) {
        if (packet_callbacks[i].transfer == transfer) { original = packet_callbacks[i].callback; break; }
    }
    packet_totals.completions++;
    if ((unsigned)transfer->status < 7) packet_totals.status[transfer->status]++;
    if (transfer->type == LIBUSB_TRANSFER_TYPE_ISOCHRONOUS) {
        size_t offset = 0;
        for (int i = 0; i < transfer->num_iso_packets; i++) {
            const struct libusb_iso_packet_descriptor *packet = &transfer->iso_packet_desc[i];
            packet_totals.packets++;
            if ((unsigned)packet->status < 7) packet_totals.iso_status[packet->status]++;
            size_t size = packet->actual_length;
            if (size > packet->length) size = packet->length;
            if (offset > (size_t)transfer->length || size > (size_t)transfer->length - offset) break;
            if (packet->status == LIBUSB_TRANSFER_COMPLETED && transfer->buffer)
                observe_payload(transfer->buffer + offset, size, sample, &sample_size);
            offset += packet->length;
        }
    } else if (transfer->actual_length > 0 && transfer->buffer) {
        size_t size = (size_t)transfer->actual_length;
        if (size > (size_t)transfer->length) size = (size_t)transfer->length;
        packet_totals.packets++;
        observe_payload(transfer->buffer, size, sample, &sample_size);
    }
    if (packet_totals.completions <= 5) {
        fprintf(stderr, "USB_PACKET n=%lu endpoint=0x%02x type=%u status=%d requested=%d actual=%d iso_packets=%d first_nonempty=",
                packet_totals.completions, transfer->endpoint, transfer->type,
                transfer->status, transfer->length, transfer->actual_length, transfer->num_iso_packets);
        for (size_t i = 0; i < sample_size; i++) fprintf(stderr, "%02x", sample[i]);
        fputc('\n', stderr);
    }
    pthread_mutex_unlock(&packet_lock);
    /* No access to transfer after this: SDK may resubmit or free it. */
    if (original) original(transfer);
    else fprintf(stderr, "USB_PACKET callback record missing\n");
}

int LIBUSB_CALL libusb_submit_transfer(struct libusb_transfer *transfer) {
    typedef int (LIBUSB_CALL *submit_function_t)(struct libusb_transfer *);
    void *symbol = dlsym(RTLD_NEXT, "libusb_submit_transfer");
    submit_function_t original;
    _Static_assert(sizeof(original) == sizeof(symbol), "libusb function pointer representation mismatch");
    if (!symbol) return LIBUSB_ERROR_OTHER;
    memcpy(&original, &symbol, sizeof(original));
    int traced = 0;
    if (debug_packets && target_identity_confirmed && transfer && transfer->callback &&
        (transfer->endpoint & LIBUSB_ENDPOINT_IN) &&
        (transfer->type == LIBUSB_TRANSFER_TYPE_ISOCHRONOUS || transfer->type == LIBUSB_TRANSFER_TYPE_BULK)) {
        libusb_device *device = libusb_get_device(transfer->dev_handle);
        struct libusb_device_descriptor descriptor;
        if (libusb_get_bus_number(device) == target_bus && libusb_get_device_address(device) == target_address &&
            !libusb_get_device_descriptor(device, &descriptor) &&
            descriptor.idVendor == 0x0bda && descriptor.idProduct == 0x5840) {
            pthread_mutex_lock(&packet_lock);
            size_t slot = sizeof(packet_callbacks)/sizeof(packet_callbacks[0]);
            for (size_t i = 0; i < sizeof(packet_callbacks)/sizeof(packet_callbacks[0]); i++) {
                if (packet_callbacks[i].transfer == transfer) { slot = i; break; }
                if (!packet_callbacks[i].transfer && slot == sizeof(packet_callbacks)/sizeof(packet_callbacks[0])) slot = i;
            }
            if (slot < sizeof(packet_callbacks)/sizeof(packet_callbacks[0])) {
                if (transfer->callback != trace_packet_completion) {
                    packet_callbacks[slot].transfer = transfer;
                    packet_callbacks[slot].callback = transfer->callback;
                    transfer->callback = trace_packet_completion;
                }
                packet_totals.submissions++;
                traced = 1;
            }
            pthread_mutex_unlock(&packet_lock);
        }
    }
    int rc = original(transfer);
    if (traced && rc < 0) {
        pthread_mutex_lock(&packet_lock);
        packet_totals.submit_errors++;
        pthread_mutex_unlock(&packet_lock);
        fprintf(stderr, "USB_SUBMIT_ERROR result=%d\n", rc);
    }
    return rc;
}

void LIBUSB_CALL libusb_free_transfer(struct libusb_transfer *transfer) {
    typedef void (LIBUSB_CALL *free_function_t)(struct libusb_transfer *);
    void *symbol = dlsym(RTLD_NEXT, "libusb_free_transfer");
    free_function_t original;
    _Static_assert(sizeof(original) == sizeof(symbol), "libusb function pointer representation mismatch");
    if (!symbol) { fprintf(stderr, "Unable to resolve libusb_free_transfer\n"); return; }
    memcpy(&original, &symbol, sizeof(original));
    if (debug_packets && transfer) {
        pthread_mutex_lock(&packet_lock);
        for (size_t i = 0; i < sizeof(packet_callbacks)/sizeof(packet_callbacks[0]); i++) {
            if (packet_callbacks[i].transfer == transfer) {
                if (transfer->callback == trace_packet_completion) transfer->callback = packet_callbacks[i].callback;
                packet_callbacks[i].transfer = NULL;
                packet_callbacks[i].callback = NULL;
                break;
            }
        }
        pthread_mutex_unlock(&packet_lock);
    }
    original(transfer);
}

static void report_packet_totals(const char *phase) {
    if (!debug_packets) return;
    pthread_mutex_lock(&packet_lock);
    struct packet_totals p = packet_totals;
    pthread_mutex_unlock(&packet_lock);
    fprintf(stderr, "USB_TOTAL phase=%s submitted=%lu submit_errors=%lu completions=%lu packets=%lu nonempty=%lu bytes=%llu payload_bytes=%llu header_errors=%lu uvc_err=%lu eof=%lu fid_changes=%lu status=",
            phase, p.submissions, p.submit_errors, p.completions, p.packets, p.nonempty,
            (unsigned long long)p.bytes, (unsigned long long)p.payload_bytes,
            p.header_errors, p.uvc_errors, p.eof, p.fid_changes);
    for (size_t i = 0; i < 7; i++) fprintf(stderr, "%s%lu", i ? "," : "", p.status[i]);
    fprintf(stderr, " iso_status=");
    for (size_t i = 0; i < 7; i++) fprintf(stderr, "%s%lu", i ? "," : "", p.iso_status[i]);
    fputc('\n', stderr);
}

/* Prefix of libuvc's frame ABI in this pinned SDK. Static verification:
 * data_bytes is +8, width/height are +16/+20. No private writes are made. */
struct frame_prefix {
    void *data;
    size_t data_bytes;
    uint32_t width, height;
};
typedef void (*transport_callback_t)(void *, void *);
typedef int (*start_streaming_t)(void *, void *, transport_callback_t, void *, uint8_t);
static transport_callback_t sdk_transport_callback;
static void *sdk_transport_context;

static void trace_transport_frame(void *frame, void *unused) {
    (void)unused;
    const struct frame_prefix *f = frame;
    unsigned long count = atomic_fetch_add(&transport_frames, 1) + 1;
    if (count <= 5 || count % 100 == 0)
        fprintf(stderr, "TRANSPORT_FRAME n=%lu bytes=%zu width=%u height=%u expected=%u\n",
                count, f->data_bytes, f->width, f->height, FRAME_BYTES);
    sdk_transport_callback(frame, sdk_transport_context);
}

/* Interpose only this process's vendor library PLT call, to distinguish USB
 * silence from the SDK rejecting received frames. Requires --export-dynamic. */
int uvc_start_streaming(void *handle, void *control, transport_callback_t callback,
                        void *context, uint8_t flags) {
    void *symbol = dlsym(RTLD_NEXT, "uvc_start_streaming");
    start_streaming_t original;
    /* POSIX dlsym and this Linux x86-64 SDK use the same representation for
     * function and data pointers. Copy the representation without an ISO C
     * object/function pointer cast; reject other ABIs at compile time. */
    _Static_assert(sizeof(original) == sizeof(symbol), "SDK requires equal-size function and object pointers");
    if (!symbol) { fprintf(stderr, "Unable to resolve SDK streaming entry\n"); return -1; }
    memcpy(&original, &symbol, sizeof(original));
    if (debug_frames) {
        sdk_transport_callback = callback;
        sdk_transport_context = context;
        fprintf(stderr, "TRANSPORT_TRACE enabled before SDK size filtering\n");
        return original(handle, control, trace_transport_frame, NULL, flags);
    }
    return original(handle, control, callback, context, flags);
}

struct usb_target {
    libusb_context *context;
    libusb_device *device;
    int interfaces[16];
    size_t interface_count;
};

static int remember_usb_target(struct usb_target *target) {
    libusb_device **devices = NULL;
    int rc = libusb_init(&target->context);
    if (rc < 0) return rc;
    ssize_t count = libusb_get_device_list(target->context, &devices);
    if (count < 0) return (int)count;
    int matches = 0;
    for (ssize_t i = 0; i < count; i++) {
        struct libusb_device_descriptor descriptor;
        if (!libusb_get_device_descriptor(devices[i], &descriptor) &&
            descriptor.idVendor == 0x0bda && descriptor.idProduct == 0x5840) {
            if (!matches) target->device = libusb_ref_device(devices[i]);
            matches++;
        }
    }
    libusb_free_device_list(devices, 1);
    if (matches != 1) {
        fprintf(stderr, "USB identity guard: found %d matching devices\n", matches);
        return -1;
    }
    struct libusb_config_descriptor *configuration = NULL;
    rc = libusb_get_active_config_descriptor(target->device, &configuration);
    if (rc < 0) return rc;
    for (int i = 0; i < configuration->bNumInterfaces; i++) {
        const struct libusb_interface *interface = &configuration->interface[i];
        if (interface->num_altsetting > 0 && interface->altsetting[0].bInterfaceClass == 0x0e) {
            if (target->interface_count >= 16) { libusb_free_config_descriptor(configuration); return -1; }
            target->interfaces[target->interface_count++] = interface->altsetting[0].bInterfaceNumber;
        }
    }
    libusb_free_config_descriptor(configuration);
    fprintf(stderr, "USB_TARGET bus=%u address=%u video_interfaces=%zu\n",
            libusb_get_bus_number(target->device), libusb_get_device_address(target->device), target->interface_count);
    target_bus = libusb_get_bus_number(target->device);
    target_address = libusb_get_device_address(target->device);
    target_identity_confirmed = 1;
    return target->interface_count ? 0 : -1;
}

static int restore_uvc_interfaces(struct usb_target *target) {
    libusb_device_handle *handle = NULL;
    int rc = libusb_open(target->device, &handle);
    if (rc < 0) {
        fprintf(stderr, "UVC_REATTACH target open=%d (device may be disconnected)\n", rc); return rc;
    }
    int pending = 0;
    for (int attempt = 0; attempt < 3; attempt++) {
        pending = 0;
        for (size_t i = 0; i < target->interface_count; i++) {
            int number = target->interfaces[i];
            if (libusb_kernel_driver_active(handle, number) == 1) continue;
            rc = libusb_attach_kernel_driver(handle, number);
            int active = libusb_kernel_driver_active(handle, number);
            fprintf(stderr, "UVC_REATTACH interface=%d result=%d active=%d\n", number, rc, active);
            if (active != 1) pending++;
        }
        if (!pending) break;
        struct timespec pause = {0, 100000000};
        nanosleep(&pause, NULL);
    }
    libusb_close(handle);
    if (!pending) fprintf(stderr, "UVC_REATTACH complete\n");
    return pending ? -1 : 0;
}

static double monotonic_seconds(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec / 1e9;
}

static void signal_stop(int signum) { (void)signum; stopping = 1; }

static uint64_t clock_nanoseconds(clockid_t clock_id) {
    struct timespec t;
    clock_gettime(clock_id, &t);
    return (uint64_t)t.tv_sec * UINT64_C(1000000000) + (uint64_t)t.tv_nsec;
}

static void store_le(unsigned char *p, uint64_t value, size_t bytes) {
    for (size_t i = 0; i < bytes; i++) p[i] = (unsigned char)(value >> (8 * i));
}

/* The pinned SDK checks frame->data_bytes == camera_param.frame_size before
 * invoking this callback (libiruvc.so cb, address 0x11da0). The callback runs
 * synchronously on its frame thread, so this copy cannot overlap SDK writes.
 * Its polling API lacks a copy lock; use the documented callback API instead.
 */
static void receive_frame(void *data, void *context) {
    (void)context;
    if (!data || stopping) return;
    pthread_mutex_lock(&frame_lock);
    latest_monotonic_ns = clock_nanoseconds(CLOCK_MONOTONIC);
    latest_wall_ns = clock_nanoseconds(CLOCK_REALTIME);
    memcpy(latest_frame, data, FRAME_BYTES);
    sequence++;
    pthread_mutex_unlock(&frame_lock);
}

static int write_bytes(int fd, const unsigned char *data, size_t length) {
    size_t done = 0;
    double deadline = monotonic_seconds() + 2.0;
    while (done < length && !stopping) {
        ssize_t n = write(fd, data + done, length - done);
        if (n > 0) { done += (size_t)n; continue; }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd p = { fd, POLLOUT, 0 };
            if (monotonic_seconds() >= deadline) return -1;
            if (poll(&p, 1, 50) < 0 && errno != EINTR) return -1;
            continue;
        }
        return -1;
    }
    return done == length ? 0 : -1;
}

static int report_device_info(void) {
    const int queries[] = {DEV_INFO_CHIP_ID, DEV_INFO_FW_COMPILE_DATE, DEV_INFO_DEV_QUALIFICATION,
                           DEV_INFO_PROJECT_INFO, DEV_INFO_FW_BUILD_VERSION_INFO, DEV_INFO_IR_INFO, DEV_INFO_GET_SN};
    const char *names[] = {"chip_id", "compile_date", "qualification", "project_info", "firmware", "ir_info", "serial_number"};
    const size_t lengths[] = {8, 8, 8, 4, 50, 26, 16};
    int nonblank_fields = 0, result = 0;
    for (size_t i = 0; i < sizeof(queries)/sizeof(queries[0]) && !stopping; i++) {
        uint8_t value[128] = {0};
        int rc = get_device_info(queries[i], value);
        fprintf(stderr, "DEVICE_INFO field=%s result=%d text=", names[i], rc);
        for (size_t j = 0; j < lengths[i] && value[j]; j++)
            fputc(value[j] >= 32 && value[j] < 127 ? value[j] : '.', stderr);
        fprintf(stderr, " hex=");
        for (size_t j = 0; j < lengths[i]; j++) fprintf(stderr, "%02x", value[j]);
        int nonzero = 0;
        for (size_t j = 0; j < lengths[i]; j++) if (value[j]) nonzero = 1;
        fprintf(stderr, " nonzero=%d", nonzero);
        if (rc == 0 && nonzero) nonblank_fields++;
        fputc('\n', stderr);
        if (rc < 0) result = 1;
    }
    if (!nonblank_fields) {
        fprintf(stderr, "DEVICE_INFO no nonblank fields; transport return codes do not establish sensor communication\n");
        result = 1;
    }
    return result;
}

int main(int argc, char **argv) {
    double duration = 0;
    int explicit_preview = 0, info_only = 0, info_during_stream = 0, framed = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--duration") && i + 1 < argc) {
            char *end = NULL;
            duration = strtod(argv[++i], &end);
            if (!end || *end || !isfinite(duration) || duration < 0) {
                fprintf(stderr, "Invalid --duration\n"); return 2;
            }
        } else if (!strcmp(argv[i], "--start-preview")) {
            explicit_preview = 1;
        } else if (!strcmp(argv[i], "--info")) {
            info_only = 1;
        } else if (!strcmp(argv[i], "--info-during-stream")) {
            info_during_stream = 1;
        } else if (!strcmp(argv[i], "--debug-frames")) {
            debug_frames = 1;
        } else if (!strcmp(argv[i], "--debug-packets")) {
            debug_packets = 1;
        } else if (!strcmp(argv[i], "--debug-control")) {
            debug_control = 1;
        } else if (!strcmp(argv[i], "--framed")) {
            framed = 1;
        } else if (!strcmp(argv[i], "--help")) {
            fprintf(stderr, "Usage: %s [--duration SECONDS (0=continuous)] [--start-preview] [--debug-frames] [--debug-packets] [--debug-control] [--framed] [--info | --info-during-stream]\n", argv[0]);
            return 0;
        } else {
            fprintf(stderr, "Unknown/incomplete option: %s\n", argv[i]); return 2;
        }
    }
    if ((info_only && info_during_stream) || ((info_only || info_during_stream) && explicit_preview)) {
        fprintf(stderr, "Information modes are mutually exclusive and cannot be combined with --start-preview\n"); return 2;
    }

    /* Preserve the binary channel before redirecting *all* SDK printf output. */
    int output_fd = dup(STDOUT_FILENO);
    if (output_fd < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) return 2;
    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);
    int flags = fcntl(output_fd, F_GETFL);
    if (flags < 0 || fcntl(output_fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        perror("output flags"); close(output_fd); return 2;
    }
    struct sigaction sa = {0};
    sa.sa_handler = signal_stop;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);

    char lock_path[4096], default_runtime[80];
    snprintf(default_runtime, sizeof(default_runtime), "/run/user/%lu", (unsigned long)getuid());
    const char *runtime = getenv("XDG_RUNTIME_DIR");
    if (!runtime || !*runtime) runtime = default_runtime;
    /* A manual launch and the boot service must share the same device lock. */
    struct stat runtime_stat;
    if (!stat("/run/svtrobo-telemetry", &runtime_stat) && S_ISDIR(runtime_stat.st_mode))
        runtime = "/run/svtrobo-telemetry";
    if (*runtime != '/' || snprintf(lock_path, sizeof(lock_path), "%s/tiny1c-sdk-capture.lock", runtime) >= (int)sizeof(lock_path)) {
        fprintf(stderr, "Invalid XDG_RUNTIME_DIR\n"); close(output_fd); return 2;
    }
    int lock_fd = open(lock_path, O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (lock_fd < 0 || flock(lock_fd, LOCK_EX | LOCK_NB) < 0) {
        fprintf(stderr, "Camera helper lock unavailable: %s\n", strerror(errno));
        if (lock_fd >= 0) close(lock_fd);
        close(output_fd); return 2;
    }

    int initialized = 0, opened = 0, streaming = 0, preview_started = 0;
    int result = 1, rc;
    struct usb_target target = {0};
    DevCfg_t devices[64] = {0};
    CameraStreamInfo_t streams[32] = {0};
    CameraParam_t params = {0};
    unsigned char *frame = malloc(FRAME_BYTES);
    if (!frame) goto cleanup;
    rc = remember_usb_target(&target);
    if (rc < 0) { fprintf(stderr, "remember_usb_target=%d\n", rc); goto cleanup; }
    iruvc_log_register(debug_frames ? IRUVC_LOG_DEBUG : IRUVC_LOG_ERROR);
    fprintf(stderr, "SDK %s\n", libiruvc_version());
    rc = uvc_camera_init();
    if (rc < 0) { fprintf(stderr, "uvc_camera_init=%d\n", rc); goto cleanup; }
    initialized = 1;
    rc = uvc_camera_list(devices);
    if (rc < 0) { fprintf(stderr, "uvc_camera_list=%d\n", rc); goto cleanup; }
    int count = 0, selected = -1;
    for (int i = 0; i < 64; i++) {
        if (devices[i].vid == 0x0bda && devices[i].pid == 0x5840) {
            selected = i; count++;
        }
    }
    if (count != 1) {
        fprintf(stderr, "Expected exactly one USB 0bda:5840, found %d\n", count); goto cleanup;
    }
    rc = uvc_camera_info_get(devices[selected], streams);
    if (rc < 0) { fprintf(stderr, "uvc_camera_info_get=%d\n", rc); goto cleanup; }
    int selected_stream = -1;
    for (int i = 0; i < 32; i++) {
        if (!streams[i].format || streams[i].width != 256 || streams[i].height != 384 ||
            strcmp(streams[i].format, FORMAT_YUY2)) continue;
        for (int j = 0; j < FPS_CNT_MAX; j++)
            if (streams[i].fps[j] == 25) selected_stream = i;
    }
    if (selected_stream < 0) {
        fprintf(stderr, "Required YUY2 256x384 @25fps not enumerated\n"); goto cleanup;
    }
    params.dev_cfg = devices[selected];
    params.format = streams[selected_stream].format;
    params.width = 256; params.height = 384; params.fps = 25;
    params.frame_size = FRAME_BYTES; params.timeout_ms_delay = 1000;
    rc = uvc_camera_open(devices[selected]);
    if (rc < 0) { fprintf(stderr, "uvc_camera_open=%d\n", rc); goto cleanup; }
    opened = 1;
    if (explicit_preview || info_only || info_during_stream) {
        rc = vdcmd_init();
        if (rc < 0) { fprintf(stderr, "vdcmd_init=%d\n", rc); goto cleanup; }
        vdcmd_set_polling_wait_time(1000);
    }
    if (info_only) {
        result = report_device_info();
        goto cleanup;
    }
    if (explicit_preview) {
        PreviewStartParam_t preview = {0, 0, 256, 192, 25, 0};
        rc = preview_start(&preview);
        fprintf(stderr, "Camera-side preview_start=%d\n", rc);
        if (rc < 0) goto cleanup;
        preview_started = 1;
    }
    UserCallback_t callback = {NULL, NULL};
    void (*receive_function)(void *, void *) = receive_frame;
    /* The pinned vendor header stores a callback in void*, while its library
     * calls it as void (*)(void*, void*). This is that SDK's Linux ABI. */
    _Static_assert(sizeof(callback.usr_func) == sizeof(receive_function), "SDK callback pointer representation mismatch");
    memcpy(&callback.usr_func, &receive_function, sizeof(callback.usr_func));
    rc = uvc_camera_stream_start(params, &callback);
    if (rc < 0) { fprintf(stderr, "uvc_camera_stream_start=%d\n", rc); goto cleanup; }
    streaming = 1;
    fprintf(stderr, "STREAM_STARTED vid=0bda pid=5840 format=YUY2 width=256 height=384 fps=25 bytes=%u\n", FRAME_BYTES);
    double started = monotonic_seconds(), last_frame = started;
    double last_packet_report = started;
    int stream_info_queried = 0;
    unsigned long sent_sequence = 0, frames_written = 0;
    result = 0;
    while (!stopping) {
        double now = monotonic_seconds();
        if (info_during_stream && !stream_info_queried && now - started >= 1.0) {
            stream_info_queried = 1;
            fprintf(stderr, "DEVICE_INFO phase=during_stream elapsed=%.3f\n", now - started);
            int info_result = report_device_info();
            fprintf(stderr, "DEVICE_INFO phase=during_stream completed result=%d\n", info_result);
            now = monotonic_seconds();
        }
        if (debug_packets && now - last_packet_report >= 1.0) {
            report_packet_totals("stream");
            last_packet_report = now;
        }
        if (duration > 0 && now - started >= duration) break;
        pthread_mutex_lock(&frame_lock);
        unsigned long current_sequence = sequence;
        uint64_t monotonic_ns = latest_monotonic_ns, wall_ns = latest_wall_ns;
        if (current_sequence != sent_sequence) memcpy(frame, latest_frame, FRAME_BYTES);
        pthread_mutex_unlock(&frame_lock);
        if (current_sequence != sent_sequence) {
            sent_sequence = current_sequence;
            last_frame = now;
            unsigned char header[40] = {0};
            memcpy(header, "T1CFRM01", 8);
            store_le(header + 8, FRAME_BYTES, 4);
            store_le(header + 12, 0, 4);
            store_le(header + 16, current_sequence, 8);
            store_le(header + 24, monotonic_ns, 8);
            store_le(header + 32, wall_ns, 8);
            if ((framed && write_bytes(output_fd, header, sizeof(header)) < 0) ||
                write_bytes(output_fd, frame, FRAME_BYTES) < 0) {
                if (!stopping) fprintf(stderr, "Binary output closed/stalled\n");
                result = stopping ? 0 : 1; break;
            }
            if (!frames_written++) fprintf(stderr, "FIRST_FRAME received; temperatures still require warmup validation\n");
        } else {
            /* Allow cold startup, but stop a lost live stream promptly. */
            double limit = frames_written ? 3.0 : 15.0;
            if (now - last_frame > limit) {
                fprintf(stderr, "FRAME_TIMEOUT after %.1f seconds without a full frame\n", now - last_frame);
                result = 1; break;
            }
            struct timespec pause = {0, 5000000};
            nanosleep(&pause, NULL);
        }
    }
    if (!frames_written && !stopping) result = 1;
    fprintf(stderr, "CAPTURE_END frames=%lu transport_frames=%lu elapsed=%.3f result=%d\n", frames_written, atomic_load(&transport_frames), monotonic_seconds()-started, result);
cleanup:
    stopping = 1;
    if (streaming) {
        rc = uvc_camera_stream_close(KEEP_CAM_SIDE_PREVIEW);
        fprintf(stderr, "uvc_camera_stream_close=%d\n", rc);
    }
    if (preview_started) fprintf(stderr, "preview_stop=%d\n", preview_stop(PREVIEW_PATH0));
    /* The pinned SDK uvc_release_if uses release_interface then
     * libusb_attach_kernel_driver on its claimed interfaces only. */
    if (opened) uvc_camera_close();
    if (initialized) uvc_camera_release();
    report_packet_totals("closed");
    /* SDK attaches while releasing individual interfaces. Retry only after all
     * SDK claims are gone, because UVC probe may need the whole interface group.
     * Keep the exact original libusb_device reference, never rescan/fallback. */
    if (initialized && target.device && restore_uvc_interfaces(&target) < 0)
        fprintf(stderr, "UVC_REATTACH incomplete; no USB reset attempted\n");
    if (target.device) libusb_unref_device(target.device);
    if (target.context) libusb_exit(target.context);
    free(frame);
    close(output_fd);
    close(lock_fd);
    return result;
}
