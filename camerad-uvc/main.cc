// camerad-uvc: a standard USB camera (UVC, MJPEG) -> NV12 frame ring + camerad.sock JSON
// + preview.jpg. A drop-in alternative to camerad (same ring contract, same socket name),
// see docs/ARCHITECTURE.md ("Alternative camera sources").
//
// The camera is chosen by its USB identity (vendor:product, optionally the serial string),
// never by /dev/videoN (those numbers change on replug) and never by the USB port: two
// cameras on one hub are told apart by what they are, wherever they are plugged in.
//
// Single thread: V4L2 mmap streaming of MJPEG; per frame the timestamp is the driver's
// (CLOCK_MONOTONIC, start of the frame) when it is plausible, else the dequeue time;
// libjpeg(-turbo) raw decode (YCbCr planes, no colour conversion) straight into the ring
// slot (Y) and CbCr interleaved into the NV12 UV plane. 4:2:2 streams (what most UVC
// cameras send) have their chroma rows averaged in pairs; 4:2:0 is copied. Every Nth
// frame the camera's own JPEG becomes preview.jpg (no re-encode).
#include <algorithm>
#include <cerrno>
#include <cinttypes>
#include <climits>
#include <csetjmp>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <dirent.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <jpeglib.h>

#include "governor.h"
#include "jsonsock.h"
#include "ring.h"

using namespace roadsense;

namespace {

volatile sig_atomic_t g_run = 1;
void on_signal(int) { g_run = 0; }

int64_t clock_ns(clockid_t id) {
    timespec ts;
    clock_gettime(id, &ts);
    return int64_t(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}
double ms_since(int64_t t0) { return double(clock_ns(CLOCK_MONOTONIC) - t0) * 1e-6; }

std::string read_file(const std::string &path) {
    std::ifstream f(path);
    std::stringstream ss;
    if (f) ss << f.rdbuf();
    return ss.str();
}
std::string trimmed(std::string s) {
    while (!s.empty() && isspace(uint8_t(s.back()))) s.pop_back();
    size_t i = 0;
    while (i < s.size() && isspace(uint8_t(s[i]))) ++i;
    return s.substr(i);
}
std::string lower(std::string s) {
    for (char &c : s) c = char(tolower(uint8_t(c)));
    return s;
}

// ------------------------------------------------------------------ config ---

struct Config {
    std::string usb_id;  // "vvvv:pppp" (hex); empty = any UVC capture device (only sane with one camera)
    std::string serial;  // USB serial string; empty = any
    int width = 1280, height = 720, fps = 30;
    // NOT calibrated by default: set the measured values in /etc/roadsense/camera-uvc.json.
    float focal_px = 1000.0f, cx = -1, cy = -1;
    int preview_every = 3;    // camera JPEG copied to preview.jpg every Nth frame (0 = off)
    int power_line_hz = -1;   // 50 / 60 / 0 (off); -1 = leave the camera's setting
    int dynamic_fps = -1;     // 0 = keep the frame rate in the dark (shorter exposure, more gain); -1 = leave
};

bool json_number(const std::string &s, const char *key, double *out) {
    const std::string k = std::string("\"") + key + "\"";
    size_t p = s.find(k);
    if (p == std::string::npos || (p = s.find(':', p + k.size())) == std::string::npos) return false;
    char *end = nullptr;
    double v = strtod(s.c_str() + p + 1, &end);
    if (end == s.c_str() + p + 1) return false;
    *out = v;
    return true;
}
bool json_string(const std::string &s, const char *key, std::string *out) {
    const std::string k = std::string("\"") + key + "\"";
    size_t p = s.find(k);
    if (p == std::string::npos || (p = s.find(':', p + k.size())) == std::string::npos) return false;
    size_t a = s.find_first_not_of(" \t\r\n", p + 1);
    if (a == std::string::npos || s[a] != '"') return false;
    size_t b = s.find('"', a + 1);
    if (b == std::string::npos) return false;
    *out = s.substr(a + 1, b - a - 1);
    return true;
}

void load_config(Config &c, const std::string &file, bool verbose) {
    const char *d = getenv("ROADSENSE_CONFIG_DIR");
    const std::string path = std::string(d && *d ? d : "/etc/roadsense") + "/" + file;
    const std::string s = read_file(path);
    if (s.empty()) {
        fprintf(stderr, "camerad-uvc: no config at %s, defaults (focal_px %.0f is a guess: calibrate)\n", path.c_str(),
                c.focal_px);
        return;
    }
    double v;
    json_string(s, "usb_id", &c.usb_id);
    json_string(s, "serial", &c.serial);
    if (json_number(s, "width", &v)) c.width = int(v);
    if (json_number(s, "height", &v)) c.height = int(v);
    if (json_number(s, "fps", &v)) c.fps = std::max(1, int(v));
    if (json_number(s, "focal_px", &v)) c.focal_px = float(v);
    if (json_number(s, "cx", &v)) c.cx = float(v);
    if (json_number(s, "cy", &v)) c.cy = float(v);
    if (json_number(s, "preview_every", &v)) c.preview_every = int(v);
    if (json_number(s, "power_line_hz", &v)) c.power_line_hz = int(v);
    if (json_number(s, "dynamic_fps", &v)) c.dynamic_fps = int(v);
    if (verbose) fprintf(stderr, "camerad-uvc: config %s loaded\n", path.c_str());
}

std::string rundir() {
    const char *d = getenv("ROADSENSE_RUNDIR");
    return d && *d ? d : "/run/roadsense";
}

bool mkdir_p(const std::string &path) {
    std::string cur = path[0] == '/' ? "/" : "", part;
    std::stringstream ss(path);
    while (std::getline(ss, part, '/')) {
        if (part.empty()) continue;
        cur += part + "/";
        if (mkdir(cur.c_str(), 0755) != 0 && errno != EEXIST) return false;
    }
    return true;
}

// --------------------------------------------------------- device lookup ---

struct UsbIdent {
    std::string id, serial, product, port;  // "2ab8:a101", "20221029", "RGB Camera", "1-1.4.1"
};

// Walks up from a video4linux node to its USB device; false if it is not a USB camera.
bool usb_ident(const std::string &video_name, UsbIdent *out) {
    char real[PATH_MAX];
    if (!realpath(("/sys/class/video4linux/" + video_name + "/device").c_str(), real)) return false;
    for (std::string p = real; p.size() > 1; p = p.substr(0, p.rfind('/'))) {
        const std::string v = trimmed(read_file(p + "/idVendor")), d = trimmed(read_file(p + "/idProduct"));
        if (v.empty() || d.empty()) continue;
        out->id = lower(v + ":" + d);
        out->serial = trimmed(read_file(p + "/serial"));
        out->product = trimmed(read_file(p + "/product"));
        out->port = p.substr(p.rfind('/') + 1);
        return true;
    }
    return false;
}

// The capture node (video4linux index 0) of the first USB camera matching the identity, in
// name order; "" with *why when there is none.
std::string find_camera(const Config &cfg, UsbIdent *ident, std::string *why) {
    std::vector<std::string> names;
    if (DIR *d = opendir("/sys/class/video4linux")) {
        while (dirent *e = readdir(d))
            if (strncmp(e->d_name, "video", 5) == 0) names.push_back(e->d_name);
        closedir(d);
    }
    std::sort(names.begin(), names.end(), [](const std::string &a, const std::string &b) {
        return atoi(a.c_str() + 5) < atoi(b.c_str() + 5);
    });
    std::string seen;
    for (const std::string &n : names) {
        if (trimmed(read_file("/sys/class/video4linux/" + n + "/index")) != "0") continue;  // metadata node
        UsbIdent u;
        if (!usb_ident(n, &u)) continue;
        seen += (seen.empty() ? "" : ", ") + u.id + (u.serial.empty() ? "" : "/" + u.serial);
        if (!cfg.usb_id.empty() && lower(cfg.usb_id) != u.id) continue;
        if (!cfg.serial.empty() && cfg.serial != u.serial) continue;
        *ident = u;
        return "/dev/" + n;
    }
    *why = "no USB camera " + (cfg.usb_id.empty() ? std::string("at all") : cfg.usb_id) +
           (cfg.serial.empty() ? "" : " serial " + cfg.serial) + (seen.empty() ? "" : " (present: " + seen + ")");
    return "";
}

// ------------------------------------------------------------ V4L2 device ---

int xioctl(int fd, unsigned long req, void *arg) {
    int r;
    do r = ioctl(fd, req, arg);
    while (r < 0 && errno == EINTR);
    return r;
}

class Device {
public:
    ~Device() { close(); }
    bool is_open() const { return fd_ >= 0; }
    int fd() const { return fd_; }
    const std::string &describe() const { return desc_; }
    int io_errno() const { return io_errno_; }

    bool open(const std::string &path, const Config &cfg, std::string *err) {
        close();
        fd_ = ::open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0) return fail(err, "open " + path + ": " + strerror(errno));
        v4l2_capability cap{};
        if (xioctl(fd_, VIDIOC_QUERYCAP, &cap) != 0) return fail(err, "not a V4L2 device");
        const uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
        if (!(caps & V4L2_CAP_VIDEO_CAPTURE) || !(caps & V4L2_CAP_STREAMING))
            return fail(err, "no video capture with streaming");
        v4l2_format fmt{};
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = uint32_t(cfg.width);
        fmt.fmt.pix.height = uint32_t(cfg.height);
        fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
        fmt.fmt.pix.field = V4L2_FIELD_NONE;
        if (xioctl(fd_, VIDIOC_S_FMT, &fmt) != 0) return fail(err, std::string("S_FMT: ") + strerror(errno));
        if (fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG || int(fmt.fmt.pix.width) != cfg.width ||
            int(fmt.fmt.pix.height) != cfg.height) {
            char b[160];
            snprintf(b, sizeof(b), "camera has no MJPEG %dx%d (offers %ux%u %.4s)", cfg.width, cfg.height,
                     fmt.fmt.pix.width, fmt.fmt.pix.height, reinterpret_cast<const char *>(&fmt.fmt.pix.pixelformat));
            return fail(err, b);
        }
        v4l2_streamparm parm{};
        parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        parm.parm.capture.timeperframe.numerator = 1;
        parm.parm.capture.timeperframe.denominator = uint32_t(cfg.fps);
        xioctl(fd_, VIDIOC_S_PARM, &parm);  // the camera picks its nearest rate
        const v4l2_fract tpf = parm.parm.capture.timeperframe;
        set_ctrl(V4L2_CID_POWER_LINE_FREQUENCY, cfg.power_line_hz < 0 ? -1 : cfg.power_line_hz == 50 ? 1
                                                                          : cfg.power_line_hz == 60 ? 2 : 0);
        set_ctrl(V4L2_CID_EXPOSURE_AUTO_PRIORITY, cfg.dynamic_fps);

        v4l2_requestbuffers req{};
        req.count = 4;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd_, VIDIOC_REQBUFS, &req) != 0 || req.count < 2)
            return fail(err, std::string("REQBUFS: ") + strerror(errno));
        for (uint32_t i = 0; i < req.count; ++i) {
            v4l2_buffer b{};
            b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            b.memory = V4L2_MEMORY_MMAP;
            b.index = i;
            if (xioctl(fd_, VIDIOC_QUERYBUF, &b) != 0) return fail(err, "QUERYBUF");
            void *p = mmap(nullptr, b.length, PROT_READ, MAP_SHARED, fd_, b.m.offset);
            if (p == MAP_FAILED) return fail(err, "mmap of a capture buffer");
            bufs_.push_back({static_cast<uint8_t *>(p), b.length});
            if (xioctl(fd_, VIDIOC_QBUF, &b) != 0) return fail(err, "QBUF");
        }
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (xioctl(fd_, VIDIOC_STREAMON, &type) != 0) return fail(err, std::string("STREAMON: ") + strerror(errno));
        char d[160];
        snprintf(d, sizeof(d), "MJPEG %dx%d at %u/%u fps, %zu buffers", cfg.width, cfg.height, tpf.denominator,
                 tpf.numerator ? tpf.numerator : 1, bufs_.size());
        desc_ = d;
        return true;
    }

    void close() {
        if (fd_ >= 0) {
            int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            xioctl(fd_, VIDIOC_STREAMOFF, &type);
        }
        for (auto &b : bufs_) munmap(b.p, b.len);
        bufs_.clear();
        if (fd_ >= 0) ::close(fd_);
        fd_ = -1;
    }

    // Takes the next filled buffer. 1 = frame (release it with requeue), 0 = none ready, -1 = error (io_errno).
    int dequeue(v4l2_buffer *b, const uint8_t **data) {
        *b = v4l2_buffer{};
        b->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b->memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd_, VIDIOC_DQBUF, b) != 0) {
            if (errno == EAGAIN) return 0;
            io_errno_ = errno;
            return -1;
        }
        if (b->index >= bufs_.size()) return io_errno_ = EIO, -1;
        *data = bufs_[b->index].p;
        return 1;
    }
    bool requeue(v4l2_buffer *b) {
        if (xioctl(fd_, VIDIOC_QBUF, b) == 0) return true;
        io_errno_ = errno;
        return false;
    }

private:
    struct Buf { uint8_t *p; size_t len; };
    void set_ctrl(uint32_t id, int value) {
        if (value < 0) return;
        v4l2_control c{id, value};
        if (xioctl(fd_, VIDIOC_S_CTRL, &c) != 0)
            fprintf(stderr, "camerad-uvc: control 0x%x = %d refused: %s\n", id, value, strerror(errno));
    }
    bool fail(std::string *err, const std::string &m) {
        *err = m;
        close();
        return false;
    }
    int fd_ = -1, io_errno_ = 0;
    std::vector<Buf> bufs_;
    std::string desc_;
};

// ------------------------------------------------------------ JPEG decode ---

struct JpegErr {
    jpeg_error_mgr mgr;
    jmp_buf jb;
    char msg[JMSG_LENGTH_MAX];
    int warnings;
};
void jpeg_err_exit(j_common_ptr c) {
    JpegErr *e = reinterpret_cast<JpegErr *>(c->err);
    c->err->format_message(c, e->msg);
    longjmp(e->jb, 1);
}
void jpeg_err_emit(j_common_ptr c, int level) {
    if (level < 0) ++reinterpret_cast<JpegErr *>(c->err)->warnings;  // corrupt-data warnings
}

class Decoder {
public:
    Decoder(int w, int h) : w_(w), h_(h), cb_(size_t(16) * w / 2), cr_(size_t(16) * w / 2), spare_(size_t(w)) {
        cinfo_.err = jpeg_std_error(&err_.mgr);
        err_.mgr.error_exit = jpeg_err_exit;
        err_.mgr.emit_message = jpeg_err_emit;
        jpeg_create_decompress(&cinfo_);
    }
    ~Decoder() { jpeg_destroy_decompress(&cinfo_); }

    // Decodes a w x h YCbCr JPEG, 4:2:2 or 4:2:0, to NV12 (y: w x h, uv: w x h/2).
    // Returns false with *err on failure. *warnings = libjpeg corrupt-data warnings.
    bool decode(const uint8_t *data, size_t size, uint8_t *y, uint8_t *uv, std::string *err, int *warnings) {
        err_.warnings = 0;
        if (setjmp(err_.jb)) {
            jpeg_abort_decompress(&cinfo_);
            *err = err_.msg;
            return false;
        }
        jpeg_mem_src(&cinfo_, const_cast<unsigned char *>(data), (unsigned long)size);
        jpeg_read_header(&cinfo_, TRUE);
        const jpeg_component_info *c = cinfo_.comp_info;
        const bool shape = cinfo_.image_width == unsigned(w_) && cinfo_.image_height == unsigned(h_) &&
                           cinfo_.num_components == 3 && cinfo_.jpeg_color_space == JCS_YCbCr &&
                           c[0].h_samp_factor == 2 && (c[0].v_samp_factor == 1 || c[0].v_samp_factor == 2) &&
                           c[1].h_samp_factor == 1 && c[1].v_samp_factor == 1 && c[2].h_samp_factor == 1 &&
                           c[2].v_samp_factor == 1;
        if (!shape) {
            char b[128];
            snprintf(b, sizeof(b), "unsupported JPEG %ux%u, %d comps (need %dx%d YCbCr 4:2:2 or 4:2:0)",
                     cinfo_.image_width, cinfo_.image_height, cinfo_.num_components, w_, h_);
            jpeg_abort_decompress(&cinfo_);
            *err = b;
            return false;
        }
        const int vs = c[0].v_samp_factor;  // 1: 4:2:2 (chroma rows = luma rows), 2: 4:2:0
        const int yrows = 8 * vs;           // luma rows per raw read (one iMCU row); chroma rows: always 8
        cinfo_.raw_data_out = TRUE;
        cinfo_.out_color_space = JCS_YCbCr;
        cinfo_.do_fancy_upsampling = FALSE;
        cinfo_.dct_method = JDCT_ISLOW;
        jpeg_start_decompress(&cinfo_);
        JSAMPROW yr[16], cbr[8], crr[8];
        JSAMPARRAY planes[3] = {yr, cbr, crr};
        const int cw = w_ / 2, uv_rows = h_ / 2;
        for (int i = 0; i < 8; ++i) {
            cbr[i] = cb_.data() + size_t(i) * cw;
            crr[i] = cr_.data() + size_t(i) * cw;
        }
        while (cinfo_.output_scanline < unsigned(h_)) {
            const int r0 = int(cinfo_.output_scanline);  // multiple of yrows
            for (int i = 0; i < yrows; ++i)              // rows past the picture (height not a multiple) are dropped
                yr[i] = r0 + i < h_ ? y + size_t(r0 + i) * w_ : spare_.data();
            if (jpeg_read_raw_data(&cinfo_, planes, JDIMENSION(yrows)) != JDIMENSION(yrows)) {
                jpeg_abort_decompress(&cinfo_);
                *err = "short raw read";
                return false;
            }
            if (vs == 2) {  // 4:2:0: chroma rows r0/2 .. r0/2+7, interleaved
                for (int i = 0; i < 8 && r0 / 2 + i < uv_rows; ++i) {
                    uint8_t *d = uv + size_t(r0 / 2 + i) * w_;
                    const uint8_t *b = cbr[i], *r = crr[i];
                    for (int x = 0; x < cw; ++x) {
                        d[2 * x] = b[x];
                        d[2 * x + 1] = r[x];
                    }
                }
            } else {  // 4:2:2: chroma rows r0 .. r0+7 -> uv rows r0/2 .. r0/2+3, each the mean of two
                for (int i = 0; i < 4 && r0 / 2 + i < uv_rows; ++i) {
                    uint8_t *d = uv + size_t(r0 / 2 + i) * w_;
                    const uint8_t *b0 = cbr[2 * i], *b1 = cbr[2 * i + 1], *q0 = crr[2 * i], *q1 = crr[2 * i + 1];
                    for (int x = 0; x < cw; ++x) {
                        d[2 * x] = uint8_t((b0[x] + b1[x] + 1) >> 1);
                        d[2 * x + 1] = uint8_t((q0[x] + q1[x] + 1) >> 1);
                    }
                }
            }
        }
        jpeg_abort_decompress(&cinfo_);  // trailing bytes after EOI are not parsed
        *warnings = err_.warnings;
        return true;
    }

private:
    int w_, h_;
    jpeg_decompress_struct cinfo_{};
    JpegErr err_{};
    std::vector<uint8_t> cb_, cr_, spare_;
};

// Preview pacing: every Nth frame as configured, slowed or stopped by the load governor's `preview_hz` cap.
struct PreviewGate {
    roadsense::GovernorReader gov;
    int64_t last_ns = 0;
    bool pass(uint64_t seq, int every, int64_t now_ns) {
        if (every <= 0 || seq % uint64_t(every) != 0) return false;
        const double cap = gov.cap("preview_hz");
        if (cap == 0) return false;
        if (cap > 0 && last_ns && double(now_ns - last_ns) < 1e9 / cap) return false;
        last_ns = now_ns;
        return true;
    }
};

bool write_preview(const std::string &path, const uint8_t *jpg, size_t n) {
    const std::string tmp = path + ".tmp";
    int fd = open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return false;
    bool ok = write(fd, jpg, n) == ssize_t(n);
    close(fd);
    if (ok) ok = rename(tmp.c_str(), path.c_str()) == 0;
    if (!ok) unlink(tmp.c_str());
    return ok;
}

// ----------------------------------------------------------------- daemon ---

struct Options {
    std::string config = "camera-uvc.json";
    bool verbose = false, no_preview = false, list = false;
    uint64_t frames = 0;
};

void usage() {
    fprintf(stderr,
            "usage: camerad-uvc [--usb VVVV:PPPP] [--serial S] [--config FILE] [--verbose] [--frames N] [--no-preview]\n"
            "       camerad-uvc --list\n"
            "  --usb ID      the camera's USB vendor:product (overrides usb_id of the config file)\n"
            "  --serial S    and its USB serial string (two cameras of the same model)\n"
            "  --config FILE config file name inside the config dir (default camera-uvc.json)\n"
            "  --list        print the USB cameras present (identity, port, device node) and exit\n"
            "The camera is looked up by identity at every (re)connection, not by /dev/videoN or USB port;\n"
            "the daemon waits for it (1 s retries) and survives unplug/replug.\n"
            "env: ROADSENSE_RUNDIR (default /run/roadsense), ROADSENSE_CONFIG_DIR (default /etc/roadsense),\n"
            "     ROADSENSE_RING (default /dev/shm/roadsense-frames)\n");
}

void sleep_us(int us) {
    timespec ts{us / 1000000, long(us % 1000000) * 1000};
    nanosleep(&ts, nullptr);
}

int list_cameras() {
    std::vector<std::string> names;
    if (DIR *d = opendir("/sys/class/video4linux")) {
        while (dirent *e = readdir(d))
            if (strncmp(e->d_name, "video", 5) == 0) names.push_back(e->d_name);
        closedir(d);
    }
    std::sort(names.begin(), names.end());
    int n = 0;
    for (const std::string &name : names) {
        UsbIdent u;
        if (trimmed(read_file("/sys/class/video4linux/" + name + "/index")) != "0" || !usb_ident(name, &u)) continue;
        printf("%s  serial %-12s port %-10s /dev/%-8s %s\n", u.id.c_str(), u.serial.empty() ? "-" : u.serial.c_str(),
               u.port.c_str(), name.c_str(), u.product.c_str());
        ++n;
    }
    if (!n) fprintf(stderr, "camerad-uvc: no USB camera present\n");
    return n ? 0 : 1;
}

int run(const Options &opt, const Config &cfg) {
    Device dev;
    Decoder dec(cfg.width, cfg.height);
    RingWriter ring;
    JsonLineServer server;
    const std::string rd = rundir(), preview_path = rd + "/preview.jpg";
    PreviewGate preview_gate;
    bool ring_ready = false;
    const float cx = cfg.cx >= 0 ? cfg.cx : cfg.width / 2.0f, cy = cfg.cy >= 0 ? cfg.cy : cfg.height / 2.0f;
    const int64_t period_ns = 1000000000 / cfg.fps;

    uint64_t seq = 0, dropped = 0, bad = 0, decode_fail = 0, warnings_total = 0, reconnects = 0;
    uint32_t last_vseq = 0;
    bool have_vseq = false;
    int64_t last_frame_ns = 0, rt_off = 0, next_rt = 0, next_stat = 0;
    std::deque<int64_t> ts_hist;
    double fps = 0;
    int st_n = 0;
    double st_dec = 0, st_dec_max = 0;
    std::string last_err;
    UsbIdent ident;

    while (g_run) {
        if (!dev.is_open()) {
            std::string err;
            const std::string path = find_camera(cfg, &ident, &err);
            if (!path.empty() && dev.open(path, cfg, &err)) {
                fprintf(stderr, "camerad-uvc: %s = %s \"%s\" serial %s on port %s: %s\n", path.c_str(), ident.id.c_str(),
                        ident.product.c_str(), ident.serial.empty() ? "-" : ident.serial.c_str(), ident.port.c_str(),
                        dev.describe().c_str());
                have_vseq = false;
                last_err.clear();
                last_frame_ns = clock_ns(CLOCK_MONOTONIC);
                ++reconnects;
            }
            if (!dev.is_open()) {
                if (err != last_err) fprintf(stderr, "camerad-uvc: %s; retrying every 1 s\n", err.c_str());
                last_err = err;
                for (int i = 0; i < 100 && g_run; ++i) {
                    if (ring_ready) server.service();
                    sleep_us(10000);
                }
                continue;
            }
            if (!ring_ready) {  // ring and socket only once a camera is streaming
                if (!mkdir_p(rd)) {
                    fprintf(stderr, "camerad-uvc: cannot create %s: %s\n", rd.c_str(), strerror(errno));
                    return 1;
                }
                if (!ring.create(ring_path(), uint32_t(cfg.width), uint32_t(cfg.height), cfg.focal_px, cx, cy, &err) ||
                    !server.listen(rd + "/camerad.sock", &err)) {
                    fprintf(stderr, "camerad-uvc: %s\n", err.c_str());
                    return 1;
                }
                ring_ready = true;
            }
        }

        const int64_t now = clock_ns(CLOCK_MONOTONIC);
        if (now >= next_rt) {
            int64_t best = INT64_MAX;
            for (int i = 0; i < 5; ++i) {
                int64_t m0 = clock_ns(CLOCK_MONOTONIC), r = clock_ns(CLOCK_REALTIME), m1 = clock_ns(CLOCK_MONOTONIC);
                if (m1 - m0 < best) best = m1 - m0, rt_off = r - (m0 + (m1 - m0) / 2);
            }
            next_rt = now + 1000000000;
        }
        if (opt.verbose && now >= next_stat) {
            if (next_stat && st_n)
                fprintf(stderr,
                        "camerad-uvc: seq %" PRIu64 " fps %.1f decode+nv12 %.2f ms avg %.2f max, dropped %" PRIu64
                        " bad %" PRIu64 " decode_fail %" PRIu64 "\n",
                        seq, fps, st_dec / st_n, st_dec_max, dropped, bad, decode_fail);
            st_n = 0, st_dec = st_dec_max = 0;
            next_stat = now + 1000000000;
        }
        server.service();
        if (now - last_frame_ns > 3000000000) {  // streaming but silent: start over
            fprintf(stderr, "camerad-uvc: no frame for 3 s: reopening\n");
            dev.close();
            continue;
        }

        pollfd pfd{dev.fd(), POLLIN, 0};
        const int pr = poll(&pfd, 1, 20);
        if (pr < 0 && errno != EINTR) {
            dev.close();
            continue;
        }
        if (pr <= 0) continue;
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            fprintf(stderr, "camerad-uvc: camera gone: reopening\n");
            dev.close();
            continue;
        }
        // Take everything that is ready and keep only the newest frame: the ring wants the latest picture.
        v4l2_buffer b{}, nb{};
        const uint8_t *data = nullptr, *nd = nullptr;
        int got = dev.dequeue(&b, &data);
        while (got == 1) {
            const int more = dev.dequeue(&nb, &nd);
            if (more != 1) break;
            dev.requeue(&b);
            b = nb, data = nd;
        }
        if (got < 0) {
            fprintf(stderr, "camerad-uvc: dequeue failed (%s): reopening\n", strerror(dev.io_errno()));
            dev.close();
            continue;
        }
        if (got == 0) continue;

        const int64_t t_deq = clock_ns(CLOCK_MONOTONIC);
        int64_t t_frame = t_deq;
        if ((b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC) {
            const int64_t t = int64_t(b.timestamp.tv_sec) * 1000000000 + int64_t(b.timestamp.tv_usec) * 1000;
            if (t <= t_deq && t_deq - t < 4 * period_ns + 100000000) t_frame = t;  // else: not this clock, or stale
        }
        last_frame_ns = t_deq;
        if (have_vseq && b.sequence > last_vseq + 1) dropped += b.sequence - last_vseq - 1;
        last_vseq = b.sequence, have_vseq = true;

        if ((b.flags & V4L2_BUF_FLAG_ERROR) || b.bytesused < 1024 || data[0] != 0xFF || data[1] != 0xD8) {
            ++bad;  // a frame with a transfer error or cut short
        } else {
            const int64_t t1 = clock_ns(CLOCK_MONOTONIC);
            uint8_t *dst = ring.begin(seq + 1);
            std::string err;
            int warn = 0;
            if (dec.decode(data, b.bytesused, dst, dst + size_t(cfg.width) * cfg.height, &err, &warn)) {
                ++seq;
                SlotHeader *s = ring.slot_for(seq);
                s->ts_mono_ns = t_frame;
                s->ts_real_ns = t_frame + rt_off;
                s->exposure_us = 0;
                s->analogue_gain = s->colour_gain_r = s->colour_gain_b = 0;
                ring.commit(seq);
                const double dec_ms = ms_since(t1);
                warnings_total += uint64_t(warn);
                ts_hist.push_back(t_frame);
                while (ts_hist.size() > 2 && t_frame - ts_hist.front() > 1000000000) ts_hist.pop_front();
                if (ts_hist.size() >= 2)
                    fps = double(ts_hist.size() - 1) * 1e9 / double(ts_hist.back() - ts_hist.front());
                ++st_n, st_dec += dec_ms, st_dec_max = std::max(st_dec_max, dec_ms);
                char line[720];
                snprintf(line, sizeof(line),
                         "{\"type\":\"camera\",\"seq\":%" PRIu64 ",\"ts_mono_ns\":%" PRId64 ",\"ts_real_ns\":%" PRId64
                         ",\"exposure_us\":0,\"analogue_gain\":0,\"colour_gains\":[0,0],\"fps\":%.2f,\"dropped\":0,"
                         "\"sensor_drops\":%" PRIu64 ",\"conv_ms\":%.2f,\"source\":\"uvc\",\"usb_id\":\"%s\","
                         "\"usb_port\":\"%s\",\"video_seq\":%u,\"jpeg_bytes\":%u,\"rejected\":%" PRIu64
                         ",\"decode_fail\":%" PRIu64 ",\"jpeg_warnings\":%" PRIu64 ",\"reconnects\":%" PRIu64 "}",
                         seq, t_frame, t_frame + rt_off, fps, dropped, dec_ms, ident.id.c_str(), ident.port.c_str(),
                         b.sequence, b.bytesused, bad, decode_fail, warnings_total, reconnects - 1);
                server.publish(line);
                if (!opt.no_preview && preview_gate.pass(seq, cfg.preview_every, t_deq))
                    write_preview(preview_path, data, b.bytesused);
                if (opt.frames && seq >= opt.frames) g_run = 0;
            } else {
                ++decode_fail;
                if (opt.verbose)
                    fprintf(stderr, "camerad-uvc: frame %u: decode failed: %s\n", b.sequence, err.c_str());
            }
        }
        if (!dev.requeue(&b)) {
            fprintf(stderr, "camerad-uvc: requeue failed (%s): reopening\n", strerror(dev.io_errno()));
            dev.close();
        }
    }
    dev.close();
    if (ring_ready) {
        server.close();
        unlink((rd + "/camerad.sock").c_str());
    }
    fprintf(stderr, "camerad-uvc: stopped after %" PRIu64 " frames (dropped %" PRIu64 ", bad %" PRIu64
                    ", decode_fail %" PRIu64 ")\n",
            seq, dropped, bad, decode_fail);
    return 0;
}

}  // namespace

int main(int argc, char **argv) {
    Options opt;
    std::string usb, serial;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--usb" && i + 1 < argc) usb = argv[++i];
        else if (a == "--serial" && i + 1 < argc) serial = argv[++i];
        else if (a == "--config" && i + 1 < argc) opt.config = argv[++i];
        else if (a == "--list") opt.list = true;
        else if (a == "--verbose" || a == "-v") opt.verbose = true;
        else if (a == "--no-preview") opt.no_preview = true;
        else if (a == "--frames" && i + 1 < argc) opt.frames = strtoull(argv[++i], nullptr, 10);
        else {
            usage();
            return a == "--help" || a == "-h" ? 0 : 2;
        }
    }
    if (opt.list) return list_cameras();
    Config cfg;
    load_config(cfg, opt.config, opt.verbose);
    if (!usb.empty()) cfg.usb_id = usb;
    if (!serial.empty()) cfg.serial = serial;
    if (cfg.width <= 0 || cfg.height <= 0 || cfg.width % 16 || cfg.height % 2) {
        fprintf(stderr, "camerad-uvc: width must be a multiple of 16 and height even (%dx%d)\n", cfg.width, cfg.height);
        return 2;
    }
    struct sigaction sa{};
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
    signal(SIGPIPE, SIG_IGN);
    return run(opt, cfg);
}
