#include "recorder.h"
#include <cstring>
#include <cstdio>
#include <fcntl.h>
#include <unistd.h>
#include <sys/uio.h>

Recorder::~Recorder()
{
    close();
}

bool Recorder::open(const std::string &path, uint32_t width, uint32_t height,
                    uint32_t fps)
{
    fd_ = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd_ < 0) {
        perror("[recorder] open");
        return false;
    }

    SrawFileHeader hdr;
    memcpy(hdr.magic, SRAW_MAGIC, 8);
    hdr.version  = SRAW_VERSION;
    hdr.width    = width;
    hdr.height   = height;
    hdr.fps      = fps;
    hdr.format   = SRAW_FMT_NV12;
    hdr.reserved = 0;

    if (::write(fd_, &hdr, sizeof(hdr)) != sizeof(hdr)) {
        perror("[recorder] write header");
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    bytes_written_ += sizeof(hdr);
    return true;
}

bool Recorder::write_frame(const FrameData &frame)
{
    if (fd_ < 0) return false;

    SrawFrameHeader fhdr;
    fhdr.marker        = FRAME_MARKER;
    fhdr.frame_id      = frame.frame_id;
    fhdr.timestamp_ns  = frame.timestamp_ns;
    fhdr.sys_ts_ns     = frame.sys_ts_ns;
    fhdr.left_size     = frame.left_size;
    fhdr.right_size    = frame.right_size;

    struct iovec iov[3];
    iov[0].iov_base = &fhdr;
    iov[0].iov_len  = sizeof(fhdr);
    iov[1].iov_base = (void *)frame.left_data;
    iov[1].iov_len  = frame.left_size;
    iov[2].iov_base = (void *)frame.right_data;
    iov[2].iov_len  = frame.right_size;

    ssize_t total = (ssize_t)(sizeof(fhdr) + frame.left_size + frame.right_size);
    ssize_t written = writev(fd_, iov, 3);
    if (written != total) {
        perror("[recorder] writev");
        return false;
    }
    bytes_written_ += (uint64_t)written;
    frame_count_++;
    return true;
}

void Recorder::close()
{
    if (fd_ >= 0) {
        fsync(fd_);
        ::close(fd_);
        fd_ = -1;
    }
}
