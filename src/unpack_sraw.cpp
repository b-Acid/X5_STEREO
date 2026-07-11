/*
 * unpack_sraw  —  unpack a .sraw stereo recording into individual NV12 files.
 *
 * Usage:
 *   ./unpack_sraw <file.sraw> [--out-dir <dir>] [--start <frame>] [--count <n>]
 */
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

#include "recorder.h"  // SrawFileHeader, SrawFrameHeader, constants

static void usage(const char *prog)
{
    fprintf(stderr,
        "Usage: %s <file.sraw> [options]\n"
        "  --out-dir <dir>   Output directory (default: .)\n"
        "  --start <n>       Start at frame n (default: 0)\n"
        "  --count <n>       Extract n frames, 0=all (default: 0)\n"
        "  --info            Print file info and exit\n",
        prog);
}

static bool read_exactly(int fd, void *buf, size_t n)
{
    size_t done = 0;
    while (done < n) {
        ssize_t r = read(fd, (char *)buf + done, n - done);
        if (r <= 0) return false;
        done += (size_t)r;
    }
    return true;
}

static bool skip_bytes(int fd, size_t n)
{
    return lseek(fd, (off_t)n, SEEK_CUR) != (off_t)-1;
}

int main(int argc, char **argv)
{
    if (argc < 2) { usage(argv[0]); return 1; }

    const char *input_file = argv[1];
    std::string out_dir    = ".";
    uint32_t start_frame   = 0;
    uint32_t max_frames    = 0;
    bool info_only         = false;

    for (int i = 2; i < argc; ++i) {
        if (strcmp(argv[i], "--out-dir") == 0 && i+1 < argc)
            out_dir = argv[++i];
        else if (strcmp(argv[i], "--start") == 0 && i+1 < argc)
            start_frame = (uint32_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "--count") == 0 && i+1 < argc)
            max_frames = (uint32_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "--info") == 0)
            info_only = true;
        else { fprintf(stderr, "Unknown option: %s\n", argv[i]); usage(argv[0]); return 1; }
    }

    int fd = open(input_file, O_RDONLY);
    if (fd < 0) { perror("open"); return 1; }

    SrawFileHeader fhdr;
    if (!read_exactly(fd, &fhdr, sizeof(fhdr))) {
        fprintf(stderr, "Failed to read file header\n");
        return 1;
    }

    if (memcmp(fhdr.magic, SRAW_MAGIC, 8) != 0) {
        fprintf(stderr, "Invalid magic bytes — not a .sraw file\n");
        return 1;
    }
    if (fhdr.version != SRAW_VERSION) {
        fprintf(stderr, "Unsupported version %u\n", fhdr.version);
        return 1;
    }

    printf("File: %s\n", input_file);
    printf("  Version:  %u\n", fhdr.version);
    printf("  Size:     %ux%u\n", fhdr.width, fhdr.height);
    printf("  FPS:      %u\n", fhdr.fps);
    printf("  Format:   %s\n", fhdr.format == SRAW_FMT_NV12 ? "NV12" : "unknown");

    if (info_only) { close(fd); return 0; }

    mkdir(out_dir.c_str(), 0755);

    std::vector<uint8_t> buf;
    uint32_t frame_num  = 0;
    uint32_t extracted  = 0;

    for (;;) {
        SrawFrameHeader rhdr;
        if (!read_exactly(fd, &rhdr, sizeof(rhdr))) break;  // EOF

        if (rhdr.marker != FRAME_MARKER) {
            fprintf(stderr, "Bad frame marker at frame %u, aborting\n", frame_num);
            break;
        }

        if (frame_num < start_frame) {
            // Skip this frame's data
            if (!skip_bytes(fd, rhdr.left_size + rhdr.right_size)) break;
            frame_num++;
            continue;
        }

        // Read frame data
        size_t total = rhdr.left_size + rhdr.right_size;
        buf.resize(total);
        if (!read_exactly(fd, buf.data(), total)) {
            fprintf(stderr, "Truncated data at frame %u\n", frame_num);
            break;
        }

        // Write left
        {
            char name[256];
            snprintf(name, sizeof(name), "%s/left_%06u.nv12",
                     out_dir.c_str(), rhdr.frame_id);
            int wfd = open(name, O_WRONLY | O_CREAT | O_TRUNC, 0644);
            if (wfd >= 0) {
                write(wfd, buf.data(), rhdr.left_size);
                close(wfd);
            }
        }
        // Write right
        {
            char name[256];
            snprintf(name, sizeof(name), "%s/right_%06u.nv12",
                     out_dir.c_str(), rhdr.frame_id);
            int wfd = open(name, O_WRONLY | O_CREAT | O_TRUNC, 0644);
            if (wfd >= 0) {
                write(wfd, buf.data() + rhdr.left_size, rhdr.right_size);
                close(wfd);
            }
        }

        printf("Frame %6u: id=%u ts=%lu sys_ts=%lu left=%u right=%u bytes\n",
               frame_num, rhdr.frame_id, rhdr.timestamp_ns, rhdr.sys_ts_ns,
               rhdr.left_size, rhdr.right_size);

        frame_num++;
        extracted++;
        if (max_frames > 0 && extracted >= max_frames) break;
    }

    close(fd);
    printf("Extracted %u frames to %s/\n", extracted, out_dir.c_str());
    printf("To preview:  ffplay -f rawvideo -pixel_format nv12 -video_size %ux%u left_000000.nv12\n",
           fhdr.width, fhdr.height);
    return 0;
}
