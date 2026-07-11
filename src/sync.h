#pragma once
#include <stdint.h>
#include <mutex>
#include <condition_variable>
#include <deque>
#include <functional>
#include <hbn_api.h>

// Maximum timestamp difference (ns) for two frames to be considered "paired"
static constexpr uint64_t SYNC_THRESH_NS = 5'000'000ULL;  // 5 ms
// Maximum queue depth per side before old frames are dropped
static constexpr size_t SYNC_QUEUE_MAX = 16;

struct StereoFrame {
    hbn_vnode_image_t left;
    hbn_vnode_image_t right;
};

// SyncQueue receives frames from two independent camera threads and emits
// matched stereo pairs to a consumer callback.
class SyncQueue {
public:
    using Consumer = std::function<void(const StereoFrame &)>;

    explicit SyncQueue(Consumer consumer) : consumer_(std::move(consumer)) {}

    // Push a frame from the left camera.  Ownership stays with caller;
    // the frame is matched and the consumer is called before returning.
    void push_left(const hbn_vnode_image_t &img);
    // Push a frame from the right camera.
    void push_right(const hbn_vnode_image_t &img);

    // Returns frames that were consumed (matched) and need to be released.
    // Caller must drain this after each push to release VIN buffers.
    // The API returns immediately — no blocking.
    // left_out / right_out: output images to release (valid if return true)
    // Not needed if consumer handles it inline.

private:
    void try_match();  // Called under lock_

    std::mutex mtx_;
    std::deque<hbn_vnode_image_t> left_queue_;
    std::deque<hbn_vnode_image_t> right_queue_;
    Consumer consumer_;
};
