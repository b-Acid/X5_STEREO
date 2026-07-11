#include "sync.h"
#include <cstdio>
#include <algorithm>

static uint64_t ts_diff(uint64_t a, uint64_t b)
{
    return a > b ? a - b : b - a;
}

void SyncQueue::push_left(const hbn_vnode_image_t &img)
{
    std::lock_guard<std::mutex> lg(mtx_);
    while (left_queue_.size() >= SYNC_QUEUE_MAX) {
        fprintf(stderr, "[sync] left queue overflow, dropping frame %u\n",
                left_queue_.front().info.frame_id);
        left_queue_.pop_front();
    }
    left_queue_.push_back(img);
    try_match();
}

void SyncQueue::push_right(const hbn_vnode_image_t &img)
{
    std::lock_guard<std::mutex> lg(mtx_);
    while (right_queue_.size() >= SYNC_QUEUE_MAX) {
        fprintf(stderr, "[sync] right queue overflow, dropping frame %u\n",
                right_queue_.front().info.frame_id);
        right_queue_.pop_front();
    }
    right_queue_.push_back(img);
    try_match();
}

void SyncQueue::try_match()
{
    // Greedy matching: find the closest-timestamp pair within threshold.
    while (!left_queue_.empty() && !right_queue_.empty()) {
        // Find the best right match for left_queue_.front()
        uint64_t left_ts = left_queue_.front().info.timestamps;
        size_t best_idx  = 0;
        uint64_t best_diff = ts_diff(left_ts, right_queue_[0].info.timestamps);

        for (size_t i = 1; i < right_queue_.size(); ++i) {
            uint64_t d = ts_diff(left_ts, right_queue_[i].info.timestamps);
            if (d < best_diff) {
                best_diff = d;
                best_idx  = i;
            }
        }

        if (best_diff > SYNC_THRESH_NS) {
            // Discard the older frame and try again
            if (left_ts < right_queue_[0].info.timestamps) {
                fprintf(stderr, "[sync] drop left ts=%lu (diff=%lu ns)\n",
                        left_ts, best_diff);
                left_queue_.pop_front();
            } else {
                fprintf(stderr, "[sync] drop right ts=%lu (diff=%lu ns)\n",
                        right_queue_[0].info.timestamps, best_diff);
                right_queue_.pop_front();
            }
            continue;
        }

        // Matched pair
        StereoFrame sf;
        sf.left  = left_queue_.front();
        sf.right = right_queue_[best_idx];

        left_queue_.pop_front();
        right_queue_.erase(right_queue_.begin() + (ptrdiff_t)best_idx);

        // Call consumer — note: still holding the lock, so consumer must not
        // call push_left/push_right (which it won't, since they come from
        // separate camera threads and consumer runs inline here).
        consumer_(sf);
    }
}
