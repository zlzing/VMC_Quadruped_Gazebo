#pragma once
#include "tuning.hh"
#include <atomic>
#include <memory>
#include "feedback.hh"

class RosBridge {
    struct Impl;
    std::shared_ptr<Impl> impl;
public:
    const Tuning& target() const;
    void start(std::atomic<int>& mode);
    void sample(int sec, int nsec, const Feedback& state);
};
