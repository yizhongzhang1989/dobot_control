#pragma once
#include <fcntl.h>
#include <unistd.h>

#include <atomic>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <optional>
#include <thread>

#include "feedback.hpp"
#include "speeds.hpp"

namespace m1 {
struct Sample {
    Frame frame{};
    Clock clock{};
    double received = 0;
    bool advanced = false;
};

// One producer, one consumer. No interpreter calls, allocation or disk writes
// in the normal receive loop. Overflow is a fault, never a silent frame skip.
class Receiver {
    int fd_;
    const bool read_only_;
    std::array<Sample, 8> queue_{};
    unsigned head_ = 0, size_ = 0;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::exception_ptr failure_;
    Clock error_clock_{};
    std::optional<SpeedWindow> meter_;
    std::uint64_t repeated_ = 0;
    std::atomic_bool stopping_{false};
    std::thread worker_;

    void run() noexcept {
        Clock clock;
        try {
            Packet packet{}, last{};
            int identity = 0;
            while (!stopping_) {
                double received = receive(fd_, packet);
                Frame frame = decode(packet);
                if (identity && frame.type != identity) throw IdentityError("robot type changed");
                identity = frame.type;
                bool advanced = clock.accept(frame.stamp, received);
                if (!advanced && packet != last)
                    throw std::invalid_argument("feedback changed without advancing source time");
                if (advanced) last = packet;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (size_ == queue_.size())
                        throw std::invalid_argument("native feedback consumer overrun");
                    if (meter_) {
                        if (advanced)
                            meter_->observe(frame.stamp, frame.positions, frame.velocities,
                                            meter_->linear ? frame.linear_speed : frame.speed,
                                            meter_->linear ? frame.linear_acceleration : frame.acceleration);
                        else
                            ++repeated_;
                    }
                    queue_[(head_ + size_) % queue_.size()] = {frame, clock, received, advanced};
                    ++size_;
                }
                ready_.notify_one();
            }
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex_);
            error_clock_ = clock;
            failure_ = std::current_exception();
            ready_.notify_all();
        }
    }

   public:
    explicit Receiver(int socket, bool read_only)
        : fd_(fcntl(socket, F_DUPFD_CLOEXEC, 0)), read_only_(read_only) {
        if (fd_ < 0) throw std::system_error(errno, std::generic_category(), "duplicate socket");
        try {
            worker_ = std::thread(&Receiver::run, this);
        } catch (...) {
            ::close(fd_);
            throw;
        }
    }
    Receiver(const Receiver &) = delete;
    Receiver &operator=(const Receiver &) = delete;
    ~Receiver() {
        close();
    }

    void close() {
        if (stopping_.exchange(true)) return;
        shutdown(fd_, SHUT_RDWR);
        ready_.notify_all();
        if (worker_.joinable()) worker_.join();
        ::close(fd_);
    }

    Sample next() {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return size_ || failure_ || stopping_; });
        if (failure_) std::rethrow_exception(failure_);
        if (stopping_) throw std::runtime_error("feedback closed");
        auto result = queue_[head_];
        head_ = (head_ + 1) % queue_.size();
        --size_;
        return result;
    }

    bool healthy() {
        std::lock_guard<std::mutex> lock(mutex_);
        return !failure_ && !stopping_ && size_ < queue_.size();
    }

    Clock error_clock() {
        std::lock_guard<std::mutex> lock(mutex_);
        return error_clock_;
    }

    void start_meter(const SpeedWindow &window) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (read_only_ || meter_ || failure_ || stopping_)
            throw std::runtime_error("native feedback meter unavailable");
        meter_ = window;
        repeated_ = 0;
    }

    std::pair<std::optional<SpeedWindow>, std::uint64_t> finish_meter() {
        std::lock_guard<std::mutex> lock(mutex_);
        auto result = std::make_pair(meter_, repeated_);
        meter_.reset();
        return result;
    }
};
}  // namespace m1
