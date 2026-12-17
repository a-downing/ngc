// Compile only against the private input-wake experiment.
#include "machine/GeometryStreamProducer.h"

#include <chrono>
#include <semaphore>
#include <stdexcept>
#include <thread>

int main() {
    using namespace std::chrono_literals;
    std::mutex mutex;
    std::condition_variable cv;
    ngc::GeometryRefillSignal signal(mutex, cv);
    ngc::OwningSpscChannel<int, 2> queue;
    const auto publish = [&] {
        if (!queue.tryPush(1)) {
            throw std::runtime_error("unexpected queue pressure");
        }
        signal.published();
    };
    const auto consume = [&] {
        int value;
        if (!queue.tryPop(value) || value != 1 || !queue.empty()) {
            throw std::runtime_error("unexpected input count");
        }
    };
    for (unsigned epoch = 0; epoch < 8; ++epoch) {
        // Already published before registration.
        publish();
        {
            std::unique_lock lock(mutex);
            signal.arm();
            if (!cv.wait_for(lock, 3s, [&] { return !queue.empty(); })) {
                throw std::runtime_error("missed early publication");
            }
            signal.disarm();
        }
        consume();

        for (bool cancel : {false, true}) {
            std::binary_semaphore start{0};
            bool shutdown = false;
            bool escaped = false;
            std::jthread producer([&] {
                if (!start.try_acquire_for(3s)) {
                    escaped = true;
                    return;
                }
                // The waiter releases the mutex only at wait entry.
                {
                    std::scoped_lock lock(mutex);
                    shutdown = cancel;
                    cv.notify_all();
                }
                if (!cancel) {
                    publish();
                    signal.published();
                }
            });
            std::unique_lock lock(mutex);
            signal.arm();
            start.release();
            const auto deadline = std::chrono::steady_clock::now() + 3s;
            while (!shutdown && queue.empty()) {
                if (cv.wait_until(lock, deadline) == std::cv_status::timeout) {
                    throw std::runtime_error("missed wake or cancellation");
                }
            }
            signal.disarm();
            lock.unlock();
            producer.join();
            if (escaped || shutdown != cancel || queue.empty() != cancel) {
                throw std::runtime_error("stale wake");
            }
            if (!cancel) {
                consume();
            }
        }
    }
}
