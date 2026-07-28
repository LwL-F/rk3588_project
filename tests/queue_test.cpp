#include "avpipe/blocking_queue.hpp"

#include <cassert>
#include <chrono>
#include <thread>
#include <vector>

int main() {
    avpipe::BlockingQueue<int> queue{2};
    std::vector<int> values;

    std::thread producer{[&queue] {
        assert(queue.push(1));
        assert(queue.push(2));
        assert(queue.push(3));
        queue.close();
        assert(!queue.push(4));
    }};

    std::thread consumer{[&queue, &values] {
        using namespace std::chrono_literals;
        std::this_thread::sleep_for(5ms);
        while (auto value = queue.pop()) {
            values.push_back(*value);
        }
    }};

    producer.join();
    consumer.join();

    assert((values == std::vector<int>{1, 2, 3}));
    assert(!queue.pop().has_value());
    return 0;
}

