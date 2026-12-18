#pragma once
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

// Compilation stays on workers. The caller owns completed-result adoption,
// filesystem writes and message handling; no callback runs under our lock.
namespace painter_compile_wait {
template<class Work,class Complete,class Poll>
unsigned run(size_t tasks,unsigned available,Work work,Complete complete,Poll poll) {
    if(!tasks)return 0;
    const unsigned count=(std::min)(static_cast<unsigned>(tasks),(std::max)(1u,available));
    std::atomic<size_t> next{0},finished{0};
    std::atomic<unsigned> live{0};
    std::atomic<bool> cancel{false};
    std::mutex lock;
    std::condition_variable changed;
    std::vector<size_t> ready,drained;
    ready.reserve(tasks);drained.reserve(tasks);
    auto worker=[&] {
        while(!cancel.load(std::memory_order_acquire)) {
            const size_t task=next.fetch_add(1,std::memory_order_relaxed);
            if(task>=tasks)break;
            // Cancellation never interrupts an in-flight compiler call.
            work(task);
            {
                std::lock_guard<std::mutex> guard(lock);
                ready.push_back(task);
                finished.fetch_add(1,std::memory_order_release);
            }
            changed.notify_one();
        }
        live.fetch_sub(1,std::memory_order_release);
        changed.notify_one();
    };
    std::vector<std::thread> workers;
    workers.reserve(count);
    for(unsigned i=0;i<count;++i) {
        live.fetch_add(1,std::memory_order_relaxed);
        try {workers.emplace_back(worker);}
        catch(const std::system_error&) {live.fetch_sub(1,std::memory_order_relaxed);break;}
    }
    // Resource exhaustion is reported by leaving unfinished work pending.
    // Never put a potentially minutes-long compile back on the window owner.
    try {
        for(;;) {
            {
                std::unique_lock<std::mutex> guard(lock);
                changed.wait_for(guard,std::chrono::milliseconds(50),[&]{
                    return !ready.empty()||live.load(std::memory_order_acquire)==0;
                });
                drained.clear();drained.swap(ready);
            }
            for(size_t task:drained)complete(task);
            if(!poll(static_cast<unsigned>(finished.load(std::memory_order_acquire)),static_cast<unsigned>(tasks)))
                cancel.store(true,std::memory_order_release);
            if(live.load(std::memory_order_acquire)==0) {
                std::lock_guard<std::mutex> guard(lock);
                if(ready.empty())break;
            }
        }
    }catch(...) {
        cancel.store(true,std::memory_order_release);
        for(auto& thread:workers)if(thread.joinable())thread.join();
        throw;
    }
    for(auto& thread:workers)thread.join();
    return static_cast<unsigned>(workers.size());
}
}
