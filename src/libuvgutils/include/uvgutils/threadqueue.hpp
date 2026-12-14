/*****************************************************************************
 * This file is part of uvgVPCCenc V-PCC encoder.
 *
 * Copyright (c) 2024-present, Tampere University, ITU/ISO/IEC, project contributors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice, this
 *   list of conditions and the following disclaimer in the documentation and/or
 *   other materials provided with the distribution.
 *
 * * Neither the name of Tampere University, ITU/ISO/IEC nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS LICENSE.
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
 * ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION HOWEVER CAUSED AND ON
 * ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * INCLUDING NEGLIGENCE OR OTHERWISE ARISING IN ANY WAY OUT OF THE USE OF THIS
 ****************************************************************************/

/// \file Custom thread pool implementation based on the Kvazaar own implementation.

#pragma once

#include <algorithm>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstddef>
#include <condition_variable>
#include <deque>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace uvgutils {

/// \brief Number of CPUs this process can use: on Linux, the CPUs of its affinity mask capped by the cgroup CPU quota
/// (containers report the host's CPU count through std::thread::hardware_concurrency); elsewhere hardware_concurrency.
/// At least 1.
size_t availableCpuCount();

/// \brief Calls body(i) for every i in [0, count) on up to nbThreads threads, the calling thread included. The indices
/// are handed out one at a time in increasing order, so the most expensive items should come first. The calls must
/// not depend on each other (each writes its own output); the first exception thrown by a call is rethrown here once
/// all threads have stopped.
template <typename Body>
void parallelFor(size_t count, size_t nbThreads, const Body& body) {
    nbThreads = std::max(size_t(1), std::min(nbThreads, count));
    if (nbThreads == 1) {
        for (size_t i = 0; i < count; ++i) body(i);
        return;
    }
    std::atomic<size_t> next{0};
    std::exception_ptr error;
    std::mutex errorMutex;
    const auto worker = [&]() {
        try {
            for (size_t i = next++; i < count; i = next++) body(i);
        } catch (...) {
            const std::lock_guard<std::mutex> lock(errorMutex);
            if (!error) error = std::current_exception();
            next = count;
        }
    };
    std::vector<std::thread> threads;
    threads.reserve(nbThreads - 1);
    for (size_t t = 1; t < nbThreads; ++t) threads.emplace_back(worker);
    worker();
    for (auto& thread : threads) thread.join();
    if (error) std::rethrow_exception(error);
}

enum threadqueue_job_state {
    /**
     * \brief Job has been submitted, but is not allowed to run yet.
     */
    THREADQUEUE_JOB_STATE_PAUSED,

    /**
     * \brief Job is waiting for dependencies.
     */
    THREADQUEUE_JOB_STATE_WAITING,

    /**
     * \brief Job is ready to run.
     */
    THREADQUEUE_JOB_STATE_READY,

    /**
     * \brief Job is running.
     */
    THREADQUEUE_JOB_STATE_RUNNING,

    /**
     * \brief Job is completed.
     */
    THREADQUEUE_JOB_STATE_DONE,
};

class ThreadQueue;

// Execution of one job, recorded when the job timeline is enabled. Times in microseconds since the timeline was enabled.
struct JobTiming {
    std::string name;
    std::size_t worker;
    double readyUs;  // the last dependency of the job completed
    double startUs;
    double endUs;
};

class Job : public std::enable_shared_from_this<Job> {
   public:
    using JobFunction = std::function<void()>;
    Job(std::string name, std::size_t priority, JobFunction func)
        : name_(name),
          func_(func),
          state_(threadqueue_job_state::THREADQUEUE_JOB_STATE_PAUSED),
          dependencies_(0),
          priority(priority),
          completed_(false) {}
    // Variadic template constructor
    template <typename Func, typename... Args>
    Job(std::string name, std::size_t priority, Func&& func, Args&&... args)
        : name_(name),
          func_(std::bind(std::forward<Func>(func), std::forward<Args>(args)...)),
          state_(threadqueue_job_state::THREADQUEUE_JOB_STATE_PAUSED),
          dependencies_(0),
          priority(priority),
          completed_(false) {}
    void execute() const;
    void addDependency(const std::shared_ptr<Job>& dependency);
    bool isReady() const;
    void wait();
    void complete();
    std::string getName() const { return name_; }
    threadqueue_job_state getState() const { return state_; }
    void setState(threadqueue_job_state state) { state_ = state; }

    mutable std::mutex mtx_;
    std::chrono::steady_clock::time_point readyTime_;  // set only when the job timeline is enabled
    std::vector<std::shared_ptr<Job>> reverseDependencies_;
    std::string name_;
    JobFunction func_;
    threadqueue_job_state state_;
    std::atomic<int> dependencies_;
    std::atomic<std::size_t> priority;

   private:
    std::condition_variable cv_;
    std::atomic<bool> completed_;
};

class ThreadQueue {
   public:
    ThreadQueue() : stop_(false) {};
    void initThreadQueue(int numThreads);
    ~ThreadQueue();

    void submitJob(const std::shared_ptr<Job>& job);
    void pushJob(const std::shared_ptr<Job>& job);
    void stop();
    static void waitForJob(const std::shared_ptr<Job>& job);

    // Rethrow, in the calling thread, the first exception thrown by a job.
    void rethrowJobException();

    // Record the ready, start and end times of every job executed from now on. Disabled, the timeline costs nothing: no clock is read.
    void enableJobTimeline();
    // Return the jobs recorded so far, and clear them.
    std::vector<JobTiming> takeJobTimeline();

   private:
    void workerThread(std::size_t worker);
    void executeJob(const std::shared_ptr<Job>& job);
    std::mutex mtx_;
    std::condition_variable jobAvailable_;
    std::condition_variable jobDone_;
    std::vector<std::thread> threads_;
    std::array<std::deque<std::shared_ptr<Job>>, 6> jobs_;
    std::atomic<bool> stop_;

    // Protected by mtx_.
    bool timelineEnabled_ = false;
    std::chrono::steady_clock::time_point timelineOrigin_;
    std::vector<JobTiming> timeline_;

    // An exception thrown by a job cannot propagate out of a worker thread (it would call std::terminate). The first one is stored, to be
    // rethrown in the application thread by the API, and the following jobs are completed without being executed, as their input may be
    // invalid. Their completion still wakes up the waiting threads and the dependent jobs.
    std::atomic<bool> failed_{false};
    std::mutex exceptionMtx_;
    std::exception_ptr firstException_;
};

std::string jobStateToStr(threadqueue_job_state s);

}  // namespace uvgutils