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

#include "uvgutils/threadqueue.hpp"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "uvgutils/log.hpp"

#if defined(__linux__)
#include <sched.h>
#endif

namespace uvgutils {

#if defined(__linux__)
namespace {

// CPU limit of a cgroup v2 directory ("<quota> <period>" in cpu.max, "max" when unlimited), 0 when none.
size_t cgroupV2CpuLimit(const std::string& dir) {
    std::ifstream file(dir + "/cpu.max");
    std::string quota;
    double period = 0.0;
    if (!(file >> quota >> period) || quota == "max" || period <= 0.0) return 0;
    return static_cast<size_t>(std::ceil(std::stod(quota) / period));
}

// Smallest CPU limit set by the cgroups of this process (cgroup v2 hierarchy from /proc/self/cgroup, or the cgroup v1
// cpu controller), 0 when there is none.
size_t cgroupCpuLimit() {
    size_t limit = 0;
    const auto keep = [&limit](size_t l) {
        if (l > 0 && (limit == 0 || l < limit)) limit = l;
    };
    std::ifstream cgroupFile("/proc/self/cgroup");
    std::string line;
    while (std::getline(cgroupFile, line)) {
        if (line.rfind("0::", 0) != 0) continue;
        std::string path = line.substr(3);
        while (true) {  // the parents of the process cgroup can also limit it
            keep(cgroupV2CpuLimit("/sys/fs/cgroup" + (path == "/" ? std::string() : path)));
            if (path.empty() || path == "/") break;
            path = path.substr(0, path.find_last_of('/'));
        }
    }
    for (const std::string dir : {"/sys/fs/cgroup/cpu", "/sys/fs/cgroup/cpu,cpuacct"}) {
        std::ifstream quotaFile(dir + "/cpu.cfs_quota_us");
        std::ifstream periodFile(dir + "/cpu.cfs_period_us");
        double quota = 0.0;
        double period = 0.0;
        if (quotaFile >> quota && periodFile >> period && quota > 0.0 && period > 0.0) {
            keep(static_cast<size_t>(std::ceil(quota / period)));
        }
    }
    return limit;
}

}  // namespace
#endif

size_t availableCpuCount() {
    size_t count = std::thread::hardware_concurrency();
#if defined(__linux__)
    cpu_set_t set;
    CPU_ZERO(&set);
    if (sched_getaffinity(0, sizeof(set), &set) == 0) count = static_cast<size_t>(CPU_COUNT(&set));
    const size_t limit = cgroupCpuLimit();
    if (limit > 0) count = std::min(count, limit);
#endif
    return std::max(size_t(1), count);
}

std::string jobStateToStr(threadqueue_job_state s) {
    switch (s) {
        case threadqueue_job_state::THREADQUEUE_JOB_STATE_PAUSED:  return "threadqueue_job_state::THREADQUEUE_JOB_STATE_PAUSED";
        case threadqueue_job_state::THREADQUEUE_JOB_STATE_WAITING: return "threadqueue_job_state::THREADQUEUE_JOB_STATE_WAITING";
        case threadqueue_job_state::THREADQUEUE_JOB_STATE_READY:   return "threadqueue_job_state::THREADQUEUE_JOB_STATE_READY";
        case threadqueue_job_state::THREADQUEUE_JOB_STATE_RUNNING: return "threadqueue_job_state::THREADQUEUE_JOB_STATE_RUNNING";
        case threadqueue_job_state::THREADQUEUE_JOB_STATE_DONE:    return "threadqueue_job_state::THREADQUEUE_JOB_STATE_DONE";
        default: return "Out of range";
    }
}

void Job::addDependency(const std::shared_ptr<Job>& dependency) {
    if (dependency == nullptr) {
        Logger::log<LogLevel::WARNING>("JOB", getName() + "Dependency is null\n");
        return;
    }
    Logger::log<LogLevel::DEBUG>("JOB", getName() + "Adding " + dependency->getName() + " as dependency\n");
    const std::lock_guard dependencyLock(dependency->mtx_);
    Logger::log<LogLevel::DEBUG>("JOB", getName() + "Dependency locked\n");
    if (dependency->completed_) {
        return;
    }
    Logger::log<LogLevel::DEBUG>("JOB", getName() + dependency->getName() + " state: " + jobStateToStr(dependency->getState()) + "\n");
    dependencies_++;
    Logger::log<LogLevel::DEBUG>("JOB", getName() + "Dependencies: " + std::to_string(dependencies_) + "\n");

    Logger::log<LogLevel::DEBUG>("JOB", getName() + dependency->getName() +
                                            " Reverse dependencies: " + std::to_string(dependency->reverseDependencies_.size()) + "\n");
    dependency->reverseDependencies_.emplace_back(this->shared_from_this());
    Logger::log<LogLevel::DEBUG>("JOB", getName() + dependency->getName() +
                                            " Reverse dependencies: " + std::to_string(dependency->reverseDependencies_.size()) + "\n");
}

bool Job::isReady() const { return dependencies_.load() == 0; }

void Job::execute() const {
    // The log messages are built only when their level is compiled in: in Release, a job only calls its function.
    if constexpr (LogLevel::PROFILING <= COMPILETIME_LOG_LEVEL) {
        Logger::log<LogLevel::TRACE>("JOB", getName() + "Start job\n");
        double jobTimer = global_timer.elapsed();
        func_();
        jobTimer = global_timer.elapsed() - jobTimer;
        Logger::log<LogLevel::TRACE>("JOB", getName() + "End job\n");
        Logger::log<LogLevel::PROFILING>("JOB", getName() + std::to_string(jobTimer) + " ms\n");
    } else {
        func_();
    }
}

void Job::wait() {
    std::unique_lock lock(mtx_);
    cv_.wait(lock, [this]() {
        Logger::log<LogLevel::DEBUG>("JOB", getName() + "is it ready ? " + std::string(completed_.load() ? "yes" : "no") + ".\n");
        return completed_.load();
    });
}

void Job::complete() {
    // Release bound shared_ptrs (FrameContext, GOF) immediately upon job completion
    func_ = nullptr;
    completed_ = true;
    cv_.notify_all();
}

void ThreadQueue::initThreadQueue(int numThreads) {
    for (int i = 0; i < numThreads; ++i) {
        threads_.emplace_back(&ThreadQueue::workerThread, this, static_cast<std::size_t>(i));
    }
}

ThreadQueue::~ThreadQueue() { stop(); }

void ThreadQueue::pushJob(const std::shared_ptr<Job>& job) {
    assert(job->getState() == threadqueue_job_state::THREADQUEUE_JOB_STATE_PAUSED ||
           job->getState() == threadqueue_job_state::THREADQUEUE_JOB_STATE_WAITING);
    Logger::log<LogLevel::TRACE>("ThreadQueue", "Job " + job->getName() + " pushed to the queue\n");
    job->setState(threadqueue_job_state::THREADQUEUE_JOB_STATE_READY);
    if (timelineEnabled_) {
        job->readyTime_ = std::chrono::steady_clock::now();
    }
    jobs_[job->priority].push_back(job);
}

void ThreadQueue::executeJob(const std::shared_ptr<Job>& job) {
    if (failed_.load()) {
        return;
    }
    try {
        job->execute();
    } catch (...) {
        const std::lock_guard lock(exceptionMtx_);
        if (!firstException_) {
            firstException_ = std::current_exception();
        }
        failed_ = true;
    }
}

void ThreadQueue::enableJobTimeline() {
    const std::lock_guard lockQ(mtx_);
    timelineEnabled_ = true;
    timelineOrigin_ = std::chrono::steady_clock::now();
}

std::vector<JobTiming> ThreadQueue::takeJobTimeline() {
    const std::lock_guard lockQ(mtx_);
    return std::exchange(timeline_, {});
}

void ThreadQueue::rethrowJobException() {
    if (!failed_.load()) {
        return;
    }
    const std::lock_guard lock(exceptionMtx_);
    std::rethrow_exception(firstException_);
}

void ThreadQueue::submitJob(const std::shared_ptr<Job>& job) {
    const std::lock_guard lockQ(mtx_);
    const std::lock_guard lockJ(job->mtx_);
    if (threads_.empty()) {
        job->setState(threadqueue_job_state::THREADQUEUE_JOB_STATE_READY);
        executeJob(job);
        job->complete();
    } else if (job->isReady()) {
        pushJob(job);
        jobAvailable_.notify_one();
    } else {
        job->setState(threadqueue_job_state::THREADQUEUE_JOB_STATE_WAITING);
    }
}

void ThreadQueue::stop() {
    {
        const std::unique_lock lock(mtx_);
        stop_ = true;
        jobAvailable_.notify_all();
    }
    for (auto& thread : threads_) {
        if (thread.joinable()) {
            thread.join();
        }
    }
}

void ThreadQueue::waitForJob(const std::shared_ptr<Job>& job) { job->wait(); }

void ThreadQueue::workerThread(const std::size_t worker) {
    std::unique_lock lockQ(mtx_);
    for (;;) {
        std::shared_ptr<Job> job;
        {
            jobAvailable_.wait(lockQ, [this]() {
                return stop_ ||
                       std::any_of(jobs_.begin(), jobs_.end(), [](const std::deque<std::shared_ptr<Job>>& jobs) { return !jobs.empty(); });
            });
            if (stop_) {
                return;
            }
            for (size_t i = jobs_.size(); i-- > 0;) {
                if (!jobs_[i].empty()) {
                    job = jobs_[i].front();
                    jobs_[i].pop_front();
                    break;
                }
            }
            Logger::log<LogLevel::TRACE>("ThreadQueue", "Job " + job->getName() + " popped from the queue\n");
        }
        std::unique_lock lockJ(job->mtx_);
        assert(job->getState() == threadqueue_job_state::THREADQUEUE_JOB_STATE_READY);
        job->setState(threadqueue_job_state::THREADQUEUE_JOB_STATE_RUNNING);
        Logger::log<LogLevel::DEBUG>("JOB: " + job->getName(), jobStateToStr(job->getState()) + "\n");
        const bool recordTiming = timelineEnabled_;
        lockJ.unlock();
        lockQ.unlock();

        const auto start = recordTiming ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
        executeJob(job);
        const auto end = recordTiming ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};

        lockQ.lock();
        if (recordTiming) {
            const auto us = [this](const std::chrono::steady_clock::time_point t) {
                return std::chrono::duration<double, std::micro>(t - timelineOrigin_).count();
            };
            timeline_.push_back({job->getName(), worker, us(job->readyTime_), us(start), us(end)});
        }
        lockJ.lock();
        assert(job->getState() == threadqueue_job_state::THREADQUEUE_JOB_STATE_RUNNING);
        job->setState(threadqueue_job_state::THREADQUEUE_JOB_STATE_DONE);
        Logger::log<LogLevel::DEBUG>("JOB: " + job->getName(), jobStateToStr(job->getState()) + "\n");
        job->complete();
        jobDone_.notify_all();

        // Go through all the jobs that depend on this one, decreasing their
        // ndepends. Count how many jobs can now start executing so we know how
        // many threads to wake up.
        int readyJobs = 0;
        for (const std::shared_ptr<Job>& dependent : job->reverseDependencies_) {
            const std::lock_guard lockD(dependent->mtx_);
            Logger::log<LogLevel::DEBUG>("JOB: " + job->getName(), dependent->getName() + " remove dependency\n");
            assert(dependent->getState() == threadqueue_job_state::THREADQUEUE_JOB_STATE_WAITING ||
                   dependent->getState() == threadqueue_job_state::THREADQUEUE_JOB_STATE_PAUSED);
            assert(dependent->dependencies_ > 0);
            dependent->dependencies_--;

            if (dependent->dependencies_ == 0 && dependent->getState() == threadqueue_job_state::THREADQUEUE_JOB_STATE_WAITING) {
                pushJob(dependent);
                readyJobs++;
            }
        }
        // The job lock is held: no dependency can be added meanwhile (addDependency checks completed_ under this lock)
        job->reverseDependencies_.clear();
        for (int i = 0; i < readyJobs - 1; ++i) {
            jobAvailable_.notify_one();
        }
    }
}

}  // namespace uvgutils
