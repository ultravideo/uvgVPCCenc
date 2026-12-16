/*****************************************************************************
 * This file is part of uvgVPCCenc V-PCC encoder.
 *
 * Copyright (c) 2024-present, Tampere University, ITU/ISO/IEC, project contributors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice, this
 *   list of conditions and the following disclaimer in the documentation and/or
 *   other materials provided with the distribution.
 *
 * * Neither the name of the Tampere University or ITU/ISO/IEC nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
 * ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION HOWEVER CAUSED AND ON
 * ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ****************************************************************************/

/// \file Importance scores with the patched MPEG GSC importance tool (rasterizer.cpp of release_mpeg156 +
/// dependencies/mpeg-gsc-importance/*.patch): the steps of its main() (importanceScores.cpp) for one frame, on
/// in-memory Gaussians and views.

#include "uvgimportance/importance.hpp"

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

// mpeg-gsc-importance (source/, source/util/)
#include "common.hpp"
#include "pointcloud.hpp"
#include "rasterizer.hpp"
#include "viewpoints.hpp"

namespace uvgimportance {

namespace {

// The tool's camera position: the doubles of the view as float. (The tool reads them from the gsTools header, written
// with 18 fixed decimals: values below 5e-19 become 0 there. Such values occur in 8 of the 23 CTC frames and give the
// same scores, checked bit for bit.)
CameraPosition toCameraPosition(const View& view) {
    const auto f = [](double v) { return static_cast<float>(v); };
    CameraPosition el;
    el.index_ = view.imageId;
    el.cameraId_ = view.cameraId;
    el.position_ = glm::vec3(f(view.position[0]), f(view.position[1]), f(view.position[2]));
    el.orientation_.w = f(view.quaternion[0]);
    el.orientation_.x = f(view.quaternion[1]);
    el.orientation_.y = f(view.quaternion[2]);
    el.orientation_.z = f(view.quaternion[3]);
    el.focal_ = glm::vec2(f(view.focal[0]), f(view.focal[1]));
    el.width_ = view.width;
    el.height_ = view.height;
    el.center_ = glm::vec2(f(view.center[0]), f(view.center[1]));
    el.name_ = view.name;
    return el;
}

// Scalar build (bands not independent): views in parallel, one thread per view. The tool sums the per-view scores
// of each Gaussian in view order (float, acc += score[view]): the threads rasterize the views in order without
// waiting for each other, and a finished view is added to the sums once all the earlier ones are (sliding window of
// 2 x threads views).
std::vector<float> scoresByView(Pointcloud& pc, Viewpoints& viewpoints, Rasterizer& rasterizer, const GaussianColumns& g, size_t viewCount,
                                size_t threads) {
    const size_t threadCount = std::min(viewCount, std::max<size_t>(1, threads > 0 ? threads : std::thread::hardware_concurrency()));
    const size_t window = std::min(viewCount, 2 * threadCount);
    std::vector<float> scores(g.count, 0.0F);
    std::vector<std::vector<float>> slots(window, std::vector<float>(g.count));  // view k in slot k % window
    std::vector<char> done(viewCount, 0);
    size_t nextView = 0;   // next view to rasterize
    size_t nextToAdd = 0;  // next view to add to the sums (views before it are added, their slots free)
    std::mutex mutex;
    std::condition_variable slotFreed;

    auto worker = [&]() {
        std::unique_lock<std::mutex> lock(mutex);
        while (nextView < viewCount) {
            const size_t k = nextView;
            if (k >= nextToAdd + window) {  // slot k % window still holds view k - window
                slotFreed.wait(lock);
                continue;
            }
            ++nextView;
            lock.unlock();
            std::vector<float>& slot = slots[k % window];
            std::fill(slot.begin(), slot.end(), 0.0F);
            rasterizer.computeTransmittanceSums(pc, viewpoints[static_cast<int32_t>(k)], slot);
            lock.lock();
            done[k] = 1;
            if (k != nextToAdd) {
                continue;
            }
            // This thread adds every finished view in order (one adder at a time: nextToAdd moves under the lock,
            // the additions run unlocked on slots no one else writes).
            while (nextToAdd < viewCount && done[nextToAdd] != 0) {
                const size_t first = nextToAdd;
                size_t last = first;
                while (last < viewCount && done[last] != 0) {
                    ++last;
                }
                done[first] = 2;  // marks the adder: a view finished meanwhile is not taken by another thread
                lock.unlock();
                for (size_t v = first; v < last; ++v) {
                    const std::vector<float>& s = slots[v % window];
                    for (size_t i = 0; i < g.count; ++i) {
                        scores[i] += s[i];
                    }
                }
                lock.lock();
                nextToAdd = last;
                slotFreed.notify_all();
            }
        }
    };
    std::vector<std::thread> pool;
    for (size_t t = 1; t < threadCount; ++t) {
        pool.emplace_back(worker);
    }
    worker();
    for (auto& th : pool) {
        th.join();
    }
    return scores;
}

// AVX2 build: views in parallel, and the bands of a view shared when threads would idle. Each thread starts a view
// (sort, projection, splats per band) and rasterizes its bands in order directly into the view's sum, as long as views
// are left to start and at most `inFlight` views are in progress (their projected Gaussians and sums are the memory);
// a thread with no view to start takes the next band of the oldest view in progress. A band is rasterized directly
// into the view sum when all the earlier bands are in it (and no other thread writes it), else into a term list
// (Gaussian, band score) added in band order as soon as the earlier bands are in. Finished views are added to the
// scores in view order. These are the tool's additions: each Gaussian's view score is its bands top to bottom, its
// score its view scores in view order (and adding 0 changes nothing).
std::vector<float> scoresByBand(const Pointcloud& pc, const Viewpoints& viewpoints, const Rasterizer& rasterizer, size_t count, size_t viewCount,
                                size_t threadCount, size_t inFlight) {
    using Terms = std::vector<std::pair<uint32_t, float>>;
    struct ViewWork {
        std::shared_ptr<RasterizerView> view;  // null while it is being prepared
        int32_t bands = 0;
        int32_t nextBand = 0;    // next band to start
        int32_t summedUpTo = 0;  // bands [0, summedUpTo) are in the view sum
        bool sumBusy = false;    // a thread writes the view sum (direct band or term lists)
        std::vector<Terms> terms;
        std::vector<char> ready;  // terms[b] done
        size_t owner = SIZE_MAX;  // thread that started the view
    };
    std::vector<float> scores(count, 0.0F);
    std::vector<std::vector<float>> sums(inFlight);  // view k: sums[k % inFlight], zero when free
    std::vector<ViewWork> work(viewCount);
    size_t nextPrepare = 0;  // next view to start
    size_t nextToAdd = 0;    // next view to add to the scores
    bool adding = false;
    std::mutex mutex;
    std::condition_variable wake;

    const auto complete = [&](const ViewWork& w) { return w.view && w.summedUpTo == w.bands && !w.sumBusy; };
    // Finished views, in view order, into the scores (one thread at a time). Called with the lock held.
    const auto addViews = [&](std::unique_lock<std::mutex>& lock) {
        if (adding) return;
        adding = true;
        while (nextToAdd < viewCount && complete(work[nextToAdd])) {
            std::vector<float>& sum = sums[nextToAdd % inFlight];
            lock.unlock();
            for (size_t i = 0; i < count; ++i) {
                scores[i] += sum[i];
                sum[i] = 0.0F;
            }
            lock.lock();
            work[nextToAdd] = ViewWork{};
            ++nextToAdd;
            wake.notify_all();
        }
        adding = false;
    };
    // Term lists of view k ready in band order, into its sum. Called with the lock held and sumBusy set by the caller.
    const auto drain = [&](std::unique_lock<std::mutex>& lock, size_t k) {
        ViewWork& w = work[k];
        while (w.summedUpTo < w.bands && w.ready[static_cast<size_t>(w.summedUpTo)] != 0) {
            Terms& terms = w.terms[static_cast<size_t>(w.summedUpTo)];
            std::vector<float>& sum = sums[k % inFlight];
            lock.unlock();
            for (const auto& [point, value] : terms) {
                sum[point] += value;
            }
            Terms().swap(terms);
            lock.lock();
            ++w.summedUpTo;
        }
        w.sumBusy = false;
        if (complete(w)) {
            addViews(lock);
        }
    };

    auto worker = [&](size_t self) {
        std::unique_lock<std::mutex> lock(mutex);
        while (nextToAdd < viewCount) {
            // the next band of: the thread's own view, else (no view to start) the oldest view in progress
            size_t k = viewCount;
            for (size_t v = nextToAdd; v < nextPrepare; ++v) {
                if (work[v].owner == self && work[v].view && work[v].nextBand < work[v].bands) {
                    k = v;
                    break;
                }
            }
            const bool canStart = nextPrepare < viewCount && nextPrepare < nextToAdd + inFlight;
            if (k == viewCount && !canStart) {
                for (size_t v = nextToAdd; v < nextPrepare; ++v) {
                    if (work[v].view && work[v].nextBand < work[v].bands) {
                        k = v;
                        break;
                    }
                }
            }
            if (k < viewCount) {
                ViewWork& w = work[k];
                const int32_t band = w.nextBand++;
                const bool direct = band == w.summedUpTo && !w.sumBusy;
                if (direct) {
                    w.sumBusy = true;
                    lock.unlock();
                    rasterizer.rasterizeBand(*w.view, band, sums[k % inFlight]);
                    lock.lock();
                    ++w.summedUpTo;
                    drain(lock, k);
                } else {
                    lock.unlock();
                    Terms terms;
                    rasterizer.rasterizeBand(*w.view, band, terms);
                    lock.lock();
                    w.terms[static_cast<size_t>(band)] = std::move(terms);
                    w.ready[static_cast<size_t>(band)] = 1;
                    if (band == w.summedUpTo && !w.sumBusy) {
                        w.sumBusy = true;
                        drain(lock, k);
                    }
                }
                continue;
            }
            if (canStart) {
                const size_t v = nextPrepare++;
                work[v].owner = self;
                std::vector<float>& sum = sums[v % inFlight];
                lock.unlock();
                if (sum.size() != count) {
                    sum.assign(count, 0.0F);
                }
                std::shared_ptr<RasterizerView> view = rasterizer.beginView(pc, viewpoints[static_cast<int32_t>(v)]);
                lock.lock();
                ViewWork& w = work[v];
                w.bands = Rasterizer::bandCount(*view);
                w.terms.resize(static_cast<size_t>(w.bands));
                w.ready.assign(static_cast<size_t>(w.bands), 0);
                w.view = std::move(view);
                if (complete(w)) {
                    addViews(lock);
                }
                wake.notify_all();
                continue;
            }
            wake.wait(lock);
        }
        wake.notify_all();
    };
    std::vector<std::thread> pool;
    for (size_t t = 1; t < threadCount; ++t) {
        pool.emplace_back(worker, t);
    }
    worker(0);
    for (auto& th : pool) {
        th.join();
    }
    return scores;
}

}  // anonymous namespace

std::vector<float> computeScores(const GaussianColumns& g, const std::vector<View>& views, size_t threads, float downscaleFactor,
                                 int downscaleMinWidth) {
    if (views.empty()) {
        throw std::runtime_error("uvgimportance::computeScores: no view");
    }
    const size_t threadCount = std::max<size_t>(1, threads > 0 ? threads : std::thread::hardware_concurrency());
    Pointcloud pc;
    pc.setGaussians(g.count, g.x, g.y, g.z, g.opacity, g.scale[0], g.scale[1], g.scale[2], g.rot[0], g.rot[1], g.rot[2], g.rot[3]);

    Viewpoints viewpoints;
    viewpoints.resize(views.size());
    for (size_t i = 0; i < views.size(); ++i) {
        const CameraPosition el = toCameraPosition(views[i]);
        if (downscaleFactor > 1.0F && el.width_ > 0 && el.height_ > 0) {
            // The tool's makeDownscaledViewpoint (--downscaleFactor > 1), same arithmetic.
            const int32_t downscaledWidth = static_cast<int32_t>(std::round(static_cast<double>(el.width_) / downscaleFactor));
            const int32_t newWidth = std::max(downscaleMinWidth, std::max(downscaledWidth, 1));
            const float ratio = static_cast<float>(newWidth) / static_cast<float>(el.width_);
            const int32_t newHeight = std::max(static_cast<int32_t>(std::round(static_cast<double>(el.height_) * ratio)), 1);
            viewpoints[static_cast<int32_t>(i)].set(el.pos(), el.view(), el.up(), el.focal_ * ratio, newWidth, newHeight, el.center_ * ratio);
        } else {
            viewpoints[static_cast<int32_t>(i)].set(el.pos(), el.view(), el.up(), el.focal_, el.width_, el.height_, el.center_);
        }
    }

    // 3D covariances of the Gaussians (view independent), in parallel chunks.
    Rasterizer rasterizer;
    rasterizer.allocate(pc);
    {
        const size_t chunk = (g.count + threadCount - 1) / threadCount;
        std::vector<std::thread> pool;
        for (size_t first = 0; first < g.count; first += chunk) {
            pool.emplace_back([&, first]() { rasterizer.prepareRange(pc, first, std::min(g.count, first + chunk)); });
        }
        for (auto& th : pool) {
            th.join();
        }
    }

    if (!Rasterizer::bandsIndependent()) {
        return scoresByView(pc, viewpoints, rasterizer, g, views.size(), threadCount);
    }
    // Views in progress: about the physical cores (measured, 20 threads: fastest and less memory than 20 or 40).
    const size_t inFlight = std::max<size_t>(2, (threadCount + 1) / 2);
    return scoresByBand(pc, viewpoints, rasterizer, g.count, views.size(), threadCount, inFlight);
}

}  // namespace uvgimportance
