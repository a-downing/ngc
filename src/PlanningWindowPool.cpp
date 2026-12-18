#include "machine/PlanningWindowPool.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <exception>
#include <limits>
#include <ranges>
#include <unordered_set>

#include "ExecutionItemOperations.h"
#include "machine/TrajectoryPlanner.h"
#include "machine/WindowTransport.h"

namespace ngc {
    using Pool = PlanningWindowPool;

    bool Pool::Work::fits() const noexcept {
        constexpr auto maximum = limits();

        return intervals <= maximum.intervals && transitions <= maximum.transitions
            && markers <= maximum.markers && outputs <= maximum.outputs;
    }

    Pool::Work Pool::Work::operator+(const Work other) const noexcept {
        return {intervals + other.intervals, transitions + other.transitions,
            markers + other.markers, outputs + other.outputs};
    }

    namespace {
        bool continuous(const MotionState &a, const MotionState &b) noexcept {
            return (a.position - b.position).length() <= 1e-8
                && (a.velocity - b.velocity).length() <= 1e-7
                && (a.acceleration - b.acceleration).length() <= 1e-7;
        }

        bool stationary(const MotionState &state) noexcept {
            return state.velocity.length() <= 1e-10 && state.acceleration.length() <= 1e-10;
        }

        // Charge every effect of each touched interval, including both sides
        // of a coincident endpoint. Round elapsed time down at each addition.
        struct Traversal {
            struct Interval {
                double duration;
                Pool::Work work;
            };
            std::deque<Interval> recent;
            Pool::Work prefix;
            Pool::Work suffix;
            double elapsed = 0;
            double tick;

            explicit Traversal(double period) : tick(period) {
                // A residual subtraction can round up even when a tiny
                // duration leaves the residual unchanged. Before the first
                // excess touch there are at most this many subtractions,
                // each losing at most one spacing at the original period.
                for (unsigned i = 0; i < Pool::Work::limits().intervals; ++i) {
                    tick = std::nextafter(tick, std::numeric_limits<double>::infinity());
                }
            }

            bool append(const double duration, const Pool::Work work) {
                if (elapsed <= tick) {
                    prefix = prefix + work;
                }
                elapsed = std::nextafter(elapsed + duration, 0.0);
                suffix = work;
                double distance = 0;
                for (auto it = recent.rbegin(); it != recent.rend(); ++it) {
                    if (distance > tick) {
                        break;
                    }
                    suffix = suffix + it->work;
                    distance = std::nextafter(distance + it->duration, 0.0);
                }
                if (!suffix.fits()) {
                    return false;
                }
                recent.push_back({duration, work});
                while (recent.size() > suffix.intervals) {
                    recent.pop_front();
                }

                return true;
            }

            // Both preflight and final admission include every independent
            // tail without extending the ordinary route through its padding.
            std::optional<Pool::Work> packet(const PlanChunk &chunk) {
                std::array<Pool::Work, MAX_NORMAL_SPANS_PER_CHUNK> work{};
                for (const auto &marker : chunk.markers) {
                    ++work[marker.span].markers;
                }
                for (const auto &event : chunk.events) {
                    ++work[event.span].outputs;
                }
                for (unsigned i = 0; i < chunk.normalMotion.size; ++i) {
                    work[i].intervals = 1;
                    work[i].transitions = i + 1 == chunk.normalMotion.size;
                    if (!append(chunk.normalMotion[i].duration, work[i])) {
                        return suffix;
                    }
                }
                auto fault = *this;
                for (const auto &span : chunk.stopTail) {
                    if (!fault.append(span.duration, {1})) {
                        return fault.suffix;
                    }
                }
                maximumFaultPrefix = std::max(maximumFaultPrefix, fault.prefix.intervals);

                return {};
            }

            unsigned maximumFaultPrefix = 0;
            Pool::Work incoming() const {
                auto result = prefix;
                result.intervals = std::max(result.intervals, maximumFaultPrefix);

                return result;
            }
        };

        template<typename Records>
        bool associationsMatch(const auto &chunks, const unsigned count, const Records &records,
                const std::vector<TimedCommandActivation> &activations) {
            std::size_t next = 0;
            std::vector<bool> seen(records.size());
            for (unsigned i = 0; i < count; ++i) {
                const auto &chunk = chunks[i];
                if (!chunk.markers.validSize() || !chunk.normalMotion.validSize()) {
                    return false;
                }
                for (const auto &marker : chunk.markers) {
                    if (next == activations.size() || marker.span >= chunk.normalMotion.size) {
                        return false;
                    }
                    const auto &a = activations[next++];
                    if (a.input >= records.size() || seen[a.input] || !records[a.input].presentationActivation
                            || a.chunk != i || a.marker != marker.id || a.parameter != marker.parameter
                            || a.span != chunk.normalMotion[marker.span].id) {
                        return false;
                    }
                    seen[a.input] = true;
                }
            }

            return next == activations.size() && next == static_cast<std::size_t>(
                std::ranges::count_if(records, [](const auto &record) { return record.presentationActivation; }));
        }

        struct PublishedIds {
            ChunkId chunk;
            SpanId polynomial;
            ExecutionMarkerId marker;
        };

        Pool::Status verifyExecutable(Pool::Descriptor &d, const PlanChunk *chunks,
                const PacketVerificationPolicy &policy, const double tick, PublishedIds &ids) {
            using Status = Pool::Status;
            const auto lower = ids;
            auto previous = d.entry;
            auto branch = d.predecessor;
            std::unordered_set<SpanId> spans;
            std::unordered_set<ExecutionMarkerId> markers;
            Traversal path(tick);
            const auto count = d.normal.chunks + d.alternative.chunks;
            for (unsigned i = 0; i < count; ++i) {
                const auto &chunk = chunks[i];
                if (!execution_item::valid(chunk) || chunk.epoch != d.id.epoch || chunk.id != chunk.branch
                        || chunk.predecessorBranch != branch || chunk.id <= branch || chunk.id <= ids.chunk
                        || (chunk.stopTailPolicy == StopTailPolicy::StopAllowed) != (i + 1 == count)
                        || !(count == 1 && d.id.entry == Pool::Entry::Initial
                            && chunk.normalMotion[0].degree == ExecutionPolynomialDegree::Cubic
                            ? TrajectoryPlanner::verifiedExactPacket(chunk, policy)
                            : TrajectoryPlanner::verifiedContinuousPacket(chunk, policy))) {
                    return Status::Invalid;
                }
                ids.chunk = chunk.id;
                branch = chunk.branch;
                if (i == 0) {
                    d.entry = executionSpanStart(chunk.normalMotion[0]);
                }
                auto &range = i < d.normal.chunks ? d.normal : d.alternative;
                range.markers += chunk.markers.size;
                if (d.normal.markers + d.alternative.markers > Pool::MARKERS) {
                    return Status::MarkerCapacity;
                }
                for (const auto &marker : chunk.markers) {
                    if (marker.id <= lower.marker || !markers.insert(marker.id).second) {
                        return Status::Invalid;
                    }
                    ids.marker = std::max(ids.marker, marker.id);
                }
                for (unsigned j = 0; j < chunk.normalMotion.size; ++j) {
                    const auto &span = chunk.normalMotion[j];
                    if (span.id <= lower.polynomial || !spans.insert(span.id).second || !continuous(previous, executionSpanStart(span))) {
                        return Status::Invalid;
                    }
                    ids.polynomial = std::max(ids.polynomial, span.id);
                    previous = executionSpanEnd(span);
                    range.duration += span.duration;
                }
                if (!std::isfinite(range.duration) || !continuous(previous, chunk.branchState)) {
                    return Status::Invalid;
                }

                if (path.packet(chunk)) {
                    return Status::WorkCapacity;
                }
                auto tailState = previous;
                for (const auto &span : chunk.stopTail) {
                    if (span.id <= lower.polynomial || !spans.insert(span.id).second || !continuous(tailState, executionSpanStart(span))) {
                        return Status::Invalid;
                    }
                    ids.polynomial = std::max(ids.polynomial, span.id);
                    tailState = executionSpanEnd(span);
                }
                if (!continuous(tailState, chunk.stopState)) {
                    return Status::Invalid;
                }
                if (i + 1 == d.normal.chunks) {
                    if (!continuous(previous, d.normalExit)) {
                        return Status::Invalid;
                    }
                    d.normalExit = previous;
                    d.normalBranch = branch;
                    d.normalSuffix = path.suffix;
                }
            }
            double remaining = 0;
            for (unsigned i = count; i > 0; --i) {
                if (i == d.normal.chunks) {
                    remaining = 0;
                }
                d.remaining[i - 1] = remaining;
                for (const auto &span : chunks[i - 1].normalMotion) {
                    remaining += span.duration;
                }
            }
            d.prefix = path.incoming();
            if (!stationary(previous) || !stationary(d.rest) || !continuous(previous, d.rest)) {
                return Status::Invalid;
            }

            return Status::Ok;
        }

        bool verifyAssociations(const Pool::Descriptor &d, const PlanChunk *chunks, const PlannedExecution &plan) {
            const auto &stop = plan.window->alternative;

            return associationsMatch(chunks, d.normal.chunks, plan.inputs, plan.activations)
                && (!stop || associationsMatch(chunks + d.normal.chunks, d.alternative.chunks, stop->geometry.commands, stop->activations));
        }
    }

    // Check the complete materialized payload before traversal. A local tick
    // violation must not hide an independently oversized window.
    static std::optional<Pool::Failure> checkPayload(const PlannedExecution &plan, unsigned chunks, unsigned markerLimit) {
        using Failure = Pool::Failure;
        using Status = Pool::Status;
        const auto &stop = plan.window->alternative;
        const auto count = plan.items.size() + (stop ? stop->chunks.size() : 0);
        if (count > chunks) {
            return Failure{Status::ChunkCapacity, count, chunks};
        }
        std::size_t markers = 0;
        const auto inspect = [&](const PlanChunk &chunk) {
            markers += chunk.markers.size;

            return chunk.markers.validSize() && chunk.events.validSize() && chunk.normalMotion.validSize()
                && chunk.stopTail.validSize() && std::ranges::all_of(chunk.events, [&](const auto &event) {
                    return event.span < chunk.normalMotion.size;
                }) && std::ranges::all_of(chunk.markers, [&](const auto &marker) {
                    return marker.span < chunk.normalMotion.size;
                });
        };
        for (const auto &item : plan.items) {
            const auto *chunk = std::get_if<PlanChunk>(&item);
            if (!chunk || !inspect(*chunk)) {
                return Failure{Status::Invalid};
            }
        }
        if (stop && !std::ranges::all_of(stop->chunks, inspect)) {
            return Failure{Status::Invalid};
        }
        if (markers > markerLimit) {
            return Failure{Status::MarkerCapacity, markers, markerLimit};
        }

        return {};
    }

    std::expected<Pool::Work, std::string> Pool::measure(const PlannedExecution &plan, double tick,
            Work predecessor, unsigned chunks, unsigned markers) {
        if (!plan.window) {
            return std::unexpected("missing window descriptor");
        }
        const auto &stop = plan.window->alternative;
        const auto count = plan.items.size() + (stop ? stop->chunks.size() : 0);
        const auto excess = [](const char *name, std::size_t required, std::size_t allowed) {
            return std::format("window {} capacity exceeded: required={} allowed={}", name, required, allowed);
        };
        if (auto failure = checkPayload(plan, chunks, markers)) {
            if (failure->status == Status::Invalid) {
                return std::unexpected("invalid verified planning window");
            }
            const auto resource = failure->status == Status::ChunkCapacity ? "chunk" : "marker";
            return std::unexpected(excess(resource, failure->required, failure->allowed));
        }
        const auto workError = [&](Work work) {
            constexpr auto maximum = Work::limits();
            if (work.intervals > maximum.intervals) {
                return excess("execution span", work.intervals, maximum.intervals);
            }
            if (work.transitions > maximum.transitions) {
                return excess("transition", work.transitions, maximum.transitions);
            }
            if (work.markers > maximum.markers) {
                return excess("per-tick marker", work.markers, maximum.markers);
            }

            return excess("scheduled output", work.outputs, maximum.outputs);
        };
        Traversal path(tick);
        Work suffix;
        for (std::size_t i = 0; i < count; ++i) {
            const auto &chunk = i < plan.items.size() ? std::get<PlanChunk>(plan.items[i]) : stop->chunks[i - plan.items.size()];
            if (auto overflow = path.packet(chunk)) {
                return std::unexpected(workError(*overflow));
            }
            if (i + 1 == plan.items.size()) {
                suffix = path.suffix;
            }
        }
        const auto seam = predecessor + path.incoming();
        if (!seam.fits()) {
            return std::unexpected(workError(seam));
        }

        return suffix;
    }

    std::size_t Pool::slotBytes() noexcept {
        return sizeof(Slot);
    }

    struct Pool::Peer {
        window_transport::Returns &returns;
        window_transport::Transfer transfer;
        const PacketVerificationPolicy policy;

        Peer(window_transport::Returns &cells, std::uint64_t session, const TrajectoryLimits &limits, double tick)
            : returns(cells), transfer(session), policy{limits, tick} { }
    };

    Pool::~PlanningWindowPool() = default;

    Pool::Status Pool::bindPeer(window_transport::Returns &returns, const TrajectoryLimits &limits) {
        if (m_closed) {
            return Status::Closed;
        }
        if (m_peer || std::ranges::any_of(m_issued, [](auto generation) { return generation != 0; })) {
            return Status::Busy;
        }
        if (!m_session || !std::isfinite(m_tick) || m_tick <= 0 || m_tick > 1) {
            return Status::Invalid;
        }
        m_peer = std::make_unique<Peer>(returns, m_session, limits, m_tick);

        return Status::Ok;
    }

    std::expected<Pool::Handle, Pool::Failure> Pool::reservePeer(const window_transport::Reserve &request) {
        if (!m_peer) {
            return std::unexpected(Failure{Status::Invalid});
        }

        return reserveSlot(request, {});
    }

    Pool::Status Pool::stagePeer(const window_transport::Upload &upload) {
        if (!m_peer || !m_writer) {
            return Status::Stale;
        }
        const auto status = m_peer->transfer.write(upload.handle, upload.index);
        if (status == Status::Ok) {
            m_slots[upload.handle.slot].chunks[upload.index] = upload.chunk;
        }

        return status;
    }

    Pool::Status Pool::finishPeer(const window_transport::Finish &request, std::uint64_t consumed) {
        if (!m_peer || !m_writer) {
            return Status::Stale;
        }
        auto &transfer = m_peer->transfer;
        if (const auto status = transfer.checkFinish(request, consumed); status != Status::Ok) {
            return status;
        }
        if (request.cancel) {
            discardWriter();
        } else if (const auto status = publish(request.handle, m_peer->policy); status != Status::Ok) {
            return status;
        }

        return transfer.finish(request, consumed);
    }

    Pool::PlanningWindowPool(const std::uint64_t session, const double maximumReferenceSecondsPerTick)
        : m_session(session), m_tick(maximumReferenceSecondsPerTick), m_slots(std::make_unique<Slot[]>(SLOTS)) {
    }

    static std::expected<window_transport::Reserve, Pool::Failure> describePlan(const PlannedExecution &plan, const Pool::Identity id) {
        using Failure = Pool::Failure;
        using Status = Pool::Status;
        using Entry = Pool::Entry;
        if (!plan.window || plan.items.empty()) {
            return std::unexpected(Failure{Status::Invalid});
        }
        const auto &window = *plan.window;
        const auto &stop = window.alternative;
        if (window.epoch != id.epoch || window.id != id.window || (stop && stop->chunks.empty())
                || (id.entry == Entry::Moving && window.predecessor != id.predecessor)
                || (id.entry != Entry::Moving && window.predecessor)) {
            return std::unexpected(Failure{Status::Invalid});
        }
        if (auto failure = checkPayload(plan, Pool::CHUNKS, Pool::MARKERS)) {
            return std::unexpected(*failure);
        }

        return window_transport::Reserve{
            id, static_cast<unsigned>(plan.items.size()), static_cast<unsigned>(stop ? stop->chunks.size() : 0),
            window.entry, window.normalExit, stop ? stop->rest : window.normalExit,
            std::get<PlanChunk>(plan.items.front()).predecessorBranch};
    }

    std::expected<Pool::Handle, Pool::Failure> Pool::reserve(std::shared_ptr<const PlannedExecution> plan, const Identity id) {
        if (m_closed) {
            return std::unexpected(Failure{Status::Closed});
        }
        if (m_peer || !plan) {
            return std::unexpected(Failure{Status::Invalid});
        }
        const auto request = describePlan(*plan, id);
        if (!request) {
            return std::unexpected(request.error());
        }

        return reserveSlot(*request, std::move(plan));
    }

    std::expected<window_transport::Reserve, Pool::Failure> window_transport::describe(const PlannedExecution &plan, const Pool::Identity id) {
        auto request = describePlan(plan, id);
        if (!request) {
            return request;
        }
        const auto normal = plan.items | std::views::transform([](const auto &item) -> const PlanChunk & {
            return std::get<PlanChunk>(item);
        });
        const auto &stop = plan.window->alternative;
        if (!associationsMatch(normal, request->normal, plan.inputs, plan.activations)
                || (stop && !associationsMatch(stop->chunks, request->alternative, stop->geometry.commands, stop->activations))) {
            return std::unexpected(Pool::Failure{Pool::Status::Invalid});
        }

        return request;
    }

    std::expected<Pool::Handle, Pool::Failure> Pool::reserveSlot(const window_transport::Reserve &request,
            std::shared_ptr<const PlannedExecution> plan) {
        if (m_closed) {
            return std::unexpected(Failure{Status::Closed});
        }
        const auto &id = request.id;
        if (!m_session || !std::isfinite(m_tick) || m_tick <= 0 || !request.normal
                || !id.epoch || !id.window || id.predecessor >= id.window
                || (id.entry == Entry::Initial) != (id.predecessor == 0)
                || (id.entry == Entry::Restart) != (id.run != 0)
                || (id.entry != Entry::Initial && id.entry != Entry::Moving && id.entry != Entry::Restart)) {
            return std::unexpected(Failure{Status::Invalid});
        }
        if (id.epoch < m_epoch || (id.epoch == m_epoch && id.window <= m_lastWindow)) {
            return std::unexpected(Failure{Status::Stale});
        }
        if (request.normal > CHUNKS || request.alternative > CHUNKS - request.normal) {
            const auto count = std::size_t{request.normal} + request.alternative;
            return std::unexpected(Failure{Status::ChunkCapacity, count, CHUNKS});
        }
        if (m_pending && !returned(*m_pending)
                && m_slots[m_pending->slot].activated.load(std::memory_order_acquire) != m_pending->generation) {
            return std::unexpected(Failure{Status::Busy});
        }
        m_pending.reset();
        const auto ticket = std::ranges::find_if(m_tickets, [](const Ticket &t) { return !t.occupied(); });
        if (m_writer || ticket == m_tickets.end()) {
            return std::unexpected(Failure{Status::Busy});
        }
        for (unsigned i = 0; i < SLOTS; ++i) {
            auto &slot = m_slots[i];
            if (slot.returned.load(std::memory_order_acquire) != m_issued[i]
                    || m_issued[i] == std::numeric_limits<std::uint64_t>::max()) {
                continue;
            }
            const Handle handle{m_session, i, m_issued[i] + 1};
            if (m_peer) {
                const auto status = m_peer->transfer.begin(m_peer->returns, handle, request.normal, request.alternative);
                if (status == Status::Busy) {
                    continue;
                }
                if (status != Status::Ok) {
                    return std::unexpected(Failure{status});
                }
            }
            m_issued[i] = handle.generation;
            slot.descriptor = {
                .handle = handle, .id = id,
                .normal = {request.normal}, .alternative = {request.alternative},
                .entry = request.entry, .normalExit = request.normalExit,
                .rest = request.rest, .predecessor = request.predecessor,
                .normalBranch = 0, .prefix = {}, .normalSuffix = {},
            };
            *ticket = {handle, std::move(plan)};
            m_writer = &*ticket;
            m_written.reset();

            return handle;
        }

        const bool exhausted = std::ranges::all_of(m_issued, [](const auto generation) {
            return generation == std::numeric_limits<std::uint64_t>::max();
        });

        return std::unexpected(Failure{exhausted ? Status::Exhausted : Status::Busy});
    }

    Pool::Status Pool::stage(const Handle handle, const unsigned index) {
        if (m_peer || !m_writer || m_writer->handle != handle) {
            return Status::Stale;
        }
        auto &slot = m_slots[handle.slot];
        const auto &d = slot.descriptor;
        if (index >= d.normal.chunks + d.alternative.chunks) {
            return Status::Invalid;
        }
        if (m_written[index]) {
            return Status::Duplicate;
        }
        const auto &plan = *m_writer->plan;
        slot.chunks[index] = index < d.normal.chunks ? std::get<PlanChunk>(plan.items[index])
            : plan.window->alternative->chunks[index - d.normal.chunks];
        m_written.set(index);

        return Status::Ok;
    }

    Pool::Status Pool::commit(const Handle handle, const TrajectoryPlanner &planner) {
        if (m_peer || !m_writer || m_writer->handle != handle) {
            return Status::Stale;
        }
        const auto &d = m_slots[handle.slot].descriptor;
        if (m_written.count() != d.normal.chunks + d.alternative.chunks) {
            return Status::Incomplete;
        }

        return publish(handle, planner.packetVerificationPolicy());
    }

    Pool::Status Pool::publish(const Handle handle, const PacketVerificationPolicy &policy) {
        auto &slot = m_slots[handle.slot];
        auto d = slot.descriptor;
        PublishedIds ids = d.id.epoch == m_epoch ? PublishedIds{m_lastChunk, m_lastSpan, m_lastMarker} : PublishedIds{};
        if (auto status = verifyExecutable(d, slot.chunks.data(), policy, m_tick, ids); status != Status::Ok) {
            return status;
        }
        if (m_writer->plan && !verifyAssociations(d, slot.chunks.data(), *m_writer->plan)) {
            return Status::Invalid;
        }
        const auto reservation = slot.descriptor;
        slot.descriptor = d;
        if (!m_ingress.tryPush(handle)) {
            slot.descriptor = reservation;
            return Status::Busy;
        }
        m_lastChunk = ids.chunk;
        m_lastSpan = ids.polynomial;
        m_lastMarker = ids.marker;
        m_epoch = d.id.epoch;
        m_lastWindow = d.id.window;
        m_pending = handle;
        m_writer = nullptr;

        return Status::Ok;
    }

    Pool::Status Pool::cancel(const Handle handle) noexcept {
        if (m_peer || !m_writer || m_writer->handle != handle) {
            return Status::Stale;
        }
        discardWriter();

        return Status::Ok;
    }

    void Pool::discardWriter() noexcept {
        const auto handle = m_writer->handle;
        *m_writer = {};
        m_writer = nullptr;
        m_slots[handle.slot].returned.store(handle.generation, std::memory_order_release);
    }

    bool Pool::hasTickets() const noexcept {
        return std::ranges::any_of(m_tickets, [](const Ticket &ticket) { return ticket.occupied(); });
    }

    void Pool::closeWriter() noexcept {
        if (m_writer) {
            discardWriter();
        }
        m_closed.store(true, std::memory_order_release);
    }

    bool Pool::returned(const Handle handle) const noexcept {
        return handle.session == m_session && handle.slot < SLOTS && handle.generation
            && m_slots[handle.slot].returned.load(std::memory_order_acquire) == handle.generation;
    }

    bool Pool::poll(Disposition &result, std::shared_ptr<const PlannedExecution> &associations) noexcept {
        return !m_peer && popDisposition(result, &associations);
    }

    bool Pool::pollPeer(Disposition &result, Progress *through) noexcept {
        return m_peer && popDisposition(result, nullptr, through);
    }

    bool Pool::popDisposition(Disposition &result, std::shared_ptr<const PlannedExecution> *associations, Progress *through) noexcept {
        Report report;
        if (!m_replies.tryPop(report)) {
            return false;
        }
        result = report.disposition;
        if (through) {
            *through = report.through;
        }
        const auto ticket = std::ranges::find(m_tickets, result.handle, &Ticket::handle);
        if (ticket == m_tickets.end()) {
            std::terminate();
        }
        if (associations) {
            *associations = ticket->plan;
        }
        if (result.status != Status::Ok && result.status != Status::Activated) {
            *ticket = {};
        }

        return true;
    }

    Pool::Status Pool::validate(const Boundary &b, const Descriptor &d) const noexcept {
        const auto &id = d.id;
        if (b.demand.epoch != id.epoch || !b.demand.generation || b.demand.mode != ExecutorDemandMode::Run
                || b.entry != id.entry || (id.entry == Entry::Restart && id.run != b.demand.generation)) {
            return Status::Stale;
        }
        if (id.predecessor != b.predecessor || d.predecessor != b.branch) {
            return Status::ProtocolFault;
        }
        if (!continuous(b.state, d.entry) || (id.entry != Entry::Moving && (!stationary(b.state) || !stationary(d.entry)))) {
            return Status::Discontinuity;
        }

        return Status::Ok;
    }

    std::optional<Pool::Status> Pool::admit(const Boundary &boundary) noexcept {
        Handle handle;
        if (m_deferred) {
            handle = *m_deferred;
            m_deferred.reset();
        } else if (!m_ingress.tryPop(handle)) {
            return std::nullopt;
        }
        // Only the writer can enqueue. A slot cannot be reissued between
        // this acquire and the consumer's final release.
        if (handle.session != m_session || handle.slot >= SLOTS || !handle.generation
                || m_slots[handle.slot].returned.load(std::memory_order_acquire) != handle.generation - 1) {
            return Status::Stale;
        }
        const auto &slot = m_slots[handle.slot];
        const auto &d = slot.descriptor;
        auto status = validate(boundary, d);
        unsigned needed = d.events();
        if (status == Status::Ok && m_active) {
            const auto &a = m_slots[m_active->slot].descriptor;
            if (a.terminal() || d.id.entry != Entry::Moving || d.id.epoch != a.id.epoch
                    || d.id.predecessor != a.id.window || d.predecessor != a.normalBranch
                    || boundary.emittedNormal > a.normal.events()) {
                status = Status::ProtocolFault;
            } else if (!continuous(a.normalExit, d.entry)) {
                status = Status::Discontinuity;
            } else if (!(a.normalSuffix + d.prefix).fits()) {
                status = Status::WorkCapacity;
            } else {
                needed = a.normal.events() - boundary.emittedNormal + std::max(a.alternative.events() + 1, d.events());
            }
        } else if (status == Status::Ok && d.id.entry == Entry::Moving) {
            status = Status::Stale;
        }
        if (status == Status::Ok && (needed > ROUTE_EVENTS || boundary.occupied > ROUTE_EVENTS - needed)) {
            m_deferred = handle;

            return Status::EventPressure;
        }
        if (status != Status::Ok) {
            release(handle, status, {});
        } else {
            m_ready = handle;
            report(handle, Status::Ok, {});
        }

        return status;
    }

    Pool::Status Pool::activate(const Handle handle, const Boundary &boundary) noexcept {
        if (m_ready != handle) {
            return Status::Stale;
        }
        if (m_active) {
            return Status::Busy;
        }
        if (const auto status = validate(boundary, m_slots[handle.slot].descriptor); status != Status::Ok) {
            m_ready.reset();
            release(handle, status, {});

            return status;
        }
        m_ready.reset();
        m_active = handle;
        report(handle, Status::Activated, {});
        m_slots[handle.slot].activated.store(handle.generation, std::memory_order_release);

        return Status::Ok;
    }

    const Pool::Descriptor *Pool::active(const Handle handle) const noexcept {
        return m_active == handle ? &m_slots[handle.slot].descriptor : nullptr;
    }

    const PlanChunk *Pool::chunk(const Handle handle, const unsigned index) const noexcept {
        const auto *d = active(handle);
        if (!d || index >= d->normal.chunks + d->alternative.chunks) {
            return nullptr;
        }

        return &m_slots[handle.slot].chunks[index];
    }

    void Pool::report(const Handle handle, const Status status, const Cursor cursor) noexcept {
        if (!m_replies.tryPush({{handle, m_slots[handle.slot].descriptor.id, status, cursor}, progress()})) {
            std::terminate(); // Each live ticket owns space through its final disposition.
        }
        if (m_dispositions != UINT64_MAX) {
            ++m_dispositions;
        }
    }

    void Pool::release(const Handle handle, const Status status, const Cursor cursor) noexcept {
        report(handle, status, cursor);
        m_slots[handle.slot].returned.store(handle.generation, std::memory_order_release);
    }

    void Pool::rejectDeferred() noexcept {
        if (m_deferred) {
            release(*m_deferred, Status::Stale, {});
            m_deferred.reset();
        }
    }

    bool Pool::revoke(const Handle handle) noexcept {
        if (m_ready != handle) {
            return false;
        }
        m_ready.reset();
        release(handle, Status::Revoked, {});

        return true;
    }

    bool Pool::retire(const Handle handle, const Cursor cursor) noexcept {
        if (m_active != handle) {
            return false;
        }
        m_active.reset();
        release(handle, Status::Retired, cursor);

        return true;
    }

    void Pool::drainAfterWriterClosed(const Cursor cursor) noexcept {
        if (!m_closed.load(std::memory_order_acquire)) {
            return;
        }
        if (m_active) {
            retire(*m_active, cursor);
        }
        if (m_ready) {
            revoke(*m_ready);
        }
        if (m_deferred) {
            release(*m_deferred, Status::Revoked, {});
            m_deferred.reset();
        }
        Handle handle;
        if (m_ingress.tryPop(handle)) {
            release(handle, Status::Revoked, {});
        }
    }
}
