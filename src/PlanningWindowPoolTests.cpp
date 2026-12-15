#include "machine/PlanningWindowPool.h"
#include "machine/TrajectoryPlanner.h"

#include <iostream>
#include <stdexcept>
#include <thread>

namespace {
    using namespace ngc;
    using Pool = PlanningWindowPool;
    using Status = Pool::Status;
    using Entry = Pool::Entry;
    using Plan = std::shared_ptr<PlannedExecution>;

    void check(const bool condition, const char *message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    struct Fixture {
        TrajectoryPlanner planner{{}, 2};
        Plan first;
        Plan second;

        Fixture() {
            planner.reset(1);
            for (unsigned i = 1; i <= 4; ++i) {
                const double x = 8.0 * i;
                const position_t from{x - 8.0, 0, 0, 0, 0, 0};
                PreparedCommandRecord line;
                line.id = i;
                line.command = MoveLine{from, {x, 0, 0, 0, 0, 0}, 60};
                line.metadata.pathMode = ExecutablePathMode::Continuous;
                line.metadata.pathTolerance = 0.01;
                auto geometry = prepareContinuousGeometry(std::array{line}, 0.01, from);
                check(geometry.has_value(), "prepare line");
                geometry->pieces.front().id = i;
                check(planner.enqueuePrepared({.epoch = 1, .sequence = i, .chain = 1,
                    .commands = {line}, .pieces = geometry->pieces, .nominalDuration = 8}), "enqueue line");
            }
            first = std::move(planner.planWindow(false).value());
            check(first && first->window->alternative, "moving window");
            check(planner.endPreparedChain(1), "end chain");
            second = std::move(planner.planWindow().value());
            check(second && second->window->predecessor == first->window->id, "moving successor");
        }
    };

    Pool::Identity identity(const Plan &plan) {
        const auto &w = *plan->window;

        return {w.epoch, w.id, w.predecessor ? Entry::Moving : Entry::Initial, w.predecessor.value_or(0), 0};
    }

    Pool::Boundary boundary(const Plan &plan) {
        const auto id = identity(plan);

        return {{1, id.epoch, ExecutorDemandMode::Run}, id.entry, id.predecessor,
            std::get<PlanChunk>(plan->items.front()).predecessorBranch, plan->window->entry};
    }

    unsigned size(const Plan &plan) {
        return static_cast<unsigned>(plan->items.size()
            + (plan->window->alternative ? plan->window->alternative->chunks.size() : 0));
    }

    Pool::Handle submit(Pool &pool, const Plan &plan, const TrajectoryPlanner &planner,
            const Status expected = Status::Ok, const std::optional<Pool::Identity> request = {}) {
        const auto h = pool.reserve(plan, request.value_or(identity(plan))).value();
        for (unsigned i = size(plan); i > 0; --i) {
            check(pool.stage(h, i - 1) == Status::Ok, "indexed upload");
        }
        check(pool.commit(h, planner) == expected, "commit result");

        return h;
    }

    void reply(Pool &pool, const Pool::Handle h, const Status status, const Plan &plan) {
        Pool::Disposition result;
        std::shared_ptr<const PlannedExecution> associations;
        check(pool.poll(result, associations) && result.handle == h && result.status == status
            && result.id.window == plan->window->id && associations == plan, "ordered disposition");
    }

    void ownership(const Fixture &f) {
        Pool pool(42, 0.001);
        const auto &a = f.first;
        const auto &n = f.second;
        const auto initial = boundary(a);
        const auto moving = boundary(n);
        const auto old = pool.reserve(a, identity(a)).value();
        check(pool.stage(old, 0) == Status::Ok && pool.stage(old, 0) == Status::Duplicate, "duplicate stage");
        check(pool.stage(old, size(a)) == Status::Invalid && pool.commit(old, f.planner) == Status::Incomplete,
            "missing alternative");
        check(!pool.admit(initial) && !pool.ready() && !pool.chunk(old, 0) && !pool.returned(old), "partial visibility");
        check(pool.reserve(n, identity(n)).error().status == Status::Busy, "single writer");
        check(pool.cancel(old) == Status::Ok && pool.returned(old), "local cancellation");
        const auto h = submit(pool, a, f.planner);
        check(h.slot == old.slot && h.generation > old.generation, "generation reuse");
        check(pool.stage(old, 1) == Status::Stale && pool.commit(old, f.planner) == Status::Stale
            && pool.cancel(h) == Status::Stale && pool.commit(h, f.planner) == Status::Stale, "late writer");
        check(pool.admit(initial) == Status::Ok && pool.ready() == h && !pool.chunk(h, 0), "ready is private");
        check(pool.reserve(n, identity(n)).error().status == Status::Busy, "speculation before activation");
        check(pool.activate(h, initial) == Status::Ok && !pool.ready() && pool.active(h) && !pool.active(h)->terminal(), "active");
        check(pool.chunk(h, size(a) - 1)->id == a->window->alternative->chunks.back().id
            && !pool.chunk(h, size(a)) && !pool.chunk(old, 0), "alternative residency");
        const auto next = submit(pool, n, f.planner);
        check(next.slot != h.slot && pool.admit(moving) == Status::Ok, "successor residency");
        check(pool.activate(next, moving) == Status::Busy, "one active reader");
        check(pool.retire(h, {1, 2, 0.5}) && !pool.retire(h, {}) && !pool.chunk(h, 0), "single return");
        check(pool.activate(next, moving) == Status::Ok && pool.active(next)->id.window == n->window->id, "successor promotion");
        pool.closeWriter();
        pool.drainAfterWriterClosed({});
        check(pool.returned(h) && pool.returned(next) && !pool.returned(old), "returns with blocked drain");
        reply(pool, h, Status::Ok, a);
        reply(pool, h, Status::Activated, a);
        reply(pool, next, Status::Ok, n);
        Pool::Disposition result;
        std::shared_ptr<const PlannedExecution> associations;
        check(pool.poll(result, associations) && associations == a && result.status == Status::Retired
            && result.cursor.parameter == 0.5, "retirement cursor");
        reply(pool, next, Status::Activated, n);
        reply(pool, next, Status::Retired, n);
        check(!pool.poll(result, associations) && pool.reserve(a, identity(a)).error().status == Status::Closed,
            "sealed pool");
    }

    void rejection(const Fixture &f) {
        const auto &a = f.first;
        for (const auto reason : {Status::Stale, Status::Discontinuity, Status::ProtocolFault}) {
            Pool pool(1, 0.001);
            const auto h = submit(pool, a, f.planner);
            auto b = boundary(a);
            if (reason == Status::Stale) {
                ++b.demand.epoch;
            } else if (reason == Status::Discontinuity) {
                b.state.position.x += 1e-6;
            } else if (reason == Status::ProtocolFault) {
                ++b.branch;
            }
            check(pool.admit(b) == reason && pool.returned(h) && !pool.revoke(h), "rejection return");
            reply(pool, h, reason, a);
            check(pool.reserve(a, identity(a)).error().status == Status::Stale, "submission replay");
        }
        for (unsigned phase = 0; phase < 3; ++phase) {
            Pool pool(7, 0.001);
            const auto h = pool.reserve(a, identity(a)).value();
            for (unsigned i = 0; i < size(a); ++i) {
                check(pool.stage(h, i) == Status::Ok, "stage for shutdown");
            }
            if (phase > 0) {
                check(pool.commit(h, f.planner) == Status::Ok, "commit for shutdown");
            }
            if (phase == 2) {
                check(pool.admit(boundary(a)) == Status::Ok, "ready for shutdown");
            }
            pool.closeWriter();
            pool.drainAfterWriterClosed({});
            pool.drainAfterWriterClosed({});
            check(pool.returned(h) && !pool.revoke(h), "shutdown return");
            if (phase == 2) {
                reply(pool, h, Status::Ok, a);
            }
            if (phase > 0) {
                reply(pool, h, Status::Revoked, a);
            }
        }
    }

    // Constant polynomials isolate resource accounting from geometry search.
    Plan packets(const Fixture &f, const unsigned count, const unsigned markers) {
        auto plan = std::make_shared<PlannedExecution>(*f.first);
        plan->window->alternative.reset();
        plan->window->normalExit = {};
        plan->window->entry = {};
        plan->window->chainEnded = true;
        plan->items.clear();
        plan->inputs.assign(markers, f.first->inputs.front());
        plan->activations.clear();
        plan->items.reserve(count);
        for (unsigned i = 0; i < count; ++i) {
            auto &chunk = std::get<PlanChunk>(plan->items.emplace_back());
            chunk.epoch = 1;
            chunk.id = chunk.branch = i + 1;
            chunk.predecessorBranch = i;
            chunk.stopTailPolicy = i + 1 == count ? StopTailPolicy::StopAllowed : StopTailPolicy::ContinuationRequired;
            AxisPolynomialSpan interval{.id = i + 1, .degree = ExecutionPolynomialDegree::Quintic,
                .duration = 1, .inverseDuration = 1, .inverseDurationSquared = 1, .inverseDurationCubed = 1};
            chunk.normalMotion.push(interval);
            interval.degree = ExecutionPolynomialDegree::Cubic;
            interval.id += count;
            chunk.stopTail.push(interval);
            for (unsigned j = markers * i / count; j < markers * (i + 1) / count; ++j) {
                check(chunk.markers.push({j + 1, 0, 0}), "marker fixture");
                plan->activations.push_back({j, i + 1, i, j + 1, 0});
            }
        }

        return plan;
    }

    void capacity(const Fixture &f) {
        Pool pool(1, 0.001);
        const auto large = packets(f, 41, 0);
        const auto failure = pool.reserve(large, identity(large)).error();
        check(failure.status == Status::ChunkCapacity && failure.required == 41 && failure.allowed == 40, "chunk limit");
        const auto dense = packets(f, 33, 4097);
        check(pool.reserve(dense, identity(dense)).error().status == Status::MarkerCapacity, "marker limit");
        const auto terminal = packets(f, 33, 2100);
        const auto h = submit(pool, terminal, f.planner);
        auto b = boundary(terminal);
        b.occupied = 5928;
        check(pool.admit(b) == Status::Ok && pool.revoke(h), "exact event fit");
        Pool blocked(2, 0.001);
        const auto other = submit(blocked, terminal, f.planner);
        ++b.occupied;
        check(blocked.admit(b) == Status::EventPressure && !blocked.returned(other), "one over event budget");
        --b.occupied;
        check(blocked.admit(b) == Status::Ok && blocked.revoke(other) && blocked.returned(other), "deferred progress");
        Pool shortPackets(3, 10);
        const auto rejected = submit(shortPackets, packets(f, 9, 0), f.planner, Status::WorkCapacity);
        check(shortPackets.cancel(rejected) == Status::Ok, "work overflow cancellation");
        check(!Pool::Work{65}.fits() && !Pool::Work{1, 9}.fits() && !Pool::Work{1, 0, 257}.fits()
            && !Pool::Work{1, 0, 0, 33}.fits(), "work limits");
    }

    void delayed(const Fixture &f) {
        Pool pool(1, 0.001);
        const auto a = submit(pool, f.first, f.planner);
        const auto initial = boundary(f.first);
        check(pool.admit(initial) == Status::Ok && pool.activate(a, initial) == Status::Ok, "initial ownership");
        const auto n = submit(pool, f.second, f.planner);
        auto moving = boundary(f.second);
        const auto *d = pool.active(a);
        moving.occupied = Pool::ROUTE_EVENTS - d->normal.events() - d->alternative.events() - 1;
        check(pool.admit(moving) == Status::EventPressure && !pool.returned(n), "joint event budget");
        moving.entry = Entry::Restart;
        check(pool.admit(moving) == Status::Stale && pool.returned(n), "late moving commit");
        check(pool.retire(a, {}) && pool.returned(a), "active return behind blocked replies");

        const auto fresh = packets(f, 1, 0);
        fresh->window->epoch = 2;
        std::get<PlanChunk>(fresh->items.front()).epoch = 2;
        check(pool.reserve(fresh, identity(fresh)).error().status == Status::Busy, "reply tickets exhausted");
        reply(pool, a, Status::Ok, f.first);
        reply(pool, a, Status::Activated, f.first);
        reply(pool, n, Status::Stale, f.second);
        const auto writing = pool.reserve(fresh, identity(fresh)).value();
        check(writing.slot == a.slot && pool.cancel(writing) == Status::Ok, "reuse before old disposition");
        const auto retry = submit(pool, fresh, f.planner);
        check(pool.stage(writing, 0) == Status::Stale && !pool.retire(a, {}), "delayed access");
        reply(pool, a, Status::Retired, f.first);
        check(pool.admit(boundary(fresh)) == Status::Ok && pool.revoke(retry), "retry ownership");
    }

    void malformed(const Fixture &f) {
        Pool pool(1, 0.001);
        for (unsigned i = 0; i < 8; ++i) {
            const auto plan = std::make_shared<PlannedExecution>(*f.first);
            auto &stop = plan->window->alternative->chunks.front();
            switch (i) {
                case 0: stop.stopTail.size = 0; break;
                case 1: stop.normalMotion[0].duration = 0; break;
                case 2: ++stop.predecessorBranch; break;
                case 3: stop.stopTail[0].origin.x += 0.1; break;
                case 4: ++plan->activations.front().marker; break;
                case 5: stop.normalMotion[0].id = stop.stopTail[0].id; break;
                case 6: stop.events.push({0, SpindleEvent{}}); break;
                case 7: stop.normalMotion.size = MAX_NORMAL_SPANS_PER_CHUNK + 1; break;
            }
            const auto h = submit(pool, plan, f.planner, Status::Invalid);
            check(!pool.admit(boundary(plan)) && pool.cancel(h) == Status::Ok, "malformed route escaped");
        }
        const auto residual = packets(f, 1, 0);
        std::get<PlanChunk>(residual->items.front()).normalMotion[0].coefficients[0].x = 1e-8;
        const auto h = submit(pool, residual, f.planner, Status::Invalid);
        check(pool.cancel(h) == Status::Ok, "stationary residual");
    }

    void restart(const Fixture &f) {
        Pool pool(1, 0.001);
        auto plan = packets(f, 1, 0);
        plan->window->id = 19;
        const auto h = submit(pool, plan, f.planner, Status::Ok, Pool::Identity{1, 19, Entry::Restart, 17, 5});
        auto b = boundary(plan);
        b.demand.generation = 5;
        b.entry = Entry::Restart;
        b.predecessor = 17;
        check(pool.admit(b) == Status::Ok, "restart admission");
        b.demand.generation += 2;
        check(pool.activate(h, b) == Status::Stale && pool.returned(h), "coalesced demand change");
    }

    void reuse(const Fixture &f) {
        Pool pool(4, 0.001);
        constexpr unsigned iterations = 2000;
        const auto source = packets(f, 1, 1);
        std::jthread consumer([&] {
            auto b = boundary(source);
            for (unsigned i = 1; i <= iterations; ++i) {
                b.demand.epoch = i;
                std::optional<Status> status;
                while (!(status = pool.admit(b))) {
                    std::this_thread::yield();
                }
                check(*status == Status::Ok, "concurrent admission");
                const auto h = pool.ready().value();
                check(h.session == 4 && h.generation == i, "published generation");
                check(pool.revoke(h) && !pool.revoke(h), "duplicate revoke");
            }
        });
        for (unsigned i = 1; i <= iterations; ++i) {
            auto plan = std::make_shared<PlannedExecution>(*source);
            plan->window->epoch = i;
            std::get<PlanChunk>(plan->items.front()).epoch = i;
            const auto h = submit(pool, plan, f.planner);
            while (!pool.returned(h)) {
                std::this_thread::yield();
            }
            reply(pool, h, Status::Ok, plan);
            reply(pool, h, Status::Revoked, plan);
        }
    }
}

int main() {
    try {
        const Fixture fixture;
        ownership(fixture);
        rejection(fixture);
        capacity(fixture);
        delayed(fixture);
        malformed(fixture);
        restart(fixture);
        reuse(fixture);
        std::cout << "Chunk " << sizeof(PlanChunk) << ", descriptor " << sizeof(Pool::Descriptor)
            << ", slot " << Pool::slotBytes() << ", handle " << sizeof(Pool::Handle) << ", disposition " << sizeof(Pool::Disposition) << '\n';
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';

        return 1;
    }

    return 0;
}
