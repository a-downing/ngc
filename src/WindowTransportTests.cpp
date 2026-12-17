#include <cstdlib>
#include <iostream>
#include <memory>
#include <string_view>

#include "machine/IpcExecutorBridge.h"
#include "machine/TrajectoryPlanner.h"
#include "machine/WindowFrontendBackend.h"
#include "machine/WindowPeerBridge.h"

namespace {
    using namespace ngc::window_transport;
    using Status = Pool::Status;

    void require(bool condition, const char *message) {
        if (!condition) {
            std::cerr << message << '\n';
            std::exit(EXIT_FAILURE);
        }
    }

    template<typename T>
    void localSize(std::string_view name) {
        std::cout << name << ',' << sizeof(T) << ',' << alignof(T) << ",,,,\n";
    }

    void layout() {
        using namespace ngc;
        auto region = std::make_unique<IpcSharedRegion>();
        auto &r = *region;
        auto &w = r.windows;
        std::cout << "name,bytes,alignment,mapping_offset,element_bytes,allocated,usable\n";
        const auto row = [&]<typename T>(std::string_view name, const T &object) {
            std::cout << name << ',' << sizeof(T) << ',' << alignof(T) << ',';
            std::cout << reinterpret_cast<std::uintptr_t>(&object) - reinterpret_cast<std::uintptr_t>(&r);
            if constexpr (requires { object.values; }) {
                std::cout << ',' << sizeof(object.values[0]) << ',' << object.values.size() << ',' << object.values.size() - 1;
            } else if constexpr (requires { object.slots; }) {
                std::cout << ',' << sizeof(object.slots[0]) << ',' << object.slots.size() << ",1";
            } else {
                std::cout << ",,,";
            }
            std::cout << '\n';
        };

        row("IpcSharedRegion", r);
        row("stopReport", r.stopReport);
        row("emergencyStop", r.emergencyStop);
        row("demand", r.demand);
        row("executionItems", r.executionItems);
        row("controls", r.controls);
        row("events", r.events);
        row("snapshots", r.snapshots);
        row("realtimeTiming", r.realtimeTiming);
        row("capacities", r.capacities);
        row("offer", r.offer);
        row("answer", r.answer);
        row("Channels", w);
        row("requests", w.requests);
        row("replies", w.replies);
        row("uploads", w.uploads);
        row("dispositions", w.dispositions);
        row("routes", w.routes);
        row("failures", w.failures);
        row("failureReplies", w.failureReplies);
        row("fences", w.fences);
        row("windowSnapshots", w.snapshots);
        row("returns", w.returns);
        row("ReturnCell", w.returns.cells[0]);

        localSize<std::optional<FrontendBackend>>("optional_frontend");
        localSize<std::optional<PeerBridge>>("optional_peer");
        localSize<Upload>("Upload");
        localSize<FrontendBackend>("FrontendBackend");
        localSize<FrontendProxy>("FrontendProxy");
        localSize<FrontendProxy::Delivery>("Delivery");
        localSize<PeerBridge>("PeerBridge");
        localSize<Transfer>("Transfer");
        localSize<IpcExecutorBridge>("IpcExecutorBridge");
        localSize<PacketVerificationPolicy>("PacketVerificationPolicy");
    }

    void handshake() {
        Connections connections;
        const auto first = connections.issue(Mode::Shared, 0.001);
        require(!connections.issue(Mode::Shared, 0), "bad period issued");
        const auto second = connections.issue(Mode::Shared, 0.001);
        require(first && second && second->connection.session == first->connection.session + 2
            && !accepts(*first, second->connection, true), "connection lifetime reused");

        const Connection machine{17, Mode::Shared, 0.001};
        const Connection legacy{17, Mode::Legacy, 0.001};
        require(accepts({legacy}, legacy, false), "legacy refused");
        require(accepts({machine}, machine, true), "shared refused");
        require(!accepts({machine}, machine, false), "unsupported mode accepted");
        require(!accepts({legacy}, machine, true), "silent downgrade");
        require(!accepts({machine}, legacy, true), "unsolicited upgrade");
        require(!accepts({machine}, {18, Mode::Shared, 0.001}, true), "stale session");
        require(!accepts({machine}, {17, Mode::Shared, 0.002}, true), "wrong servo period");
        for (auto bad : {Connection{0, Mode::Shared, 0.001}, Connection{17, Mode::Shared, 0},
                         Connection{17, Mode::Shared, INFINITY}, Connection{17, static_cast<Mode>(9), 0.001}}) {
            require(!accepts({bad}, bad, true), "invalid connection");
        }

        for (auto member : {&Contract::abi, &Contract::bytes, &Contract::snapshot, &Contract::packet,
                            &Contract::slots, &Contract::chunks, &Contract::markers, &Contract::routeEvents}) {
            Handshake wrong{machine};
            ++(wrong.contract.*member);
            require(!accepts(wrong, machine, true), "incompatible layout");
        }
        for (unsigned i = 0; i < Contract{}.rings.size(); ++i) {
            for (unsigned field = 0; field < 2; ++field) {
                Handshake wrong{machine};
                ++wrong.contract.rings[i][field];
                require(!accepts(wrong, machine, true), "incompatible channel");
            }
        }

        Sequence generation = UINT64_MAX - 1;
        require(advance(generation) && !advance(generation) && generation == UINT64_MAX, "generation wrapped");
    }

    void upload(Channels &channels) {
        Transfer transfer(17);
        auto &returns = channels.returns;
        const Pool::Handle handle{17, 0, 1};
        const Pool::Handle next{17, 0, 2};
        require(transfer.begin(returns, handle, 1, UINT32_MAX) == Status::ChunkCapacity, "overflowing range");
        require(transfer.begin(returns, handle, 0, 1) == Status::Invalid, "empty normal");
        require(transfer.begin(returns, {18, 0, 1}, 1, 0) == Status::Invalid, "wrong session");
        require(transfer.begin(returns, next, 1, 0) == Status::Stale, "skipped generation");
        require(transfer.begin(returns, handle, 9, 31) == Status::Ok, "reservation");
        require(transfer.begin(returns, next, 1, 0) == Status::Busy, "second upload");
        require(transfer.write(next, 0) == Status::Stale, "wrong generation");
        require(transfer.write(handle, 40) == Status::Invalid, "out of range");
        require(transfer.finish({handle, 0, false}, 0) == Status::Incomplete, "partial commit");

        auto packet = std::make_unique<Upload>();
        packet->handle = handle;
        for (unsigned batch = 0; batch < 5; ++batch) {
            for (unsigned i = 0; i < 8; ++i) {
                packet->index = 39 - (8 * batch + i);
                packet->chunk.id = packet->index + 1;
                require(ngc::ipcTryPush(channels.uploads, *packet), "premature backpressure");
            }
            require(!ngc::ipcTryPush(channels.uploads, *packet), "full ring overwritten");
            for (unsigned i = 0; i < 8; ++i) {
                require(ngc::ipcTryPop(channels.uploads, *packet), "lost upload");
                require(packet->index == 39 - (8 * batch + i) && packet->chunk.id == packet->index + 1, "packet order");
                require(transfer.write(packet->handle, packet->index) == Status::Ok, "indexed upload");
                require(transfer.write(packet->handle, packet->index) == Status::Duplicate, "duplicate write");
            }
        }

        require(transfer.finish({handle, 40, false}, 39) == Status::Busy, "commit passed pending upload");
        require(transfer.finish({handle, 40, false}, 40) == Status::Ok, "complete commit");
        require(transfer.finish({handle, 40, false}, 40) == Status::Stale, "duplicate commit");
        require(transfer.begin(returns, handle, 3, 0) == Status::Stale, "replayed reservation");
        require(returns.release(17, handle), "slot release");
        require(transfer.begin(returns, next, 3, 0) == Status::Busy, "reuse before acknowledgement");
        require(returns.acquire(17, handle), "slot acknowledgement");
        require(transfer.begin(returns, next, 3, 0) == Status::Ok, "new generation");
        require(transfer.write(handle, 0) == Status::Stale, "late write");
        require(transfer.finish({handle, 40, true}, 40) == Status::Stale, "late cancel");
        require(transfer.finish({next, 41, true}, 40) == Status::Busy, "early cancel");
        require(transfer.write(next, 0) == Status::Ok, "pending write");
        require(transfer.finish({next, 41, true}, 41) == Status::Ok, "private cancel");
        require(transfer.write(next, 1) == Status::Stale, "write after cancellation");
        require(returns.release(17, next) && returns.acquire(17, next), "cancelled return");
    }

    void delayedDrain(Channels &channels) {
        ngc::WindowEvent event{};
        for (unsigned i = 0; i < 64; ++i) {
            require(ngc::ipcTryPush(channels.routes, event), "route capacity");
        }
        require(!ngc::ipcTryPush(channels.routes, event), "route overflow");
        auto &returns = channels.returns;
        require(!returns.release(17, {18, 0, 1}) && !returns.release(17, {17, 2, 1}), "invalid return");
        for (Sequence generation = 1; generation <= 2000; ++generation) {
            for (unsigned i = 0; i < 2; ++i) {
                const Pool::Handle handle{17, i, generation};
                require(returns.release(17, handle) && !returns.release(17, handle), "duplicate release");
                require(!returns.canIssue(17, {17, i, generation + 1}), "unobserved return overwritten");
            }
            for (unsigned i = 0; i < 2; ++i) {
                const Pool::Handle handle{17, i, generation};
                require(returns.acquire(17, handle) && !returns.acquire(17, handle), "duplicate acquisition");
            }
        }

        Ordered<ngc::ExecutionEpochFence> fence{{1, 65, 2, 1}, {}};
        require(ngc::ipcTryPush(channels.fences, fence) && !ngc::ipcTryPush(channels.fences, fence), "fence capacity");
        require(ngc::ipcTryPop(channels.fences, fence), "lost fence");
        Progress drained{1, 0, 2, 1};
        while (ngc::ipcTryPop(channels.routes, event)) {
            ++drained.routes;
        }
        require(!drained.covers(fence.through), "pending bridge event ignored");
        require(ngc::ipcTryPush(channels.routes, event) && ngc::ipcTryPop(channels.routes, event), "pending event lost");
        ++drained.routes;
        require(drained.covers(fence.through), "fence unreachable");
        for (auto field : {&Progress::legacy, &Progress::routes, &Progress::dispositions, &Progress::failures}) {
            auto behind = drained;
            --(behind.*field);
            require(!behind.covers(fence.through), "early closure");
        }
    }
}

int main(int argc, char **argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--layout") {
        layout();
        return 0;
    }
    handshake();
    upload(*std::make_unique<Channels>());
    delayedDrain(*std::make_unique<Channels>());
}
