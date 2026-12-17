#pragma once

// One producer and one session thread write separate logs. Compare after join.
#include <cstdint>
#include <print>
#include <vector>
#include <stdexcept>

namespace validation {
    using Id = std::uint64_t;
    struct Closure {
        Id block;
        Id through;
    };

    struct Activation {
        Id command;
        Id block;
        Id through;
    };

    constexpr Id limit = 1500000;

    template<typename Record>
    void append(std::vector<Record> &log, Record value) {
        if (log.size() >= limit) {
            throw std::overflow_error("validation log overflow");
        }
        log.push_back(value);
    }

    struct Source {
        std::vector<Id> stack;
        std::vector<Id> owners;
        std::vector<Closure> closures;
        bool invalid = false;

        void lifecycle(Id id, bool entered) {
            if (entered) {
                append(stack, id);
            } else if (stack.empty() || stack.back() != id) {
                invalid = true;
            } else {
                stack.pop_back();
                append(closures, {id, owners.size()});
            }
        }

        void command(Id id) {
            append(owners, stack.empty() ? 0 : stack.back());
            invalid |= owners.size() != id;
        }
    };

    struct Execution {
        std::vector<Activation> hits;
        std::vector<Closure> closures;
        Id through = 0;
        bool invalid = false;

        void activate(Id command, const auto &presentation) {
            const auto &blocks = presentation.activeBlocks;
            append(hits, {command, blocks.empty() ? 0 : blocks.back().id, through});
        }

        void complete(Id command) {
            invalid |= command <= through || command > hits.size();
            through = command;
        }
    };

    inline thread_local Id published = 0;
    inline Source source;
    inline Execution execution;
    inline bool verify() {
        const auto &s = source;
        const auto &e = execution;
        bool valid = !s.invalid && s.stack.empty() && !e.invalid && e.through == s.owners.size()
            && e.hits.size() == s.owners.size() && s.closures.size() == e.closures.size();
        for (Id i = 0; i < e.hits.size() && i < s.owners.size(); ++i) {
            const auto &hit = e.hits[i];
            if (hit.command != i + 1 || hit.block != s.owners[i] || hit.through > i) {
                std::println(stderr, "activation {} expected block {} got {} block {} through {}", i + 1,
                    s.owners[i], hit.command, hit.block, hit.through);
                valid = false;
                break;
            }
        }
        for (Id i = 0; i < e.closures.size() && i < s.closures.size(); ++i) {
            const auto &expected = s.closures[i];
            const auto &actual = e.closures[i];
            if (actual.block != expected.block || actual.through < expected.through) {
                std::println(stderr, "closure {} expected block {} after {} got {} after {}", i,
                    expected.block, expected.through, actual.block, actual.through);
                valid = false;
                break;
            }
        }
        std::println("METRIC expected={} hits={} through={} closures={} oracle={}",
            s.owners.size(), e.hits.size(), e.through, s.closures.size(), valid);

        return valid;
    }
}
