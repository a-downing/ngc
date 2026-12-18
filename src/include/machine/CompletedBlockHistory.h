#pragma once

#include <cstddef>
#include <iterator>
#include <memory>
#include <vector>

#include "evaluator/InterpreterSession.h"

namespace ngc {
    // Snapshot copies share sealed pages. Only the unfinished page is copied
    // by value, so the tracker can keep appending while readers retain history.
    class CompletedBlockHistory {
        static constexpr std::size_t PAGE_SIZE = 256;
        using Page = std::vector<BlockExecution>;

        std::vector<std::shared_ptr<const Page>> m_pages;
        Page m_tail;

    public:
        struct Iterator {
            using value_type = BlockExecution;
            using difference_type = std::ptrdiff_t;
            using iterator_category = std::forward_iterator_tag;

            const CompletedBlockHistory *history = nullptr;
            std::size_t index = 0;

            const BlockExecution &operator*() const { return (*history)[index]; }
            bool operator==(const Iterator &) const = default;

            Iterator &operator++() {
                ++index;

                return *this;
            }

            Iterator operator++(int) {
                const auto previous = *this;
                ++*this;

                return previous;
            }
        };

        Iterator begin() const { return {this, 0}; }
        Iterator end() const { return {this, size()}; }
        std::size_t size() const { return m_pages.size() * PAGE_SIZE + m_tail.size(); }
        bool empty() const { return m_pages.empty() && m_tail.empty(); }

        const BlockExecution &operator[](const std::size_t index) const {
            const auto page = index / PAGE_SIZE;
            const auto &blocks = page == m_pages.size() ? m_tail : *m_pages[page];
            return blocks[index % PAGE_SIZE];
        }

        void push_back(const BlockExecution &block) {
            if (m_tail.size() == PAGE_SIZE) {
                m_pages.push_back(std::make_shared<const Page>(std::move(m_tail)));
                m_tail.clear();
            }
            m_tail.push_back(block);
        }

        void clear() {
            m_pages.clear();
            m_tail.clear();
        }
    };
}
