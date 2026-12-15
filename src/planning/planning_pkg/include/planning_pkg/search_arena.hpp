// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef PLANNING_PKG__SEARCH_ARENA_HPP_
#define PLANNING_PKG__SEARCH_ARENA_HPP_

#include <algorithm>
#include <cstdint>
#include <functional>
#include <limits>
#include <vector>

namespace planning_pkg
{

/// Flat cache-friendly SoA search arena with O(1) generation-counter resets (zero per-plan heap churn).
class PlannerSearchArena
{
public:
  struct NodeEntry
  {
    float f;
    int32_t idx;
    bool operator>(const NodeEntry & o) const {return f > o.f;}
  };

  void beginSearch(int n_cells)
  {
    const size_t need = static_cast<size_t>(n_cells);
    if (g_score_.size() < need) {
      g_score_.resize(need);
      node_z_.resize(need);
      parent_.resize(need);
      open_gen_.assign(need, 0U);
      closed_gen_.assign(need, 0U);
    }
    gen_id_++;
    if (gen_id_ == 0U) {
      std::fill(open_gen_.begin(), open_gen_.end(), 0U);
      std::fill(closed_gen_.begin(), closed_gen_.end(), 0U);
      gen_id_ = 1U;
    }
    heap_buf_.clear();
  }

  bool isClosed(int idx) const {return closed_gen_[static_cast<size_t>(idx)] == gen_id_;}
  void setClosed(int idx) {closed_gen_[static_cast<size_t>(idx)] = gen_id_;}

  float getG(int idx) const
  {
    const size_t u = static_cast<size_t>(idx);
    return (open_gen_[u] == gen_id_) ? g_score_[u] : std::numeric_limits<float>::infinity();
  }

  float getZ(int idx) const {return node_z_[static_cast<size_t>(idx)];}

  int32_t getParent(int idx) const
  {
    const size_t u = static_cast<size_t>(idx);
    return (open_gen_[u] == gen_id_) ? parent_[u] : -1;
  }

  void setNode(int idx, float g_val, float z_val, int32_t par)
  {
    const size_t u = static_cast<size_t>(idx);
    open_gen_[u] = gen_id_;
    g_score_[u] = g_val;
    node_z_[u] = z_val;
    parent_[u] = par;
  }

  bool empty() const {return heap_buf_.empty();}

  void pushOpen(float f, int32_t idx)
  {
    heap_buf_.push_back({f, idx});
    std::push_heap(heap_buf_.begin(), heap_buf_.end(), std::greater<NodeEntry>{});
  }

  NodeEntry popOpen()
  {
    std::pop_heap(heap_buf_.begin(), heap_buf_.end(), std::greater<NodeEntry>{});
    const NodeEntry top = heap_buf_.back();
    heap_buf_.pop_back();
    return top;
  }

private:
  std::vector<float> g_score_;
  std::vector<float> node_z_;
  std::vector<int32_t> parent_;
  std::vector<uint32_t> open_gen_;
  std::vector<uint32_t> closed_gen_;
  std::vector<NodeEntry> heap_buf_;
  uint32_t gen_id_ = 1U;
};

}  // namespace planning_pkg

#endif  // PLANNING_PKG__SEARCH_ARENA_HPP_
