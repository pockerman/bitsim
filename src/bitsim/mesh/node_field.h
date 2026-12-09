#ifndef BITSIM_MESH_NODE_FIELD_H
#define BITSIM_MESH_NODE_FIELD_H

#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/quad_mesh.h"

#include <vector>

namespace bitsim
{
namespace mesh
{

/**
 * @class NodeField
 * @ingroup bitsim_mesh
 * @brief A value of type T on every node of a QuadMesh, indexed by node id, such as the nodal
 * values of a finite element solution.
 *
 * Like ElementField it holds the values only, not the mesh. Make it from the mesh it is on, so
 * it has one value per node. The nodes are numbered afresh when the mesh is adapted, so a
 * NodeField belongs to the mesh as it was when the field was made.
 */
template <typename T> class NodeField
{
  public:
    using value_type = T;
    using reference = typename std::vector<T>::reference;
    using const_reference = typename std::vector<T>::const_reference;

    ///
    /// @brief Every node of the mesh with the value
    ///
    explicit NodeField(const QuadMesh &mesh, const T &value = T{}) : values_(mesh.n_nodes(), value)
    {
    }

    uint_t size() const noexcept { return static_cast<uint_t>(values_.size()); }

    reference operator[](uint_t id) { return values_[id]; }
    const_reference operator[](uint_t id) const { return values_[id]; }

    /// The value at a node, checked: throws std::out_of_range for an id not in the mesh
    reference at(uint_t id) { return values_.at(id); }
    const_reference at(uint_t id) const { return values_.at(id); }

    /// Set every node to the value
    void fill(const T &value) { values_.assign(values_.size(), value); }

    /// The values, in the order of the node ids
    const std::vector<T> &values() const noexcept { return values_; }

    auto begin() noexcept { return values_.begin(); }
    auto end() noexcept { return values_.end(); }
    auto begin() const noexcept { return values_.begin(); }
    auto end() const noexcept { return values_.end(); }

  private:
    std::vector<T> values_;
};

} // namespace mesh
} // namespace bitsim

#endif // BITSIM_MESH_NODE_FIELD_H
