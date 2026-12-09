#ifndef BITSIM_MESH_ELEMENT_FIELD_H
#define BITSIM_MESH_ELEMENT_FIELD_H

#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/quad_mesh.h"

#include <vector>

namespace bitsim
{
namespace mesh
{

/**
 * @class ElementField
 * @ingroup bitsim_mesh
 * @brief A value of type T on every element of a QuadMesh, indexed by element id.
 *
 * The field holds the values only, not the mesh, so a class that owns both a mesh and its
 * fields can be copied without the copy pointing back at the original. Make it from the mesh
 * it is on, so it has one value per element.
 */
template <typename T> class ElementField
{
  public:
    using value_type = T;
    using reference = typename std::vector<T>::reference;
    using const_reference = typename std::vector<T>::const_reference;

    ///
    /// @brief Every element of the mesh with the value
    ///
    explicit ElementField(const QuadMesh &mesh, const T &value = T{})
        : values_(mesh.n_elements(), value)
    {
    }

    uint_t size() const noexcept { return static_cast<uint_t>(values_.size()); }

    reference operator[](uint_t id) { return values_[id]; }
    const_reference operator[](uint_t id) const { return values_[id]; }

    /// The value on an element, checked: throws std::out_of_range for an id not in the mesh
    reference at(uint_t id) { return values_.at(id); }
    const_reference at(uint_t id) const { return values_.at(id); }

    /// Set every element to the value
    void fill(const T &value) { values_.assign(values_.size(), value); }

    auto begin() noexcept { return values_.begin(); }
    auto end() noexcept { return values_.end(); }
    auto begin() const noexcept { return values_.begin(); }
    auto end() const noexcept { return values_.end(); }

  private:
    std::vector<T> values_;
};

} // namespace mesh
} // namespace bitsim

#endif // BITSIM_MESH_ELEMENT_FIELD_H
