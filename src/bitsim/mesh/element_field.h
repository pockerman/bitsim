#ifndef BITSIM_MESH_ELEMENT_FIELD_H
#define BITSIM_MESH_ELEMENT_FIELD_H

#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/quad_mesh.h"

#include <stdexcept>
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
 *
 * When the mesh is adapted, transfer() carries the values over to the new elements: an
 * element split from another takes its value, and an element joined from four combines theirs.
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

    ///
    /// @brief The field on the mesh after an adaptation, from its values before. An element
    /// that is unchanged or was split from another takes that element's value; an element
    /// joined from four takes combine(values), the values of the four in z-order.
    ///
    /// @param map What QuadMesh::refine or QuadMesh::coarsen returned. Throws
    /// std::invalid_argument if it is from a mesh with another number of elements
    /// @param combine A callable taking a const std::vector<T> & and returning a T, for example
    /// the largest value for occupancy, or the mean for a density
    ///
    template <typename Combine>
    ElementField transfer(const ElementMap &map, const Combine &combine) const
    {
        if (map.n_old_elements != size())
        {
            throw std::invalid_argument("ElementField::transfer: the map is from another mesh");
        }
        ElementField result;
        result.values_.reserve(map.sources.size());
        std::vector<T> joined;
        for (const auto &sources : map.sources)
        {
            if (sources.size() == 1)
            {
                result.values_.push_back(values_[sources.front()]);
                continue;
            }
            joined.clear();
            for (const uint_t id : sources)
            {
                joined.push_back(values_[id]);
            }
            result.values_.push_back(combine(joined));
        }
        return result;
    }

    ///
    /// @brief transfer() after refinement, which joins no elements. Throws std::invalid_argument
    /// if the map joined any
    ///
    ElementField transfer(const ElementMap &map) const
    {
        return transfer(map,
                        [](const std::vector<T> &) -> T {
                            throw std::invalid_argument(
                                "ElementField::transfer: elements were joined; give combine");
                        });
    }

    auto begin() noexcept { return values_.begin(); }
    auto end() noexcept { return values_.end(); }
    auto begin() const noexcept { return values_.begin(); }
    auto end() const noexcept { return values_.end(); }

  private:
    ElementField() = default;

    std::vector<T> values_;
};

} // namespace mesh
} // namespace bitsim

#endif // BITSIM_MESH_ELEMENT_FIELD_H
