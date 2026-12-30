// From FUEL (https://github.com/HKUST-Aerial-Robotics/FUEL), commit 662dd23c7b52b258d3c4a0155ff6632118e8984f,
// unchanged. GPL-3.0: see LICENSE and README.md in vendor/fuel.
#ifndef _MATRIX_HASH_H
#define _MATRIX_HASH_H

template <typename T>
struct matrix_hash : std::unary_function<T, size_t> {
  std::size_t operator()(T const& matrix) const {
    size_t seed = 0;
    for (size_t i = 0; i < matrix.size(); ++i) {
      auto elem = *(matrix.data() + i);
      seed ^= std::hash<typename T::Scalar>()(elem) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    }
    return seed;
  }
};

#endif