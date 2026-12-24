#include "multifield.hpp"

namespace rk {

MultiField::MultiField(int rows, int cols) : rows_(rows), cols_(cols)
{
    grids_.reserve(FIELD_COUNT);
    for (int i = 0; i < FIELD_COUNT; ++i) {
        grids_.emplace_back(rows, cols);
    }
}

void MultiField::assign(const Frame& f, int samplesPerCell)
{
    long long idx = grids_[0].indexFor(f.seq, samplesPerCell);
    if (idx < 0) return;

    for (int i = 0; i < FIELD_COUNT; ++i) {
        Field field = static_cast<Field>(i);
        bool valid = false;
        double v = fieldValueOf(f, field, valid);
        grids_[static_cast<size_t>(i)].setCell(idx, v, valid);
    }
}

} // namespace rk
