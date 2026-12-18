// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// Optional physical parameter (House Rule, 2026-12-08)
//
// Separates explicit enable state from a physical quantity so 0 is never
// overloaded to mean "disabled" or "skip".
// JSF AV 103 constraint: T must be a non-bool arithmetic type.
//============================================================================
#ifndef ROCKETCHIP_OPTIONAL_PARAM_H
#define ROCKETCHIP_OPTIONAL_PARAM_H

#include <type_traits>

namespace rc {

template <typename T>
struct OptionalParam {
    static_assert(std::is_arithmetic_v<T> && !std::is_same_v<T, bool>,
                  "OptionalParam<T> requires a non-bool arithmetic type");
    bool enabled;
    T value;
};

} // namespace rc

#endif // ROCKETCHIP_OPTIONAL_PARAM_H
