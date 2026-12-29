#pragma once

#include "./query.h"
#include "./environment.h"

NAGISA_BUILD_LIB_DETAIL_BEGIN

namespace txrx
{
// ----------------------------------------------------------------------------
// 标准需求查询（作用于 receiver env：require_*(rcvr_env)）
// ----------------------------------------------------------------------------

// intact：数据包保持完整未损坏（默认：false）
struct require_intact_t : requirement_query<require_intact_t, bool_property_policy> {};
inline constexpr require_intact_t require_intact{};

// ordered：数据包按发送顺序到达（默认：false）
struct require_ordered_t : requirement_query<require_ordered_t, bool_property_policy> {};
inline constexpr require_ordered_t require_ordered{};

// localized：单次底层错误最多放大到多少个包；0 表示无界（默认：0）
struct require_localized_t : requirement_query<require_localized_t, upper_bound_property_policy<::std::size_t>> {};
inline constexpr require_localized_t require_localized{};

// gapless：数据包不丢失（默认：false）
struct require_gapless_t : requirement_query<require_gapless_t, bool_property_policy> {};
inline constexpr require_gapless_t require_gapless{};

// authentic：不会收到伪造或噪声包（默认：false）
struct require_authentic_t : requirement_query<require_authentic_t, bool_property_policy> {};
inline constexpr require_authentic_t require_authentic{};

// unique：数据包不重复（默认：false）
struct require_unique_t : requirement_query<require_unique_t, bool_property_policy> {};
inline constexpr require_unique_t require_unique{};

// ----------------------------------------------------------------------------
// 标准能力查询（作用于 sender attrs：get_*(attrs) 或 get_*(attrs, rcvr_env)）
// 单参返回底层无条件能力；双参返回结合下游需求后的最终能力。
// ----------------------------------------------------------------------------

struct get_intact_t : capability_query<get_intact_t, require_intact_t> {};
inline constexpr get_intact_t get_intact{};

struct get_ordered_t : capability_query<get_ordered_t, require_ordered_t> {};
inline constexpr get_ordered_t get_ordered{};

struct get_localized_t : capability_query<get_localized_t, require_localized_t> {};
inline constexpr get_localized_t get_localized{};

struct get_gapless_t : capability_query<get_gapless_t, require_gapless_t> {};
inline constexpr get_gapless_t get_gapless{};

struct get_authentic_t : capability_query<get_authentic_t, require_authentic_t> {};
inline constexpr get_authentic_t get_authentic{};

struct get_unique_t : capability_query<get_unique_t, require_unique_t> {};
inline constexpr get_unique_t get_unique{};

// 标准 6 项能力查询列表（唯一列举处）。
using all_capabilities = property_list<
	get_intact_t,
	get_ordered_t,
	get_localized_t,
	get_gapless_t,
	get_authentic_t,
	get_unique_t>;

template <class Attrs, class RcvrEnv, is_property_list PropList = all_capabilities>
[[nodiscard]] consteval auto satisfies_all() noexcept -> bool
{
	return satisfies_all_in<PropList, Attrs, RcvrEnv>();
}

template <class Attrs, class RcvrEnv, is_property_list PropList = all_capabilities>
consteval void check_requirements() noexcept
{
	check_requirements_in<PropList, Attrs, RcvrEnv>();
}
} // namespace txrx

NAGISA_BUILD_LIB_DETAIL_END
