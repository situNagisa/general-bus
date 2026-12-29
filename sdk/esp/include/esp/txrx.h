#pragma once

#include "./_txrx/query.h"
#include "./_txrx/properties.h"
#include "./_txrx/lazy_provide.h"

#include "./environment.h"

NAGISA_BUILD_LIB_BEGIN

namespace txrx
{
// 属性策略与泛化查询/列表原语
using details::txrx::property_policy;
using details::txrx::bool_property_policy;
using details::txrx::upper_bound_property_policy;
using details::txrx::requirement_query;
using details::txrx::capability_query;
using details::txrx::is_requirement_query;
using details::txrx::is_capability_query;
using details::txrx::property_list;
using details::txrx::is_property_list;

// 标准需求查询
using details::txrx::require_intact_t;
using details::txrx::require_intact;
using details::txrx::require_ordered_t;
using details::txrx::require_ordered;
using details::txrx::require_localized_t;
using details::txrx::require_localized;
using details::txrx::require_gapless_t;
using details::txrx::require_gapless;
using details::txrx::require_authentic_t;
using details::txrx::require_authentic;
using details::txrx::require_unique_t;
using details::txrx::require_unique;

// 标准能力查询
using details::txrx::get_intact_t;
using details::txrx::get_intact;
using details::txrx::get_ordered_t;
using details::txrx::get_ordered;
using details::txrx::get_localized_t;
using details::txrx::get_localized;
using details::txrx::get_gapless_t;
using details::txrx::get_gapless;
using details::txrx::get_authentic_t;
using details::txrx::get_authentic;
using details::txrx::get_unique_t;
using details::txrx::get_unique;

// 属性列表、代数与契约检查
using details::txrx::all_capabilities;
using details::txrx::satisfies_value;
using details::txrx::merge_requirement_value;
using details::txrx::intersect_capability_value;
using details::txrx::satisfies_all_in;
using details::txrx::check_requirements_in;
using details::txrx::satisfies_all;
using details::txrx::check_requirements;

// 多层惰性能力组合
using details::txrx::lazy_provide_t;
using details::txrx::lazy_provide;
} // namespace txrx

NAGISA_BUILD_LIB_END

#include <nagisa/build_lib/destruct.h>
