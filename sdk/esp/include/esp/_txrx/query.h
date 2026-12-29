#pragma once

#include "./environment.h"

NAGISA_BUILD_LIB_DETAIL_BEGIN

namespace txrx
{
template <class...>
inline constexpr bool always_false = false;

template <class From, class To>
using copy_cvref_t = write_attr_detail::copy_cvref_t<From, To>;

template <class First, class...>
struct first_type
{
	using type = First;
};

template <class T, class ValueType>
concept constant_wrapper_of = requires {
	{ T::value };
	requires ::std::same_as<::std::remove_cvref_t<decltype(T::value)>, ValueType>;
	typename ::std::integral_constant<ValueType, T::value>;
};

template <class Env, class Query>
concept has_query_member = requires(Env const& env, Query query) {
	env.query(query);
};

template <class Env, class Query>
concept has_static_query = requires(Query query) {
	::std::remove_cvref_t<Env>::query(query);
};

template <class Attrs, class Query, class RcvrEnv>
concept has_query_member_2 = requires(Attrs const& attrs, Query query, RcvrEnv const& env) {
	attrs.query(query, env);
};

template <class T, class Query, class... Args>
concept queryable_with = write_attr_detail::queryable_with<T, Query, Args...>;

// ============================================================================
// 属性代数策略：将值的满足关系与需求合并逻辑从具体属性名解耦。
// ============================================================================

template <class Policy>
concept property_policy = requires(
	typename Policy::value_type cap,
	typename Policy::value_type req) {
	typename Policy::value_type;
	{ Policy::default_value } -> ::std::convertible_to<typename Policy::value_type>;
	{ Policy::satisfies(cap, req) } noexcept -> ::std::same_as<bool>;
	{ Policy::merge_requirement(cap, req) } noexcept -> ::std::same_as<typename Policy::value_type>;
	{ Policy::intersect_capability(cap, req) } noexcept -> ::std::same_as<typename Policy::value_type>;
};

// 布尔单调属性策略：需求为 true 时能力必须为 true；合并需求取逻辑或；能力交集取逻辑与。
struct bool_property_policy
{
	using value_type = bool;
	static constexpr bool default_value = false;

	[[nodiscard]] static consteval auto satisfies(bool cap, bool req) noexcept -> bool
	{
		return !req || cap;
	}

	[[nodiscard]] static consteval auto merge_requirement(bool a, bool b) noexcept -> bool
	{
		return a || b;
	}

	[[nodiscard]] static consteval auto intersect_capability(bool a, bool b) noexcept -> bool
	{
		return a && b;
	}
};

// 上界约束属性策略：0 表示无界/不限制；非 0 要求能力非 0 且不超过需求；合并需求取更紧上界；能力交集取更松上界。
template <class T = ::std::size_t>
struct upper_bound_property_policy
{
	using value_type = T;
	static constexpr T default_value = 0;

	[[nodiscard]] static consteval auto satisfies(T cap, T req) noexcept -> bool
	{
		return req == 0 || (cap != 0 && cap <= req);
	}

	[[nodiscard]] static consteval auto merge_requirement(T a, T b) noexcept -> T
	{
		return a == 0 ? b : (b == 0 ? a : (a < b ? a : b));
	}

	[[nodiscard]] static consteval auto intersect_capability(T a, T b) noexcept -> T
	{
		return (a == 0 || b == 0) ? 0 : (a > b ? a : b);
	}
};

static_assert(property_policy<bool_property_policy>);
static_assert(property_policy<upper_bound_property_policy<::std::size_t>>);

// ============================================================================
// 分离的需求查询（作用于 receiver env）与能力查询（作用于 sender attrs）
// ============================================================================

template <class Derived, property_policy Policy>
struct requirement_query
{
	using policy_type = Policy;
	using value_type = typename Policy::value_type;
	static constexpr value_type default_value = Policy::default_value;

	template <class Env>
		requires has_query_member<Env, Derived>
			&& constant_wrapper_of<
				::std::remove_cvref_t<decltype(::std::declval<Env const&>().query(Derived{}))>,
				value_type>
	[[nodiscard]] static constexpr auto operator()(Env const&) noexcept
	{
		using result_t = ::std::remove_cvref_t<decltype(::std::declval<Env const&>().query(Derived{}))>;
		return ::std::integral_constant<value_type, result_t::value>{};
	}

	template <class Env>
		requires has_static_query<Env, Derived>
			&& (!constant_wrapper_of<
				::std::remove_cvref_t<decltype(::std::remove_cvref_t<Env>::query(Derived{}))>,
				value_type>)
			&& ::std::same_as<
				::std::remove_cvref_t<decltype(::std::remove_cvref_t<Env>::query(Derived{}))>,
				value_type>
	[[nodiscard]] static constexpr auto operator()(Env const&) noexcept
	{
		constexpr value_type v = ::std::remove_cvref_t<Env>::query(Derived{});
		return ::std::integral_constant<value_type, v>{};
	}

	template <class Env>
		requires (!has_query_member<Env, Derived>)
	[[nodiscard]] static constexpr auto operator()(Env const&) noexcept
	{
		return ::std::integral_constant<value_type, default_value>{};
	}

	[[nodiscard]] static constexpr auto operator()() noexcept
	{
		return ::stdexec::read_env(Derived{});
	}

	[[nodiscard]] static consteval auto query(::stdexec::forwarding_query_t) noexcept -> bool
	{
		return true;
	}
};

template <class Derived, class ReqQuery, property_policy Policy = typename ReqQuery::policy_type>
struct capability_query
{
	using requirement_type = ReqQuery;
	using policy_type = Policy;
	using value_type = typename Policy::value_type;
	static constexpr value_type default_value = Policy::default_value;

	// 单参查询：返回 sender 的无条件底层能力。
	template <class Attrs>
		requires has_query_member<Attrs, Derived>
			&& constant_wrapper_of<
				::std::remove_cvref_t<decltype(::std::declval<Attrs const&>().query(Derived{}))>,
				value_type>
	[[nodiscard]] static constexpr auto operator()(Attrs const&) noexcept
	{
		using result_t = ::std::remove_cvref_t<decltype(::std::declval<Attrs const&>().query(Derived{}))>;
		return ::std::integral_constant<value_type, result_t::value>{};
	}

	template <class Attrs>
		requires has_static_query<Attrs, Derived>
			&& (!constant_wrapper_of<
				::std::remove_cvref_t<decltype(::std::remove_cvref_t<Attrs>::query(Derived{}))>,
				value_type>)
			&& ::std::same_as<
				::std::remove_cvref_t<decltype(::std::remove_cvref_t<Attrs>::query(Derived{}))>,
				value_type>
	[[nodiscard]] static constexpr auto operator()(Attrs const&) noexcept
	{
		constexpr value_type v = ::std::remove_cvref_t<Attrs>::query(Derived{});
		return ::std::integral_constant<value_type, v>{};
	}

	template <class Attrs>
		requires (!has_query_member<Attrs, Derived>)
	[[nodiscard]] static constexpr auto operator()(Attrs const&) noexcept
	{
		return ::std::integral_constant<value_type, default_value>{};
	}

	// 双参查询：返回在给定下游 receiver env 下的最终能力（未实现双参时回退到单参）。
	template <class Attrs, class RcvrEnv>
		requires has_query_member_2<Attrs, Derived, RcvrEnv>
			&& constant_wrapper_of<
				::std::remove_cvref_t<decltype(::std::declval<Attrs const&>().query(Derived{}, ::std::declval<RcvrEnv const&>()))>,
				value_type>
	[[nodiscard]] static constexpr auto operator()(Attrs const&, RcvrEnv const&) noexcept
	{
		using result_t = ::std::remove_cvref_t<
			decltype(::std::declval<Attrs const&>().query(Derived{}, ::std::declval<RcvrEnv const&>()))>;
		return ::std::integral_constant<value_type, result_t::value>{};
	}

	template <class Attrs, class RcvrEnv>
		requires (!has_query_member_2<Attrs, Derived, RcvrEnv>)
	[[nodiscard]] static constexpr auto operator()(Attrs const& attrs, RcvrEnv const&) noexcept
	{
		return operator()(attrs);
	}

	[[nodiscard]] static consteval auto query(::stdexec::forwarding_query_t) noexcept -> bool
	{
		return true;
	}
};

template <class Q>
concept is_requirement_query = ::std::derived_from<
	::std::remove_cvref_t<Q>,
	requirement_query<
		::std::remove_cvref_t<Q>,
		typename ::std::remove_cvref_t<Q>::policy_type>>;

template <class Q>
concept is_capability_query = ::std::derived_from<
	::std::remove_cvref_t<Q>,
	capability_query<
		::std::remove_cvref_t<Q>,
		typename ::std::remove_cvref_t<Q>::requirement_type,
		typename ::std::remove_cvref_t<Q>::policy_type>>;

// 能力查询类型列表，用于折叠驱动所有契约检查与依赖变换，消除硬编码重复。
template <is_capability_query... CapQueries>
struct property_list {};

template <class T>
struct is_property_list_impl : ::std::false_type {};

template <is_capability_query... CapQueries>
struct is_property_list_impl<property_list<CapQueries...>> : ::std::true_type {};

template <class T>
concept is_property_list = is_property_list_impl<::std::remove_cvref_t<T>>::value;

// ============================================================================
// 泛化属性代数与契约校验
// ============================================================================

template <is_capability_query CapQuery>
[[nodiscard]] consteval auto satisfies_value(
	typename CapQuery::value_type cap,
	typename CapQuery::value_type req) noexcept -> bool
{
	return CapQuery::policy_type::satisfies(cap, req);
}

template <is_requirement_query ReqQuery>
[[nodiscard]] consteval auto merge_requirement_value(
	typename ReqQuery::value_type a,
	typename ReqQuery::value_type b) noexcept -> typename ReqQuery::value_type
{
	return ReqQuery::policy_type::merge_requirement(a, b);
}

template <is_capability_query CapQuery>
[[nodiscard]] consteval auto intersect_capability_value(
	typename CapQuery::value_type a,
	typename CapQuery::value_type b) noexcept -> typename CapQuery::value_type
{
	return CapQuery::policy_type::intersect_capability(a, b);
}

template <is_requirement_query ReqQ, class Env>
consteval auto req_value() noexcept -> typename ReqQ::value_type
{
	return decltype(ReqQ{}(::std::declval<Env const&>()))::value;
}

template <is_capability_query CapQ, class Attrs, class RcvrEnv>
consteval auto cap_value() noexcept -> typename CapQ::value_type
{
	return decltype(CapQ{}(::std::declval<Attrs const&>(), ::std::declval<RcvrEnv const&>()))::value;
}

template <is_capability_query CapQ, class Attrs, class RcvrEnv>
consteval auto satisfies_one() noexcept -> bool
{
	using req_q = typename CapQ::requirement_type;
	return satisfies_value<CapQ>(cap_value<CapQ, Attrs, RcvrEnv>(), req_value<req_q, RcvrEnv>());
}

template <is_capability_query CapQ, class Attrs, class RcvrEnv>
consteval void check_one_requirement() noexcept
{
	if constexpr (!satisfies_one<CapQ, Attrs, RcvrEnv>())
		static_assert(always_false<CapQ, Attrs>, "txrx 传输能力契约未满足");
}

template <class Attrs, class RcvrEnv, is_capability_query... CapQueries>
[[nodiscard]] consteval auto satisfies_all_impl(property_list<CapQueries...>) noexcept -> bool
{
	return (true && ... && satisfies_one<CapQueries, Attrs, RcvrEnv>());
}

template <is_property_list PropList, class Attrs, class RcvrEnv>
[[nodiscard]] consteval auto satisfies_all_in() noexcept -> bool
{
	return satisfies_all_impl<Attrs, RcvrEnv>(PropList{});
}

template <class Attrs, class RcvrEnv, is_capability_query... CapQueries>
consteval void check_requirements_impl(property_list<CapQueries...>) noexcept
{
	(check_one_requirement<CapQueries, Attrs, RcvrEnv>(), ...);
}

template <is_property_list PropList, class Attrs, class RcvrEnv>
consteval void check_requirements_in() noexcept
{
	check_requirements_impl<Attrs, RcvrEnv>(PropList{});
}
} // namespace txrx

NAGISA_BUILD_LIB_DETAIL_END
