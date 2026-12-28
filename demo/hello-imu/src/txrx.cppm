module;

#include <concepts>
#include <cstddef>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>

export module imu.txrx;

namespace txrx::detail
{
template <class From, class To>
using copy_cv_t = ::std::conditional_t<
	::std::is_const_v<From>,
	::std::conditional_t<::std::is_volatile_v<From>, To const volatile, To const>,
	::std::conditional_t<::std::is_volatile_v<From>, To volatile, To>>;

template <class From, class To>
using copy_cvref_t = ::std::conditional_t<
	::std::is_lvalue_reference_v<From>,
	copy_cv_t<::std::remove_reference_t<From>, To>&,
	::std::conditional_t<
		::std::is_rvalue_reference_v<From>,
		copy_cv_t<::std::remove_reference_t<From>, To>&&,
		copy_cv_t<From, To>>>;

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
concept queryable_with = requires(T const& obj, Query q, Args&&... args) {
	obj.query(q, ::std::forward<Args>(args)...);
};

// ============================================================================
// Generic sender attribute adaptor: write_attr (mirrors stdexec::write_env)
// Independent of txrx properties; works with any sender, attribute, and query.
// ============================================================================

template <class Attr, class ChildAttr>
struct joined_attr
{
	[[no_unique_address]] Attr _attr;
	[[no_unique_address]] ChildAttr _child;

	// 1. Exact arity match on overriding attr
	template <class Query, class... Args>
		requires queryable_with<Attr, Query, Args...>
	[[nodiscard]] constexpr auto query(Query q, Args&&... args) const
		noexcept(noexcept(_attr.query(q, ::std::forward<Args>(args)...)))
		-> decltype(auto)
	{
		return _attr.query(q, ::std::forward<Args>(args)...);
	}

	// 2. Unconditional 1-arg override shadows child's multi-arg query
	template <class Query, class... Args>
		requires (sizeof...(Args) > 0)
			&& (!queryable_with<Attr, Query, Args...>)
			&& queryable_with<Attr, Query>
	[[nodiscard]] constexpr auto query(Query q, Args&&...) const
		noexcept(noexcept(_attr.query(q)))
		-> decltype(auto)
	{
		return _attr.query(q);
	}

	// 3. Fallthrough to child sender attributes
	template <class Query, class... Args>
		requires (!queryable_with<Attr, Query, Args...>)
			&& (!(sizeof...(Args) > 0 && queryable_with<Attr, Query>))
			&& queryable_with<ChildAttr, Query, Args...>
	[[nodiscard]] constexpr auto query(Query q, Args&&... args) const
		noexcept(noexcept(_child.query(q, ::std::forward<Args>(args)...)))
		-> decltype(auto)
	{
		return _child.query(q, ::std::forward<Args>(args)...);
	}
};

template <class Sender, class Attr>
struct write_attr_sender
{
	using sender_concept = ::stdexec::sender_t;

	[[no_unique_address]] Sender _sndr;
	[[no_unique_address]] Attr _attr;

	[[nodiscard]] constexpr auto get_env() const noexcept
	{
		using child_attr_t = ::std::remove_cvref_t<decltype(::stdexec::get_env(_sndr))>;
		return joined_attr<Attr, child_attr_t>{ _attr, ::stdexec::get_env(_sndr) };
	}

	template <class Self, class... Env>
	static consteval auto get_completion_signatures()
	{
		return ::stdexec::get_completion_signatures<copy_cvref_t<Self, Sender>, Env...>();
	}

	template <class Self, ::stdexec::receiver Rcvr>
	[[nodiscard]] constexpr auto connect(this Self&& self, Rcvr&& rcvr)
		noexcept(noexcept(::stdexec::connect(::std::forward_like<Self>(self._sndr), ::std::forward<Rcvr>(rcvr))))
	{
		return ::stdexec::connect(::std::forward_like<Self>(self._sndr), ::std::forward<Rcvr>(rcvr));
	}
};

template <class Attr>
struct write_attr_closure : ::stdexec::sender_adaptor_closure<write_attr_closure<Attr>>
{
	[[no_unique_address]] Attr _attr;

	template <::stdexec::sender Sender>
	[[nodiscard]] constexpr auto operator()(Sender&& sndr) const&
		noexcept(::std::is_nothrow_constructible_v<::std::remove_cvref_t<Sender>, Sender>
			&& ::std::is_nothrow_copy_constructible_v<Attr>)
	{
		return write_attr_sender<::std::remove_cvref_t<Sender>, Attr>{
			::std::forward<Sender>(sndr), _attr
		};
	}

	template <::stdexec::sender Sender>
	[[nodiscard]] constexpr auto operator()(Sender&& sndr) &&
		noexcept(::std::is_nothrow_constructible_v<::std::remove_cvref_t<Sender>, Sender>
			&& ::std::is_nothrow_move_constructible_v<Attr>)
	{
		return write_attr_sender<::std::remove_cvref_t<Sender>, Attr>{
			::std::forward<Sender>(sndr), ::std::move(_attr)
		};
	}
};

// ============================================================================
// Separated requirement queries (receiver env) vs capability queries (sender attrs)
// ============================================================================

template <class Derived, class ValueType, ValueType Default>
struct requirement_query
{
	using value_type = ValueType;
	static constexpr ValueType default_value = Default;

	template <class Env>
		requires has_query_member<Env, Derived>
			&& constant_wrapper_of<
				::std::remove_cvref_t<decltype(::std::declval<Env const&>().query(Derived{}))>,
				ValueType>
	[[nodiscard]] static constexpr auto operator()(Env const&) noexcept
	{
		using result_t = ::std::remove_cvref_t<decltype(::std::declval<Env const&>().query(Derived{}))>;
		return ::std::integral_constant<ValueType, result_t::value>{};
	}

	template <class Env>
		requires has_static_query<Env, Derived>
			&& (!constant_wrapper_of<
				::std::remove_cvref_t<decltype(::std::remove_cvref_t<Env>::query(Derived{}))>,
				ValueType>)
			&& ::std::same_as<
				::std::remove_cvref_t<decltype(::std::remove_cvref_t<Env>::query(Derived{}))>,
				ValueType>
	[[nodiscard]] static constexpr auto operator()(Env const&) noexcept
	{
		constexpr ValueType v = ::std::remove_cvref_t<Env>::query(Derived{});
		return ::std::integral_constant<ValueType, v>{};
	}

	template <class Env>
		requires (!has_query_member<Env, Derived>)
	[[nodiscard]] static constexpr auto operator()(Env const&) noexcept
	{
		return ::std::integral_constant<ValueType, Default>{};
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

template <class Derived, class ReqQuery, class ValueType, ValueType Default>
struct capability_query
{
	using requirement_type = ReqQuery;
	using value_type = ValueType;
	static constexpr ValueType default_value = Default;

	// 1-arg: unconditional underlying capability of sender attrs
	template <class Attrs>
		requires has_query_member<Attrs, Derived>
			&& constant_wrapper_of<
				::std::remove_cvref_t<decltype(::std::declval<Attrs const&>().query(Derived{}))>,
				ValueType>
	[[nodiscard]] static constexpr auto operator()(Attrs const&) noexcept
	{
		using result_t = ::std::remove_cvref_t<decltype(::std::declval<Attrs const&>().query(Derived{}))>;
		return ::std::integral_constant<ValueType, result_t::value>{};
	}

	template <class Attrs>
		requires has_static_query<Attrs, Derived>
			&& (!constant_wrapper_of<
				::std::remove_cvref_t<decltype(::std::remove_cvref_t<Attrs>::query(Derived{}))>,
				ValueType>)
			&& ::std::same_as<
				::std::remove_cvref_t<decltype(::std::remove_cvref_t<Attrs>::query(Derived{}))>,
				ValueType>
	[[nodiscard]] static constexpr auto operator()(Attrs const&) noexcept
	{
		constexpr ValueType v = ::std::remove_cvref_t<Attrs>::query(Derived{});
		return ::std::integral_constant<ValueType, v>{};
	}

	template <class Attrs>
		requires (!has_query_member<Attrs, Derived>)
	[[nodiscard]] static constexpr auto operator()(Attrs const&) noexcept
	{
		return ::std::integral_constant<ValueType, Default>{};
	}

	// 2-arg: final capability given downstream rcvr env (2-arg member -> fallback to 1-arg)
	template <class Attrs, class RcvrEnv>
		requires has_query_member_2<Attrs, Derived, RcvrEnv>
			&& constant_wrapper_of<
				::std::remove_cvref_t<decltype(::std::declval<Attrs const&>().query(Derived{}, ::std::declval<RcvrEnv const&>()))>,
				ValueType>
	[[nodiscard]] static constexpr auto operator()(Attrs const&, RcvrEnv const&) noexcept
	{
		using result_t = ::std::remove_cvref_t<
			decltype(::std::declval<Attrs const&>().query(Derived{}, ::std::declval<RcvrEnv const&>()))>;
		return ::std::integral_constant<ValueType, result_t::value>{};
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

template <class>
inline constexpr bool always_false = false;

template <class T>
struct is_capability_query_impl : ::std::false_type {};

template <class Derived, class ReqQuery, class ValueType, ValueType Default>
struct is_capability_query_impl<capability_query<Derived, ReqQuery, ValueType, Default>> : ::std::true_type {};

template <class Q>
concept is_capability_query = ::std::derived_from<
	::std::remove_cvref_t<Q>,
	capability_query<
		::std::remove_cvref_t<Q>,
		typename ::std::remove_cvref_t<Q>::requirement_type,
		typename ::std::remove_cvref_t<Q>::value_type,
		::std::remove_cvref_t<Q>::default_value>>;

template <class DeltaEnv, class BaseEnv>
struct merged_req_env
{
	[[no_unique_address]] DeltaEnv _delta;
	BaseEnv const& _base;

	template <class Query, class... Args>
		requires queryable_with<DeltaEnv, Query, Args...>
	[[nodiscard]] constexpr auto query(Query q, Args&&... args) const noexcept -> decltype(auto)
	{
		return _delta.query(q, ::std::forward<Args>(args)...);
	}

	template <class Query, class... Args>
		requires (!queryable_with<DeltaEnv, Query, Args...>)
			&& queryable_with<BaseEnv, Query, Args...>
	[[nodiscard]] constexpr auto query(Query q, Args&&... args) const noexcept -> decltype(auto)
	{
		return _base.query(q, ::std::forward<Args>(args)...);
	}
};

template <class... Es1, class... Es2>
consteval auto concat_env(::stdexec::env<Es1...>, ::stdexec::env<Es2...>) noexcept
	-> ::stdexec::env<Es1..., Es2...>
{
	return {};
}
} // namespace txrx::detail

export namespace txrx
{
// Generic sender attribute adaptor (mirrors stdexec::write_env)
struct write_attr_t
{
	template <::stdexec::sender Sender, class Attr>
	[[nodiscard]] constexpr auto operator()(Sender&& sndr, Attr&& attr) const
		noexcept(::std::is_nothrow_constructible_v<::std::remove_cvref_t<Sender>, Sender>
			&& ::std::is_nothrow_constructible_v<::std::remove_cvref_t<Attr>, Attr>)
	{
		return detail::write_attr_sender<::std::remove_cvref_t<Sender>, ::std::remove_cvref_t<Attr>>{
			::std::forward<Sender>(sndr), ::std::forward<Attr>(attr)
		};
	}

	template <class Attr>
	[[nodiscard]] constexpr auto operator()(Attr&& attr) const
		noexcept(::std::is_nothrow_constructible_v<::std::remove_cvref_t<Attr>, Attr>)
	{
		return detail::write_attr_closure<::std::remove_cvref_t<Attr>>{ {}, ::std::forward<Attr>(attr) };
	}
};

inline constexpr write_attr_t write_attr{};

// ----------------------------------------------------------------------------
// Requirement queries (evaluated on receiver env: require_*(rcvr_env))
// ----------------------------------------------------------------------------

// intact: sent packets are correct/uncorrupted (default: false)
struct require_intact_t : detail::requirement_query<require_intact_t, bool, false> {};
inline constexpr require_intact_t require_intact{};

// ordered: sent packets are ordered (default: false)
struct require_ordered_t : detail::requirement_query<require_ordered_t, bool, false> {};
inline constexpr require_ordered_t require_ordered{};

// localized: max errors a single underlying error amplifies to; 0 = unbounded (default: 0)
struct require_localized_t : detail::requirement_query<require_localized_t, ::std::size_t, 0> {};
inline constexpr require_localized_t require_localized{};

// gapless: sent packets are never lost (default: false)
struct require_gapless_t : detail::requirement_query<require_gapless_t, bool, false> {};
inline constexpr require_gapless_t require_gapless{};

// authentic: receiver never receives spurious/noise packets (default: false)
struct require_authentic_t : detail::requirement_query<require_authentic_t, bool, false> {};
inline constexpr require_authentic_t require_authentic{};

// unique: sent packets are never duplicated (default: false)
struct require_unique_t : detail::requirement_query<require_unique_t, bool, false> {};
inline constexpr require_unique_t require_unique{};

// ----------------------------------------------------------------------------
// Capability queries (evaluated on sender attrs: get_*(attrs) or get_*(attrs, rcvr_env))
// 1-arg returns unconditional underlying capability; 2-arg returns final capability.
// ----------------------------------------------------------------------------

struct get_intact_t : detail::capability_query<get_intact_t, require_intact_t, bool, false> {};
inline constexpr get_intact_t get_intact{};

struct get_ordered_t : detail::capability_query<get_ordered_t, require_ordered_t, bool, false> {};
inline constexpr get_ordered_t get_ordered{};

struct get_localized_t : detail::capability_query<get_localized_t, require_localized_t, ::std::size_t, 0> {};
inline constexpr get_localized_t get_localized{};

struct get_gapless_t : detail::capability_query<get_gapless_t, require_gapless_t, bool, false> {};
inline constexpr get_gapless_t get_gapless{};

struct get_authentic_t : detail::capability_query<get_authentic_t, require_authentic_t, bool, false> {};
inline constexpr get_authentic_t get_authentic{};

struct get_unique_t : detail::capability_query<get_unique_t, require_unique_t, bool, false> {};
inline constexpr get_unique_t get_unique{};

// ----------------------------------------------------------------------------
// Property algebra & unified contract checks
// ----------------------------------------------------------------------------

template <class CapQuery>
[[nodiscard]] consteval auto satisfies_value(
	typename CapQuery::value_type cap,
	typename CapQuery::value_type req) noexcept -> bool
{
	if constexpr (::std::same_as<CapQuery, get_localized_t>)
		return req == 0 || (cap != 0 && cap <= req);
	else
		return !req || cap;
}

template <class ReqQuery>
[[nodiscard]] consteval auto merge_requirement_value(
	typename ReqQuery::value_type a,
	typename ReqQuery::value_type b) noexcept -> typename ReqQuery::value_type
{
	if constexpr (::std::same_as<ReqQuery, require_localized_t>)
		return a == 0 ? b : (b == 0 ? a : (a < b ? a : b));
	else
		return a || b;
}

template <class Attrs, class RcvrEnv>
[[nodiscard]] consteval auto satisfies_all() noexcept -> bool
{
	auto check_one = []<class CapQ>(CapQ) consteval noexcept -> bool
	{
		using ReqQ = typename CapQ::requirement_type;
		constexpr auto cap = decltype(CapQ{}(::std::declval<Attrs const&>(), ::std::declval<RcvrEnv const&>()))::value;
		constexpr auto req = decltype(ReqQ{}(::std::declval<RcvrEnv const&>()))::value;
		return satisfies_value<CapQ>(cap, req);
	};
	return check_one(get_intact)
		&& check_one(get_ordered)
		&& check_one(get_localized)
		&& check_one(get_gapless)
		&& check_one(get_authentic)
		&& check_one(get_unique);
}

template <class Attrs, class RcvrEnv>
consteval void check_requirements() noexcept
{
	constexpr bool ok_intact = satisfies_value<get_intact_t>(
		decltype(get_intact(::std::declval<Attrs const&>(), ::std::declval<RcvrEnv const&>()))::value,
		decltype(require_intact(::std::declval<RcvrEnv const&>()))::value);
	constexpr bool ok_ordered = satisfies_value<get_ordered_t>(
		decltype(get_ordered(::std::declval<Attrs const&>(), ::std::declval<RcvrEnv const&>()))::value,
		decltype(require_ordered(::std::declval<RcvrEnv const&>()))::value);
	constexpr bool ok_gapless = satisfies_value<get_gapless_t>(
		decltype(get_gapless(::std::declval<Attrs const&>(), ::std::declval<RcvrEnv const&>()))::value,
		decltype(require_gapless(::std::declval<RcvrEnv const&>()))::value);
	constexpr bool ok_authentic = satisfies_value<get_authentic_t>(
		decltype(get_authentic(::std::declval<Attrs const&>(), ::std::declval<RcvrEnv const&>()))::value,
		decltype(require_authentic(::std::declval<RcvrEnv const&>()))::value);
	constexpr bool ok_unique = satisfies_value<get_unique_t>(
		decltype(get_unique(::std::declval<Attrs const&>(), ::std::declval<RcvrEnv const&>()))::value,
		decltype(require_unique(::std::declval<RcvrEnv const&>()))::value);
	constexpr bool ok_localized = satisfies_value<get_localized_t>(
		decltype(get_localized(::std::declval<Attrs const&>(), ::std::declval<RcvrEnv const&>()))::value,
		decltype(require_localized(::std::declval<RcvrEnv const&>()))::value);

	if constexpr (!ok_intact)
		static_assert(detail::always_false<Attrs>, "txrx requirement not satisfied: intact");
	if constexpr (!ok_ordered)
		static_assert(detail::always_false<Attrs>, "txrx requirement not satisfied: ordered");
	if constexpr (!ok_gapless)
		static_assert(detail::always_false<Attrs>, "txrx requirement not satisfied: gapless");
	if constexpr (!ok_authentic)
		static_assert(detail::always_false<Attrs>, "txrx requirement not satisfied: authentic");
	if constexpr (!ok_unique)
		static_assert(detail::always_false<Attrs>, "txrx requirement not satisfied: unique");
	if constexpr (!ok_localized)
		static_assert(detail::always_false<Attrs>, "txrx requirement not satisfied: localized");
}
} // namespace txrx

namespace txrx::detail
{
template <class ReqQ, class PrereqEnv>
consteval auto prereq_value() noexcept -> typename ReqQ::value_type
{
	return decltype(ReqQ{}(::std::declval<PrereqEnv const&>()))::value;
}

template <class ReqQ, class RcvrEnv>
consteval auto req_value() noexcept -> typename ReqQ::value_type
{
	return decltype(ReqQ{}(::std::declval<RcvrEnv const&>()))::value;
}

template <class CapQ, class Attrs, class RcvrEnv>
consteval auto cap_value() noexcept -> typename CapQ::value_type
{
	return decltype(CapQ{}(::std::declval<Attrs const&>(), ::std::declval<RcvrEnv const&>()))::value;
}

template <class CapQuery, class PrereqEnv, class RcvrEnv, class ReqQ>
consteval auto delta_entry_for() noexcept
{
	using val_t = typename ReqQ::value_type;
	if constexpr (::std::same_as<ReqQ, typename CapQuery::requirement_type>)
	{
		return ::stdexec::env<::stdexec::prop<ReqQ, ::std::integral_constant<val_t, ReqQ::default_value>>>{};
	}
	else if constexpr (prereq_value<ReqQ, PrereqEnv>() != ReqQ::default_value)
	{
		constexpr val_t merged = ::txrx::merge_requirement_value<ReqQ>(
			req_value<ReqQ, RcvrEnv>(),
			prereq_value<ReqQ, PrereqEnv>());
		return ::stdexec::env<::stdexec::prop<ReqQ, ::std::integral_constant<val_t, merged>>>{};
	}
	else
	{
		return ::stdexec::env<>{};
	}
}

template <class CapQuery, class PrereqEnv, class RcvrEnv>
consteval auto make_inner_env_delta() noexcept
{
	static_assert(
		prereq_value<typename CapQuery::requirement_type, PrereqEnv>() == CapQuery::requirement_type::default_value,
		"txrx::lazy_provide prerequisite cannot depend on the same property it provides");

	constexpr auto e0 = delta_entry_for<CapQuery, PrereqEnv, RcvrEnv, ::txrx::require_intact_t>();
	constexpr auto e1 = delta_entry_for<CapQuery, PrereqEnv, RcvrEnv, ::txrx::require_ordered_t>();
	constexpr auto e2 = delta_entry_for<CapQuery, PrereqEnv, RcvrEnv, ::txrx::require_localized_t>();
	constexpr auto e3 = delta_entry_for<CapQuery, PrereqEnv, RcvrEnv, ::txrx::require_gapless_t>();
	constexpr auto e4 = delta_entry_for<CapQuery, PrereqEnv, RcvrEnv, ::txrx::require_authentic_t>();
	constexpr auto e5 = delta_entry_for<CapQuery, PrereqEnv, RcvrEnv, ::txrx::require_unique_t>();
	return concat_env(concat_env(concat_env(e0, e1), concat_env(e2, e3)), concat_env(e4, e5));
}

template <class PrereqEnv, class InnerAttrs, class InnerEnv>
consteval auto satisfies_prereqs() noexcept -> bool
{
	auto check_one = []<class CapQ>(CapQ) consteval noexcept -> bool
	{
		using ReqQ = typename CapQ::requirement_type;
		return ::txrx::satisfies_value<CapQ>(
			cap_value<CapQ, InnerAttrs, InnerEnv>(),
			prereq_value<ReqQ, PrereqEnv>());
	};
	return check_one(::txrx::get_intact)
		&& check_one(::txrx::get_ordered)
		&& check_one(::txrx::get_localized)
		&& check_one(::txrx::get_gapless)
		&& check_one(::txrx::get_authentic)
		&& check_one(::txrx::get_unique);
}

template <class PrereqEnv, class InnerAttrs, class InnerEnv>
consteval void check_prereqs() noexcept
{
	constexpr bool ok_intact = ::txrx::satisfies_value<::txrx::get_intact_t>(
		cap_value<::txrx::get_intact_t, InnerAttrs, InnerEnv>(),
		prereq_value<::txrx::require_intact_t, PrereqEnv>());
	constexpr bool ok_ordered = ::txrx::satisfies_value<::txrx::get_ordered_t>(
		cap_value<::txrx::get_ordered_t, InnerAttrs, InnerEnv>(),
		prereq_value<::txrx::require_ordered_t, PrereqEnv>());
	constexpr bool ok_gapless = ::txrx::satisfies_value<::txrx::get_gapless_t>(
		cap_value<::txrx::get_gapless_t, InnerAttrs, InnerEnv>(),
		prereq_value<::txrx::require_gapless_t, PrereqEnv>());
	constexpr bool ok_authentic = ::txrx::satisfies_value<::txrx::get_authentic_t>(
		cap_value<::txrx::get_authentic_t, InnerAttrs, InnerEnv>(),
		prereq_value<::txrx::require_authentic_t, PrereqEnv>());
	constexpr bool ok_unique = ::txrx::satisfies_value<::txrx::get_unique_t>(
		cap_value<::txrx::get_unique_t, InnerAttrs, InnerEnv>(),
		prereq_value<::txrx::require_unique_t, PrereqEnv>());
	constexpr bool ok_localized = ::txrx::satisfies_value<::txrx::get_localized_t>(
		cap_value<::txrx::get_localized_t, InnerAttrs, InnerEnv>(),
		prereq_value<::txrx::require_localized_t, PrereqEnv>());

	if constexpr (!ok_intact)
		static_assert(always_false<InnerAttrs>, "txrx::lazy_provide prerequisite not satisfied: intact");
	if constexpr (!ok_ordered)
		static_assert(always_false<InnerAttrs>, "txrx::lazy_provide prerequisite not satisfied: ordered");
	if constexpr (!ok_gapless)
		static_assert(always_false<InnerAttrs>, "txrx::lazy_provide prerequisite not satisfied: gapless");
	if constexpr (!ok_authentic)
		static_assert(always_false<InnerAttrs>, "txrx::lazy_provide prerequisite not satisfied: authentic");
	if constexpr (!ok_unique)
		static_assert(always_false<InnerAttrs>, "txrx::lazy_provide prerequisite not satisfied: unique");
	if constexpr (!ok_localized)
		static_assert(always_false<InnerAttrs>, "txrx::lazy_provide prerequisite not satisfied: localized");
}

template <class CapQuery, class ProvidedVal, class InnerAttrs, class RcvrEnv>
consteval auto should_activate() noexcept -> bool
{
	using ReqQ = typename CapQuery::requirement_type;
	constexpr auto req = req_value<ReqQ, RcvrEnv>();
	constexpr auto inner_cap = cap_value<CapQuery, InnerAttrs, RcvrEnv>();
	if constexpr (::txrx::satisfies_value<CapQuery>(inner_cap, req))
		return false;
	else
		return ::txrx::satisfies_value<CapQuery>(ProvidedVal::value, req);
}

// ============================================================================
// Multi-layer lazy capability composition with requirement transformation
// ============================================================================

template <class InnerAttrs, class CapQuery, class ProvidedVal, class PrereqEnv>
struct lazy_provide_attrs
{
	[[no_unique_address]] InnerAttrs _inner;

	// 1-arg: unconditional underlying capability (lazy layer is dormant)
	template <class Query>
		requires is_capability_query<Query>
	[[nodiscard]] constexpr auto query(Query q) const noexcept
	{
		return q(_inner);
	}

	// 2-arg: conditional final capability with requirement discharge & prerequisite injection
	template <class Query, class RcvrEnv>
		requires is_capability_query<Query>
	[[nodiscard]] constexpr auto query(Query q, RcvrEnv const& env) const noexcept
	{
		constexpr bool active = should_activate<CapQuery, ProvidedVal, InnerAttrs, RcvrEnv>();
		if constexpr (!active)
		{
			return q(_inner, env);
		}
		else
		{
			constexpr auto delta = make_inner_env_delta<CapQuery, PrereqEnv, RcvrEnv>();
			using delta_t = ::std::remove_cvref_t<decltype(delta)>;
			using inner_env_t = merged_req_env<delta_t, RcvrEnv>;
			constexpr bool prereqs_ok = satisfies_prereqs<PrereqEnv, InnerAttrs, inner_env_t>();
			if constexpr (::std::same_as<Query, CapQuery>)
			{
				if constexpr (prereqs_ok)
				{
					return ::std::integral_constant<typename CapQuery::value_type, ProvidedVal::value>{};
				}
				else
				{
					inner_env_t inner_env{ delta, env };
					return q(_inner, inner_env);
				}
			}
			else
			{
				inner_env_t inner_env{ delta, env };
				return q(_inner, inner_env);
			}
		}
	}

	// Transparent forwarding for non-txrx queries
	template <class Query, class... Args>
		requires (!is_capability_query<Query>) && queryable_with<InnerAttrs, Query, Args...>
	[[nodiscard]] constexpr auto query(Query q, Args&&... args) const
		noexcept(noexcept(_inner.query(q, ::std::forward<Args>(args)...)))
		-> decltype(auto)
	{
		return _inner.query(q, ::std::forward<Args>(args)...);
	}
};

template <class InnerSndr, class CapQuery, class ProvidedVal, class PrereqEnv, class ActivateFn>
struct lazy_provide_sender
{
	using sender_concept = ::stdexec::sender_t;

	[[no_unique_address]] InnerSndr _inner;
	[[no_unique_address]] ActivateFn _activate;

	[[nodiscard]] constexpr auto get_env() const noexcept
	{
		using inner_attrs_t = ::std::remove_cvref_t<decltype(::stdexec::get_env(_inner))>;
		return lazy_provide_attrs<inner_attrs_t, CapQuery, ProvidedVal, PrereqEnv>{
			::stdexec::get_env(_inner)
		};
	}

	template <class Self, class... Env>
	static consteval auto get_completion_signatures()
	{
		if constexpr (sizeof...(Env) == 0)
		{
			return ::stdexec::dependent_sender_error{};
		}
		else
		{
			using rcvr_env_t = ::std::remove_cvref_t<typename first_type<Env...>::type>;
			using inner_attrs_t = ::std::remove_cvref_t<decltype(::stdexec::get_env(::std::declval<InnerSndr const&>()))>;
			constexpr bool active = should_activate<CapQuery, ProvidedVal, inner_attrs_t, rcvr_env_t>();
			if constexpr (!active)
			{
				return ::stdexec::get_completion_signatures<copy_cvref_t<Self, InnerSndr>, Env...>();
			}
			else
			{
				using delta_t = ::std::remove_cvref_t<decltype(make_inner_env_delta<CapQuery, PrereqEnv, rcvr_env_t>())>;
				using adapted_inner_t = decltype(::stdexec::write_env(
					::std::declval<copy_cvref_t<Self, InnerSndr>>(), delta_t{}));
				using active_sndr_t = decltype(::std::declval<copy_cvref_t<Self, ActivateFn>>()(
					::std::declval<adapted_inner_t>()));
				return ::stdexec::get_completion_signatures<active_sndr_t, Env...>();
			}
		}
	}

	template <class Self, ::stdexec::receiver Rcvr>
	[[nodiscard]] constexpr auto connect(this Self&& self, Rcvr&& rcvr)
	{
		using rcvr_env_t = ::std::remove_cvref_t<::stdexec::env_of_t<Rcvr const&>>;
		using inner_attrs_t = ::std::remove_cvref_t<decltype(::stdexec::get_env(self._inner))>;
		constexpr bool active = should_activate<CapQuery, ProvidedVal, inner_attrs_t, rcvr_env_t>();
		if constexpr (!active)
		{
			return ::stdexec::connect(::std::forward_like<Self>(self._inner), ::std::forward<Rcvr>(rcvr));
		}
		else
		{
			constexpr auto delta = make_inner_env_delta<CapQuery, PrereqEnv, rcvr_env_t>();
			using delta_t = ::std::remove_cvref_t<decltype(delta)>;
			using inner_env_t = merged_req_env<delta_t, rcvr_env_t>;
			check_prereqs<PrereqEnv, inner_attrs_t, inner_env_t>();
			auto adapted = ::stdexec::write_env(::std::forward_like<Self>(self._inner), delta);
			return ::stdexec::connect(
				::std::forward_like<Self>(self._activate)(::std::move(adapted)),
				::std::forward<Rcvr>(rcvr));
		}
	}
};

template <class CapQuery, class ProvidedVal, class PrereqEnv, class ActivateFn>
struct lazy_provide_closure
	: ::stdexec::sender_adaptor_closure<lazy_provide_closure<CapQuery, ProvidedVal, PrereqEnv, ActivateFn>>
{
	[[no_unique_address]] ActivateFn _activate;

	template <::stdexec::sender InnerSndr>
	[[nodiscard]] constexpr auto operator()(InnerSndr&& inner) const&
	{
		return lazy_provide_sender<
			::std::remove_cvref_t<InnerSndr>, CapQuery, ProvidedVal, PrereqEnv, ActivateFn>{
			::std::forward<InnerSndr>(inner), _activate
		};
	}

	template <::stdexec::sender InnerSndr>
	[[nodiscard]] constexpr auto operator()(InnerSndr&& inner) &&
	{
		return lazy_provide_sender<
			::std::remove_cvref_t<InnerSndr>, CapQuery, ProvidedVal, PrereqEnv, ActivateFn>{
			::std::forward<InnerSndr>(inner), ::std::move(_activate)
		};
	}
};
} // namespace txrx::detail

export namespace txrx
{
struct lazy_provide_t
{
	// Direct form with explicit prerequisites
	template <::stdexec::sender InnerSndr, detail::is_capability_query CapQuery, class ProvidedVal, class PrereqEnv, class ActivateFn>
		requires detail::constant_wrapper_of<::std::remove_cvref_t<ProvidedVal>, typename CapQuery::value_type>
	[[nodiscard]] constexpr auto operator()(
		InnerSndr&& inner,
		CapQuery,
		ProvidedVal,
		PrereqEnv,
		ActivateFn&& activate) const
	{
		return detail::lazy_provide_sender<
			::std::remove_cvref_t<InnerSndr>,
			CapQuery,
			::std::integral_constant<typename CapQuery::value_type, ProvidedVal::value>,
			::std::remove_cvref_t<PrereqEnv>,
			::std::remove_cvref_t<ActivateFn>>{
			::std::forward<InnerSndr>(inner), ::std::forward<ActivateFn>(activate)
		};
	}

	// Direct form without prerequisites
	template <::stdexec::sender InnerSndr, detail::is_capability_query CapQuery, class ProvidedVal, class ActivateFn>
		requires detail::constant_wrapper_of<::std::remove_cvref_t<ProvidedVal>, typename CapQuery::value_type>
	[[nodiscard]] constexpr auto operator()(
		InnerSndr&& inner,
		CapQuery cap,
		ProvidedVal val,
		ActivateFn&& activate) const
	{
		return (*this)(::std::forward<InnerSndr>(inner), cap, val, ::stdexec::env<>{}, ::std::forward<ActivateFn>(activate));
	}

	// Pipeable form with explicit prerequisites
	template <detail::is_capability_query CapQuery, class ProvidedVal, class PrereqEnv, class ActivateFn>
		requires detail::constant_wrapper_of<::std::remove_cvref_t<ProvidedVal>, typename CapQuery::value_type>
	[[nodiscard]] constexpr auto operator()(
		CapQuery,
		ProvidedVal,
		PrereqEnv,
		ActivateFn&& activate) const
	{
		return detail::lazy_provide_closure<
			CapQuery,
			::std::integral_constant<typename CapQuery::value_type, ProvidedVal::value>,
			::std::remove_cvref_t<PrereqEnv>,
			::std::remove_cvref_t<ActivateFn>>{ {}, ::std::forward<ActivateFn>(activate) };
	}

	// Pipeable form without prerequisites
	template <detail::is_capability_query CapQuery, class ProvidedVal, class ActivateFn>
		requires detail::constant_wrapper_of<::std::remove_cvref_t<ProvidedVal>, typename CapQuery::value_type>
	[[nodiscard]] constexpr auto operator()(
		CapQuery cap,
		ProvidedVal val,
		ActivateFn&& activate) const
	{
		return (*this)(cap, val, ::stdexec::env<>{}, ::std::forward<ActivateFn>(activate));
	}
};

inline constexpr lazy_provide_t lazy_provide{};
} // namespace txrx

// ============================================================================
// Compile-time verification suite
// ============================================================================
namespace txrx::detail::tests
{
// --- Pitfall 1: forwarding_query, defaults, tag separation, 1-arg / 2-arg ---
static_assert(::stdexec::forwarding_query(::txrx::require_intact));
static_assert(::stdexec::forwarding_query(::txrx::require_ordered));
static_assert(::stdexec::forwarding_query(::txrx::require_localized));
static_assert(::stdexec::forwarding_query(::txrx::require_gapless));
static_assert(::stdexec::forwarding_query(::txrx::require_authentic));
static_assert(::stdexec::forwarding_query(::txrx::require_unique));

static_assert(::stdexec::forwarding_query(::txrx::get_intact));
static_assert(::stdexec::forwarding_query(::txrx::get_ordered));
static_assert(::stdexec::forwarding_query(::txrx::get_localized));
static_assert(::stdexec::forwarding_query(::txrx::get_gapless));
static_assert(::stdexec::forwarding_query(::txrx::get_authentic));
static_assert(::stdexec::forwarding_query(::txrx::get_unique));

static_assert(!::std::same_as<::txrx::require_ordered_t, ::txrx::get_ordered_t>);
static_assert(::std::same_as<::txrx::get_ordered_t::requirement_type, ::txrx::require_ordered_t>);

static_assert(decltype(::txrx::require_intact(::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::require_ordered(::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::require_localized(::stdexec::env<>{}))::value == 0);
static_assert(decltype(::txrx::require_gapless(::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::require_authentic(::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::require_unique(::stdexec::env<>{}))::value == false);

static_assert(decltype(::txrx::get_intact(::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::get_ordered(::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::get_localized(::stdexec::env<>{}))::value == 0);
static_assert(decltype(::txrx::get_gapless(::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::get_authentic(::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::get_unique(::stdexec::env<>{}))::value == false);

static_assert(decltype(::txrx::require_ordered(::stdexec::prop{ ::txrx::require_ordered, ::std::true_type{} }))::value == true);
static_assert(decltype(::txrx::require_localized(::stdexec::prop{ ::txrx::require_localized, ::std::integral_constant<::std::size_t, 1>{} }))::value == 1);

// 2-arg falls back to 1-arg when attr only implements 1-arg
constexpr auto static_ordered_attr = ::stdexec::prop{ ::txrx::get_ordered, ::std::true_type{} };
static_assert(decltype(::txrx::get_ordered(static_ordered_attr))::value == true);
static_assert(decltype(::txrx::get_ordered(static_ordered_attr, ::stdexec::env<>{}))::value == true);

// 2-arg overrides 1-arg when attr implements 2-arg
struct cond_ordered_attr
{
	[[nodiscard]] constexpr auto query(::txrx::get_ordered_t) const noexcept { return ::std::false_type{}; }

	template <class Env>
	[[nodiscard]] constexpr auto query(::txrx::get_ordered_t, Env const&) const noexcept
	{
		return ::txrx::require_ordered(Env{});
	}
};
static_assert(decltype(::txrx::get_ordered(cond_ordered_attr{}))::value == false);
static_assert(decltype(::txrx::get_ordered(cond_ordered_attr{}, ::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::get_ordered(cond_ordered_attr{}, ::stdexec::prop{ ::txrx::require_ordered, ::std::true_type{} }))::value == true);

// --- Pitfall 2: generic write_attr with non-txrx queries ---
struct custom_tag_a_t {};
struct custom_tag_b_t {};
inline constexpr custom_tag_a_t custom_tag_a{};
inline constexpr custom_tag_b_t custom_tag_b{};

struct custom_child_attr
{
	[[nodiscard]] constexpr auto query(custom_tag_a_t) const noexcept -> int { return 1; }

	template <class Env>
	[[nodiscard]] constexpr auto query(custom_tag_a_t, Env const&) const noexcept -> int { return 2; }

	[[nodiscard]] constexpr auto query(custom_tag_b_t) const noexcept -> int { return 10; }
};

struct custom_override_attr
{
	[[nodiscard]] constexpr auto query(custom_tag_a_t) const noexcept -> int { return 99; }
};

constexpr auto test_write_attr_direct = ::txrx::write_attr(
	::txrx::write_attr(::stdexec::just(42), custom_child_attr{}),
	custom_override_attr{});
static_assert(::stdexec::sender<decltype(test_write_attr_direct)>);
static_assert(::stdexec::sender_in<decltype(test_write_attr_direct), ::stdexec::env<>>);
static_assert(::stdexec::get_env(test_write_attr_direct).query(custom_tag_a) == 99);
// 1-arg override shadows child's 2-arg query
static_assert(::stdexec::get_env(test_write_attr_direct).query(custom_tag_a, ::stdexec::env<>{}) == 99);
// Fallthrough to child
static_assert(::stdexec::get_env(test_write_attr_direct).query(custom_tag_b) == 10);

// Pipe + closure composition
constexpr auto test_write_attr_pipe =
	::stdexec::just(42)
	| (::txrx::write_attr(custom_child_attr{}) | ::txrx::write_attr(custom_override_attr{}));
static_assert(::stdexec::sender<decltype(test_write_attr_pipe)>);
static_assert(::stdexec::get_env(test_write_attr_pipe).query(custom_tag_a) == 99);
static_assert(::stdexec::get_env(test_write_attr_pipe).query(custom_tag_b) == 10);

// --- Pitfall 3: multi-layer lazy capability composition ---
constexpr auto base_unreliable_attrs = ::stdexec::env{
	::stdexec::prop{ ::txrx::get_intact, ::std::false_type{} },
	::stdexec::prop{ ::txrx::get_ordered, ::std::false_type{} },
	::stdexec::prop{ ::txrx::get_unique, ::std::true_type{} },
};

constexpr auto tcp_like_attrs = ::stdexec::env{
	::stdexec::prop{ ::txrx::get_intact, ::std::true_type{} },
	::stdexec::prop{ ::txrx::get_ordered, ::std::true_type{} },
	::stdexec::prop{ ::txrx::get_gapless, ::std::true_type{} },
	::stdexec::prop{ ::txrx::get_unique, ::std::true_type{} },
};

struct noop_activate
{
	template <class Sndr>
	constexpr auto operator()(Sndr&& s) const noexcept
	{
		return ::std::forward<Sndr>(s) | ::stdexec::then([]() noexcept {});
	}
};

constexpr auto stack_3 =
	::stdexec::just()
	| ::txrx::write_attr(base_unreliable_attrs)
	| ::txrx::lazy_provide(::txrx::get_intact, ::std::true_type{}, noop_activate{})
	| ::txrx::lazy_provide(
		::txrx::get_ordered,
		::std::true_type{},
		::stdexec::prop{ ::txrx::require_intact, ::std::true_type{} },
		noop_activate{});

using stack_3_attrs_t = ::std::remove_cvref_t<decltype(::stdexec::get_env(stack_3))>;
using req_none_t = ::stdexec::env<>;
using req_ordered_t = ::stdexec::prop<::txrx::require_ordered_t, ::std::true_type>;

// Downstream asks nothing -> both lazy layers dormant
static_assert(decltype(::txrx::get_ordered(::stdexec::get_env(stack_3), req_none_t{}))::value == false);
static_assert(decltype(::txrx::get_intact(::stdexec::get_env(stack_3), req_none_t{}))::value == false);
static_assert(decltype(::txrx::get_unique(::stdexec::get_env(stack_3), req_none_t{}))::value == true);
static_assert(::txrx::satisfies_all<stack_3_attrs_t, req_none_t>());

// Downstream asks require_ordered -> lazy_ordered wakes up, injects require_intact, wakes up lazy_intact
static_assert(decltype(::txrx::get_ordered(::stdexec::get_env(stack_3), req_ordered_t{}))::value == true);
static_assert(decltype(::txrx::get_intact(::stdexec::get_env(stack_3), req_ordered_t{}))::value == true);
static_assert(decltype(::txrx::get_unique(::stdexec::get_env(stack_3), req_ordered_t{}))::value == true);
static_assert(::txrx::satisfies_all<stack_3_attrs_t, req_ordered_t>());

// 1-arg query still reports unconditional underlying capability
static_assert(decltype(::txrx::get_ordered(::stdexec::get_env(stack_3)))::value == false);
static_assert(decltype(::txrx::get_intact(::stdexec::get_env(stack_3)))::value == false);
static_assert(decltype(::txrx::get_unique(::stdexec::get_env(stack_3)))::value == true);

// Missing prerequisite: lazy_ordered directly on base without lazy_intact
constexpr auto stack_missing_prereq =
	::stdexec::just()
	| ::txrx::write_attr(base_unreliable_attrs)
	| ::txrx::lazy_provide(
		::txrx::get_ordered,
		::std::true_type{},
		::stdexec::prop{ ::txrx::require_intact, ::std::true_type{} },
		noop_activate{});
using stack_missing_attrs_t = ::std::remove_cvref_t<decltype(::stdexec::get_env(stack_missing_prereq))>;
static_assert(decltype(::txrx::get_intact(::stdexec::get_env(stack_missing_prereq), req_ordered_t{}))::value == false);
static_assert(decltype(::txrx::get_ordered(::stdexec::get_env(stack_missing_prereq), req_ordered_t{}))::value == false);
static_assert(!::txrx::satisfies_all<stack_missing_attrs_t, req_ordered_t>());

// Already satisfied: lazy_ordered on tcp_like stays dormant
constexpr auto tcp_lazy_ordered =
	::stdexec::just()
	| ::txrx::write_attr(tcp_like_attrs)
	| ::txrx::lazy_provide(
		::txrx::get_ordered,
		::std::true_type{},
		::stdexec::prop{ ::txrx::require_intact, ::std::true_type{} },
		noop_activate{});
static_assert(!should_activate<
	::txrx::get_ordered_t,
	::std::true_type,
	::std::remove_cvref_t<decltype(tcp_like_attrs)>,
	req_ordered_t>());
static_assert(decltype(::txrx::get_ordered(::stdexec::get_env(tcp_lazy_ordered), req_ordered_t{}))::value == true);

// sender_in & connect type-check for both dormant and activated environments
struct test_rcvr_none
{
	using receiver_concept = ::stdexec::receiver_t;
	auto set_value(auto&&...) noexcept {}
	auto set_error(auto&&) noexcept {}
	auto set_stopped() noexcept {}
	auto get_env() const noexcept { return req_none_t{}; }
};

struct test_rcvr_ordered
{
	using receiver_concept = ::stdexec::receiver_t;
	auto set_value(auto&&...) noexcept {}
	auto set_error(auto&&) noexcept {}
	auto set_stopped() noexcept {}
	auto get_env() const noexcept { return req_ordered_t{}; }
};

static_assert(::stdexec::sender_in<decltype(stack_3), req_none_t>);
static_assert(::stdexec::sender_in<decltype(stack_3), req_ordered_t>);
static_assert(requires { ::stdexec::connect(stack_3, test_rcvr_none{}); });
static_assert(requires { ::stdexec::connect(stack_3, test_rcvr_ordered{}); });
static_assert(requires { ::stdexec::connect(tcp_lazy_ordered, test_rcvr_ordered{}); });

// Forwarding of 2-arg capability query through stdexec::then
constexpr auto stack_then = stack_3 | ::stdexec::then([]() noexcept {});
static_assert(decltype(::txrx::get_ordered(::stdexec::get_env(stack_then), req_ordered_t{}))::value == true);
static_assert(decltype(::txrx::get_intact(::stdexec::get_env(stack_then), req_ordered_t{}))::value == true);
static_assert(decltype(::txrx::get_ordered(::stdexec::get_env(stack_then), req_none_t{}))::value == false);
} // namespace txrx::detail::tests

module : private;
