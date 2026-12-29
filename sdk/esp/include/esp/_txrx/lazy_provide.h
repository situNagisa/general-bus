#pragma once

#include "./query.h"
#include "./properties.h"
#include "./environment.h"

NAGISA_BUILD_LIB_DETAIL_BEGIN

namespace txrx
{
// 将局部增量环境与外层 receiver env 叠加，用于向内层传递改写后的需求。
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

template <class Env>
struct env_pack {};

template <class... Es1, class... Es2>
consteval auto operator+(env_pack<::stdexec::env<Es1...>>, env_pack<::stdexec::env<Es2...>>) noexcept
	-> env_pack<::stdexec::env<Es1..., Es2...>>
{
	return {};
}

template <class Env>
consteval auto unpack_env(env_pack<Env>) noexcept -> Env
{
	return {};
}

template <class CapQuery, class PrereqEnv, class RcvrEnv, class ReqQ>
consteval auto delta_entry_for() noexcept
{
	using val_t = typename ReqQ::value_type;
	if constexpr (::std::same_as<ReqQ, typename CapQuery::requirement_type>)
	{
		// 当前层即将满足该属性需求，向下游内层清除该需求。
		return ::stdexec::env<::stdexec::prop<ReqQ, ::std::integral_constant<val_t, ReqQ::default_value>>>{};
	}
	else if constexpr (req_value<ReqQ, PrereqEnv>() != ReqQ::default_value)
	{
		// 当前层引入的前置依赖与外层已有需求合并后传给内层。
		constexpr val_t merged = merge_requirement_value<ReqQ>(
			req_value<ReqQ, RcvrEnv>(),
			req_value<ReqQ, PrereqEnv>());
		return ::stdexec::env<::stdexec::prop<ReqQ, ::std::integral_constant<val_t, merged>>>{};
	}
	else
	{
		return ::stdexec::env<>{};
	}
}

template <class CapQuery, class PrereqEnv, class RcvrEnv, is_capability_query... CapQueries>
consteval auto make_inner_env_delta_impl(property_list<CapQueries...>) noexcept
{
	static_assert(
		req_value<typename CapQuery::requirement_type, PrereqEnv>() == CapQuery::requirement_type::default_value,
		"txrx::lazy_provide 前置依赖不能依赖其自身正在提供的属性");

	constexpr auto packed = (
		env_pack<::stdexec::env<>>{} + ... +
		env_pack<decltype(delta_entry_for<CapQuery, PrereqEnv, RcvrEnv, typename CapQueries::requirement_type>())>{});
	return unpack_env(packed);
}

template <class CapQuery, class PrereqEnv, class RcvrEnv, is_property_list PropList = all_capabilities>
consteval auto make_inner_env_delta() noexcept
{
	return make_inner_env_delta_impl<CapQuery, PrereqEnv, RcvrEnv>(PropList{});
}

template <class PrereqEnv, class InnerAttrs, class InnerEnv, is_capability_query... CapQueries>
consteval auto satisfies_prereqs_impl(property_list<CapQueries...>) noexcept -> bool
{
	return (true && ... && satisfies_value<CapQueries>(
		cap_value<CapQueries, InnerAttrs, InnerEnv>(),
		req_value<typename CapQueries::requirement_type, PrereqEnv>()));
}

template <class PrereqEnv, class InnerAttrs, class InnerEnv, is_property_list PropList = all_capabilities>
consteval auto satisfies_prereqs() noexcept -> bool
{
	return satisfies_prereqs_impl<PrereqEnv, InnerAttrs, InnerEnv>(PropList{});
}

template <class CapQ, class PrereqEnv, class InnerAttrs, class InnerEnv>
consteval void check_one_prereq() noexcept
{
	using req_q = typename CapQ::requirement_type;
	constexpr bool ok = satisfies_value<CapQ>(
		cap_value<CapQ, InnerAttrs, InnerEnv>(),
		req_value<req_q, PrereqEnv>());
	if constexpr (!ok)
		static_assert(always_false<CapQ, InnerAttrs>, "txrx::lazy_provide 前置依赖未满足");
}

template <class PrereqEnv, class InnerAttrs, class InnerEnv, is_capability_query... CapQueries>
consteval void check_prereqs_impl(property_list<CapQueries...>) noexcept
{
	(check_one_prereq<CapQueries, PrereqEnv, InnerAttrs, InnerEnv>(), ...);
}

template <class PrereqEnv, class InnerAttrs, class InnerEnv, is_property_list PropList = all_capabilities>
consteval void check_prereqs() noexcept
{
	check_prereqs_impl<PrereqEnv, InnerAttrs, InnerEnv>(PropList{});
}

template <class CapQuery, class ProvidedVal, class InnerAttrs, class RcvrEnv>
consteval auto should_activate() noexcept -> bool
{
	using req_q = typename CapQuery::requirement_type;
	constexpr auto req = req_value<req_q, RcvrEnv>();
	constexpr auto inner_cap = cap_value<CapQuery, InnerAttrs, RcvrEnv>();
	if constexpr (satisfies_value<CapQuery>(inner_cap, req))
		return false;
	else
		return satisfies_value<CapQuery>(ProvidedVal::value, req);
}

// ============================================================================
// 多层惰性能力组合：仅在下游需求未被内层满足且本层可满足时才激活包装器。
// ============================================================================

template <class InnerAttrs, class CapQuery, class ProvidedVal, class PrereqEnv, is_property_list PropList = all_capabilities>
struct lazy_provide_attrs
{
	[[no_unique_address]] InnerAttrs _inner;

	// 单参查询：透传内层无条件底层能力（惰性层处于休眠态）。
	template <class Query>
		requires is_capability_query<Query>
	[[nodiscard]] constexpr auto query(Query q) const noexcept
	{
		return q(_inner);
	}

	// 双参查询：按需激活，执行需求消除与前置依赖注入。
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
			constexpr auto delta = make_inner_env_delta<CapQuery, PrereqEnv, RcvrEnv, PropList>();
			using delta_t = ::std::remove_cvref_t<decltype(delta)>;
			using inner_env_t = merged_req_env<delta_t, RcvrEnv>;
			constexpr bool prereqs_ok = satisfies_prereqs<PrereqEnv, InnerAttrs, inner_env_t, PropList>();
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

	// 非能力查询原样透传。
	template <class Query, class... Args>
		requires (!is_capability_query<Query>) && queryable_with<InnerAttrs, Query, Args...>
	[[nodiscard]] constexpr auto query(Query q, Args&&... args) const
		noexcept(noexcept(_inner.query(q, ::std::forward<Args>(args)...)))
		-> decltype(auto)
	{
		return _inner.query(q, ::std::forward<Args>(args)...);
	}
};

template <class InnerSndr, class CapQuery, class ProvidedVal, class PrereqEnv, class ActivateFn, is_property_list PropList = all_capabilities>
struct lazy_provide_sender
{
	using sender_concept = ::stdexec::sender_t;

	[[no_unique_address]] InnerSndr _inner;
	[[no_unique_address]] ActivateFn _activate;

	[[nodiscard]] constexpr auto get_env() const noexcept
	{
		using inner_attrs_t = ::std::remove_cvref_t<decltype(::stdexec::get_env(_inner))>;
		return lazy_provide_attrs<inner_attrs_t, CapQuery, ProvidedVal, PrereqEnv, PropList>{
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
				using delta_t = ::std::remove_cvref_t<decltype(make_inner_env_delta<CapQuery, PrereqEnv, rcvr_env_t, PropList>())>;
				using adapted_inner_t = decltype(::stdexec::write_env(
					::std::declval<copy_cvref_t<Self, InnerSndr>>(), delta_t{}));
				using active_sndr_t = decltype(::std::declval<copy_cvref_t<Self, ActivateFn>>()(
					::std::declval<adapted_inner_t>()));
				return ::stdexec::get_completion_signatures<active_sndr_t, Env...>();
			}
		}
	}

	template <class Self, class Rcvr, bool Active = should_activate<CapQuery, ProvidedVal, ::std::remove_cvref_t<decltype(::stdexec::get_env(::std::declval<InnerSndr const&>()))>, ::std::remove_cvref_t<::stdexec::env_of_t<Rcvr const&>>>()>
	struct connect_op_helper;

	template <class Self, class Rcvr>
	struct connect_op_helper<Self, Rcvr, false>
	{
		using type = ::stdexec::connect_result_t<copy_cvref_t<Self, InnerSndr>, Rcvr>;
	};

	template <class Self, class Rcvr>
	struct connect_op_helper<Self, Rcvr, true>
	{
		using rcvr_env_t = ::std::remove_cvref_t<::stdexec::env_of_t<Rcvr const&>>;
		using delta_t = ::std::remove_cvref_t<decltype(make_inner_env_delta<CapQuery, PrereqEnv, rcvr_env_t, PropList>())>;
		using adapted_inner_t = decltype(::stdexec::write_env(
			::std::declval<copy_cvref_t<Self, InnerSndr>>(), delta_t{}));
		using active_sndr_t = decltype(::std::declval<copy_cvref_t<Self, ActivateFn>>()(
			::std::declval<adapted_inner_t>()));
		using type = ::stdexec::connect_result_t<active_sndr_t, Rcvr>;
	};

	template <class Self, class Rcvr>
	using connect_op_t = typename connect_op_helper<Self, Rcvr>::type;

	template <class Self, ::stdexec::receiver Rcvr>
	[[nodiscard]] constexpr auto connect(this Self&& self, Rcvr&& rcvr)
		-> connect_op_t<Self, Rcvr>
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
			constexpr auto delta = make_inner_env_delta<CapQuery, PrereqEnv, rcvr_env_t, PropList>();
			using delta_t = ::std::remove_cvref_t<decltype(delta)>;
			using inner_env_t = merged_req_env<delta_t, rcvr_env_t>;
			check_prereqs<PrereqEnv, inner_attrs_t, inner_env_t, PropList>();
			auto adapted = ::stdexec::write_env(::std::forward_like<Self>(self._inner), delta);
			return ::stdexec::connect(
				::std::forward_like<Self>(self._activate)(::std::move(adapted)),
				::std::forward<Rcvr>(rcvr));
		}
	}
};

template <class CapQuery, class ProvidedVal, class PrereqEnv, class ActivateFn, is_property_list PropList = all_capabilities>
struct lazy_provide_closure
	: ::stdexec::sender_adaptor_closure<lazy_provide_closure<CapQuery, ProvidedVal, PrereqEnv, ActivateFn, PropList>>
{
	[[no_unique_address]] ActivateFn _activate;

	template <::stdexec::sender InnerSndr>
	[[nodiscard]] constexpr auto operator()(InnerSndr&& inner) const&
	{
		return lazy_provide_sender<
			::std::remove_cvref_t<InnerSndr>, CapQuery, ProvidedVal, PrereqEnv, ActivateFn, PropList>{
			::std::forward<InnerSndr>(inner), _activate
		};
	}

	template <::stdexec::sender InnerSndr>
	[[nodiscard]] constexpr auto operator()(InnerSndr&& inner) &&
	{
		return lazy_provide_sender<
			::std::remove_cvref_t<InnerSndr>, CapQuery, ProvidedVal, PrereqEnv, ActivateFn, PropList>{
			::std::forward<InnerSndr>(inner), ::std::move(_activate)
		};
	}
};

struct lazy_provide_t
{
	// 直接调用：显式前置依赖 + 自定义属性列表
	template <
		::stdexec::sender InnerSndr,
		is_capability_query CapQuery,
		class ProvidedVal,
		class PrereqEnv,
		is_property_list PropList,
		class ActivateFn>
		requires constant_wrapper_of<::std::remove_cvref_t<ProvidedVal>, typename CapQuery::value_type>
	[[nodiscard]] constexpr auto operator()(
		InnerSndr&& inner,
		CapQuery,
		ProvidedVal,
		PrereqEnv,
		PropList,
		ActivateFn&& activate) const
	{
		return lazy_provide_sender<
			::std::remove_cvref_t<InnerSndr>,
			CapQuery,
			::std::integral_constant<typename CapQuery::value_type, ProvidedVal::value>,
			::std::remove_cvref_t<PrereqEnv>,
			::std::remove_cvref_t<ActivateFn>,
			::std::remove_cvref_t<PropList>>{
			::std::forward<InnerSndr>(inner), ::std::forward<ActivateFn>(activate)
		};
	}

	// 直接调用：显式前置依赖（使用标准 all_capabilities）
	template <
		::stdexec::sender InnerSndr,
		is_capability_query CapQuery,
		class ProvidedVal,
		class PrereqEnv,
		class ActivateFn>
		requires constant_wrapper_of<::std::remove_cvref_t<ProvidedVal>, typename CapQuery::value_type>
			&& (!is_property_list<PrereqEnv>)
	[[nodiscard]] constexpr auto operator()(
		InnerSndr&& inner,
		CapQuery cap,
		ProvidedVal val,
		PrereqEnv prereq,
		ActivateFn&& activate) const
	{
		return (*this)(
			::std::forward<InnerSndr>(inner),
			cap,
			val,
			::std::move(prereq),
			all_capabilities{},
			::std::forward<ActivateFn>(activate));
	}

	// 直接调用：无前置依赖
	template <
		::stdexec::sender InnerSndr,
		is_capability_query CapQuery,
		class ProvidedVal,
		class ActivateFn>
		requires constant_wrapper_of<::std::remove_cvref_t<ProvidedVal>, typename CapQuery::value_type>
	[[nodiscard]] constexpr auto operator()(
		InnerSndr&& inner,
		CapQuery cap,
		ProvidedVal val,
		ActivateFn&& activate) const
	{
		return (*this)(
			::std::forward<InnerSndr>(inner),
			cap,
			val,
			::stdexec::env<>{},
			all_capabilities{},
			::std::forward<ActivateFn>(activate));
	}

	// 管道形式：显式前置依赖 + 自定义属性列表
	template <
		is_capability_query CapQuery,
		class ProvidedVal,
		class PrereqEnv,
		is_property_list PropList,
		class ActivateFn>
		requires constant_wrapper_of<::std::remove_cvref_t<ProvidedVal>, typename CapQuery::value_type>
	[[nodiscard]] constexpr auto operator()(
		CapQuery,
		ProvidedVal,
		PrereqEnv,
		PropList,
		ActivateFn&& activate) const
	{
		return lazy_provide_closure<
			CapQuery,
			::std::integral_constant<typename CapQuery::value_type, ProvidedVal::value>,
			::std::remove_cvref_t<PrereqEnv>,
			::std::remove_cvref_t<ActivateFn>,
			::std::remove_cvref_t<PropList>>{ {}, ::std::forward<ActivateFn>(activate) };
	}

	// 管道形式：显式前置依赖（使用标准 all_capabilities）
	template <
		is_capability_query CapQuery,
		class ProvidedVal,
		class PrereqEnv,
		class ActivateFn>
		requires constant_wrapper_of<::std::remove_cvref_t<ProvidedVal>, typename CapQuery::value_type>
			&& (!is_property_list<PrereqEnv>)
	[[nodiscard]] constexpr auto operator()(
		CapQuery cap,
		ProvidedVal val,
		PrereqEnv prereq,
		ActivateFn&& activate) const
	{
		return (*this)(cap, val, ::std::move(prereq), all_capabilities{}, ::std::forward<ActivateFn>(activate));
	}

	// 管道形式：无前置依赖
	template <
		is_capability_query CapQuery,
		class ProvidedVal,
		class ActivateFn>
		requires constant_wrapper_of<::std::remove_cvref_t<ProvidedVal>, typename CapQuery::value_type>
	[[nodiscard]] constexpr auto operator()(
		CapQuery cap,
		ProvidedVal val,
		ActivateFn&& activate) const
	{
		return (*this)(cap, val, ::stdexec::env<>{}, all_capabilities{}, ::std::forward<ActivateFn>(activate));
	}
};

inline constexpr lazy_provide_t lazy_provide{};
} // namespace txrx

NAGISA_BUILD_LIB_DETAIL_END
