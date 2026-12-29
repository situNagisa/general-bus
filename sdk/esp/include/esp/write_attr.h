#pragma once

#include <concepts>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>

#include "./environment.h"

NAGISA_BUILD_LIB_DETAIL_BEGIN

namespace write_attr_detail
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

template <class T, class Query, class... Args>
concept queryable_with = requires(T const& obj, Query q, Args&&... args) {
	obj.query(q, ::std::forward<Args>(args)...);
};

// 合并覆写属性与子 sender 属性：
// 1. 覆写属性存在精确参数个数的 query 时优先命中；
// 2. 覆写属性仅提供无条件单参 query 时，屏蔽子属性的多参 query；
// 3. 否则透传到子 sender 属性。
template <class Attr, class ChildAttr>
struct joined_attr
{
	[[no_unique_address]] Attr _attr;
	[[no_unique_address]] ChildAttr _child;

	template <class Query, class... Args>
		requires queryable_with<Attr, Query, Args...>
	[[nodiscard]] constexpr auto query(Query q, Args&&... args) const
		noexcept(noexcept(_attr.query(q, ::std::forward<Args>(args)...)))
		-> decltype(auto)
	{
		return _attr.query(q, ::std::forward<Args>(args)...);
	}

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

// 通用 sender 属性覆写包装器（与 stdexec::write_env 对称，不耦合具体领域属性）。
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
		-> ::stdexec::connect_result_t<copy_cvref_t<Self, Sender>, Rcvr>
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
} // namespace write_attr_detail

// 通用 sender 属性适配器，支持直接调用与管道组合两种形式。
struct write_attr_t
{
	template <::stdexec::sender Sender, class Attr>
	[[nodiscard]] constexpr auto operator()(Sender&& sndr, Attr&& attr) const
		noexcept(::std::is_nothrow_constructible_v<::std::remove_cvref_t<Sender>, Sender>
			&& ::std::is_nothrow_constructible_v<::std::remove_cvref_t<Attr>, Attr>)
	{
		return write_attr_detail::write_attr_sender<::std::remove_cvref_t<Sender>, ::std::remove_cvref_t<Attr>>{
			::std::forward<Sender>(sndr), ::std::forward<Attr>(attr)
		};
	}

	template <class Attr>
	[[nodiscard]] constexpr auto operator()(Attr&& attr) const
		noexcept(::std::is_nothrow_constructible_v<::std::remove_cvref_t<Attr>, Attr>)
	{
		return write_attr_detail::write_attr_closure<::std::remove_cvref_t<Attr>>{ {}, ::std::forward<Attr>(attr) };
	}
};

inline constexpr write_attr_t write_attr{};

NAGISA_BUILD_LIB_DETAIL_END

NAGISA_BUILD_LIB_BEGIN

using details::write_attr_t;
using details::write_attr;

NAGISA_BUILD_LIB_END

#include <nagisa/build_lib/destruct.h>
