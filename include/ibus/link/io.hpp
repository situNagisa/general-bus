#pragma once

#include <nagisa/txrx/port.h>

#include <exec/repeat_until.hpp>
#include <exec/variant_sender.hpp>
#include <stdexec/execution.hpp>

#include <array>
#include <cerrno>
#include <concepts>
#include <cstddef>
#include <optional>
#include <ranges>
#include <span>
#include <tuple>
#include <type_traits>
#include <utility>

// 各个变换共用的基础工具。元素类型不限（不假定是字节）。
//   segment / segments   一段 / 一组段：组成一个单元的若干连续元素序列
//   make_segments        把若干段收成一组：左值且持有元素的只记地址，其余按值保存
//   out_packet           单元化 port 的 outgoing_pack 结果：持有一组段
//   in_packet            单元化 port 的 incoming_pack 结果
//   incoming_value_t<L>  L 的 receive 完成值类型
//   write_spans / read_exact / receive_some  在流上循环收发，直到满足长度
namespace ibus::link {

// 一段：连续、有长度的元素序列
template <class S>
concept segment = std::ranges::contiguous_range<S const> && std::ranges::sized_range<S const>;

namespace detail {

template <class T>
concept tuple_like = requires { std::tuple_size<std::remove_cvref_t<T>>::value; };

template <class T>
consteval bool same_element_segments() {
	return []<std::size_t... I>(std::index_sequence<I...>) {
		if constexpr (sizeof...(I) == 0) return false;
		else if constexpr (!(segment<std::tuple_element_t<I, T>> && ...)) return false;
		else {
			using E = std::remove_cv_t<std::ranges::range_value_t<std::tuple_element_t<0, T>>>;
			return (std::same_as<std::remove_cv_t<std::ranges::range_value_t<std::tuple_element_t<I, T>>>, E> && ...);
		}
	}(std::make_index_sequence<std::tuple_size_v<T>>{});
}

template <class... T>
using first_t = std::tuple_element_t<0, std::tuple<T...>>;

}  // namespace detail

// 一组段：tuple-like，至少一个元素，每个元素都是元素类型相同的一段，按顺序组成一个单元
template <class T>
concept segments = detail::tuple_like<T> && detail::same_element_segments<std::remove_cvref_t<T>>();

template <segments S>
using element_of = std::remove_cv_t<std::ranges::range_value_t<std::tuple_element_t<0, std::remove_cvref_t<S>>>>;

// 左值且持有元素：只记地址；视图或右值：按值保存
template <segment P>
constexpr auto as_segment(P&& p) {
	if constexpr (std::is_lvalue_reference_v<P> && !std::ranges::view<std::remove_cvref_t<P>>)
		return std::span<std::remove_cv_t<std::ranges::range_value_t<P>> const>(p);
	else
		return std::remove_cvref_t<P>(std::forward<P>(p));
}

template <segment... P>
	requires(sizeof...(P) > 0)
constexpr auto make_segments(P&&... p) {
	return std::tuple{as_segment(std::forward<P>(p))...};
}

template <segments S>
struct out_packet {
	S segs;
	using element_type = element_of<S>;
	static constexpr std::size_t count = std::tuple_size_v<S>;

	// 只能在 out_packet 地址固定之后调用（例如已放进 op state）：返回的 span 可能指向 segs 内部
	std::array<std::span<element_type const>, count> spans() const noexcept {
		return std::apply([](auto const&... s) { return std::array<std::span<element_type const>, count>{std::span<element_type const>(s)...}; }, segs);
	}
};

struct in_packet {};

// 单元化 port 的 outgoing_pack：一组段，或若干段
template <segments S>
constexpr auto make_out(S&& s) {
	return out_packet<std::remove_cvref_t<S>>{std::forward<S>(s)};
}
template <segment... P>
	requires(sizeof...(P) > 0)
constexpr auto make_out(P&&... p) {
	return make_out(make_segments(std::forward<P>(p)...));
}

template <class S>
using value_of = stdexec::value_types_of_t<S, stdexec::env<>, detail::first_t, detail::first_t>;

template <class L>
using incoming_value_t = value_of<decltype(::nagisa::txrx::communicate(std::declval<L&>(), ::nagisa::txrx::incoming_pack(std::declval<L&>())))>;

template <class T>
concept optional_like = requires(T o) {
	static_cast<bool>(o);
	*o;
};

namespace detail {

// do_it 为 false 时不调用下层，直接以 0 完成
template <class L, class E>
auto send_some_if(L& lower, std::span<E const> d, bool do_it) {
	using real = decltype(::nagisa::txrx::communicate(lower, ::nagisa::txrx::outgoing_pack(lower, d)));
	using result = exec::variant_sender<decltype(stdexec::just(std::size_t{})), real>;
	return do_it ? result(::nagisa::txrx::communicate(lower, ::nagisa::txrx::outgoing_pack(lower, d))) : result(stdexec::just(std::size_t{0}));
}

// 把 parts 依次全部写进流 lower。流的 send 可能只发出前缀，所以循环到写完；空段跳过。
// parts 由调用方持有，写的过程中被逐段缩短。
template <class L, class E, std::size_t N>
auto write_spans(L& lower, std::array<std::span<E const>, N>& parts) {
	std::size_t first = 0;
	while (first < N && parts[first].empty()) ++first;
	return stdexec::just(first) | stdexec::let_value([&lower, &parts](std::size_t& i) {
		return exec::repeat_until(stdexec::just() | stdexec::let_value([&lower, &parts, &i] {
			std::span<E const> next = i < N ? parts[i] : std::span<E const>{};
			return send_some_if(lower, next, i < N) | stdexec::then([&parts, &i](std::size_t n) {
				if (i < N) parts[i] = parts[i].subspan(n);
				while (i < N && parts[i].empty()) ++i;
				return i == N;
			});
		}));
	});
}

// 从流收一次，收到 0 个元素（对端关闭）时以 ECONNRESET 失败
template <class L, class E>
auto receive_some(L& lower, std::span<E> buf) {
	return ::nagisa::txrx::communicate(lower, ::nagisa::txrx::incoming_pack(lower, buf)) | stdexec::let_value([](std::size_t n) {
		using result = exec::variant_sender<decltype(stdexec::just(n)), decltype(stdexec::just_error(0))>;
		return n ? result(stdexec::just(n)) : result(stdexec::just_error(ECONNRESET));
	});
}

// do_it 为 false 时不调用下层，直接以 0 完成
template <class L, class E>
auto receive_some_if(L& lower, std::span<E> buf, bool do_it) {
	using result = exec::variant_sender<decltype(stdexec::just(std::size_t{})), decltype(receive_some(lower, buf))>;
	return do_it ? result(receive_some(lower, buf)) : result(stdexec::just(std::size_t{0}));
}

// 从流收满 buf（buf 为空时不调用下层）
template <class L, class E>
auto read_exact(L& lower, std::span<E> buf) {
	return stdexec::just(std::size_t{0}) | stdexec::let_value([&lower, buf](std::size_t& got) {
		return exec::repeat_until(stdexec::just() | stdexec::let_value([&lower, buf, &got] {
			return receive_some_if(lower, buf.subspan(got), got < buf.size()) | stdexec::then([&got, size = buf.size()](std::size_t n) {
				got += n;
				return got == size;
			});
		}));
	});
}

}  // namespace detail
}  // namespace ibus::link
