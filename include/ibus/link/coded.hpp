#pragma once

#include <ibus/link/codec.hpp>
#include <ibus/link/io.hpp>
#include <ibus/link/properties.hpp>

#include <cstddef>
#include <optional>
#include <type_traits>
#include <utility>

// coded<L, C>：在有单元语义的下层上套一个单元编解码 C。不假定单元结构和元素类型，这些由 C 和 L 决定。
//   要求  L 有单元语义（framed_port）；C 满足 unit_codec<C, L>
//         发送：outgoing_pack(lower, C::wrap(x...)) 成立（由 outgoing_pack 的约束检查）
//   发    communicate(lower, outgoing_pack(lower, C::wrap(x...)))
//   收    communicate(lower, incoming_pack(lower)) | then(C::check)：完成值是 optional-like，空表示 ⊥（不丢弃，交给上层决定）
//   提供  check_bits = C::check_bits（exact 可检测）
//   保持  其余性质：编解码不改变单元结构
//   mtu   L 的 mtu − C::max_overhead
//   不引入使用约束
// discard_bottom<L>：丢掉 ⊥。
//   要求  L 的完成值是 optional-like，且 checked_frames（exact 可检测，非 exact 单元数有上界）
//   收    循环收下层，跳过 ⊥，交出第一个有值的单元
//   提供  atomic, authentic, intact（漏报概率 ≤ 2^-check_bits）
//   破坏  gapless
//   约束  L 的 receive 只有这一个调用者
namespace ibus::link {

template <framed_port L, class C>
	requires unit_codec<C, L>
struct coded {
	static constexpr properties properties = [] {
		auto p = properties_of<L>;
		p.check_bits = C::check_bits;
		p.mtu = p.mtu ? p.mtu - C::max_overhead : 0;
		return p;
	}();
	static_assert(properties_of<L>.mtu == 0 || properties_of<L>.mtu > C::max_overhead);

	L& lower;

	explicit coded(L& l) noexcept : lower(l) {}

	template <class W>
	struct out {
		W wrapped;
	};

	template <class... X>
		requires requires(L& l, X&&... x) { ::nagisa::txrx::outgoing_pack(l, C::wrap(std::forward<X>(x)...)); }
	auto outgoing_pack(X&&... x) const {
		return out<decltype(C::wrap(std::forward<X>(x)...))>{C::wrap(std::forward<X>(x)...)};
	}
	in_packet incoming_pack() const noexcept { return {}; }

	template <class W>
	auto communicate(out<W> p) {
		return ::nagisa::txrx::communicate(lower, ::nagisa::txrx::outgoing_pack(lower, std::move(p.wrapped)));
	}

	auto communicate(in_packet) {
		return ::nagisa::txrx::communicate(lower, ::nagisa::txrx::incoming_pack(lower))
			| stdexec::then([](auto&& u) { return C::check(std::forward<decltype(u)>(u)); });
	}
};

template <checked_frames L>
	requires optional_like<incoming_value_t<L>>
struct discard_bottom {
	using value_type = std::remove_cvref_t<decltype(*std::declval<incoming_value_t<L>&>())>;

	static constexpr properties properties = [] {
		auto p = properties_of<L>;
		p.atomic = p.authentic = p.intact = true;
		p.gapless = false;
		p.localized = 1;
		return p;
	}();

	L& lower;
	std::size_t dropped = 0;  // 被丢掉的单元数（统计用）

	explicit discard_bottom(L& l) noexcept : lower(l) {}

	template <class... A>
	auto outgoing_pack(A&&... a) const -> decltype(::nagisa::txrx::outgoing_pack(std::declval<L&>(), std::forward<A>(a)...)) {
		return ::nagisa::txrx::outgoing_pack(lower, std::forward<A>(a)...);
	}
	in_packet incoming_pack() const noexcept { return {}; }

	template <class P>
		requires(!std::same_as<std::remove_cvref_t<P>, in_packet>)
	auto communicate(P&& p) {
		return ::nagisa::txrx::communicate(lower, std::forward<P>(p));
	}

	auto communicate(in_packet) {
		return exec::repeat_until(::nagisa::txrx::communicate(lower, ::nagisa::txrx::incoming_pack(lower))
			| stdexec::then([this](auto&& u) {
				if (!u) {
					++dropped;
					return false;
				}
				_out.emplace(*std::forward<decltype(u)>(u));
				return true;
			})) | stdexec::then([this] { return std::move(*_out); });
	}

private:
	std::optional<value_type> _out;
};

}  // namespace ibus::link
