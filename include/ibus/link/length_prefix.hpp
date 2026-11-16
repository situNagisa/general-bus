#pragma once

#include <ibus/link/io.hpp>
#include <ibus/link/properties.hpp>

#include <bit>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <span>

// length_prefix<L, MTU>：理想字节流 → 原子单元。
//   要求  L 是字节流，emit ≠ unknown，且无错误事件：authentic ∧ intact ∧ ordered ∧ gapless（ideal_stream）
//   提供  framed, atomic，mtu = MTU
//   保持  authentic, intact, ordered, gapless
//   帧    [长度：W 字节小端][payload]，W 是放得下 MTU 的最少字节数（编译期）
//   约束  一个单元写完之前独占 L 的 send；L 的 receive 只有这一个调用者
//   要求不成立时（丢、错、多一个字节），之后所有边界永久错位，且检测不到
namespace ibus::link {

template <ideal_stream L, std::size_t MTU>
struct length_prefix {
	static constexpr std::size_t width = (std::bit_width(MTU) + 7) / 8;
	static constexpr properties properties{
		.framed = true, .authentic = true, .intact = true, .ordered = true, .gapless = true,
		.atomic = true, .localized = 1, .check_bits = 0, .mtu = MTU, .emit = emit::whole,
	};

	L& lower;

	explicit length_prefix(L& l) noexcept : lower(l) {}
	std::array<std::byte, MTU> _rx;

	template <class... P>
	auto outgoing_pack(P&&... parts) const -> decltype(make_out(std::forward<P>(parts)...)) { return make_out(std::forward<P>(parts)...); }
	in_packet incoming_pack() const noexcept { return {}; }

	// 发：[长度, parts...] 依次写进字节流（gather，不拷贝 payload）
	template <class S>
		requires std::same_as<element_of<S>, std::byte>
	auto communicate(out_packet<S> p) {
		struct state {
			out_packet<S> p;
			std::array<std::byte, width> header{};
			std::array<std::span<std::byte const>, out_packet<S>::count + 1> io{};
		};
		return stdexec::just(state{std::move(p)}) | stdexec::let_value([this](state& st) {
			auto parts = st.p.spans();
			std::size_t n = 0;
			for (auto s : parts) n += s.size();
			for (std::size_t i = 0; i < width; ++i) st.header[i] = std::byte(n >> (8 * i));
			st.io[0] = st.header;
			for (std::size_t i = 0; i < parts.size(); ++i) st.io[i + 1] = parts[i];
			using result = exec::variant_sender<decltype(detail::write_spans(lower, st.io)), decltype(stdexec::just_error(0))>;
			if (n > MTU) return result(stdexec::just_error(EMSGSIZE));
			return result(detail::write_spans(lower, st.io));
		});
	}

	auto _body(std::size_t n) {
		return detail::read_exact(lower, std::span(_rx).first(n)) | stdexec::then([this, n] { return std::span<std::byte const>(_rx).first(n); });
	}

	// 收：先收满长度字段，再收满 payload，完成值指向 _rx（下一次 receive 前有效）
	auto communicate(in_packet) {
		return stdexec::just(std::array<std::byte, width>{}) | stdexec::let_value([this](auto& h) {
			return detail::read_exact(lower, std::span<std::byte>(h)) | stdexec::let_value([this, &h] {
				std::size_t n = 0;
				for (std::size_t i = 0; i < width; ++i) n |= std::size_t(std::to_integer<unsigned>(h[i])) << (8 * i);
				using result = exec::variant_sender<decltype(_body(n)), decltype(stdexec::just_error(0))>;
				if (n > MTU) return result(stdexec::just_error(EPROTO));  // 只有要求被违反时才会出现
				return result(_body(n));
			});
		});
	}
};

}  // namespace ibus::link
