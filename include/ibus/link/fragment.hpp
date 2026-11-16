#pragma once

#include <ibus/link/io.hpp>
#include <ibus/link/properties.hpp>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <utility>

// fragment<L, M>：原子单元（mtu = m）→ 原子消息（mtu = M）。
//   要求  L 是原子单元（atomic_frames），且 ordered
//   提供  以消息为单元：atomic，mtu = M
//   保持  以消息为单元：authentic, intact, ordered；gapless 原样（下层丢片 ⇒ 整条消息丢）
//   头部  由下层性质在编译期选：
//           gapless      [flags]          flags.last
//           ¬gapless     [flags][seq:2]   flags.first、flags.last；seq 跨消息连续，不连续 ⇒ 当前消息有缺片，丢弃
//   约束  一条消息的分片发完之前独占 send（否则别的消息的分片会插进来）；receive 只有这一个调用者
//   拷贝  单片消息直接交出下层的视图；多片消息拷进重组缓冲
//   不支持 ¬ordered 的下层（需要消息 id + 片号 + 重组表），编译期拒绝
namespace ibus::link {

template <atomic_frames L, std::size_t M>
	requires(properties_of<L>.ordered)
struct fragment {
	static constexpr bool with_seq = !properties_of<L>.gapless;
	static constexpr std::size_t header = with_seq ? 3 : 1;
	static constexpr std::size_t chunk = properties_of<L>.mtu - header;
	static_assert(properties_of<L>.mtu > header);
	static constexpr std::byte first = std::byte{1}, last = std::byte{2};

	static constexpr properties properties{
		.framed = true, .authentic = properties_of<L>.authentic, .intact = properties_of<L>.intact, .ordered = true,
		.gapless = properties_of<L>.gapless, .atomic = true, .localized = 1, .check_bits = properties_of<L>.check_bits, .mtu = M, .emit = emit::whole,
	};

	L& lower;

	explicit fragment(L& l) noexcept : lower(l) {}
	std::uint16_t _tx_seq = 0;
	std::uint16_t _rx_seq = 0;
	bool _rx_synced = false;   // 收到过至少一片
	bool _assembling = false;  // 正在拼一条消息
	std::size_t _len = 0;
	std::array<std::byte, M> _buf;

	template <class... P>
	auto outgoing_pack(P&&... parts) const -> decltype(make_out(std::forward<P>(parts)...)) { return make_out(std::forward<P>(parts)...); }
	in_packet incoming_pack() const noexcept { return {}; }

	// 发：把 parts 拼成的消息按 chunk 切开，每片 [头部][片] 一次下层 communicate（片可能跨多个 part，用 gather 表达）
	template <class S>
		requires std::same_as<element_of<S>, std::byte>
	auto communicate(out_packet<S> p) {
		static constexpr std::size_t N = out_packet<S>::count;
		struct state {
			out_packet<S> p;
			std::size_t total = 0, pos = 0;
			std::array<std::byte, header> h{};
			std::array<std::span<std::byte const>, N> piece{};
		};
		return stdexec::just(state{std::move(p)}) | stdexec::let_value([this](state& st) {
			for (auto s : st.p.spans()) st.total += s.size();
			return exec::repeat_until(stdexec::just() | stdexec::let_value([this, &st] {
				std::size_t n = st.total - st.pos < chunk ? st.total - st.pos : chunk;
				_slice(st.p.spans(), st.pos, n, st.piece);
				st.h[0] = (st.pos == 0 ? first : std::byte{0}) | (st.pos + n == st.total ? last : std::byte{0});
				if constexpr (with_seq) {
					st.h[1] = std::byte(_tx_seq >> 8);
					st.h[2] = std::byte(_tx_seq);
					++_tx_seq;
				}
				st.pos += n;
				return [&]<std::size_t... I>(std::index_sequence<I...>) {
					return ::nagisa::txrx::communicate(lower, ::nagisa::txrx::outgoing_pack(lower, std::span<std::byte const>(st.h), st.piece[I]...));
				}(std::make_index_sequence<N>{}) | stdexec::then([&st](auto&&...) { return st.pos == st.total; });
			}));
		});
	}

	// 收：逐片收，直到拼出一条完整消息
	auto communicate(in_packet) {
		return exec::repeat_until(::nagisa::txrx::communicate(lower, ::nagisa::txrx::incoming_pack(lower))
			| stdexec::then([this](std::span<std::byte const> f) { return _accept(f); }))
			| stdexec::then([this] { return _out; });
	}

	std::size_t dropped = 0;  // 因缺片丢掉的消息数（统计用）

private:
	std::span<std::byte const> _out;

	// [pos, pos + n) 在 parts 拼接后的位置上，拆成每个 part 内的一段（不涉及的 part 给空段）
	template <std::size_t N>
	static void _slice(std::array<std::span<std::byte const>, N> const& parts, std::size_t pos, std::size_t n, std::array<std::span<std::byte const>, N>& out) noexcept {
		std::size_t base = 0;
		for (std::size_t i = 0; i < N; ++i) {
			auto s = parts[i];
			std::size_t lo = pos > base ? pos - base : 0, hi = pos + n - base;
			out[i] = (pos + n <= base || pos >= base + s.size()) ? std::span<std::byte const>{} : s.subspan(lo, (hi < s.size() ? hi : s.size()) - lo);
			base += s.size();
		}
	}

	bool _accept(std::span<std::byte const> f) noexcept {
		if (f.size() < header) return false;
		std::byte flags = f[0];
		auto body = f.subspan(header);
		if constexpr (with_seq) {
			std::uint16_t seq = std::uint16_t(std::to_integer<unsigned>(f[1]) << 8 | std::to_integer<unsigned>(f[2]));
			bool gap = _rx_synced && seq != std::uint16_t(_rx_seq + 1);
			_rx_synced = true;
			_rx_seq = seq;
			if (gap && _assembling) {  // 缺片：正在拼的消息作废
				_assembling = false;
				++dropped;
			}
		}
		bool is_first = (flags & first) != std::byte{0}, is_last = (flags & last) != std::byte{0};
		if (is_first) {
			if (_assembling) ++dropped;  // 上一条没收到 last
			if (is_last) {  // 单片：不拷贝
				_assembling = false;
				_out = body;
				return true;
			}
			_assembling = true;
			_len = 0;
		} else if (!_assembling) {
			return false;  // 中间片，但开头已丢
		}
		if (_len + body.size() > M) {
			_assembling = false;
			++dropped;
			return false;
		}
		std::memcpy(_buf.data() + _len, body.data(), body.size());
		_len += body.size();
		if (!is_last) return false;
		_assembling = false;
		_out = std::span<std::byte const>(_buf).first(_len);
		return true;
	}
};

}  // namespace ibus::link
