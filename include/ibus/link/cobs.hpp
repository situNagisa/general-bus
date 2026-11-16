#pragma once

#include <ibus/link/io.hpp>
#include <ibus/link/properties.hpp>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <span>

// cobs<L, MTU>：保序字节流 → 单元，错误只影响附近的单元（COBS，帧尾为 0）。
//   要求  L 是字节流，emit ≠ unknown，且 ordered
//   提供  framed；localized = 2：下层每个错误事件最多让 2 个单元交付不精确
//         下层无错误事件（error_free）时还提供 atomic；否则不提供，交上去的单元可能是错的，要再接校验和 discard_bottom
//   保持  authentic, intact, ordered, gapless
//   开销  每单元 ≤ 1 + ⌈n/254⌉ + 1 字节；发送时扫描 payload
//   约束  一个单元写完之前独占 L 的 send；L 的 receive 只有这一个调用者
// 发送不拷贝 payload：两个 0 之间的段原样发出，只额外发出码字节。
// 接收在内部缓冲里原地解码；超过 MTU 的单元整个丢掉，从下一个 0 重新开始（本身就是一次不精确交付的局部化）。
namespace ibus::link {

template <ordered_stream L, std::size_t MTU>
struct cobs {
	static constexpr properties properties{
		.framed = true, .authentic = properties_of<L>.authentic, .intact = properties_of<L>.intact, .ordered = true,
		.gapless = properties_of<L>.gapless, .atomic = error_free<L>, .localized = 2, .check_bits = 0, .mtu = MTU, .emit = emit::whole,
	};

	L& lower;

	explicit cobs(L& l) noexcept : lower(l) {}
	std::array<std::byte, MTU + MTU / 254 + 2> _rx;  // 编码后的单元
	std::size_t _have = 0;                           // _rx 里已收、未消费的字节数
	std::size_t _used = 0;                           // 已交出的前缀长度

	template <class... P>
	auto outgoing_pack(P&&... parts) const -> decltype(make_out(std::forward<P>(parts)...)) { return make_out(std::forward<P>(parts)...); }
	in_packet incoming_pack() const noexcept { return {}; }

	// 发：把 parts 看作一个整体，按 COBS 拆成若干块 [code][≤254 个非零字节]，最后发帧尾 0。
	// 每块的非零字节直接引用 parts（可能跨多个 part），只额外发出 code，不拷贝 payload。
	// 所有块的 span 一次算好，整帧一次 write_spans。
	static constexpr std::size_t max_blocks = MTU / 254 + 1;

	template <class S>
		requires std::same_as<element_of<S>, std::byte>
	auto communicate(out_packet<S> p) {
		static constexpr std::size_t N = out_packet<S>::count;
		struct state {
			out_packet<S> p;
			std::array<std::byte, max_blocks + MTU> codes{};  // 每个 0 也会切出一块
			std::array<std::span<std::byte const>, (max_blocks + MTU) * (N + 1) + 1> io{};
		};
		return stdexec::just(state{std::move(p)}) | stdexec::let_value([this](state& st) {
			_encode(st.p.spans(), st.codes, st.io);
			return detail::write_spans(lower, st.io);
		});
	}

	// 收：把下层的字节攒到 _rx，遇到 0 就原地解码出一个单元。
	// 已缓冲的字节里有完整单元时不再从下层收（_take 先于 receive 检查）。
	auto communicate(in_packet) {
		return exec::repeat_until(stdexec::just() | stdexec::let_value([this] {
			return stdexec::just(_take()) | stdexec::let_value([this](bool ready) {
				std::size_t room = ready ? 0 : _room();
				return detail::receive_some_if(lower, std::span<std::byte>(_rx).subspan(_have, room), !ready)
					| stdexec::then([this, ready](std::size_t n) {
						_have += n;
						return ready;
					});
			});
		})) | stdexec::then([this] { return _out; });
	}

private:
	std::span<std::byte const> _out;

	// 在 _rx[_used, _have) 里找 0；找到就解码 [_used, 0) 到原地，设好 _out
	std::size_t _room() noexcept {
		if (_have == _rx.size()) _have = _used = 0;  // 单元超过 MTU：丢掉，从下一个 0 开始
		return _rx.size() - _have;
	}

	bool _take() noexcept {
		if (_used) {  // 把上一个单元之后的残余挪到开头
			for (std::size_t i = _used; i < _have; ++i) _rx[i - _used] = _rx[i];
			_have -= _used;
			_used = 0;
		}
		std::size_t z = 0;
		while (z < _have && _rx[z] != std::byte{0}) ++z;
		if (z == _have) return false;
		// 原地解码：读位置 r 总是 ≥ 写位置 w
		std::size_t r = 0, w = 0;
		bool ok = true;
		while (r < z) {
			std::size_t code = std::to_integer<std::size_t>(_rx[r++]);
			if (r + code - 1 > z) { ok = false; break; }  // 码字节指过了帧尾：不精确，交给 crc 丢
			for (std::size_t k = 1; k < code; ++k) _rx[w++] = _rx[r++];
			if (code != 0xFF && r < z) _rx[w++] = std::byte{0};
		}
		_out = std::span<std::byte const>(_rx).first(ok ? w : 0);
		_used = z + 1;
		return true;
	}

	// 生成所有块：每块 code = 非零字节数 + 1，块后隐含一个 0（code == 0xFF 时不隐含）；最后一块之后是帧尾 0
	template <std::size_t N, std::size_t C, std::size_t K>
	static void _encode(std::array<std::span<std::byte const>, N> const& parts, std::array<std::byte, C>& codes, std::array<std::span<std::byte const>, K>& io) noexcept {
		static constexpr std::byte delimiter[1]{};
		std::size_t part = 0, off = 0, k = 0, c = 0;
		for (;;) {
			std::size_t code_at = k++;
			std::size_t len = 0;
			bool hit_zero = false;
			while (len < 254 && part < N) {
				auto s = parts[part];
				if (off == s.size()) {
					++part;
					off = 0;
					continue;
				}
				if (s[off] == std::byte{0}) {
					hit_zero = true;
					++off;
					break;
				}
				std::size_t start = off;
				while (off < s.size() && s[off] != std::byte{0} && len < 254) {
					++off;
					++len;
				}
				io[k++] = s.subspan(start, off - start);
			}
			codes[c] = std::byte(len + 1);
			io[code_at] = std::span<std::byte const>(&codes[c], 1);
			++c;
			while (part < N && off == parts[part].size()) {
				++part;
				off = 0;
			}
			if (!hit_zero && part == N && len < 254) break;
		}
		io[k] = std::span<std::byte const>(delimiter);
	}
};

}  // namespace ibus::link
