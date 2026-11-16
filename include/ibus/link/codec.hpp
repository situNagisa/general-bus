#pragma once

#include <ibus/link/io.hpp>

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <tuple>
#include <type_traits>

// 单元编解码：对每个单元独立地变换，不跨单元、没有状态、没有使用约束。不假定单元的结构和元素类型。
//   C::wrap(x...)    上层的一个单元 → 交给下层 outgoing_pack 的东西（outgoing_pack(lower, C::wrap(x...)) 要成立）
//   C::check(u)      下层 receive 的完成值 → optional-like：有值是还原出的单元，空是 ⊥
//   C::check_bits    非 wrap 产生的输入通过 check 的概率 ≤ 2^-check_bits（随机错误模型）
//   C::max_overhead  wrap 最多增加的元素数（上层 mtu = 下层 mtu − max_overhead）
// 要求 check(经下层精确交付的 wrap(x...)) 还原出 x。
namespace ibus::link {

template <class C, class L>
concept unit_codec = requires(incoming_value_t<L> u) {
	{ C::check_bits } -> std::convertible_to<unsigned>;
	{ C::max_overhead } -> std::convertible_to<std::size_t>;
	{ C::check(std::move(u)) } -> optional_like;
};

// 一个 CRC 的参数（MSB 先，不反射）：宽度 W、多项式、初值、结果异或值
template <unsigned W, std::uint64_t Poly, std::uint64_t Init, std::uint64_t XorOut>
struct crc_spec {
	static_assert(W >= 8 && W <= 64 && W % 8 == 0);
	using reg = std::conditional_t<(W <= 16), std::uint16_t, std::conditional_t<(W <= 32), std::uint32_t, std::uint64_t>>;
	static constexpr unsigned width = W;
	static constexpr reg mask = W == 64 ? reg(~reg(0)) : reg((std::uint64_t(1) << W) - 1);
	static constexpr reg top = reg(reg(1) << (W - 1));
	static constexpr reg init = reg(Init);
	static constexpr reg xorout = reg(XorOut);

	static constexpr reg update(reg c, std::span<std::byte const> d) noexcept {
		for (std::byte b : d) {
			c = reg(c ^ (reg(std::to_integer<unsigned>(b)) << (W - 8)));
			for (int i = 0; i < 8; ++i) c = reg(((c & top) ? reg((c << 1) ^ Poly) : reg(c << 1)) & mask);
		}
		return c;
	}

	static constexpr std::array<std::byte, W / 8> to_bytes(reg v) noexcept {
		std::array<std::byte, W / 8> out{};
		for (unsigned i = 0; i < W / 8; ++i) out[i] = std::byte(v >> (W - 8 * (i + 1)));
		return out;
	}

	// 一个单元连同它的校验值处理完之后，寄存器的值（与内容无关）。
	// 等于 init 时，两个单元粘在一起也能通过校验：后一个单元从初始状态开始算，校验值正好吻合。
	static constexpr reg residue() noexcept { return update(init, to_bytes(reg(init ^ xorout))); }
};

// CRC 校验：一个实例，作用于元素为字节的单元。
//   wrap(x...)  x 是若干段字节；返回 [x..., 校验值] 这组段（不拷贝 x：左值只记地址）
//   check(u)    u 是下层交出的一段字节；校验通过返回去掉校验值的部分，否则 ⊥
template <class Spec>
struct crc_codec {
	static_assert(Spec::residue() != Spec::init, "这组 CRC 参数下，粘包的单元必然通过校验（init 与 xorout 不能同时为 0）");
	static constexpr unsigned check_bits = Spec::width;
	static constexpr std::size_t max_overhead = Spec::width / 8;

	template <segment... X>
		requires(sizeof...(X) > 0 && (std::same_as<std::remove_cv_t<std::ranges::range_value_t<X>>, std::byte> && ...))
	static auto wrap(X&&... x) {
		auto c = Spec::init;
		((c = Spec::update(c, std::span<std::byte const>(x))), ...);
		return std::tuple_cat(make_segments(std::forward<X>(x)...), std::tuple{Spec::to_bytes(typename Spec::reg(c ^ Spec::xorout))});
	}

	static std::optional<std::span<std::byte const>> check(std::span<std::byte const> u) noexcept {
		if (u.size() < max_overhead) return std::nullopt;
		auto body = u.first(u.size() - max_overhead);
		auto t = Spec::to_bytes(typename Spec::reg(Spec::update(Spec::init, body) ^ Spec::xorout));
		for (std::size_t i = 0; i < max_overhead; ++i)
			if (t[i] != u[body.size() + i]) return std::nullopt;
		return body;
	}
};

using crc16_ccitt_false = crc_codec<crc_spec<16, 0x1021, 0xFFFF, 0x0000>>;
using crc32_mpeg2 = crc_codec<crc_spec<32, 0x04C11DB7, 0xFFFFFFFF, 0x00000000>>;

}  // namespace ibus::link
