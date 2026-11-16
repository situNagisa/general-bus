#pragma once

#include <cstddef>
#include <type_traits>

// port 的规格（编译期），对应 docs/link_properties.md 的定义。
// 接收方向（δ：接收位置 → 发送位置，σ：接收单元 → 发送单元）：
//   framed      有单元语义：receive 交出的是单元（σ 可能有定义）；否则是字节流
//   authentic   收到的每个元素都有来源
//   intact      收到的值等于来源处发出的值
//   ordered     先收到的元素，来源也在先（蕴含 unique）
//   gapless     收到一个元素时，比它先发的都已收到
//   atomic      每个收到的单元恰好是某一个发出单元的整体（framed 时才有意义）
//   localized   非 exact 的单元数 ≤ localized × 下层错误事件数；0 表示没有这个上界。atomic ⇒ localized(1)
//   check_bits  exact 可检测，漏报概率 ≤ 2^-check_bits；0 表示不可检测
//   mtu         send 单元的长度上限（send 的前提条件）；0 表示没有上限
// 发送方向：
//   emit        whole：要么全部发出，要么都没发出；prefix：完成值 k 表示发出了前 k 个元素；unknown：失败时不知道发出了多少
// 性质由 port 的实现方声明，库不检验。
namespace ibus::link {

enum class emit { whole, prefix, unknown };

struct properties {
	bool framed;
	bool authentic;
	bool intact;
	bool ordered;
	bool gapless;
	bool atomic;
	unsigned localized;
	unsigned check_bits;
	std::size_t mtu;
	link::emit emit;
};

// port 类型的规格：取 P::properties。不能改 P 的类型，就派生一个类型加上这个成员。
template <class P>
inline constexpr properties properties_of = std::remove_cvref_t<P>::properties;

// 下层没有错误事件（err = 0）：authentic ∧ intact ∧ ordered ∧ gapless
template <class P>
inline constexpr bool error_free = properties_of<P>.authentic && properties_of<P>.intact && properties_of<P>.ordered && properties_of<P>.gapless;

// 字节流，send 的完成值能说明发出了多少（组帧需要据此补发）
template <class P>
concept byte_stream = !properties_of<P>.framed && properties_of<P>.emit != emit::unknown;

// 长度前缀给出精确边界所需：无错误事件的字节流
template <class P>
concept ideal_stream = byte_stream<P> && error_free<P>;

// 自同步组帧（定界符）只需要保序
template <class P>
concept ordered_stream = byte_stream<P> && properties_of<P>.ordered;

// 有单元语义
template <class P>
concept framed_port = properties_of<P>.framed;

// 单元的 exact 可检测，且非 exact 单元数有上界：丢弃的前提（否则丢弃的单元数没有上界）
template <class P>
concept checked_frames = framed_port<P> && properties_of<P>.check_bits > 0 && (properties_of<P>.atomic || properties_of<P>.localized > 0);

// 原子单元且有 mtu：分片的前提
template <class P>
concept atomic_frames = framed_port<P> && properties_of<P>.atomic && properties_of<P>.mtu > 0;

}  // namespace ibus::link
