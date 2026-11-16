#pragma once

#include <concepts>
#include <ranges>

namespace ibus {

// communicate_range 的参数：元素是 T 的连续、有长度的范围（T 带 const 时也接受只读的范围）。
// 各 port 再用 std::ranges::borrowed_range 分两个重载：
//   不持有元素（左值、span 等视图）：只记地址，元素由用户保证活到完成；
//   持有元素的右值（临时 array / vector）：移进 sender，由 sender 管到完成（array 的移动就是复制）。
template <class R, class T>
concept contiguous_range_of = std::ranges::contiguous_range<R> && std::ranges::sized_range<R>
	&& std::convertible_to<std::add_pointer_t<std::ranges::range_reference_t<R>>, T*>;

}  // namespace ibus
