// txrx 与 write_attr 编译期测试（纯 C++26，无 ESP-IDF 依赖）
#include <esp/txrx.h>
#include <esp/write_attr.h>

#include <concepts>
#include <cstddef>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>

namespace txrx = ::gbus::esp::txrx;

namespace
{
// ============================================================================
// 1. forwarding_query、默认值、标签分离、单参/双参查询
// ============================================================================

static_assert(::stdexec::forwarding_query(txrx::require_intact));
static_assert(::stdexec::forwarding_query(txrx::require_ordered));
static_assert(::stdexec::forwarding_query(txrx::require_localized));
static_assert(::stdexec::forwarding_query(txrx::require_gapless));
static_assert(::stdexec::forwarding_query(txrx::require_authentic));
static_assert(::stdexec::forwarding_query(txrx::require_unique));

static_assert(::stdexec::forwarding_query(txrx::get_intact));
static_assert(::stdexec::forwarding_query(txrx::get_ordered));
static_assert(::stdexec::forwarding_query(txrx::get_localized));
static_assert(::stdexec::forwarding_query(txrx::get_gapless));
static_assert(::stdexec::forwarding_query(txrx::get_authentic));
static_assert(::stdexec::forwarding_query(txrx::get_unique));

static_assert(!::std::same_as<txrx::require_ordered_t, txrx::get_ordered_t>);
static_assert(::std::same_as<txrx::get_ordered_t::requirement_type, txrx::require_ordered_t>);

static_assert(decltype(txrx::require_intact(::stdexec::env<>{}))::value == false);
static_assert(decltype(txrx::require_ordered(::stdexec::env<>{}))::value == false);
static_assert(decltype(txrx::require_localized(::stdexec::env<>{}))::value == 0);
static_assert(decltype(txrx::require_gapless(::stdexec::env<>{}))::value == false);
static_assert(decltype(txrx::require_authentic(::stdexec::env<>{}))::value == false);
static_assert(decltype(txrx::require_unique(::stdexec::env<>{}))::value == false);

static_assert(decltype(txrx::get_intact(::stdexec::env<>{}))::value == false);
static_assert(decltype(txrx::get_ordered(::stdexec::env<>{}))::value == false);
static_assert(decltype(txrx::get_localized(::stdexec::env<>{}))::value == 0);
static_assert(decltype(txrx::get_gapless(::stdexec::env<>{}))::value == false);
static_assert(decltype(txrx::get_authentic(::stdexec::env<>{}))::value == false);
static_assert(decltype(txrx::get_unique(::stdexec::env<>{}))::value == false);

static_assert(decltype(txrx::require_ordered(::stdexec::prop{ txrx::require_ordered, ::std::true_type{} }))::value == true);
static_assert(decltype(txrx::require_localized(::stdexec::prop{ txrx::require_localized, ::std::integral_constant<::std::size_t, 1>{} }))::value == 1);

// 属性代数校验
static_assert(txrx::satisfies_value<txrx::get_ordered_t>(false, false));
static_assert(!txrx::satisfies_value<txrx::get_ordered_t>(false, true));
static_assert(txrx::satisfies_value<txrx::get_ordered_t>(true, true));
static_assert(txrx::satisfies_value<txrx::get_localized_t>(0, 0));
static_assert(!txrx::satisfies_value<txrx::get_localized_t>(0, 2));
static_assert(txrx::satisfies_value<txrx::get_localized_t>(1, 2));
static_assert(!txrx::satisfies_value<txrx::get_localized_t>(3, 2));
static_assert(txrx::merge_requirement_value<txrx::require_localized_t>(0, 3) == 3);
static_assert(txrx::merge_requirement_value<txrx::require_localized_t>(4, 2) == 2);
static_assert(txrx::intersect_capability_value<txrx::get_ordered_t>(true, false) == false);
static_assert(txrx::intersect_capability_value<txrx::get_ordered_t>(true, true) == true);
static_assert(txrx::intersect_capability_value<txrx::get_localized_t>(1, 3) == 3);
static_assert(txrx::intersect_capability_value<txrx::get_localized_t>(1, 0) == 0);

// 属性仅实现单参时，双参查询自动回退到单参
constexpr auto static_ordered_attr = ::stdexec::prop{ txrx::get_ordered, ::std::true_type{} };
static_assert(decltype(txrx::get_ordered(static_ordered_attr))::value == true);
static_assert(decltype(txrx::get_ordered(static_ordered_attr, ::stdexec::env<>{}))::value == true);

// 属性实现双参时，双参查询覆盖单参
struct cond_ordered_attr
{
	[[nodiscard]] constexpr auto query(txrx::get_ordered_t) const noexcept { return ::std::false_type{}; }

	template <class Env>
	[[nodiscard]] constexpr auto query(txrx::get_ordered_t, Env const&) const noexcept
	{
		return txrx::require_ordered(Env{});
	}
};
static_assert(decltype(txrx::get_ordered(cond_ordered_attr{}))::value == false);
static_assert(decltype(txrx::get_ordered(cond_ordered_attr{}, ::stdexec::env<>{}))::value == false);
static_assert(decltype(txrx::get_ordered(cond_ordered_attr{}, ::stdexec::prop{ txrx::require_ordered, ::std::true_type{} }))::value == true);

// ============================================================================
// 2. 通用 write_attr 与非 txrx 自定义查询、管道组合
// ============================================================================

struct custom_tag_a_t {};
struct custom_tag_b_t {};
inline constexpr custom_tag_a_t custom_tag_a{};
inline constexpr custom_tag_b_t custom_tag_b{};

struct custom_child_attr
{
	[[nodiscard]] constexpr auto query(custom_tag_a_t) const noexcept -> int { return 1; }

	template <class Env>
	[[nodiscard]] constexpr auto query(custom_tag_a_t, Env const&) const noexcept -> int { return 2; }

	[[nodiscard]] constexpr auto query(custom_tag_b_t) const noexcept -> int { return 10; }
};

struct custom_override_attr
{
	[[nodiscard]] constexpr auto query(custom_tag_a_t) const noexcept -> int { return 99; }
};

constexpr auto test_write_attr_direct = ::gbus::esp::write_attr(
	::gbus::esp::write_attr(::stdexec::just(42), custom_child_attr{}),
	custom_override_attr{});
static_assert(::stdexec::sender<decltype(test_write_attr_direct)>);
static_assert(::stdexec::sender_in<decltype(test_write_attr_direct), ::stdexec::env<>>);
static_assert(::stdexec::get_env(test_write_attr_direct).query(custom_tag_a) == 99);
// 单参覆写屏蔽子属性的多参查询
static_assert(::stdexec::get_env(test_write_attr_direct).query(custom_tag_a, ::stdexec::env<>{}) == 99);
// 未覆写查询透传到子属性
static_assert(::stdexec::get_env(test_write_attr_direct).query(custom_tag_b) == 10);

constexpr auto test_write_attr_pipe =
	::stdexec::just(42)
	| (::gbus::esp::write_attr(custom_child_attr{}) | ::gbus::esp::write_attr(custom_override_attr{}));
static_assert(::stdexec::sender<decltype(test_write_attr_pipe)>);
static_assert(::stdexec::get_env(test_write_attr_pipe).query(custom_tag_a) == 99);
static_assert(::stdexec::get_env(test_write_attr_pipe).query(custom_tag_b) == 10);

// ============================================================================
// 3. 多层惰性能力组合（标准 6 项属性）
// ============================================================================

constexpr auto base_unreliable_attrs = ::stdexec::env{
	::stdexec::prop{ txrx::get_intact, ::std::false_type{} },
	::stdexec::prop{ txrx::get_ordered, ::std::false_type{} },
	::stdexec::prop{ txrx::get_unique, ::std::true_type{} },
};

constexpr auto tcp_like_attrs = ::stdexec::env{
	::stdexec::prop{ txrx::get_intact, ::std::true_type{} },
	::stdexec::prop{ txrx::get_ordered, ::std::true_type{} },
	::stdexec::prop{ txrx::get_localized, ::std::integral_constant<::std::size_t, 1>{} },
	::stdexec::prop{ txrx::get_gapless, ::std::true_type{} },
	::stdexec::prop{ txrx::get_authentic, ::std::true_type{} },
	::stdexec::prop{ txrx::get_unique, ::std::true_type{} },
};

struct noop_activate
{
	template <class Sndr>
	constexpr auto operator()(Sndr&& s) const noexcept
	{
		return ::std::forward<Sndr>(s) | ::stdexec::then([]() noexcept {});
	}
};

constexpr auto stack_3 =
	::stdexec::just()
	| ::gbus::esp::write_attr(base_unreliable_attrs)
	| txrx::lazy_provide(txrx::get_intact, ::std::true_type{}, noop_activate{})
	| txrx::lazy_provide(
		txrx::get_ordered,
		::std::true_type{},
		::stdexec::prop{ txrx::require_intact, ::std::true_type{} },
		noop_activate{});

using stack_3_attrs_t = ::std::remove_cvref_t<decltype(::stdexec::get_env(stack_3))>;
using req_none_t = ::stdexec::env<>;
using req_ordered_t = ::stdexec::prop<txrx::require_ordered_t, ::std::true_type>;

// 下游无需求：两层惰性包装均保持休眠
static_assert(decltype(txrx::get_ordered(::stdexec::get_env(stack_3), req_none_t{}))::value == false);
static_assert(decltype(txrx::get_intact(::stdexec::get_env(stack_3), req_none_t{}))::value == false);
static_assert(decltype(txrx::get_unique(::stdexec::get_env(stack_3), req_none_t{}))::value == true);
static_assert(txrx::satisfies_all<stack_3_attrs_t, req_none_t>());

// 下游要求 ordered：激活 lazy_ordered -> 注入 require_intact -> 激活 lazy_intact
static_assert(decltype(txrx::get_ordered(::stdexec::get_env(stack_3), req_ordered_t{}))::value == true);
static_assert(decltype(txrx::get_intact(::stdexec::get_env(stack_3), req_ordered_t{}))::value == true);
static_assert(decltype(txrx::get_unique(::stdexec::get_env(stack_3), req_ordered_t{}))::value == true);
static_assert(txrx::satisfies_all<stack_3_attrs_t, req_ordered_t>());

// 单参查询仍报告底层无条件能力
static_assert(decltype(txrx::get_ordered(::stdexec::get_env(stack_3)))::value == false);
static_assert(decltype(txrx::get_intact(::stdexec::get_env(stack_3)))::value == false);
static_assert(decltype(txrx::get_unique(::stdexec::get_env(stack_3)))::value == true);

// 前置依赖缺失：直接叠加 lazy_ordered 但缺少 lazy_intact
constexpr auto stack_missing_prereq =
	::stdexec::just()
	| ::gbus::esp::write_attr(base_unreliable_attrs)
	| txrx::lazy_provide(
		txrx::get_ordered,
		::std::true_type{},
		::stdexec::prop{ txrx::require_intact, ::std::true_type{} },
		noop_activate{});
using stack_missing_attrs_t = ::std::remove_cvref_t<decltype(::stdexec::get_env(stack_missing_prereq))>;
static_assert(decltype(txrx::get_intact(::stdexec::get_env(stack_missing_prereq), req_ordered_t{}))::value == false);
static_assert(decltype(txrx::get_ordered(::stdexec::get_env(stack_missing_prereq), req_ordered_t{}))::value == false);
static_assert(!txrx::satisfies_all<stack_missing_attrs_t, req_ordered_t>());

// 底层已满足：lazy_ordered 保持休眠
constexpr auto tcp_lazy_ordered =
	::stdexec::just()
	| ::gbus::esp::write_attr(tcp_like_attrs)
	| txrx::lazy_provide(
		txrx::get_ordered,
		::std::true_type{},
		::stdexec::prop{ txrx::require_intact, ::std::true_type{} },
		noop_activate{});
static_assert(!::gbus::esp::details::txrx::should_activate<
	txrx::get_ordered_t,
	::std::true_type,
	::std::remove_cvref_t<decltype(tcp_like_attrs)>,
	req_ordered_t>());
static_assert(decltype(txrx::get_ordered(::stdexec::get_env(tcp_lazy_ordered), req_ordered_t{}))::value == true);

// sender_in 与 connect 校验
struct test_rcvr_none
{
	using receiver_concept = ::stdexec::receiver_t;
	auto set_value(auto&&...) noexcept {}
	auto set_error(auto&&) noexcept {}
	auto set_stopped() noexcept {}
	auto get_env() const noexcept { return req_none_t{}; }
};

struct test_rcvr_ordered
{
	using receiver_concept = ::stdexec::receiver_t;
	auto set_value(auto&&...) noexcept {}
	auto set_error(auto&&) noexcept {}
	auto set_stopped() noexcept {}
	auto get_env() const noexcept { return req_ordered_t{}; }
};

static_assert(::stdexec::sender_in<decltype(stack_3), req_none_t>);
static_assert(::stdexec::sender_in<decltype(stack_3), req_ordered_t>);
static_assert(requires { ::stdexec::connect(stack_3, test_rcvr_none{}); });
static_assert(requires { ::stdexec::connect(stack_3, test_rcvr_ordered{}); });
static_assert(requires { ::stdexec::connect(tcp_lazy_ordered, test_rcvr_ordered{}); });
static_assert(requires { ::stdexec::connect(::stdexec::just() | ::stdexec::let_value([]() noexcept { return stack_3; }), test_rcvr_none{}); });
static_assert(requires { ::stdexec::connect(::stdexec::just() | ::stdexec::let_value([]() noexcept { return stack_3; }), test_rcvr_ordered{}); });

// 双参能力查询穿透 stdexec::then
constexpr auto stack_then = stack_3 | ::stdexec::then([]() noexcept {});
static_assert(decltype(txrx::get_ordered(::stdexec::get_env(stack_then), req_ordered_t{}))::value == true);
static_assert(decltype(txrx::get_intact(::stdexec::get_env(stack_then), req_ordered_t{}))::value == true);
static_assert(decltype(txrx::get_ordered(::stdexec::get_env(stack_then), req_none_t{}))::value == false);

// ============================================================================
// 4. 自定义属性与自定义 property_list（验证无 6 属性硬编码）
// ============================================================================

struct require_encrypted_t : txrx::requirement_query<require_encrypted_t, txrx::bool_property_policy> {};
inline constexpr require_encrypted_t require_encrypted{};
struct get_encrypted_t : txrx::capability_query<get_encrypted_t, require_encrypted_t> {};
inline constexpr get_encrypted_t get_encrypted{};

struct require_burst_limit_t : txrx::requirement_query<require_burst_limit_t, txrx::upper_bound_property_policy<::std::size_t>> {};
inline constexpr require_burst_limit_t require_burst_limit{};
struct get_burst_limit_t : txrx::capability_query<get_burst_limit_t, require_burst_limit_t> {};
inline constexpr get_burst_limit_t get_burst_limit{};

using custom_prop_list = txrx::property_list<get_encrypted_t, get_burst_limit_t>;

constexpr auto custom_base_attrs = ::stdexec::env{
	::stdexec::prop{ get_encrypted, ::std::false_type{} },
	::stdexec::prop{ get_burst_limit, ::std::integral_constant<::std::size_t, 2>{} },
};

constexpr auto custom_stack =
	::stdexec::just()
	| ::gbus::esp::write_attr(custom_base_attrs)
	| txrx::lazy_provide(
		get_encrypted,
		::std::true_type{},
		::stdexec::prop{ require_burst_limit, ::std::integral_constant<::std::size_t, 4>{} },
		custom_prop_list{},
		noop_activate{});

using custom_stack_attrs_t = ::std::remove_cvref_t<decltype(::stdexec::get_env(custom_stack))>;
using req_enc_t = ::stdexec::prop<require_encrypted_t, ::std::true_type>;

static_assert(decltype(require_encrypted(::stdexec::prop{ require_encrypted, ::std::true_type{} }))::value == true);
static_assert(decltype(get_encrypted(::stdexec::get_env(custom_stack)))::value == false);
static_assert(decltype(get_encrypted(::stdexec::get_env(custom_stack), req_enc_t{}))::value == true);
static_assert(txrx::satisfies_all<custom_stack_attrs_t, req_enc_t, custom_prop_list>());

constexpr auto custom_check_helper = []() consteval {
	txrx::check_requirements<custom_stack_attrs_t, req_enc_t, custom_prop_list>();
	return true;
};
static_assert(custom_check_helper());

// ============================================================================
// 5. 模拟真实端口接入模式（bt_like_port / tcp_like_port）
// ============================================================================

struct bt_like_port
{
	static constexpr auto attrs = ::stdexec::env{
		::stdexec::prop{ txrx::get_intact, ::std::true_type{} },
		::stdexec::prop{ txrx::get_ordered, ::std::false_type{} },
		::stdexec::prop{ txrx::get_localized, ::std::integral_constant<::std::size_t, 1>{} },
		::stdexec::prop{ txrx::get_gapless, ::std::false_type{} },
		::stdexec::prop{ txrx::get_authentic, ::std::true_type{} },
		::stdexec::prop{ txrx::get_unique, ::std::true_type{} },
	};

	[[nodiscard]] constexpr auto send() const noexcept
	{
		return ::stdexec::just()
			| ::gbus::esp::write_attr(attrs)
			| txrx::lazy_provide(
				txrx::get_ordered,
				::std::true_type{},
				::stdexec::prop{ txrx::require_intact, ::std::true_type{} },
				noop_activate{});
	}
};

constexpr auto bt_send = bt_like_port{}.send();
using bt_send_attrs_t = ::std::remove_cvref_t<decltype(::stdexec::get_env(bt_send))>;
static_assert(txrx::satisfies_all<bt_send_attrs_t, req_none_t>());
static_assert(txrx::satisfies_all<bt_send_attrs_t, req_ordered_t>());
static_assert(decltype(txrx::get_ordered(::stdexec::get_env(bt_send)))::value == false);
static_assert(decltype(txrx::get_ordered(::stdexec::get_env(bt_send), req_ordered_t{}))::value == true);

constexpr auto tcp_check_helper = []() consteval {
	txrx::check_requirements<::std::remove_cvref_t<decltype(tcp_like_attrs)>, req_ordered_t>();
	return true;
};
static_assert(tcp_check_helper());
} // namespace
