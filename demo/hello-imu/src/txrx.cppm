module;

#include <concepts>
#include <cstddef>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>

export module imu.txrx;

namespace txrx::detail
{
template <class T, class ValueType>
concept constant_wrapper_of = requires {
	{ T::value };
	requires ::std::same_as<::std::remove_cvref_t<decltype(T::value)>, ValueType>;
	typename ::std::integral_constant<ValueType, T::value>;
};

template <class Env, class Query>
concept has_query_member = requires(Env const& env, Query query) {
	env.query(query);
};

template <class Env, class Query>
concept has_static_query = requires(Query query) {
	::std::remove_cvref_t<Env>::query(query);
};

template <class Derived, class ValueType, ValueType Default>
struct property_query
{
	using value_type = ValueType;
	static constexpr ValueType default_value = Default;

	template <class Env>
		requires has_query_member<Env, Derived>
			&& constant_wrapper_of<
				::std::remove_cvref_t<decltype(::std::declval<Env const&>().query(::std::declval<Derived const&>()))>,
				ValueType>
	[[nodiscard]] static constexpr auto operator()(Env const&) noexcept
	{
		using result_t = ::std::remove_cvref_t<
			decltype(::std::declval<Env const&>().query(::std::declval<Derived const&>()))>;
		return ::std::integral_constant<ValueType, result_t::value>{};
	}

	template <class Env>
		requires has_static_query<Env, Derived>
			&& (!constant_wrapper_of<
				::std::remove_cvref_t<decltype(::std::remove_cvref_t<Env>::query(::std::declval<Derived const&>()))>,
				ValueType>)
			&& ::std::same_as<
				::std::remove_cvref_t<decltype(::std::remove_cvref_t<Env>::query(::std::declval<Derived const&>()))>,
				ValueType>
	[[nodiscard]] static constexpr auto operator()(Env const&) noexcept
	{
		constexpr ValueType v = ::std::remove_cvref_t<Env>::query(Derived{});
		return ::std::integral_constant<ValueType, v>{};
	}

	template <class Env>
		requires (!has_query_member<Env, Derived>)
	[[nodiscard]] static constexpr auto operator()(Env const&) noexcept
	{
		return ::std::integral_constant<ValueType, Default>{};
	}

	[[nodiscard]] static constexpr auto operator()() noexcept
	{
		return ::stdexec::read_env(Derived{});
	}

	[[nodiscard]] static consteval auto query(::stdexec::forwarding_query_t) noexcept -> bool
	{
		return true;
	}
};
} // namespace txrx::detail

export namespace txrx
{
// intact: sent packets are correct/uncorrupted (default: false)
struct get_intact_t : detail::property_query<get_intact_t, bool, false> {};
inline constexpr get_intact_t get_intact{};

// ordered: sent packets are ordered (default: false)
struct get_ordered_t : detail::property_query<get_ordered_t, bool, false> {};
inline constexpr get_ordered_t get_ordered{};

// localized: number of errors a single underlying error amplifies to; 0 = unbounded (default: 0)
struct get_localized_t : detail::property_query<get_localized_t, ::std::size_t, 0> {};
inline constexpr get_localized_t get_localized{};

// gapless: sent packets are never lost (default: false)
struct get_gapless_t : detail::property_query<get_gapless_t, bool, false> {};
inline constexpr get_gapless_t get_gapless{};

// authentic: receiver never receives spurious/noise packets (default: false)
struct get_authentic_t : detail::property_query<get_authentic_t, bool, false> {};
inline constexpr get_authentic_t get_authentic{};

// unique: sent packets are never duplicated (default: false)
struct get_unique_t : detail::property_query<get_unique_t, bool, false> {};
inline constexpr get_unique_t get_unique{};
} // namespace txrx

static_assert(::stdexec::forwarding_query(::txrx::get_intact));
static_assert(::stdexec::forwarding_query(::txrx::get_ordered));
static_assert(::stdexec::forwarding_query(::txrx::get_localized));
static_assert(::stdexec::forwarding_query(::txrx::get_gapless));
static_assert(::stdexec::forwarding_query(::txrx::get_authentic));
static_assert(::stdexec::forwarding_query(::txrx::get_unique));

static_assert(decltype(::txrx::get_intact(::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::get_ordered(::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::get_localized(::stdexec::env<>{}))::value == 0);
static_assert(decltype(::txrx::get_gapless(::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::get_authentic(::stdexec::env<>{}))::value == false);
static_assert(decltype(::txrx::get_unique(::stdexec::env<>{}))::value == false);

static_assert(decltype(::txrx::get_ordered(::stdexec::prop{ ::txrx::get_ordered, ::std::true_type{} }))::value == true);
static_assert(decltype(::txrx::get_localized(::stdexec::prop{ ::txrx::get_localized, ::std::integral_constant<::std::size_t, 1>{} }))::value == 1);

module : private;
