// link 变换的组合：
//   TCP 类理想字节流（socketpair）：length_prefix
//   原始 UART（内存模拟，可注入丢字节、翻转比特、凭空多出字节）：fragment<discard_bottom<coded<cobs<uart>, crc16>>>
#include <ibus/link/cobs.hpp>
#include <ibus/link/coded.hpp>
#include <ibus/link/fragment.hpp>
#include <ibus/link/length_prefix.hpp>
#include <ibus/sock.hpp>

#include <cstdio>
#include <algorithm>
#include <cstring>
#include <deque>
#include <string_view>
#include <vector>

#include <sys/socket.h>
#include <unistd.h>

using namespace ibus;
using namespace ::nagisa::txrx;

// socketpair(AF_UNIX, SOCK_STREAM)：理想字节流
struct stream : sock::port {
	static constexpr link::properties properties{
		.framed = false, .authentic = true, .intact = true, .ordered = true, .gapless = true,
		.atomic = false, .localized = 0, .check_bits = 0, .mtu = 0, .emit = link::emit::prefix,
	};
};

// 原始 UART 的模拟：保序，可能丢、错、多出字节。send 一次最多发 7 字节（模拟只发出前缀）
struct uart {
	static constexpr link::properties properties{
		.framed = false, .authentic = false, .intact = false, .ordered = true, .gapless = false,
		.atomic = false, .localized = 0, .check_bits = 0, .mtu = 0, .emit = link::emit::prefix,
	};
	std::deque<std::byte>* wire;
	std::size_t sent = 0;
	std::vector<std::size_t> drop, flip, insert;  // 按发出字节的序号注入

	struct out { std::span<std::byte const> d; };
	struct in { std::span<std::byte> d; };
	out outgoing_pack(std::span<std::byte const> d) const noexcept { return {d}; }
	in incoming_pack(std::span<std::byte> d) const noexcept { return {d}; }

	auto communicate(out p) {
		std::size_t n = p.d.size() < 7 ? p.d.size() : 7;
		for (std::size_t i = 0; i < n; ++i, ++sent) {
			auto hit = [&](auto& v) { return std::find(v.begin(), v.end(), sent) != v.end(); };
			if (hit(insert)) wire->push_back(std::byte{0x5A});
			if (hit(drop)) continue;
			wire->push_back(hit(flip) ? p.d[i] ^ std::byte{0x10} : p.d[i]);
		}
		return stdexec::just(n);
	}
	auto communicate(in p) {
		std::size_t n = 0;
		while (n < p.d.size() && !wire->empty()) {
			p.d[n++] = wire->front();
			wire->pop_front();
		}
		return stdexec::just(n);
	}
};

// 编译期：组合是否成立由性质决定
using crc16 = link::crc16_ccitt_false;
using uart_frames = link::cobs<uart, 64>;
using uart_checked = link::coded<uart_frames, crc16>;
using uart_clean = link::discard_bottom<uart_checked>;
using uart_link = link::fragment<uart_clean, 4096>;

static_assert(link::ideal_stream<stream> && !link::ideal_stream<uart>);           // UART 上不能用长度前缀
static_assert(!link::framed_port<uart>);                                          // 字节流上不能直接套编解码：没有单元
static_assert(!link::properties_of<uart_frames>.atomic);                          // UART 有错 ⇒ cobs 只给 localized(2)
static_assert(link::properties_of<link::cobs<stream, 64>>.atomic);                 // 下层无错 ⇒ cobs 给 atomic
static_assert(!link::checked_frames<uart_frames> && link::checked_frames<uart_checked>);  // 丢弃 ⊥ 之前要先能检测
static_assert(!link::atomic_frames<uart_checked> && link::atomic_frames<uart_clean>);      // 分片要求 atomic：丢弃 ⊥ 之后才有
static_assert(uart_link::with_seq && uart_link::header == 3);                     // discard 破坏 gapless ⇒ 分片头带 seq
static_assert(!link::fragment<link::length_prefix<stream, 64>, 4096>::with_seq);   // 下层 gapless ⇒ 只要 1 字节头
static_assert(link::properties_of<uart_link>.atomic && link::properties_of<uart_link>.intact && !link::properties_of<uart_link>.gapless);

static std::vector<std::byte> message(char tag, std::size_t n) {
	std::vector<std::byte> v(n);
	for (std::size_t i = 0; i < n; ++i) v[i] = std::byte((tag + i * 7) & 0xFF);  // 含 0 字节，测试 COBS
	return v;
}

static void check(char const* what, std::span<std::byte const> got, std::vector<std::byte> const& want) {
	bool ok = std::ranges::equal(got, want);
	std::printf("  %-28s %zu 字节 %s\n", what, got.size(), ok ? "一致" : "不一致");
}

int main() {
	try {
		// 1. 理想字节流 + 长度前缀
		std::printf("length_prefix<socketpair>\n");
		int sv[2];
		::socketpair(AF_UNIX, SOCK_STREAM, 0, sv);
		stream a{{sv[0]}}, b{{sv[1]}};
		link::length_prefix<stream, 4096> la{a}, lb{b};
		auto m1 = message('a', 5), m2 = message('b', 3000), m3 = message('c', 0);
		for (auto* m : {&m1, &m2, &m3}) stdexec::sync_wait(communicate(la, outgoing_pack(la, std::span<std::byte const>(*m))));
		for (auto* m : {&m1, &m2, &m3}) {
			auto [got] = stdexec::sync_wait(communicate(lb, incoming_pack(lb))).value();
			check("消息", got, *m);
		}
		::close(sv[0]);
		::close(sv[1]);

		// 2. 原始 UART：cobs → crc → fragment，消息大于单元 MTU
		std::printf("fragment<discard_bottom<coded<cobs<uart>, crc16>>>（cobs mtu 64，分片 %zu 字节）\n", uart_link::chunk);
		std::deque<std::byte> wire;
		uart tx{&wire, 0, {}, {}, {}}, rx{&wire, 0, {}, {}, {}};
		uart_frames ca{tx}, cb{rx};
		uart_checked ka{ca}, kb{cb};
		uart_clean da{ka}, db{kb};
		uart_link fa{da}, fb{db};

		auto u1 = message('x', 10), u2 = message('y', 300), u3 = message('z', 120), u4 = message('w', 40);
		// 第 2 条消息中途：翻转一个比特、丢一个字节；第 4 条消息前：凭空插入一个字节
		std::size_t before2 = 0;
		{
			std::deque<std::byte> probe;
			uart t{&probe, 0, {}, {}, {}};
			uart_frames c{t};
			uart_checked k{c};
			uart_clean d{k};
			uart_link f{d};
			stdexec::sync_wait(communicate(f, outgoing_pack(f, std::span<std::byte const>(u1))));
			before2 = t.sent;  // 第 1 条消息占用的线上字节数
		}
		tx.flip = {before2 + 100};
		tx.drop = {before2 + 200};
		for (auto* m : {&u1, &u2, &u3}) stdexec::sync_wait(communicate(fa, outgoing_pack(fa, std::span<std::byte const>(*m))));
		tx.insert = {tx.sent};
		stdexec::sync_wait(communicate(fa, outgoing_pack(fa, std::span<std::byte const>(u4))));
		std::printf("  线上 %zu 字节（翻转 1 位、丢 1 字节、插入 1 字节）\n", wire.size());

		std::vector<std::vector<std::byte>> got;
		// 收到线上没有数据为止（模拟 UART 的 receive 返回 0 ⇒ ECONNRESET）
		for (;;) {
			try {
				auto [s] = stdexec::sync_wait(communicate(fb, incoming_pack(fb))).value();
				got.emplace_back(s.begin(), s.end());
			} catch (int) {
				break;
			}
		}
		std::printf("  收到 %zu 条消息；discard_bottom 丢弃 %zu 个单元，fragment 丢弃 %zu 条消息\n", got.size(), db.dropped, fb.dropped);
		for (auto& g : got) {
			char const* name = g == u1 ? "第 1 条" : g == u2 ? "第 2 条" : g == u3 ? "第 3 条" : g == u4 ? "第 4 条" : "错误的消息";
			std::printf("  %-28s %zu 字节\n", name, g.size());
		}
	} catch (int e) {
		std::printf("error: %s\n", std::strerror(e));
	}
}
