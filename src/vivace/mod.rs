//! PCC Vivace rate control, based on the PCC project's NSDI-2018 sender.
//!
//! Each path starts at the reference sender's first monitor rate (1.6 Mbit/s).
//! Probe pairs and the base-rate reference are measured in send order. A
//! completed round waits for Quinn's packet outcomes; intervening traffic
//! continues at the base rate. Key discard or a long idle gap invalidates
//! the round. Utility uses actual QUIC bytes, packet loss fraction and, in
//! latency mode, one RTT sample per ACK timestamp per interval.
//!
//! Quinn owns packet sizing and loss detection. The flight window allows two
//! pacing-rate RTTs with an initial-window floor and a 100,000-datagram cap.
//! Persistent congestion collapses the window to two datagrams, and a
//! successful hibernation probe resumes rate search. ECN is an explicit
//! backoff signal. Startup consumes a finite allowance of 50 lost packets;
//! majority loss triggers backoff even during startup.

mod policy;

use std::{
	any::Any,
	collections::BTreeMap,
	sync::Arc,
	time::{Duration, Instant},
};

use policy::{BYTES_PER_MBIT, Measurement, Policy};
use quinn::congestion::{Controller, ControllerFactory, ControllerMetrics, SpaceId};
use quinn_proto::RttEstimator;

/// Select the utility function used by a new Vivace path.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum VivaceConfig {
	/// The default NSDI-2018 sender, sensitive to packet loss.
	#[default]
	Loss,
	/// Include the slope of packet RTT against send time in the utility.
	Latency,
}

impl ControllerFactory for VivaceConfig {
	fn build(self: Arc<Self>, _now: Instant, current_mtu: u16) -> Box<dyn Controller> {
		Box::new(Vivace::new(*self, current_mtu))
	}
}

#[derive(Clone, Default)]
struct Interval {
	rate:       f64,
	first:      Option<Instant>,
	last:       Option<Instant>,
	packets:    u32,
	target:     u32,
	bytes:      u64,
	last_bytes: u16,
	lost:       u32,
	ack_sample: Option<(Instant, Instant)>,
	// Online least squares for RTT (y) as a function of send time (x).
	// Times are seconds relative to this interval, independent of ACK order.
	count:      u32,
	mean_x:     f64,
	mean_y:     f64,
	xx:         f64,
	xy:         f64,
}

impl Interval {
	fn sent(&mut self, now: Instant, bytes: u16) {
		self.first.get_or_insert(now);
		self.last = Some(now);
		self.last_bytes = bytes;
		self.packets += 1;
		self.bytes += u64::from(bytes);
	}

	fn ack(&mut self, sent: Instant, now: Instant) {
		// A QUIC ACK can acknowledge a whole burst. Use its newest send
		// timestamp per interval, rather than inventing a falling RTT trend
		// from many packets that share one ACK arrival time.
		if let Some((arrival, newest)) = &mut self.ack_sample {
			if *arrival == now {
				*newest = (*newest).max(sent);
				return;
			}
			self.flush_sample();
		}
		self.ack_sample = Some((now, sent));
	}

	fn flush_sample(&mut self) {
		let Some((now, sent)) = self.ack_sample.take() else {
			return;
		};
		let x = sent.saturating_duration_since(self.first.unwrap_or(sent)).as_secs_f64();
		let y = now.saturating_duration_since(sent).as_secs_f64();
		self.count += 1;
		let dx = x - self.mean_x;
		self.mean_x += dx / f64::from(self.count);
		self.mean_y += (y - self.mean_y) / f64::from(self.count);
		self.xx += dx * (x - self.mean_x);
		self.xy += dx * (y - self.mean_y);
	}

	fn measurement(&mut self) -> Measurement {
		self.flush_sample();
		// Include serialization of the final packet; Quinn can send multiple
		// packets with identical timestamps.
		let elapsed = self.last.zip(self.first).map_or(Duration::ZERO, |(last, first)| last - first);
		let seconds = elapsed.as_secs_f64() + f64::from(self.last_bytes) / (self.rate * BYTES_PER_MBIT);
		Measurement {
			rate:       self.rate,
			throughput: self.bytes as f64 * 8.0 / (1024.0 * 1024.0) / seconds,
			packets:    self.packets,
			lost:       self.lost,
			rtt_slope:  if self.xx > 0.0 { self.xy / self.xx } else { 0.0 },
		}
	}
}

/// Per-path controller created by [`VivaceConfig`].
#[derive(Clone)]
pub struct Vivace {
	policy:         Policy,
	mtu:            u16,
	rtt:            Option<Duration>,
	intervals:      Vec<Interval>,
	sending:        usize,
	// Contains only useful packets in the current round (at most 5 * 3000).
	pending:        BTreeMap<(SpaceId, u64), usize>,
	app_idle:       bool,
	last_sent:      Option<Instant>,
	recovery_start: Option<Instant>,
	persistent:     bool,
}

impl Vivace {
	fn new(mode: VivaceConfig, mtu: u16) -> Self {
		let mut cc = Self {
			policy: Policy::new(mode),
			mtu,
			rtt: None,
			intervals: Vec::new(),
			sending: 0,
			pending: BTreeMap::new(),
			app_idle: false,
			last_sent: None,
			recovery_start: None,
			persistent: false,
		};
		cc.start_round();
		cc
	}

	fn start_round(&mut self) {
		self.pending.clear();
		self.sending = 0;
		self.intervals.clear();
		let mut period = self.rtt.unwrap_or(Duration::from_millis(100));
		if period > Duration::from_secs(1) {
			period = Duration::from_millis(300);
		}
		for rate in self.policy.schedule() {
			let packets = period.as_secs_f64() * rate * BYTES_PER_MBIT / f64::from(self.mtu.max(1));
			let target = if self.policy.hibernating() {
				1
			} else {
				packets.clamp(10.0, 3000.0) as u32
			};
			self.intervals.push(Interval {
				rate,
				target,
				..Interval::default()
			});
		}
	}

	fn rate(&self) -> u64 {
		let mbps = self.intervals.get(self.sending).map_or(self.policy.base, |mi| mi.rate);
		(mbps * BYTES_PER_MBIT).round() as u64
	}

	fn finish_if_ready(&mut self) {
		if self.sending == self.intervals.len() && self.pending.is_empty() {
			let samples: Vec<_> = self.intervals.iter_mut().map(Interval::measurement).collect();
			self.policy.finish(&samples);
			self.start_round();
		}
	}
}

impl Controller for Vivace {
	fn on_packet_sent(&mut self, now: Instant, bytes: u16, pn: u64, space: SpaceId) {
		if bytes == 0 {
			return;
		}
		let rtt = self.rtt.unwrap_or(Duration::from_millis(100));
		let idle = self.app_idle
			&& self.last_sent.is_some_and(|last| {
				let limit = rtt
					.saturating_mul(2)
					.max(Duration::from_secs_f64(4.0 * f64::from(self.mtu) / self.rate() as f64));
				now.saturating_duration_since(last) > limit
			});
		self.app_idle = false;
		self.last_sent = Some(now);
		// A path validation or key transition may suppress feedback. Abandon
		// an unscorable round instead of treating missing ACKs as packet loss.
		let expired =
			self.sending == self.intervals.len()
				&& self.intervals.last().and_then(|mi| mi.last).is_some_and(|last| {
					now.saturating_duration_since(last) > rtt.saturating_mul(4).max(Duration::from_secs(1))
				});
		if idle || expired {
			let old_rate = self.rate();
			self.start_round();
			if self.rate() != old_rate {
				// This packet has already been paced at the old probe rate.
				return;
			}
		}
		if let Some(mi) = self.intervals.get_mut(self.sending) {
			mi.sent(now, bytes);
			self.pending.insert((space, pn), self.sending);
			if mi.packets == mi.target {
				self.sending += 1;
			}
		}
	}

	fn on_ack(
		&mut self,
		now: Instant,
		sent: Instant,
		_bytes: u64,
		pn: u64,
		space: SpaceId,
		_app_limited: bool,
		rtt: &RttEstimator,
	) {
		self.rtt = Some(rtt.get());
		if self.recovery_start.is_some_and(|start| sent > start) {
			self.persistent = false;
		}
		if let Some(index) = self.pending.remove(&(space, pn)) {
			self.intervals[index].ack(sent, now);
		}
	}

	fn on_end_acks(&mut self, _now: Instant, _in_flight: u64, _app_limited: bool, _largest: Option<u64>, _space: SpaceId) {
		self.finish_if_ready();
	}

	fn on_app_limited(&mut self, _in_flight: u64) {
		self.app_idle = true;
	}

	fn on_packet_lost(&mut self, _bytes: u16, pn: u64, space: SpaceId, _now: Instant) {
		if let Some(index) = self.pending.remove(&(space, pn)) {
			self.intervals[index].lost += 1;
			self.finish_if_ready();
		}
	}

	fn on_packet_discarded(&mut self, _bytes: u16, pn: u64, space: SpaceId) {
		if self.pending.contains_key(&(space, pn)) {
			self.start_round();
		}
	}

	fn on_congestion_event(
		&mut self,
		now: Instant,
		sent: Instant,
		persistent: bool,
		ecn: bool,
		_lost_bytes: u64,
		_largest: u64,
		_space: SpaceId,
	) {
		// Loss has already been attributed to individual monitor intervals.
		if !(persistent || ecn) {
			return;
		}
		if self.recovery_start.is_some_and(|start| sent <= start) && (!persistent || self.persistent) {
			return;
		}
		self.recovery_start = Some(now);
		self.persistent |= persistent;
		if persistent {
			self.policy.back_off(true);
		} else {
			self.policy.reduce_rate(self.rate() as f64 / BYTES_PER_MBIT);
		}
		self.start_round();
	}

	fn on_mtu_update(&mut self, mtu: u16) {
		self.mtu = mtu;
	}

	fn initial_window(&self) -> u64 {
		let mtu = u64::from(self.mtu);
		(10 * mtu).min(14720u64.max(2 * mtu))
	}

	fn window(&self) -> u64 {
		if self.persistent {
			return 2 * u64::from(self.mtu);
		}
		let bytes = self
			.rtt
			.map_or(0, |rtt| (2.0 * self.rate() as f64 * rtt.as_secs_f64()) as u64);
		bytes.clamp(self.initial_window(), 100_000 * u64::from(self.mtu))
	}

	fn metrics(&self) -> ControllerMetrics {
		let mut metrics = ControllerMetrics::default();
		metrics.congestion_window = self.window();
		metrics.pacing_rate = Some(self.rate());
		metrics.send_quantum = Some(u64::from(self.mtu));
		metrics
	}

	fn clone_box(&self) -> Box<dyn Controller> {
		Box::new(self.clone())
	}

	fn into_any(self: Box<Self>) -> Box<dyn Any> {
		self
	}
}
