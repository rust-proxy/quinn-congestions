//! Hysteria Brutal congestion control for Quinn's rate-based pacer.

use std::{
	any::Any,
	num::NonZeroU64,
	sync::{Arc, OnceLock},
	time::{Duration, Instant},
};

use quinn::congestion::{Controller, ControllerFactory, ControllerMetrics, Cubic, CubicConfig, SpaceId};
use quinn_proto::RttEstimator;

/// Build one factory per connection. All its paths start with Quinn's default
/// CUBIC and switch to Brutal when the negotiated upload rate is set.
#[derive(Debug, Default)]
pub struct BrutalConfig {
	rate: OnceLock<NonZeroU64>,
	disable_loss_compensation: bool,
}

impl BrutalConfig {
	pub fn new(disable_loss_compensation: bool) -> Self {
		Self {
			disable_loss_compensation,
			..Self::default()
		}
	}

	/// Set the target goodput in bytes per second, once authentication
	/// succeeds.
	pub fn activate(&self, rate: NonZeroU64) -> Result<(), NonZeroU64> {
		self.rate.set(rate)
	}
}

impl ControllerFactory for BrutalConfig {
	fn build(self: Arc<Self>, now: Instant, current_mtu: u16) -> Box<dyn Controller> {
		Box::new(Brutal::new(self, now, current_mtu))
	}
}

#[derive(Clone, Copy, Default)]
struct Slot {
	second: u64,
	acked:  u32,
	lost:   u32,
}

#[derive(Clone)]
struct Brutal {
	config: Arc<BrutalConfig>,
	cubic:  Cubic,
	epoch:  Instant,
	mtu:    u16,
	rtt:    Duration,
	slots:  [Slot; 5],
	second: u64,
}

impl Brutal {
	fn new(config: Arc<BrutalConfig>, now: Instant, mtu: u16) -> Self {
		Self {
			config,
			cubic: Cubic::new(Arc::new(CubicConfig::default()), now, mtu),
			epoch: now,
			mtu,
			rtt: Duration::ZERO,
			slots: [Slot::default(); 5],
			second: 0,
		}
	}

	fn sample(&mut self, now: Instant, acked: bool) {
		if self.config.disable_loss_compensation {
			return;
		}
		self.second = self.second.max(now.saturating_duration_since(self.epoch).as_secs());
		let slot = &mut self.slots[(self.second % 5) as usize];
		if slot.second != self.second {
			*slot = Slot {
				second: self.second,
				..Slot::default()
			};
		}
		let count = if acked { &mut slot.acked } else { &mut slot.lost };
		*count = count.saturating_add(1);
	}

	fn pacing_rate(&self, target: NonZeroU64) -> u64 {
		let target = target.get();
		if self.config.disable_loss_compensation {
			return target;
		}
		let (mut acked, mut lost) = (0u64, 0u64);
		for slot in &self.slots {
			if self.second - slot.second < 5 {
				acked += u64::from(slot.acked);
				lost += u64::from(slot.lost);
			}
		}
		let total = acked + lost;
		if total < 50 || lost == 0 {
			return target;
		}
		// Divide by the packet ACK ratio, floored at 80%.
		let (num, den) = if acked * 5 < total * 4 { (5, 4) } else { (total, acked) };
		(u128::from(target) * u128::from(num) / u128::from(den)).min(u128::from(u64::MAX)) as u64
	}

	fn brutal_window(&self, rate: u64) -> u64 {
		if self.rtt.is_zero() {
			return 10240;
		}
		let bytes = self.rtt.as_nanos().saturating_mul(u128::from(rate) * 2) / 1_000_000_000;
		bytes.clamp(u128::from(self.mtu), u128::from(u64::MAX)) as u64
	}
}

impl Controller for Brutal {
	fn on_ack(
		&mut self,
		now: Instant,
		sent: Instant,
		bytes: u64,
		pn: u64,
		space: SpaceId,
		app_limited: bool,
		rtt: &RttEstimator,
	) {
		self.rtt = rtt.get();
		if self.config.rate.get().is_some() {
			self.sample(now, true);
		} else {
			self.cubic.on_ack(now, sent, bytes, pn, space, app_limited, rtt);
		}
	}

	fn on_congestion_event(
		&mut self,
		now: Instant,
		sent: Instant,
		persistent: bool,
		ecn: bool,
		lost_bytes: u64,
		largest: u64,
		space: SpaceId,
	) {
		if self.config.rate.get().is_none() {
			self.cubic
				.on_congestion_event(now, sent, persistent, ecn, lost_bytes, largest, space);
		}
	}

	fn on_packet_lost(&mut self, _bytes: u16, _pn: u64, _space: SpaceId, now: Instant) {
		if self.config.rate.get().is_some() {
			self.sample(now, false);
		}
	}

	fn on_spurious_congestion_event(&mut self) {
		if self.config.rate.get().is_none() {
			self.cubic.on_spurious_congestion_event();
		}
	}

	fn on_mtu_update(&mut self, mtu: u16) {
		self.mtu = mtu;
		self.cubic.on_mtu_update(mtu);
	}

	fn window(&self) -> u64 {
		self.config
			.rate
			.get()
			.map_or_else(|| self.cubic.window(), |&target| self.brutal_window(self.pacing_rate(target)))
	}

	fn metrics(&self) -> ControllerMetrics {
		let Some(&target) = self.config.rate.get() else {
			return self.cubic.metrics();
		};
		let rate = self.pacing_rate(target);
		let mut metrics = ControllerMetrics::default();
		metrics.congestion_window = self.brutal_window(rate);
		metrics.pacing_rate = Some(rate);
		metrics
	}

	fn initial_window(&self) -> u64 {
		self.config.rate.get().map_or_else(|| self.cubic.initial_window(), |_| 10240)
	}

	fn clone_box(&self) -> Box<dyn Controller> {
		Box::new(self.clone())
	}

	fn into_any(self: Box<Self>) -> Box<dyn Any> {
		self
	}
}

#[cfg(test)]
mod tests {
	use super::*;

	#[test]
	fn activation_and_loss_compensation() {
		let now = Instant::now();
		let cfg = Arc::new(BrutalConfig::default());
		let mut cc = Brutal::new(cfg.clone(), now, 1400);
		assert_eq!(cc.metrics().pacing_rate, None);
		let rate = NonZeroU64::new(900_000).unwrap();
		cfg.activate(rate).unwrap();
		assert_eq!(cc.window(), 10240);
		cc.rtt = Duration::from_millis(40);
		for _ in 0..45 {
			cc.sample(now, true);
		}
		for pn in 0..4 {
			cc.on_packet_lost(30, pn, SpaceId::Data, now);
		}
		assert_eq!(cc.metrics().pacing_rate, Some(900_000)); // 49 samples
		cc.on_packet_lost(1200, 4, SpaceId::Data, now);
		assert_eq!(cc.metrics().pacing_rate, Some(1_000_000));
		assert_eq!(cc.window(), 80_000);
		for pn in 5..55 {
			cc.on_packet_lost(1200, pn, SpaceId::Data, now);
		}
		assert_eq!(cc.metrics().pacing_rate, Some(1_125_000));
		cc.sample(now + Duration::from_secs(5), true);
		assert_eq!(cc.metrics().pacing_rate, Some(900_000));
		assert_eq!(cc.window(), 72_000);
	}

	#[test]
	fn compensation_can_be_disabled_and_path_samples_are_independent() {
		let now = Instant::now();
		let cfg = Arc::new(BrutalConfig::new(true));
		cfg.activate(NonZeroU64::new(1000).unwrap()).unwrap();
		let mut cc = Brutal::new(cfg.clone(), now, 1200);
		cc.rtt = Duration::from_millis(1);
		for pn in 0..60 {
			cc.on_packet_lost(1200, pn, SpaceId::Data, now);
		}
		assert_eq!(cc.metrics().pacing_rate, Some(1000));
		cc.on_mtu_update(1350);
		assert_eq!(cc.window(), 1350);
		assert_eq!(cfg.build(now, 1200).window(), 10240);
	}

	#[test]
	fn all_loss_at_max_rate_saturates_and_new_path_starts_fresh() {
		let now = Instant::now();
		let cfg = Arc::new(BrutalConfig::default());
		let mut first = Brutal::new(cfg.clone(), now, 1200);
		let target = NonZeroU64::new(u64::MAX - 1).unwrap();
		cfg.activate(target).unwrap();
		for pn in 0..50 {
			first.on_packet_lost(1200, pn, SpaceId::Data, now);
		}
		first.rtt = Duration::MAX;
		assert_eq!(first.metrics().pacing_rate, Some(u64::MAX));
		assert_eq!(first.window(), u64::MAX);
		assert_eq!(cfg.build(now, 1200).metrics().pacing_rate, Some(target.get()));
	}
}
