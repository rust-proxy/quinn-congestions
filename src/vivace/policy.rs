use rand::{RngExt, SeedableRng};
use rand_pcg::Pcg32;

use super::VivaceConfig;

// The reference sender expresses its commands in decimal Mbit/s and its
// measured utility in Mibit/s. Keep the two conversions at the I/O boundary.
pub(super) const BYTES_PER_MBIT: f64 = 125_000.0;
const MIN_BASE: f64 = 1.3;
const MAX_RATE: f64 = 1024.0;

#[derive(Clone, Copy, Debug)]
pub(super) struct Measurement {
	pub rate:       f64,
	pub throughput: f64,
	pub packets:    u32,
	pub lost:       u32,
	pub rtt_slope:  f64,
}

impl Measurement {
	pub(super) fn loss(self) -> f64 {
		f64::from(self.lost) / f64::from(self.packets)
	}

	pub(super) fn utility(self, mode: VivaceConfig, loss: f64) -> f64 {
		let loss_weight = if loss <= 0.03 { 1.0 } else { 11.35 };
		let delay = match mode {
			VivaceConfig::Loss => 0.0,
			VivaceConfig::Latency => 11330.0 * (self.rtt_slope * 50.0).trunc() / 50.0,
		};
		self.throughput.powf(0.9) - self.throughput * (loss_weight * loss + delay)
	}
}

#[derive(Clone, Debug)]
enum Phase {
	Startup { last_utility: f64, ignore_losses: u32 },
	Probe,
	Move { reference: Measurement },
	Hibernate,
}

#[derive(Clone, Default)]
struct Gradient {
	previous:  f64,
	trend:     u32,
	amplifier: f64,
	boundary:  f64,
	swing:     u8,
}

impl Gradient {
	fn step(&mut self, gradient: f64, base: f64) -> f64 {
		let reversal = self.previous * gradient < 0.0;
		if reversal {
			self.amplifier = 0.0;
			self.boundary = 0.0;
			self.swing = (self.swing + 1).min(2);
			self.trend = 0;
		}
		let a = self.amplifier;
		let gain = if a < 3.0 {
			a + 1.0
		} else if a < 6.0 {
			2.0 * a - 2.0
		} else if a < 9.0 {
			4.0 * a - 14.0
		} else {
			8.0 * a - 50.0
		};
		if self.previous * gradient > 0.0 {
			self.trend = self.trend.saturating_add(1);
			if self.swing == 0 {
				self.amplifier += if a > 3.0 { 0.5 } else { 1.0 };
			} else {
				self.swing -= 1;
			}
		}
		let change = gradient * gain;
		let bound = base * (0.05 + 0.06 * self.boundary);
		if change.abs() > bound {
			self.boundary += 1.0;
		} else {
			self.boundary = (self.boundary - 1.0).max(0.0);
		}
		if reversal {
			self.boundary = 0.0;
		}
		self.previous = if change == 0.0 {
			0.0
		} else {
			change.signum() * change.abs().min(bound).max(0.5)
		};
		self.previous
	}
}

#[derive(Clone)]
pub(super) struct Policy {
	mode:         VivaceConfig,
	phase:        Phase,
	pub base:     f64,
	gradient:     Gradient,
	rng:          Pcg32,
	recheck_loss: bool,
	sleep_depth:  u8,
}

impl Policy {
	pub fn new(mode: VivaceConfig) -> Self {
		Self {
			mode,
			phase: Phase::Startup {
				last_utility:  f64::NEG_INFINITY,
				ignore_losses: 50,
			},
			base: 1.6,
			gradient: Gradient::default(),
			rng: Pcg32::from_rng(&mut rand::rng()),
			recheck_loss: true,
			sleep_depth: 0,
		}
	}

	pub fn hibernating(&self) -> bool {
		matches!(self.phase, Phase::Hibernate)
	}

	// Each pair probes both sides of the same base, in a randomized order.
	// The final base-rate interval is the reference if we enter MOVING.
	pub fn schedule(&mut self) -> Vec<f64> {
		if !matches!(self.phase, Phase::Probe) {
			return vec![self.base];
		}
		let pairs = if self.gradient.trend > 0 { 1 } else { 2 };
		let delta = (0.05 * self.base).max(0.5);
		let low = self.base - delta;
		let high = (self.base + delta).min(MAX_RATE);
		let mut rates = Vec::with_capacity(2 * pairs + 1);
		for _ in 0..pairs {
			if self.rng.random_bool(0.5) {
				rates.extend([low, high]);
			} else {
				rates.extend([high, low]);
			}
		}
		rates.push(self.base);
		rates
	}

	fn probe(&mut self, base: f64) {
		self.base = base.clamp(MIN_BASE, MAX_RATE);
		self.phase = Phase::Probe;
	}

	pub fn back_off(&mut self, persistent: bool) {
		self.gradient = Gradient::default();
		self.recheck_loss = true;
		if persistent && self.base * 0.5 < MIN_BASE + 0.25 {
			self.base = self.base.min(0.04 / f64::from(1 << self.sleep_depth));
			self.sleep_depth = (self.sleep_depth + 1).min(3);
			self.phase = Phase::Hibernate;
		} else if self.base < MIN_BASE {
			self.reduce_rate(self.base);
		} else {
			self.probe(self.base * 0.5);
		}
	}

	// ECN feedback is additional to the UDT reference. Even a path already
	// at the normal probe floor must be able to slow down on a new CE event.
	pub fn reduce_rate(&mut self, sending_mbps: f64) {
		let reduced = (0.5 * sending_mbps).max(0.005);
		self.gradient = Gradient::default();
		if reduced < MIN_BASE {
			self.base = reduced;
			self.phase = Phase::Startup {
				last_utility:  f64::NEG_INFINITY,
				ignore_losses: 0,
			};
		} else {
			self.probe(reduced);
		}
	}

	pub fn finish(&mut self, samples: &[Measurement]) {
		let Some((&reference, probes)) = samples.split_last() else {
			return;
		};
		// Startup, motion and hibernation each schedule one interval.
		let sample = reference;
		if !self.hibernating() && samples.iter().any(|s| s.loss() > 0.5) {
			self.back_off(false);
			return;
		}
		match &mut self.phase {
			Phase::Startup {
				last_utility,
				ignore_losses,
			} => {
				let mut startup = sample;
				if *ignore_losses > 0 && startup.rtt_slope.abs() < 0.2 {
					startup.rtt_slope = 0.0;
				}
				let ignored = startup.lost.min(*ignore_losses);
				startup.lost -= ignored;
				*ignore_losses -= ignored;
				let utility = startup.utility(self.mode, startup.loss());
				if utility < *last_utility || self.base >= MAX_RATE {
					if self.base < MIN_BASE {
						self.reduce_rate(self.base);
					} else {
						self.probe(self.base * 0.5);
					}
				} else {
					*last_utility = utility;
					self.base = (self.base * 2.0).min(MAX_RATE);
				}
			}
			Phase::Probe => self.finish_probes(probes, reference),
			Phase::Move { reference } => {
				let prev = *reference;
				let diff = sample.rate - prev.rate;
				let loss_anomaly = diff * (sample.loss() - prev.loss()) < 0.0
					&& (sample.lost.abs_diff(prev.lost) > 2
						|| f64::from(sample.lost + prev.lost) / f64::from(sample.packets + prev.packets) >= 0.05);
				if diff == 0.0 || loss_anomaly {
					self.retry_probe();
				} else {
					let slope = (sample.utility(self.mode, sample.loss()) - prev.utility(self.mode, prev.loss())) / diff;
					self.apply_gradient(slope, sample);
				}
			}
			Phase::Hibernate => {
				if sample.lost < sample.packets {
					self.sleep_depth = 0;
					self.probe(MIN_BASE + 0.1);
				}
			}
		}
	}

	fn retry_probe(&mut self) {
		self.gradient.trend = 2;
		self.gradient.previous = 0.0;
		self.probe(self.base);
	}

	fn finish_probes(&mut self, probes: &[Measurement], reference: Measurement) {
		let lost: u32 = probes.iter().map(|s| s.lost).sum();
		let packets: u32 = probes.iter().map(|s| s.packets).sum();
		let combined = f64::from(lost) / f64::from(packets);
		let utility = |s: Measurement| s.utility(self.mode, if combined <= 0.01 { combined } else { s.loss() });
		let mut vote = 0i32;
		let mut slope = 0.0;
		let mut low_losses = 0;
		let mut high_losses = 0;
		for pair in probes.as_chunks::<2>().0 {
			let (low, high) = if pair[0].rate < pair[1].rate {
				(pair[0], pair[1])
			} else {
				(pair[1], pair[0])
			};
			let delta = utility(high) - utility(low);
			vote += i32::from(delta > 0.0) - i32::from(delta < 0.0);
			slope += delta / (high.rate - low.rate);
			low_losses += low.lost;
			high_losses += high.lost;
		}
		let suspect = vote > 0 && combined >= 0.05 && high_losses > 0 && low_losses > high_losses + 2;
		let repeat = suspect && self.recheck_loss;
		self.recheck_loss = !repeat;
		if vote == 0 || repeat {
			self.retry_probe();
		} else {
			self.apply_gradient(slope / (probes.len() / 2) as f64, reference);
		}
	}

	fn apply_gradient(&mut self, slope: f64, reference: Measurement) {
		let change = self.gradient.step(slope, self.base);
		let target = (self.base + change).clamp(MIN_BASE, MAX_RATE);
		if change > 0.1 * self.base && target > self.base {
			self.phase = Phase::Move { reference };
			self.base = target;
		} else {
			self.probe(target);
		}
	}
}
