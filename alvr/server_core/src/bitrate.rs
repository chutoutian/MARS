use alvr_common::SlidingWindowAverage;
use alvr_events::BitrateDirectives;
use alvr_session::{
    BitrateAdaptiveFramerateConfig, BitrateConfig, BitrateMode, settings_schema::Switch,
};
use std::{
    collections::VecDeque,
    time::{Duration, Instant},
    sync::atomic::{AtomicU32, Ordering},
};



static TOTAL_LATENCY_MS_BITS:   AtomicU32 = AtomicU32::new(0);

pub fn set_total_latency_ms(latency_ms: f32) {
    TOTAL_LATENCY_MS_BITS.store(latency_ms.to_bits(), Ordering::Relaxed);
}
fn get_total_latency_ms() -> f32 {
    f32::from_bits(TOTAL_LATENCY_MS_BITS.load(Ordering::Relaxed))
}


// Mailbox: latest head-turn speed in deg/s (stored as f32 bit pattern).
static MOTION_SPEED_DPS_BITS: AtomicU32 = AtomicU32::new(0);
// Called by tracking to publish speed (deg/s).
pub fn set_motion_speed_dps(speed_dps: f32) {
    MOTION_SPEED_DPS_BITS.store(speed_dps.to_bits(), Ordering::Relaxed);
}
// Read the latest speed (deg/s) inside bitrate logic.
fn get_motion_speed_dps() -> f32 {
    f32::from_bits(MOTION_SPEED_DPS_BITS.load(Ordering::Relaxed))
}
// acceleration mailbox (deg/s²)
static MOTION_ACCEL_DPS2_BITS: AtomicU32 = AtomicU32::new(0);
pub fn set_motion_accel_dps2(accel_dps2: f32) {
    MOTION_ACCEL_DPS2_BITS.store(accel_dps2.to_bits(), Ordering::Relaxed);
}
fn get_motion_accel_dps2() -> f32 {
    f32::from_bits(MOTION_ACCEL_DPS2_BITS.load(Ordering::Relaxed))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MotionState {
    Slow,
    SpeedingUp,
    Fast,
    Decelerating,
}

#[derive(Debug, Clone, Copy)]
struct MotionThresholds {
    // accel thresholds (deg/s^2). Use signed comparisons as in your C++.
    a_thresh_decel: f32, // a < this means we're decelerating
    a_thresh_accel: f32, // a > this means we're accelerating

    // speed thresholds (deg/s)
    v_thresh_exit:  f32, // boundary between “not fast” and “fast”
    v_thresh_slow:  f32, // boundary for slow
}

const DEFAULT_MOTION_THRESHOLDS: MotionThresholds = MotionThresholds {
    a_thresh_decel: -10.0, // decel if acceleration is below this
    a_thresh_accel:  10.0, // accel if acceleration is above this
    v_thresh_exit:   60.0, // becomes FAST when v >= this
    v_thresh_slow:   20.0, // becomes SLOW when v <= this
};


#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotionAdaptationScheme {
    Baseline, // no motion logic
    Pano,     // direct speed → bitrate mapping
    Mars,     // your current FSM + prediction logic
}


//const UPDATE_INTERVAL: Duration = Duration::from_secs(1);
const UPDATE_INTERVAL: Duration = Duration::from_millis(32);
pub(crate) const MOTION_THRESHOLDS_DPS: [f32; 4] = [20.0, 40.0, 80.0, 200.0];
// Reductions aligned by index; last entry is the “default” for ≥ last threshold.
pub(crate) const MOTION_REDUCTIONS_FRAC: [f32; 5] = [0.00, 0.10, 0.20, 0.35, 0.40];


impl MotionThresholds {
    #[inline]
    fn step(&self, s: MotionState, v: f32, a: f32) -> MotionState {
        let mtp_ms = get_total_latency_ms();
        let mtp_is_large = mtp_ms.is_finite() && mtp_ms > 150.0;
        match s {
            MotionState::Fast => {
                // Stage through DECELERATING; never jump straight to SLOW
                let mut v_thresh_exit_adj = self.v_thresh_exit;
                if mtp_is_large 
                {
                    v_thresh_exit_adj = self.v_thresh_exit * 1.5;
                }
                if (a < self.a_thresh_decel) && (v <= v_thresh_exit_adj) && (v > self.v_thresh_slow)
                {
                    MotionState::Decelerating
                } else {
                    MotionState::Fast
                }
            }
            MotionState::Decelerating => {
                if v <= self.v_thresh_slow {
                    MotionState::Slow
                } else if a >= 0.0 {
                    MotionState::SpeedingUp
                } else {
                    MotionState::Decelerating
                }
            }
            MotionState::Slow => {
                if (a > self.a_thresh_accel) && (v <= self.v_thresh_exit) && (v > self.v_thresh_slow) {
                    MotionState::SpeedingUp
                } else {
                    MotionState::Slow
                }
            }
            MotionState::SpeedingUp => {
                if v >= self.v_thresh_exit {
                    MotionState::Fast
                } else if a < 0.0 {
                    MotionState::Decelerating
                } else {
                    MotionState::SpeedingUp
                }
            }
        }
    }
}


#[derive(Debug, Clone, Copy)]
struct Dwell {
    min_ms: u64,
    max_ms: u64,
}
impl Dwell {
    #[inline] fn min(self) -> Duration { Duration::from_millis(self.min_ms) }
    #[inline] fn max(self) -> Duration { Duration::from_millis(self.max_ms) }
}

const DWELL_SLOW:         Dwell = Dwell { min_ms: 220, max_ms: 15000 };
const DWELL_SPEEDING_UP:  Dwell = Dwell { min_ms:  80, max_ms:  1790 };
const DWELL_FAST:         Dwell = Dwell { min_ms:  190, max_ms:  1750 };
const DWELL_DECELERATING: Dwell = Dwell { min_ms:  90, max_ms: 1810 };


#[inline]
fn dwell_for(state: MotionState) -> Dwell {
    match state {
        MotionState::Slow         => DWELL_SLOW,
        MotionState::SpeedingUp   => DWELL_SPEEDING_UP,
        MotionState::Fast         => DWELL_FAST,
        MotionState::Decelerating => DWELL_DECELERATING,
    }
}


#[inline]
fn next_by_timeout(state: MotionState) -> MotionState {
    match state {
        MotionState::Slow         => MotionState::SpeedingUp,
        MotionState::SpeedingUp   => MotionState::Fast,
        MotionState::Fast         => MotionState::Decelerating,
        MotionState::Decelerating => MotionState::Slow,
    }
}


const PRED_MARGIN_DOWN:   f32 = 0.6;   // be conservative when speeding up
const PRED_MARGIN_UP: f32 = 1.5; 

pub struct DynamicEncoderParams {
    pub bitrate_bps: f32,
    pub framerate: f32,
}

pub struct BitrateManager {
    nominal_frame_interval: Duration,
    frame_interval_average: SlidingWindowAverage<Duration>,
    // note: why packet_sizes_bits_history is a queue and not a sliding average? Because some
    // network samples will be dropped but not any packet size sample
    packet_bytes_history: VecDeque<(Duration, usize)>,
    packet_bytes_average: SlidingWindowAverage<f32>,
    network_latency_average: SlidingWindowAverage<Duration>,
    encoder_latency_average: SlidingWindowAverage<Duration>,
    decoder_latency_overstep_count: usize,
    last_frame_instant: Instant,
    last_update_instant: Instant,
    dynamic_decoder_max_bytes_per_frame: f32,
    previous_config: Option<BitrateConfig>,
    update_needed: bool,
    motion_state: MotionState,
    motion_thresh: MotionThresholds,
    motion_state_enter_instant: Instant,
    motion_adaptation_enabled: bool,
    motion_scheme: MotionAdaptationScheme,
}

impl BitrateManager {
    pub fn new(max_history_size: usize, initial_framerate: f32) -> Self {
        Self {
            nominal_frame_interval: Duration::from_secs_f32(1. / initial_framerate),
            frame_interval_average: SlidingWindowAverage::new(
                Duration::from_millis(16),
                max_history_size,
            ),
            packet_bytes_history: VecDeque::new(),
            packet_bytes_average: SlidingWindowAverage::new(50000.0, max_history_size),
            network_latency_average: SlidingWindowAverage::new(
                Duration::from_millis(5),
                max_history_size,
            ),
            encoder_latency_average: SlidingWindowAverage::new(
                Duration::from_millis(5),
                max_history_size,
            ),
            decoder_latency_overstep_count: 0,
            last_frame_instant: Instant::now(),
            last_update_instant: Instant::now(),
            dynamic_decoder_max_bytes_per_frame: f32::MAX,
            previous_config: None,
            update_needed: true,
            motion_state: MotionState::Slow,
            motion_thresh: DEFAULT_MOTION_THRESHOLDS,
            motion_state_enter_instant: Instant::now(),
            motion_adaptation_enabled: true,
            motion_scheme: MotionAdaptationScheme::Mars,
        }
    }

    // Note: This is used to calculate the framerate/frame interval. The frame present is the most
    // accurate event for this use.
    pub fn report_frame_present(&mut self, config: &Switch<BitrateAdaptiveFramerateConfig>) {
        let now = Instant::now();

        let interval = now - self.last_frame_instant;
        self.last_frame_instant = now;

        if let Some(config) = config.as_option() {
            let interval_ratio =
                interval.as_secs_f32() / self.frame_interval_average.get_average().as_secs_f32();

            self.frame_interval_average.submit_sample(interval);

            if interval_ratio > config.framerate_reset_threshold_multiplier
                || interval_ratio < 1.0 / config.framerate_reset_threshold_multiplier
            {
                // Clear most of the samples, keep some for stability
                self.frame_interval_average.retain(5);
                self.update_needed = true;
            }
        }
    }

    pub fn report_frame_encoded(
        &mut self,
        timestamp: Duration,
        encoder_latency: Duration,
        size_bytes: usize,
    ) {
        self.encoder_latency_average.submit_sample(encoder_latency);

        self.packet_bytes_history.push_back((timestamp, size_bytes));
    }

    // decoder_latency is used to learn a suitable maximum bitrate bound to avoid decoder runaway
    // latency
    pub fn report_frame_latencies(
        &mut self,
        config: &BitrateMode,
        timestamp: Duration,
        network_latency: Duration,
        decoder_latency: Duration,
    ) {
        if network_latency.is_zero() {
            return;
        }

        while let Some(&(history_timestamp, size_bytes)) = self.packet_bytes_history.front() {
            if history_timestamp == timestamp {
                self.packet_bytes_average.submit_sample(size_bytes as f32);
                self.network_latency_average.submit_sample(network_latency);

                self.packet_bytes_history.pop_front();

                break;
            } else {
                self.packet_bytes_history.pop_front();
            }
        }

        if let BitrateMode::Adaptive {
            decoder_latency_limiter: Switch::Enabled(config),
            ..
        } = &config
        {
            if decoder_latency > Duration::from_millis(config.max_decoder_latency_ms) {
                self.decoder_latency_overstep_count += 1;

                if self.decoder_latency_overstep_count == config.latency_overstep_frames {
                    self.dynamic_decoder_max_bytes_per_frame = f32::min(
                        self.packet_bytes_average.get_average(),
                        self.dynamic_decoder_max_bytes_per_frame,
                    ) * config
                        .latency_overstep_multiplier;

                    self.update_needed = true;

                    self.decoder_latency_overstep_count = 0;
                }
            } else {
                self.decoder_latency_overstep_count = 0;
            }
        }
    }


    pub fn set_motion_scheme(&mut self, scheme: MotionAdaptationScheme) {
        self.motion_scheme = scheme;
        // force an update tick so change takes effect immediately
    }

    #[inline]
    fn update_motion_state(&mut self, v_dps: f32, a_dps2: f32) {
        let now   = Instant::now();
        let prev  = self.motion_state;
        let dwell = now.saturating_duration_since(self.motion_state_enter_instant);

        let proposed = self.motion_thresh.step(prev, v_dps, a_dps2);
        let cfg      = dwell_for(prev);

        let mut next = prev;
        let mut reason: &str = "hold";

        // Case 1: threshold wants to move
        if proposed != prev {
            if dwell >= cfg.min() {
                next = proposed;
                reason = "threshold";
            } else {
                // sticky: respect minimum dwell
                reason = "min_dwell_hold";
            }
        } else {
            // Case 2: threshold says stay; enforce max dwell to avoid getting stuck
            if prev != MotionState::Slow && dwell > cfg.max() {
                next = next_by_timeout(prev);
                reason = "timeout";
            }
        }

        if next != prev {
            self.motion_state = next;
            self.motion_state_enter_instant = now; // reset clock
            // Optional: nudge recomputation on transition   lingzhi : later think about it 
            self.update_needed = true;

            alvr_common::info!(
                "Motion FSM: {:?} -> {:?} (v={:.1} dps, a={:.1} dps², dwell={} ms, via={})",
                prev, next, v_dps, a_dps2, dwell.as_millis(), reason
            );
        } else {
            // Light trace if you want to see why we held
            // alvr_common::trace!(
            //     "Motion FSM: stay {:?} (v={:.1}, a={:.1}, dwell={} ms, via={})",
            //     prev, v_dps, a_dps2, dwell.as_millis(), reason
            // );
        }
    }


    #[inline]
    fn prediction_horizon_s(&self, state: MotionState) -> f32 {
        // Base horizon: use client MTP if available, else nominal frame interval
        let mtp_ms = get_total_latency_ms();
        alvr_common::info!("Total latency: {:.1} ms", mtp_ms);
        let base_s = if mtp_ms.is_finite() && mtp_ms > 0.0 {
            mtp_ms * 0.001
        } else {
            self.nominal_frame_interval.as_secs_f32()
        };

        // Clamp by this state's dwell window
        //let dw   = dwell_for(state);
        //let lo_s = dw.min().as_secs_f32();
        //let hi_s = dw.max().as_secs_f32();

        // Guard against misconfig where min > max
        //let (lo_s, hi_s) = if lo_s > hi_s { (hi_s, lo_s) } else { (lo_s, hi_s) };

        base_s
    }


    #[inline]
    fn predict_speed_dps(&self, v_dps: f32, a_dps2: f32, horizon_s: f32, state: MotionState) -> f32 {
        let base = match state {
            MotionState::Slow => v_dps,
            MotionState::SpeedingUp => v_dps + a_dps2.max(0.0) * horizon_s,
            MotionState::Fast => v_dps + a_dps2 * horizon_s,
            MotionState::Decelerating => v_dps + a_dps2.min(0.0) * horizon_s,
        };

        let margin = match state {
            MotionState::SpeedingUp => PRED_MARGIN_UP,
            MotionState::Decelerating => PRED_MARGIN_DOWN,
            MotionState::Fast => 1.0, // small guard in FAST
            MotionState::Slow => 1.0,
        };

        (base * margin).max(0.0)
    }

    // Map motion speed (deg/s) to reduction fraction.
    /// Buckets: <10, [10,20), [20,40), [40,80), [80,∞)  ->  0%, 5%, 10%, 20%, 30%
    #[inline]
    fn motion_reduction_fraction(speed_dps: f32) -> f32 {
        // find first threshold that speed is below; else use last reduction
        if let Some(i) = MOTION_THRESHOLDS_DPS.iter().position(|&t| speed_dps < t) {
            MOTION_REDUCTIONS_FRAC[i]
        } else {
            *MOTION_REDUCTIONS_FRAC.last().unwrap()
        }
    }

    /// Reads current motion speed (deg/s), applies reduction, returns (new_bitrate, reduction_frac, speed_dps).
    #[inline]
    fn apply_motion_bitrate_cap(&self, speed_dps: f32, original_bitrate_bps: f32) -> (f32, f32) {
        let frac = Self::motion_reduction_fraction(speed_dps);
        let capped = original_bitrate_bps * (1.0 - frac);
        (capped, frac)
    }

    pub fn get_encoder_params(
        &mut self,
        config: &BitrateConfig,
    ) -> Option<(DynamicEncoderParams, BitrateDirectives)> {
        let now = Instant::now();

        // lingzhi : debug log
        alvr_common::info!("BitrateManager::get_encoder_params called");
        if self.previous_config.as_ref() != Some(config) {
            self.previous_config = Some(config.clone());
            // Continue method. Always update bitrate in this case
        } else if !self.update_needed
            && (now < self.last_update_instant + UPDATE_INTERVAL)
        {
            return None;
        }

        self.last_update_instant = now;
        self.update_needed = false;

        let frame_interval = if config.adapt_to_framerate.enabled() {
            self.frame_interval_average.get_average()
        } else {
            self.nominal_frame_interval
        };

        let mut bitrate_directives = BitrateDirectives::default();

        let mut bitrate_bps = match &config.mode {
            BitrateMode::ConstantMbps(bitrate_mbps) => *bitrate_mbps as f32 * 1e6,
            BitrateMode::Adaptive {
                saturation_multiplier,
                max_throughput_mbps,
                min_throughput_mbps,
                max_network_latency_ms,
                encoder_latency_limiter,
                decoder_latency_limiter,
            } => {
                let packet_bytes_average = self.packet_bytes_average.get_average();
                let network_latency_average_s =
                    self.network_latency_average.get_average().as_secs_f32();

                let mut throughput_bps =
                    packet_bytes_average * 8.0 * saturation_multiplier / network_latency_average_s;
                bitrate_directives.scaled_calculated_throughput_bps = Some(throughput_bps);

                if decoder_latency_limiter.enabled() {
                    throughput_bps =
                        f32::min(throughput_bps, self.dynamic_decoder_max_bytes_per_frame);
                    bitrate_directives.decoder_latency_limiter_bps =
                        Some(self.dynamic_decoder_max_bytes_per_frame);
                }

                if let Switch::Enabled(max_ms) = max_network_latency_ms {
                    let max_bps =
                        throughput_bps * (*max_ms as f32 / 1000.0) / network_latency_average_s;
                    throughput_bps = f32::min(throughput_bps, max_bps);

                    bitrate_directives.network_latency_limiter_bps = Some(max_bps);
                }

                if let Switch::Enabled(config) = encoder_latency_limiter {
                    // Note: this assumes linear relationship between bitrate and encoder latency
                    // but this may not be the case
                    let saturation = self.encoder_latency_average.get_average().as_secs_f32()
                        / self.nominal_frame_interval.as_secs_f32();
                    let max_bps = throughput_bps * config.max_saturation_multiplier / saturation;
                    bitrate_directives.encoder_latency_limiter_bps = Some(max_bps);

                    if saturation > config.max_saturation_multiplier {
                        throughput_bps = f32::min(throughput_bps, max_bps);
                    }
                }

                if let Switch::Enabled(max) = max_throughput_mbps {
                    let max_bps = *max as f32 * 1e6;
                    throughput_bps = f32::min(throughput_bps, max_bps);

                    bitrate_directives.manual_max_throughput_bps = Some(max_bps);
                }
                if let Switch::Enabled(min) = min_throughput_mbps {
                    let min_bps = *min as f32 * 1e6;
                    throughput_bps = f32::max(throughput_bps, min_bps);

                    bitrate_directives.manual_min_throughput_bps = Some(min_bps);
                }

                // NB: Here we assign the calculated throughput to the requested bitrate. This is
                // crucial for the working of the adaptive bitrate algorithm. The goal is to
                // optimally occupy the available bandwidth, which is when the bitrate corresponds
                // to the throughput.
                throughput_bps
            }
        };
        match self.motion_scheme{
            MotionAdaptationScheme::Baseline => {
                // no motion-based adjustment
            }
            MotionAdaptationScheme::Pano =>{
                let before = bitrate_bps;
                let speed_dps = get_motion_speed_dps(); // from your mailbox
                let a_dps2  = get_motion_accel_dps2();


                let (after, frac) = self.apply_motion_bitrate_cap(speed_dps, bitrate_bps);
                        bitrate_bps = after;
                        alvr_common::info!(
                            "Motion cap: speed={:.1} dps, accel={:.1} dps², reduce by {}%: {} -> {} bps, SLOW",
                            speed_dps,
                            a_dps2,
                            (frac * 100.0).round() as u32,
                            before as u64,
                            bitrate_bps as u64
                        );
                
                if before != bitrate_bps {
                    self.update_needed = true;
                }
                else {
                    self.update_needed = false;
                }
                

            }
            MotionAdaptationScheme::Mars =>{
                // simple rule: halve bitrate during fast turns
                let before = bitrate_bps;
                let speed_dps = get_motion_speed_dps(); // from your mailbox
                let a_dps2  = get_motion_accel_dps2();
        




                self.update_motion_state(speed_dps, a_dps2);
                let horizon_s = self.prediction_horizon_s(self.motion_state);
                let v_pred = self.predict_speed_dps(speed_dps, a_dps2, horizon_s, self.motion_state);
                
                
                //let display_state: MotionState = self.motion_thresh.step(self.motion_state, v_pred, a_dps2);


                alvr_common::info!(
                    "Motion prediction: current speed={:.1} dps, accel={:.1} dps², horizon: {:.3} s, predicted speed={:.1} dps for state {:?}",
                    speed_dps,
                    a_dps2,
                    horizon_s,
                    v_pred,
                    self.motion_state
                );

                // let real_bitrate = get_real_bitrate_bps();
                // alvr_common::info!("Real bitrate from encoder: {:.1} bps", real_bitrate);
                match self.motion_state {
                    MotionState::Slow => {
                        let (after, frac) = self.apply_motion_bitrate_cap(speed_dps, bitrate_bps);
                        bitrate_bps = after;
                        alvr_common::info!(
                            "Motion cap: speed={:.1} dps, accel={:.1} dps², reduce by {}%: {} -> {} bps, SLOW",
                            speed_dps,
                            a_dps2,
                            (frac * 100.0).round() as u32,
                            before as u64,
                            bitrate_bps as u64
                        );
                    }
                    MotionState::SpeedingUp => {
                        let (after, frac) = self.apply_motion_bitrate_cap(v_pred, bitrate_bps);
                        bitrate_bps = after;
                        alvr_common::info!(
                            "Motion cap: speed={:.1} dps, accel={:.1} dps², reduce by {}%: {} -> {} bps, SPEEDING UP",
                            speed_dps,
                            a_dps2,
                            (frac * 100.0).round() as u32,
                            before as u64,
                            bitrate_bps as u64
                        );
                    }
                    MotionState::Fast => {
                        let (after, frac) = self.apply_motion_bitrate_cap(speed_dps, bitrate_bps);
                        bitrate_bps = after;
                        alvr_common::info!(
                            "Motion cap: speed={:.1} dps, accel={:.1} dps², reduce by {}%: {} -> {} bps, FAST",
                            speed_dps,
                            a_dps2,
                            (frac * 100.0).round() as u32,
                            before as u64,
                            bitrate_bps as u64
                        );
                    }
                    MotionState::Decelerating => {
                        let (after, frac) = self.apply_motion_bitrate_cap(v_pred, bitrate_bps);
                        bitrate_bps = after;
                        alvr_common::info!(
                            "Motion cap: speed={:.1} dps, accel={:.1} dps², reduce by {}%: {} -> {} bps, DECELERATING",
                            speed_dps,
                            a_dps2,
                            (frac * 100.0).round() as u32,
                            before as u64,
                            bitrate_bps as u64
                        );
                    }
                }

                if before != bitrate_bps {
                    self.update_needed = true;
                }
                else {
                    self.update_needed = false;
                }

            }
        }
        


        bitrate_directives.requested_bitrate_bps = bitrate_bps;

        Some((
            DynamicEncoderParams {
                bitrate_bps,
                framerate: 1.0 / f32::min(frame_interval.as_secs_f32(), 1.0),
            },
            bitrate_directives,
        ))
    }
}
