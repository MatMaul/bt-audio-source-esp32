//! A fixed sine tone for the A2DP source.
//!
//! The tone is generated in the negotiated layout (sample rate and channel
//! count), so one waveform works whether the sink picks 44.1 or 48 kHz and mono
//! or stereo. Generation is a phase accumulator indexing a quarter-wave table:
//! no floating point, no allocation, and a few instructions per frame.

use core::mem::MaybeUninit;

/// Frequency of the tone, in hertz (A4).
pub const FREQUENCY_HZ: u32 = 440;

/// Peak amplitude is a quarter of full scale: clearly audible, but far from
/// clipping if a sink adds gain.
const AMPLITUDE_SHIFT: u32 = 2;

/// `sin(pi/2 * i / 64)` scaled to `i16::MAX`, for `i` in `0..=64`.
static SINE_QUARTER: [i16; 65] = [
    0, 804, 1608, 2410, 3212, 4011, 4808, 5602, 6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793,
    12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530, 18204, 18868, 19519, 20159, 20787,
    21403, 22005, 22594, 23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790, 27245, 27683,
    28105, 28510, 28898, 29268, 29621, 29956, 30273, 30571, 30852, 31113, 31356, 31580, 31785,
    31971, 32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757, 32767,
];

/// A phase-accumulator sine oscillator.
pub struct Tone {
    /// Current phase, with the top byte indexing the 256-step period.
    phase: u32,
    /// Phase advance per PCM frame, on the same `2^32`-per-period scale.
    step: u32,
    /// Interleaved channels to write per frame.
    channels: usize,
}

impl Tone {
    /// Creates a 48 kHz stereo oscillator.
    ///
    /// [`Tone::set_format`] retunes it once the sink negotiates a codec.
    pub const fn new() -> Self {
        Self {
            phase: 0,
            step: step_for(FREQUENCY_HZ, 48_000),
            channels: 2,
        }
    }

    /// Retunes the oscillator for the negotiated stream format.
    pub fn set_format(&mut self, sample_rate: u32, channels: usize) {
        self.phase = 0;
        self.step = step_for(FREQUENCY_HZ, sample_rate.max(1));
        self.channels = channels.max(1);
    }

    /// Fills `out` with interleaved samples, advancing one step per frame.
    ///
    /// `out` may be uninitialized: every element is written, and the initialized
    /// samples are returned.
    pub fn fill<'a>(&mut self, out: &'a mut [MaybeUninit<i16>]) -> &'a [i16] {
        for frame in out.chunks_mut(self.channels) {
            let value = sine(self.phase) >> AMPLITUDE_SHIFT;
            for sample in frame {
                sample.write(value);
            }
            self.phase = self.phase.wrapping_add(self.step);
        }
        // SAFETY: the loop wrote every element of `out`.
        unsafe { core::slice::from_raw_parts(out.as_ptr().cast::<i16>(), out.len()) }
    }
}

impl Default for Tone {
    fn default() -> Self {
        Self::new()
    }
}

/// Phase advance per frame for `frequency` at `sample_rate`.
const fn step_for(frequency: u32, sample_rate: u32) -> u32 {
    ((frequency as u64 * (1u64 << 32)) / sample_rate as u64) as u32
}

/// Returns the sine for a `2^32`-per-period phase, using the quarter table.
fn sine(phase: u32) -> i16 {
    let index = (phase >> 24) as u8;
    let quadrant = usize::from(index / 64);
    let offset = usize::from(index % 64);
    match quadrant {
        0 => SINE_QUARTER[offset],
        1 => SINE_QUARTER[64 - offset],
        2 => -SINE_QUARTER[offset],
        _ => -SINE_QUARTER[64 - offset],
    }
}
