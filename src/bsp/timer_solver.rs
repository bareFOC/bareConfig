//! Build-time MCU pin-AF timer auto-assignment solver.
//!
//! Resolves PWM timer peripherals and channels from bare pin names (e.g. `"PA8"`, `"PB5"`)
//! using per-MCU alternate-function tables, eliminating manual `pwm_timer` and `timer`
//! fields from `barefoc.toml`.

use crate::bsp::schema::PinSpec;
use std::collections::BTreeSet;

/// A single hardware timer channel capability for a pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimerCap {
    pub timer: &'static str,
    pub channel: u8,
    pub complementary: bool,
}

/// Assignment result for a single gate-driver input pin.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PinAssignment {
    Pwm {
        timer: String,
        timer_idx: usize,
        channel: u8,
    },
    GpioDir,
}

/// Solved 3-PWM half-bridge assignment (single timer, 3 channels).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Solved3Pwm {
    pub timer: String,
    pub channels: [u8; 3],
}

/// Solved 6-PWM complementary half-bridge assignment (single timer, 3 complementary pairs).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Solved6Pwm {
    pub timer: String,
    pub channels: [u8; 3],
}

/// Solved assignment for one H-bridge.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SolvedBridge {
    pub index: usize,
    pub in1: PinAssignment,
    pub in2: PinAssignment,
}

/// Solved multi-bridge H-bridge assignment.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SolvedHBridges {
    pub timers: Vec<String>,
    pub bridges: Vec<SolvedBridge>,
}

const fn tc(timer: &'static str, channel: u8, complementary: bool) -> TimerCap {
    TimerCap {
        timer,
        channel,
        complementary,
    }
}

/// Returns candidate `(timer, channel, complementary)` capabilities for `pin` on `mcu`.
/// `TIM2` is excluded because Embassy reserves it as the monotonic system time-driver.
pub fn pin_timer_caps(mcu: &str, pin: &str) -> Vec<TimerCap> {
    let mcu_l = mcu.to_ascii_lowercase();
    let p = pin.trim().to_ascii_uppercase();

    if mcu_l.starts_with("stm32h503") || mcu_l.starts_with("stm32h5") {
        match p.as_str() {
            "PA6" => vec![tc("TIM3", 1, false)],
            "PA7" => vec![tc("TIM3", 2, false), tc("TIM1", 1, true)],
            "PA8" => vec![tc("TIM1", 1, false)],
            "PA9" => vec![tc("TIM1", 2, false)],
            "PA10" => vec![tc("TIM1", 3, false)],
            "PA11" => vec![tc("TIM1", 4, false)],
            "PB0" => vec![tc("TIM3", 3, false), tc("TIM1", 2, true)],
            "PB1" => vec![tc("TIM3", 4, false), tc("TIM1", 3, true)],
            "PB4" => vec![tc("TIM3", 1, false)],
            "PB5" => vec![tc("TIM1", 3, false), tc("TIM3", 2, false)],
            "PB13" => vec![tc("TIM1", 1, true)],
            "PB14" => vec![tc("TIM1", 2, true)],
            "PB15" => vec![tc("TIM3", 4, false), tc("TIM1", 3, true)],
            "PC6" => vec![tc("TIM3", 1, false)],
            "PC7" => vec![tc("TIM3", 2, false)],
            "PC8" => vec![tc("TIM3", 3, false)],
            "PC9" => vec![tc("TIM3", 4, false)],
            _ => vec![],
        }
    } else if mcu_l.starts_with("stm32g4") || mcu_l.starts_with("stm32f4") {
        match p.as_str() {
            "PA6" => vec![tc("TIM3", 1, false)],
            "PA7" => vec![tc("TIM3", 2, false), tc("TIM1", 1, true)],
            "PA8" => vec![tc("TIM1", 1, false)],
            "PA9" => vec![tc("TIM1", 2, false)],
            "PA10" => vec![tc("TIM1", 3, false)],
            "PA11" => vec![tc("TIM1", 4, false)],
            "PB0" => vec![tc("TIM3", 3, false), tc("TIM1", 2, true)],
            "PB1" => vec![tc("TIM3", 4, false), tc("TIM1", 3, true)],
            "PB4" => vec![tc("TIM3", 1, false)],
            "PB5" => vec![tc("TIM3", 2, false)],
            "PB6" => vec![tc("TIM4", 1, false)],
            "PB7" => vec![tc("TIM4", 2, false)],
            "PB8" => vec![tc("TIM4", 3, false)],
            "PB9" => vec![tc("TIM4", 4, false)],
            "PB13" => vec![tc("TIM1", 1, true)],
            "PB14" => vec![tc("TIM1", 2, true)],
            "PB15" => vec![tc("TIM1", 3, true)],
            "PC6" => vec![tc("TIM8", 1, false), tc("TIM3", 1, false)],
            "PC7" => vec![tc("TIM8", 2, false), tc("TIM3", 2, false)],
            "PC8" => vec![tc("TIM8", 3, false), tc("TIM3", 3, false)],
            "PC9" => vec![tc("TIM8", 4, false), tc("TIM3", 4, false)],
            _ => vec![],
        }
    } else {
        // Generic STM32 fallback
        match p.as_str() {
            "PA6" => vec![tc("TIM3", 1, false)],
            "PA7" => vec![tc("TIM3", 2, false), tc("TIM1", 1, true)],
            "PA8" => vec![tc("TIM1", 1, false)],
            "PA9" => vec![tc("TIM1", 2, false)],
            "PA10" => vec![tc("TIM1", 3, false)],
            "PA11" => vec![tc("TIM1", 4, false)],
            "PB0" => vec![tc("TIM3", 3, false), tc("TIM1", 2, true)],
            "PB1" => vec![tc("TIM3", 4, false), tc("TIM1", 3, true)],
            "PB4" => vec![tc("TIM3", 1, false)],
            "PB5" => vec![tc("TIM1", 3, false), tc("TIM3", 2, false)],
            "PB13" => vec![tc("TIM1", 1, true)],
            "PB14" => vec![tc("TIM1", 2, true)],
            "PB15" => vec![tc("TIM3", 4, false), tc("TIM1", 3, true)],
            _ => vec![],
        }
    }
}

/// Solves a 3-PWM half-bridge timer assignment on a single timer with 3 distinct channels.
pub fn solve_half_bridge_3pwm(mcu: &str, pwm_pins: &[PinSpec]) -> Result<Solved3Pwm, String> {
    if pwm_pins.len() != 3 {
        return Err(format!(
            "3-PWM half_bridge requires 3 pwm_pin entries, found {}",
            pwm_pins.len()
        ));
    }

    let caps: Vec<Vec<TimerCap>> = pwm_pins
        .iter()
        .map(|p| pin_timer_caps(mcu, &p.pin))
        .collect();

    let mut candidate_timers: BTreeSet<&'static str> = BTreeSet::new();
    for c in &caps[0] {
        if !c.complementary {
            candidate_timers.insert(c.timer);
        }
    }

    for timer in candidate_timers {
        let mut chs = [0u8; 3];
        let mut ok = true;
        for (i, pin_caps) in caps.iter().enumerate() {
            if let Some(found) = pin_caps
                .iter()
                .find(|c| c.timer == timer && !c.complementary)
            {
                chs[i] = found.channel;
            } else {
                ok = false;
                break;
            }
        }
        if ok && chs[0] != chs[1] && chs[1] != chs[2] && chs[0] != chs[2] {
            return Ok(Solved3Pwm {
                timer: timer.to_string(),
                channels: chs,
            });
        }
    }

    Err(format!(
        "No common PWM timer found for 3-PWM pins [{}, {}, {}] on MCU '{mcu}'",
        pwm_pins[0].pin, pwm_pins[1].pin, pwm_pins[2].pin
    ))
}

/// Solves a 6-PWM complementary half-bridge timer assignment on a single timer.
pub fn solve_half_bridge_6pwm(
    mcu: &str,
    high_pins: &[PinSpec],
    low_pins: &[PinSpec],
) -> Result<Solved6Pwm, String> {
    if high_pins.len() != 3 || low_pins.len() != 3 {
        return Err(format!(
            "6-PWM half_bridge requires 3 high_pwm_pin and 3 low_pwm_pin entries (got {}, {})",
            high_pins.len(),
            low_pins.len()
        ));
    }

    let hi_caps: Vec<Vec<TimerCap>> = high_pins
        .iter()
        .map(|p| pin_timer_caps(mcu, &p.pin))
        .collect();
    let lo_caps: Vec<Vec<TimerCap>> = low_pins
        .iter()
        .map(|p| pin_timer_caps(mcu, &p.pin))
        .collect();

    let mut candidate_timers: BTreeSet<&'static str> = BTreeSet::new();
    for c in &hi_caps[0] {
        if !c.complementary {
            candidate_timers.insert(c.timer);
        }
    }

    for timer in candidate_timers {
        let mut chs = [0u8; 3];
        let mut ok = true;
        for i in 0..3 {
            let matched = hi_caps[i].iter().find(|hc| {
                !hc.complementary
                    && hc.timer == timer
                    && lo_caps[i]
                        .iter()
                        .any(|lc| lc.timer == timer && lc.channel == hc.channel && lc.complementary)
            });
            if let Some(hc) = matched {
                chs[i] = hc.channel;
            } else {
                ok = false;
                break;
            }
        }
        if ok && chs[0] != chs[1] && chs[1] != chs[2] && chs[0] != chs[2] {
            return Ok(Solved6Pwm {
                timer: timer.to_string(),
                channels: chs,
            });
        }
    }

    Err(format!(
        "No common complementary 6-PWM timer found for high [{}, {}, {}] / low [{}, {}, {}] on MCU '{mcu}'",
        high_pins[0].pin,
        high_pins[1].pin,
        high_pins[2].pin,
        low_pins[0].pin,
        low_pins[1].pin,
        low_pins[2].pin
    ))
}

/// Solves multi-bridge H-bridge PWM timer/channel assignments, auto-detecting GPIO DIR pins.
pub fn solve_h_bridges(
    mcu: &str,
    in1_pins: &[PinSpec],
    in2_pins: &[PinSpec],
    explicit_dir: bool,
) -> Result<SolvedHBridges, String> {
    if in1_pins.is_empty() || in1_pins.len() != in2_pins.len() {
        return Err(format!(
            "H-bridge pin arrays must be non-empty and equal length (got {}, {})",
            in1_pins.len(),
            in2_pins.len()
        ));
    }

    let n = in1_pins.len();
    let mut flat_pins: Vec<(usize, bool, &PinSpec)> = Vec::with_capacity(n * 2);
    for i in 0..n {
        flat_pins.push((i, false, &in1_pins[i]));
        if !explicit_dir {
            flat_pins.push((i, true, &in2_pins[i]));
        }
    }

    let mut choices: Vec<Vec<Option<(&'static str, u8)>>> = Vec::with_capacity(flat_pins.len());
    for (_, _, p) in &flat_pins {
        let caps: Vec<Option<(&'static str, u8)>> = pin_timer_caps(mcu, &p.pin)
            .iter()
            .filter(|c| !c.complementary)
            .map(|c| Some((c.timer, c.channel)))
            .collect();
        if caps.is_empty() {
            if explicit_dir {
                return Err(format!(
                    "PWM pin '{}' has no hardware PWM timer channel on MCU '{mcu}'",
                    p.pin
                ));
            }
            choices.push(vec![None]);
        } else {
            choices.push(caps);
        }
    }

    let mut current: Vec<Option<(&'static str, u8)>> = vec![None; flat_pins.len()];
    let mut best: Option<(usize, Vec<Option<(&'static str, u8)>>)> = None;

    fn backtrack(
        idx: usize,
        choices: &[Vec<Option<(&'static str, u8)>>],
        current: &mut Vec<Option<(&'static str, u8)>>,
        best: &mut Option<(usize, Vec<Option<(&'static str, u8)>>)>,
    ) {
        if idx == choices.len() {
            let mut timers: BTreeSet<&'static str> = BTreeSet::new();
            for item in current.iter().flatten() {
                timers.insert(item.0);
            }
            let count = timers.len();
            if best.as_ref().is_none_or(|(b, _)| count < *b) {
                *best = Some((count, current.clone()));
            }
            return;
        }

        for &cand in &choices[idx] {
            if let Some((t, ch)) = cand {
                let conflict = current[..idx]
                    .iter()
                    .flatten()
                    .any(|&(pt, pch)| pt == t && pch == ch);
                if conflict {
                    continue;
                }
            }
            current[idx] = cand;
            backtrack(idx + 1, choices, current, best);
        }
        current[idx] = None;
    }

    backtrack(0, &choices, &mut current, &mut best);

    let (_, solution) = best.ok_or_else(|| {
        format!("Could not assign collision-free PWM timer channels on MCU '{mcu}'")
    })?;

    let mut timer_set: BTreeSet<String> = BTreeSet::new();
    for item in solution.iter().flatten() {
        timer_set.insert(item.0.to_string());
    }
    let timers: Vec<String> = timer_set.into_iter().collect();

    let mut bridges: Vec<SolvedBridge> = (0..n)
        .map(|i| SolvedBridge {
            index: i,
            in1: PinAssignment::GpioDir,
            in2: PinAssignment::GpioDir,
        })
        .collect();

    for (pos, &(bridge_idx, is_in2, _)) in flat_pins.iter().enumerate() {
        let assign = match solution[pos] {
            Some((t, ch)) => {
                let tidx = timers.iter().position(|x| x == t).unwrap_or(0);
                PinAssignment::Pwm {
                    timer: t.to_string(),
                    timer_idx: tidx,
                    channel: ch,
                }
            }
            None => PinAssignment::GpioDir,
        };
        if is_in2 {
            bridges[bridge_idx].in2 = assign;
        } else {
            bridges[bridge_idx].in1 = assign;
        }
    }

    for b in &bridges {
        if b.in1 == PinAssignment::GpioDir && b.in2 == PinAssignment::GpioDir {
            return Err(format!(
                "H-bridge {} has neither pin on a valid PWM timer for MCU '{mcu}'",
                b.index
            ));
        }
    }

    Ok(SolvedHBridges { timers, bridges })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solve_fishyservo_h_bridges() {
        let in1 = vec![
            PinSpec::parse("PA9"),
            PinSpec::parse("PA8"),
            PinSpec::parse("PA6"),
            PinSpec::parse("PA15"),
        ];
        let in2 = vec![
            PinSpec::parse("PB0"),
            PinSpec::parse("PB15"),
            PinSpec::parse("PA7"),
            PinSpec::parse("PB5"),
        ];
        let solved = solve_h_bridges("stm32h503kbu6", &in1, &in2, false).unwrap();
        assert_eq!(solved.timers, vec!["TIM1", "TIM3"]);
        assert_eq!(solved.bridges[3].in1, PinAssignment::GpioDir);
        assert_eq!(
            solved.bridges[3].in2,
            PinAssignment::Pwm {
                timer: "TIM1".to_string(),
                timer_idx: 0,
                channel: 3,
            }
        );
    }

    #[test]
    fn solve_miniata_3pwm() {
        let pwm = vec![
            PinSpec::parse("PB5"),
            PinSpec::parse("PA9"),
            PinSpec::parse("PA8"),
        ];
        let solved = solve_half_bridge_3pwm("stm32h503kbu6", &pwm).unwrap();
        assert_eq!(solved.timer, "TIM1");
        assert_eq!(solved.channels, [3, 2, 1]);
    }

    #[test]
    fn solve_microspora_6pwm() {
        let hi = vec![
            PinSpec::parse("PA10"),
            PinSpec::parse("PA9"),
            PinSpec::parse("PA8"),
        ];
        let lo = vec![
            PinSpec::parse("PB15"),
            PinSpec::parse("PB14"),
            PinSpec::parse("PB13"),
        ];
        let solved = solve_half_bridge_6pwm("stm32g431cbu6", &hi, &lo).unwrap();
        assert_eq!(solved.timer, "TIM1");
        assert_eq!(solved.channels, [3, 2, 1]);
    }
}
