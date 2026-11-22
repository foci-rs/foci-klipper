//! Arming sequence for one compare channel of a free-running 32-bit timer.
//!
//! A compare match only happens on the tick where the counter equals the
//! compare register. A compare programmed behind the counter does not match
//! again until the counter wraps, so every arm here ends by checking the
//! counter against the programmed value.

use crate::scheduler::timer_arm_clock;

/// Register access for one compare channel.
pub trait CompareChannel {
    /// Read the free-running counter.
    fn counter(&mut self) -> u32;
    /// Read the compare register.
    fn compare(&mut self) -> u32;
    /// Write the compare register.
    fn set_compare(&mut self, clock: u32);
    /// Return whether the compare flag is set.
    fn flag_pending(&mut self) -> bool;
    /// Clear the compare flag.
    fn clear_flag(&mut self);
    /// Set the compare flag as if a match had happened.
    fn force_event(&mut self);
    /// Return whether the compare interrupt is enabled.
    fn interrupt_enabled(&mut self) -> bool;
    /// Enable the compare interrupt.
    fn enable_interrupt(&mut self);
}

/// Return whether clock `a` is earlier than clock `b` on the wrapping counter.
#[inline]
pub fn timer_is_before(a: u32, b: u32) -> bool {
    a.cast_signed().wrapping_sub(b.cast_signed()) < 0
}

/// Program the channel to fire at `clock`, or `min_lead_ticks` from now if
/// `clock` is nearer than that, and enable its interrupt.
///
/// Discards a flag left over from the previous compare value. The caller
/// must hold off the channel's interrupt handler for the duration.
///
/// Returns how many ticks the counter was past the programmed compare when
/// the event had to be forced, or `None` when the compare was armed in time.
pub fn arm<C: CompareChannel>(channel: &mut C, clock: u32, min_lead_ticks: u32) -> Option<u32> {
    // Clearing after the compare write would discard a match that happened
    // in between.
    channel.clear_flag();
    let clock = timer_arm_clock(channel.counter(), clock, min_lead_ticks);
    channel.set_compare(clock);
    channel.enable_interrupt();
    force_event_if_passed(channel, clock)
}

/// Raise the flag if the counter reached `clock` before the compare write
/// took effect, and return how far past `clock` the counter was.
#[inline]
fn force_event_if_passed<C: CompareChannel>(channel: &mut C, clock: u32) -> Option<u32> {
    let now = channel.counter();
    if timer_is_before(now, clock) {
        return None;
    }
    channel.force_event();
    Some(now.wrapping_sub(clock))
}

/// Arm the channel for `clock` unless it is already due to fire earlier.
///
/// Keeps a pending flag and an earlier programmed compare. The caller must
/// hold off the channel's interrupt handler for the duration.
///
/// Returns the same lateness as [`arm`] when the event had to be forced.
pub fn arm_if_earlier<C: CompareChannel>(
    channel: &mut C,
    clock: u32,
    min_lead_ticks: u32,
) -> Option<u32> {
    if !channel.interrupt_enabled() {
        return arm(channel, clock, min_lead_ticks);
    }
    if channel.flag_pending() {
        return None;
    }
    let clock = timer_arm_clock(channel.counter(), clock, min_lead_ticks);
    if timer_is_before(clock, channel.compare()) {
        channel.set_compare(clock);
        return force_event_if_passed(channel, clock);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    const MIN_LEAD: u32 = 128;
    const ACCESS_TICKS: u32 = 4;
    /// Longer than `MIN_LEAD`, as a preempting interrupt handler would be.
    const STALL_TICKS: u32 = 500;
    /// More register accesses than any arming sequence performs.
    const MAX_ACCESSES: usize = 12;

    /// Free-running counter with one compare channel. Every register access
    /// costs `ACCESS_TICKS`, and one chosen access is preceded by a stall.
    struct FakeTimer {
        counter: u32,
        compare: u32,
        flag: bool,
        interrupt_enabled: bool,
        accesses: usize,
        stall_before_access: Option<usize>,
    }

    impl FakeTimer {
        fn new(counter: u32, stall_before_access: Option<usize>) -> Self {
            Self {
                counter,
                compare: 0,
                flag: false,
                interrupt_enabled: false,
                accesses: 0,
                stall_before_access,
            }
        }

        fn armed_for(mut self, compare: u32) -> Self {
            self.compare = compare;
            self.interrupt_enabled = true;
            self
        }

        fn advance(&mut self, ticks: u32) {
            let distance = self.compare.wrapping_sub(self.counter);
            if distance != 0 && distance <= ticks {
                self.flag = true;
            }
            self.counter = self.counter.wrapping_add(ticks);
        }

        fn access(&mut self) {
            if self.stall_before_access == Some(self.accesses) {
                self.advance(STALL_TICKS);
            }
            self.accesses += 1;
            self.advance(ACCESS_TICKS);
        }

        /// Ticks until the interrupt fires, or `None` if it will not fire
        /// before the counter wraps past the compare value.
        fn ticks_until_interrupt(&self) -> Option<u32> {
            if !self.interrupt_enabled {
                return None;
            }
            if self.flag {
                return Some(0);
            }
            let distance = self.compare.wrapping_sub(self.counter);
            (distance != 0 && distance < u32::MAX / 2).then_some(distance)
        }
    }

    impl CompareChannel for FakeTimer {
        fn counter(&mut self) -> u32 {
            self.access();
            self.counter
        }

        fn compare(&mut self) -> u32 {
            self.access();
            self.compare
        }

        fn set_compare(&mut self, clock: u32) {
            self.access();
            self.compare = clock;
        }

        fn flag_pending(&mut self) -> bool {
            self.access();
            self.flag
        }

        fn clear_flag(&mut self) {
            self.access();
            self.flag = false;
        }

        fn force_event(&mut self) {
            self.access();
            self.flag = true;
        }

        fn interrupt_enabled(&mut self) -> bool {
            self.access();
            self.interrupt_enabled
        }

        fn enable_interrupt(&mut self) {
            self.access();
            self.interrupt_enabled = true;
        }
    }

    #[test]
    fn arm_fires_when_stalled_past_the_lead_at_any_point() {
        for stall in 0..MAX_ACCESSES {
            let mut timer = FakeTimer::new(1_000, Some(stall));

            arm(&mut timer, 1_001, MIN_LEAD);

            let wait = timer.ticks_until_interrupt();
            assert!(
                wait.is_some_and(|ticks| ticks <= MIN_LEAD),
                "stall before access {stall}: interrupt in {wait:?} ticks"
            );
        }
    }

    #[test]
    fn arm_if_earlier_fires_when_stalled_while_replacing_a_later_compare() {
        for stall in 0..MAX_ACCESSES {
            let mut timer = FakeTimer::new(1_000, Some(stall)).armed_for(50_000);

            arm_if_earlier(&mut timer, 1_001, MIN_LEAD);

            let wait = timer.ticks_until_interrupt();
            assert!(
                wait.is_some_and(|ticks| ticks <= MIN_LEAD),
                "stall before access {stall}: interrupt in {wait:?} ticks"
            );
        }
    }

    #[test]
    fn arm_if_earlier_fires_when_stalled_with_the_interrupt_disabled() {
        for stall in 0..MAX_ACCESSES {
            let mut timer = FakeTimer::new(1_000, Some(stall));

            arm_if_earlier(&mut timer, 1_001, MIN_LEAD);

            let wait = timer.ticks_until_interrupt();
            assert!(
                wait.is_some_and(|ticks| ticks <= MIN_LEAD),
                "stall before access {stall}: interrupt in {wait:?} ticks"
            );
        }
    }

    #[test]
    fn arm_programs_a_distant_clock_without_raising_the_flag() {
        let mut timer = FakeTimer::new(1_000, None);

        arm(&mut timer, 90_000, MIN_LEAD);

        assert_eq!(timer.compare, 90_000);
        assert!(!timer.flag);
        assert!(timer.interrupt_enabled);
    }

    #[test]
    fn arm_discards_the_flag_of_the_previous_compare() {
        let mut timer = FakeTimer::new(1_000, None);
        timer.flag = true;

        arm(&mut timer, 90_000, MIN_LEAD);

        assert!(!timer.flag);
    }

    #[test]
    fn arm_if_earlier_keeps_an_earlier_compare() {
        let mut timer = FakeTimer::new(1_000, None).armed_for(2_000);

        arm_if_earlier(&mut timer, 90_000, MIN_LEAD);

        assert_eq!(timer.compare, 2_000);
        assert!(!timer.flag);
    }

    #[test]
    fn arm_if_earlier_keeps_a_pending_flag_and_its_compare() {
        let mut timer = FakeTimer::new(1_000, None).armed_for(900);
        timer.flag = true;

        arm_if_earlier(&mut timer, 90_000, MIN_LEAD);

        assert_eq!(timer.compare, 900);
        assert!(timer.flag);
    }

    #[test]
    fn arm_reports_how_late_the_forced_compare_was() {
        // Flag clear and counter read take the counter to 1_008, so the
        // compare is 1_136. The stalled compare write, the interrupt enable
        // and the check read end at 1_520.
        let mut timer = FakeTimer::new(1_000, Some(2));

        let lateness = arm(&mut timer, 1_001, MIN_LEAD);

        assert_eq!(lateness, Some(384));
    }

    #[test]
    fn arm_if_earlier_reports_how_late_the_forced_compare_was() {
        // Interrupt-enable read, flag read and counter read take the counter
        // to 1_012, so the compare is 1_140. The compare read, the stalled
        // compare write and the check read end at 1_524.
        let mut timer = FakeTimer::new(1_000, Some(4)).armed_for(50_000);

        let lateness = arm_if_earlier(&mut timer, 1_001, MIN_LEAD);

        assert_eq!(lateness, Some(384));
    }

    #[test]
    fn arm_reports_nothing_when_the_compare_is_armed_in_time() {
        let mut timer = FakeTimer::new(1_000, None);

        assert_eq!(arm(&mut timer, 1_001, MIN_LEAD), None);
    }
}
