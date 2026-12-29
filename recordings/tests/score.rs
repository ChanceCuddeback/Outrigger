//! Comparing with the lab.

use recordings::score::{Event, compare};

fn at(times: &[f64]) -> Vec<Event> {
    times
        .iter()
        .map(|&at| Event {
            at,
            noticed: at + 0.02,
        })
        .collect()
}

#[test]
fn counts_by_hand() {
    // Found 30 ms late, 10 ms early, one is missing, and one too many.
    let timing = compare(&[1.0, 2.0, 3.0], &at(&[1.03, 1.99, 2.5]), 0.1);
    assert_eq!((timing.lab, timing.found, timing.made_up), (3, 2, 1));
    assert!((timing.mean_error - 0.02).abs() < 1e-9);
    assert!((timing.bias - 0.01).abs() < 1e-9);
    assert!((timing.late - 0.03).abs() < 1e-9, "{}", timing.late);
}

#[test]
fn one_event_counts_once() {
    let timing = compare(&[1.0], &at(&[0.95, 1.01]), 0.1);
    assert_eq!((timing.found, timing.made_up), (1, 1));
    assert!((timing.mean_error - 0.01).abs() < 1e-9);
    let timing = compare(&[1.0, 1.05], &at(&[1.04]), 0.1);
    assert_eq!((timing.found, timing.made_up), (1, 0));
    assert!((timing.mean_error - 0.01).abs() < 1e-9);
}

#[test]
fn what_the_lab_did_not_watch_does_not_count() {
    // The lab saw steps from 10 to 12 s only.
    let timing = compare(
        &[10.0, 11.0, 12.0],
        &at(&[3.0, 9.95, 11.0, 12.05, 13.1]),
        0.1,
    );
    assert_eq!((timing.found, timing.made_up), (3, 0));
}

#[test]
fn several_trials_add_up() {
    let mut all = compare(&[1.0, 2.0], &at(&[1.01, 2.03]), 0.1);
    all.add(&compare(&[1.0], &at(&[1.05]), 0.1));
    all.add(&compare(&[], &[], 0.1));
    assert_eq!((all.lab, all.found), (3, 3));
    assert!((all.mean_error - 0.03).abs() < 1e-9);
}
