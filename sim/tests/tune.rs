//! The search against functions with a known lowest point, and against the number of tries that Python's `cma` 4.0.0 needs.

use std::{collections::HashSet, sync::Mutex, thread, time::Instant};

use outrigger_sim::tune::{Search, Way, in_parallel, towards};

fn sphere(x: &[f64]) -> f64 {
    x.iter().map(|x| x * x).sum()
}

/// The last number counts 1e6 times as much as the first.
fn ellipsoid(x: &[f64]) -> f64 {
    let last = (x.len() - 1) as f64;
    let weigh = |(i, x): (usize, &f64)| 1e6_f64.powf(i as f64 / last) * x * x;
    x.iter().enumerate().map(weigh).sum()
}

/// A bent valley. The lowest point is at 1 in all numbers.
fn rosenbrock(x: &[f64]) -> f64 {
    x.windows(2)
        .map(|x| 100.0 * (x[1] - x[0] * x[0]).powi(2) + (1.0 - x[0]).powi(2))
        .sum()
}

/// So many tries until the cost is below 1e-10, in the middle of 8 seeds.
fn tries_needed(cost: fn(&[f64]) -> f64, start: &[f64], spread: f64) -> usize {
    let mut needed: Vec<usize> = (1..=8)
        .map(|seed| {
            let mut search = Search::new(start, spread, seed);
            let mut count = 0;
            while search.best().is_none_or(|(_, cost)| cost > 1e-10) {
                let costs: Vec<f64> = search.ask().iter().map(|numbers| cost(numbers)).collect();
                assert!(search.tell(&costs));
                count += costs.len();
                assert!(count < 100_000, "seed {seed} does not get there");
            }
            count
        })
        .collect();
    needed.sort_unstable();
    needed[4]
}

#[test]
fn it_needs_as_many_tries_as_the_original() {
    // The middle of 8 seeds of `cma.CMAEvolutionStrategy(start, spread, {"ftarget": 1e-10})`.
    for (name, cost, start, spread, numbers, original) in [
        ("sphere", sphere as fn(&[f64]) -> f64, 1.0, 0.5, 10, 1700),
        ("sphere", sphere, 1.0, 0.5, 20, 3096),
        ("ellipsoid", ellipsoid, 1.0, 0.5, 10, 4180),
        ("ellipsoid", ellipsoid, 1.0, 0.5, 20, 13392),
        ("rosenbrock", rosenbrock, 0.0, 0.1, 10, 5080),
        ("rosenbrock", rosenbrock, 0.0, 0.1, 20, 17016),
    ] {
        let needed = tries_needed(cost, &vec![start; numbers], spread);
        println!("{name} with {numbers} numbers: {needed} tries, and {original} in Python");
        let ratio = needed as f64 / f64::from(original);
        assert!((0.8..1.2).contains(&ratio), "{name}, {numbers}: {needed}");
    }
}

#[test]
fn it_is_quick_with_the_numbers_of_a_walker() {
    let mut search = Search::new(&[1.0; 81], 0.008, 1).with_tries(16);
    let mut took: Vec<f64> = (0..61)
        .map(|_| {
            let began = Instant::now();
            let tries = search.ask();
            let asked = began.elapsed();
            let costs: Vec<f64> = tries.iter().map(|numbers| ellipsoid(numbers)).collect();
            let began = Instant::now();
            search.tell(&costs);
            (asked + began.elapsed()).as_secs_f64() / 16.0
        })
        .collect();
    // The first round does not have to work out the axes. Other programs also take time, so the quicker rounds count.
    took.remove(0);
    took.sort_by(f64::total_cmp);
    println!("{:.3} ms for each try", took[6] * 1e3);
    assert!(took[6] < 1e-3, "{} s", took[6]);
}

#[test]
fn the_first_tries_are_as_far_away_as_they_should() {
    let mut search = Search::new(&[3.0; 40], 0.2, 5).with_tries(500);
    assert!((search.spread() - 0.2).abs() < 1e-12);
    let tries = search.ask();
    assert_eq!(tries.len(), 500);
    let all = || tries.iter().flatten().map(|number| number - 3.0);
    let count = 40.0 * 500.0;
    assert!((all().sum::<f64>() / count).abs() < 0.006);
    let spread = (all().map(|off| off * off).sum::<f64>() / count).sqrt();
    assert!((spread - 0.2).abs() < 0.005, "{spread}");
}

#[test]
fn the_same_seed_gives_the_same_search() {
    let run = |seed| {
        let mut search = Search::new(&[1.0; 6], 0.3, seed);
        for _ in 0..30 {
            let costs = in_parallel(&search.ask(), rosenbrock);
            search.tell(&costs);
        }
        search.middle().to_vec()
    };
    assert_eq!(run(1), run(1));
    assert_ne!(run(1), run(2));
}

#[test]
fn costs_that_are_not_numbers_count_as_the_worst() {
    // Half of the space has no cost. The lowest point is right at its edge.
    let cost = |x: &[f64]| if x[0] < 0.0 { f64::NAN } else { sphere(x) };
    let mut search = Search::new(&[1.0; 8], 0.3, 2);
    for _ in 0..400 {
        let costs: Vec<f64> = search.ask().iter().map(|numbers| cost(numbers)).collect();
        search.tell(&costs);
    }
    let (numbers, lowest) = search.best().unwrap();
    assert!(numbers[0] >= 0.0 && lowest < 1e-9, "{lowest}");
}

#[test]
fn it_learns_nothing_from_nonsense() {
    let mut search = Search::new(&[1.0, 2.0], 0.1, 1);
    assert!(!search.tell(&[1.0]), "nobody asked");
    let count = search.ask().len();
    assert!(!search.tell(&vec![f64::NAN; count]));
    assert!(!search.tell(&[1.0]), "too few");
    assert_eq!(search.middle(), [1.0, 2.0]);
    assert!(search.best().is_none());
    assert!(search.tell(&vec![1.0; count]));
    assert!(
        !search.tell(&vec![1.0; count]),
        "it has learned that already"
    );

    for (start, spread) in [
        (&[][..], 0.1),
        (&[1.0], 0.1),
        (&[1.0, 2.0], f64::NAN),
        (&[1.0, 2.0], -1.0),
        (&[f64::NAN, 1.0], 0.1),
    ] {
        let mut search = Search::new(start, spread, 1).with_tries(0);
        for _ in 0..20 {
            let costs: Vec<f64> = search.ask().iter().map(|numbers| sphere(numbers)).collect();
            assert_eq!(costs.len(), 4);
            search.tell(&costs);
        }
        assert_eq!(search.middle().len(), start.len());
        assert!(search.spread().is_finite());
    }
}

#[test]
fn it_can_run_away_without_breaking() {
    let mut search = Search::new(&[0.0; 3], 1.0, 1);
    for _ in 0..3000 {
        let costs: Vec<f64> = search.ask().iter().map(|numbers| -numbers[0]).collect();
        search.tell(&costs);
    }
    assert!(search.middle().iter().all(|number| number.is_finite()));
    assert!(search.middle()[0] > 1e50);
}

#[test]
fn costs_come_back_in_order_from_several_threads() {
    let tries: Vec<Vec<f64>> = (0..200).map(|number| vec![f64::from(number)]).collect();
    let threads = Mutex::new(HashSet::new());
    let costs = in_parallel(&tries, |numbers| {
        threads.lock().unwrap().insert(thread::current().id());
        // The first ones take longest.
        thread::sleep(std::time::Duration::from_micros(
            2 * (200 - numbers[0] as u64),
        ));
        numbers[0] * 2.0
    });
    let doubled: Vec<f64> = tries.iter().map(|numbers| numbers[0] * 2.0).collect();
    assert_eq!(costs, doubled);
    let cores = thread::available_parallelism().unwrap().get();
    assert!(threads.lock().unwrap().len() <= cores);
    assert_eq!(in_parallel(&[], sphere), [0.0; 0]);
}

#[test]
fn a_cost_that_panics_does_not_stop_the_others() {
    let tries: Vec<Vec<f64>> = (0..20).map(|number| vec![f64::from(number)]).collect();
    let costs = in_parallel(&tries, |numbers| {
        assert!((numbers[0] - 7.0).abs() > 0.5, "this one is meant to panic");
        numbers[0]
    });
    for (index, cost) in costs.iter().enumerate() {
        if index == 7 {
            assert!(cost.is_infinite());
        } else {
            assert_eq!(*cost, index as f64);
        }
    }
}

/// A walk that only works near a point that moves with the share of the way. Everywhere else it falls at once, and costs the same.
fn made_up(numbers: &[f64], share: f64, reach: f64) -> f64 {
    let off = numbers
        .iter()
        .map(|number| (number - share).powi(2))
        .sum::<f64>()
        .sqrt();
    if off > reach { 1000.0 } else { 100.0 * off }
}

/// The numbers have to be within 0.1 of the goal in the end.
const WAY: Way = Way {
    spread: 0.05,
    tries: 16,
    enough: 10.0,
    step: 0.25,
    smallest: 0.05,
    rounds: 25,
    last_rounds: 30,
    used: 10,
    seed: 1,
};

#[test]
fn small_steps_get_where_a_jump_does_not() {
    let cost = |numbers: &[f64], share: f64, _: bool| made_up(numbers, share, 0.8);
    let jump = Way {
        step: 1.0,
        smallest: 1.0,
        ..WAY
    };
    let stuck = towards(&[0.0; 5], &jump, cost, |_| ()).unwrap_err();
    assert_eq!(stuck.share, 0.0);
    assert_eq!(stuck.numbers, [0.0; 5]);

    let mut said = Vec::new();
    let found = towards(&[0.0; 5], &WAY, cost, |text| said.push(text.to_owned())).unwrap();
    assert!(made_up(&found, 1.0, 0.8) < 10.0);
    assert_eq!(said.len(), 4, "{said:?}");
    assert!(said.iter().all(|text| text.ends_with("works")));
    // At the end, it gets used to it for 10 rounds before it may stop.
    let rounds: usize = said[3].split_whitespace().nth(4).unwrap().parse().unwrap();
    assert!((11..=40).contains(&rounds), "{said:?}");
}

#[test]
fn it_halves_the_step_where_it_is_hard() {
    // 0.25 of the way moves the goal by 0.56, which is out of reach. 0.125 is not.
    let cost = |numbers: &[f64], share: f64, _: bool| made_up(numbers, share, 0.32);
    let mut said = Vec::new();
    let found = towards(&[0.0; 5], &WAY, cost, |text| said.push(text.to_owned())).unwrap();
    assert!(made_up(&found, 1.0, 0.32) < 10.0);
    assert!(
        said[0].starts_with("0.25") && said[0].ends_with("fails"),
        "{said:?}"
    );
    assert!(
        said[1].starts_with("0.12") && said[1].ends_with("works"),
        "{said:?}"
    );
}

#[test]
fn it_says_how_far_it_got() {
    // Nothing works beyond 0.6 of the way.
    let cost = |numbers: &[f64], share: f64, _: bool| {
        if share > 0.6 {
            return f64::NAN;
        }
        made_up(numbers, share, 0.8)
    };
    let stuck = towards(&[0.0; 5], &WAY, cost, |_| ()).unwrap_err();
    assert!((0.5..=0.6).contains(&stuck.share), "{}", stuck.share);
    assert!(made_up(&stuck.numbers, stuck.share, 0.8) < 10.0);
    assert!(stuck.to_string().starts_with("it got 5"), "{stuck}");
}

#[test]
fn only_a_long_walk_of_the_middle_counts() {
    let cost = |numbers: &[f64], share: f64, long: bool| {
        if long {
            f64::NAN
        } else {
            made_up(numbers, share, 0.8)
        }
    };
    let stuck = towards(&[0.0; 2], &WAY, cost, |_| ()).unwrap_err();
    assert_eq!(stuck.share, 0.0);

    // Steps that make no sense end, too.
    let odd = Way {
        step: f64::NAN,
        smallest: f64::NAN,
        rounds: 1,
        ..WAY
    };
    assert!(towards(&[0.0; 2], &odd, cost, |_| ()).is_err());
}
