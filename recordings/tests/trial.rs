//! Reading a trial.

use std::fmt::Write;

use recordings::trial::{Trial, TrialError};

const COLUMNS: &str = "time,foot_gyro_x,foot_gyro_y,foot_gyro_z,foot_accel_x,foot_accel_y,foot_accel_z,\
    shank_gyro_x,shank_gyro_y,shank_gyro_z,shank_accel_x,shank_accel_y,shank_accel_z,\
    ankle,ankle_torque,stride,since_toe_off,speed";

/// 5 s with a step every second. The foot leaves the floor after 0.6 of it. Column `i` reads `i`.
fn five_seconds() -> String {
    let mut file = format!("{COLUMNS}\n");
    for i in 0..1000 {
        let time = f64::from(i) * 0.005;
        let (stride, since_toe_off) = ((time + 0.5) % 1.0, (time + 0.9) % 1.0);
        write!(file, "{time:.3},1,2,3,4,5,6,7,8,9,10,11,12,0.1,-20,").unwrap();
        writeln!(file, "{stride:.4},{since_toe_off:.4},1.2").unwrap();
    }
    file
}

#[test]
fn reads_each_column_into_its_place() {
    let trial = Trial::parse("five", &five_seconds()).unwrap();
    assert_eq!(trial.name, "five");
    assert_eq!(trial.moments.len(), 1000);
    let one = &trial.moments[200];
    assert_eq!(one.time, 1.0);
    assert_eq!(one.foot.gyro.as_slice(), [1.0, 2.0, 3.0]);
    assert_eq!(one.foot.accel.as_slice(), [4.0, 5.0, 6.0]);
    assert_eq!(one.shank.gyro.as_slice(), [7.0, 8.0, 9.0]);
    assert_eq!(one.shank.accel.as_slice(), [10.0, 11.0, 12.0]);
    assert_eq!((one.ankle, one.ankle_torque, one.speed), (0.1, -20.0, 1.2));
}

#[test]
fn the_order_of_columns_does_not_matter() {
    let turned: String = five_seconds()
        .lines()
        .map(|line| {
            let mut cells: Vec<_> = line.split(',').collect();
            cells.reverse();
            cells.join(",") + "\r\n"
        })
        .collect();
    let (a, b) = (Trial::parse("", &five_seconds()), Trial::parse("", &turned));
    assert_eq!(a.unwrap().moments, b.unwrap().moments);
}

#[test]
fn finds_the_events_of_the_lab() {
    let trial = Trial::parse("five", &five_seconds()).unwrap();
    assert_eq!(trial.heel_strikes, [0.5, 1.5, 2.5, 3.5, 4.5]);
    assert_eq!(trial.toe_offs, [0.1, 1.1, 2.1, 3.1, 4.1]);
}

#[test]
fn a_phase_that_is_missing_makes_no_event() {
    // From 0.8 of the stride to nothing, and then to 0.3 of the next one.
    let file: String = five_seconds()
        .lines()
        .enumerate()
        .map(|(i, line)| {
            let mut cells: Vec<_> = line.split(',').collect();
            if (161..360).contains(&i) {
                cells[15] = "NaN";
            }
            cells.join(",") + "\n"
        })
        .collect();
    // The strike at 0.5 s was before the gap. That of 1.5 s was within it, and nobody knows when.
    assert_eq!(
        Trial::parse("", &file).unwrap().heel_strikes,
        [0.5, 2.5, 3.5, 4.5]
    );
}

#[test]
fn names_a_missing_column() {
    let file = five_seconds().replace("shank_gyro_y", "something");
    let error = Trial::parse("AB06/treadmill_01", &file).unwrap_err();
    assert!(matches!(
        error,
        TrialError::Missing {
            column: "shank_gyro_y",
            ..
        }
    ));
    assert_eq!(
        error.to_string(),
        "AB06/treadmill_01 has no column shank_gyro_y"
    );
}

#[test]
fn names_the_line_that_makes_no_sense() {
    let broken = five_seconds().replacen("0.010,1,2,", "0.010,1,two,", 1);
    let error = Trial::parse("a", &broken).unwrap_err().to_string();
    assert_eq!(error, "a, line 4: `two` in foot_gyro_y is not a number");
    let short = five_seconds() + "5.0,1,2\n";
    let error = Trial::parse("a", &short).unwrap_err().to_string();
    assert_eq!(error, "a, line 1002: nothing in foot_gyro_z");
    let back = five_seconds() + five_seconds().lines().nth(1).unwrap();
    let error = Trial::parse("a", &back).unwrap_err().to_string();
    assert_eq!(error, "a, line 1002: the time does not go forward");
}

#[test]
fn a_file_that_is_not_there_is_named() {
    let error = Trial::read("nowhere/AB99.csv".as_ref())
        .unwrap_err()
        .to_string();
    assert!(error.contains("nowhere/AB99.csv"), "{error}");
}

#[test]
fn reads_an_insole_if_there_is_one() {
    assert_eq!(
        Trial::parse("", &five_seconds()).unwrap().insole_places,
        None
    );
    let mut lines = five_seconds()
        .lines()
        .map(str::to_owned)
        .collect::<Vec<_>>();
    // In any order. Column `i` reads `i`.
    lines[0] += ",insole_190mm,insole_-40mm,insole_-7mm,insole_26mm,insole_59mm,insole_92mm,insole_124mm,insole_157mm";
    for line in &mut lines[1..] {
        *line += ",7,0,1,2,3,4,5,6";
    }
    let trial = Trial::parse("", &lines.join("\n")).unwrap();
    let places = trial.insole_places.unwrap();
    assert!((places[0] + 0.04).abs() < 1e-6 && (places[7] - 0.19).abs() < 1e-6);
    assert_eq!(
        trial.moments[5].insole,
        Some([0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])
    );
}

#[test]
fn knows_what_the_person_does() {
    let words = |time: f64| if time < 2.0 { "stand" } else { "walk" };
    let file: String = five_seconds()
        .lines()
        .enumerate()
        .map(|(i, line)| match i {
            0 => format!("{line},doing\n"),
            _ => format!("{line},{}\n", words(f64::from(i as u32 - 1) * 0.005)),
        })
        .collect();
    let trial = Trial::parse("five", &file).unwrap();
    assert_eq!(
        trial.doing,
        [(0.0, "stand".to_owned()), (2.0, "walk".to_owned())]
    );
    let at = [-1.0, 0.0, 1.999, 2.0, 9.0].map(|time| trial.doing_at(time));
    assert_eq!(at, ["", "stand", "stand", "walk", "walk"]);
    // Without that column, nobody knows.
    assert_eq!(
        Trial::parse("five", &five_seconds()).unwrap().doing_at(1.0),
        ""
    );
}
