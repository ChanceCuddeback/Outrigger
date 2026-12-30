//! The reflexes that make the person walk.
//!
//! Nothing in here knows about time or about the step as a whole. In each moment, every muscle gets a sum of simple answers to what the nerves
//! feel: a muscle that pulls hard gets told to pull harder, a trunk that leans forward gets pulled back. Walking comes out of that.
//!
//! # How it works
//!
//! A leg is in **stance** while it carries more than a tenth of the weight, and in **swing** otherwise. If both stand, the leg that is further
//! from where it should be next gets ready to swing. The answers come in ten groups, which the paper calls modules:
//!
//! 1. *Stance:* the muscles that hold the leg straight answer to their own force (positive force feedback).
//! 2. *Stance:* the knee does not get overstretched.
//! 3. *Stance:* the hip keeps the trunk upright.
//! 4. *Stance:* the hip makes up for the pull of the other leg, which swings.
//! 5. *Always:* the foot and the toes get lifted, unless the calf works.
//! 6. *Swing:* the hip brings the leg to where it should land.
//! 7. *Swing, at first:* the knee bends until it is bent enough.
//! 8. *Swing, then:* the knee neither bends too much nor stretches too early.
//! 9. *Swing, close to the target:* the back of the thigh brakes the leg.
//! 10. *Swing, once the leg moves back:* the hip holds the leg there, and the knee stretches to land.
//!
//! # What is meant by the angle of the leg
//!
//! That of the line from hip to ankle, measured against the trunk: `hip - knee / 2`. It is about π/2 if the leg points straight down from the
//! trunk, and **smaller the further forward the leg is**.
//!
//! # What does not work
//!
//! - The nerves have no delay here. In people, it takes up to 20 ms from the ankle to the spine and back. See [`crate::nerves`].
//! - The only thing that depends on how often it is called is that a leg gets ready to swing one call late. See [`Reflexes::with_lag`].
//! - While both legs are in the air, the right one gets asked first, as in MyoAssist. So a walk and its mirror image differ a little there.
//! - It moves in a plane. There are no muscles that keep the person from falling to the side.
//! - If a sense, an [`Aim`] or a gain that matters is no number, the last drive is kept and nothing is remembered, as if that call never was.
//!
//! # Source and license
//!
//! This follows `reflex_ctrl.py` of [MyoAssist](https://github.com/neumovelab/myoassist) by C. K. Tan and others, Apache License 2.0. That one
//! follows S. Song and H. Geyer, *A neural circuitry that emphasizes spinal feedback generates diverse behaviours of human locomotion*, The
//! Journal of Physiology, 2015. It was changed: rewritten in Rust, without the delays and without the muscles that move the legs sideways.
//! So this file is under the Apache License 2.0 alone, and not under the MIT License.

use std::f64::consts::PI;

use crate::{PerSide, Side};

/// The muscles of a leg. Each one stands for all that do the same.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(usize)]
pub enum Muscle {
    /// Gluteus maximus. Stretches the hip.
    Glu,
    /// Hamstrings. Stretch the hip and bend the knee.
    Ham,
    /// Short head of the biceps femoris. Bends the knee.
    Bfsh,
    /// Gastrocnemius, the outer calf. Pushes the toes down and bends the knee.
    Gas,
    /// Soleus, the inner calf. Pushes the toes down.
    Sol,
    /// Iliopsoas. Bends the hip.
    Hfl,
    /// Rectus femoris. Bends the hip and stretches the knee.
    Rf,
    /// Vasti. Stretch the knee.
    Vas,
    /// Tibialis anterior. Lifts the foot.
    Ta,
    /// Flexor digitorum longus. Pushes the tips of the toes down.
    Fdl,
    /// Extensor digitorum longus. Lifts the tips of the toes.
    Edl,
}

impl Muscle {
    /// All of them, in the order of [`Drive`].
    pub const ALL: [Self; 11] = [
        Self::Glu,
        Self::Ham,
        Self::Bfsh,
        Self::Gas,
        Self::Sol,
        Self::Hfl,
        Self::Rf,
        Self::Vas,
        Self::Ta,
        Self::Fdl,
        Self::Edl,
    ];

    /// Its name in the model, without the side.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Glu => "glutmax",
            Self::Ham => "hamstrings",
            Self::Bfsh => "bifemsh",
            Self::Gas => "gastroc",
            Self::Sol => "soleus",
            Self::Hfl => "iliopsoas",
            Self::Rf => "rectfem",
            Self::Vas => "vasti",
            Self::Ta => "tibant",
            Self::Fdl => "fdl",
            Self::Edl => "edl",
        }
    }
}

/// How strongly the nerves excite each muscle, from 0.01 to 1, in the order of [`Muscle::ALL`].
pub type Drive = PerSide<[f64; 11]>;

/// What the nerves feel of one leg.
///
/// The hip and the knee are at π if the leg is straight, and smaller if they bend. The ankle and the toes are at π/2 if the foot is at a right
/// angle to the shank, and smaller if the toes point up.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LegSenses {
    /// How far forward the ankle of the *other* leg is, in m.
    pub other_ankle: f64,
    /// How fast that ankle moves forward, in m/s.
    pub other_ankle_speed: f64,
    /// How much this leg carries, as a share of the weight.
    pub load: f64,
    /// How much the other leg carries.
    pub other_load: f64,
    /// Angle of the hip, in rad.
    pub hip: f64,
    /// Angle of the knee, in rad.
    pub knee: f64,
    /// Angle of the ankle, in rad.
    pub ankle: f64,
    /// Angle of the toes, in rad.
    pub toes: f64,
    /// How fast the angle of the hip changes, in rad/s.
    pub hip_rate: f64,
    /// How fast the angle of the knee changes, in rad/s.
    pub knee_rate: f64,
    /// How hard each muscle pulls, as a share of the most that it can, in the order of [`Muscle::ALL`].
    pub force: [f64; 11],
}

/// What the nerves feel.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Senses {
    /// How far the trunk leans forward, in rad.
    pub lean: f64,
    /// How fast that changes, in rad/s.
    pub lean_rate: f64,
    /// How far forward the pelvis is, in m.
    pub pelvis: f64,
    /// How fast it moves forward, in m/s.
    pub pelvis_speed: f64,
    /// What they feel of each leg.
    pub legs: PerSide<LegSenses>,
}

/// How the nerves of one leg answer: the 51 numbers that a walker is tuned with.
///
/// Angles are those of [`LegSenses`], and *the angle of the leg* is explained in the [module docs](self). An excitation goes from 0 to 1 and has
/// no unit. In parentheses is what MyoAssist calls the number.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gains {
    /// How far the trunk should lean forward, in rad. (`theta_tgt`)
    pub lean: f64,
    /// Where the leg should land, as its angle against upright, in rad. Smaller is further forward. (`alpha_0`)
    pub leg: f64,
    /// So much before that angle the leg gets braked, in rad. (`alpha_delta`)
    pub leg_margin: f64,
    /// How much further forward it should land for each m that the pelvis is in front of the other ankle, in rad/m. (`C_d`)
    pub leg_by_distance: f64,
    /// The same for each m/s that the pelvis is faster than the other ankle, in rad per m/s. (`C_v`)
    pub leg_by_speed: f64,
    /// How fast the groups 1 and 2 let go of a leg that gets ready to swing, per share of the weight that the other leg carries. (`Tr_St_sup`)
    pub stance_fades: f64,
    /// How fast the groups 6 and 7 take over such a leg, per share of the weight that the other leg carries. (`Tr_Sw`)
    pub swing_grows: f64,
    /// The angle of the knee for landing, in rad. (`knee_tgt`)
    pub knee_landing: f64,
    /// The knee bends down to this angle when the swing begins, in rad. (`knee_sw_tgt`)
    pub knee_swing: f64,
    /// In stance, a knee straighter than this is held back, in rad. (`knee_off_st`)
    pub knee_stance: f64,
    /// The toes get lifted until the ankle is at this angle, in rad. (`ankle_tgt`)
    pub ankle: f64,
    /// The tips of the toes get lifted until they are at this angle, in rad. (`mtp_tgt`)
    pub toes: f64,
    /// Group 1: the gluteus answers to its own force. No unit: excitation per share of the most that the muscle can pull. (`1_GLU_FG`)
    pub glu_force: f64,
    /// Group 1: the vasti answer to their own force. No unit. (`1_VAS_FG`)
    pub vas_force: f64,
    /// Group 1: the soleus answers to its own force. This is most of the push-off. No unit. (`1_SOL_FG`)
    pub sol_force: f64,
    /// Group 1: the muscle that pushes the toes down answers to its own force. No unit. (`1_FDL_FG`)
    pub fdl_force: f64,
    /// Group 2: the hamstrings answer to their own force. No unit. (`2_HAM_FG`)
    pub ham_force: f64,
    /// Group 2: the vasti let go if the knee is straighter than `knee_stance`, in 1/rad. (`2_VAS_BFSH_PG`)
    pub vas_knee: f64,
    /// Group 2: the biceps bends the knee if it is straighter than `knee_stance`, in 1/rad. (`2_BFSH_PG`)
    pub bfsh_knee: f64,
    /// Group 2: the gastrocnemius answers to its own force. No unit. (`2_GAS_FG`)
    pub gas_force: f64,
    /// Group 3: the iliopsoas pulls the trunk forward if it leans back, in 1/rad. (`3_HFL_Th`)
    pub hfl_lean: f64,
    /// Group 3: the same if it falls back, in s/rad. (`3_HFL_d_Th`)
    pub hfl_lean_rate: f64,
    /// Group 3: the gluteus pulls the trunk back if it leans forward, in 1/rad. (`3_GLU_Th`)
    pub glu_lean: f64,
    /// Group 3: the same if it falls forward, in s/rad. (`3_GLU_d_Th`)
    pub glu_lean_rate: f64,
    /// Group 3: how much of that the hamstrings do too. No unit. (`3_HAM_GLU_SG`)
    pub ham_with_glu: f64,
    /// Group 4: the iliopsoas answers to the gluteus of the other leg. No unit. (`4_HFL_C_GLU_PG`)
    pub hfl_other_glu: f64,
    /// Group 4: the iliopsoas answers to the hamstrings of the other leg. No unit. (`4_HFL_C_HAM_PG`)
    pub hfl_other_ham: f64,
    /// Group 4: the gluteus answers to the iliopsoas of the other leg. No unit. (`4_GLU_C_HFL_PG`)
    pub glu_other_hfl: f64,
    /// Group 4: the gluteus answers to the rectus femoris of the other leg. No unit. (`4_GLU_C_RF_PG`)
    pub glu_other_rf: f64,
    /// Group 4: how much of what the gluteus does here the hamstrings do too. No unit. (`4_HAM_GLU_PG`)
    pub ham_with_glu_other: f64,
    /// Group 5: the tibialis lifts the foot if the toes are lower than `ankle`, in 1/rad. (`5_TA_PG`)
    pub ta_ankle: f64,
    /// Group 5: the tibialis lets go if the soleus pulls. No unit. (`5_TA_SOL_FG`)
    pub ta_sol: f64,
    /// Group 5: the tips of the toes get lifted if they are lower than `toes`, in 1/rad. (`5_EDL_PG`)
    pub edl_toes: f64,
    /// Group 5: that stops if the muscle that pushes them down pulls. No unit. (`5_EDL_FDL_FG`)
    pub edl_fdl: f64,
    /// Group 6: the iliopsoas pulls the leg forward if it is behind its target, in 1/rad. (`6_HFL_RF_PG`)
    pub hfl_leg: f64,
    /// Group 6: the same if the leg moves back, in s/rad. (`6_HFL_RF_VG`)
    pub hfl_leg_rate: f64,
    /// Group 6: the gluteus pulls the leg back if it is in front of its target, in 1/rad. (`6_GLU_HAM_PG`)
    pub glu_leg: f64,
    /// Group 6: the same if the leg moves forward, in s/rad. (`6_GLU_HAM_VG`)
    pub glu_leg_rate: f64,
    /// Group 7: the biceps bends the knee if the leg moves forward, in s/rad. (`7_BFSH_RF_VG`)
    pub bfsh_leg_rate: f64,
    /// **Does nothing.** MyoAssist has this number and never uses it. It is here so that all 51 have a place. (`7_BFSH_PG`)
    pub bfsh_unused: f64,
    /// Group 8: the rectus femoris brakes a knee that bends, in s/rad. (`8_RF_VG`)
    pub rf_knee_rate: f64,
    /// Group 8: the biceps brakes a knee that stretches, the more the further the leg is behind its target, in 1/rad. (`8_BFSH_PG`)
    pub bfsh_leg: f64,
    /// Group 8: the same, the more the faster it stretches, in s/rad. Both get multiplied. (`8_BFSH_VG`)
    pub bfsh_knee_rate: f64,
    /// Group 9: the hamstrings brake the leg within `leg_margin` of its target and beyond, in 1/rad. (`9_HAM_PG`)
    pub ham_leg: f64,
    /// Group 9: the biceps helps the hamstrings. No unit. (`9_BFSH_HAM_SG`)
    pub bfsh_ham: f64,
    /// Group 9: but only if they are excited more than this. No unit. (`9_BFSH_HAM_Thr`)
    pub bfsh_ham_from: f64,
    /// Group 9: the gastrocnemius helps the hamstrings. No unit. (`9_GAS_HAM_SG`)
    pub gas_ham: f64,
    /// Group 9: but only if they are excited more than this. No unit. (`9_GAS_HAM_Thr`)
    pub gas_ham_from: f64,
    /// Group 10: the iliopsoas holds the hip from behind, in 1/rad. (`10_HFL_PG`)
    pub hfl_hip: f64,
    /// Group 10: the gluteus holds the hip from the front, in 1/rad. (`10_GLU_PG`)
    pub glu_hip: f64,
    /// Group 10: the vasti stretch the knee up to `knee_landing`, in 1/rad. (`10_VAS_PG`)
    pub vas_landing: f64,
}

impl Gains {
    /// From the numbers that MyoAssist's search works with, in its order. They have no unit, and most are around 1.
    pub fn from_numbers(numbers: &[f64; 51]) -> Self {
        let angle = |at: usize, scale: f64, from: f64| (numbers[at] * scale + from) * (PI / 180.0);
        let gain = |at: usize, scale: f64| numbers[at] * scale;
        Self {
            lean: angle(0, 10.0, 0.0),
            leg: angle(1, 20.0, 55.0),
            leg_margin: angle(2, 10.0, 0.0),
            leg_by_distance: angle(3, 2.0, 0.0),
            leg_by_speed: angle(4, 2.0, 0.0),
            stance_fades: gain(5, 1.0),
            swing_grows: gain(6, 1.5),
            knee_landing: angle(7, 15.0, 160.0),
            knee_swing: angle(8, 20.0, 100.0),
            knee_stance: angle(9, 10.0, 165.0),
            ankle: angle(10, 20.0, 60.0),
            toes: angle(11, 10.0, 35.0),
            glu_force: gain(12, 0.2),
            vas_force: gain(13, 2.0),
            sol_force: gain(14, 1.9),
            fdl_force: gain(15, 1.1),
            ham_force: gain(16, 0.5),
            vas_knee: gain(17, 1.2),
            bfsh_knee: gain(18, 1.2),
            gas_force: gain(19, 1.0),
            hfl_lean: gain(20, 0.6),
            hfl_lean_rate: gain(21, 0.3),
            glu_lean: gain(22, 0.5),
            glu_lean_rate: gain(23, 0.1),
            ham_with_glu: gain(24, 1.0),
            hfl_other_glu: gain(25, 0.1),
            hfl_other_ham: gain(26, 0.1),
            glu_other_hfl: gain(27, 0.1),
            glu_other_rf: gain(28, 0.1),
            ham_with_glu_other: gain(29, 0.1),
            ta_ankle: gain(30, 1.1),
            ta_sol: gain(31, 0.4),
            edl_toes: gain(32, 1.1),
            edl_fdl: gain(33, 0.4),
            hfl_leg: gain(34, 1.5),
            hfl_leg_rate: gain(35, 0.15),
            glu_leg: gain(36, 0.5),
            glu_leg_rate: gain(37, 0.05),
            bfsh_leg_rate: gain(38, 0.5),
            bfsh_unused: gain(39, 0.2),
            rf_knee_rate: gain(40, 0.1),
            bfsh_leg: gain(41, 1.0),
            bfsh_knee_rate: gain(42, 2.5),
            ham_leg: gain(43, 1.0),
            bfsh_ham: gain(44, 3.0),
            bfsh_ham_from: gain(45, 0.65),
            gas_ham: gain(46, 2.0),
            gas_ham_from: gain(47, 0.65),
            hfl_hip: gain(48, 0.4),
            glu_hip: gain(49, 0.4),
            vas_landing: gain(50, 0.3),
        }
    }

    /// All of them, in the same order.
    fn all_mut(&mut self) -> [&mut f64; 51] {
        // Without `..`, so that a new one does not get forgotten.
        let Self {
            lean,
            leg,
            leg_margin,
            leg_by_distance,
            leg_by_speed,
            stance_fades,
            swing_grows,
            knee_landing,
            knee_swing,
            knee_stance,
            ankle,
            toes,
            glu_force,
            vas_force,
            sol_force,
            fdl_force,
            ham_force,
            vas_knee,
            bfsh_knee,
            gas_force,
            hfl_lean,
            hfl_lean_rate,
            glu_lean,
            glu_lean_rate,
            ham_with_glu,
            hfl_other_glu,
            hfl_other_ham,
            glu_other_hfl,
            glu_other_rf,
            ham_with_glu_other,
            ta_ankle,
            ta_sol,
            edl_toes,
            edl_fdl,
            hfl_leg,
            hfl_leg_rate,
            glu_leg,
            glu_leg_rate,
            bfsh_leg_rate,
            bfsh_unused,
            rf_knee_rate,
            bfsh_leg,
            bfsh_knee_rate,
            ham_leg,
            bfsh_ham,
            bfsh_ham_from,
            gas_ham,
            gas_ham_from,
            hfl_hip,
            glu_hip,
            vas_landing,
        } = self;
        [
            lean,
            leg,
            leg_margin,
            leg_by_distance,
            leg_by_speed,
            stance_fades,
            swing_grows,
            knee_landing,
            knee_swing,
            knee_stance,
            ankle,
            toes,
            glu_force,
            vas_force,
            sol_force,
            fdl_force,
            ham_force,
            vas_knee,
            bfsh_knee,
            gas_force,
            hfl_lean,
            hfl_lean_rate,
            glu_lean,
            glu_lean_rate,
            ham_with_glu,
            hfl_other_glu,
            hfl_other_ham,
            glu_other_hfl,
            glu_other_rf,
            ham_with_glu_other,
            ta_ankle,
            ta_sol,
            edl_toes,
            edl_fdl,
            hfl_leg,
            hfl_leg_rate,
            glu_leg,
            glu_leg_rate,
            bfsh_leg_rate,
            bfsh_unused,
            rf_knee_rate,
            bfsh_leg,
            bfsh_knee_rate,
            ham_leg,
            bfsh_ham,
            bfsh_ham_from,
            gas_ham,
            gas_ham_from,
            hfl_hip,
            glu_hip,
            vas_landing,
        ]
    }

    /// Adds `times` what the numbers of [`from_numbers`](Self::from_numbers) would add if they were higher by `more`.
    pub fn add(&mut self, more: &[f64; 51], times: f64) {
        let (mut with, mut without) = (Self::from_numbers(more), Self::from_numbers(&[0.0; 51]));
        let changes = with.all_mut().into_iter().zip(without.all_mut());
        for (gain, (with, without)) in self.all_mut().into_iter().zip(changes) {
            *gain += times * (*with - *without);
        }
    }
}

/// Moves the targets of one leg for a while, for example to step onto something. All 0 changes nothing.
///
/// Angles are those of [`LegSenses`], in rad, so **negative** numbers make the leg reach further, bend more and lift the toes higher.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Aim {
    /// Added to where the leg should land. Negative is further forward. It also moves the hip's target for landing, and so it has a say in which
    /// leg swings next.
    pub leg: f64,
    /// Added to how far the knee bends when the swing begins ([`Gains::knee_swing`]). Negative bends it more.
    pub knee: f64,
    /// Added to the angle up to which the foot gets lifted ([`Gains::ankle`]). Negative lifts the toes higher, in stance too.
    pub ankle: f64,
}

/// The least that a muscle gets excited. Muscles never rest completely.
const LEAST: f64 = 0.01;
/// A leg that carries more than this share of the weight stands.
const STANDS: f64 = 0.1;

/// What a leg is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    /// Carries weight. `leaving` if it gets ready to swing.
    Stance { leaving: bool },
    /// Swings, and the knee is not bent enough yet.
    Bending,
    /// Swings with a bent knee. The three can be true at the same time.
    Swing {
        /// The leg has not reached its target yet.
        reaching: bool,
        /// It was close to the target, so it gets braked.
        braking: bool,
        /// It has moved back, so it gets ready to land.
        landing: bool,
    },
}

impl Phase {
    const fn swings(self) -> bool {
        !matches!(self, Self::Stance { .. })
    }

    /// The next one. `leaving` only matters while the leg stands.
    fn next(self, leaving: bool, senses: &LegSenses, leg: &Leg, gains: &Gains) -> Self {
        if stands(senses) {
            return Self::Stance { leaving };
        }
        match self {
            Self::Stance { .. } | Self::Bending if senses.knee > leg.knee_target => Self::Bending,
            Self::Stance { .. } | Self::Bending => Self::Swing {
                reaching: true,
                braking: false,
                landing: false,
            },
            Self::Swing {
                reaching,
                braking,
                landing,
            } => Self::Swing {
                reaching: reaching && leg.angle > leg.target,
                braking: braking || leg.angle <= leg.target + gains.leg_margin,
                landing: landing || leg.rate >= 0.0,
            },
        }
    }
}

/// What the leg as a whole does and should do.
#[derive(Clone, Copy, Debug)]
struct Leg {
    /// Its angle against the trunk, in rad.
    angle: f64,
    /// How fast that changes, in rad/s.
    rate: f64,
    /// Where it should land, as an angle against the trunk, in rad.
    target: f64,
    /// How far the knee should bend, in rad.
    knee_target: f64,
    /// How far the foot should be lifted, in rad.
    ankle_target: f64,
}

impl Leg {
    fn new(gains: &Gains, senses: &Senses, side: Side, aim: &Aim) -> Self {
        let leg = &senses.legs[side];
        let distance = senses.pelvis - leg.other_ankle;
        let speed = senses.pelvis_speed - leg.other_ankle_speed;
        let upright = gains.leg - gains.leg_by_distance * distance - gains.leg_by_speed * speed;
        Self {
            angle: leg.hip - 0.5 * leg.knee,
            rate: leg.hip_rate - 0.5 * leg.knee_rate,
            target: upright - senses.lean + aim.leg,
            knee_target: gains.knee_swing + aim.knee,
            ankle_target: gains.ankle + aim.ankle,
        }
    }

    /// How far it is from where it should be, in rad.
    fn off(&self) -> f64 {
        (self.angle - self.target).abs()
    }
}

/// What a leg tells the other one about the muscles of its hip.
#[derive(Clone, Copy, Debug)]
struct Told {
    glu: f64,
    ham: f64,
    hfl: f64,
    rf: f64,
}

/// The reflexes of both legs. See the [module docs](self).
#[derive(Clone, Debug)]
pub struct Reflexes {
    gains: PerSide<Gains>,
    memory: Memory,
    drive: Drive,
    /// After so many calls, the leg that was chosen to swing next begins to leave.
    lag: usize,
}

/// The highest [`Reflexes::with_lag`].
const LONGEST_LAG: usize = 16;

/// What is kept from one step to the next.
#[derive(Clone, Copy, Debug)]
struct Memory {
    phases: PerSide<Phase>,
    /// The leg that was the next one to swing, in the last calls. The newest is the first.
    next: [Option<Side>; LONGEST_LAG],
    told: PerSide<Told>,
}

impl Reflexes {
    /// At the start, one leg swings and the other one stands.
    pub fn new(gains: PerSide<Gains>, swings_first: Side) -> Self {
        let told = Told {
            glu: LEAST,
            ham: LEAST,
            hfl: LEAST,
            rf: LEAST,
        };
        Self {
            gains,
            memory: Memory {
                phases: PerSide::new(|side| {
                    if side == swings_first {
                        Phase::Bending
                    } else {
                        Phase::Stance { leaving: false }
                    }
                }),
                next: [Some(swings_first); LONGEST_LAG],
                told: PerSide::new(|_| told),
            },
            drive: PerSide::new(|_| [LEAST; 11]),
            lag: 1,
        }
    }

    /// A leg that is chosen to swing next begins to leave after so many calls, from 1 to 16. It is 1 at first, which is right for a call every
    /// 20 ms. Who calls more often needs more, because it should take as long.
    #[must_use]
    pub fn with_lag(mut self, calls: usize) -> Self {
        self.lag = calls.clamp(1, LONGEST_LAG);
        self
    }

    /// Feels, and says how strongly to excite the muscles. Call it at even times.
    ///
    /// If something is no number, it gives the last drive again and remembers nothing.
    pub fn step(&mut self, senses: &Senses, aim: &PerSide<Aim>) -> Drive {
        if let Some((drive, memory)) = self.next(senses, aim) {
            self.drive = drive;
            self.memory = memory;
        }
        self.drive
    }

    /// How the nerves answer.
    pub const fn gains(&self) -> &PerSide<Gains> {
        &self.gains
    }

    /// Changes how the nerves answer, from the next step on. It may be done while walking.
    pub const fn gains_mut(&mut self) -> &mut PerSide<Gains> {
        &mut self.gains
    }

    /// Whether this leg was in the air at the last step, or carried hardly anything.
    pub fn swinging(&self, side: Side) -> bool {
        self.memory.phases[side].swings()
    }

    fn next(&self, senses: &Senses, aim: &PerSide<Aim>) -> Option<(Drive, Memory)> {
        let legs = PerSide::new(|side| Leg::new(&self.gains[side], senses, side, &aim[side]));
        // The targets of the knees only get compared, so they would not show up in the drive.
        let numbers = Side::BOTH.iter().all(|&side| {
            all_numbers(&senses.legs[side])
                && legs[side].knee_target.is_finite()
                && [aim[side].leg, aim[side].ankle]
                    .iter()
                    .all(|x| x.is_finite())
        }) && [
            senses.lean,
            senses.lean_rate,
            senses.pelvis,
            senses.pelvis_speed,
        ]
        .iter()
        .all(|x| x.is_finite());
        if !numbers {
            return None;
        }

        // Only a leg that was already the next one some calls ago begins to leave.
        let both = Side::BOTH.iter().all(|&side| stands(&senses.legs[side]));
        let next = both.then(|| {
            if legs.right.off() > legs.left.off() {
                Side::Right
            } else {
                Side::Left
            }
        });
        let chosen = self.memory.next[self.lag - 1];
        let leaving = |side| chosen == Some(side) && next.is_none_or(|next| next == side);
        let phases = PerSide::new(|side| {
            self.memory.phases[side].next(
                leaving(side),
                &senses.legs[side],
                &legs[side],
                &self.gains[side],
            )
        });

        // The leg that swings comes first, because the one that stands listens to it.
        let first = if phases.right.swings() {
            Side::Right
        } else {
            Side::Left
        };
        let mut choices = self.memory.next;
        choices.rotate_right(1);
        choices[0] = next;
        let mut memory = Memory {
            phases,
            next: choices,
            told: self.memory.told,
        };
        let mut drive = self.drive;
        for side in [first, first.other()] {
            let other = side.other();
            (drive[side], memory.told[side]) = answer(
                &self.gains[side],
                senses,
                side,
                &legs[side],
                phases[side],
                f64::from(phases[other].swings()),
                &memory.told[other],
            )?;
        }
        Some((drive, memory))
    }
}

/// How one leg answers. `None` if that is no number.
fn answer(
    gains: &Gains,
    body: &Senses,
    side: Side,
    leg: &Leg,
    phase: Phase,
    other_swings: f64,
    told: &Told,
) -> Option<([f64; 11], Told)> {
    let senses = &body.legs[side];
    let force = |muscle: Muscle| senses.force[muscle as usize];
    let stance = f64::from(!phase.swings());
    // How much the groups 1 and 2, 6, and 7 have to say, from 0 to 1 and a little more.
    let growing = gains.swing_grows * senses.other_load;
    let (holds, swings, bends) = match phase {
        Phase::Stance { leaving: false } => (1.0, 0.0, 0.0),
        Phase::Stance { leaving: true } => (
            (1.0 - gains.stance_fades * senses.other_load).clamp(0.0, 1.0),
            growing,
            growing,
        ),
        Phase::Bending => (0.0, 1.0, 1.0),
        Phase::Swing { .. } => (0.0, 1.0, 0.0),
    };
    let (reaches, brakes, lands) = match phase {
        Phase::Swing {
            reaching,
            braking,
            landing,
        } => (f64::from(reaching), f64::from(braking), f64::from(landing)),
        _ => (0.0, 0.0, 0.0),
    };

    // 1. The leg stays straight.
    let glu_1 = holds * positive(gains.glu_force * force(Muscle::Glu));
    let vas_1 = holds * positive(gains.vas_force * force(Muscle::Vas));
    let sol_1 = stance * positive(gains.sol_force * force(Muscle::Sol));
    let fdl_1 = stance * positive(gains.fdl_force * force(Muscle::Fdl));

    // 2. The knee does not get overstretched.
    let over = senses.knee - gains.knee_stance;
    let ham_2 = holds * positive(gains.ham_force * force(Muscle::Ham));
    let vas_2 = -holds * positive(gains.vas_knee * over);
    let bfsh_2 = holds * gains.bfsh_knee * positive(over);
    let gas_2 = stance * positive(gains.gas_force * force(Muscle::Gas));

    // 3. The trunk stays upright, as far as the leg has something to push against.
    let lean = body.lean - gains.lean;
    let back =
        stance * senses.load * (gains.glu_lean * lean + gains.glu_lean_rate * body.lean_rate);
    let hfl_3 = stance
        * senses.load
        * positive(-gains.hfl_lean * lean - gains.hfl_lean_rate * body.lean_rate);
    let glu_3 = positive(back);
    let ham_3 = positive(gains.ham_with_glu * back);

    // 4. What the hip of the other leg does to the trunk gets made up for.
    let hfl_4 = other_swings * (gains.hfl_other_glu * told.glu + gains.hfl_other_ham * told.ham);
    let glu_4 = other_swings * (gains.glu_other_hfl * told.hfl + gains.glu_other_rf * told.rf);
    let ham_4 = gains.ham_with_glu_other * glu_4;

    // 5. The foot gets lifted.
    let ta_5 = positive(gains.ta_ankle * (senses.ankle - leg.ankle_target))
        - stance * gains.ta_sol * positive(force(Muscle::Sol));
    let edl_5 = positive(gains.edl_toes * (senses.toes - gains.toes))
        - stance * gains.edl_fdl * positive(force(Muscle::Fdl));

    // 6. The leg swings to its target. Behind it, this is positive.
    let behind = leg.angle - leg.target;
    let hfl_6 = swings * positive(gains.hfl_leg * behind + gains.hfl_leg_rate * leg.rate);
    let glu_6 = swings * positive(-gains.glu_leg * behind - gains.glu_leg_rate * leg.rate);

    // 7. The knee bends.
    let bfsh_7 = bends * positive(-gains.bfsh_leg_rate * leg.rate);

    // 8. And does not do too much.
    let rf_8 = reaches * positive(-gains.rf_knee_rate * senses.knee_rate);
    let bfsh_8 = reaches
        * positive(gains.bfsh_knee_rate * senses.knee_rate)
        * positive(gains.bfsh_leg * behind);

    // 9. The leg gets braked.
    let ham_9 = brakes * positive(-gains.ham_leg * (behind - gains.leg_margin));
    let bfsh_9 = brakes * positive(gains.bfsh_ham * (ham_9 - gains.bfsh_ham_from));
    let gas_9 = brakes * positive(gains.gas_ham * (ham_9 - gains.gas_ham_from));

    // 10. It gets ready to land.
    let hip = senses.hip - (leg.target + 0.5 * gains.knee_landing);
    let hfl_10 = lands * positive(gains.hfl_hip * hip);
    let glu_10 = lands * positive(-gains.glu_hip * hip);
    let vas_10 = lands * positive(-gains.vas_landing * (senses.knee - gains.knee_landing));

    // In the order of `Muscle::ALL`.
    let drive = [
        glu_1 + glu_3 + glu_4 + glu_6 + glu_10,
        ham_2 + ham_3 + ham_4 + ham_9,
        bfsh_2 + bfsh_7 + bfsh_8 + bfsh_9,
        gas_2 + gas_9,
        sol_1,
        hfl_3 + hfl_4 + hfl_6 + hfl_10,
        rf_8,
        vas_1 + vas_2 + vas_10,
        ta_5,
        fdl_1,
        edl_5,
    ];
    // Only parts of these sums get told. If one were no number, the sum would not be one either.
    let told = Told {
        glu: excitation(glu_6 + glu_10),
        ham: excitation(ham_9),
        hfl: excitation(hfl_6 + hfl_10),
        rf: excitation(rf_8),
    };
    drive
        .iter()
        .all(|x| x.is_finite())
        .then(|| (drive.map(|sum| excitation(LEAST + sum)), told))
}

fn stands(senses: &LegSenses) -> bool {
    senses.load > STANDS
}

/// At least 0. Unlike `max`, it does not hide what is no number.
fn positive(x: f64) -> f64 {
    if x < 0.0 { 0.0 } else { x }
}

const fn excitation(sum: f64) -> f64 {
    sum.clamp(LEAST, 1.0)
}

fn all_numbers(senses: &LegSenses) -> bool {
    // Without `..`, so that a new sense does not get forgotten.
    let LegSenses {
        other_ankle,
        other_ankle_speed,
        load,
        other_load,
        hip,
        knee,
        ankle,
        toes,
        hip_rate,
        knee_rate,
        force,
    } = senses;
    [
        other_ankle,
        other_ankle_speed,
        load,
        other_load,
        hip,
        knee,
        ankle,
        toes,
        hip_rate,
        knee_rate,
    ]
    .into_iter()
    .chain(force)
    .all(|x| x.is_finite())
}
