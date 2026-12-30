//! The reflexes that make the person walk.

use crate::PerSide;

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
