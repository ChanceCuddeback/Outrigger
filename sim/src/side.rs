use std::ops::{Index, IndexMut};

/// The right or the left leg.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Side {
    /// The right leg.
    Right,
    /// The left leg.
    Left,
}

impl Side {
    /// Both, the right one first.
    pub const BOTH: [Self; 2] = [Self::Right, Self::Left];

    /// The other leg.
    #[must_use]
    pub const fn other(self) -> Self {
        match self {
            Self::Right => Self::Left,
            Self::Left => Self::Right,
        }
    }

    /// 1 on the right and -1 on the left: what is outside of the right leg is to the right of the person.
    pub const fn rightward(self) -> f64 {
        match self {
            Self::Right => 1.0,
            Self::Left => -1.0,
        }
    }

    /// How names in the model end: `r` or `l`.
    pub const fn letter(self) -> char {
        match self {
            Self::Right => 'r',
            Self::Left => 'l',
        }
    }
}

/// Something that each leg has. Index it with a [`Side`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PerSide<T> {
    /// That of the right leg.
    pub right: T,
    /// That of the left leg.
    pub left: T,
}

impl<T> PerSide<T> {
    /// Makes one for each leg, the right one first.
    pub fn new(mut make: impl FnMut(Side) -> T) -> Self {
        let right = make(Side::Right);
        Self {
            right,
            left: make(Side::Left),
        }
    }

    /// The same for both legs, where making it can fail.
    pub fn try_new<E>(mut make: impl FnMut(Side) -> Result<T, E>) -> Result<Self, E> {
        let right = make(Side::Right)?;
        Ok(Self {
            right,
            left: make(Side::Left)?,
        })
    }
}

impl<T> Index<Side> for PerSide<T> {
    type Output = T;

    fn index(&self, side: Side) -> &T {
        match side {
            Side::Right => &self.right,
            Side::Left => &self.left,
        }
    }
}

impl<T> IndexMut<Side> for PerSide<T> {
    fn index_mut(&mut self, side: Side) -> &mut T {
        match side {
            Side::Right => &mut self.right,
            Side::Left => &mut self.left,
        }
    }
}
